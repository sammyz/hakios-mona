/*
 * The touch screen of the POCO X5 Pro (redwood) or Moto G Stylus 2025 (mona): either a Goodix
 * GT9916 / GT9916P ("Berlin-D") or a FocalTech FT3680 on the SPI bus of the SoC's serial engine,
 * as a source of touches for /dev/hakios-touch (sys/hakios.input.h). Only with boot-arg
 * touchscreen=1; board addresses/pins are chosen at runtime from /arm-io's device_type.
 *
 * There is no clock, pin, regulator or SPI framework in this kernel, so the driver does all of
 * it itself, in the order the vendor's Linux drivers do:
 *   power    the chip's supplies: RPMh VRM regulator + GPIO (redwood: ldoc2 IOVDD + GPIO107 AVDD;
 *            mona: GPIO126 IOVDD + ldob28 AVDD)
 *   clocks   the serial engine's clocks, by vote in the global clock controller
 *   pins     four GPIOs to the serial engine, plus reset, interrupt and the supply switch
 *   SPI      the serial engine ("GENI") in FIFO mode, polled; or, if the engine cannot be used,
 *            the same four pins driven by hand
 *   panel    on redwood, GPIO96=1 and GPIO68=0 identify the FocalTech variant and everything else
 *            is Goodix; on mona, Goodix GT9916P is used directly
 *   chip     Goodix: find where it keeps the touch report, then read it when the IRQ line signals;
 *            FocalTech: read the report at register 0x01 with FTS 5.x SPI framing (cmd 0xC1 for
 *            read, 0xC0 for write, two-byte CRC-16/Kermit)
 * No interrupt is used: a thread looks at the interrupt line 125 times a second (boot-arg
 * touch_poll_us=N: every N microseconds instead of 8000). With touch_lat=1 a line for every report
 * read ("tl: c before US seen US read US": the look before, the look that found the line low, the
 * report read), for measuring how long a touch takes to show (tools/latency.py).
 *
 * Register layouts: Linux drivers/spi/spi-geni-qcom.c, drivers/soc/qcom/{qcom-geni-se,rpmh-rsc,
 * cmd-db}.c, drivers/clk/qcom/gcc-{sc7280,parrot}.c, drivers/pinctrl/qcom/pinctrl-{sc7280,parrot}.c,
 * drivers/input/touchscreen/{goodix_berlin_*,focaltech_touch/focaltech_core}.c, and each phone's
 * own device tree.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>

extern void hakios_tl(const char *format, ...) __printflike(1, 2);

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);

static vm_offset_t tlmm, gcc, se, rsc, cmd_db;

struct touch_hw {
	const char *name;
	vm_offset_t tlmm_phys, tlmm_size;
	unsigned pin_miso, pin_mosi, pin_clk, pin_cs, pin_spi_func;
	unsigned pin_int, pin_reset, pin_power_gpio;
	vm_offset_t cmd_db_phys, cmd_db_size;
	vm_offset_t rsc_phys, rsc_size;
	uint32_t tcs_offset;
	const char *rpmh_name;
	uint32_t rpmh_mv;
	bool avdd_on_rpmh;
	vm_offset_t gcc_phys, gcc_size;
	uint32_t gcc_vote;
	uint32_t vote_core_2x, vote_core, vote_m_ahb, vote_s_ahb, vote_se;
	uint32_t cbcr_m_ahb, cbcr_s_ahb, cbcr_se, rcg_cmd;
	vm_offset_t se_phys, se_size;
	uint32_t default_max_x, default_max_y;
	bool use_strap_detect;
};

static const struct touch_hw touch_redwood = {
	.name = "redwood",
	.tlmm_phys = 0x0f100000UL,
	.tlmm_size = 0x100000UL,
	.pin_miso = 52,
	.pin_mosi = 53,
	.pin_clk = 54,
	.pin_cs = 55,
	.pin_spi_func = 1,
	.pin_int = 81,
	.pin_reset = 105,
	.pin_power_gpio = 107,
	.cmd_db_phys = 0x80860000UL,
	.cmd_db_size = 0x20000UL,
	.rsc_phys = 0x18220000UL,
	.rsc_size = 0x10000UL,
	.tcs_offset = 0xd00,
	.rpmh_name = "ldoc2",
	.rpmh_mv = 1800,
	.avdd_on_rpmh = false,
	.gcc_phys = 0x00100000UL,
	.gcc_size = 0x60000UL,
	.gcc_vote = 0x52008,
	.vote_core_2x = 1u << 18,
	.vote_core = 1u << 19,
	.vote_m_ahb = 1u << 20,
	.vote_s_ahb = 1u << 21,
	.vote_se = 1u << 27,
	.cbcr_m_ahb = 0x18004,
	.cbcr_s_ahb = 0x18008,
	.cbcr_se = 0x185fc,
	.rcg_cmd = 0x18600,
	.se_phys = 0x00a94000UL,
	.se_size = 0x4000UL,
	.default_max_x = 10800,
	.default_max_y = 24000,
	.use_strap_detect = true,
};

static const struct touch_hw touch_mona = {
	.name = "mona",
	.tlmm_phys = 0x0f100000UL,
	.tlmm_size = 0x100000UL,
	.pin_miso = 10,
	.pin_mosi = 11,
	.pin_clk = 12,
	.pin_cs = 13,
	.pin_spi_func = 1,
	.pin_int = 65,
	.pin_reset = 131,
	.pin_power_gpio = 126,
	.cmd_db_phys = 0x80860000UL,
	.cmd_db_size = 0x20000UL,
	.rsc_phys = 0x17a20000UL,
	.rsc_size = 0x10000UL,
	.tcs_offset = 0xd00,
	.rpmh_name = "ldob28",
	.rpmh_mv = 3000,
	.avdd_on_rpmh = true,
	.gcc_phys = 0x00100000UL,
	.gcc_size = 0x80000UL,
	.gcc_vote = 0x62008,
	.vote_core_2x = 1u << 18,
	.vote_core = 1u << 19,
	.vote_m_ahb = 1u << 20,
	.vote_s_ahb = 1u << 21,
	.vote_se = 1u << 25,
	.cbcr_m_ahb = 0x28004,
	.cbcr_s_ahb = 0x28008,
	.cbcr_se = 0x283a8,
	.rcg_cmd = 0x283b0,
	.se_phys = 0x00a8c000UL,
	.se_size = 0x4000UL,
	.default_max_x = 19520,
	.default_max_y = 43392,
	.use_strap_detect = false,
};

static const struct touch_hw *hw = &touch_redwood;

static inline uint32_t
rd(vm_offset_t address)
{
	return *(volatile uint32_t *)address;
}

static inline void
wr(vm_offset_t address, uint32_t value)
{
	*(volatile uint32_t *)address = value;
}

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- boot framebuffer HUD (opt-in boot-arg touch_hud=1) ---------------------------------------- */

struct vc_info {
	unsigned int    v_height;
	unsigned int    v_width;
	unsigned int    v_depth;
	unsigned int    v_rowbytes;
	unsigned long   v_baseaddr;
	unsigned int    v_type;
	char            v_name[32];
	uint64_t        v_physaddr;
	unsigned int    v_rows;
	unsigned int    v_columns;
	unsigned int    v_rowscanbytes;
	unsigned int    v_scale;
	unsigned int    v_rotate;
	unsigned int    v_reserved[3];
};
extern struct vc_info vinfo;

#define HUD_MAX_LINES 36
#define HUD_MAX_COLS  40

static uint32_t hud_on;
static char hud_buf[HUD_MAX_LINES][HUD_MAX_COLS];
static unsigned hud_count;

static const uint8_t *
hud_glyph(char ch)
{
	struct g { char c; uint8_t r[7]; };
	static const struct g tab[] = {
		{' ', {0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
		{'0', {0x0e,0x11,0x13,0x15,0x19,0x11,0x0e}}, {'1', {0x04,0x0c,0x04,0x04,0x04,0x04,0x0e}},
		{'2', {0x0e,0x11,0x01,0x02,0x04,0x08,0x1f}}, {'3', {0x1f,0x02,0x04,0x02,0x01,0x11,0x0e}},
		{'4', {0x02,0x06,0x0a,0x12,0x1f,0x02,0x02}}, {'5', {0x1f,0x10,0x1e,0x01,0x01,0x11,0x0e}},
		{'6', {0x06,0x08,0x10,0x1e,0x11,0x11,0x0e}}, {'7', {0x1f,0x01,0x02,0x04,0x08,0x08,0x08}},
		{'8', {0x0e,0x11,0x11,0x0e,0x11,0x11,0x0e}}, {'9', {0x0e,0x11,0x11,0x0f,0x01,0x02,0x0c}},
		{'A', {0x0e,0x11,0x11,0x1f,0x11,0x11,0x11}}, {'B', {0x1e,0x11,0x11,0x1e,0x11,0x11,0x1e}},
		{'C', {0x0e,0x11,0x10,0x10,0x10,0x11,0x0e}}, {'D', {0x1c,0x12,0x11,0x11,0x11,0x12,0x1c}},
		{'E', {0x1f,0x10,0x10,0x1e,0x10,0x10,0x1f}}, {'F', {0x1f,0x10,0x10,0x1e,0x10,0x10,0x10}},
		{'G', {0x0e,0x11,0x10,0x17,0x11,0x11,0x0f}}, {'H', {0x11,0x11,0x11,0x1f,0x11,0x11,0x11}},
		{'I', {0x0e,0x04,0x04,0x04,0x04,0x04,0x0e}}, {'J', {0x07,0x02,0x02,0x02,0x02,0x12,0x0c}},
		{'K', {0x11,0x12,0x14,0x18,0x14,0x12,0x11}}, {'L', {0x10,0x10,0x10,0x10,0x10,0x10,0x1f}},
		{'M', {0x11,0x1b,0x15,0x15,0x11,0x11,0x11}}, {'N', {0x11,0x11,0x19,0x15,0x13,0x11,0x11}},
		{'O', {0x0e,0x11,0x11,0x11,0x11,0x11,0x0e}}, {'P', {0x1e,0x11,0x11,0x1e,0x10,0x10,0x10}},
		{'Q', {0x0e,0x11,0x11,0x11,0x15,0x12,0x0d}}, {'R', {0x1e,0x11,0x11,0x1e,0x14,0x12,0x11}},
		{'S', {0x0f,0x10,0x10,0x0e,0x01,0x01,0x1e}}, {'T', {0x1f,0x04,0x04,0x04,0x04,0x04,0x04}},
		{'U', {0x11,0x11,0x11,0x11,0x11,0x11,0x0e}}, {'V', {0x11,0x11,0x11,0x11,0x11,0x0a,0x04}},
		{'W', {0x11,0x11,0x11,0x15,0x15,0x1b,0x11}}, {'X', {0x11,0x11,0x0a,0x04,0x0a,0x11,0x11}},
		{'Y', {0x11,0x11,0x0a,0x04,0x04,0x04,0x04}}, {'Z', {0x1f,0x01,0x02,0x04,0x08,0x10,0x1f}},
		{':', {0x00,0x04,0x04,0x00,0x04,0x04,0x00}}, {'.', {0x00,0x00,0x00,0x00,0x00,0x04,0x04}},
		{'-', {0x00,0x00,0x00,0x1f,0x00,0x00,0x00}}, {'/', {0x01,0x02,0x02,0x04,0x08,0x08,0x10}},
		{'=', {0x00,0x00,0x1f,0x00,0x1f,0x00,0x00}}, {',', {0x00,0x00,0x00,0x00,0x00,0x04,0x08}},
		{'_', {0x00,0x00,0x00,0x00,0x00,0x00,0x1f}}, {'(', {0x02,0x04,0x08,0x08,0x08,0x04,0x02}},
		{')', {0x08,0x04,0x02,0x02,0x02,0x04,0x08}}, {'!', {0x04,0x04,0x04,0x04,0x04,0x00,0x04}},
		{'?', {0x0e,0x11,0x01,0x02,0x04,0x00,0x04}},
	};

	if (ch >= 'a' && ch <= 'z') {
		ch = (char)(ch - 'a' + 'A');
	}
	for (unsigned i = 0; i < sizeof(tab) / sizeof(tab[0]); i++) {
		if (tab[i].c == ch) {
			return tab[i].r;
		}
	}
	return tab[0].r;
}

static void
hud_draw(void)
{
	const unsigned scale = 5, line_h = 46, x0 = 40, y0 = 160;
	unsigned lines = hud_count < HUD_MAX_LINES ? hud_count + 1 : HUD_MAX_LINES;
	uint32_t box_x0 = 20, box_y0 = 140;
	uint32_t box_x1, box_y1, stride;
	volatile uint32_t *fb;

	if (!hud_on || vinfo.v_baseaddr == 0 || vinfo.v_depth != 32 ||
	    vinfo.v_width < 600 || vinfo.v_height < 800) {
		return;
	}
	fb = (volatile uint32_t *)vinfo.v_baseaddr;
	stride = vinfo.v_rowbytes / 4;
	box_x1 = vinfo.v_width - 20;
	box_y1 = box_y0 + 40 + lines * line_h;
	if (box_y1 > vinfo.v_height - 20) {
		box_y1 = vinfo.v_height - 20;
	}
	for (uint32_t y = box_y0; y < box_y1; y++) {
		volatile uint32_t *row = fb + (size_t)y * stride;
		for (uint32_t x = box_x0; x < box_x1; x++) {
			row[x] = 0xFF0A1020u;
		}
	}
	for (unsigned li = 0; li < lines; li++) {
		const char *s = hud_buf[li];
		uint32_t color = 0xFFFFFFFFu;
		uint32_t ly = y0 + li * line_h;

		if (!s[0]) {
			continue;
		}
		if (strncmp(s, "READY", 5) == 0 || strncmp(s, "CHIP ", 5) == 0 || strncmp(s, "IC ", 3) == 0) {
			color = 0xFF40FF60u;
		} else if (strncmp(s, "NO_", 3) == 0 || strnstr(s, "FAIL", HUD_MAX_COLS) != NULL ||
		    strnstr(s, "ERR", HUD_MAX_COLS) != NULL) {
			color = 0xFFFF5050u;
		}
		for (unsigned ci = 0; s[ci] && x0 + (ci + 1) * 6 * scale <= box_x1; ci++) {
			const uint8_t *g = hud_glyph(s[ci]);
			uint32_t cx = x0 + ci * 6 * scale;

			for (unsigned r = 0; r < 7; r++) {
				for (unsigned c = 0; c < 5; c++) {
					if (!(g[r] & (0x10u >> c))) {
						continue;
					}
					for (unsigned dy = 0; dy < scale; dy++) {
						uint32_t py = ly + r * scale + dy;
						if (py >= box_y1) {
							continue;
						}
						volatile uint32_t *row = fb + (size_t)py * stride + cx + c * scale;
						for (unsigned dx = 0; dx < scale; dx++) {
							row[dx] = color;
						}
					}
				}
			}
		}
	}
}

static void hud_log(const char *fmt, ...) __printflike(1, 2);
static void
hud_log(const char *fmt, ...)
{
	va_list ap;

	if (!hud_on) {
		return;
	}
	if (hud_count < HUD_MAX_LINES - 1) {
		va_start(ap, fmt);
		vsnprintf(hud_buf[hud_count], HUD_MAX_COLS, fmt, ap);
		va_end(ap);
		hud_count++;
		hud_draw();
	}
}

static void hud_set_live(const char *fmt, ...) __printflike(1, 2);
static void
hud_set_live(const char *fmt, ...)
{
	va_list ap;
	unsigned slot = hud_count < HUD_MAX_LINES - 1 ? hud_count : HUD_MAX_LINES - 1;

	if (!hud_on) {
		return;
	}
	va_start(ap, fmt);
	vsnprintf(hud_buf[slot], HUD_MAX_COLS, fmt, ap);
	va_end(ap);
	hud_draw();
}

/* ---- pins (TLMM) ------------------------------------------------------------------------------- */

#define GPIO_CFG(n)             (tlmm + 0x1000UL * (n))         /* [1:0] pull, [5:2] function, [8:6] drive, [9] output */
#define GPIO_IO(n)              (tlmm + 0x1000UL * (n) + 4)     /* bit 0 in, bit 1 out */
#define PULL_NONE               0
#define PULL_UP                 3

#define PIN_FOCALTECH_ID        68      /* FocalTech if this reads 0 ... */
#define PIN_GOODIX_ID           96      /* ... and this reads 1 (sm8350-kernel-OKX convention) */

static void
gpio_configure(unsigned pin, unsigned function, unsigned pull, unsigned ma, bool output)
{
	uint32_t cfg = pull | function << 2 | (ma / 2 - 1) << 6 | (output ? 1u << 9 : 0);

	if (hw == &touch_mona && (rd(GPIO_CFG(pin)) & (1u << 11))) {
		cfg |= 1u << 12;        /* egpio_present: keep egpio_enable set so APPS TLMM drives the pin */
	}
	wr(GPIO_CFG(pin), cfg);
}

static void
gpio_set(unsigned pin, bool high)
{
	wr(GPIO_IO(pin), high ? 2 : 0);
}

static bool
gpio_get(unsigned pin)
{
	return rd(GPIO_IO(pin)) & 1;
}

static void
gpio_output(unsigned pin, bool high, unsigned pull, unsigned ma)
{
	gpio_set(pin, high);            /* the level first, so that the pin never drives the wrong one */
	gpio_configure(pin, 0, pull, ma, true);
	gpio_set(pin, high);            /* re-apply after clearing egpio_enable on pins that boot in egpio mode */
}

/* ---- the I/O or analog supply (RPMh) ------------------------------------------------------------- */

#define TCS(reg)                (rsc + hw->tcs_offset + (reg))  /* command slot set 0, an "active" one */
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define MSGID_WRITE_4_BYTES     0x10008
#define MSGID_RESPONSE          0x100

#define VRM_VOLTAGE             0               /* a regulator's registers, from its address: millivolts */
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

struct cmd_db_slave {
	uint16_t id, header_offset, data_offset, count, version, reserved[3];
};
struct cmd_db_header {
	uint32_t version;
	uint8_t magic[4];
	struct cmd_db_slave slave[8];
	uint32_t checksum, reserved;
	uint8_t data[];
};
struct cmd_db_entry {
	char id[8];
	uint32_t priority[2];
	uint32_t address;
	uint16_t length, offset;
};

/* The RPMh address of a resource by its name in the command database the boot loader left; 0 = none. */
static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;
	char id[8] = { 0 };

	if (db->magic[0] != 0xdb || db->magic[1] != 0x30 || db->magic[2] != 0x03 || db->magic[3] != 0x0c) {
		printf("goodix: no command database (magic %02x %02x %02x %02x)\n", db->magic[0], db->magic[1], db->magic[2],
		    db->magic[3]);
		hud_log("CDB MAGIC %02X%02X%02X%02X", db->magic[0], db->magic[1], db->magic[2], db->magic[3]);
		return 0;
	}
	strlcpy(id, name, sizeof(id));
	for (unsigned s = 0; s < 8; s++) {
		const struct cmd_db_slave *slave = &db->slave[s];
		const struct cmd_db_entry *entry = (const struct cmd_db_entry *)(db->data + slave->header_offset);

		if (slave->id == 0 || slave->header_offset >= hw->cmd_db_size - 0x1000 || slave->count > 512) {
			continue;
		}
		for (unsigned i = 0; i < slave->count; i++) {
			if (memcmp(entry[i].id, id, sizeof(id)) == 0) {
				return entry[i].address;
			}
		}
	}
	return 0;
}

static bool
rpmh_wait(uint32_t reg, uint32_t mask, uint32_t value, const char *what)
{
	for (int i = 0; i < 2000; i++) {
		if ((rd(TCS(reg)) & mask) == value) {
			return true;
		}
		sleep_us(100);
	}
	printf("goodix: RPMh: timeout waiting for %s (register %#x = %#x)\n", what, reg, rd(TCS(reg)));
	return false;
}

/* Send up to three register writes to RPMh and wait until they are done. Handles RSC v2.7 and v3.0+. */
static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	uint32_t rsc_id = rd(rsc);
	bool v3 = ((rsc_id >> 16) & 0xff) >= 3;
	uint32_t off_wait = v3 ? 0x20 : 0x10;
	uint32_t off_ctrl = v3 ? 0x24 : 0x14;
	uint32_t off_status = v3 ? 0x28 : 0x18;
	uint32_t off_cmd_en = v3 ? 0x2c : 0x1c;
	uint32_t off_msgid = v3 ? 0x34 : 0x30;
	uint32_t off_addr = v3 ? 0x38 : 0x34;
	uint32_t off_data = v3 ? 0x3c : 0x38;
	uint32_t off_cmd_status = v3 ? 0x40 : 0x3c;
	uint32_t cmd_stride = v3 ? 24 : 20;
	const uint32_t ctrl_enable = 1u << 16, ctrl_trigger = 1u << 24;
	uint32_t irq_enable = rd(TCS(TCS_IRQ_ENABLE));
	uint32_t cs0, cs1, cs2;
	bool done;

	/* the slot set must be idle, and switched off the way the hardware wants it: trigger, then enable */
	for (int i = 0; rd(TCS(off_status)) == 0; i++) {
		if (i > 2000) {
			printf("goodix: RPMh: the command slots stay busy\n");
			return false;
		}
		sleep_us(100);
	}
	wr(TCS(off_ctrl), rd(TCS(off_ctrl)) & ~ctrl_trigger);
	wr(TCS(off_ctrl), rd(TCS(off_ctrl)) & ~ctrl_enable);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	for (unsigned i = 0; i < count; i++) {
		wr(TCS(off_msgid + cmd_stride * i), MSGID_WRITE_4_BYTES | MSGID_RESPONSE);
		wr(TCS(off_addr + cmd_stride * i), address[i]);
		wr(TCS(off_data + cmd_stride * i), data[i]);
	}
	wr(TCS(off_wait), (1u << count) - 1);
	wr(TCS(off_cmd_en), (1u << count) - 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable | 1);        /* the status bit follows the enable; the interrupt itself stays masked */
	wr(TCS(off_ctrl), ctrl_enable);
	wr(TCS(off_ctrl), ctrl_enable | ctrl_trigger);

	done = rpmh_wait(TCS_IRQ_STATUS, 1, 1, "the request");
	cs0 = count > 0 ? rd(TCS(off_cmd_status)) : 0;
	cs1 = count > 1 ? rd(TCS(off_cmd_status + cmd_stride)) : 0;
	cs2 = count > 2 ? rd(TCS(off_cmd_status + cmd_stride * 2)) : 0;
	hud_log("RPMH %s ST=%X IR=%X C=%X/%X/%X", done ? "OK" : "FAIL", rd(TCS(off_status)), rd(TCS(TCS_IRQ_STATUS)),
	    cs0, cs1, cs2);
	wr(TCS(off_ctrl), rd(TCS(off_ctrl)) & ~ctrl_trigger);
	wr(TCS(off_ctrl), rd(TCS(off_ctrl)) & ~ctrl_enable);
	wr(TCS(off_cmd_en), 0);
	wr(TCS(off_wait), 0);
	wr(TCS(TCS_IRQ_CLEAR), 1);
	wr(TCS(TCS_IRQ_ENABLE), irq_enable);
	return done;
}

/* one user of the operating system's command slots at a time: this driver, and hakios_rpmh_regulator_on() for others */
static LCK_GRP_DECLARE(rpmh_lck_grp, "hakios-rpmh");
static LCK_MTX_DECLARE(rpmh_lock, &rpmh_lck_grp);

static bool rpmh_regulator_on_locked(const char *name, uint32_t mv);

static bool
rpmh_regulator_on(const char *name, uint32_t mv)
{
	bool done;

	lck_mtx_lock(&rpmh_lock);
	done = rpmh_regulator_on_locked(name, mv);
	lck_mtx_unlock(&rpmh_lock);
	return done;
}

/*
 * For other drivers on mona (hakios.wifi.c: the WCN6750's supplies, which Android's btpower and
 * icnss2 switch on): a supply on through RPMh, the same way as the touch panel's. Maps mona's RSC
 * and command database itself if this driver has not started yet.
 */
bool
hakios_rpmh_regulator_on(const char *name, uint32_t mv)
{
	bool done;

	lck_mtx_lock(&rpmh_lock);
	if (rsc == 0 || cmd_db == 0) {
		hw = &touch_mona;
		rsc = ml_io_map(hw->rsc_phys, hw->rsc_size);
		cmd_db = ml_io_map_wcomb(hw->cmd_db_phys, hw->cmd_db_size);
	}
	done = rpmh_regulator_on_locked(name, mv);
	lck_mtx_unlock(&rpmh_lock);
	return done;
}

static bool
rpmh_regulator_on_locked(const char *name, uint32_t mv)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_MODE, base + VRM_ENABLE };
	uint32_t data[3] = { mv, VRM_MODE_LDO_HPM, 1 };
	uint32_t rsc_id = rd(rsc);
	bool v3 = ((rsc_id >> 16) & 0xff) >= 3;
	uint32_t off_ctrl = v3 ? 0x24 : 0x14, off_status = v3 ? 0x28 : 0x18;

	hud_log("RSC V%u.%u %s=%X", (rsc_id >> 16) & 0xff, (rsc_id >> 8) & 0xff, name, base);
	/* addresses of regulators ("VRM") have 4 in bits 19:16; anything else is not what we are looking for */
	if (base == 0 || (base >> 16 & 0xf) != 4) {
		printf("goodix: RPMh: no regulator \"%s\" (address %#x)\n", name, base);
		return false;
	}
	printf("goodix: RPMh: RSC v%u.%u, %s at %#x; slot status %#x, control %#x, irq enable %#x status %#x\n",
	    (rsc_id >> 16) & 0xff, (rsc_id >> 8) & 0xff, name, base, rd(TCS(off_status)), rd(TCS(off_ctrl)),
	    rd(TCS(TCS_IRQ_ENABLE)), rd(TCS(TCS_IRQ_STATUS)));
	if (!rpmh_write(address, data, 3)) {
		return false;
	}
	printf("goodix: RPMh supply \"%s\" on (%u mV)\n", name, mv);
	return true;
}

/* ---- clocks (GCC) -------------------------------------------------------------------------------- */

#define GCC_VOTE                (gcc + hw->gcc_vote)    /* the application processor's votes */
#define GCC_QUP1_M_AHB_CBCR     (gcc + hw->cbcr_m_ahb)  /* bit 31: the clock is off; bit 1: HW_CTL */
#define GCC_QUP1_S_AHB_CBCR     (gcc + hw->cbcr_s_ahb)
#define GCC_QUP1_SE_CBCR        (gcc + hw->cbcr_se)
#define GCC_QUP1_SE_CMD         (gcc + hw->rcg_cmd)     /* bit 0: take the new configuration */
#define GCC_QUP1_SE_CFG         (gcc + hw->rcg_cmd + 0x04)      /* [4:0] 2*divider-1, [10:8] source, [13:12] mode */
#define GCC_QUP1_SE_DFSR        (gcc + hw->rcg_cmd + 0x14)      /* bit 0: the engine chooses among preset rates itself */
#define GCC_QUP1_SE_PERF_CFG(l) (gcc + hw->rcg_cmd + 0x1c + 4 * (l))
#define GCC_QUP1_SE_PERF_M(l)   (gcc + hw->rcg_cmd + 0x5c + 4 * (l))
#define GCC_QUP1_SE_PERF_N(l)   (gcc + hw->rcg_cmd + 0x9c + 4 * (l))
#define CLOCK_OFF               (1u << 31)
#define XO_HZ                   19200000

static inline bool
cbcr_off(uint32_t val)
{
	return (val & CLOCK_OFF) && !(val & 2u);
}

static uint32_t se_source_hz, se_clock_select;

static uint32_t
rcg_rate(uint32_t cfg, uint32_t m, uint32_t not_n_minus_m)
{
	static const uint32_t parent[8] = { XO_HZ, 600000000, 0, 0, 0, 0, 300000000, 0 };
	uint64_t hz = parent[cfg >> 8 & 7];
	uint32_t divider = cfg & 0x1f, mode = cfg >> 12 & 3;

	if (divider) {
		hz = hz * 2 / (divider + 1);
	}
	if (mode) {
		uint32_t n = (~not_n_minus_m & 0xffff) + (m & 0xffff);

		if (n) {
			hz = hz * (m & 0xffff) / n;
		}
	}
	return (uint32_t)hz;
}

static bool
clocks_on(void)
{
	wr(GCC_VOTE, rd(GCC_VOTE) | hw->vote_core_2x | hw->vote_core | hw->vote_m_ahb | hw->vote_s_ahb);
	if (rd(GCC_QUP1_SE_DFSR) & 1) {
		/* preset rates: the lowest that is at least 4 MHz */
		for (uint32_t level = 0; level < 8; level++) {
			uint32_t hz = rcg_rate(rd(GCC_QUP1_SE_PERF_CFG(level)), rd(GCC_QUP1_SE_PERF_M(level)),
			    rd(GCC_QUP1_SE_PERF_N(level)));

			if (hz >= 4000000 && (se_source_hz == 0 || hz < se_source_hz)) {
				se_source_hz = hz;
				se_clock_select = level;
			}
		}
		if (se_source_hz == 0) {
			printf("goodix: no usable preset clock rate\n");
			hud_log("CLK FAIL NO DFS RATE");
			return false;
		}
	} else {
		/* the crystal, undivided: nothing else has to be running */
		wr(GCC_QUP1_SE_CFG, (rd(GCC_QUP1_SE_CFG) & ~0x371fu) | 1);
		wr(GCC_QUP1_SE_CMD, rd(GCC_QUP1_SE_CMD) | 1);
		for (int i = 0; i < 500 && (rd(GCC_QUP1_SE_CMD) & 1); i++) {
			sleep_us(10);
		}
		if (rd(GCC_QUP1_SE_CMD) & 1) {
			printf("goodix: the serial engine's clock does not take its configuration (%#x)\n", rd(GCC_QUP1_SE_CMD));
			hud_log("CLK FAIL CMD=%X", rd(GCC_QUP1_SE_CMD));
			return false;
		}
		se_source_hz = XO_HZ;
		se_clock_select = 0;
	}
	wr(GCC_VOTE, rd(GCC_VOTE) | hw->vote_se);
	for (int i = 0; i < 1000; i++) {
		if (!cbcr_off(rd(GCC_QUP1_M_AHB_CBCR)) && !cbcr_off(rd(GCC_QUP1_S_AHB_CBCR)) &&
		    !(rd(GCC_QUP1_SE_CBCR) & CLOCK_OFF)) {
			hud_log("CLK OK HZ=%u S=%u CB=%X", se_source_hz, se_clock_select, rd(GCC_QUP1_SE_CBCR));
			return true;
		}
		sleep_us(10);
	}
	printf("goodix: clocks stay off: %#x %#x %#x\n", rd(GCC_QUP1_M_AHB_CBCR), rd(GCC_QUP1_S_AHB_CBCR),
	    rd(GCC_QUP1_SE_CBCR));
	hud_log("CLK FAIL %X %X %X", rd(GCC_QUP1_M_AHB_CBCR), rd(GCC_QUP1_S_AHB_CBCR), rd(GCC_QUP1_SE_CBCR));
	return false;
}

/* ---- SPI through the serial engine (GENI) ---------------------------------------------------------- */
#define GENI_FORCE_DEFAULT      (se + 0x020)
#define GENI_OUTPUT_CTRL        (se + 0x024)
#define GENI_CGC_CTRL           (se + 0x028)
#define GENI_STATUS             (se + 0x040)    /* bit 0: a command is running */
#define GENI_SER_M_CLK_CFG      (se + 0x048)    /* bit 0 enable, [15:4] divider */
#define GENI_IF_DISABLE_RO      (se + 0x064)    /* bit 0: no FIFO interface */
#define GENI_FW_REVISION_RO     (se + 0x068)    /* [15:8] protocol: 1 = SPI */
#define GENI_CLK_SEL            (se + 0x07c)
#define SPI_CPHA                (se + 0x224)
#define SPI_LOOPBACK            (se + 0x22c)
#define SPI_CPOL                (se + 0x230)
#define SPI_DEMUX_OUTPUT_INV    (se + 0x24c)
#define SPI_DEMUX_SEL           (se + 0x250)
#define GENI_BYTE_GRAN          (se + 0x254)
#define GENI_DMA_MODE_EN        (se + 0x258)
#define SPI_TRANS_CFG           (se + 0x25c)
#define GENI_TX_PACKING_CFG0    (se + 0x260)
#define GENI_TX_PACKING_CFG1    (se + 0x264)
#define SPI_WORD_LEN            (se + 0x268)
#define SPI_TX_TRANS_LEN        (se + 0x26c)
#define SPI_RX_TRANS_LEN        (se + 0x270)
#define SPI_DELAY_COUNTERS      (se + 0x278)
#define GENI_RX_PACKING_CFG0    (se + 0x284)
#define GENI_RX_PACKING_CFG1    (se + 0x288)
#define GENI_M_CMD0             (se + 0x600)    /* [31:27] operation */
#define GENI_M_CMD_CTRL         (se + 0x604)    /* bit 2 cancel, bit 1 abort */
#define GENI_M_IRQ_STATUS       (se + 0x610)
#define GENI_M_IRQ_EN           (se + 0x614)
#define GENI_M_IRQ_CLEAR        (se + 0x618)
#define GENI_S_IRQ_CLEAR        (se + 0x648)
#define GENI_TX_FIFO            (se + 0x700)
#define GENI_RX_FIFO            (se + 0x780)
#define GENI_TX_FIFO_STATUS     (se + 0x800)    /* [27:0] words */
#define GENI_RX_FIFO_STATUS     (se + 0x804)    /* bit 31 last, [30:28] bytes of the last word, [24:0] words */
#define GENI_TX_WATERMARK       (se + 0x80c)
#define GENI_RX_WATERMARK       (se + 0x810)
#define GENI_RX_RFR_WATERMARK   (se + 0x814)
#define GENI_IOS                (se + 0x908)
#define SE_DMA_TX_IRQ_CLR       (se + 0xc44)
#define SE_DMA_RX_IRQ_CLR       (se + 0xd44)
#define SE_GSI_EVENT_EN         (se + 0xe18)
#define SE_IRQ_EN               (se + 0xe1c)
#define SE_HW_PARAM_0           (se + 0xe24)    /* [21:16] FIFO depth in words */
#define SE_DMA_GENERAL_CFG      (se + 0xe30)

#define M_CMD_DONE              (1u << 0)
#define M_CMD_CANCEL            (1u << 4)
#define M_CMD_ABORT             (1u << 5)
#define M_ERRORS                ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 24) | (1u << 25) | (1u << 28) | (1u << 29))
#define SPI_FULL_DUPLEX         (3u << 27)
#define SPI_TX_RX               (7u << 27)
#define SPI_FRAGMENTATION       (1u << 2)
#define SPI_CS_ASSERT           (8u << 27)
#define SPI_CS_DEASSERT         (9u << 27)

static uint32_t fifo_depth;
static bool geni_manual_cs;
static uint32_t geni_spi_op = SPI_FULL_DUPLEX;

/* 0 = ready; otherwise why the engine cannot be used */
static const char *
geni_spi_init(uint32_t hz)
{
	uint32_t divider;

	if ((rd(GENI_FW_REVISION_RO) >> 8 & 0xff) != 1) {
		return "the serial engine has no SPI firmware";
	}
	if (rd(GENI_IF_DISABLE_RO) & 1) {
		return "the serial engine's FIFO interface is disabled";
	}
	fifo_depth = rd(SE_HW_PARAM_0) >> 16 & 0x3f;
	if (fifo_depth < 4) {
		return "the serial engine reports no FIFO";
	}
	wr(SE_GSI_EVENT_EN, 0);
	wr(GENI_M_IRQ_CLEAR, 0xffffffff);
	wr(GENI_S_IRQ_CLEAR, 0xffffffff);
	wr(SE_DMA_TX_IRQ_CLR, 0xffffffff);
	wr(SE_DMA_RX_IRQ_CLR, 0xffffffff);
	wr(GENI_CGC_CTRL, rd(GENI_CGC_CTRL) | 0x7f);
	wr(SE_DMA_GENERAL_CFG, rd(SE_DMA_GENERAL_CFG) | 0xf);
	wr(GENI_OUTPUT_CTRL, 0x7f);
	wr(GENI_FORCE_DEFAULT, 1);
	wr(GENI_DMA_MODE_EN, rd(GENI_DMA_MODE_EN) & ~1u);
	wr(GENI_RX_WATERMARK, fifo_depth - 3);
	wr(GENI_RX_RFR_WATERMARK, fifo_depth - 2);
	wr(GENI_TX_WATERMARK, 0);
	/* the status bits we poll follow these enables; the interrupt itself stays masked at the GIC */
	wr(SE_IRQ_EN, rd(SE_IRQ_EN) | 0xf);
	wr(GENI_M_IRQ_EN, rd(GENI_M_IRQ_EN) | 0x7fc0007f);

	/* mode 0, chip select 0, 8 bits, most significant first, four bytes in a FIFO word */
	wr(SPI_LOOPBACK, 0);
	wr(SPI_DEMUX_SEL, 0);
	wr(SPI_CPHA, 0);
	wr(SPI_CPOL, 0);
	wr(SPI_DEMUX_OUTPUT_INV, 0);
	wr(SPI_TRANS_CFG, rd(SPI_TRANS_CFG) & ~2u);
	wr(SPI_DELAY_COUNTERS, 0);
	wr(GENI_TX_PACKING_CFG0, 0x0007f8fe);
	wr(GENI_TX_PACKING_CFG1, 0x000ffefe);
	wr(GENI_RX_PACKING_CFG0, 0x0007f8fe);
	wr(GENI_RX_PACKING_CFG1, 0x000ffefe);
	wr(GENI_BYTE_GRAN, 0);
	wr(SPI_WORD_LEN, 8 - 4);

	divider = (se_source_hz + hz - 1) / hz;
	wr(GENI_CLK_SEL, se_clock_select & 7);
	wr(GENI_SER_M_CLK_CFG, (divider ? divider : 1) << 4 | 1);
	return NULL;
}

static void
geni_drain(uint8_t *rx, uint32_t length, uint32_t *received)
{
	uint32_t status = rd(GENI_RX_FIFO_STATUS), words = status & 0x01ffffff, bytes = words * 4;

	if (status & 0x80000000u) {
		uint32_t valid = status >> 28 & 7;

		if (valid && valid < 4) {
			bytes -= 4 - valid;
		}
	}
	for (uint32_t i = 0; i < words; i++) {
		uint32_t word = rd(GENI_RX_FIFO);

		for (int j = 0; j < 4 && bytes; j++, bytes--) {
			if (*received < length) {
				if (rx) {
					rx[*received] = (uint8_t)(word >> (8 * j));
				}
				(*received)++;
			}
		}
	}
}

static void
geni_recover(void)
{
	wr(GENI_M_CMD_CTRL, 1u << 2);
	for (int i = 0; i < 2000 && !(rd(GENI_M_IRQ_STATUS) & M_CMD_CANCEL); i++) {
		sleep_us(100);
	}
	if (!(rd(GENI_M_IRQ_STATUS) & M_CMD_CANCEL)) {
		wr(GENI_M_CMD_CTRL, 1u << 1);
		for (int i = 0; i < 2000 && !(rd(GENI_M_IRQ_STATUS) & M_CMD_ABORT); i++) {
			sleep_us(100);
		}
	}
	for (int i = 0; i < 64 && (rd(GENI_RX_FIFO_STATUS) & 0x01ffffff); i++) {
		(void)rd(GENI_RX_FIFO);
	}
	wr(GENI_M_IRQ_CLEAR, 0xffffffff);
}

static bool
geni_cs_cmd(uint32_t cmd)
{
	uint32_t status = 0;
	uint64_t deadline;

	for (int i = 0; rd(GENI_STATUS) & 1; i++) {
		if (i > 500) {
			geni_recover();
			break;
		}
		sleep_us(100);
	}
	wr(GENI_M_IRQ_CLEAR, 0xffffffff);
	wr(GENI_M_CMD0, cmd);
	clock_interval_to_deadline(50, NSEC_PER_MSEC, &deadline);
	while (mach_absolute_time() < deadline) {
		status = rd(GENI_M_IRQ_STATUS);
		if (status & M_ERRORS) {
			wr(GENI_M_IRQ_CLEAR, status);
			geni_recover();
			return false;
		}
		if (status & M_CMD_DONE) {
			wr(GENI_M_IRQ_CLEAR, status);
			return true;
		}
		sleep_us(10);
	}
	geni_recover();
	return false;
}

/* One transfer with the chip selected throughout: `length` bytes out (zeros without tx) and as many in. */
static bool
geni_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	static unsigned complaints;
	uint32_t sent = 0, received = 0, status = 0;
	uint64_t deadline;

	if (geni_manual_cs && !geni_cs_cmd(SPI_CS_ASSERT)) {
		geni_cs_cmd(SPI_CS_DEASSERT);
		return false;
	}
	for (int i = 0; rd(GENI_STATUS) & 1; i++) {
		if (i > 2000) {
			geni_recover();
			break;
		}
		sleep_us(100);
	}
	wr(GENI_M_IRQ_CLEAR, 0xffffffff);
	wr(SPI_TX_TRANS_LEN, length);
	wr(SPI_RX_TRANS_LEN, length);
	wr(GENI_M_CMD0, geni_manual_cs ? (geni_spi_op | SPI_FRAGMENTATION) : geni_spi_op);
	clock_interval_to_deadline(200, NSEC_PER_MSEC, &deadline);
	while (mach_absolute_time() < deadline) {
		while (sent < length && (rd(GENI_TX_FIFO_STATUS) & 0x0fffffff) + 1 < fifo_depth) {
			uint32_t word = 0;

			for (int j = 0; j < 4 && sent < length; j++, sent++) {
				word |= (uint32_t)(tx ? tx[sent] : 0) << (8 * j);
			}
			wr(GENI_TX_FIFO, word);
		}
		status = rd(GENI_M_IRQ_STATUS);
		geni_drain(rx, length, &received);
		if (status & M_ERRORS) {
			break;
		}
		if (status & M_CMD_DONE) {
			geni_drain(rx, length, &received);
			wr(GENI_M_IRQ_CLEAR, status);
			if (received == length) {
				if (geni_manual_cs) {
					geni_cs_cmd(SPI_CS_DEASSERT);
				}
				return true;
			}
			break;
		}
	}
	if (complaints++ < 8) {
		printf("goodix: SPI transfer of %u bytes failed: status %#x, sent %u, received %u\n", length, status, sent,
		    received);
	}
	geni_recover();
	if (geni_manual_cs) {
		geni_cs_cmd(SPI_CS_DEASSERT);
	}
	return false;
}

static void
geni_loopback_test(void)
{
	static const uint8_t pat[4] = { 0xa5, 0x5a, 0xf1, 0x14 };
	uint8_t rx[4] = { 0 };
	bool ok;

	wr(SPI_LOOPBACK, 1);
	ok = geni_transfer(pat, rx, sizeof(pat));
	wr(SPI_LOOPBACK, 0);
	hud_log("LBK %s %02X%02X%02X%02X",
	    ok && memcmp(pat, rx, sizeof(pat)) == 0 ? "OK" : "FAIL",
	    rx[0], rx[1], rx[2], rx[3]);
}

/* ---- SPI by hand, on the same pins ----------------------------------------------------------------- */

static unsigned bitbang_in, bitbang_out;

static void
bitbang_init(void)
{
	gpio_output(hw->pin_cs, true, PULL_NONE, 6);
	gpio_output(hw->pin_clk, false, PULL_NONE, 6);
	gpio_output(bitbang_out, false, PULL_NONE, 6);
	gpio_configure(bitbang_in, 0, PULL_NONE, 2, false);
}

static bool
bitbang_transfer(const uint8_t *tx, uint8_t *rx, uint32_t length)
{
	gpio_set(hw->pin_cs, false);
	sleep_us(2);
	for (uint32_t i = 0; i < length; i++) {
		uint8_t out = tx ? tx[i] : 0, in = 0;

		for (int bit = 7; bit >= 0; bit--) {
			gpio_set(bitbang_out, out >> bit & 1);
			sleep_us(1);
			gpio_set(hw->pin_clk, true);
			sleep_us(1);
			in = (uint8_t)(in << 1 | gpio_get(bitbang_in));
			gpio_set(hw->pin_clk, false);
		}
		if (rx) {
			rx[i] = in;
		}
	}
	sleep_us(2);
	gpio_set(hw->pin_cs, true);
	sleep_us(2);
	return true;
}

static bool (*spi_transfer)(const uint8_t *tx, uint8_t *rx, uint32_t length);

/* ---- the Goodix chip ------------------------------------------------------------------------------- */

#define GOODIX_FW_VERSION       0x10014         /* 28 bytes */
#define GOODIX_IC_INFO          0x10070         /* a 16-bit length, then that many bytes */
#define GOODIX_MAX_READ         2048
#define GOODIX_MAX_TOUCHES      10
#define GOODIX_STATUS_TOUCH     0x80
#define GOODIX_STATUS_REQUEST   0x40
#define GOODIX_REQUEST_RESET    3

static uint8_t spi_tx[8 + GOODIX_MAX_READ], spi_rx[8 + GOODIX_MAX_READ];
static uint32_t touch_address, command_address;
static const char *report_rate = "240";        /* what the status line says (touch_rate=480) */
static uint32_t max_x = 10800, max_y = 24000;   /* the device tree's; the chip may say otherwise */

static bool
goodix_read(uint32_t address, uint8_t *data, uint32_t length)
{
	if (length > GOODIX_MAX_READ) {
		return false;
	}
	spi_tx[0] = 0xf1;
	spi_tx[1] = (uint8_t)(address >> 24);
	spi_tx[2] = (uint8_t)(address >> 16);
	spi_tx[3] = (uint8_t)(address >> 8);
	spi_tx[4] = (uint8_t)address;
	spi_tx[5] = spi_tx[6] = spi_tx[7] = 0xff;
	memset(spi_tx + 8, 0, length);
	if (!spi_transfer(spi_tx, spi_rx, 8 + length)) {
		return false;
	}
	memcpy(data, spi_rx + 8, length);
	return true;
}

static bool
goodix_write(uint32_t address, const uint8_t *data, uint32_t length)
{
	if (length > GOODIX_MAX_READ) {
		return false;
	}
	spi_tx[0] = 0xf0;
	spi_tx[1] = (uint8_t)(address >> 24);
	spi_tx[2] = (uint8_t)(address >> 16);
	spi_tx[3] = (uint8_t)(address >> 8);
	spi_tx[4] = (uint8_t)address;
	memcpy(spi_tx + 5, data, length);
	return spi_transfer(spi_tx, NULL, 5 + length);
}

/* The chip's blocks end in the 16-bit sum of their bytes; all zeros or all ones is no answer at all. */
static bool
goodix_checksum_ok(const uint8_t *data, uint32_t length)
{
	uint32_t sum = 0;
	bool blank = true;

	if (length < 2) {
		return false;
	}
	for (uint32_t i = 0; i < length - 2; i++) {
		sum += data[i];
		blank &= data[i] == 0 || data[i] == 0xff;
	}
	return !blank && (uint16_t)sum == (uint16_t)(data[length - 2] | data[length - 1] << 8);
}

static uint16_t
le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t
le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

static void
touch_reset(void)
{
	gpio_set(hw->pin_reset, false);
	sleep_ms(10);
	gpio_set(hw->pin_reset, true);
	sleep_ms(120);
}

/* Is the chip there and running its firmware? Finds where it keeps the touch report. */
static bool
goodix_probe(const char *tag, bool verbose)
{
	static uint8_t info[GOODIX_MAX_READ];
	uint8_t version[28];
	uint32_t length, offset;

	if (!goodix_read(GOODIX_FW_VERSION, version, sizeof(version))) {
		hud_log("PRO %s READ FAIL", tag);
		return false;
	}
	if (!goodix_checksum_ok(version, sizeof(version))) {
		hud_log("VER %s %02X%02X%02X%02X %02X%02X%02X%02X", tag, version[0], version[1], version[2],
		    version[3], version[4], version[5], version[6], version[7]);
		if (verbose) {
			printf("goodix: no valid firmware version: %02x %02x %02x %02x %02x %02x %02x %02x ... %02x %02x\n",
			    version[0], version[1], version[2], version[3], version[4], version[5], version[6], version[7],
			    version[26], version[27]);
		}
		return false;
	}
	printf("goodix: chip \"%.6s\", firmware \"%.8s\" %02x.%02x.%02x.%02x, sensor %u\n", (const char *)version,
	    (const char *)version + 10, version[18], version[19], version[20], version[21], version[23]);
	hud_log("CHIP %s %.6s %02X.%02X", tag, (const char *)version, version[18], version[19]);

	if (!goodix_read(GOODIX_IC_INFO, info, 2)) {
		hud_log("IC %s READ2 FAIL", tag);
		return false;
	}
	length = le16(info);
	if (length < 40 || length >= GOODIX_MAX_READ || !goodix_read(GOODIX_IC_INFO, info, length) ||
	    !goodix_checksum_ok(info, length)) {
		printf("goodix: bad chip description (length %u)\n", length);
		hud_log("IC %s FAIL LEN=%u", tag, length);
		return false;
	}
	/* the length, the version (16 bytes), the features (10), four counts, then five lists of 16-bit numbers */
	offset = 2 + 16 + 10 + 4;
	for (int i = 0; i < 5; i++) {
		if (offset >= length) {
			return false;
		}
		offset += 1 + 2u * info[offset];
	}
	if (offset + 48 + 2 > length) {
		printf("goodix: chip description too short (%u, lists end at %u)\n", length, offset);
		return false;
	}
	touch_address = le32(info + offset + 44);
	command_address = le32(info + offset + 0);      /* (the "misc" part: the command buffer comes first) */
	if (offset + 122 + 20 + 2 <= length) {
		uint16_t x = le16(info + offset + 122 + 16), y = le16(info + offset + 122 + 18);

		if (x && y) {
			max_x = x;
			max_y = y;
		}
	}
	printf("goodix: touch report at %#x, coordinates up to %u x %u\n", touch_address, max_x, max_y);
	hud_log("IC LEN=%u TA=%X %uX%u", length, touch_address, max_x, max_y);
	return touch_address != 0;
}

/*
 * A command to the chip (Android's brl_send_cmd(): goodix_brl_hw.c of the phone's kernel): sixteen
 * bytes at the command address -- state, acknowledgement, length, command, its data, and the sum of
 * the bytes from the length on -- then the acknowledgement looked for, 0x80 when done.
 */
#define GOODIX_CMD_HIGH_RATE    0xc0            /* data 1: report 480 times a second instead of 240 (Xiaomi's game mode) */
#define GOODIX_ACK_OK           0x80
#define GOODIX_ACK_BUSY         0x02

static bool
goodix_command(uint8_t command, uint8_t data)
{
	uint8_t buffer[16], answer[16];
	uint32_t sum;

	if (command_address == 0) {
		return false;
	}
	memset(buffer, 0, sizeof(buffer));
	buffer[2] = 5;
	buffer[3] = command;
	buffer[4] = data;
	sum = buffer[2] + buffer[3] + buffer[4];
	buffer[5] = (uint8_t)sum;
	buffer[6] = (uint8_t)(sum >> 8);
	for (int attempt = 0; attempt < 6; attempt++) {
		if (!goodix_write(command_address, buffer, sizeof(buffer))) {
			return false;
		}
		for (int look = 0; look < 6; look++) {
			if (!goodix_read(command_address, answer, sizeof(answer))) {
				return false;
			}
			if (answer[1] == GOODIX_ACK_OK) {
				return true;
			}
			sleep_ms(1);
			if (answer[1] != GOODIX_ACK_BUSY && answer[1] != 0) {
				break;
			}
		}
	}
	return false;
}

/* What has been seen so far: said once a minute, so that the end of the log always tells. */
static struct {
	uint32_t polls, reports, touches, bad, last_x, last_y;
} seen;

static uint64_t micros_now(void);
static uint64_t finger_seen_at;         /* micros_now() of the last report with a finger in it */

/* Which fingers were down in the last report, and where. */
static struct {
	bool down, seen;
	uint32_t x, y;
} contact[GOODIX_MAX_TOUCHES];
static uint32_t flip;           /* boot-arg touch_flip: 1 = mirror left-right, 2 = mirror top-bottom */

static void
goodix_report(const uint8_t *touches, uint32_t count)
{
	static unsigned shown;

	for (int i = 0; i < GOODIX_MAX_TOUCHES; i++) {
		contact[i].seen = false;
	}
	for (uint32_t i = 0; i < count; i++) {
		const uint8_t *t = touches + 8 * i;
		uint32_t id = t[0] >> 4, kind = t[0] & 0xf;
		uint32_t x = le16(t + 2), y = le16(t + 4);

		if (id >= GOODIX_MAX_TOUCHES || kind == 1 || kind == 3) {       /* 1 and 3: a stylus */
			continue;
		}
		if (shown < 40) {
			shown++;
			printf("goodix: finger %u at %u, %u (of %u x %u)\n", id, x, y, max_x, max_y);
		}
		seen.touches++;
		seen.last_x = x;
		seen.last_y = y;
		x = x >= max_x ? 65535 : x * 65535 / max_x;
		y = y >= max_y ? 65535 : y * 65535 / max_y;
		if (flip & 1) {
			x = 65535 - x;
		}
		if (flip & 2) {
			y = 65535 - y;
		}
		contact[id].seen = true;
		finger_seen_at = micros_now();
		if (!contact[id].down) {
			hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
		} else if (contact[id].x != x || contact[id].y != y) {
			hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
		}
		contact[id].down = true;
		contact[id].x = x;
		contact[id].y = y;
	}
	/* a finger that is no longer in the report has lifted */
	for (uint32_t id = 0; id < GOODIX_MAX_TOUCHES; id++) {
		if (contact[id].down && !contact[id].seen) {
			contact[id].down = false;
			hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
		}
	}
}

/* Read the report if there is one, and tell the chip it has been read. */
static struct {
	uint32_t failed, zero, retried, dumped, mended, dumped_raw;
} zero_stats;
static uint32_t touch_dump;
static uint32_t touch_follow = 1;       /* boot-arg touch_follow=0: only the line and the idle look */
static bool poll_line_low;              /* (this look was for the line, not the 80 ms one) */
static uint32_t touch_retry_us = 0;     /* boot-arg touch_retry_us: a second look so long after a status of 0 (12-13: never found one) */

static void
goodix_poll(void)
{
	static uint8_t report[8 + 8 * GOODIX_MAX_TOUCHES + 2];
	static unsigned bad;
	const uint8_t zero = 0;
	const uint32_t first = 8 + 8 * 2 + 2;           /* the header and two fingers: all there is, most of the time */
	uint32_t count;

	seen.polls++;
	if (!goodix_read(touch_address, report, first)) {
		zero_stats.failed++;
		return;
	}
	/*
	 * mona (GT9916 on the serial engine, 12-13): the first bit after the dummy bytes -- the top bit of the status, the
	 * "touch" flag 0x80 -- is often read as 0 (the headers' checksums add up only with it set: "00 02 00 00 00 00 82 00"
	 * is 0x80 + 0x02 = 0x82). Nine reports in ten were thrown away as "nothing there": iOS got 8 positions a second
	 * of a swipe. The header's checksum says which it was: the bit is put back only where that makes it right.
	 */
	if ((report[0] & 0x80) == 0 && !goodix_checksum_ok(report, 8)) {
		report[0] |= 0x80;
		if (goodix_checksum_ok(report, 8)) {
			zero_stats.mended++;
		} else {
			report[0] &= 0x7f;
		}
	}
	if (touch_dump != 0 && zero_stats.dumped_raw < touch_dump && poll_line_low) {
		/* boot-arg touch_dump=N: the first N reports raw (12-13: what a swipe gives on mona) */
		zero_stats.dumped_raw++;
		printf("goodix: raw %02x %02x %02x %02x %02x %02x %02x %02x | %02x %02x %02x %02x %02x %02x %02x %02x | %02x %02x %02x %02x "
		    "%02x %02x %02x %02x | %02x %02x\n", report[0], report[1], report[2], report[3], report[4], report[5], report[6],
		    report[7], report[8], report[9], report[10], report[11], report[12], report[13], report[14], report[15], report[16],
		    report[17], report[18], report[19], report[20], report[21], report[22], report[23], report[24], report[25]);
	}
	if (report[0] == 0 && touch_retry_us != 0) {
		/* (mona 12-13: most reads while the line is low found no report: the data may follow the line by a moment) */
		zero_stats.zero++;
		if (zero_stats.dumped < 12) {
			zero_stats.dumped++;
			printf("goodix: line low, status 0: %02x %02x %02x %02x %02x %02x %02x %02x\n", report[0], report[1], report[2],
			    report[3], report[4], report[5], report[6], report[7]);
		}
		delay_for_interval(touch_retry_us, NSEC_PER_USEC);
		if (!goodix_read(touch_address, report, first)) {
			zero_stats.failed++;
			return;
		}
		zero_stats.retried += report[0] != 0;
	}
	if (report[0] == 0) {
		return;
	}
	seen.reports++;
	count = report[2] & 0xf;
	if ((report[0] & GOODIX_STATUS_TOUCH) && count > 2 && count <= GOODIX_MAX_TOUCHES &&
	    !goodix_read(touch_address + 8, report + 8, 8 * count + 2)) {
		return;
	}
	goodix_write(touch_address, &zero, 1);
	if (!goodix_checksum_ok(report, 8)) {
		seen.bad++;
		if (bad++ < 8) {
			printf("goodix: bad report header: %02x %02x %02x %02x %02x %02x %02x %02x\n", report[0], report[1],
			    report[2], report[3], report[4], report[5], report[6], report[7]);
		}
		return;
	}
	if (report[0] & GOODIX_STATUS_REQUEST) {
		if ((report[2] & 0xf) == GOODIX_REQUEST_RESET || report[2] == GOODIX_REQUEST_RESET) {
			printf("goodix: the chip asks to be reset\n");
			touch_reset();
		}
		return;
	}
	if (!(report[0] & GOODIX_STATUS_TOUCH)) {
		return;
	}
	if (count > GOODIX_MAX_TOUCHES || (count && !goodix_checksum_ok(report + 8, count * 8 + 2))) {
		seen.bad++;
		if (bad++ < 8) {
			printf("goodix: bad report (%u touches)\n", count);
		}
		return;
	}
	goodix_report(report + 8, count);
}

/* ---- the FocalTech FT3680 chip --------------------------------------------------------------------- */

/*
 * FTS 5.x SPI framing from sm8350-kernel-OKX drivers/input/touchscreen/focaltech_3680/
 * focaltech_spi.c (verbatim):
 *   TX[0] = register address (writebuf[0] / cmd[0])
 *   TX[1] = FOCALTECH_READ_CTRL (0xA0 = READ_CMD, CRC_EN set) or FOCALTECH_WRITE_CTRL (0x00)
 *   TX[2..3] = data length BE (for read: datalen; for write: writelen - 1)
 *   TX[4..6] = three dummy bytes (SPI_DUMMY_BYTE)
 *   TX[7..7+len-1] = write data (empty on read; chip drives MISO here)
 *   TX[last-1..last] = CRC-16/Kermit of the data bytes, little-endian (only when READ_CMD or
 *                     when a vendor WRITE op needs CRC; vendor WRITE_CMD = 0x00 has no CRC)
 * SPI_HEADER_LENGTH = 4 + SPI_DUMMY_BYTE = 7.
 */
#define FOCALTECH_READ_CTRL         0xa0		/* READ_CMD = 0x80 | DATA_CRC_EN(0x20) */
#define FOCALTECH_WRITE_CTRL        0x00		/* WRITE_CMD, no CRC on TX */
#define FOCALTECH_CHIP_ID_H         0xa3
#define FOCALTECH_CHIP_ID_L         0x9f
#define FOCALTECH_TOUCH_DATA        0x01		/* the touch report lives at this address */
#define FOCALTECH_MAX_TOUCHES       10
#define FOCALTECH_TOUCH_REPORT_LEN  (2 + 6 * FOCALTECH_MAX_TOUCHES)
#define FOCALTECH_MAX_TRANSFER      (7 + FOCALTECH_TOUCH_REPORT_LEN + 2)

static uint8_t focaltech_tx[FOCALTECH_MAX_TRANSFER], focaltech_rx[FOCALTECH_MAX_TRANSFER];

/* CRC-16/Kermit (polynomial 0x8408 reflected, initial 0xffff) -- same as vendor rckit_crc16(). */
static uint16_t
focaltech_crc(const uint8_t *data, uint32_t length)
{
	uint16_t crc = 0xffff;

	for (uint32_t i = 0; i < length; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
		}
	}
	return crc;
}

static bool
focaltech_read(uint8_t address, uint8_t *data, uint32_t length)
{
	const uint32_t data_offset = 7;
	uint32_t transfer_length = data_offset + length + 2;

	if (length == 0 || transfer_length > sizeof(focaltech_tx)) {
		return false;
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		memset(focaltech_tx, 0, transfer_length);
		memset(focaltech_rx, 0, transfer_length);
		focaltech_tx[0] = address;		/* vendor: TX[0] = cmd[0] = reg address */
		focaltech_tx[1] = FOCALTECH_READ_CTRL;	/* vendor: TX[1] = ctrl = 0xA0 */
		focaltech_tx[2] = (uint8_t)(length >> 8);
		focaltech_tx[3] = (uint8_t)length;
		if (!spi_transfer(focaltech_tx, focaltech_rx, transfer_length)) {
			sleep_us(150);
			continue;
		}
		/* vendor: bit 7 of status (rx[3]) is BUSY, bit 5 is CRC error */
		if (!(focaltech_rx[3] & 0xa0)) {
			uint16_t expected = focaltech_crc(focaltech_rx + data_offset, length);
			uint16_t received = (uint16_t)(focaltech_rx[data_offset + length] |
			    focaltech_rx[data_offset + length + 1] << 8);
			if (expected == received) {
				memcpy(data, focaltech_rx + data_offset, length);
				sleep_us(150);		/* minimum CS-high time in the vendor driver */
				return true;
			}
		}
		sleep_us(150);
	}
	return false;
}

/*
 * Vendor fts_write: no CRC on TX. For a 1-byte "command" (length == 0) the frame is just the
 * four header bytes { addr, 0x00, 0x00, 0x00 } with no dummy and no data. For length > 0 the
 * three dummy bytes precede the data: { addr, 0x00, lenH, lenL, 0, 0, 0, data... }. The chip
 * drives the "status" byte on rx[3] -- bits 7 and 5 set mean busy or CRC error (vendor retries
 * SPI_RETRY_NUMBER = 3 times on failure before giving up).
 */
static bool
focaltech_write(uint8_t address, const uint8_t *data, uint32_t length)
{
	uint32_t transfer_length;

	if (length == 0) {
		transfer_length = 4;
	} else {
		transfer_length = 7 + length;
	}
	if (transfer_length > sizeof(focaltech_tx)) {
		return false;
	}
	memset(focaltech_tx, 0, transfer_length);
	focaltech_tx[0] = address;
	focaltech_tx[1] = FOCALTECH_WRITE_CTRL;
	focaltech_tx[2] = (uint8_t)(length >> 8);
	focaltech_tx[3] = (uint8_t)length;
	if (data && length > 0) {
		memcpy(focaltech_tx + 7, data, length);
	}
	for (int attempt = 0; attempt < 3; attempt++) {
		if (spi_transfer(focaltech_tx, focaltech_rx, transfer_length) &&
		    !(focaltech_rx[3] & 0xa0)) {
			sleep_us(150);
			return true;
		}
		sleep_us(150);
	}
	return false;
}

/*
 * Vendor fts_fwupg_get_boot_state() reads the chip's "boot ID" via the FT boot-ROM protocol:
 *   TX = { 0x55, 0xAA }                 (FTS_CMD_START1, FTS_CMD_START2 -- enter boot)
 *   wait FTS_CMD_START_DELAY = 12 ms
 *   TX = { 0x90 }, RX = 2 bytes         (FTS_CMD_READ_ID, incell cmd length)
 * If the two RX bytes are the chip's boot ID (0x56 0x62 for FT3680), firmware is present and
 * valid in flash but has not yet been started; the host must issue FTS_CMD_FIRMWARE_START
 * (0x08) to make the boot ROM jump to it.
 */
#define FTS_CMD_START1              0x55
#define FTS_CMD_START2              0xaa
#define FTS_CMD_START_DELAY         12		/* ms, between enter-boot and first command */
#define FTS_CMD_READ_BOOT_ID        0x90

/* Boot-ROM commands for firmware (pramboot) upload, from focaltech_3658u/focaltech_flash.h. */
#define FTS_ROMBOOT_CMD_SET_PRAM_ADDR   0xad
#define FTS_ROMBOOT_CMD_WRITE           0xae
#define FTS_ROMBOOT_CMD_START_APP       0x08
#define FTS_FLASH_PACKET_LENGTH         32		/* bytes per PRAM write */

#include "hakios.focaltech_fw.h"

/*
 * Vendor fts_read_bootid(): send { 0x55, 0xAA } as a 2-byte framed write (treated as a write of
 * one data byte 0xAA to register 0x55), wait 12 ms, then do a framed read of 2 bytes at
 * register 0x90. The chip answers with its ROM ID (0x56 0x62 for FT3680) if it is sitting in
 * the boot ROM waiting for a firmware download.
 */
static bool
focaltech_read_boot_id(uint8_t *high, uint8_t *low)
{
	uint8_t aa = FTS_CMD_START2;
	uint8_t out[2] = { 0 };
	bool ok;

	if (!focaltech_write(FTS_CMD_START1, &aa, 1)) {
		return false;
	}
	sleep_ms(12);			/* FTS_CMD_START_DELAY */
	ok = focaltech_read(FTS_CMD_READ_BOOT_ID, out, 2);
	*high = out[0];
	*low  = out[1];
	return ok;
}

/* Vendor fts_wait_tp_to_valid: poll chip ID for up to TIMEOUT_READ_REG (1 s) at 200 ms steps. */
static bool
focaltech_wait_valid(uint8_t *high, uint8_t *low)
{
	for (int attempt = 0; attempt < 5; attempt++) {
		if (focaltech_read(FOCALTECH_CHIP_ID_H, high, 1) &&
		    focaltech_read(FOCALTECH_CHIP_ID_L, low, 1) &&
		    *high == 0x56 && *low == 0x62) {
			printf("focaltech: FT3680 runtime ID valid after %d attempt(s)\n", attempt + 1);
			return true;
		}
		sleep_ms(200);			/* vendor INTERVAL_READ_REG */
	}
	return false;
}

/*
 * Reset the chip and send 0x55/0xAA to put it in boot ROM, as vendor fts_get_ic_information
 * does. Try up to 3 times with escalating settle delays (12, 20, 28 ms). Returns true if the
 * chip is sitting in its boot ROM, with { 0x56, 0x62 } read back from the boot-ID register.
 */
static bool
focaltech_enter_boot_rom(void)
{
	uint8_t boot_high = 0, boot_low = 0;

	for (int cnt = 0; cnt < 3; cnt++) {
		gpio_set(hw->pin_reset, false);
		sleep_ms(1);
		gpio_set(hw->pin_reset, true);
		sleep_ms(FTS_CMD_START_DELAY + cnt * 8);
		if (focaltech_read_boot_id(&boot_high, &boot_low) &&
		    boot_high == 0x56 && boot_low == 0x62) {
			printf("focaltech: in boot ROM after reset %d\n", cnt);
			return true;
		}
		printf("focaltech: boot ID attempt %d: %02x %02x (not 56 62)\n", cnt, boot_high, boot_low);
	}
	return false;
}

/*
 * Download the embedded firmware (pramboot + application) into the chip's PRAM via the boot
 * ROM's SPI_V2 upload protocol. Each 32-byte packet is sent as two framed writes: first set
 * the PRAM destination address (SET_PRAM_ADDR + 3 BE address bytes), then WRITE + data bytes.
 */
static bool
focaltech_write_pram(const uint8_t *buf, uint32_t len)
{
	uint8_t addr_bytes[3];

	for (uint32_t offset = 0; offset < len; offset += FTS_FLASH_PACKET_LENGTH) {
		uint32_t chunk = FTS_FLASH_PACKET_LENGTH;
		if (offset + chunk > len) {
			chunk = len - offset;
		}
		addr_bytes[0] = (uint8_t)(offset >> 16);
		addr_bytes[1] = (uint8_t)(offset >> 8);
		addr_bytes[2] = (uint8_t)offset;
		if (!focaltech_write(FTS_ROMBOOT_CMD_SET_PRAM_ADDR, addr_bytes, 3)) {
			printf("focaltech: PRAM address write failed at offset %u\n", offset);
			return false;
		}
		if (!focaltech_write(FTS_ROMBOOT_CMD_WRITE, buf + offset, chunk)) {
			printf("focaltech: PRAM data write failed at offset %u\n", offset);
			return false;
		}
	}
	return true;
}

static bool
focaltech_start_app(void)
{
	uint8_t cmd = FTS_ROMBOOT_CMD_START_APP;

	return focaltech_write(cmd, NULL, 0);
}

/*
 * Full chip bring-up: look for an already-running firmware; if none, reset to boot ROM and
 * download the embedded firmware into PRAM; then start it and wait for runtime to come up.
 */
static bool
focaltech_probe(bool verbose)
{
	uint8_t high = 0, low = 0;

	/* Maybe firmware is already running (previous session, warm boot). */
	if (focaltech_wait_valid(&high, &low)) {
		return true;
	}

	if (!focaltech_enter_boot_rom()) {
		if (verbose) {
			printf("focaltech: chip not in boot ROM; last read runtime %02x %02x\n", high, low);
		}
		return false;
	}

	printf("focaltech: downloading %u bytes of firmware to PRAM...\n", FOCALTECH_FW_LENGTH);
	if (!focaltech_write_pram(focaltech_fw, FOCALTECH_FW_LENGTH)) {
		printf("focaltech: PRAM download failed\n");
		return false;
	}
	printf("focaltech: PRAM download complete; starting application\n");
	if (!focaltech_start_app()) {
		printf("focaltech: start-app command failed\n");
		return false;
	}
	sleep_ms(300);			/* firmware needs time to initialize all peripherals */

	if (focaltech_wait_valid(&high, &low)) {
		return true;
	}
	if (verbose) {
		printf("focaltech: firmware did not come up (last runtime read %02x %02x)\n", high, low);
	}
	return false;
}

/* ---- FocalTech touch reports --------------------------------------------------------------------- */

/*
 * Per-chip report layout for FT3680 (vendor focaltech_core.c, FTS_TOUCH_OFF_* offsets):
 *   report[0] = gesture (0 outside gesture mode)
 *   report[1] = (chip_type << 4) | finger_count
 *   report[2 + 6*i + 0] = E_XH:  bits 7..6 = event (0 = down, 1 = up, 2 = contact)
 *                                bits 3..0 = x bits 14..11
 *   report[2 + 6*i + 1] = XL:    x bits 10..3
 *   report[2 + 6*i + 2] = ID_YH: bits 7..4 = finger id, bits 3..0 = y bits 14..11
 *   report[2 + 6*i + 3] = YL:    y bits 10..3
 *   report[2 + 6*i + 4] = PRE:   bits 7..5 = x bits 2..0, bits 4..2 = y bits 2..0
 *                                (also the pressure byte -- the lowest bits of each 15-bit axis
 *                                 are packed in with it)
 *   report[2 + 6*i + 5] = AREA:  touch area / major
 * Coordinates are 15-bit "super-high resolution" sub-pixel values; the touch panel's actual
 * extent is reported through the device tree as x_max/y_max (10800 x 24000 for redwood).
 */
#define FOCALTECH_EVENT_DOWN        0
#define FOCALTECH_EVENT_UP          1
#define FOCALTECH_EVENT_CONTACT     2

static struct {
	bool down, seen;
	uint32_t x, y;
} focaltech_contact[FOCALTECH_MAX_TOUCHES];

static void
focaltech_contact_update(uint32_t id, uint32_t event, uint32_t x, uint32_t y,
    uint32_t max_report_x, uint32_t max_report_y)
{
	static unsigned shown;

	if (id >= FOCALTECH_MAX_TOUCHES || max_report_x == 0 || max_report_y == 0) {
		return;
	}
	if (event == FOCALTECH_EVENT_UP) {
		focaltech_contact[id].seen = true;
		if (focaltech_contact[id].down) {
			focaltech_contact[id].down = false;
			hakios_touch_post(HAKIOS_TOUCH_UP, id, focaltech_contact[id].x, focaltech_contact[id].y);
		}
		return;
	}
	seen.touches++;
	switch (flip) {
	case 1: x = max_report_x - 1 - x; break;
	case 2: y = max_report_y - 1 - y; break;
	case 3: x = max_report_x - 1 - x; y = max_report_y - 1 - y; break;
	}
	x = (uint32_t)(((uint64_t)x * 65535) / (max_report_x - 1));
	y = (uint32_t)(((uint64_t)y * 65535) / (max_report_y - 1));
	seen.last_x = x;
	seen.last_y = y;
	focaltech_contact[id].seen = true;
	if (!focaltech_contact[id].down) {
		focaltech_contact[id].down = true;
		hakios_touch_post(HAKIOS_TOUCH_DOWN, id, x, y);
	} else if (focaltech_contact[id].x != x || focaltech_contact[id].y != y) {
		hakios_touch_post(HAKIOS_TOUCH_MOVE, id, x, y);
	}
	focaltech_contact[id].x = x;
	focaltech_contact[id].y = y;
	if (shown++ < 8) {
		printf("focaltech: finger %u %s at %u, %u\n", id,
		    event == FOCALTECH_EVENT_DOWN ? "down" : "move", x, y);
	}
}

/* Panel size in the FT3680 super-high-resolution reports (device tree x_max/y_max on redwood). */
static uint32_t focaltech_max_x = 10800, focaltech_max_y = 24000;

static void
focaltech_report(const uint8_t *report)
{
	uint32_t count = report[1] & 0x0f;

	for (uint32_t i = 0; i < FOCALTECH_MAX_TOUCHES; i++) {
		focaltech_contact[i].seen = false;
	}
	for (uint32_t i = 0; i < FOCALTECH_MAX_TOUCHES; i++) {
		const uint8_t *touch = report + 2 + 6 * i;
		uint32_t id = (touch[2] >> 4) & 0x0f;
		uint32_t event, x, y;

		if (id >= FOCALTECH_MAX_TOUCHES) {
			break;			/* no more valid slots in this report */
		}
		event = (touch[0] >> 6) & 0x3;
		x = ((uint32_t)(touch[0] & 0x0f) << 11) | ((uint32_t)touch[1] << 3) |
		    ((uint32_t)touch[4] >> 5);
		y = ((uint32_t)(touch[2] & 0x0f) << 11) | ((uint32_t)touch[3] << 3) |
		    (((uint32_t)touch[4] & 0x1c) >> 2);
		focaltech_contact_update(id, event, x, y, focaltech_max_x, focaltech_max_y);
	}
	(void)count;
	/* Fingers not in this report are up (vendor driver uses a bitmap; we remember explicitly). */
	for (uint32_t i = 0; i < FOCALTECH_MAX_TOUCHES; i++) {
		if (!focaltech_contact[i].seen && focaltech_contact[i].down) {
			focaltech_contact[i].down = false;
			hakios_touch_post(HAKIOS_TOUCH_UP, i, focaltech_contact[i].x, focaltech_contact[i].y);
		}
	}
}

static void
focaltech_poll(void)
{
	static uint8_t report[FOCALTECH_TOUCH_REPORT_LEN];
	static unsigned bad;

	seen.polls++;
	if (!focaltech_read(FOCALTECH_TOUCH_DATA, report, sizeof(report))) {
		seen.bad++;
		if (bad++ < 8) {
			printf("focaltech: SPI read failed for touch report\n");
		}
		return;
	}
	seen.reports++;
	focaltech_report(report);
}

/* Which touch chip is on this board. */
enum touch_chip { TOUCH_GOODIX, TOUCH_FOCALTECH };
static enum touch_chip touch_chip;

static enum touch_chip
touch_chip_detect(void)
{
	gpio_configure(PIN_FOCALTECH_ID, 0, PULL_NONE, 2, false);
	gpio_configure(PIN_GOODIX_ID, 0, PULL_NONE, 2, false);
	if (gpio_get(PIN_GOODIX_ID) && !gpio_get(PIN_FOCALTECH_ID)) {
		return TOUCH_FOCALTECH;
	}
	return TOUCH_GOODIX;
}

static bool
chip_probe(const char *tag, bool verbose)
{
	if (touch_chip == TOUCH_FOCALTECH) {
		(void)tag;
		return focaltech_probe(verbose);
	}
	touch_reset();
	return goodix_probe(tag, verbose);
}

static void
chip_poll(void)
{
	if (touch_chip == TOUCH_FOCALTECH) {
		focaltech_poll();
	} else {
		goodix_poll();
	}
}

/* ---- all of it together ---------------------------------------------------------------------------- */

static void
show_state(const char *when)
{
	printf("goodix: %s: votes %#x, clocks %#x %#x %#x, rate cfg %#x dfs %#x; pins cs/clk/mosi/miso cfg %#x %#x %#x %#x,"
	    " reset %#x/%u, int %#x/%u, pwr %#x/%u, straps %u %u\n", when, rd(GCC_VOTE), rd(GCC_QUP1_M_AHB_CBCR),
	    rd(GCC_QUP1_S_AHB_CBCR), rd(GCC_QUP1_SE_CBCR), rd(GCC_QUP1_SE_CFG), rd(GCC_QUP1_SE_DFSR),
	    rd(GPIO_CFG(hw->pin_cs)), rd(GPIO_CFG(hw->pin_clk)), rd(GPIO_CFG(hw->pin_mosi)),
	    rd(GPIO_CFG(hw->pin_miso)), rd(GPIO_CFG(hw->pin_reset)), rd(GPIO_IO(hw->pin_reset)),
	    rd(GPIO_CFG(hw->pin_int)), rd(GPIO_IO(hw->pin_int)), rd(GPIO_CFG(hw->pin_power_gpio)),
	    rd(GPIO_IO(hw->pin_power_gpio)), hw->use_strap_detect ? gpio_get(PIN_FOCALTECH_ID) : 0u,
	    hw->use_strap_detect ? gpio_get(PIN_GOODIX_ID) : 0u);
}

/* Power the chip up from nothing, in the vendor driver's order. */
static void
power_on(void)
{
	gpio_output(hw->pin_reset, false, PULL_UP, 8);
	gpio_configure(hw->pin_int, 0, PULL_UP, 8, false);
	if (hw->avdd_on_rpmh) {
		gpio_output(hw->pin_power_gpio, true, PULL_NONE, 2);
		sleep_ms(3);
		rpmh_regulator_on(hw->rpmh_name, hw->rpmh_mv);
	} else {
		rpmh_regulator_on(hw->rpmh_name, hw->rpmh_mv);
		sleep_ms(3);
		gpio_output(hw->pin_power_gpio, true, PULL_NONE, 2);
	}
	sleep_ms(15);
}

static void
use_engine_pins(void)
{
	gpio_configure(hw->pin_miso, hw->pin_spi_func, PULL_NONE, 6, false);
	gpio_configure(hw->pin_mosi, hw->pin_spi_func, PULL_NONE, 6, false);
	gpio_configure(hw->pin_clk, hw->pin_spi_func, PULL_NONE, 6, false);
	gpio_configure(hw->pin_cs, hw->pin_spi_func, PULL_NONE, 6, false);
}

static const char *
chip_name(void)
{
	return touch_chip == TOUCH_FOCALTECH ? "focaltech" : "goodix";
}

static void
mona_spmi_check_l28(void)
{
	vm_offset_t core = ml_io_map(0x0c400000UL, 0x3000UL);
	vm_offset_t obs = ml_io_map(0x0c440000UL, 0x10000UL);
	uint32_t ver = rd(core + 0x000);
	uint32_t nch = rd(core + 0x004) & 0x7ff;
	uint32_t stride = ((ver >> 28) >= 7) ? 0x20u : 0x80u;
	uint32_t map_base = ((ver >> 28) >= 7) ? 0x2000u : 0x900u;
	int ch = -1;

	if (nch > 1024) {
		nch = 1024;
	}
	for (uint32_t i = 0; i < nch; i++) {
		if (((rd(core + map_base + 4 * i) >> 8) & 0xfff) == 0x15b) {
			ch = (int)i;
			break;
		}
	}
	if (ch < 0) {
		hud_log("SPMI V=%X N=%u L28=NF", ver, nch);
		return;
	}
	vm_offset_t c = obs + (vm_offset_t)ch * stride;
	uint8_t s1 = 0, vl = 0, vh = 0, en = 0;
	const uint8_t regs[4] = { 0x08, 0x40, 0x41, 0x46 };
	uint8_t *vals[4] = { &s1, &vl, &vh, &en };

	for (int k = 0; k < 4; k++) {
		wr(c + 0x00, (1u << 27) | ((uint32_t)regs[k] << 4));
		for (int t = 0; t < 2000 && !(rd(c + 0x08) & 1); t++) {
			sleep_us(1);
		}
		if (rd(c + 0x08) & 1) {
			*vals[k] = (uint8_t)rd(c + 0x18);
		}
	}
	hud_log("SPMI V=%X CH=%d S=%02X V=%02X%02X E=%02X", ver, ch, s1, vh, vl, en);
}

static bool
bring_up(void)
{
	const char *problem = "its clocks cannot be turned on";

	show_state("as found");
	hud_log("V0=%X C=%X/%X", rd(GCC_VOTE), rd(GCC_QUP1_SE_CBCR), rd(GCC_QUP1_SE_DFSR));
	hud_log("P0 CS=%X CK=%X MO=%X MI=%X", rd(GPIO_CFG(hw->pin_cs)) & 0x1fff,
	    rd(GPIO_CFG(hw->pin_clk)) & 0x1fff, rd(GPIO_CFG(hw->pin_mosi)) & 0x1fff,
	    rd(GPIO_CFG(hw->pin_miso)) & 0x1fff);
	hud_log("CTL0 RST=%X/%u INT=%X/%u PWR=%X/%u", rd(GPIO_CFG(hw->pin_reset)) & 0x1fff,
	    rd(GPIO_IO(hw->pin_reset)) & 1u, rd(GPIO_CFG(hw->pin_int)) & 0x1fff,
	    rd(GPIO_IO(hw->pin_int)) & 1u, rd(GPIO_CFG(hw->pin_power_gpio)) & 0x1fff,
	    rd(GPIO_IO(hw->pin_power_gpio)) & 1u);
	if (hw->use_strap_detect) {
		touch_chip = touch_chip_detect();
		printf("goodix: ID gpio96=%u gpio68=%u: selected %s\n", gpio_get(PIN_GOODIX_ID),
		    gpio_get(PIN_FOCALTECH_ID), chip_name());
	} else {
		touch_chip = TOUCH_GOODIX;
		printf("goodix: platform %s: selected goodix (SE %#lx, pins %u/%u/%u/%u, int %u, rst %u, pwr %u)\n",
		    hw->name, (unsigned long)hw->se_phys, hw->pin_miso, hw->pin_mosi, hw->pin_clk, hw->pin_cs,
		    hw->pin_int, hw->pin_reset, hw->pin_power_gpio);
	}
	power_on();

	if (clocks_on()) {
		printf("goodix: serial engine: firmware %#x, interface %#x, parameters %#x, source clock %u Hz (select %u)\n",
		    rd(GENI_FW_REVISION_RO), rd(GENI_IF_DISABLE_RO), rd(SE_HW_PARAM_0), se_source_hz, se_clock_select);
		hud_log("SE FW=%X IF=%X P0=%X", rd(GENI_FW_REVISION_RO), rd(GENI_IF_DISABLE_RO), rd(SE_HW_PARAM_0));
		uint32_t spi_hz = 1000000;

		/* boot-arg touch_spi_hz=N: the bus at N Hz (Android's device tree gives the chip 5 MHz) */
		PE_parse_boot_argn("touch_spi_hz", &spi_hz, sizeof(spi_hz));
		if (spi_hz < 100000 || spi_hz > 10000000) {
			spi_hz = 1000000;
		}
		printf("goodix: the bus at %u Hz\n", spi_hz);
		problem = geni_spi_init(spi_hz);
		if (problem != NULL) {
			hud_log("SE ERR: %.28s", problem);
		}
	}
	if (problem == NULL) {
		use_engine_pins();
		spi_transfer = geni_transfer;
		if (hud_on) {
			geni_loopback_test();
		}
		show_state("powered, on the serial engine");
		if (chip_probe("ENG", true)) {
			return true;
		}
		hud_log("CTL1 R=%X/%X I=%X/%X P=%X/%X",
		    rd(GPIO_CFG(hw->pin_reset)) & 0x1fff, rd(GPIO_IO(hw->pin_reset)),
		    rd(GPIO_CFG(hw->pin_int)) & 0x1fff, rd(GPIO_IO(hw->pin_int)),
		    rd(GPIO_CFG(hw->pin_power_gpio)) & 0x1fff, rd(GPIO_IO(hw->pin_power_gpio)));
		hud_log("P1 CS=%X CK=%X MO=%X MI=%X IOS=%X",
		    rd(GPIO_CFG(hw->pin_cs)) & 0x1fff, rd(GPIO_CFG(hw->pin_clk)) & 0x1fff,
		    rd(GPIO_CFG(hw->pin_mosi)) & 0x1fff, rd(GPIO_CFG(hw->pin_miso)) & 0x1fff,
		    rd(GENI_IOS) & 0xff);
		if (hw == &touch_mona) {
			geni_manual_cs = true;
			if (chip_probe("ENGCS", true)) {
				return true;
			}
			geni_manual_cs = false;
			if (rpmh_regulator_on("ldob21", 1800)) {
				sleep_ms(15);
				gpio_set(hw->pin_reset, false);
				sleep_ms(10);
				gpio_set(hw->pin_reset, true);
				sleep_ms(200);
				hud_log("L21 INT=%u RST=%u PWR=%u",
				    gpio_get(hw->pin_int) ? 1u : 0u,
				    gpio_get(hw->pin_reset) ? 1u : 0u,
				    gpio_get(hw->pin_power_gpio) ? 1u : 0u);
				if (goodix_probe("L21E", true)) {
					return true;
				}
				geni_manual_cs = true;
				if (goodix_probe("L21C", true)) {
					return true;
				}
				geni_manual_cs = false;
			}
			if (hud_on) {
				mona_spmi_check_l28();
				geni_spi_op = SPI_TX_RX;
				if (goodix_probe("ENG7", true)) {
					return true;
				}
				geni_spi_op = SPI_FULL_DUPLEX;
				wr(SPI_CPOL, 4);
				wr(SPI_CPHA, 1);
				if (goodix_probe("ENGM3", true)) {
					return true;
				}
				wr(SPI_CPOL, 0);
				wr(SPI_CPHA, 0);
			}
		}
		printf("goodix: %s did not answer through the serial engine; trying the pins by hand\n", chip_name());
	} else {
		printf("goodix: %s; driving the pins by hand\n", problem);
	}

	/* by hand; which of the two data pins is the input is not written down anywhere, so try both */
	spi_transfer = bitbang_transfer;
	for (int attempt = 0; attempt < 2; attempt++) {
		bitbang_in = attempt == 0 ? hw->pin_miso : hw->pin_mosi;
		bitbang_out = attempt == 0 ? hw->pin_mosi : hw->pin_miso;
		bitbang_init();
		if (attempt == 0 && hud_on) {
			hud_log("BBIO CS=%X CK=%X MO=%X MI=%X",
			    rd(GPIO_IO(hw->pin_cs)), rd(GPIO_IO(hw->pin_clk)),
			    rd(GPIO_IO(hw->pin_mosi)), rd(GPIO_IO(hw->pin_miso)));
		}
		if (chip_probe(attempt == 0 ? "BB0" : "BB1", true)) {
			printf("goodix: %s answers on pins driven by hand (data in on gpio%u)\n", chip_name(), bitbang_in);
			return true;
		}
	}
	if (hud_on && touch_chip == TOUCH_GOODIX) {
		uint8_t rbuf[8];

		bitbang_in = hw->pin_miso;
		bitbang_out = hw->pin_mosi;
		bitbang_init();
		gpio_configure(hw->pin_miso, 0, PULL_UP, 2, false);
		sleep_us(10);
		hud_log("MISO_PU=%u", gpio_get(hw->pin_miso) ? 1u : 0u);
		gpio_configure(hw->pin_miso, 0, PULL_NONE, 2, false);

		memset(spi_tx, 0, 16);
		memset(spi_rx, 0, 16);
		spi_tx[0] = 0xf1;
		spi_tx[1] = 0x00;
		spi_tx[2] = 0x01;
		spi_tx[3] = 0x00;
		spi_tx[4] = 0x14;
		spi_tx[5] = spi_tx[6] = spi_tx[7] = 0xff;
		if (bitbang_transfer(spi_tx, spi_rx, 16)) {
			hud_log("RAW14 %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X",
			    spi_rx[4], spi_rx[5], spi_rx[6], spi_rx[7],
			    spi_rx[8], spi_rx[9], spi_rx[10], spi_rx[11],
			    spi_rx[12], spi_rx[13], spi_rx[14], spi_rx[15]);
		}
		if (goodix_read(0x1000c, rbuf, sizeof(rbuf))) {
			hud_log("R0C %02X%02X%02X%02X %02X%02X%02X%02X",
			    rbuf[0], rbuf[1], rbuf[2], rbuf[3], rbuf[4], rbuf[5], rbuf[6], rbuf[7]);
		}
		if (goodix_read(0xc000, rbuf, sizeof(rbuf))) {
			hud_log("RC0 %02X%02X%02X%02X %02X%02X%02X%02X",
			    rbuf[0], rbuf[1], rbuf[2], rbuf[3], rbuf[4], rbuf[5], rbuf[6], rbuf[7]);
		}
	}
	show_state("no answer");
	return false;
}

static uint64_t
micros_now(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

static void
goodix_thread(__unused void *parameter, __unused wait_result_t result)
{
	unsigned idle = 0, idle_looks;
	uint32_t poll_us = 8000, latency = 0, reads = 0;
	uint64_t before = 0, reading = 0;
	DTEntry entry;
	void const *prop;
	unsigned int prop_size;
	bool dt_ok;

	PE_parse_boot_argn("touch_hud", &hud_on, sizeof(hud_on));
	dt_ok = SecureDTLookupEntry(NULL, "/arm-io", &entry) == kSuccess &&
	    SecureDTGetProperty(entry, "device_type", &prop, &prop_size) == kSuccess;
	if (dt_ok && prop_size >= 4 && strncmp((const char *)prop, "mona", 4) == 0) {
		hw = &touch_mona;
	} else {
		hw = &touch_redwood;
	}
	max_x = hw->default_max_x;
	max_y = hw->default_max_y;
	printf("goodix: platform %s\n", hw->name);

	PE_parse_boot_argn("touch_poll_us", &poll_us, sizeof(poll_us));
	PE_parse_boot_argn("touch_lat", &latency, sizeof(latency));
	if (poll_us < 250 || poll_us > 100000) {
		poll_us = 8000;
	}
	/*
	 * A report read every 20 ms even with the line high, in case it is missed (was 80). And while a finger is on the glass
	 * (a finger in a report less than 100 ms ago) every look reads: on mona (GT9916, 12-13) the line is a pulse too short
	 * for a look every 4 ms to see, and a swipe reached iOS as a position every ~88 ms -- the old 80 ms look's.
	 */
	idle_looks = 20000 / poll_us;

	tlmm = ml_io_map(hw->tlmm_phys, hw->tlmm_size);
	gcc = ml_io_map(hw->gcc_phys, hw->gcc_size);
	se = ml_io_map(hw->se_phys, hw->se_size);
	rsc = ml_io_map(hw->rsc_phys, hw->rsc_size);
	cmd_db = ml_io_map_wcomb(hw->cmd_db_phys, hw->cmd_db_size);      /* memory, not registers: no alignment rules */
	hud_log("PLAT %s DT=%u SE=%lX", hw->name, dt_ok ? 1u : 0u, (unsigned long)hw->se_phys);

	if (!bring_up()) {
		printf("goodix: no %s touch screen\n", chip_name());
		hud_log("NO_TOUCH INT=%u", gpio_get(hw->pin_int) ? 1u : 0u);
		for (int k = 0; hud_on && k < 120; k++) {
			hud_draw();
			sleep_ms(500);
		}
		thread_terminate(current_thread());
		return;
	}
	printf("goodix: %s touch screen ready; the interrupt line is looked at every %u us\n", chip_name(), poll_us);
	hud_log("READY TA=%X %uX%u", touch_address, max_x, max_y);
	{
		extern int real_ncpus;
		extern uint32_t hakios_cpufreq_mhz[3], hakios_cpufreq_hw[3];
		extern uint32_t hakios_cpufreq_spd_before, hakios_cpufreq_spd_after;
		extern bool hakios_ddr_voted_ok;
		extern uint32_t hakios_adreno_done_step, hakios_adreno_failed_step;
		extern uint32_t hakios_adreno_diag1, hakios_adreno_diag2;
		hud_log("CPU=%d F=%u/%u S=%u->%u", real_ncpus, hakios_cpufreq_mhz[0],
		    hakios_cpufreq_mhz[1], hakios_cpufreq_spd_before, hakios_cpufreq_spd_after);
		hud_log("ADR=%u/%u D=%X/%X", hakios_adreno_done_step, hakios_adreno_failed_step,
		    hakios_adreno_diag1, hakios_adreno_diag2);
	}
	{
		uint32_t rate = 0;

		/* boot-arg touch_rate=480: the chip reports twice as often (Xiaomi's game mode; 240 otherwise) */
		if (PE_parse_boot_argn("touch_rate", &rate, sizeof(rate)) && rate == 480 && touch_chip == TOUCH_GOODIX) {
			bool done = goodix_command(GOODIX_CMD_HIGH_RATE, 1);

			report_rate = done ? "480 (acknowledged)" : "240 (480 NOT ACKNOWLEDGED)";
			printf("goodix: reports 480 times a second (command %#x at %#x): %s\n", GOODIX_CMD_HIGH_RATE, command_address,
			    done ? "acknowledged" : "NOT ACKNOWLEDGED");
		}
	}
	for (unsigned tick = 1;; tick++) {
		uint64_t looked = micros_now(), read_at;

		/* the interrupt line is low while a report waits; look anyway every 80 ms in case it is missed */
		if (!gpio_get(hw->pin_int)) {
			idle = 0;
			poll_line_low = true;
			chip_poll();
			poll_line_low = false;
			read_at = micros_now();
			reads++;
			reading += read_at - looked;
			if (latency) {
				hakios_tl("tl: c before %llu seen %llu read %llu\n", before, looked, read_at);
			}
		} else if (++idle >= idle_looks || (touch_follow && micros_now() - finger_seen_at < 100000)) {
			idle = 0;
			chip_poll();
			reads++;
			reading += micros_now() - looked;
		}
		before = looked;
		if (hud_on && tick % (500000 / poll_us) == 0) {
			extern int real_ncpus;
			hud_set_live("C=%d INT=%u P=%u R=%u T=%u %u,%u", real_ncpus, gpio_get(hw->pin_int) ? 1u : 0u,
			    seen.polls, seen.reports, seen.touches, seen.last_x, seen.last_y);
		}
		if (tick % (60 * (1000000 / poll_us)) == 0) {
			printf("%s: so far %u reports in %u looks (%u bad), %u finger positions, the last at %u, %u; "
			    "interrupt line %s; a report takes %llu us to read; the line looked at every %u us, reports %s a second\n",
			    chip_name(), seen.reports, seen.polls, seen.bad, seen.touches, seen.last_x, seen.last_y,
			    gpio_get(hw->pin_int) ? "high" : "low", reads ? reading / reads : 0, poll_us, report_rate);
			printf("%s: reads that failed %u, found status 0 %u, of those a report %u us later %u; touch flag put back "
			    "by the checksum %u\n", chip_name(), zero_stats.failed, zero_stats.zero, touch_retry_us, zero_stats.retried,
			    zero_stats.mended);
		}
		sleep_us(poll_us);
	}
}

void
hakios_goodix_init(void)
{
	uint32_t enabled = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	PE_parse_boot_argn("touch_retry_us", &touch_retry_us, sizeof(touch_retry_us));
	PE_parse_boot_argn("touch_dump", &touch_dump, sizeof(touch_dump));
	PE_parse_boot_argn("touch_follow", &touch_follow, sizeof(touch_follow));
	if (kernel_thread_start(goodix_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

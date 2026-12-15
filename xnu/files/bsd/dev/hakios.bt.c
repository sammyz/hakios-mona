/*
 * hakios.bt.c -- mona's Bluetooth: the Bluetooth half of the WCN6750, reached through the high-speed
 * UART of QUP1 serial engine 5 (the live device tree's hsuart0, qcom,qup_uart@a94000). A first bring-up
 * in the kernel alone, before any of iOS's Bluetooth: power, the UART, the chip's version, its patch and
 * its NVM, an HCI reset, its address, and some seconds of listening for LE advertisements. Everything is
 * said in the kernel's log ("bt: ...", rshell's dmesg); the last line begins "bt: RESULT".
 *
 * boot-args:
 *   bt=1          on
 *   bt_delay=S    seconds after the start before it begins (default 20: Wi-Fi first switches on the
 *                 supplies the two halves of the chip share)
 *   bt_scan=S     seconds of LE scanning at the end (default 10)
 *
 * Sources: Android's own bring-up of this chip on this phone (logcat, vendor.qti.bluetooth: /dev/ttyHS0 at
 * 115200 8N1 with RTS/CTS, "get version", patch config, msbtfw12.mbn in 243-byte segments, msnv12.bin,
 * HCI reset); Linux drivers/bluetooth/btqca.c, drivers/tty/serial/qcom_geni_serial.c,
 * drivers/soc/qcom/qcom-geni-se.c, drivers/clk/qcom/gcc-parrot.c, drivers/pinctrl/qcom/pinctrl-parrot.h;
 * device-evidence/live.nodes.json (/soc/bt_wcn6750, /soc/qcom,qupv3_1_geni_se@ac0000/qcom,qup_uart@a94000,
 * /soc/pinctrl@f000000/qupv3_se11_4uart_pins). The firmware comes from the phone's /vendor/bt_firmware/image
 * through ../fw-bt (userland/build.sh) into fw/ of the small image.
 *
 * The chip's in-band sleep (the 0xFD/0xFC/0xFE bytes Android's driver exchanges) is switched off in the
 * NVM before it is sent, and so is its deep sleep: this driver polls and never lets the chip sleep.
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern bool hakios_rpmh_regulator_on(const char *name, uint32_t mv);    /* hakios.goodix.c */
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);

/* ---- where things are (mona) ---------------------------------------------------------------------- */
#define TLMM_PHYS       0x0f100000UL    /* the pins' registers, 0x1000 apart (as hakios.goodix.c and .wifi.c have them) */
#define TLMM_SIZE       0x100000UL
#define GCC_PHYS        0x00100000UL
#define GCC_SIZE        0x80000UL
#define SE_PHYS         0x00a94000UL    /* QUP1 SE5: dt qcom,qup_uart@a94000 */
#define SE_SIZE         0x4000UL
#define QUP1_PHYS       0x00ac0000UL    /* dt qcom,qupv3_1_geni_se@ac0000: the wrapper, its version at +4 */
#define QUP1_SIZE       0x2000UL

#define PIN_CTS         14              /* dt qupv3_se11_cts .. _rx: gpio14..17, function qup1_se5_l0..l3 = 1 */
#define PIN_RTS         15
#define PIN_TX          16
#define PIN_RX          17
#define PIN_BT_EN       35              /* dt bt_wcn6750 qcom,bt-reset-gpio */
#define PIN_SW_CTRL     61              /* dt bt_wcn6750 qcom,bt-sw-ctrl-gpio */

/* gcc-parrot.c: gcc_qupv3_wrap1_s5_clk (branch 0x28610, vote 0x62008 bit 27), its source 0x28618 (DFS),
 * the wrapper's AHB clocks 0x28004 / 0x28008 and core votes bits 18..21, as hakios.goodix.c has for SE3 */
#define GCC_VOTE        0x62008
#define VOTE_QUP1       (0xfu << 18)
#define VOTE_SE5        (1u << 27)
#define CBCR_M_AHB      0x28004
#define CBCR_S_AHB      0x28008
#define CBCR_SE5        0x28610
#define RCG_SE5         0x28618         /* +0 command, +4 configuration, +8 M, +0xc N, +0x10 D, +0x14 DFSR */
#define CLOCK_OFF       (1u << 31)
#define XO_HZ           19200000u

static vm_offset_t tlmm, gcc, se, qup;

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
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static uint64_t
now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_MSEC;
}

/* ---- pins ------------------------------------------------------------------------------------------ */
#define PIN_CFG(n)      (tlmm + 0x1000u * (n))          /* [1:0] pull, [5:2] function, [8:6] drive, 9 output */
#define PIN_IO(n)       (tlmm + 0x1000u * (n) + 4)      /* bit 0 in, bit 1 out */
#define PULL_NONE       0u
#define PULL_DOWN       1u
#define PULL_UP         3u

static void
pin_set(unsigned n, uint32_t cfg)
{
	/* egpio_enable kept where egpio_present says so (hakios.goodix.c) */
	if (rd(PIN_CFG(n)) & (1u << 11)) {
		cfg |= 1u << 12;
	}
	wr(PIN_CFG(n), cfg);
}

static void
power_on(void)
{
	/* dt bt_wcn6750 supplies, at their regulators' dt voltages (the same five hakios.wifi.c votes on mona) */
	static const struct {
		const char *name;
		uint32_t mv;
	} rails[] = { { "smpb7", 972 }, { "smpb8", 1272 }, { "smpe8", 1872 }, { "smpb9", 2208 }, { "ldob22", 1800 } };

	for (unsigned i = 0; i < sizeof(rails) / sizeof(rails[0]); i++) {
		printf("bt: supply %s at %u mV: %s\n", rails[i].name, rails[i].mv,
		    hakios_rpmh_regulator_on(rails[i].name, rails[i].mv) ? "voted on" : "NOT VOTED");
	}
	printf("bt: before: BT_EN (gpio35) cfg %#x io %#x, SW_CTRL (gpio61) cfg %#x io %#x\n", rd(PIN_CFG(PIN_BT_EN)),
	    rd(PIN_IO(PIN_BT_EN)), rd(PIN_CFG(PIN_SW_CTRL)), rd(PIN_IO(PIN_SW_CTRL)));

	sleep_ms(20);
	/* the chip's WLAN enable (dt qcom,wl-reset-gpio 36) high before BT_EN, as Android's btpower does; hakios.wifi.c
	 * sets it the same way when Wi-Fi runs (output, 10 mA, no pull), so it is left alone if it already is */
	if ((rd(PIN_CFG(36)) & 0x3ff) != 0x300 || !(rd(PIN_IO(36)) & 2)) {
		wr(PIN_IO(36), 2);
		pin_set(36, 1u << 9 | 4u << 6);
		sleep_ms(50);
		printf("bt: gpio36 (WLAN enable) set high: cfg %#x\n", rd(PIN_CFG(36)));
	}

	/* the UART's pins, as Android's "active" state has them: function 1, 2 mA; CTS and RX no pull, RTS down, TX up */
	pin_set(PIN_CTS, 1u << 2 | PULL_NONE);
	pin_set(PIN_RTS, 1u << 2 | PULL_DOWN);
	pin_set(PIN_TX, 1u << 2 | PULL_UP);
	pin_set(PIN_RX, 1u << 2 | PULL_NONE);

	/* BT_EN: low, then high (Android: "BTON: Turn Bt OFF asserting BT_EN to low", 53 ms, then high); an
	 * output, function 0, 2 mA, pull-down, as Android leaves it */
	wr(PIN_IO(PIN_BT_EN), 0);
	pin_set(PIN_BT_EN, 1u << 9 | PULL_DOWN);
	sleep_ms(60);
	wr(PIN_IO(PIN_BT_EN), 2);
	sleep_ms(100);
	printf("bt: after: BT_EN cfg %#x io %#x, SW_CTRL io %#x\n", rd(PIN_CFG(PIN_BT_EN)), rd(PIN_IO(PIN_BT_EN)),
	    rd(PIN_IO(PIN_SW_CTRL)));
}

/* ---- clocks ---------------------------------------------------------------------------------------- */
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

static uint32_t clock_level, clock_divider, clock_hz;
static uint32_t uart_sampling = 16, uart_baud = 115200;
static uint8_t nvm_baud_index;          /* the NVM's tag 17 byte 1: 0 is 115200; set once the link is faster */

/* the engine's clock: a rate that is an exact multiple of baud * oversampling */
static bool
clocks_on(uint32_t baud, uint32_t sampling)
{
	uint32_t want = baud * sampling;

	wr(gcc + GCC_VOTE, rd(gcc + GCC_VOTE) | VOTE_QUP1);
	clock_hz = 0;
	if (rd(gcc + RCG_SE5 + 0x14) & 1) {
		for (uint32_t level = 0; level < 8; level++) {
			uint32_t hz = rcg_rate(rd(gcc + RCG_SE5 + 0x1c + 4 * level), rd(gcc + RCG_SE5 + 0x5c + 4 * level),
			    rd(gcc + RCG_SE5 + 0x9c + 4 * level));

			printf("bt: clock preset %u: %u Hz\n", level, hz);
			if (hz >= want && hz % want == 0 && hz / want <= 0xfff && (clock_hz == 0 || hz < clock_hz)) {
				clock_hz = hz;
				clock_level = level;
			}
		}
	}
	if (clock_hz == 0) {
		/* no preset fits (or no presets): 7.3728 MHz from GPLL0's even output, 300 MHz * 384 / 15625
		 * (gcc-parrot.c ftbl_gcc_qupv3_wrap0_s0_clk_src's first row), dual-edge M/N */
		wr(gcc + RCG_SE5 + 0x14, rd(gcc + RCG_SE5 + 0x14) & ~1u);
		wr(gcc + RCG_SE5 + 0x08, 384);
		wr(gcc + RCG_SE5 + 0x0c, ~(15625u - 384u) & 0xffff);
		wr(gcc + RCG_SE5 + 0x10, ~15625u & 0xffff);
		wr(gcc + RCG_SE5 + 0x04, 1u | 6u << 8 | 2u << 12);
		wr(gcc + RCG_SE5, rd(gcc + RCG_SE5) | 1);
		for (int i = 0; i < 500 && (rd(gcc + RCG_SE5) & 1); i++) {
			sleep_ms(1);
		}
		clock_hz = rcg_rate(rd(gcc + RCG_SE5 + 0x04), rd(gcc + RCG_SE5 + 0x08), rd(gcc + RCG_SE5 + 0x0c));
		clock_level = 0;
		printf("bt: clock programmed: %u Hz (command %#x)\n", clock_hz, rd(gcc + RCG_SE5));
		if (clock_hz == 0 || clock_hz % want != 0) {
			printf("bt: no clock rate fits %u baud\n", baud);
			return false;
		}
	}
	clock_divider = clock_hz / want;
	wr(gcc + GCC_VOTE, rd(gcc + GCC_VOTE) | VOTE_SE5);
	for (int i = 0; i < 1000; i++) {
		if (!(rd(gcc + CBCR_SE5) & CLOCK_OFF) && !((rd(gcc + CBCR_M_AHB) & CLOCK_OFF) && !(rd(gcc + CBCR_M_AHB) & 2)) &&
		    !((rd(gcc + CBCR_S_AHB) & CLOCK_OFF) && !(rd(gcc + CBCR_S_AHB) & 2))) {
			printf("bt: clocks on: %u Hz (preset %u), divider %u for %u baud x %u\n", clock_hz, clock_level,
			    clock_divider, baud, sampling);
			return true;
		}
		sleep_ms(1);
	}
	printf("bt: clocks stay off: %#x %#x %#x\n", rd(gcc + CBCR_M_AHB), rd(gcc + CBCR_S_AHB), rd(gcc + CBCR_SE5));
	return false;
}

/*
 * The engine's clock changed while it runs (for a new baud rate): HZ from GPLL0's even output (300 MHz)
 * through the RCG's M/N, dual edge, then the serial engine's own DIVIDER. The rates are rows of
 * gcc-parrot.c's ftbl_gcc_qupv3_wrap0_s0_clk_src: 7.3728 MHz (384/15625), 48 MHz (4/25), 102.4 MHz (128/375).
 */
#define GENI_CLK_SEL_REG        0x07c
static bool
clock_set(uint32_t hz, uint32_t divider)
{
	uint32_t a = hz, b = 300000000u, m, n, got;

	while (b) {
		uint32_t t = a % b;

		a = b;
		b = t;
	}
	m = hz / a;
	n = 300000000u / a;
	if (n > 0xffff || m >= n || divider == 0 || divider > 0xfff) {
		return false;
	}
	wr(gcc + RCG_SE5 + 0x14, rd(gcc + RCG_SE5 + 0x14) & ~1u);      /* not the DFS presets */
	wr(gcc + RCG_SE5 + 0x08, m);
	wr(gcc + RCG_SE5 + 0x0c, ~(n - m) & 0xffff);
	wr(gcc + RCG_SE5 + 0x10, ~n & 0xffff);
	wr(gcc + RCG_SE5 + 0x04, 1u | 6u << 8 | 2u << 12);
	wr(gcc + RCG_SE5, rd(gcc + RCG_SE5) | 1);
	for (int i = 0; i < 500 && (rd(gcc + RCG_SE5) & 1); i++) {
		sleep_ms(1);
	}
	got = rcg_rate(rd(gcc + RCG_SE5 + 0x04), rd(gcc + RCG_SE5 + 0x08), rd(gcc + RCG_SE5 + 0x0c));
	if (got != hz) {
		printf("bt: clock %u Hz asked, %u Hz got (command %#x)\n", hz, got, rd(gcc + RCG_SE5));
		return false;
	}
	clock_hz = hz;
	clock_level = 0;
	clock_divider = divider;
	wr(se + GENI_CLK_SEL_REG, 0);
	wr(se + 0x048, divider << 4 | 1);       /* GENI_SER_M_CLK_CFG */
	wr(se + 0x04c, divider << 4 | 1);       /* GENI_SER_S_CLK_CFG */
	return true;
}

/* ---- the UART (GENI, FIFO mode, polled) ------------------------------------------------------------ */
#define GENI_FORCE_DEFAULT      (se + 0x020)
#define GENI_OUTPUT_CTRL        (se + 0x024)
#define GENI_CGC_CTRL           (se + 0x028)
#define GENI_STATUS             (se + 0x040)    /* bit 0: the main sequencer runs a command; bit 12: the secondary */
#define GENI_SER_M_CLK_CFG      (se + 0x048)
#define GENI_SER_S_CLK_CFG      (se + 0x04c)
#define GENI_IF_DISABLE_RO      (se + 0x064)
#define GENI_FW_REVISION_RO     (se + 0x068)    /* [15:8] protocol: 2 = UART */
#define GENI_CLK_SEL            (se + 0x07c)
#define UART_LOOPBACK_CFG       (se + 0x22c)
#define GENI_DMA_MODE_EN        (se + 0x258)
#define UART_TX_TRANS_CFG       (se + 0x25c)    /* bit 0 parity, bit 1: CTS ignored */
#define GENI_TX_PACKING_CFG0    (se + 0x260)
#define GENI_TX_PACKING_CFG1    (se + 0x264)
#define UART_TX_WORD_LEN        (se + 0x268)
#define UART_TX_STOP_BIT_LEN    (se + 0x26c)
#define UART_TX_TRANS_LEN       (se + 0x270)
#define UART_RX_TRANS_CFG       (se + 0x280)    /* bit 3 parity */
#define GENI_RX_PACKING_CFG0    (se + 0x284)
#define GENI_RX_PACKING_CFG1    (se + 0x288)
#define UART_RX_WORD_LEN        (se + 0x28c)
#define UART_RX_STALE_CNT       (se + 0x294)
#define UART_TX_PARITY_CFG      (se + 0x2a4)
#define UART_RX_PARITY_CFG      (se + 0x2a8)
#define UART_MANUAL_RFR         (se + 0x2ac)
#define GENI_M_CMD0             (se + 0x600)
#define GENI_M_IRQ_STATUS       (se + 0x610)
#define GENI_M_IRQ_EN           (se + 0x614)
#define GENI_M_IRQ_CLEAR        (se + 0x618)
#define GENI_S_CMD0             (se + 0x630)
#define GENI_S_CMD_CTRL         (se + 0x634)
#define GENI_S_IRQ_STATUS       (se + 0x640)
#define GENI_S_IRQ_EN           (se + 0x644)
#define GENI_S_IRQ_CLEAR        (se + 0x648)
#define GENI_TX_FIFO            (se + 0x700)
#define GENI_RX_FIFO            (se + 0x780)
#define GENI_TX_FIFO_STATUS     (se + 0x800)
#define GENI_RX_FIFO_STATUS     (se + 0x804)    /* bit 31 last, [30:28] valid bytes of the last word, [24:0] words */
#define GENI_TX_WATERMARK       (se + 0x80c)
#define GENI_RX_WATERMARK       (se + 0x810)
#define GENI_RX_RFR_WATERMARK   (se + 0x814)
#define SE_DMA_TX_IRQ_CLR       (se + 0xc44)
#define SE_DMA_RX_IRQ_CLR       (se + 0xd44)
#define SE_GSI_EVENT_EN         (se + 0xe18)
#define SE_IRQ_EN               (se + 0xe1c)
#define SE_HW_PARAM_0           (se + 0xe24)    /* [21:16] TX FIFO depth in words */
#define SE_HW_PARAM_1           (se + 0xe28)    /* [21:16] RX FIFO depth */
#define SE_DMA_GENERAL_CFG      (se + 0xe30)

#define M_CMD_DONE              (1u << 0)
#define UART_START_TX           (1u << 27)
#define UART_START_READ         (1u << 27)
#define UART_PARAM_RFR_OPEN     (1u << 7)

static uint32_t tx_depth, rx_depth;
static uint8_t ring[8192];
static uint32_t ring_head, ring_tail, ring_lost, s_irq_seen;

static void
rx_start(void)
{
	wr(GENI_S_IRQ_CLEAR, 0xffffffff);
	wr(GENI_S_CMD0, UART_START_READ | UART_PARAM_RFR_OPEN);
}

/* what the receive FIFO has, into the ring */
static void
rx_pump(void)
{
	uint32_t status = rd(GENI_RX_FIFO_STATUS), words = status & 0x01ffffff, s_irq = rd(GENI_S_IRQ_STATUS);

	if (s_irq) {
		s_irq_seen |= s_irq;
		wr(GENI_S_IRQ_CLEAR, s_irq);
	}
	if (words) {
		uint32_t bytes = 4 * (words - 1), valid = status >> 28 & 7;

		bytes += (status & 0x80000000u) && valid ? valid : 4;
		for (uint32_t i = 0; i < words; i++) {
			uint32_t word = rd(GENI_RX_FIFO);

			for (int j = 0; j < 4 && bytes; j++, bytes--) {
				uint32_t next = (ring_head + 1) % sizeof(ring);

				if (next == ring_tail) {
					ring_lost++;
				} else {
					ring[ring_head] = (uint8_t)(word >> (8 * j));
					ring_head = next;
				}
			}
		}
	}
	if (!(rd(GENI_STATUS) & (1u << 12))) {
		rx_start();                     /* (the read ended: an error, or a stale/last condition) */
	}
}

static int
rx_byte(uint32_t timeout_ms)
{
	uint64_t end = now_ms() + timeout_ms;

	for (;;) {
		if (ring_tail != ring_head) {
			uint8_t b = ring[ring_tail];

			ring_tail = (ring_tail + 1) % sizeof(ring);
			return b;
		}
		rx_pump();
		if (ring_tail != ring_head) {
			continue;
		}
		if (now_ms() >= end) {
			return -1;
		}
		delay_for_interval(50, NSEC_PER_USEC);
	}
}

static const char *
uart_init(uint32_t baud)
{
	uint32_t version, sampling = 32;

	/* the wrapper's AHB clocks before any of its registers are read (geni_se_resources_on; agy review) */
	wr(gcc + GCC_VOTE, rd(gcc + GCC_VOTE) | VOTE_QUP1);
	for (int i = 0; i < 100 && (rd(gcc + CBCR_M_AHB) & CLOCK_OFF) && !(rd(gcc + CBCR_M_AHB) & 2); i++) {
		sleep_ms(1);
	}
	version = rd(qup + 4);
	if (version >= 0x20050000u) {           /* QUP_SE_VERSION_2_5 and later: 16 (qcom_geni_serial.c) */
		sampling = 16;
	}
	uart_sampling = sampling;
	if (!clocks_on(baud, sampling)) {
		return "no clock";
	}
	printf("bt: QUP1 version %#x, oversampling %u; the engine's firmware %#x\n", version, sampling, rd(GENI_FW_REVISION_RO));
	if ((rd(GENI_FW_REVISION_RO) >> 8 & 0xff) != 2) {
		return "the serial engine has no UART firmware";
	}
	if (rd(GENI_IF_DISABLE_RO) & 1) {
		return "the serial engine's FIFO interface is disabled";
	}
	tx_depth = rd(SE_HW_PARAM_0) >> 16 & (version >= 0x300a0000u ? 0xffu : 0x3fu);     /* (8 bits from QUP 3.10) */
	rx_depth = rd(SE_HW_PARAM_1) >> 16 & (version >= 0x300a0000u ? 0xffu : 0x3fu);
	if (tx_depth < 4 || rx_depth < 4) {
		return "the serial engine reports no FIFO";
	}
	/* geni_se_init / geni_se_io_init / FIFO mode (qcom-geni-se.c), as hakios.goodix.c does for SPI */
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
	wr(SE_IRQ_EN, rd(SE_IRQ_EN) | 0xf);
	wr(GENI_M_IRQ_EN, rd(GENI_M_IRQ_EN) | 0x7fc0007f);
	wr(GENI_S_IRQ_EN, rd(GENI_S_IRQ_EN) | 0x0fc07f3f);
	wr(GENI_RX_WATERMARK, 2);
	wr(GENI_RX_RFR_WATERMARK, rx_depth - 2);
	wr(GENI_TX_WATERMARK, 0);
	/* 8 bits a character, four to a FIFO word, least significant first: geni_se_config_packing(8, 4, false) */
	wr(GENI_TX_PACKING_CFG0, 0x0004380e);
	wr(GENI_TX_PACKING_CFG1, 0x000c3e0e);
	wr(GENI_RX_PACKING_CFG0, 0x0004380e);
	wr(GENI_RX_PACKING_CFG1, 0x000c3e0e);
	wr(se + 0x254, 0);                      /* GENI_BYTE_GRAN: bits per word / 16 */
	/* 8N1, RTS/CTS (qcom_geni_serial_set_termios); the receiver's RTS automatic */
	wr(UART_LOOPBACK_CFG, 0);
	wr(UART_TX_TRANS_CFG, rd(UART_TX_TRANS_CFG) & ~3u);
	wr(UART_RX_TRANS_CFG, rd(UART_RX_TRANS_CFG) & ~(1u << 3));
	wr(UART_TX_PARITY_CFG, rd(UART_TX_PARITY_CFG) & ~1u);
	wr(UART_RX_PARITY_CFG, rd(UART_RX_PARITY_CFG) & ~1u);
	wr(UART_TX_WORD_LEN, 8);
	wr(UART_RX_WORD_LEN, 8);
	wr(UART_TX_STOP_BIT_LEN, 0);
	wr(UART_RX_STALE_CNT, 10 * 16);
	wr(UART_MANUAL_RFR, 0);
	wr(GENI_CLK_SEL, clock_level & 7);
	wr(GENI_SER_M_CLK_CFG, clock_divider << 4 | 1);
	wr(GENI_SER_S_CLK_CFG, clock_divider << 4 | 1);
	ring_head = ring_tail = 0;
	rx_start();
	printf("bt: UART ready: FIFOs %u/%u words, %u baud\n", tx_depth, rx_depth, baud);
	return NULL;
}

static bool
uart_write(const uint8_t *data, uint32_t length)
{
	uint64_t end = now_ms() + 2000;
	uint32_t i = 0;

	while (rd(GENI_STATUS) & 1) {
		rx_pump();
		if (now_ms() > end) {
			printf("bt: the transmitter stays busy (status %#x)\n", rd(GENI_STATUS));
			return false;
		}
	}
	wr(GENI_M_IRQ_CLEAR, 0xffffffff);
	wr(UART_TX_TRANS_LEN, length);
	wr(GENI_M_CMD0, UART_START_TX);
	while (i < length) {
		if ((rd(GENI_TX_FIFO_STATUS) & 0x0fffffff) >= tx_depth) {
			rx_pump();
			if (now_ms() > end) {
				printf("bt: the transmit FIFO does not drain: the chip's CTS? (%u of %u bytes)\n", i, length);
				return false;
			}
			continue;
		}
		uint32_t word = 0;

		for (int j = 0; j < 4 && i < length; j++, i++) {
			word |= (uint32_t)data[i] << (8 * j);
		}
		wr(GENI_TX_FIFO, word);
	}
	while (!(rd(GENI_M_IRQ_STATUS) & M_CMD_DONE)) {
		rx_pump();
		if (now_ms() > end) {
			printf("bt: the transmission does not end (m_irq %#x): the chip's CTS?\n", rd(GENI_M_IRQ_STATUS));
			return false;
		}
	}
	wr(GENI_M_IRQ_CLEAR, 0xffffffff);
	return true;
}

/* ---- HCI over H4 ----------------------------------------------------------------------------------- */
#define H4_CMD          0x01
#define H4_ACL          0x02
#define H4_EVT          0x04

static uint32_t ibs_wakes, junk_bytes;

static bool
hci_send(uint16_t opcode, const uint8_t *params, uint8_t length)
{
	uint8_t packet[260];

	packet[0] = H4_CMD;
	packet[1] = opcode & 0xff;
	packet[2] = opcode >> 8;
	packet[3] = length;
	if (length) {
		memcpy(packet + 4, params, length);
	}
	return uart_write(packet, 4u + length);
}

/* one event (or ACL packet, skipped): event code and parameters; 0 when nothing came */
static int
hci_event(uint8_t *params, uint32_t capacity, uint32_t *length, uint32_t timeout_ms)
{
	uint64_t end = now_ms() + timeout_ms;

	for (;;) {
		int64_t left = (int64_t)(end - now_ms());
		int type = rx_byte(left > 0 ? (uint32_t)left : 0);

		if (type < 0) {
			return 0;
		}
		if (type == H4_EVT) {
			int code = rx_byte(200), len = rx_byte(200);

			if (code < 0 || len < 0) {
				return 0;
			}
			for (int i = 0; i < len; i++) {
				int b = rx_byte(200);

				if (b < 0) {
					return 0;
				}
				if ((uint32_t)i < capacity) {
					params[i] = (uint8_t)b;
				}
			}
			*length = (uint32_t)len < capacity ? (uint32_t)len : capacity;
			return code;
		}
		if (type == H4_ACL) {
			int h0 = rx_byte(200), h1 = rx_byte(200), l0 = rx_byte(200), l1 = rx_byte(200);

			if (h0 < 0 || h1 < 0 || l0 < 0 || l1 < 0) {
				return 0;
			}
			for (int i = 0; i < (l0 | l1 << 8); i++) {
				(void)rx_byte(200);
			}
			continue;
		}
		if (type == 0xfd) {                     /* in-band sleep's "wake" (if it is still on): acknowledge */
			uint8_t ack = 0xfc;

			ibs_wakes++;
			uart_write(&ack, 1);
			continue;
		}
		junk_bytes++;                           /* 0xfe/0xfc of in-band sleep, or noise */
	}
}

static const char *
event_name(int code)
{
	switch (code) {
	case 0x0e: return "command complete";
	case 0x0f: return "command status";
	case 0x3e: return "LE meta";
	case 0xff: return "vendor";
	default: return "event";
	}
}

/* a command and its command complete: the return parameters after the opcode; -1 on time out */
static int
hci_command(uint16_t opcode, const uint8_t *params, uint8_t length, uint8_t *out, uint32_t capacity, uint32_t timeout_ms)
{
	uint8_t event[260];
	uint32_t event_length = 0;
	uint64_t end;

	if (!hci_send(opcode, params, length)) {
		return -1;
	}
	end = now_ms() + timeout_ms;
	for (;;) {
		int64_t left = (int64_t)(end - now_ms());
		int code = hci_event(event, sizeof(event), &event_length, left > 0 ? (uint32_t)left : 0);

		if (code == 0) {
			printf("bt: command %#06x: no answer in %u ms (s_irq seen %#x, junk %u)\n", opcode, timeout_ms, s_irq_seen,
			    junk_bytes);
			return -1;
		}
		if (code == 0x0e && event_length >= 3 && (event[1] | event[2] << 8) == opcode) {
			uint32_t n = event_length - 3;

			if (n > capacity) {
				n = capacity;
			}
			memcpy(out, event + 3, n);
			return (int)n;
		}
		if (code == 0x0f && event_length >= 4 && (event[2] | event[3] << 8) == opcode) {
			printf("bt: command %#06x: status %#x\n", opcode, event[0]);
			if (event[0] != 0) {
				return -1;
			}
			continue;
		}
		printf("bt: (while waiting for %#06x: %s %#x, %u bytes: %02x %02x %02x %02x)\n", opcode, event_name(code), code,
		    event_length, event[0], event[1], event[2], event[3]);
	}
}

/* ---- the chip's firmware ----------------------------------------------------------------------------- */
#define EDL_PATCH_CMD           0xfc00
#define EDL_PATCH_VER_REQ       0x19
#define EDL_PATCH_TLV_REQ       0x1e
#define EDL_GET_BUILD_INFO      0x20
#define EDL_PATCH_CONFIG        0x28
#define SEGMENT                 243

static bool
send_segments(const char *what, const uint8_t *data, uint32_t size, bool every_acked)
{
	uint8_t cmd[SEGMENT + 2], out[16];
	uint32_t sent = 0, count = 0;
	uint64_t start = now_ms();

	while (sent < size) {
		uint32_t n = size - sent < SEGMENT ? size - sent : SEGMENT;
		bool last = sent + n == size;

		cmd[0] = EDL_PATCH_TLV_REQ;
		cmd[1] = (uint8_t)n;
		memcpy(cmd + 2, data + sent, n);
		if (every_acked || last) {
			int got = hci_command(EDL_PATCH_CMD, cmd, (uint8_t)(n + 2), out, sizeof(out), 3000);

			if (got < 2 || out[0] != 0 || out[1] != EDL_PATCH_TLV_REQ) {
				printf("bt: %s: segment %u (%u bytes at %u) not taken: got %d, %02x %02x\n", what, count, n, sent, got,
				    got > 0 ? out[0] : 0, got > 1 ? out[1] : 0);
				return false;
			}
		} else if (!hci_send(EDL_PATCH_CMD, cmd, (uint8_t)(n + 2))) {
			printf("bt: %s: segment %u could not be sent\n", what, count);
			return false;
		}
		sent += n;
		count++;
	}
	printf("bt: %s: %u bytes in %u segments, %llu ms\n", what, size, count, now_ms() - start);
	return true;
}

/*
 * The link to the chip made faster, as Linux does it (hci_qca.c qca_set_speed, for WCN6750 and the rest of
 * the WCN399x family): right after the version is read and before the patch goes down, RTS deasserted,
 * the vendor command 0xfc48 with the rate's index (qca_set_baudrate), a few milliseconds for the chip,
 * the host's clock to the same rate, RTS back to automatic. The NVM then carries the same index in tag 17
 * (nvm_adjust), so that the chip keeps the rate through its resets -- iOS resets it too.
 * 115200 baud is 11.5 KB/s: an A2DP stream to AirPods is 32 KB/s (966 bytes every 30 ms), and nearly all
 * of it was flushed by the chip ("A2DP packet flushed: L2CAP (chip) flush"). Linux runs this chip at 3.2M.
 * bt_baud=N picks 3200000 (default), 3000000 or 2000000; bt_baud=115200 leaves it. If the chip does not
 * answer at the new rate, the host goes back to 115200 and asks again: Bluetooth as before.
 */
#define EDL_SET_BAUDRATE        0xfc48
static void
speed_up(void)
{
	uint32_t baud = 3200000, hz, divider;
	uint8_t index, out[64], req = EDL_PATCH_VER_REQ;
	uint64_t start = now_ms();
	int got;

	PE_parse_boot_argn("bt_baud", &baud, sizeof(baud));
	switch (baud) {
	case 3200000: index = 17; hz = 102400000; break;
	case 3000000: index = 14; hz = 48000000; break;
	case 2000000: index = 13; hz = 32000000 * 3; break;     /* 96 MHz (8/25): 2M x 16 x 3 */
	default: return;
	}
	if (hz % (baud * uart_sampling) != 0) {
		printf("bt: no clock for %u baud x %u\n", baud, uart_sampling);
		return;
	}
	divider = hz / (baud * uart_sampling);
	wr(UART_MANUAL_RFR, 0x80000002u);       /* UART_MANUAL_RFR_EN | UART_RFR_NOT_READY: the chip holds off */
	if (!hci_send(EDL_SET_BAUDRATE, &index, 1)) {
		wr(UART_MANUAL_RFR, 0);
		return;
	}
	sleep_ms(10);
	bool clocked = clock_set(hz, divider);
	wr(UART_MANUAL_RFR, 0);
	sleep_ms(50);
	rx_pump();
	ring_tail = ring_head;                  /* whatever came during the change (a vendor event, noise) */
	got = clocked ? hci_command(EDL_PATCH_CMD, &req, 1, out, sizeof(out), 500) : -1;
	if (got >= 15 && out[1] == EDL_PATCH_VER_REQ) {
		uart_baud = baud;
		nvm_baud_index = index;
		printf("bt: the link now runs at %u baud (clock %u Hz / %u x %u), %llu ms\n", baud, hz, divider,
		    uart_sampling, now_ms() - start);
		return;
	}
	/* back to 115200: the chip may not have changed at all */
	printf("bt: no answer at %u baud: back to 115200\n", baud);
	if (!clock_set(7372800, 4)) {
		printf("bt: and 115200's clock does not come back either\n");
		return;
	}
	sleep_ms(50);
	rx_pump();
	ring_tail = ring_head;
	got = hci_command(EDL_PATCH_CMD, &req, 1, out, sizeof(out), 500);
	printf("bt: at 115200 again the chip %s\n", got >= 15 ? "answers" : "does not answer either");
}

/*
 * The NVM's tags (btqca.c qca_tlv_check_data): 17 (HCI transport: byte 0 bit 7 software in-band sleep,
 * byte 1 the UART's rate for WCN3991 and later) and 27 (deep sleep, byte 0 bit 0). Both sleeps off, the
 * rate left at 115200 (index 0).
 */
static void
nvm_adjust(uint8_t *nvm, uint32_t size)
{
	uint32_t type_len, length, at = 4;

	if (size < 4) {
		return;
	}
	type_len = nvm[0] | nvm[1] << 8 | nvm[2] << 16 | (uint32_t)nvm[3] << 24;
	if ((type_len & 0xff) == 4 && size >= 8) {      /* an enclosing header: the first set */
		type_len = nvm[4] | nvm[5] << 8 | nvm[6] << 16 | (uint32_t)nvm[7] << 24;
		at = 8;
	}
	length = type_len >> 8;
	printf("bt: NVM type %u, %u bytes of tags\n", type_len & 0xff, length);
	if ((type_len & 0xff) != 2 || at + length > size) {
		return;
	}
	for (uint32_t idx = 0; idx + 12 <= length;) {
		uint8_t *tag = nvm + at + idx;
		uint32_t id = tag[0] | tag[1] << 8, len = tag[2] | tag[3] << 8;
		uint8_t *data = tag + 12;

		if (idx + 12 + len > length) {
			break;
		}
		if (id == 2 && len == 6) {
			printf("bt: NVM address %02x:%02x:%02x:%02x:%02x:%02x\n", data[5], data[4], data[3], data[2], data[1], data[0]);
		} else if (id == 17 && len >= 3) {
			printf("bt: NVM tag 17 was %02x %02x %02x\n", data[0], data[1], data[2]);
			data[0] &= ~0x80;
			data[1] = nvm_baud_index;       /* the link's rate (speed_up); 0, 115200, if it was not changed */
		} else if (id == 27 && len >= 1) {
			printf("bt: NVM tag 27 was %02x\n", data[0]);
			data[0] &= ~0x01;
		}
		idx += 12 + len;
	}
}

static const uint8_t *
fw_file(const char *name, uint64_t *size)
{
	const uint8_t *data = hakios_image_file("fw", name, size, NULL);

	if (data == NULL) {
		printf("bt: no fw/%s in the small image (put the phone's /vendor/bt_firmware/image/%s into fw-bt/)\n", name, name);
	}
	return data;
}

static bool
firmware(void)
{
	uint8_t out[64], cfg[5] = { EDL_PATCH_CONFIG, 0x01, 0, 0, 0 }, req = EDL_PATCH_VER_REQ;
	char patch_name[32], nvm_name[32];
	const uint8_t *patch, *nvm_file;
	uint64_t patch_size = 0, nvm_size = 0;
	uint32_t product, soc;
	uint16_t patch_version, rom;
	uint8_t *nvm;
	int got = -1;

	for (int attempt = 0; attempt < 3 && got < 0; attempt++) {
		got = hci_command(EDL_PATCH_CMD, &req, 1, out, sizeof(out), 1500);
	}
	/* [status][rtype 0x19][length 12][product 4][patch 2][ROM 2][SoC 4] (first run: the length byte is there) */
	if (got < 15 || out[1] != EDL_PATCH_VER_REQ) {
		printf("bt: the chip does not say its version (got %d)\n", got);
		return false;
	}
	product = out[3] | out[4] << 8 | out[5] << 16 | (uint32_t)out[6] << 24;
	patch_version = (uint16_t)(out[7] | out[8] << 8);
	rom = (uint16_t)(out[9] | out[10] << 8);
	soc = out[11] | out[12] << 8 | out[13] << 16 | (uint32_t)out[14] << 24;
	printf("bt: the chip: product %#x, patch %#x, ROM %#x, SoC %#x (Android saw 0x15, 0x5639, 0x102, 0x40140120)\n",
	    product, patch_version, rom, soc);
	speed_up();

	/* Android: ROM 0x0102 -> msbtfw12.mbn, msnv12.bin */
	snprintf(patch_name, sizeof(patch_name), "msbtfw%x%x.mbn", rom >> 8 & 0xf, rom & 0xf);
	snprintf(nvm_name, sizeof(nvm_name), "msnv%x%x.bin", rom >> 8 & 0xf, rom & 0xf);
	patch = fw_file(patch_name, &patch_size);
	nvm_file = fw_file(nvm_name, &nvm_size);
	if (patch == NULL || nvm_file == NULL) {
		return false;
	}
	if (patch_size < 7 || patch[0] != 0x7f || patch[1] != 'E' || patch[2] != 'L' || patch[3] != 'F') {
		printf("bt: %s is not the ELF patch this chip takes\n", patch_name);
		return false;
	}
	got = hci_command(EDL_PATCH_CMD, cfg, sizeof(cfg), out, sizeof(out), 2000);
	if (got < 2 || out[0] != 0 || out[1] != EDL_PATCH_CONFIG) {
		printf("bt: patch config not taken (got %d, %02x %02x)\n", got, got > 0 ? out[0] : 0, got > 1 ? out[1] : 0);
		return false;
	}
	if (!send_segments(patch_name, patch, (uint32_t)patch_size, false)) {
		return false;
	}
	nvm = kalloc_data(nvm_size, Z_WAITOK);
	if (nvm == NULL) {
		return false;
	}
	memcpy(nvm, nvm_file, nvm_size);
	nvm_adjust(nvm, (uint32_t)nvm_size);
	bool ok = send_segments(nvm_name, nvm, (uint32_t)nvm_size, true);
	kfree_data(nvm, nvm_size);
	return ok;
}

/* ---- the radio, from the kernel ---------------------------------------------------------------------- */
struct heard {
	uint8_t address[6];
	int8_t rssi;
	char name[24];
};

static void
scan(uint32_t seconds)
{
	static struct heard heard[64];
	static const uint8_t event_mask[8] = { 0xff, 0xff, 0xfb, 0xff, 0x07, 0xf8, 0xbf, 0x3d };
	static const uint8_t le_mask[8] = { 0x1f, 0, 0, 0, 0, 0, 0, 0 };
	static const uint8_t params[7] = { 0x01, 0x60, 0x00, 0x30, 0x00, 0x00, 0x00 };   /* active, 60 ms / 30 ms */
	uint8_t out[16], enable[2] = { 1, 0 }, ev[260];
	uint32_t count = 0, reports = 0, ev_len = 0;
	uint64_t end;

	hci_command(0x0c01, event_mask, sizeof(event_mask), out, sizeof(out), 1000);
	hci_command(0x2001, le_mask, sizeof(le_mask), out, sizeof(out), 1000);
	if (hci_command(0x200b, params, sizeof(params), out, sizeof(out), 1000) < 1 || out[0] != 0) {
		printf("bt: LE scan parameters not taken (%#x)\n", out[0]);
	}
	if (hci_command(0x200c, enable, 2, out, sizeof(out), 1000) < 1 || out[0] != 0) {
		printf("bt: LE scan not started (%#x)\n", out[0]);
		return;
	}
	printf("bt: listening for LE advertisements for %u s\n", seconds);
	end = now_ms() + seconds * 1000ull;
	while (now_ms() < end) {
		int code = hci_event(ev, sizeof(ev), &ev_len, 200);

		if (code != 0x3e || ev_len < 2 || ev[0] != 0x02) {
			continue;
		}
		/* LE advertising report: count, then each: type, address type, address, data length, data, RSSI */
		uint32_t at = 2;

		for (uint32_t r = 0; r < ev[1] && at + 9 <= ev_len; r++) {
			uint8_t *address = ev + at + 2, data_len = ev[at + 8];
			uint8_t *data = ev + at + 9;
			int8_t rssi = at + 9 + data_len < ev_len ? (int8_t)ev[at + 9 + data_len] : 0;
			uint32_t k;

			reports++;
			for (k = 0; k < count && memcmp(heard[k].address, address, 6) != 0; k++) {
			}
			if (k == count && count < sizeof(heard) / sizeof(heard[0])) {
				memcpy(heard[k].address, address, 6);
				heard[k].rssi = rssi;
				heard[k].name[0] = 0;
				count++;
			}
			if (k < count) {
				if (rssi > heard[k].rssi) {
					heard[k].rssi = rssi;
				}
				for (uint32_t i = 0; i + 1 < data_len;) {       /* AD structures: a name (0x08/0x09) */
					uint8_t l = data[i], t = data[i + 1];

					if (l == 0 || i + 1 + l > data_len) {
						break;
					}
					if ((t == 0x08 || t == 0x09) && heard[k].name[0] == 0) {
						uint32_t n = l - 1 < sizeof(heard[k].name) - 1 ? l - 1 : sizeof(heard[k].name) - 1;

						memcpy(heard[k].name, data + i + 2, n);
						heard[k].name[n] = 0;
					}
					i += 1 + l;
				}
			}
			at += 10 + data_len;
		}
	}
	enable[0] = 0;
	hci_command(0x200c, enable, 2, out, sizeof(out), 1000);
	printf("bt: heard %u LE devices in %u advertisements\n", count, reports);
	for (uint32_t k = 0; k < count && k < 20; k++) {
		printf("bt:   %02x:%02x:%02x:%02x:%02x:%02x  %d dBm  %s\n", heard[k].address[5], heard[k].address[4],
		    heard[k].address[3], heard[k].address[2], heard[k].address[1], heard[k].address[0], heard[k].rssi,
		    heard[k].name);
	}
	printf("bt: RESULT: radio up, %u LE devices heard\n", count);
}

/* ---- to iOS: the controller behind /dev/uart.bluetooth (hakios.bt_ios.c) -------------------------- */
struct hakios_bt_ios_ops {
	bool    (*send_h4)(const uint8_t *pkt, uint32_t len);
	void    (*set_power)(bool on);
	uint8_t bd_addr[6];
};
extern void hakios_bt_ios_init(void);
extern void hakios_bt_publish_service(const uint8_t address[6]);     /* iokit/Kernel/hakios.btservice.cpp */
extern void hakios_bt_ios_attach(const struct hakios_bt_ios_ops *ops);
extern void hakios_bt_ios_rx_h4(const uint8_t *pkt, uint32_t len);

static LCK_GRP_DECLARE(bt_lck_grp, "hakios-bt");
static LCK_MTX_DECLARE(bt_uart_lock, &bt_lck_grp);     /* the UART: the pump below, and writers from userland */
static uint32_t to_ios_packets, from_ios_packets;

/*
 * bt_diag=1 (with hakios.bt_ios.c's): how long each write of iOS's to the chip takes, the chip held off by
 * its CTS included -- an A2DP packet that waits too long is flushed --, and which stray bytes come, when
 */
static uint64_t diag_last_write_ms;
static uint32_t diag_on, diag_writes, diag_slow5, diag_slow20, diag_slow60, diag_max_us, diag_stray[3], diag_stray_logged;
extern void hakios_bt_ios_diag_summary(void);

static uint64_t
now_us(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

static void
diag_stray_byte(uint8_t b)
{
	diag_stray[b == 0xfe ? 0 : b == 0xfd ? 1 : 2]++;
	if (diag_on && diag_stray_logged < 120) {
		diag_stray_logged++;
		printf("bt_diag: stray byte %#04x from the chip (%u ms since the last write from iOS ended)\n", b,
		    (uint32_t)(now_ms() - diag_last_write_ms));
	}
}

static bool
ios_send(const uint8_t *packet, uint32_t length)
{
	bool ok;

	uint64_t start = now_us(), took;

	lck_mtx_lock(&bt_uart_lock);
	ok = uart_write(packet, length);
	lck_mtx_unlock(&bt_uart_lock);
	from_ios_packets++;
	if (diag_on) {
		took = now_us() - start;
		diag_writes++;
		diag_last_write_ms = now_ms();
		if (took > diag_max_us) {
			diag_max_us = (uint32_t)took;
		}
		diag_slow5 += took > 5000;
		diag_slow20 += took > 20000;
		diag_slow60 += took > 60000;
		if (took > 20000) {
			printf("bt_diag: a write from iOS (type %#x, %u bytes) took %llu ms\n", packet[0], length, took / 1000);
		}
	}
	return ok;
}

static struct hakios_bt_ios_ops ios_ops = { .send_h4 = ios_send, .set_power = NULL };

static uint32_t
ring_count(void)
{
	return (ring_head + sizeof(ring) - ring_tail) % sizeof(ring);
}

static uint8_t
ring_peek(uint32_t at)
{
	return ring[(ring_tail + at) % sizeof(ring)];
}

/* the length of the H4 packet at the front of the ring if all of it is there, else 0 (type byte not H4: 1) */
static uint32_t
ring_packet(void)
{
	uint32_t have = ring_count();

	if (have == 0) {
		return 0;
	}
	switch (ring_peek(0)) {
	case H4_EVT:
		return have >= 3 && have >= 3u + ring_peek(2) ? 3u + ring_peek(2) : 0;
	case H4_ACL:
		if (have < 5) {
			return 0;
		}
		uint32_t n = 5u + (ring_peek(3) | ring_peek(4) << 8);
		return have >= n ? n : 0;
	case 0x03:                                      /* SCO */
		return have >= 4 && have >= 4u + ring_peek(3) ? 4u + ring_peek(3) : 0;
	case 0x05:                                      /* ISO */
		if (have < 5) {
			return 0;
		}
		uint32_t m = 5u + ((ring_peek(3) | ring_peek(4) << 8) & 0x3fff);
		return have >= m ? m : 0;
	default:
		return 1;
	}
}

static void
pump_thread(__unused void *arg, __unused wait_result_t wr_)
{
	static uint8_t packet[sizeof(ring)];
	uint64_t last_note = now_ms();

	for (;;) {
		uint32_t n;

		lck_mtx_lock(&bt_uart_lock);
		rx_pump();
		lck_mtx_unlock(&bt_uart_lock);
		while ((n = ring_packet()) != 0) {
			if (n == 1) {
				uint8_t b = ring_peek(0);

				ring_tail = (ring_tail + 1) % sizeof(ring);
				diag_stray_byte(b);
				if (b == 0xfd) {                /* in-band sleep's "wake", if it is on after all */
					uint8_t ack = 0xfc;

					ios_send(&ack, 1);
					ibs_wakes++;
				} else {
					junk_bytes++;
				}
				continue;
			}
			for (uint32_t i = 0; i < n; i++) {
				packet[i] = ring_peek(i);
			}
			ring_tail = (ring_tail + n) % sizeof(ring);
			hakios_bt_ios_rx_h4(packet, n);
			to_ios_packets++;
		}
		if (now_ms() - last_note > (diag_on ? 10000u : 60000u)) {
			last_note = now_ms();
			printf("bt: to iOS %u packets, from iOS %u; junk %u, wakes %u, lost %u, s_irq %#x\n", to_ios_packets,
			    from_ios_packets, junk_bytes, ibs_wakes, ring_lost, s_irq_seen);
			if (diag_on) {
				printf("bt_diag: writes from iOS %u: over 5 ms %u, over 20 ms %u, over 60 ms %u, longest %u us; stray bytes "
				    "0xfe %u, 0xfd %u, other %u\n", diag_writes, diag_slow5, diag_slow20, diag_slow60, diag_max_us,
				    diag_stray[0], diag_stray[1], diag_stray[2]);
				hakios_bt_ios_diag_summary();
			}
		}
		delay_for_interval(500, NSEC_PER_USEC);
	}
}

/* EDL_WRITE_BD_ADDR (btqca.c qca_set_bdaddr): six bytes, least significant first; the answer is a vendor event */
static void
set_address(void)
{
	/* Android's on this phone (persist.vendor.service.bdroid.bdaddr): 02:00:00:00:00:01 */
	static const uint8_t address[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };       /* (sent as is: read back reversed otherwise) */
	uint8_t ev[64];
	uint32_t ev_len = 0;
	int code;

	for (int i = 0; i < 6; i++) {
		ios_ops.bd_addr[i] = address[5 - i];      /* (least significant first, as HCI has it) */
	}
	if (!hci_send(0xfc14, address, 6)) {
		return;
	}
	code = hci_event(ev, sizeof(ev), &ev_len, 1000);
	printf("bt: address set: answer %s %#x, %u bytes: %02x %02x %02x\n", event_name(code), code, ev_len, ev[0], ev[1], ev[2]);
}

static void
bt_run(void)
{
	uint32_t seconds = 10;
	uint8_t out[64];
	const char *why;
	int got;

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	gcc = ml_io_map(GCC_PHYS, GCC_SIZE);
	se = ml_io_map(SE_PHYS, SE_SIZE);
	qup = ml_io_map(QUP1_PHYS, QUP1_SIZE);
	if (!tlmm || !gcc || !se || !qup) {
		printf("bt: RESULT: registers not mapped\n");
		return;
	}
	power_on();
	why = uart_init(115200);
	if (why != NULL) {
		printf("bt: RESULT: UART: %s\n", why);
		return;
	}
	if (!firmware()) {
		printf("bt: RESULT: firmware not loaded (in-band sleep wakes %u, junk %u, lost %u)\n", ibs_wakes, junk_bytes, ring_lost);
		return;
	}
	sleep_ms(100);
	got = -1;
	for (int attempt = 0; attempt < 2 && got < 0; attempt++) {
		got = hci_command(0x0c03, NULL, 0, out, sizeof(out), 3000);             /* HCI reset */
	}
	if (got < 1 || out[0] != 0) {
		printf("bt: RESULT: HCI reset failed (%d, %#x)\n", got, got > 0 ? out[0] : 0);
		return;
	}
	if (hci_command(0x1009, NULL, 0, out, sizeof(out), 1000) >= 7 && out[0] == 0) {         /* BD_ADDR */
		printf("bt: the radio's address %02x:%02x:%02x:%02x:%02x:%02x\n", out[6], out[5], out[4], out[3], out[2], out[1]);
	}
	if (hci_command(0x1001, NULL, 0, out, sizeof(out), 1000) >= 9 && out[0] == 0) {         /* local version */
		printf("bt: HCI version %u rev %#x, LMP %u subversion %#x, maker %#x\n", out[1], out[2] | out[3] << 8, out[4],
		    out[7] | out[8] << 8, out[5] | out[6] << 8);
	}
	set_address();
	if (hci_command(0x1009, NULL, 0, out, sizeof(out), 1000) >= 7 && out[0] == 0) {
		printf("bt: the radio's address now %02x:%02x:%02x:%02x:%02x:%02x\n", out[6], out[5], out[4], out[3], out[2], out[1]);
	}
	PE_parse_boot_argn("bt_scan", &seconds, sizeof(seconds));
	if (seconds) {
		scan(seconds);
	}
	/* then the controller is iOS's: bt_ios=0 keeps it the kernel's */
	uint32_t give = 1;
	thread_t thread;

	PE_parse_boot_argn("bt_ios", &give, sizeof(give));
	PE_parse_boot_argn("bt_diag", &diag_on, sizeof(diag_on));
	if (!give) {
		return;
	}
	if (kernel_thread_start(pump_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("bt: no pump thread: iOS gets no controller\n");
		return;
	}
	thread_deallocate(thread);
	hakios_bt_ios_attach(&ios_ops);
	printf("bt: the controller is iOS's now (/dev/uart.bluetooth), %u baud\n", uart_baud);
}

static void
bt_thread(__unused void *arg, __unused wait_result_t wr_)
{
	uint32_t delay = 20;

	PE_parse_boot_argn("bt_delay", &delay, sizeof(delay));
	delay_for_interval(delay, NSEC_PER_SEC);
	printf("bt: starting\n");
	bt_run();
}

void
hakios_bt_init(void)
{
	uint32_t on = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("bt", &on, sizeof(on)) || on == 0) {
		return;
	}
	hakios_bt_ios_init();                   /* /dev/uart.bluetooth and friends, before iOS looks for them */
	{
		/* ... and the "bluetooth" service with this phone's address (Android's), most significant first */
		static const uint8_t mac[6] = { 0x02, 0x00, 0x00, 0x00, 0x00, 0x01 };

		hakios_bt_publish_service(mac);
	}
	if (kernel_thread_start(bt_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("bt: no thread\n");
		return;
	}
	thread_deallocate(thread);
	printf("bt: Bluetooth bring-up starts in the background (bt=1)\n");
}

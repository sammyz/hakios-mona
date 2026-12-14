/*
 * The phone's sound, step 3: what the audio DSP's services are told so that the speakers play.
 * Every address and number below belongs to the POCO X5 Pro (redwood), and nothing here happens
 * unless boot-arg sound=N asks for it, with adsp=1 (hakios.adsp.c), which starts the DSP and
 * calls hakios_sound_dsp_up() once its audio services are up.
 *
 * Under Android the speakers' sound goes from the audio server through three of the DSP's
 * services: ASM, a stream the samples are written into; ADM, the matrix that routes a stream to
 * a device path ("COPP"); and AFE, the port at the SoC's interface. The two amplifiers
 * (hakios.speaker.c) sit on the primary TDM interface, which the DSP runs: Android's
 * PRI_TDM_RX_0, AFE port 0x9000 in group 0x9100 (with 0x9002, unused). The samples themselves
 * lie in memory of ours that the DSP reads through the application processors' SMMU, as
 * stream 0x1801 (Android: qcom,msm-audio-ion, iommus <&apps_smmu 0x1801 0>, its addresses from
 * 0x10000000, and the stream's low four bits in bits 32 to 35 of every address the DSP is given:
 * qcom,smmu-sid-mask 0xf, msm_audio_ion.c).
 *
 *   sound=1  the port: the TDM pins to the interface, the interface's bit clock, the group, the
 *            port, started; whether the bit clock and the frame sync then toggle at the pins is
 *            looked at; held for sound_secs (default 3), then everything stopped and put back
 *   sound=2  ... and a stream: our memory shown to the DSP through the SMMU, a device path
 *            (ADM) to the port, an ASM stream routed to it, and a test tone -- 1 kHz at -20 dBFS,
 *            both channels -- written into it for sound_secs (at most 3); the DSP's "written"
 *            events say whether it takes the samples at 48 kHz. The amplifiers stay off.
 *   sound=3  ... and the amplifiers, with the tone playing: set up as Android's driver sets them
 *            up, started once the clock runs, faded in to sound_below eighths of a dB under
 *            Android's own level (default 160: 20 dB under, the least it may be is 0), faded
 *            out and powered down at the end. Audible.
 *   sound=4  what iOS plays (/dev/hakios-audio, hakios.audio.c), until the run ends: the port
 *            and the stream as above, kept running (silence when iOS writes nothing); the
 *            amplifiers set up once and powered down, started and faded in (the driver's quick
 *            fade) whenever a write is not silence, stopped after three seconds of silence; their
 *            level is what is set on the plug-in's volume control (ioctl HAKIOS_AUDIO_SET_VOLUME):
 *            so far under sound_below, which stays the loudest, and at 0 they stay off. (iOS sets
 *            that control only once, to the top, and applies its volume to the samples itself --
 *            see userland/src/audio_plugin.c --; at its volume 0 it writes silence, and the
 *            amplifiers stay off for that too.) On their way the samples go through the speakers'
 *            guard (hakios.guard.c), in place of the DSP's speaker protection that Android has:
 *            sound_gain eighths of a dB of gain (default and most 96, 12 dB: iOS's own processing
 *            keeps its top that far under full scale), a high-pass filter, three averages of the
 *            power at the speakers and a peak limiter. sound_guard_as=N, for a test: the guard
 *            reckons the amplifiers N eighths of a dB under Android's level (louder than they are)
 *            and holds back as it would there -- with sound_below=720 (the amplifiers at -90 dB)
 *            what it does at the loudest can be seen in the log and the recording without a sound.
 *
 * The numbers are Android's own, from the phone's live device tree (qcom,msm-dai-tdm-pri-rx and
 * its port, the pins pri_tdm_*_active), its mixer paths (the speaker: PRI_TDM_RX_0 at 48 kHz,
 * two channels, S32_LE) and its kernel (Xiaomi's hakios-s-oss, techpack/audio: asoc/lahaina.c,
 * asoc/msm-dai-q6-v2.c, dsp/q6afe.c, dsp/q6adm.c, dsp/q6asm.c):
 *   - the bit clock: the interface's internal one (clock 0x200, "PRI_TDM_IBIT"), attribute 4
 *     ("invert, couple no", msm-dai-q6-v2.c's default; the tree names none), at 48000 x 32 bits x
 *     2 slots = 3.072 MHz -- the machine driver sets that rate itself (lahaina.c, which on redwood
 *     halves its four slots to two: "Using default tdm max slot: 4" in Android's log), not the
 *     tree's 1.536 MHz
 *   - the group: ports 0x9000 and 0x9002, two 32-bit slots, mask 3, 48 kHz
 *   - the port: two channels of 32 bits at 48 kHz, linear PCM; sync mode 0, sync source 1, data
 *     out 0, inverted sync 1, data delay 1; slot mapping: channels at byte offsets 0 and 4 (slot
 *     0, the amplifier at 0x35; slot 1, the one at 0x34), MSB-aligned
 *   - the pins: GPIO 97 (bit clock) and 100 (frame sync) function mi2s0, 8 mA, no pull, output
 *     high; 98 and 99 (data in and out) function mi2s0, 8 mA, no pull (pinctrl-yupik.c: function
 *     1 for all four)
 *   - the path: ADM's device open (version 5) for playback to port 0x9000 with no processing
 *     (topology 0x10312), two channels, 24 bits, 48 kHz; the stream: ASM session 1, stream 1,
 *     opened for writing linear PCM of 16 bits, no processing (0x10c68), routed to that path
 *
 * What is started is stopped, and what is written is put back, when the time is over -- or, if
 * the DSP is to be shut down earlier (the run's end), before that (hakios_sound_dsp_down()).
 * The amplifiers are powered down on a panic's way out (hakios_sound_quiesce()).
 *
 * Message layouts: the files above, and Linux's sound/soc/qcom/qdsp6/ (q6afe.c, q6adm.c,
 * q6asm.c); the SMMU: hakios.wifi.c, which does the same for the Wi-Fi's stream.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSAtomic.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/hakios.audio.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern kern_return_t thread_terminate(thread_t thread);
extern void loader_log_putc(char c);
extern void loader_log_line(const char *line);   /* one lock and one interrupt mask a line, not a character (build/agy-spk-crash) */
extern bool hakios_adsp_is_mona(void);

typedef bool (*hakios_gpr_events_t)(uint32_t src_port, uint32_t dest_port, uint32_t opcode, uint32_t token,
    const uint32_t *words, uint32_t bytes);
extern bool hakios_adsp_gpr(uint32_t src_port, uint32_t dest_port, uint32_t token, uint32_t opcode, const void *payload,
    uint32_t length, uint32_t ms, struct hakios_apr_answer *answer);
extern void hakios_adsp_gpr_events(hakios_gpr_events_t handler);

static bool sound_mona;

/* The SMMU's match registers and contexts are found free and taken by the Wi-Fi's start as well (hakios.wifi.c). */
extern lck_mtx_t hakios_smmu_lock;

static LCK_GRP_DECLARE(sound_lock_group, "hakios-sound");
static LCK_MTX_DECLARE(sound_lock, &sound_lock_group);  /* the path being set up or taken down */

/* sound_spkr_stage: 0 the file only, 1 and the graph 3 s dry, 2 and the pins read, 3 and the chip IDs, 4+ all */
static uint32_t spkr_stage = 9;
/* sound_pin_toggle=N (6..9): in the middle of the tone, lpi_gpioN becomes a plain output toggled at 1 kHz for half a
 * second, then goes back to func2 -- a buzz says that pin reaches the amplifiers' data input */
static uint32_t pin_toggle;
static uint32_t level, seconds = 3, below = 240, pause_ms = 1000, gain = HAKIOS_GUARD_MAX_GAIN;
static uint32_t guard_as = UINT32_MAX;  /* boot-arg sound_guard_as=N: the guard reckons the amplifiers at most N under (a test) */
static char last_write[96] = "nothing written";

/* ---- what is said: to the loader's log as well, as it happens ---------------------------------------- */

static int say(const char *format, ...) __printflike(1, 2);

static int
say(const char *format, ...)
{
	char line[400];
	va_list list;
	int length;

	va_start(list, format);
	length = vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
	printf("%s", line);
	return length;
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static uint64_t
now_us(void)
{
	uint64_t nanoseconds;

	absolutetime_to_nanoseconds(mach_absolute_time(), &nanoseconds);
	return nanoseconds / 1000;
}

/* The time of day (UTC, as the host gave it: boot-arg epoch) and since the kernel began, for whoever listens. */
static void
say_when(const char *what)
{
	clock_sec_t secs;
	clock_usec_t usecs;
	uint64_t up = now_us();

	clock_get_calendar_microtime(&secs, &usecs);
	say("sound: %s at %02lu:%02lu:%02lu.%01u UTC (%llu.%01llu s after the kernel began)\n", what, (unsigned long)(secs / 3600 % 24),
	    (unsigned long)(secs / 60 % 60), (unsigned long)(secs % 60), (unsigned)(usecs / 100000), up / 1000000, up / 100000 % 10);
}

/* Time for the loader to note what has just been said, before something not yet seen to be harmless. */
static void
announce(const char *what)
{
	say("sound: %s\n", what);
	if (pause_ms) {
		sleep_ms(pause_ms);
	}
}

static uint32_t __attribute__((noinline))
rd(vm_offset_t address)
{
	uint32_t value;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (address) : "memory");
	return value;
}

static void __attribute__((noinline))
wr(vm_offset_t address, uint32_t value)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (value), "r" (address) : "memory");
}

struct block {
	const char *name;
	uint32_t phys, size;
	vm_offset_t base;
};

static uint32_t
get(struct block *b, const char *name, uint32_t offset)
{
	uint32_t value;

	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	value = rd(b->base + offset);
	say("sound: %s %s (%#x) = %#x\n", b->name, name, b->phys + offset, value);
	return value;
}

static void
put(struct block *b, const char *name, uint32_t offset, uint32_t value)
{
	if (b->base == 0) {
		b->base = ml_io_map(b->phys, b->size);
	}
	say("sound: about to write %s %s at %#x: %#x\n", b->name, name, b->phys + offset, value);
	snprintf(last_write, sizeof(last_write), "wrote %#x to %s %s at %#x", value, b->name, name, b->phys + offset);
	wr(b->base + offset, value);
}

/* ---- the TDM / I2S pins ------------------------------------------------------------------------------- */

static struct block tlmm = { "pin controller", 0x0f100000, 0x100000 };
static struct block lpi = { "LPASS pin controller", 0x03440000, 0x10000 };     /* mona: lpi_pinctrl@3440000 */
#define GPIO_CFG(n)             (0x1000u * (n))         /* [1:0] pull, [5:2] function, [8:6] drive (mA / 2 - 1), [9] output */
#define GPIO_IO(n)              (0x1000u * (n) + 4)     /* bit 0 in, bit 1 out */
#define CFG_MI2S0               (1u << 2)
#define CFG_LPI_FUNC2           (2u << 2)               /* mona: quin_mi2s_pinctrl lpi_i2s1_* func2 */
#define CFG_8MA                 (3u << 6)
#define CFG_OUTPUT              (1u << 9)

static const struct {
	unsigned pin;
	const char *name;
	uint32_t cfg, io;               /* Android's active state */
} tdm_pins[] = {
	{ 97, "gpio97 (bit clock)", CFG_MI2S0 | CFG_8MA | CFG_OUTPUT, 2 },
	{ 100, "gpio100 (frame sync)", CFG_MI2S0 | CFG_8MA | CFG_OUTPUT, 2 },
	{ 98, "gpio98 (data in)", CFG_MI2S0 | CFG_8MA, 0 },
	{ 99, "gpio99 (data out)", CFG_MI2S0 | CFG_8MA, 0 },
}, mona_i2s_pins[] = {
	/* mona live.nodes.json: quin_mi2s_pinctrl -> lpi_i2s1_* at lpi_pinctrl@3440000 */
	{ 6, "lpi_gpio6 (quin_mi2s sck)", CFG_LPI_FUNC2 | CFG_8MA | CFG_OUTPUT, 2 },
	{ 7, "lpi_gpio7 (quin_mi2s ws)", CFG_LPI_FUNC2 | CFG_8MA | CFG_OUTPUT, 2 },
	{ 8, "lpi_gpio8 (quin_mi2s sd0)", CFG_LPI_FUNC2 | CFG_8MA | CFG_OUTPUT, 2 },
	{ 9, "lpi_gpio9 (quin_mi2s sd1)", CFG_LPI_FUNC2 | CFG_8MA | CFG_OUTPUT, 2 },
};
#define TDM_PINS                4
static uint32_t found_cfg[TDM_PINS], found_io[TDM_PINS];
static bool pins_taken;

static void
pins_on(void)
{
	struct block *b = sound_mona ? &lpi : &tlmm;

	for (unsigned i = 0; i < TDM_PINS; i++) {
		unsigned pin = sound_mona ? mona_i2s_pins[i].pin : tdm_pins[i].pin;
		const char *name = sound_mona ? mona_i2s_pins[i].name : tdm_pins[i].name;

		found_cfg[i] = get(b, name, GPIO_CFG(pin));
		found_io[i] = get(b, name, GPIO_IO(pin));
	}
	pins_taken = true;
	for (unsigned i = 0; i < TDM_PINS; i++) {
		unsigned pin = sound_mona ? mona_i2s_pins[i].pin : tdm_pins[i].pin;
		const char *name = sound_mona ? mona_i2s_pins[i].name : tdm_pins[i].name;
		uint32_t cfg = sound_mona ? mona_i2s_pins[i].cfg : tdm_pins[i].cfg;
		uint32_t io = sound_mona ? mona_i2s_pins[i].io : tdm_pins[i].io;

		put(b, name, GPIO_IO(pin), io);
		put(b, name, GPIO_CFG(pin), cfg);
	}
}

static void
pins_off(void)
{
	struct block *b = sound_mona ? &lpi : &tlmm;

	if (!pins_taken) {
		return;
	}
	for (unsigned i = 0; i < TDM_PINS; i++) {
		unsigned pin = sound_mona ? mona_i2s_pins[i].pin : tdm_pins[i].pin;
		const char *name = sound_mona ? mona_i2s_pins[i].name : tdm_pins[i].name;

		put(b, name, GPIO_CFG(pin), found_cfg[i]);
		put(b, name, GPIO_IO(pin), found_io[i] & 2);
		get(b, name, GPIO_CFG(pin));
	}
	pins_taken = false;
}

/* Whether a pin toggles: read many times as fast as it goes. */
static void
pin_activity(unsigned pin, const char *name, uint32_t *changes, uint32_t *ones)
{
	struct block *b = sound_mona ? &lpi : &tlmm;
	uint32_t last = rd(b->base + GPIO_IO(pin)) & 1, reads = 20000;
	uint64_t began = now_us();

	*changes = *ones = 0;
	for (uint32_t i = 0; i < reads; i++) {
		uint32_t now = rd(b->base + GPIO_IO(pin)) & 1;

		*changes += now != last;
		*ones += now;
		last = now;
	}
	say("sound: %s: %u changes and %u ones in %u reads (%llu us)\n", name, *changes, *ones, reads, now_us() - began);
}

/* ---- APR ------------------------------------------------------------------------------------------- */

#define APR_SVC_AFE             4
#define APR_SVC_ASM             7
#define APR_SVC_ADM             8
#define APR_BASIC_RSP_RESULT    0x000110e8u
#define APR_WAIT_MS             5000    /* (Linux audioreach waits 5 s: a graph open can take more than one) */

static const char *
dsp_error(uint32_t status)
{
	static const char *const names[] = { "ok", "failed", "bad parameter", "unsupported", "version", "unexpected", "panic",
		                             "no resource", "bad handle", "already", "not ready", "pending", "busy", "aborted",
		                             "preempted", "continue", "immediate", "not implemented", "need more", "no memory",
		                             "not there" };

	return status < sizeof(names) / sizeof(names[0]) ? names[status] : "an error this does not know";
}

/*
 * One command, its answer waited for: true if the answer is the basic one with status 0, or the
 * opcode `wanted' (then in *answer).
 */
static bool
command(const char *what, uint8_t service, uint16_t port, uint32_t opcode, const void *payload, uint32_t length, uint32_t wanted,
    struct hakios_apr_answer *answer)
{
	struct hakios_apr_answer local;

	if (answer == NULL) {
		answer = &local;
	}
	snprintf(last_write, sizeof(last_write), "sent %s (opcode %#x)", what, opcode);
	if (!hakios_adsp_apr(service, port, 0, opcode, payload, length, APR_WAIT_MS, answer)) {
		say("sound: %s (opcode %#x to service %u, port %#x): NO ANSWER\n", what, opcode, service, port);
		return false;
	}
	if (answer->opcode == APR_BASIC_RSP_RESULT && answer->words[0] == opcode) {
		say("sound: %s: %s%s\n", what, answer->words[1] == 0 ? "done" : "REFUSED: ", answer->words[1] == 0 ? "" :
		    dsp_error(answer->words[1]));
		return answer->words[1] == 0 && wanted == 0;
	}
	if (wanted != 0 && answer->opcode == wanted) {
		return true;
	}
	say("sound: %s: an answer not expected: opcode %#x, %u bytes: %#x %#x\n", what, answer->opcode, answer->length,
	    answer->words[0], answer->words[1]);
	return false;
}

/* ---- AFE: the port ---------------------------------------------------------------------------------- */

#define AFE_PORT_CMD_DEVICE_START               0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP                0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2               0x000100efu
#define AFE_SVC_CMD_SET_PARAM                   0x000100f3u
#define AFE_MODULE_AUDIO_DEV_INTERFACE          0x0001020cu
#define AFE_PARAM_ID_TDM_CONFIG                 0x0001029du
#define AFE_MODULE_TDM                          0x0001028au
#define AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG   0x00010297u
#define AFE_MODULE_GROUP_DEVICE                 0x00010254u
#define AFE_PARAM_ID_GROUP_DEVICE_ENABLE        0x00010256u
#define AFE_PARAM_ID_GROUP_DEVICE_TDM_CONFIG    0x0001029eu
#define AFE_MODULE_CLOCK_SET                    0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET                  0x00010290u

#define PORT                    0x9000          /* PRI_TDM_RX_0 */
#define GROUP                   0x9100          /* PRI_TDM_RX */
#define GROUP_OTHER_PORT        0x9002
#define PORT_INVALID            0xffff
#define CLOCK_PRI_TDM_IBIT      0x200
#define CLOCK_INVERT_COUPLE_NO  4
#define RATE                    48000
#define SLOTS                   2
#define SLOT_BITS               32
#define PORT_BITS               32              /* the mixer path's S32_LE */

struct afe_param {
	uint32_t module, param;
	uint16_t size, reserved;
} __attribute__((packed));

struct afe_clock_set {
	uint32_t version, id, hz;
	uint16_t attribute, root;
	uint32_t enable;
} __attribute__((packed));

struct afe_group_tdm {
	uint32_t version;
	uint16_t group, reserved;
	uint16_t ports[8];
	uint32_t channels, rate, bits;
	uint16_t slots, slot_bits;
	uint32_t slot_mask;
} __attribute__((packed));

struct afe_group_enable {
	uint16_t group, enable;
} __attribute__((packed));

struct afe_tdm {
	uint32_t version, channels, rate, bits;
	uint16_t data_format, sync_mode, sync_source, slots, data_out, invert_sync, data_delay, slot_bits;
	uint32_t slot_mask;
} __attribute__((packed));

struct afe_slot_mapping {
	uint32_t version;
	uint16_t channels, bits;
	uint32_t align;
	uint16_t offsets[8];
} __attribute__((packed));

/* A parameter for the AFE as a whole (its clocks, its groups): in the packet, not in shared memory. */
static bool
afe_service_param(const char *what, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	uint32_t *head = (uint32_t *)packet;
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	head[0] = (uint32_t)sizeof(*p) + size;          /* payload size; address 0 and handle 0: in band */
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, 0, AFE_SVC_CMD_SET_PARAM, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

/* A parameter of the port. */
static bool
afe_port_param(const char *what, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t packet[16 + sizeof(struct afe_param) + 64];
	struct afe_param *p = (struct afe_param *)(packet + 16);

	bzero(packet, sizeof(packet));
	*(uint16_t *)packet = PORT;
	*(uint16_t *)(packet + 2) = (uint16_t)(sizeof(*p) + size);
	p->module = module;
	p->param = param;
	p->size = size;
	memcpy(packet + 16 + sizeof(*p), data, size);
	return command(what, APR_SVC_AFE, 0, AFE_PORT_CMD_SET_PARAM_V2, packet, 16 + (uint32_t)sizeof(*p) + size, 0, NULL);
}

static bool clock_on, group_on, port_on;

static bool
afe_clock(bool on)
{
	struct afe_clock_set clock = { 1, CLOCK_PRI_TDM_IBIT, RATE * SLOT_BITS * SLOTS, CLOCK_INVERT_COUPLE_NO, 0, on };

	return afe_service_param(on ? "the TDM bit clock (0x200) at 3.072 MHz, on" : "the TDM bit clock, off", AFE_MODULE_CLOCK_SET,
	           AFE_PARAM_ID_CLOCK_SET, &clock, sizeof(clock));
}

static bool
afe_on(void)
{
	struct afe_group_tdm group = {
		.version = 1, .group = GROUP, .ports = { PORT, GROUP_OTHER_PORT, PORT_INVALID, PORT_INVALID, PORT_INVALID,
		                                         PORT_INVALID, PORT_INVALID, PORT_INVALID },
		.channels = SLOTS, .rate = RATE, .bits = SLOT_BITS, .slots = SLOTS, .slot_bits = SLOT_BITS, .slot_mask = 3,
	};
	struct afe_group_enable enable = { GROUP, 1 };
	struct afe_tdm tdm = {
		.version = 1, .channels = 2, .rate = RATE, .bits = PORT_BITS, .data_format = 0, .sync_mode = 0, .sync_source = 1,
		.slots = SLOTS, .data_out = 0, .invert_sync = 1, .data_delay = 1, .slot_bits = SLOT_BITS, .slot_mask = 3,
	};
	struct afe_slot_mapping mapping = { .version = 1, .channels = 2, .bits = PORT_BITS, .align = 0,
		                            .offsets = { 0, 4, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff } };
	uint16_t start[2] = { PORT, 0 };

	announce("the DSP is asked for the TDM interface's bit clock, the group, the port and its start (AFE)");
	clock_on = afe_clock(true);
	if (!clock_on) {
		return false;
	}
	group_on = afe_service_param("the group 0x9100: ports 0x9000 0x9002, 2 slots of 32 bits, 48 kHz", AFE_MODULE_GROUP_DEVICE,
	    AFE_PARAM_ID_GROUP_DEVICE_TDM_CONFIG, &group, sizeof(group)) &&
	    afe_service_param("the group 0x9100, on", AFE_MODULE_GROUP_DEVICE, AFE_PARAM_ID_GROUP_DEVICE_ENABLE, &enable,
	    sizeof(enable));
	if (!group_on) {
		return false;
	}
	if (!afe_port_param("the port 0x9000: 2 channels of 32 bits at 48 kHz in 2 slots, sync 0 1, inverted, delay 1",
	    AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_PARAM_ID_TDM_CONFIG, &tdm, sizeof(tdm)) ||
	    !afe_port_param("the port's slots: channels at bytes 0 and 4", AFE_MODULE_TDM, AFE_PARAM_ID_PORT_SLOT_MAPPING_CONFIG,
	    &mapping, sizeof(mapping))) {
		return false;
	}
	port_on = command("the port 0x9000, started", APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_START, start, sizeof(start), 0, NULL);
	return port_on;
}

static void
afe_off(void)
{
	uint16_t stop[2] = { PORT, 0 };
	struct afe_group_enable disable = { GROUP, 0 };

	if (port_on) {
		command("the port 0x9000, stopped", APR_SVC_AFE, 0, AFE_PORT_CMD_DEVICE_STOP, stop, sizeof(stop), 0, NULL);
		port_on = false;
	}
	if (group_on) {
		afe_service_param("the group 0x9100, off", AFE_MODULE_GROUP_DEVICE, AFE_PARAM_ID_GROUP_DEVICE_ENABLE, &disable,
		    sizeof(disable));
		group_on = false;
	}
	if (clock_on) {
		afe_clock(false);
		clock_on = false;
	}
}

/* ---- mona: Q6PRM + AudioReach/SPF over GPR ("adsp_apps") ------------------------------------------------ */

#define GPR_APM_IID                     1u
#define GPR_PRM_IID                     2u
#define GPR_GRAPH_PORT                  0x10000001u
#define GPR_BASIC_RSP_RESULT            0x02001005u

#define PRM_CMD_REQUEST_HW_RSC          0x0100100fu
#define PRM_CMD_RSP_REQUEST_HW_RSC      0x02001002u
#define PRM_CMD_RELEASE_HW_RSC          0x01001010u
#define PRM_CMD_RSP_RELEASE_HW_RSC      0x02001003u
#define PARAM_ID_RSC_HW_CORE            0x08001032u
#define PARAM_ID_RSC_AUDIO_HW_CLK       0x0800102cu
#define Q6PRM_HW_CORE_ID_LPASS          1u
#define Q6PRM_HW_CORE_ID_DCODEC         2u
#define LPASS_CLK_ID_QUI_MI2S_IBIT      0x100u  /* q6prm.h PRI_MI2S_IBIT: the speaker is on MI2S-LPAIF_VA-RX-PRIMARY (was quinary 0x10b) */
#define LPASS_CLK_ATTR_COUPLE_NO        1u

#define APM_CMD_GRAPH_OPEN              0x01001000u
#define APM_CMD_GRAPH_PREPARE           0x01001001u
#define APM_CMD_GRAPH_START             0x01001002u
#define APM_CMD_GRAPH_STOP              0x01001003u
#define APM_CMD_GRAPH_CLOSE             0x01001004u
#define APM_CMD_SET_CFG                 0x01001006u
#define APM_CMD_SHARED_MEM_MAP_REGIONS  0x0100100cu
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS 0x0100100du
#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS 0x02001001u

#define MODULE_ID_WR_SHARED_MEM_EP      0x07001000u
#define MODULE_ID_I2S_SINK              0x0700100au
#define MODULE_ID_PCM_CNV               0x07001003u
#define AR_CNV_IID                      0x00006003u
/* sound_dec=1 (with sound_cnv=1): a PCM decoder after the shared memory end point, as Android's graph has */
#define MODULE_ID_PCM_DEC               0x07001005u
#define AR_DEC_IID                      0x00006004u
static uint32_t graph_dec;
/* sound_replay=1: Android's own speaker graph and calibration, byte for byte (hakios.sound_replay.h) */
#define RP_SHMEM_IID                    0x000040bdu     /* its WR_SHARED_MEM_EP */
static uint32_t sound_replay;
/* sound_cnv=1: shmem -> PCM_CNV -> I2S_SINK, as Android's and Linux's graphs have a converter before the sink */
static uint32_t graph_cnv;
#define AR_SG_ID                        0x00004001u
#define AR_CONT_ID                      0x00005001u
#define AR_SHMEM_IID                    0x00006001u
static uint32_t shmem_iid = AR_SHMEM_IID;      /* where the periods go (sound_replay: Android's) */
#define AR_I2S_IID                      0x00006002u
/* sound_tx=1: the speakers' feedback path, as Android opens MI2S-LPAIF_VA-TX-PRIMARY before the speaker's RX */
#define MODULE_ID_RD_SHARED_MEM_EP      0x07001001u
#define MODULE_ID_I2S_SOURCE            0x0700100bu
#define AR_TX_SG_ID                     0x00004002u
#define AR_TX_CONT_ID                   0x00005002u
#define AR_TXI2S_IID                    0x00006011u
#define AR_RDSHM_IID                    0x00006012u
static uint32_t tx_path;
static bool tx_open, tx_started;
/* the feedback path's reads: 4 buffers of a page in the microphones' area (idle during the tone), their own DSP handle */
#define READ_TOKEN                      0x40000000u
#define RD_BUFFERS                      4
#define DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2      0x0400100bu
#define DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2  0x05001005u
static uint32_t rd_handle;
static bool rd_mapped;
static volatile UInt32 rd_returned;
static uint32_t rd_size[RD_BUFFERS], rd_status[RD_BUFFERS];
static uint32_t rd_back, rd_bad, rd_frames, rd_nonzero, rd_peak, rd_sd;

#define DATA_CMD_WR_SH_MEM_EP_DATA_BUF_V2 0x0400100au
#define DATA_CMD_RSP_WR_SH_MEM_DONE_V2    0x05001004u

static bool prm_core_lpass, prm_core_dcodec, prm_clk_on, ar_graph_open, ar_graph_started;

static bool
gpr_command(const char *what, uint32_t src_port, uint32_t dest_port, uint32_t opcode, const void *payload, uint32_t length,
    uint32_t wanted, struct hakios_apr_answer *answer)
{
	struct hakios_apr_answer local;

	if (answer == NULL) {
		answer = &local;
	}
	snprintf(last_write, sizeof(last_write), "sent %s (GPR opcode %#x)", what, opcode);
	if (!hakios_adsp_gpr(src_port, dest_port, 0, opcode, payload, length, APR_WAIT_MS, answer)) {
		say("sound: %s (GPR opcode %#x to %#x): NO ANSWER\n", what, opcode, dest_port);
		return false;
	}
	if (wanted != 0 && answer->opcode == wanted) {
		/* gpr_ibasic_rsp_result_t: the parameter's id echoed, then the status (q6prm.c prm_callback) */
		if ((wanted == PRM_CMD_RSP_REQUEST_HW_RSC || wanted == PRM_CMD_RSP_RELEASE_HW_RSC) && answer->words[1] != 0) {
			say("sound: %s: PRM status %#x (for %#x)\n", what, answer->words[1], answer->words[0]);
			return false;
		}
		say("sound: %s: done\n", what);
		return true;
	}
	if (answer->opcode == GPR_BASIC_RSP_RESULT && answer->words[0] == opcode) {
		say("sound: %s: %s (status %#x)\n", what, answer->words[1] == 0 ? "done" : "REFUSED", answer->words[1]);
		return answer->words[1] == 0 && wanted == 0;
	}
	say("sound: %s: unexpected GPR answer opcode %#x (%u bytes): %#x %#x\n", what, answer->opcode, answer->length,
	    answer->words[0], answer->words[1]);
	return false;
}

static bool
mona_prm_core(uint32_t core_id, bool enable)
{
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t mod_iid, param_id, param_size, err;
		uint32_t hw_clk_id;
	} __attribute__((packed)) pkt = {
		0, 0, 0, 20, GPR_PRM_IID, PARAM_ID_RSC_HW_CORE, 4, 0, core_id
	};

	return gpr_command(enable ? "Q6PRM request HW core" : "Q6PRM release HW core", GPR_PRM_IID, GPR_PRM_IID,
	    enable ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC, &pkt, sizeof(pkt),
	    enable ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC, NULL);
}

/* sound_clk=ID: the Q6PRM bit clock to ask for instead (0x100 PRI, 0x10b QUI, 0x10f INT0: which one drives
 * lpi_gpio6..9 on mona is what sound=1 tells; build/agy-spk-path/REPORT.md) */
static uint32_t prm_clk_override;      /* (sound_clk_sweep: the id being tried) */

static uint32_t
prm_clk_id(void)
{
	static uint32_t id;

	if (prm_clk_override) {
		return prm_clk_override;
	}
	if (id == 0) {
		id = LPASS_CLK_ID_QUI_MI2S_IBIT;
		PE_parse_boot_argn("sound_clk", &id, sizeof(id));
	}
	return id;
}

static bool
mona_prm_i2s_clk(bool enable)
{
	if (enable) {
		struct {
			uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
			uint32_t mod_iid, param_id, param_size, err;
			uint32_t num_clk, clk_id, clk_freq, clk_attr, clk_root;
		} __attribute__((packed)) req = {
			0, 0, 0, 36, GPR_PRM_IID, PARAM_ID_RSC_AUDIO_HW_CLK, 20, 0, 1, prm_clk_id(),
			RATE * 32 * 2, LPASS_CLK_ATTR_COUPLE_NO, 0
		};

		announce("Q6PRM: vote LPASS core and Quinary MI2S bit clock (3.072 MHz)");
		return gpr_command("Q6PRM request QUI_MI2S_IBIT", GPR_PRM_IID, GPR_PRM_IID, PRM_CMD_REQUEST_HW_RSC, &req,
		    sizeof(req), PRM_CMD_RSP_REQUEST_HW_RSC, NULL);
	} else {
		struct {
			uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
			uint32_t mod_iid, param_id, param_size, err;
			uint32_t num_clk, clk_id;
		} __attribute__((packed)) rel = {
			0, 0, 0, 24, GPR_PRM_IID, PARAM_ID_RSC_AUDIO_HW_CLK, 8, 0, 1, prm_clk_id()
		};

		return gpr_command("Q6PRM release QUI_MI2S_IBIT", GPR_PRM_IID, GPR_PRM_IID, PRM_CMD_RELEASE_HW_RSC, &rel,
		    sizeof(rel), PRM_CMD_RSP_RELEASE_HW_RSC, NULL);
	}
}

static bool
mona_vote_lpass(bool enable)
{
	if (enable) {
		if (!mona_prm_core(Q6PRM_HW_CORE_ID_LPASS, true)) {
			return false;
		}
		prm_core_lpass = true;
		if (!mona_prm_core(Q6PRM_HW_CORE_ID_DCODEC, true)) {
			return false;
		}
		prm_core_dcodec = true;
		return true;
	}
	if (prm_core_dcodec) {
		(void)mona_prm_core(Q6PRM_HW_CORE_ID_DCODEC, false);
		prm_core_dcodec = false;
	}
	if (prm_core_lpass) {
		(void)mona_prm_core(Q6PRM_HW_CORE_ID_LPASS, false);
		prm_core_lpass = false;
	}
	return true;
}

static bool
mona_sg_mgmt(const char *what, uint32_t opcode, uint32_t sg)
{
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t mod_iid, param_id, param_size, err;
		uint32_t num_sg, sg_id;
	} __attribute__((packed)) cmd = {
		0, 0, 0, 24, GPR_APM_IID, 0x08001005u /* APM_PARAM_ID_SUB_GRAPH_LIST */, 8, 0, 1, sg
	};

	return gpr_command(what, GPR_APM_IID, GPR_APM_IID, opcode, &cmd, sizeof(cmd), 0, NULL);
}

static bool
mona_graph_mgmt(const char *what, uint32_t opcode)
{
	return mona_sg_mgmt(what, opcode, AR_SG_ID);
}

/* (defined further down, with the periods) */
#define PERIODS                 8
#define PERIOD_FRAMES           960             /* 20 ms */
#define PERIOD_BYTES            (PERIOD_FRAMES * 4)
/* sound_bits=32 (the tone only): 32-bit samples to the shared memory end point, as the I2S sink is set up, 10 ms periods */
static uint32_t sample_bits = 16;
#define TONE_FRAMES             (sample_bits == 32 ? PERIOD_FRAMES / 2 : PERIOD_FRAMES)
#define TONE_BYTES              (TONE_FRAMES * (sample_bits / 4))
#define BUFFER_BYTES            (PERIODS * 4096)        /* a page each */
#define MIC_BYTES               (16 * 4096)             /* the microphones' (hakios.mic.c), behind the periods */
/*
 * ... and one page more behind them: the AudioReach graph's 304 bytes, sent out of band (mona_graph_open), in a
 * page of their own with a DSP mapping of their own (oob_handle), kept until the graph is closed. They were in
 * period 7 under the periods' handle: the tone overwrote them while the graph still held them, and the periods'
 * unmap pulled them away from it ("err_qdi.c:1211:EX:audio_process", build/agy-spk-crash/REPORT.md).
 */
#define OOB_BYTES               (8 * 4096)      /* (8 pages: sound_replay's 19 KB of calibration) */
#define OOB_OFFSET              (BUFFER_BYTES + MIC_BYTES)
#define SHARED_BYTES            (BUFFER_BYTES + MIC_BYTES + OOB_BYTES)

static vm_offset_t buffer;
static uint64_t buffer_address;
static uint32_t map_handle;
static uint32_t oob_handle;             /* the DSP's handle of the graph's own page (OOB_BYTES) */
static bool oob_mapped;

/*
 * The graph with a PCM converter (sound_cnv=1): the same subgraph and container, three modules, two connections.
 * caps: the container's capability list -- { EP } first; { PP, EP } if the DSP will not have a converter in it.
 */
static bool
mona_graph_open_cnv(unsigned ncaps)
{
	uint32_t w[160];                        /* (96 was too few once PCM_DEC came in: 102 words, the stack overrun) */
	unsigned n = 0, block;
	bool over = false;

#define PUT(v)          do { if (n < sizeof(w) / sizeof(w[0])) w[n++] = (uint32_t)(v); else over = true; } while (0)
#define BLOCK(pid)      do { PUT(GPR_APM_IID); PUT(pid); block = n; PUT(0); PUT(0); } while (0)
#define END()           do { if ((n - block - 2) & 1) PUT(0); w[block] = (n - block - 2) * 4; } while (0)
	BLOCK(0x08001001u);                     /* subgraph */
	PUT(1); PUT(AR_SG_ID); PUT(3);
	PUT(0x0800100eu); PUT(4); PUT(2);       /* LOW_LATENCY */
	PUT(0x0800100fu); PUT(4); PUT(2);       /* RX */
	PUT(0x08001010u); PUT(4); PUT(1);       /* PLAYBACK */
	END();
	BLOCK(0x08001000u);                     /* container */
	PUT(1); PUT(AR_CONT_ID); PUT(4);
	PUT(0x08001011u); PUT(4 + 4 * ncaps); PUT(ncaps);
	if (ncaps == 2) {
		PUT(1);                         /* PP */
	}
	PUT(3);                                 /* EP */
	PUT(0x08001012u); PUT(4); PUT(1);       /* STREAM */
	PUT(0x08001013u); PUT(4); PUT(8192);
	PUT(0x08001014u); PUT(4); PUT(2);       /* ADSP */
	END();
	BLOCK(0x08001002u);                     /* modules */
	PUT(1); PUT(AR_SG_ID); PUT(AR_CONT_ID); PUT(graph_dec ? 4 : 3);
	PUT(MODULE_ID_WR_SHARED_MEM_EP); PUT(AR_SHMEM_IID);
	if (graph_dec) {
		PUT(MODULE_ID_PCM_DEC); PUT(AR_DEC_IID);
	}
	PUT(MODULE_ID_PCM_CNV); PUT(AR_CNV_IID);
	PUT(MODULE_ID_I2S_SINK); PUT(AR_I2S_IID);
	END();
	BLOCK(0x08001003u);                     /* their ports */
	PUT(graph_dec ? 4 : 3);
	PUT(AR_SHMEM_IID); PUT(1); PUT(0x08001015u); PUT(8); PUT(1); PUT(1);
	if (graph_dec) {
		PUT(AR_DEC_IID); PUT(1); PUT(0x08001015u); PUT(8); PUT(1); PUT(1);
	}
	PUT(AR_CNV_IID); PUT(1); PUT(0x08001015u); PUT(8); PUT(1); PUT(1);
	PUT(AR_I2S_IID); PUT(1); PUT(0x08001015u); PUT(8); PUT(1); PUT(0);
	END();
	BLOCK(0x08001004u);                     /* connections: output port 1 -> input port 2 */
	PUT(graph_dec ? 3 : 2);
	if (graph_dec) {
		PUT(AR_SHMEM_IID); PUT(1); PUT(AR_DEC_IID); PUT(2);
		PUT(AR_DEC_IID); PUT(1); PUT(AR_CNV_IID); PUT(2);
	} else {
		PUT(AR_SHMEM_IID); PUT(1); PUT(AR_CNV_IID); PUT(2);
	}
	PUT(AR_CNV_IID); PUT(1); PUT(AR_I2S_IID); PUT(2);
	END();
#undef PUT
#undef BLOCK
#undef END
	if (over) {
		printf("sound: the graph's description does not fit its array: not sent\n");
		return false;
	}
	{
		const uint32_t at = OOB_OFFSET, bytes = n * 4;
		uint8_t *oob = (uint8_t *)buffer + at;
		uint64_t iova = buffer_address + at;
		struct {
			uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		} __attribute__((packed)) header = { (uint32_t)iova, (uint32_t)(iova >> 32), oob_handle, bytes };
		char what[96];

		memcpy(oob, w, bytes);
		for (vm_offset_t line = (vm_offset_t)oob & ~63ul; line < (vm_offset_t)oob + bytes; line += 64) {
			__asm__ volatile ("dc cvac, %0" : : "r" (line));
		}
		__asm__ volatile ("dsb sy");
		snprintf(what, sizeof(what), "APM graph open (WR_SHMEM_EP -> %sPCM_CNV -> I2S_SINK, %u bytes, %s)", graph_dec ? "PCM_DEC -> " : "", bytes,
		    ncaps == 2 ? "container PP+EP" : "container EP");
		return gpr_command(what, GPR_APM_IID, GPR_APM_IID, APM_CMD_GRAPH_OPEN, &header, sizeof(header), 0, NULL);
	}
}

/*
 * sound_tx=1: the feedback path Android starts before the speaker's own (MI2S-LPAIF_VA-TX-PRIMARY: I2S_SOURCE
 * on the VA primary MI2S, SD1 = lpi_gpio9, the amplifiers' current/voltage data, into RD_SHARED_MEM_EP). Its own
 * subgraph and container; its graph in the second half of the graph's page (same handle). Nothing reads it yet.
 */
static bool
mona_tx_open(void)
{
	uint32_t w[128];
	unsigned n = 0, block;
	bool over = false;

#define PUT(v)          do { if (n < sizeof(w) / sizeof(w[0])) w[n++] = (uint32_t)(v); else over = true; } while (0)
#define BLOCK(pid)      do { PUT(GPR_APM_IID); PUT(pid); block = n; PUT(0); PUT(0); } while (0)
#define END()           do { if ((n - block - 2) & 1) PUT(0); w[block] = (n - block - 2) * 4; } while (0)
	BLOCK(0x08001001u);                     /* subgraph */
	PUT(1); PUT(AR_TX_SG_ID); PUT(3);
	PUT(0x0800100eu); PUT(4); PUT(2);       /* LOW_LATENCY */
	PUT(0x0800100fu); PUT(4); PUT(1);       /* TX */
	PUT(0x08001010u); PUT(4); PUT(2);       /* RECORD */
	END();
	BLOCK(0x08001000u);                     /* container */
	PUT(1); PUT(AR_TX_CONT_ID); PUT(4);
	PUT(0x08001011u); PUT(8); PUT(1); PUT(3);       /* EP */
	PUT(0x08001012u); PUT(4); PUT(1);
	PUT(0x08001013u); PUT(4); PUT(8192);
	PUT(0x08001014u); PUT(4); PUT(2);
	END();
	BLOCK(0x08001002u);                     /* modules */
	PUT(1); PUT(AR_TX_SG_ID); PUT(AR_TX_CONT_ID); PUT(2);
	PUT(MODULE_ID_I2S_SOURCE); PUT(AR_TXI2S_IID);
	PUT(MODULE_ID_RD_SHARED_MEM_EP); PUT(AR_RDSHM_IID);
	END();
	BLOCK(0x08001003u);                     /* their ports: in, out */
	PUT(2);
	PUT(AR_TXI2S_IID); PUT(1); PUT(0x08001015u); PUT(8); PUT(0); PUT(1);
	PUT(AR_RDSHM_IID); PUT(1); PUT(0x08001015u); PUT(8); PUT(1); PUT(1);
	END();
	BLOCK(0x08001004u);                     /* I2S_SOURCE output 1 -> RD_SHMEM input 2 */
	PUT(1);
	PUT(AR_TXI2S_IID); PUT(1); PUT(AR_RDSHM_IID); PUT(2);
	END();
#undef PUT
#undef BLOCK
#undef END
	if (over) {
		printf("sound: the graph's description does not fit its array: not sent\n");
		return false;
	}
	{
		const uint32_t at = OOB_OFFSET + 2048, bytes = n * 4;
		uint8_t *oob = (uint8_t *)buffer + at;
		uint64_t iova = buffer_address + at;
		struct {
			uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		} __attribute__((packed)) header = { (uint32_t)iova, (uint32_t)(iova >> 32), oob_handle, bytes };

		memcpy(oob, w, bytes);
		for (vm_offset_t line = (vm_offset_t)oob & ~63ul; line < (vm_offset_t)oob + bytes; line += 64) {
			__asm__ volatile ("dc cvac, %0" : : "r" (line));
		}
		__asm__ volatile ("dsb sy");
		return gpr_command("APM graph open, feedback (I2S_SOURCE VA primary SD1 -> RD_SHMEM_EP)", GPR_APM_IID,
		    GPR_APM_IID, APM_CMD_GRAPH_OPEN, &header, sizeof(header), 0, NULL);
	}
}

static bool
mona_tx_set_cfg(void)
{
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t ic_miid, ic_pid, ic_psz, ic_err;
		uint32_t lpaif_type, intf_idx;
		uint16_t sd_line_idx, ws_src;
		uint32_t ic_pad;
		uint32_t mf_miid, mf_pid, mf_psz, mf_err;
		uint32_t sample_rate;
		uint16_t bit_width, num_channels;
		uint32_t data_format, mf_pad;
		uint32_t fs_miid, fs_pid, fs_psz, fs_err;
		uint32_t frame_size_factor, fs_pad;
	} __attribute__((packed)) cfg = {
		.payload_size = 88,
		.ic_miid = AR_TXI2S_IID, .ic_pid = 0x08001019u, .ic_psz = 16,
		.lpaif_type = 3, .intf_idx = 0, .sd_line_idx = 2 /* SD1 */, .ws_src = 1 /* INTERNAL */,
		.mf_miid = AR_TXI2S_IID, .mf_pid = 0x08001017u, .mf_psz = 16,
		.sample_rate = RATE, .bit_width = 32, .num_channels = 2, .data_format = 1,
		.fs_miid = AR_TXI2S_IID, .fs_pid = 0x08001018u, .fs_psz = 8,
		.frame_size_factor = 1,
	};
	uint32_t sd = 2;

	if (PE_parse_boot_argn("sound_tx_sd", &sd, sizeof(sd)) && sd >= 1 && sd <= 15) {
		cfg.sd_line_idx = (uint16_t)sd;
	}
	rd_sd = cfg.sd_line_idx;
	return gpr_command("I2S_SOURCE media format (VA primary, feedback line)", GPR_APM_IID, GPR_APM_IID,
	    APM_CMD_SET_CFG, &cfg, sizeof(cfg), 0, NULL);
}

static void
rd_submit(unsigned i)
{
	vm_offset_t at = buffer + BUFFER_BYTES + 4096 * i;
	uint64_t iova = buffer_address + BUFFER_BYTES + 4096 * i;
	uint32_t cmd[8] = { (uint32_t)iova, (uint32_t)(iova >> 32), rd_handle, 4096, 0, 0, 0, 0 };

	for (vm_offset_t line = at; line < at + 4096; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));      /* nothing of ours may be written back over the DSP's */
	}
	__asm__ volatile ("dsb sy");
	(void)hakios_adsp_gpr(GPR_GRAPH_PORT, AR_RDSHM_IID, READ_TOKEN | i, DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2, cmd,
	    sizeof(cmd), 0, NULL);
}

/* what came back: 32-bit samples (the I2S source's format), counted; then the buffer goes back to the DSP */
static void
rd_poll(void)
{
	UInt32 back = rd_returned;

	if (back == 0) {
		return;
	}
	OSBitAndAtomic(~back, &rd_returned);
	for (unsigned i = 0; i < RD_BUFFERS; i++) {
		vm_offset_t at = buffer + BUFFER_BYTES + 4096 * i;
		const int32_t *v = (const int32_t *)at;
		uint32_t n = rd_size[i] > 4096 ? 1024 : rd_size[i] / 4;

		if (!(back & (1u << i))) {
			continue;
		}
		rd_back++;
		if (rd_status[i] != 0) {
			rd_bad++;
		}
		for (vm_offset_t line = at; line < at + 4096; line += 64) {
			__asm__ volatile ("dc ivac, %0" : : "r" (line));
		}
		__asm__ volatile ("dsb sy");
		for (uint32_t k = 0; k < n; k++) {
			int32_t x = v[k];
			uint32_t m = x < 0 ? (uint32_t)(-(int64_t)x) : (uint32_t)x;

			if (x != 0) {
				rd_nonzero++;
			}
			if (m > rd_peak) {
				rd_peak = m;
			}
		}
		rd_frames += n / 2;
		if (rd_back == 20) {
			say("sound: loopback/feedback SD%u, a buffer: %08x %08x %08x %08x %08x %08x %08x %08x\n", rd_sd - 1,
			    v[0], v[1], v[2], v[3], v[100], v[101], v[500], v[501]);
		}
		if (tx_started) {
			rd_submit(i);
		}
	}
}

static void
rd_say(const char *when)
{
	say("sound: loopback/feedback SD%u %s: %u buffers back (%u with a bad status), %u frames, %u samples not 0, "
	    "peak %#x (%d dBFS-ish)\n", rd_sd - 1, when, rd_back, rd_bad, rd_frames, rd_nonzero, rd_peak,
	    rd_peak == 0 ? -999 : (int)(20 * (31 - (int)__builtin_clz(rd_peak)) * 3 / 10) - 186);
}

/* the feedback path up: opened, set, prepared, started -- or, on any refusal, taken down again (the tone goes on) */
static void
mona_tx_up(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property;
		uint32_t low, high, size;
	} __attribute__((packed)) rd_map = { 3 /* ASM_SHMEM_4K_POOL */, 1, 0, (uint32_t)(buffer_address + BUFFER_BYTES),
		                             (uint32_t)((buffer_address + BUFFER_BYTES) >> 32), RD_BUFFERS * 4096 };
	struct hakios_apr_answer answer;

	if (gpr_command("APM shared memory map (the feedback's buffers)", GPR_GRAPH_PORT, GPR_APM_IID,
	    APM_CMD_SHARED_MEM_MAP_REGIONS, &rd_map, sizeof(rd_map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, &answer)) {
		rd_handle = answer.words[0];
		rd_mapped = true;
	}
	rd_back = rd_bad = rd_frames = rd_nonzero = rd_peak = 0;
	rd_returned = 0;
	if (!mona_tx_open()) {
		say("sound: the feedback path was not opened; the speaker's path goes on without it\n");
		return;
	}
	tx_open = true;
	if (!mona_tx_set_cfg() || !mona_sg_mgmt("APM graph prepare (feedback)", APM_CMD_GRAPH_PREPARE, AR_TX_SG_ID) ||
	    !mona_sg_mgmt("APM graph start (feedback)", APM_CMD_GRAPH_START, AR_TX_SG_ID)) {
		say("sound: the feedback path did not start; closed again\n");
		(void)mona_sg_mgmt("APM graph close (feedback)", APM_CMD_GRAPH_CLOSE, AR_TX_SG_ID);
		tx_open = false;
		return;
	}
	tx_started = true;
	if (rd_mapped) {
		for (unsigned i = 0; i < RD_BUFFERS; i++) {
			rd_submit(i);
		}
	}
}

static void
mona_tx_down(void)
{
	if (tx_started) {
		(void)mona_sg_mgmt("APM graph stop (feedback)", APM_CMD_GRAPH_STOP, AR_TX_SG_ID);
		tx_started = false;
	}
	if (tx_open) {
		(void)mona_sg_mgmt("APM graph close (feedback)", APM_CMD_GRAPH_CLOSE, AR_TX_SG_ID);
		tx_open = false;
		rd_say("at the end");
	}
	if (rd_mapped) {
		uint32_t h = rd_handle;

		(void)gpr_command("APM shared memory unmap (the feedback's buffers)", GPR_GRAPH_PORT, GPR_APM_IID,
		    APM_CMD_SHARED_MEM_UNMAP_REGIONS, &h, sizeof(h), 0, NULL);
		rd_mapped = false;
	}
}

/* ---- sound_replay=1: Android's speaker graph, as its audio HAL sends it (captured on LineageOS) ---- */
#include "hakios.sound_replay.h"
static bool rp_tx_opened, rp_tx_running, rp_rx_opened, rp_rx_running;
static const uint32_t rp_tx_sgs[] = { 0xb00000d5u };
/* (not b0000025, Android's post-processing: a module of it is not in the DSP without Android's services) */
static const uint32_t rp_rx_sgs[] = { 0xb0000002u, 0xb0000024u, 0xb0000023u };
#define RP_RX_NSG (sizeof(rp_rx_sgs) / sizeof(rp_rx_sgs[0]))
/* where in the graph's pages (OOB_BYTES) each out-of-band payload goes */
#define RP_TX_OPEN_AT   0x0000u
#define RP_TX_CAL_AT    0x0400u
#define RP_RX_OPEN_AT   0x0800u
#define RP_RX_CAL2_AT   0x1400u
#define RP_RX_CAL_AT    0x2000u

static bool
rp_oob(const char *what, uint32_t opcode, uint32_t at, const uint32_t *words, uint32_t bytes)
{
	uint8_t *oob = (uint8_t *)buffer + OOB_OFFSET + at;
	uint64_t iova = buffer_address + OOB_OFFSET + at;
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
	} __attribute__((packed)) header = { (uint32_t)iova, (uint32_t)(iova >> 32), oob_handle, bytes };

	if (at + bytes > OOB_BYTES) {
		say("sound: %s: %u bytes do not fit the graph's pages\n", what, bytes);
		return false;
	}
	memcpy(oob, words, bytes);
	for (vm_offset_t line = (vm_offset_t)oob & ~63ul; line < (vm_offset_t)oob + bytes; line += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
	return gpr_command(what, GPR_APM_IID, GPR_APM_IID, opcode, &header, sizeof(header), 0, NULL);
}

/* one in-band parameter block, to its module (as the HAL sends them: destination port = the module) */
static bool
rp_inband(const char *side, unsigned k, const uint32_t *w, uint32_t bytes)
{
	uint32_t p[4 + 16] = { 0, 0, 0, bytes };
	char what[96];

	if (bytes > 64) {
		return false;
	}
	memcpy(&p[4], w, bytes);
	snprintf(what, sizeof(what), "replay: %s setting %u (module %#x, param %#x)", side, k, w[0], w[1]);
	return gpr_command(what, GPR_GRAPH_PORT, w[0], APM_CMD_SET_CFG, p, 16 + bytes, 0, NULL);
}

static bool
rp_sgs(const char *what, uint32_t opcode, const uint32_t *sg, uint32_t n)
{
	uint32_t psz = 4 + 4 * n, padded = (psz + 7) & ~7u;
	uint32_t p[8 + 8] = { 0, 0, 0, 16 + padded, GPR_APM_IID, 0x08001005u /* SUB_GRAPH_LIST */, psz, 0, n };

	for (uint32_t i = 0; i < n; i++) {
		p[9 + i] = sg[i];
	}
	return gpr_command(what, GPR_APM_IID, GPR_APM_IID, opcode, p, 32 + padded, 0, NULL);
}

static bool
rp_up(void)
{
	announce("sound_replay: Android's own speaker graph, feedback first, byte for byte as its audio HAL sent it");
	if (!rp_oob("replay: feedback graph open", APM_CMD_GRAPH_OPEN, RP_TX_OPEN_AT, rp_tx_open, RP_TX_OPEN_BYTES)) {
		return false;
	}
	rp_tx_opened = true;
	if (!rp_oob("replay: feedback calibration", APM_CMD_SET_CFG, RP_TX_CAL_AT, rp_tx_cal, RP_TX_CAL_BYTES)) {
		return false;
	}
	for (unsigned k = 0; k < sizeof(rp_tx_inband) / sizeof(rp_tx_inband[0]); k++) {
		if (!rp_inband("feedback", k, rp_tx_inband[k].w, rp_tx_inband[k].bytes)) {
			return false;
		}
	}
	if (!rp_sgs("replay: feedback start", APM_CMD_GRAPH_START, rp_tx_sgs, 1)) {
		/* (Android starts it unprepared; if this DSP will not, prepare first) */
		if (!rp_sgs("replay: feedback prepare", APM_CMD_GRAPH_PREPARE, rp_tx_sgs, 1) ||
		    !rp_sgs("replay: feedback start, after prepare", APM_CMD_GRAPH_START, rp_tx_sgs, 1)) {
			return false;
		}
	}
	rp_tx_running = true;
	if (!rp_oob("replay: speaker graph open (3 subgraphs)", APM_CMD_GRAPH_OPEN, RP_RX_OPEN_AT, rp_rx_open, RP_RX_OPEN_BYTES)) {
		/* refused: open it a piece at a time -- each subgraph, then the links between them -- to see which piece */
		static const char *const piece[] = { "device (SAL, Awinic, splitter, I2S_SINK)", "MFC",
			                             "stream (WR_SHMEM, PCM_DEC, PCM_CNV ...)", "links between them" };
		unsigned refused = 0;

		rp_rx_opened = true;            /* (what did open is closed again by rp_down) */
		for (unsigned k = 0; k < sizeof(rp_rx_parts) / sizeof(rp_rx_parts[0]); k++) {
			char what[96];

			snprintf(what, sizeof(what), "replay: speaker graph, piece %u: %s", k, k < 4 ? piece[k] : "?");
			if (!rp_oob(what, APM_CMD_GRAPH_OPEN, RP_RX_OPEN_AT, rp_rx_parts[k].w, rp_rx_parts[k].bytes)) {
				refused++;
			}
		}
		if (refused) {
			say("sound: replay: %u piece(s) of Android's speaker graph refused\n", refused);
			return false;
		}
	}
	rp_rx_opened = true;
	if (!rp_oob("replay: speaker calibration (19 KB)", APM_CMD_SET_CFG, RP_RX_CAL_AT, rp_rx_cal, RP_RX_CAL_BYTES)) {
		return false;
	}
	for (unsigned k = 0; k < sizeof(rp_rx_inband) / sizeof(rp_rx_inband[0]); k++) {
		if (!rp_inband("speaker", k, rp_rx_inband[k].w, rp_rx_inband[k].bytes)) {
			return false;
		}
	}
	if (!rp_sgs("replay: speaker prepare", APM_CMD_GRAPH_PREPARE, rp_rx_sgs, RP_RX_NSG) ||
	    !rp_sgs("replay: speaker start", APM_CMD_GRAPH_START, rp_rx_sgs, RP_RX_NSG)) {
		return false;
	}
	rp_rx_running = true;
	(void)rp_oob("replay: speaker calibration, after the start", APM_CMD_SET_CFG, RP_RX_CAL2_AT, rp_rx_cal2, RP_RX_CAL2_BYTES);
	return true;
}

/* Android's order: speaker stop, feedback stop, feedback close, speaker close */
static void
rp_down(void)
{
	if (rp_rx_running) {
		(void)rp_sgs("replay: speaker stop", APM_CMD_GRAPH_STOP, rp_rx_sgs, RP_RX_NSG);
		rp_rx_running = false;
	}
	if (rp_tx_running) {
		(void)rp_sgs("replay: feedback stop", APM_CMD_GRAPH_STOP, rp_tx_sgs, 1);
		rp_tx_running = false;
	}
	if (rp_tx_opened) {
		(void)rp_sgs("replay: feedback close", APM_CMD_GRAPH_CLOSE, rp_tx_sgs, 1);
		rp_tx_opened = false;
	}
	if (rp_rx_opened) {
		(void)rp_sgs("replay: speaker close", APM_CMD_GRAPH_CLOSE, rp_rx_sgs, RP_RX_NSG);
		rp_rx_opened = false;
	}
}

/* PCM_CNV's output: 32-bit stereo at 48 kHz, Q31, interleaved (audioreach_pcm_set_media_format) */
static bool
mona_cnv_set_cfg(void)
{
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t miid, pid, psz, err;
		uint32_t data_format, fmt_id, payload_size2;
		int16_t bit_width, alignment, bits_per_sample, q_factor, endianness, interleaved, reserved, num_channels;
		uint8_t map[2];
		uint16_t pad;
	} __attribute__((packed)) cfg = {
		.payload_size = 48,
		.miid = AR_CNV_IID, .pid = 0x08001008u, .psz = 32,
		.data_format = 1 /* FIXED_POINT */, .fmt_id = 0x09001000u /* PCM */, .payload_size2 = 18,
		.bit_width = 32, .alignment = 1, .bits_per_sample = 32, .q_factor = 31, .endianness = 1, .interleaved = 1,
		.num_channels = 2, .map = { 1, 2 },
	};

	return gpr_command("PCM_CNV output format (32-bit 48kHz stereo)", GPR_APM_IID, GPR_APM_IID, APM_CMD_SET_CFG, &cfg,
	    sizeof(cfg), 0, NULL);
}

/* PCM_DEC's output: the stream's own 16-bit stereo at 48 kHz (Linux sets the stream's modules to the stream's format) */
static bool
mona_dec_set_cfg(void)
{
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t miid, pid, psz, err;
		uint32_t data_format, fmt_id, payload_size2;
		int16_t bit_width, alignment, bits_per_sample, q_factor, endianness, interleaved, reserved, num_channels;
		uint8_t map[2];
		uint16_t pad;
	} __attribute__((packed)) cfg = {
		.payload_size = 48,
		.miid = AR_DEC_IID, .pid = 0x08001008u, .psz = 32,
		.data_format = 1, .fmt_id = 0x09001000u, .payload_size2 = 18,
		.bit_width = 16, .alignment = 1, .bits_per_sample = 16, .q_factor = 15, .endianness = 1, .interleaved = 1,
		.num_channels = 2, .map = { 1, 2 },
	};

	return gpr_command("PCM_DEC output format (16-bit 48kHz stereo)", GPR_APM_IID, GPR_APM_IID, APM_CMD_SET_CFG, &cfg,
	    sizeof(cfg), 0, NULL);
}

static bool
mona_graph_open(void)
{
	if (graph_cnv) {
		return mona_graph_open_cnv(1) || mona_graph_open_cnv(2);
	}
	{
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		/* 1. SubGraph config (64 bytes, 8B-aligned) */
		uint32_t sg_miid, sg_pid, sg_psz, sg_err;
		uint32_t num_sg, sg_id, sg_nprop;
		uint32_t p1_id, p1_sz, p1_val;
		uint32_t p2_id, p2_sz, p2_val;
		uint32_t p3_id, p3_sz, p3_val;
		/* 2. Container config (80 bytes, 8B-aligned) */
		uint32_t c_miid, c_pid, c_psz, c_err;
		uint32_t num_cont, cont_id, cont_nprop;
		uint32_t cp1_id, cp1_sz, cp1_cnt, cp1_val;
		uint32_t cp2_id, cp2_sz, cp2_val;
		uint32_t cp3_id, cp3_sz, cp3_val;
		uint32_t cp4_id, cp4_sz, cp4_val;
		/* 3. Module list (48 bytes, 8B-aligned) */
		uint32_t ml_miid, ml_pid, ml_psz, ml_err;
		uint32_t num_ml, ml_sg, ml_cont, ml_nmod;
		uint32_t m1_mid, m1_iid, m2_mid, m2_iid;
		/* 4. Module properties (72 bytes, padded to 8B boundary) */
		uint32_t mp_miid, mp_pid, mp_psz, mp_err;
		uint32_t num_mp;
		uint32_t mp1_iid, mp1_np, mp1_id, mp1_sz, mp1_ip, mp1_op;
		uint32_t mp2_iid, mp2_np, mp2_id, mp2_sz, mp2_ip, mp2_op;
		uint32_t mp_pad;
		/* 5. Module connections (40 bytes, padded to 8B boundary) */
		uint32_t mc_miid, mc_pid, mc_psz, mc_err;
		uint32_t num_mc;
		uint32_t conn_src, conn_op, conn_dst, conn_ip;
		uint32_t mc_pad;
	} __attribute__((packed)) pkt = {
		.payload_size = 304,
		.sg_miid = GPR_APM_IID, .sg_pid = 0x08001001u, .sg_psz = 48,
		.num_sg = 1, .sg_id = AR_SG_ID, .sg_nprop = 3,
		.p1_id = 0x0800100eu, .p1_sz = 4, .p1_val = 2 /* LOW_LATENCY */,
		.p2_id = 0x0800100fu, .p2_sz = 4, .p2_val = 2 /* RX */,
		.p3_id = 0x08001010u, .p3_sz = 4, .p3_val = 1 /* PLAYBACK */,
		.c_miid = GPR_APM_IID, .c_pid = 0x08001000u, .c_psz = 64,
		.num_cont = 1, .cont_id = AR_CONT_ID, .cont_nprop = 4,
		.cp1_id = 0x08001011u, .cp1_sz = 8, .cp1_cnt = 1, .cp1_val = 3 /* EP: both modules are endpoints (PP was refused, status 1) */,
		.cp2_id = 0x08001012u, .cp2_sz = 4, .cp2_val = 1 /* STREAM */,
		/* the container's stack: 8192 as Linux's topologies give theirs; with 2048 the DSP died in the container's
		 * thread on every graph stop (err_qdi.c:1211:EX:audio_process:GC_5001, same PC each time) */
		.cp3_id = 0x08001013u, .cp3_sz = 4, .cp3_val = 8192,
		.cp4_id = 0x08001014u, .cp4_sz = 4, .cp4_val = 2 /* ADSP */,
		.ml_miid = GPR_APM_IID, .ml_pid = 0x08001002u, .ml_psz = 32,
		.num_ml = 1, .ml_sg = AR_SG_ID, .ml_cont = AR_CONT_ID, .ml_nmod = 2,
		.m1_mid = MODULE_ID_WR_SHARED_MEM_EP, .m1_iid = AR_SHMEM_IID,
		.m2_mid = MODULE_ID_I2S_SINK, .m2_iid = AR_I2S_IID,
		.mp_miid = GPR_APM_IID, .mp_pid = 0x08001003u, .mp_psz = 56,
		.num_mp = 2,
		.mp1_iid = AR_SHMEM_IID, .mp1_np = 1, .mp1_id = 0x08001015u, .mp1_sz = 8, .mp1_ip = 1, .mp1_op = 1,
		.mp2_iid = AR_I2S_IID, .mp2_np = 1, .mp2_id = 0x08001015u, .mp2_sz = 8, .mp2_ip = 1, .mp2_op = 0,      /* (a sink: no output port) */
		.mc_miid = GPR_APM_IID, .mc_pid = 0x08001004u, .mc_psz = 24,
		.num_mc = 1, .conn_src = AR_SHMEM_IID, .conn_op = 1, .conn_dst = AR_I2S_IID, .conn_ip = 2,
	};

	/*
	 * Out of band: 344 bytes in band is more than any intent the DSP offers on "adsp_apps", and it never granted a
	 * bigger one ("NOT SENT (55)"); so the 304 bytes of parameters go into the memory it has mapped (handle
	 * map_handle), in the last period's page, which is not playing yet, and only the command header goes by GLINK
	 * (apm_cmd_header: payload address, mem_map_handle, size -- audioreach.h)
	 */
	{
		const uint32_t at = OOB_OFFSET;         /* (its own page and handle now; see OOB_BYTES) */
		uint8_t *oob = (uint8_t *)buffer + at;
		uint64_t iova = buffer_address + at;
		struct {
			uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		} __attribute__((packed)) header = { (uint32_t)iova, (uint32_t)(iova >> 32), oob_handle, 304 };

		memcpy(oob, &pkt.sg_miid, 304);
		for (vm_offset_t line = (vm_offset_t)oob & ~63ul; line < (vm_offset_t)oob + 304; line += 64) {
			__asm__ volatile ("dc cvac, %0" : : "r" (line));
		}
		__asm__ volatile ("dsb sy");
		say("sound: the graph's 304 bytes out of band at %#llx (handle %#x)\n", iova, oob_handle);
		return gpr_command("APM graph open (WR_SHMEM_EP -> QUINARY I2S_SINK)", GPR_APM_IID, GPR_APM_IID,
		    APM_CMD_GRAPH_OPEN, &header, sizeof(header), 0, NULL);
	}
}
}

static bool
mona_i2s_set_cfg(void)
{
	/* Match audioreach_i2s_set_media_format(): PARAM_ID_I2S_INTF_CFG (32B) + HW_EP_MF_CFG (32B) + FRAME_SIZE_FACTOR (24B). */
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t ic_miid, ic_pid, ic_psz, ic_err;
		uint32_t lpaif_type, intf_idx;
		uint16_t sd_line_idx, ws_src;
		uint32_t ic_pad;
		uint32_t mf_miid, mf_pid, mf_psz, mf_err;
		uint32_t sample_rate;
		uint16_t bit_width, num_channels;
		uint32_t data_format, mf_pad;
		uint32_t fs_miid, fs_pid, fs_psz, fs_err;
		uint32_t frame_size_factor, fs_pad;
	} __attribute__((packed)) cfg = {
		.payload_size = 88,
		.ic_miid = AR_I2S_IID, .ic_pid = 0x08001019u, .ic_psz = 16,
		.lpaif_type = 0, .intf_idx = 4 /* I2S_INTF_TYPE_QUINARY */, .sd_line_idx = 1 /* SD0 */, .ws_src = 1 /* INTERNAL */,
		.mf_miid = AR_I2S_IID, .mf_pid = 0x08001017u, .mf_psz = 16,
		.sample_rate = RATE, .bit_width = 32, .num_channels = 2, .data_format = 1 /* FIXED_POINT */,
		.fs_miid = AR_I2S_IID, .fs_pid = 0x08001018u, .fs_psz = 8,
		.frame_size_factor = 1,
	};

	/*
	 * Which interface: Android's resourcemanager_parrot_qrd.xml puts PAL_DEVICE_OUT_SPEAKER on back end
	 * "MI2S-LPAIF_VA-RX-PRIMARY" -- the primary MI2S of the VA LPAIF (lpaif_type 3 in SPF's hw_intf_cmn_api.h:
	 * LPAIF 0, RXTX 1, WSA 2, VA 3, AXI 4, AUD 5), not the quinary. The first the DSP takes is kept; the others
	 * are tried after it, each refusal said (sound_lpaif=N sound_intf=N: only that one)
	 */
	static const struct { uint32_t lpaif, intf; } tries[] = { { 3, 0 }, { 0, 0 }, { 1, 0 }, { 2, 0 }, { 4, 0 }, { 5, 0 }, { 0, 4 } };
	uint32_t only_lpaif = 99, only_intf = 99;

	PE_parse_boot_argn("sound_lpaif", &only_lpaif, sizeof(only_lpaif));
	PE_parse_boot_argn("sound_intf", &only_intf, sizeof(only_intf));
	/*
	 * sound_sd=N: the data line (SPF: 1 SD0, 2 SD1, 3 SD2, 4 SD3, 5 SD0+SD1 ...). SD0 ran the amplifiers
	 * (PLLs locked, 0 underflows) but nothing was heard (2026-12-06): which line are they on?
	 */
	uint32_t sd = cfg.sd_line_idx, i2s16 = 0;

	PE_parse_boot_argn("sound_i2s16", &i2s16, sizeof(i2s16));

	if (PE_parse_boot_argn("sound_sd", &sd, sizeof(sd)) && sd >= 1 && sd <= 15) {
		cfg.sd_line_idx = (uint16_t)sd;
	}
	for (unsigned t = 0; t < sizeof(tries) / sizeof(tries[0]); t++) {
		char what[96];

		cfg.lpaif_type = only_lpaif != 99 ? only_lpaif : tries[t].lpaif;
		cfg.intf_idx = only_intf != 99 ? only_intf : tries[t].intf;
		if (i2s16) {
			/*
			 * sound_i2s16=1: SPF's own i2s_api.h may be { u32 lpaif_type; u16 intf_idx; u16 sd_line_idx;
			 * u16 ws_src; u16 reserved } where Linux has a u32 intf_idx: read that way, ours said "no data line,
			 * ws_src = SD0's 1" -- clocks without data. Here the same 12 bytes laid out the 16-bit way.
			 */
			uint16_t line = cfg.sd_line_idx;

			cfg.intf_idx = (cfg.intf_idx & 0xffff) | (uint32_t)line << 16;
			cfg.sd_line_idx = 1;            /* ws_src INTERNAL */
			cfg.ws_src = 0;                 /* reserved */
		}
		snprintf(what, sizeof(what), "I2S_SINK media format, lpaif_type %u, interface %u, sd %u", cfg.lpaif_type,
		    cfg.intf_idx, cfg.sd_line_idx);
		if (gpr_command(what, GPR_APM_IID, GPR_APM_IID, APM_CMD_SET_CFG, &cfg, sizeof(cfg), 0, NULL)) {
			return true;
		}
		if (only_lpaif != 99 || only_intf != 99) {
			break;
		}
	}
	return false;
}

static bool
mona_shmem_set_cfg(void)
{
	/* Match audioreach_shmem_set_media_format(): APM_CMD_SET_CFG (PARAM_ID_MEDIA_FORMAT) on WR_SHARED_MEM_EP. */
	struct {
		uint32_t addr_lsw, addr_msw, mem_handle, payload_size;
		uint32_t miid, pid, psz, err;
		uint32_t data_format, fmt_id, hdr_psz;
		uint32_t sample_rate;
		uint16_t bit_width, alignment, bits_per_sample, q_factor, endianness, num_channels;
		uint8_t map[2];
		uint16_t pad;
	} __attribute__((packed)) cfg = {
		.payload_size = 48,
		.miid = AR_SHMEM_IID, .pid = 0x0800100cu, .psz = 32,
		.data_format = 1 /* FIXED_POINT */, .fmt_id = 0x09001000u /* PCM */, .hdr_psz = 20,
		.sample_rate = RATE, .bit_width = 16, .alignment = 1 /* LSB */, .bits_per_sample = 16,
		.q_factor = 15, .endianness = 1 /* LE */, .num_channels = 2, .map = { 1, 2 },
	};

	if (sample_bits == 32) {
		cfg.bit_width = 32;
		cfg.bits_per_sample = 32;
		cfg.q_factor = 31;
		return gpr_command("WR_SHARED_MEM_EP PCM format (32-bit 48kHz stereo)", GPR_GRAPH_PORT, AR_SHMEM_IID,
		    APM_CMD_SET_CFG, &cfg, sizeof(cfg), 0, NULL);
	}

	return gpr_command("WR_SHARED_MEM_EP PCM format (16-bit 48kHz stereo)", GPR_GRAPH_PORT, AR_SHMEM_IID, APM_CMD_SET_CFG,
	    &cfg, sizeof(cfg), 0, NULL);
}

/* ---- the DSP's view of our memory: stream 0x1801 of the SMMU ------------------------------------------- */

static struct block apps_smmu = { "apps smmu", 0x15000000, 0x2000 };
static struct block apps_smmu_second = { "apps smmu", 0, 0x1000 };              /* the second page: a word per context */
static struct block apps_smmu_context = { "apps smmu, the audio context", 0, 0x1000 };
#define SMMU_SCR0               0x000
#define SMMU_IDR0               0x020
#define SMMU_IDR1               0x024
#define SMMU_SGFSR              0x048
#define SMMU_SGFSYNR1           0x054
#define SMMU_SMR(n)             (0x800 + 4 * (n))       /* bit 31 valid, [30:16] mask, [14:0] stream */
#define SMMU_S2CR(n)            (0xc00 + 4 * (n))       /* [17:16] 0 translate 1 bypass 2 fault, [7:0] context */
#define SMMU_CBAR(n)            (4 * (n))
#define SMMU_CBAR_STAGE_1       (1u << 16 | 3u << 8 | 0xfu << 12)
#define SMMU_CBA2R(n)           (0x800 + 4 * (n))
#define SMMU_CBA2R_64_BIT       1
#define SMMU_CB_SCTLR           0x00
#define SMMU_CB_TCR2            0x10
#define SMMU_CB_TTBR0           0x20
#define SMMU_CB_TTBR1           0x28
#define SMMU_CB_TCR             0x30
#define SMMU_CB_MAIR0           0x38
#define SMMU_CB_MAIR1           0x3c
#define SMMU_CB_FSR             0x58
#define SMMU_CB_FAR             0x60
#define SMMU_CB_FSYNR0          0x68
#define SMMU_CB_TLBIASID        0x610
#define SMMU_CB_TLBSYNC         0x7f0
#define SMMU_CB_TLBSTATUS       0x7f4
#define SMMU_SCTLR_ON           (1u << 0 | 1u << 1 | 1u << 2 | 1u << 5 | 1u << 8 | 1u << 12)
#define SMMU_TCR_39_BITS        (25u | 1u << 8 | 1u << 10 | 3u << 12 | 1u << 23)
#define SMMU_TCR2               (1u | 1u << 4 | 7u << 15)
#define SMMU_MAIR0              0xf404ff44
#define SMMU_FSR_ALL            0xc00001fe
#define PTE_ADDRESS             0x0000fffffffff000ull
#define AUDIO_PTE               (3ull | 1ull << 6 | 2ull << 8 | 1ull << 10 | 1ull << 11)       /* as hakios.wifi.c's */

#define AUDIO_STREAM            0x1801
#define AUDIO_ADDRESSES         0x10000000ull   /* dt: qcom,iommu-dma-addr-pool of qcom,msm-audio-ion */
#define AUDIO_STREAM_BITS       (1ull << 32)    /* the stream's low bits (0x1801 & 0xf), where the DSP takes them from */


static struct {
	bool found, on, passed;         /* passed: the boot chain lets the stream through untranslated */
	uint32_t page, pages, match, context, old_smr, old_s2cr, old_sctlr;
	vm_offset_t tables;             /* three of 4K: the root, one of the second level, one of the third */
} space;
static vm_offset_t buffer;              /* BUFFER_BYTES of ours, the periods (and MIC_BYTES behind them: the microphones') */
static uint64_t buffer_address;         /* as the DSP is to know it */

static bool
space_find(void)
{
	bool used[256] = { false };
	uint32_t scr0 = get(&apps_smmu, "scr0", SMMU_SCR0), idr0 = get(&apps_smmu, "idr0", SMMU_IDR0);
	uint32_t idr1 = get(&apps_smmu, "idr1", SMMU_IDR1), matches = idr0 & 0xff, contexts = idr1 & 0xff;

	if (scr0 & 1u << 3) {
		say("sound: this SMMU numbers its streams with 16 bits, which nothing here is written for\n");
		return false;
	}
	space.page = idr1 >> 31 ? 0x10000 : 0x1000;
	space.pages = 2u << (idr1 >> 28 & 7);
	if (2 * space.pages * space.page != 0x100000) {
		say("sound: the SMMU says it has 2 x %u pages of %#x bytes, not a megabyte: its contexts are not looked for\n",
		    space.pages, space.page);
		return false;
	}
	space.match = ~0u;
	for (uint32_t n = 0; n < matches && SMMU_SMR(n) < 0xc00; n++) {
		uint32_t smr = rd(apps_smmu.base + SMMU_SMR(n)), s2cr = rd(apps_smmu.base + SMMU_S2CR(n));
		uint32_t stream = smr & 0x7fff, mask = smr >> 16 & 0x7fff;

		if (smr >> 31) {
			used[s2cr & 0xff] = true;
			if (((stream ^ AUDIO_STREAM) & ~mask) == 0) {
				say("sound: match register %u covers the audio stream already: stream %#x mask %#x, s2cr %#x\n", n,
				    stream, mask, s2cr);
				if ((s2cr >> 16 & 3) == 1) {
					space.passed = true;
					return true;
				}
				say("sound: ... and does not let it through untranslated: it is somebody's, and is left alone\n");
				return false;
			}
		} else if (space.match == ~0u) {
			space.match = n;
			space.old_smr = smr;
			space.old_s2cr = s2cr;
		}
	}
	for (space.context = 0; space.context < contexts && used[space.context]; space.context++) {
	}
	if (space.match == ~0u || space.context >= contexts) {
		say("sound: the SMMU has no match register or no context left\n");
		return false;
	}
	apps_smmu_second.phys = apps_smmu.phys + space.page;
	apps_smmu_context.phys = apps_smmu.phys + (space.pages + space.context) * space.page;
	say("sound: the boot chain has set nothing up for stream %#x; free: match register %u (smr %#x, s2cr %#x) and context %u, at "
	    "%#x\n", AUDIO_STREAM, space.match, space.old_smr, space.old_s2cr, space.context, apps_smmu_context.phys);
	space.old_sctlr = get(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR);
	if (space.old_sctlr & 1) {
		say("sound: CONTEXT %u IS SWITCHED ON although no stream is sent through it: it is somebody's, and is left alone\n",
		    space.context);
		return false;
	}
	space.found = true;
	return true;
}

static void
space_faults(void)
{
	uint32_t status, global;

	if (!space.on) {
		return;
	}
	status = rd(apps_smmu_context.base + SMMU_CB_FSR);
	global = rd(apps_smmu.base + SMMU_SGFSR);
	if ((status & SMMU_FSR_ALL) == 0 && global == 0) {
		say("sound: the SMMU has refused the DSP nothing (context %u: fsr %#x; sgfsr 0)\n", space.context, status);
		return;
	}
	say("sound: THE SMMU HAS REFUSED A REQUEST: context %u: status %#x, address %#llx, syndrome %#x; the SMMU as a whole: status "
	    "%#x, stream %#x\n", space.context, status, (uint64_t)rd(apps_smmu_context.base + SMMU_CB_FAR + 4) << 32 |
	    rd(apps_smmu_context.base + SMMU_CB_FAR), rd(apps_smmu_context.base + SMMU_CB_FSYNR0), global,
	    rd(apps_smmu.base + SMMU_SGFSYNR1));
}

/* Our buffer behind the DSP's addresses from AUDIO_ADDRESSES on, through a context of ours. */
static bool
space_on(void)
{
	uint64_t *root, *second, *third, table_root;
	uint32_t smr = SMMU_SMR(space.match), s2cr = SMMU_S2CR(space.match), sees = 1u << 31 | AUDIO_STREAM;

	if (kmem_alloc(kernel_map, &space.tables, 3 * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	root = (uint64_t *)space.tables;
	second = (uint64_t *)(space.tables + 4096);
	third = (uint64_t *)(space.tables + 8192);
	root[AUDIO_ADDRESSES >> 30 & 0x1ff] = kvtophys((vm_offset_t)second) | 3;
	second[AUDIO_ADDRESSES >> 21 & 0x1ff] = kvtophys((vm_offset_t)third) | 3;
	for (unsigned page = 0; page < SHARED_BYTES / 4096; page++) {
		third[(AUDIO_ADDRESSES >> 12 & 0x1ff) + page] = kvtophys(buffer + 4096 * page) | AUDIO_PTE;
	}
	for (vm_offset_t line = space.tables; line < space.tables + 3 * 4096; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
	table_root = kvtophys(space.tables) | (uint64_t)space.context << 48;
	say("sound: THE SMMU IS ABOUT TO BE WRITTEN: context %u gets page tables of ours (root %#llx) for the %u KB of the periods and the microphones' "
	    "at %#llx, and match register %u sends stream %#x through it\n", space.context, table_root & PTE_ADDRESS,
	    SHARED_BYTES / 1024, AUDIO_ADDRESSES, space.match, AUDIO_STREAM);
	if (pause_ms) {
		sleep_ms(pause_ms);
	}
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, 0);
	put(&apps_smmu_second, "cba2r", SMMU_CBA2R(space.context), SMMU_CBA2R_64_BIT);
	put(&apps_smmu_second, "cbar", SMMU_CBAR(space.context), SMMU_CBAR_STAGE_1);
	put(&apps_smmu_context, "tcr2", SMMU_CB_TCR2, SMMU_TCR2);
	put(&apps_smmu_context, "tcr", SMMU_CB_TCR, SMMU_TCR_39_BITS);
	put(&apps_smmu_context, "ttbr0, low", SMMU_CB_TTBR0, (uint32_t)table_root);
	put(&apps_smmu_context, "ttbr0, high", SMMU_CB_TTBR0 + 4, (uint32_t)(table_root >> 32));
	put(&apps_smmu_context, "ttbr1, low", SMMU_CB_TTBR1, 0);
	put(&apps_smmu_context, "ttbr1, high", SMMU_CB_TTBR1 + 4, 0);
	put(&apps_smmu_context, "mair0", SMMU_CB_MAIR0, SMMU_MAIR0);
	put(&apps_smmu_context, "mair1", SMMU_CB_MAIR1, 0);
	put(&apps_smmu_context, "fsr", SMMU_CB_FSR, SMMU_FSR_ALL);
	put(&apps_smmu_context, "tlbiasid", SMMU_CB_TLBIASID, space.context);
	put(&apps_smmu_context, "tlbsync", SMMU_CB_TLBSYNC, 1);
	for (unsigned ms = 0; rd(apps_smmu_context.base + SMMU_CB_TLBSTATUS) & 1; ms++) {
		if (ms == 100) {
			say("sound: the SMMU does not finish forgetting old translations\n");
			return false;
		}
		sleep_ms(1);
	}
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, SMMU_SCTLR_ON);
	space.on = true;
	put(&apps_smmu, "s2cr", s2cr, space.context);
	put(&apps_smmu, "smr", smr, sees);
	if (get(&apps_smmu, "smr", smr) != sees || (get(&apps_smmu, "s2cr", s2cr) & 0x300ff) != space.context ||
	    !(get(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR) & 1) ||
	    get(&apps_smmu_context, "ttbr0, low", SMMU_CB_TTBR0) != (uint32_t)table_root) {
		say("sound: THE SMMU DID NOT TAKE WHAT WAS WRITTEN: stream %#x is not going through context %u\n", AUDIO_STREAM,
		    space.context);
		return false;
	}
	say("sound: THE AUDIO STREAM GOES THROUGH CONTEXT %u of the SMMU, with our page tables\n", space.context);
	return true;
}

static void
space_off(void)
{
	if (!space.on) {
		return;
	}
	space_faults();
	say("sound: the audio stream and context %u of the SMMU are put back as they were found\n", space.context);
	put(&apps_smmu, "smr", SMMU_SMR(space.match), space.old_smr);
	put(&apps_smmu, "s2cr", SMMU_S2CR(space.match), space.old_s2cr);
	put(&apps_smmu_context, "sctlr", SMMU_CB_SCTLR, space.old_sctlr);
	get(&apps_smmu, "smr", SMMU_SMR(space.match));
	space.on = false;
}

/*
 * The DSP's view of our memory is one: the sound's periods and the microphones' buffers behind them
 * (hakios.mic.c), through the same stream and context. Whoever comes first sets it up, whoever
 * leaves last takes it down. user: 0 the sound, 1 the microphones. With hakios_smmu_lock held.
 */
static uint32_t space_users;

static bool
shared_get(unsigned user)
{
	if (space_users == 0) {
		if (buffer == 0 && kmem_alloc(kernel_map, &buffer, SHARED_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			buffer = 0;
			say("sound: no memory for the DSP's buffers\n");
			return false;
		}
		if (!space.found && !space.passed && !space_find()) {
			return false;
		}
		if (!space.passed && !space.on && !space_on()) {
			return false;
		}
		buffer_address = space.passed ? (kvtophys(buffer) | AUDIO_STREAM_BITS) : (AUDIO_ADDRESSES | AUDIO_STREAM_BITS);
		if (space.passed) {
			for (unsigned page = 1; page < SHARED_BYTES / 4096; page++) {
				if (kvtophys(buffer + 4096 * page) != kvtophys(buffer) + 4096 * page) {
					say("sound: the DSP's buffers are not one piece of memory, and the stream is not translated\n");
					return false;
				}
			}
		}
	}
	space_users |= 1u << user;
	return true;
}

static void
shared_put(unsigned user)
{
	if (!(space_users & 1u << user)) {
		return;
	}
	space_users &= ~(1u << user);
	if (space_users == 0) {
		space_off();
	}
}

bool
hakios_audio_dsp_memory(uintptr_t *memory, uint64_t *dsp_address, uint32_t *bytes)
{
	bool ok;

	lck_mtx_lock(&hakios_smmu_lock);
	ok = shared_get(1);
	lck_mtx_unlock(&hakios_smmu_lock);
	if (ok) {
		*memory = buffer + BUFFER_BYTES;
		*dsp_address = buffer_address + BUFFER_BYTES;
		*bytes = MIC_BYTES;
	}
	return ok;
}

void
hakios_audio_dsp_memory_put(void)
{
	lck_mtx_lock(&hakios_smmu_lock);
	shared_put(1);
	lck_mtx_unlock(&hakios_smmu_lock);
}

/* ---- ADM and ASM: the path and the stream --------------------------------------------------------------- */

#define ADM_CMD_DEVICE_OPEN_V5                  0x00010326u
#define ADM_CMDRSP_DEVICE_OPEN_V5               0x00010329u
#define ADM_CMD_DEVICE_CLOSE_V5                 0x00010327u
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5          0x00010325u
#define ADM_PATH_PLAYBACK                       1
#define ADM_MATRIX_AUDIO_RX                     0
#define ADM_TOPOLOGY_NONE                       0x00010312u
#define ADM_BITS                                24

#define ASM_CMD_SHARED_MEM_MAP_REGIONS          0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS       0x00010d93u
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS        0x00010d94u
#define ASM_STREAM_CMD_OPEN_WRITE_V3            0x00010db3u
#define ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2        0x00010d98u
#define ASM_SESSION_CMD_RUN_V2                  0x00010daau
#define ASM_DATA_CMD_WRITE_V2                   0x00010dabu
#define ASM_DATA_EVENT_WRITE_DONE_V2            0x00010d99u
#define ASM_SESSION_EVENT_RX_UNDERFLOW          0x00010c17u
#define ASM_STREAM_CMD_CLOSE                    0x00010bcdu
#define ASM_TOPOLOGY_NONE                       0x00010c68u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2      0x00010da5u
#define ASM_SHMEM_4K_POOL                       3
#define SESSION                                 1
#define STREAM_PORT                             (SESSION << 8 | 1)
#define WRITE_TOKEN                             0x80000000u     /* | the period: what a write's "done" carries back */
#define PCM_CHANNEL_FL                          1
#define PCM_CHANNEL_FR                          2

static volatile bool stopping;          /* the run is ending: whatever plays stops */
static bool mapped, copp_open, stream_open;
static uint32_t map_handle, copp;
static volatile uint32_t returned;      /* the periods the DSP has said it is done with (a bit each) */
static volatile uint32_t written_done, underflows, write_errors;

/* The DSP's events: the "done" of every write, and underflows. On the link's thread. */
static bool
events(uint8_t service, __unused uint16_t port, uint32_t opcode, uint32_t token, const uint32_t *payload, uint32_t length)
{
	if (service != APR_SVC_ASM) {
		return false;
	}
	if (opcode == ASM_DATA_EVENT_WRITE_DONE_V2 && (token & WRITE_TOKEN)) {
		if (length >= 16 && payload[3] != 0) {
			OSIncrementAtomic((volatile SInt32 *)&write_errors);
		}
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(1u << (token & 31), &returned);
		return true;
	}
	if (opcode == APR_BASIC_RSP_RESULT && (token & WRITE_TOKEN)) {
		/* (a write the DSP refused outright: it answers it as a command) */
		OSIncrementAtomic((volatile SInt32 *)&write_errors);
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(1u << (token & 31), &returned);
		return true;
	}
	if (opcode == ASM_SESSION_EVENT_RX_UNDERFLOW) {
		OSIncrementAtomic((volatile SInt32 *)&underflows);
		return true;
	}
	return false;
}

/* mona GPR events: WR_SHMEM_EP buffer done replies on source/dest port GPR_GRAPH_PORT. */
static bool
mona_events(__unused uint32_t src_port, uint32_t dest_port, uint32_t opcode, uint32_t token, const uint32_t *payload,
    uint32_t length)
{
	if (dest_port != GPR_GRAPH_PORT && !(token & (WRITE_TOKEN | READ_TOKEN))) {
		return false;
	}
	if (opcode == DATA_CMD_RSP_RD_SH_MEM_EP_DATA_BUFFER_V2 && (token & READ_TOKEN)) {
		unsigned i = token & (RD_BUFFERS - 1);

		rd_status[i] = length >= 4 ? payload[0] : 0;
		rd_size[i] = length >= 20 ? payload[4] : 0;
		OSBitOrAtomic(1u << i, &rd_returned);
		return true;
	}
	if (opcode == GPR_BASIC_RSP_RESULT && (token & READ_TOKEN) && !(token & WRITE_TOKEN)) {
		rd_bad++;
		return true;
	}
	if (opcode == DATA_CMD_RSP_WR_SH_MEM_DONE_V2 && (token & WRITE_TOKEN)) {
		if (length >= 16 && payload[3] != 0) {
			OSIncrementAtomic((volatile SInt32 *)&write_errors);
		}
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(1u << (token & 31), &returned);
		return true;
	}
	if (opcode == GPR_BASIC_RSP_RESULT && (token & WRITE_TOKEN)) {
		OSIncrementAtomic((volatile SInt32 *)&write_errors);
		OSIncrementAtomic((volatile SInt32 *)&written_done);
		OSBitOrAtomic(1u << (token & 31), &returned);
		return true;
	}
	return false;
}

static bool
stream_on(void)
{
	struct {
		uint16_t pool, regions;
		uint32_t property;
		uint32_t low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1, 0, (uint32_t)buffer_address, (uint32_t)(buffer_address >> 32),
		                          BUFFER_BYTES };
	struct {
		uint16_t flags, mode, endpoint1, endpoint2;
		uint32_t topology;
		uint16_t channels, bits;
		uint32_t rate;
		uint8_t map[8];
	} __attribute__((packed)) open = { 0, ADM_PATH_PLAYBACK, PORT, 0xffff, ADM_TOPOLOGY_NONE, 2, ADM_BITS, RATE,
		                           { PCM_CHANNEL_FL, PCM_CHANNEL_FR } };
	struct {
		uint32_t matrix, sessions;
		uint16_t session, copps;
		uint16_t copp[2];
	} __attribute__((packed)) route = { ADM_MATRIX_AUDIO_RX, 1, SESSION, 1, { 0, 0 } };
	struct {
		uint32_t flags;
		uint16_t sink, bits;
		uint32_t topology, format;
	} __attribute__((packed)) write = { 0, 0, 16, ASM_TOPOLOGY_NONE, ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2 };
	struct {
		uint32_t size;
		uint16_t channels, bits;
		uint32_t rate;
		uint16_t is_signed, reserved;
		uint8_t map[8];
	} __attribute__((packed)) format = { 20, 2, 16, RATE, 1, 0, { PCM_CHANNEL_FL, PCM_CHANNEL_FR } };
	uint32_t run[3] = { 0, 0, 0 };
	struct hakios_apr_answer answer;

	if (sound_mona) {
		struct {
			uint16_t pool, regions;
			uint32_t property;
			uint32_t low, high, size;
		} __attribute__((packed)) oob_map = { ASM_SHMEM_4K_POOL, 1, 0, (uint32_t)(buffer_address + OOB_OFFSET),
			                              (uint32_t)((buffer_address + OOB_OFFSET) >> 32), OOB_BYTES };

		announce("map the graph's page and the periods for AudioReach and open/prepare/start the WR_SHMEM_EP -> QUINARY I2S_SINK graph");
		if (!gpr_command("APM shared memory map (the graph's page)", GPR_GRAPH_PORT, GPR_APM_IID,
		    APM_CMD_SHARED_MEM_MAP_REGIONS, &oob_map, sizeof(oob_map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, &answer)) {
			return false;
		}
		oob_mapped = true;
		oob_handle = answer.words[0];
		if (!gpr_command("APM shared memory map", GPR_GRAPH_PORT, GPR_APM_IID, APM_CMD_SHARED_MEM_MAP_REGIONS, &map,
		    sizeof(map), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS, &answer)) {
			return false;
		}
		mapped = true;
		map_handle = answer.words[0];
		say("sound: our %u KB at %#llx are the DSP's AudioReach handle %#x (the graph's page: %#x)\n",
		    BUFFER_BYTES / 1024, buffer_address, map_handle, oob_handle);
		if (sound_replay) {
			return rp_up();
		}
		if (tx_path) {
			mona_tx_up();           /* Android's order: the feedback (VA TX) before the speaker (VA RX) */
		}
		if (!mona_graph_open()) {
			return false;
		}
		ar_graph_open = true;
		/* the formats, then prepare: Linux's order (q6apm-dai.c: shmem format, I2S format, prepare, start) */
		if (!mona_shmem_set_cfg() || (graph_cnv && graph_dec && !mona_dec_set_cfg()) || (graph_cnv && !mona_cnv_set_cfg()) || !mona_i2s_set_cfg() || !mona_graph_mgmt("APM graph prepare", APM_CMD_GRAPH_PREPARE) ||
		    !mona_graph_mgmt("APM graph start", APM_CMD_GRAPH_START)) {
			return false;
		}
		ar_graph_started = true;
		return true;
	}
	announce("the DSP is given our periods (ASM), a device path to the port (ADM) and a stream routed to it (ASM)");
	if (!command("our periods, mapped for the DSP", APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_MAP_REGIONS, &map, sizeof(map),
	    ASM_CMDRSP_SHARED_MEM_MAP_REGIONS, &answer)) {
		return false;
	}
	mapped = true;
	map_handle = answer.words[0];
	say("sound: our %u KB at %#llx are the DSP's handle %#x\n", BUFFER_BYTES / 1024, buffer_address, map_handle);
	if (!command("a device path to the port: playback, no processing, 2 channels of 24 bits at 48 kHz", APR_SVC_ADM, PORT,
	    ADM_CMD_DEVICE_OPEN_V5, &open, sizeof(open), ADM_CMDRSP_DEVICE_OPEN_V5, &answer)) {
		return false;
	}
	if (answer.words[0] != 0) {
		say("sound: the device path: REFUSED: %s\n", dsp_error(answer.words[0]));
		return false;
	}
	copp_open = true;
	copp = answer.words[1] & 0xffff;        /* (the upper half is reserved) */
	route.copp[0] = (uint16_t)copp;
	say("sound: the device path is open: COPP %u\n", copp);
	if (!command("the stream, opened for writing: 16-bit linear PCM, no processing", APR_SVC_ASM, STREAM_PORT,
	    ASM_STREAM_CMD_OPEN_WRITE_V3, &write, sizeof(write), 0, NULL)) {
		return false;
	}
	stream_open = true;
	return command("session 1 routed to the device path", APR_SVC_ADM, 0, ADM_CMD_MATRIX_MAP_ROUTINGS_V5, &route, sizeof(route),
	           0, NULL) &&
	       command("the stream's format: 2 channels of 16 bits at 48 kHz, left and right", APR_SVC_ASM, STREAM_PORT,
	           ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2, &format, sizeof(format), 0, NULL) &&
	       command("the session, run", APR_SVC_ASM, STREAM_PORT, ASM_SESSION_CMD_RUN_V2, run, sizeof(run), 0, NULL);
}

static void
stream_off(void)
{
	uint32_t handle = map_handle;

	if (sound_mona) {
		/*
		 * stop, CLOSE, then unmap: the memory goes only once no module of the graph holds it. Unmapped
		 * first (stop, unmap, close, as it was), the DSP died at once in its processing thread
		 * ("err_qdi.c:1211:EX:audio_process", 2026-11-30) -- which is also why the close never answered
		 * and why the kernel went down a moment after every tone.
		 */
		rp_down();              /* (sound_replay's, if it is up) */
		if (ar_graph_started) {
			(void)mona_graph_mgmt("APM graph stop", APM_CMD_GRAPH_STOP);
			ar_graph_started = false;
		}
		if (ar_graph_open) {
			(void)mona_graph_mgmt("APM graph close", APM_CMD_GRAPH_CLOSE);
			ar_graph_open = false;
		}
		mona_tx_down();
		if (mapped) {
			(void)gpr_command("APM shared memory unmap", GPR_GRAPH_PORT, GPR_APM_IID,
			    APM_CMD_SHARED_MEM_UNMAP_REGIONS, &handle, sizeof(handle), 0, NULL);
			mapped = false;
		}
		if (oob_mapped) {
			uint32_t oh = oob_handle;

			(void)gpr_command("APM shared memory unmap (the graph's page)", GPR_GRAPH_PORT, GPR_APM_IID,
			    APM_CMD_SHARED_MEM_UNMAP_REGIONS, &oh, sizeof(oh), 0, NULL);
			oob_mapped = false;
		}
		return;
	}
	if (stream_open) {
		command("the stream, closed", APR_SVC_ASM, STREAM_PORT, ASM_STREAM_CMD_CLOSE, NULL, 0, 0, NULL);
		stream_open = false;
	}
	if (copp_open) {
		command("the device path, closed", APR_SVC_ADM, (uint16_t)copp, ADM_CMD_DEVICE_CLOSE_V5, NULL, 0, 0, NULL);
		copp_open = false;
	}
	if (mapped) {
		command("our periods, unmapped", APR_SVC_ASM, 0, ASM_CMD_SHARED_MEM_UNMAP_REGIONS, &handle, sizeof(handle), 0, NULL);
		mapped = false;
	}
}

/* ---- the test tone ----------------------------------------------------------------------------------- */

/* 1 kHz at 48 kHz, -20 dBFS (a peak of 3277): one cycle */
static const int16_t tone[48] = {
	0, 428, 848, 1254, 1638, 1995, 2317, 2600, 2838, 3028, 3165, 3249,
	3277, 3249, 3165, 3028, 2838, 2600, 2317, 1995, 1638, 1254, 848, 428,
	0, -428, -848, -1254, -1638, -1995, -2317, -2600, -2838, -3028, -3165, -3249,
	-3277, -3249, -3165, -3028, -2838, -2600, -2317, -1995, -1638, -1254, -848, -428,
};
static uint32_t tone_at;

/*
 * The chime: C5, E5, G5 (two partials each), 450 ms a note with a 10 ms attack and a ~200 ms decay, then 1.6 s
 * of quiet; at most about -22 dBFS. Integer only: a phase accumulator into the 48-step sine table above (whose
 * peak is 3277), the decay a Q16 multiply a sample.
 */
static int16_t
chime_sample(uint32_t at)
{
	static const uint32_t step[3] = { 523250, 659250, 783990 };    /* mHz */
	const uint32_t note_len = 21600, cycle = 3 * 21600 + 76800;
	uint32_t in = at % cycle, note = in / note_len, t = in % note_len;
	uint64_t ph1, ph2;
	int32_t v, env;

	if (note >= 3) {
		return 0;
	}
	/* the envelope, Q16: attack over 480 samples, then exp(-5 t) ~ (1 - 5/48000)^t, done by halving every 6650 */
	env = t < 480 ? (int32_t)(t * 65536 / 480) : (int32_t)(65536 >> ((t - 480) / 6650));
	if (t >= 480) {
		uint32_t r = (t - 480) % 6650;
		env -= (int32_t)((int64_t)env * r / 13300);     /* the straight line between halvings */
	}
	ph1 = (uint64_t)t * step[note] * 48 / 48000000;         /* index into the 48-step table */
	ph2 = (uint64_t)t * step[note] * 96 / 48000000;
	v = tone[ph1 % 48] + tone[ph2 % 48] * 3 / 10;
	return (int16_t)((int64_t)v * env / 65536 * 7 / 10);
}

static void
period_fill(unsigned period, bool silent)
{
	int16_t *samples = (int16_t *)(buffer + 4096 * period);
	int32_t *wide = (int32_t *)(void *)samples;

	for (unsigned frame = 0; frame < TONE_FRAMES; frame++) {
		int16_t sample = silent ? 0 : chime_sample(tone_at++);

		if (sample_bits == 32) {
			wide[2 * frame] = (int32_t)sample * 65536;
			wide[2 * frame + 1] = (int32_t)sample * 65536;
		} else {
			samples[2 * frame] = sample;
			samples[2 * frame + 1] = sample;
		}
	}
	for (vm_offset_t line = (vm_offset_t)samples; line < (vm_offset_t)samples + TONE_BYTES; line += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line));        /* the DSP reads memory, not our caches */
	}
	__asm__ volatile ("dsb sy");
}

static bool
period_write(unsigned period)
{
	if (sound_mona) {
		uint32_t write_v2[11] = {
			(uint32_t)(buffer_address + 4096 * period),
			(uint32_t)((buffer_address + 4096 * period) >> 32),
			map_handle, TONE_BYTES, 0, 0, 0, 0, 0, 0, 0,
		};

		return hakios_adsp_gpr(GPR_GRAPH_PORT, shmem_iid, WRITE_TOKEN | period,
		    DATA_CMD_WR_SH_MEM_EP_DATA_BUF_V2, write_v2, sizeof(write_v2), 0, NULL);
	}
	uint32_t write[8] = { (uint32_t)(buffer_address + 4096 * period), (uint32_t)((buffer_address + 4096 * period) >> 32),
		              map_handle, PERIOD_BYTES, period, 0, 0, 0 };

	return hakios_adsp_apr(APR_SVC_ASM, STREAM_PORT, WRITE_TOKEN | period, ASM_DATA_CMD_WRITE_V2, write, sizeof(write), 0, NULL);
}

/*
 * The tone, written period after period as the DSP gives them back, for `ms'; then silence until
 * the DSP has given every period back. What came back and how fast is said.
 */
static bool
play(uint32_t ms, bool amplifiers)
{
	uint64_t began, last_look, ended;
	uint32_t sent = 0, done_before = written_done, healthy_looks = 0;
	bool ok = true, tone_over = false;

	returned = 0;
	tone_at = 0;
	for (unsigned p = 0; p < PERIODS; p++) {
		period_fill(p, false);
	}
	began = last_look = now_us();
	for (unsigned p = 0; p < PERIODS; p++) {
		if (!period_write(p)) {
			say("sound: the write of period %u could not be sent\n", p);
			return false;
		}
		sent++;
	}
	for (;;) {
		uint32_t back = returned;
		uint64_t now = now_us();

		if (back != 0) {
			OSBitAndAtomic(~back, &returned);
			for (unsigned p = 0; p < PERIODS; p++) {
				if (!(back & 1u << p) || tone_over) {
					continue;
				}
				period_fill(p, false);
				if (!period_write(p)) {
					say("sound: the write of period %u could not be sent\n", p);
					ok = false;
					tone_over = true;
					break;
				}
				sent++;
			}
		}
		if (!tone_over && (now - began >= ms * 1000ull || stopping)) {
			tone_over = true;
		}
		if (tone_over && written_done - done_before >= sent) {
			break;
		}
		if (now - began > ms * 1000ull + 2000000) {
			say("sound: THE DSP HAS NOT GIVEN EVERY PERIOD BACK 2 s after the end (%u of %u)\n", written_done - done_before,
			    sent);
			ok = false;
			break;
		}
		if (written_done == done_before && now - began > 1000000) {
			say("sound: THE DSP HAS GIVEN NO PERIOD BACK IN A SECOND\n");
			ok = false;
			break;
		}
		if (amplifiers && now - last_look >= 200000) {
			last_look = now;
			healthy_looks++;
			if (healthy_looks == 3 || healthy_looks == 9) {
				hakios_speaker_regs("during the tone");     /* (the full dump took ~3 s of I2C: it starved the DSP) */
				(void)hakios_speaker_monitor(true);
			}
			if (healthy_looks == 5 && pin_toggle >= 6 && pin_toggle <= 9) {
				uint32_t cfg = GPIO_CFG(pin_toggle), io = GPIO_IO(pin_toggle);

				say("sound: lpi_gpio%u toggled by hand at 1 kHz for 500 ms\n", pin_toggle);
				put(&lpi, "cfg (plain output)", cfg, CFG_8MA | CFG_OUTPUT);
				for (unsigned t = 0; t < 1000; t++) {
					wr(lpi.base + io, (t & 1) ? 2 : 0);
					delay(500);
				}
				put(&lpi, "cfg (func2 again)", cfg, CFG_LPI_FUNC2 | CFG_8MA | CFG_OUTPUT);
				put(&lpi, "io", io, 2);
				say("sound: lpi_gpio%u back to func2\n", pin_toggle);
			}
			if (healthy_looks == 6 && tx_started) {
				rd_say("in the middle of the tone");
			}
			if (healthy_looks == 6) {
				hakios_speaker_regs_more("during the tone");
				for (unsigned p = 0; p < TDM_PINS; p++) {     /* the LPI pins as they are while the tone plays */
					(void)get(&lpi, mona_i2s_pins[p].name, GPIO_CFG(mona_i2s_pins[p].pin));
				}
			}
			if (!hakios_speaker_healthy()) {
				ok = false;
				tone_over = true;
			}
		}
		rd_poll();
		sleep_ms(2);
	}
	ended = now_us();
	{
		uint32_t done = written_done - done_before;
		uint64_t frames = (uint64_t)done * TONE_FRAMES, us = ended - began;

		say("sound: %u periods written, %u given back (%u with an error), %u underflows, in %llu ms: the DSP took %llu frames a "
		    "second%s\n", sent, done, write_errors, underflows, us / 1000, us ? frames * 1000000 / us : 0,
		    amplifiers ? "" : " (the amplifiers off: nothing to hear)");
		if (amplifiers) {
			say("sound: the amplifiers' status looked at %u times while it played\n", healthy_looks);
		}
	}
	return ok;
}

/* ---- sound=4: what iOS plays ------------------------------------------------------------------------------ */

/*
 * /dev/hakios-audio's writer (the audio server's real-time thread, hakios.audio.c) puts frames
 * into a ring and does not wait; the feeder, a thread of ours, takes them from there into each
 * period the DSP gives back (and silence when there is nothing), so the stream never stops
 * while the run lasts. The amplifiers are only on while there is sound: the watcher starts them
 * (and fades them in to sound_below) when a write is not silence, and stops them after three
 * seconds of silence or no writes.
 */
#define RING_FRAMES             32768           /* 0.68 s; a power of two, the indices run on and wrap */
#define SILENCE                 8               /* samples no larger than this are silence (as hakios.audio.c's) */
#define QUIET_BEFORE_OFF_US     3000000ull

static int16_t ring[RING_FRAMES * 2];
static volatile uint32_t ring_head, ring_tail;  /* frames: written by the sink, taken by the feeder */
static volatile uint64_t last_sound_us;         /* when the latest write that was not silence came */
static volatile bool feeder_runs, watcher_runs;
static uint64_t fed_frames, silent_frames, ios_frames;
static volatile uint32_t ios_peak;              /* the largest sample since the amplifiers last started */

/* From the writer's thread, under hakios.audio.c's lock: never waits. */
static uint32_t
ios_sink(const int16_t *frames, uint32_t count)
{
	uint32_t head = ring_head, room = RING_FRAMES - (head - ring_tail), taken = count < room ? count : room;
	bool sound = false;

	for (uint32_t i = 0; i < taken; i++) {
		int16_t left = frames[2 * i], right = frames[2 * i + 1];
		uint32_t l = left < 0 ? (uint32_t)-(int32_t)left : (uint32_t)left, r = right < 0 ? (uint32_t)-(int32_t)right : (uint32_t)right;

		ring[2 * ((head + i) % RING_FRAMES)] = left;
		ring[2 * ((head + i) % RING_FRAMES) + 1] = right;
		sound |= l > SILENCE || r > SILENCE;
		if (l > ios_peak || r > ios_peak) {
			ios_peak = l > r ? l : r;
		}
	}
	OSMemoryBarrier();
	ring_head = head + taken;
	ios_frames += taken;
	if (sound) {
		last_sound_us = now_us();
	}
	return taken;
}

static uint32_t guard_periods;                  /* periods through the guard */
static volatile bool guard_on;                  /* the amplifiers are on: what the guard lets through is heard */

/* tenths of a dB as text: "-5.7" */
static const char *
db_text(char *text, int tenths)
{
	snprintf(text, 16, "%s%d.%d", tenths < 0 ? "-" : "", (tenths < 0 ? -tenths : tenths) / 10, (tenths < 0 ? -tenths : tenths) % 10);
	return text;
}

/* What the guard has done since it was last said (hakios.guard.c), as one line; nothing if `quiet'. */
static void
guard_say(const char *when, bool quiet)
{
	struct hakios_guard_report r;
	char t[6][16];

	hakios_guard_take_report(&r);
	if (r.blocks == 0 || quiet) {
		return;
	}
	/* (levels at the speakers: dB under a full-scale square wave at Android's level; gains in dB) */
	say("sound: the guard%s: peaks in %u, out %u (of 32768); gain now %s dB, least %s dB, held down by the 0.2 s/3 s/60 s "
	    "averages in %u/%u/%u of %u periods; peaks limited in %u frames (by %s dB at most); averages %s/%s/%s dB\n",
	    when, r.peak_in, r.peak_out, db_text(t[0], hakios_guard_decibels(r.gain * r.gain >> 30)),
	    db_text(t[1], hakios_guard_decibels(r.least_gain * r.least_gain >> 30)), r.rms_blocks, r.fast_blocks, r.slow_blocks,
	    r.blocks, r.limited_frames, db_text(t[2], hakios_guard_decibels((uint64_t)r.least_peak_gain * r.least_peak_gain >> 2)),
	    db_text(t[3], hakios_guard_decibels(r.rms)), db_text(t[4], hakios_guard_decibels(r.fast)),
	    db_text(t[5], hakios_guard_decibels(r.slow)));
}

/* A period from the ring, the rest of it silence. */
static void
period_fill_ios(unsigned period)
{
	int16_t *samples = (int16_t *)(buffer + 4096 * period);
	uint32_t tail = ring_tail, available = ring_head - tail, n = available < PERIOD_FRAMES ? available : PERIOD_FRAMES;

	OSMemoryBarrier();
	for (uint32_t i = 0; i < n; i++) {
		samples[2 * i] = ring[2 * ((tail + i) % RING_FRAMES)];
		samples[2 * i + 1] = ring[2 * ((tail + i) % RING_FRAMES) + 1];
	}
	bzero(samples + 2 * n, (PERIOD_FRAMES - n) * 4);
	OSMemoryBarrier();
	ring_tail = tail + n;
	fed_frames += n;
	silent_frames += PERIOD_FRAMES - n;
	/* the guard, on every period, silence too: its filter and its averages go on (hakios.guard.c) */
	hakios_guard_process(samples, PERIOD_FRAMES);
	if (n != 0 && hakios_audio_recording_fed()) {
		hakios_audio_record_fed(samples, n);
	}
	guard_periods++;
	for (vm_offset_t line = (vm_offset_t)samples; line < (vm_offset_t)samples + PERIOD_BYTES; line += 64) {
		__asm__ volatile ("dc cvac, %0" : : "r" (line));
	}
	__asm__ volatile ("dsb sy");
}

static void
feeder_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint32_t sent = 0, failed = 0;

	returned = 0;
	for (unsigned p = 0; p < PERIODS; p++) {
		period_fill_ios(p);
		sent += period_write(p);
	}
	while (!stopping) {
		uint32_t back = returned;
		static bool was_on;

		if (guard_on && !was_on) {
			guard_say("", true);    /* (what it did to the silence meanwhile is of no interest) */
			guard_periods = 0;
		} else if (was_on && !guard_on) {
			guard_say(" until the amplifiers stopped", false);
		} else if (guard_on && guard_periods >= 250) {
			guard_say(", 5 s", false);
			guard_periods = 0;
		}
		was_on = guard_on;
		if (back != 0) {
			OSBitAndAtomic(~back, &returned);
			for (unsigned p = 0; p < PERIODS; p++) {
				if (back & 1u << p) {
					period_fill_ios(p);
					if (period_write(p)) {
						sent++;
					} else {
						failed++;
					}
				}
			}
		}
		sleep_ms(2);
	}
	say("sound: the feeder stops: %u periods written (%u could not be sent), %u given back (%u with an error), %u underflows; "
	    "from iOS %llu frames came, %llu went to the DSP, %llu of silence filled in\n", sent, failed, written_done, write_errors,
	    underflows, ios_frames, fed_frames, silent_frames);
	feeder_runs = false;
	thread_terminate(current_thread());
}

/* The amplifiers' level as the guard is to reckon with it (sound_guard_as: louder than it is, for a test). */
static void
guard_level(uint32_t level_below)
{
	hakios_guard_attenuation(level_below < guard_as ? level_below : guard_as);
}

/*
 * The amplifiers are off. The guard goes on at their level all the same: what it lets through now reaches them
 * 160 ms later, behind the periods queued at the DSP, and if that is sound, they will have been started by then
 * (70 ms after it comes). While they are off nothing but silence comes, and the averages fall as a speaker cools.
 * Only when nothing can be heard at all -- iOS's volume at 0, the amplifiers given up on -- is the guard told so.
 */
static void
guard_off(bool unheard)
{
	guard_on = false;
	if (unheard) {
		hakios_guard_attenuation(HAKIOS_GUARD_SILENT);
	}
}

/*
 * The amplifiers on while there is sound, at the volume iOS has set (hakios_audio_volume(): how
 * far under the loudest, sound_below under Android's level), and off while iOS's volume is 0;
 * their status looked at every 200 ms while they are on. On the sound's thread.
 */
static void
watch(void)
{
	bool on = false, given_up = false, muted = false;
	uint64_t last_look = 0, last_monitor = 0;
	uint32_t starts = 0, changes = 0, generation = 0, extra = 0, monitor = 0, monitor_looks = 0;

	guard_level(below);                     /* (from the first sample on: see guard_off()) */

	while (!stopping) {
		uint64_t now = now_us(), sounded = last_sound_us;
		uint32_t extra_now, generation_now;
		bool muted_now;

		if (hakios_audio_volume(&extra_now, &muted_now, &generation_now) && generation_now != generation) {
			generation = generation_now;
			extra = extra_now;
			muted = muted_now;
			changes++;
			say("sound: iOS sets the volume: %s%u.%03u dB under the loudest, which is %u.%03u dB under Android's level%s\n",
			    muted ? "muted (0), " : "", extra / 8, extra % 8 * 125, below / 8, below % 8 * 125,
			    on ? (muted ? ": the amplifiers are stopped" : ": the amplifiers follow") : "");
			if (muted) {
				guard_off(true);
				if (on) {
					hakios_speaker_stop();
					on = false;
				}
			} else if (on && !hakios_speaker_volume(below + extra, 1)) {
				guard_off(true);
				on = false;
				given_up = true;
			} else if (!given_up) {
				guard_level(below + extra);
			}
		}
		if (!on && !given_up && !muted && sounded != 0 && now - sounded < 100000) {
			say_when("iOS plays: the amplifiers are started");
			starts++;
			ios_peak = 0;
			if (!hakios_speaker_start() || !hakios_speaker_volume(below + extra, 1)) {
				say("sound: THE AMPLIFIERS DID NOT START; iOS's sound goes on to the DSP, unheard\n");
				guard_off(true);
				given_up = true;
			} else {
				on = true;
				guard_on = true;
				last_look = now_us();
				last_monitor = 0;
				monitor_looks = 0;
				/* (what is written now is heard after the periods already queued at the DSP: PERIODS x 20 ms) */
				say("sound: the amplifiers are up %llu ms after the first write that was not silence; that write reaches "
				    "them %u ms after it was made, behind the periods queued at the DSP\n", (last_look - sounded) / 1000,
				    PERIODS * PERIOD_FRAMES / 48);
			}
		} else if (on && now - sounded > QUIET_BEFORE_OFF_US) {
			say_when("three seconds of silence: the amplifiers are stopped");
			say("sound: what iOS wrote while they were on peaked at %u%% of full scale (%u)\n", ios_peak * 100 / 32768,
			    ios_peak);
			guard_off(false);
			hakios_speaker_stop();
			on = false;
		} else if (on && now - last_look >= 200000) {
			last_look = now;
			if (!hakios_speaker_healthy()) {
				guard_off(true);
				on = false;
				given_up = true;
			} else if (now - last_monitor >= 1000000) {
				/* the amplifiers' temperature and the battery as they see it, every second: a reduction if Android's table asks for one */
				uint32_t wanted;

				last_monitor = now;
				wanted = hakios_speaker_monitor(monitor_looks++ % 10 == 0);
				if (wanted != monitor) {
					say("sound: the amplifiers' watch asks for %u.%03u dB less (it was %u.%03u)\n", wanted / 8, wanted % 8 * 125,
					    monitor / 8, monitor % 8 * 125);
					monitor = wanted;
					hakios_guard_monitor(monitor);
				}
			}
		}
		sleep_ms(5);
	}
	guard_off(true);
	say("sound: the watcher stops; the amplifiers were started %u times, iOS set the volume %u times%s\n", starts, changes,
	    given_up ? ", and the amplifiers were then given up on" : "");
	watcher_runs = false;
}

/* ---- the whole ---------------------------------------------------------------------------------------- */

static bool running, taken_down;

static void
take_down(void)
{
	stopping = true;
	if (level >= 4) {
		hakios_audio_set_sink("nothing", NULL);
	}
	for (unsigned ms = 0; ms < 3000 && (feeder_runs || watcher_runs); ms++) {
		sleep_ms(1);
	}
	lck_mtx_lock(&sound_lock);
	if (running && !taken_down) {
		taken_down = true;
		hakios_speaker_stop();
		stream_off();
		if (sound_mona) {
			if (prm_clk_on) {
				(void)mona_prm_i2s_clk(false);
				prm_clk_on = false;
			}
			pins_off();
			mona_vote_lpass(false);
			hakios_adsp_gpr_events(NULL);
		} else {
			afe_off();
			pins_off();
			hakios_adsp_apr_events(NULL);
		}
		lck_mtx_lock(&hakios_smmu_lock);
		shared_put(0);
		lck_mtx_unlock(&hakios_smmu_lock);
		say("sound: everything of the sound's is stopped and put back\n");
	}
	lck_mtx_unlock(&sound_lock);
}

static void
sound_thread(__unused void *parameter, __unused wait_result_t result)
{
	const uint8_t *acf = NULL;
	uint64_t acf_size = 0;
	uint32_t changes, ones, sync_changes, sync_ones, delay_s = 0;
	bool ok = false;

	/* sound_delay=S: S seconds first, so that the network (and rshell, which reads what is said) is up before
	 * anything is tried -- a test that stops the kernel otherwise stops it before anyone can read why */
	PE_parse_boot_argn("sound_delay", &delay_s, sizeof(delay_s));
	if (delay_s) {
		say("sound: waiting %u s before the test (sound_delay)\n", delay_s);
		delay_for_interval(delay_s, NSEC_PER_SEC);
	}
	lck_mtx_lock(&sound_lock);
	if (taken_down) {
		lck_mtx_unlock(&sound_lock);
		thread_terminate(current_thread());
	}
	if (level == 4) {
		say("sound: level 4: what iOS plays, through the port, a stream and the amplifiers, until the run ends\n");
	} else {
		say("sound: level %u: %s, for %u s\n", level, level == 1 ? "the speakers' TDM port" : level == 2 ?
		    "the port and a stream with a test tone, the amplifiers off" :
		    "the port, a stream with a test tone, and the amplifiers", seconds);
	}
	if (level >= 3) {
		acf = hakios_adsp_fw_file("aw882xx_acf.bin", &acf_size);
		if (acf == NULL) {
			say("sound: no /fw/aw882xx_acf.bin: put the phone's /vendor/etc/aw882xx_acf.bin into fw-audio/ and run SYSTEM=1 "
			    "userland/build.sh\n");
			goto out;
		}
		/*
		 * sound_spkr_stage=0: the amplifiers' file loaded and nothing more of theirs -- the rest as sound=2 (the
		 * tone, the amplifiers never touched). sound>=3 reset the phone within seconds of starting, sound=2 never
		 * did; this tells the file's load apart from the amplifiers' pins and I2C (build/agy-spk-reset/REPORT.md).
		 */
		PE_parse_boot_argn("sound_spkr_stage", &spkr_stage, sizeof(spkr_stage));
		if (spkr_stage == 0) {
			say("sound: sound_spkr_stage=0: %llu bytes of aw882xx_acf.bin loaded; the amplifiers are left alone (as sound=2)\n",
			    acf_size);
			hakios_adsp_fw_free(acf, acf_size);
			acf = NULL;
			level = 2;
			if (seconds > 3) {
				seconds = 3;
			}
		}
	}
	if (level >= 2) {
		lck_mtx_lock(&hakios_smmu_lock);
		ok = shared_get(0);
		lck_mtx_unlock(&hakios_smmu_lock);
		if (!ok) {
			goto out;
		}
		ok = false;
		if (sound_mona) {
			hakios_adsp_gpr_events(mona_events);
		} else {
			hakios_adsp_apr_events(events);
		}
	}
	if (sound_mona) {
		if (!mona_vote_lpass(true)) {
			goto out;
		}
		announce("mona: the Quinary MI2S LPI pins (0x03440000 gpios 6..9) and Q6PRM QUI_MI2S_IBIT clock");
		pins_on();
		prm_clk_on = mona_prm_i2s_clk(true);
		if (!prm_clk_on) {
			goto out;
		}
		sleep_ms(20);
		pin_activity(6, "the bit clock (lpi_gpio6)", &changes, &ones);
		pin_activity(7, "the frame sync (lpi_gpio7)", &sync_changes, &sync_ones);
		say("sound: clock id %#x: %s, %s\n", prm_clk_id(), changes > 100 ? "THE BIT CLOCK RUNS at lpi_gpio6" :
		    "lpi_gpio6 DOES NOT SHOW A RUNNING BIT CLOCK", sync_changes > 4 ? "THE FRAME SYNC RUNS at lpi_gpio7" :
		    "lpi_gpio7 shows no frame sync");
		/*
		 * sound=1 sound_clk_sweep=1: every LPASS I2S bit clock id from 0x100 to 0x113 in turn -- asked for,
		 * the pins watched, given back -- one line each: which one drives lpi_gpio6/7 on mona, in one boot.
		 */
		uint32_t sweep = 0;

		PE_parse_boot_argn("sound_clk_sweep", &sweep, sizeof(sweep));
		if (level == 1 && sweep) {
			uint32_t first = prm_clk_id();

			(void)mona_prm_i2s_clk(false);
			prm_clk_on = false;
			for (uint32_t id = 0x100; id <= 0x113; id++) {
				uint32_t c = 0, o = 0, sc = 0, so = 0;

				prm_clk_override = id;
				if (!mona_prm_i2s_clk(true)) {
					say("sound: sweep %#x: refused\n", id);
					continue;
				}
				sleep_ms(20);
				pin_activity(6, "the bit clock (lpi_gpio6)", &c, &o);
				pin_activity(7, "the frame sync (lpi_gpio7)", &sc, &so);
				say("sound: sweep %#x: lpi_gpio6 %u changes (%u ones), lpi_gpio7 %u changes%s\n", id, c, o, sc,
				    c > 100 ? "  <== THE BIT CLOCK RUNS" : "");
				(void)mona_prm_i2s_clk(false);
			}
			prm_clk_override = first;
		}
	} else {
		announce("the TDM pins (GPIO 97 to 100) to the interface, as Android's active state has them");
		pins_on();
		if (!afe_on()) {
			goto out;
		}
		sleep_ms(20);
		pin_activity(97, "the bit clock (gpio97)", &changes, &ones);
		pin_activity(100, "the frame sync (gpio100)", &sync_changes, &sync_ones);
		say("sound: %s\n", changes > 100 && sync_changes > 4 ? "THE TDM CLOCK AND FRAME SYNC RUN at the pins" :
		    "THE PINS DO NOT SHOW A RUNNING TDM CLOCK");
	}
	if (level == 1) {
		sleep_ms(seconds * 1000);
		ok = true;
		goto out;
	}
	if (!stream_on()) {
		goto out;
	}
	if (level == 4) {
		thread_t feeder;

		/*
		 * The feeder first, the moment the graph runs: the DSP is never left without periods. Started dry -- the
		 * amplifiers' set-up came first and takes seconds -- the DSP died in the graph's container
		 * ("err_qdi.c:1211:EX:audio_process:GC_5001", the same as on every graph stop, when the periods come back
		 * and none follow) and took the kernel with it (2026-11-30, live2). Silence until iOS plays.
		 */
		feeder_runs = true;
		if (kernel_thread_start(feeder_thread, NULL, &feeder) != KERN_SUCCESS) {
			feeder_runs = false;
			say("sound: no thread for the feeder\n");
			goto out;
		}
		thread_deallocate(feeder);
		say("sound: the feeder keeps the DSP's periods full (silence until iOS plays)\n");
		announce("the amplifiers, set up from Android's Music profile, powered down until iOS plays");
		if (!hakios_speaker_prepare(acf, acf_size)) {
			goto out;
		}
		hakios_adsp_fw_free(acf, acf_size);
		acf = NULL;
		watcher_runs = true;
		hakios_audio_set_sink("the speakers (the audio DSP, hakios.sound.c)", ios_sink);
		say("sound: WHAT IOS PLAYS GOES TO THE SPEAKERS from here on, %u.%03u dB under Android's level, until the run ends\n",
		    below / 8, below % 8 * 125);
		say("sound: through the guard (hakios.guard.c): %u.%03u dB of gain first (sound_gain), then high-pass at 200 Hz; peaks "
		    "3 dB, the 0.2 s/3 s/60 s power 6/9/12 dB under full scale at Android's level\n", gain / 8, gain % 8 * 125);
		if (guard_as < below) {
			say("sound: sound_guard_as=%u: FOR A TEST the guard reckons the amplifiers %u.%03u dB under Android's level, louder "
			    "than they are, and holds back as much as it would there\n", guard_as, guard_as / 8, guard_as % 8 * 125);
		}
		lck_mtx_unlock(&sound_lock);
		watch();
		thread_terminate(current_thread());
	}
	if (level >= 3) {
		/* the clock runs (the port is started, the stream as well): the amplifiers can lock to it */
		announce("the amplifiers, set up from Android's Music profile, then started at the lowest volume");
		if (spkr_stage <= 3) {
			/* the graph runs dry meanwhile, as long as the full set-up keeps it so */
			say("sound: sound_spkr_stage=%u: %s\n", spkr_stage, spkr_stage == 1 ? "the graph runs 3 s dry, the amplifiers left alone" :
			    spkr_stage == 2 ? "the amplifiers' pins read, nothing more" : "the amplifiers' pins and chip IDs read, nothing written");
			if (spkr_stage == 1) {
				sleep_ms(3000);
			} else {
				(void)hakios_speaker_look(acf, acf_size, spkr_stage);
			}
			say("sound: sound_spkr_stage=%u: SURVIVED; the tone without the amplifiers\n", spkr_stage);
			level = 2;
		} else if (!hakios_speaker_prepare(acf, acf_size) || !hakios_speaker_start()) {
			goto out;
		}
	}
	/* (the amplifiers are faded in before the tone begins: they fade in on silence, and the tone starts at that level) */
	if (level >= 3 && !hakios_speaker_volume(below, 50)) {
		goto out;
	}
	if (level >= 3) {
		say("sound: THE TONE PLAYS NOW for %u s: 1 kHz at -20 dBFS, both speakers, %u.%03u dB under Android's level\n",
		    seconds, below / 8, below % 8 * 125);
	}
	say_when("the tone begins");
	ok = play(seconds * 1000, level >= 3);
	say_when("the tone has ended");
	space_faults();
out:
	if (acf != NULL) {
		hakios_adsp_fw_free(acf, acf_size);
	}
	lck_mtx_unlock(&sound_lock);
	take_down();
	say("sound: %s; last: %s\n", ok ? "LEVEL DONE" : "STOPPED SHORT", last_write);
	thread_terminate(current_thread());
}

void
hakios_sound_dsp_up(void)
{
	thread_t thread;

	if (!PE_parse_boot_argn("sound", &level, sizeof(level)) || level == 0) {
		return;
	}
	if (level > 4) {
		level = 4;
	}
	sound_mona = hakios_adsp_is_mona();
	PE_parse_boot_argn("sound_secs", &seconds, sizeof(seconds));
	PE_parse_boot_argn("sound_bits", &sample_bits, sizeof(sample_bits));
	PE_parse_boot_argn("sound_cnv", &graph_cnv, sizeof(graph_cnv));
	PE_parse_boot_argn("sound_dec", &graph_dec, sizeof(graph_dec));
	sound_replay = sound_mona;      /* mona: Android's own graph by default (the one that is heard); sound_replay=0: ours */
	PE_parse_boot_argn("sound_replay", &sound_replay, sizeof(sound_replay));
	if (sound_replay) {
		shmem_iid = RP_SHMEM_IID;
		tx_path = 0;            /* (Android's feedback path is in the replay; it has no reader of ours) */
	}
	PE_parse_boot_argn("sound_tx", &tx_path, sizeof(tx_path));
	PE_parse_boot_argn("sound_pin_toggle", &pin_toggle, sizeof(pin_toggle));
	if (sample_bits != 32 || level != 3) {
		sample_bits = 16;       /* live sound (level 4) writes 16-bit periods of its own */
	}
	PE_parse_boot_argn("sound_below", &below, sizeof(below));
	if (below > HAKIOS_AUDIO_BELOW_MOST) {
		below = HAKIOS_AUDIO_BELOW_MOST;
	}
	PE_parse_boot_argn("sound_pause", &pause_ms, sizeof(pause_ms));
	PE_parse_boot_argn("sound_guard_as", &guard_as, sizeof(guard_as));
	PE_parse_boot_argn("sound_gain", &gain, sizeof(gain));
	if (gain > HAKIOS_GUARD_MAX_GAIN) {
		gain = HAKIOS_GUARD_MAX_GAIN;
	}
	hakios_guard_configure(true, gain);
	if (level >= 2 && level <= 3 && seconds > 3) {
		seconds = 3;            /* the test tone: three seconds at most */
	}
	running = true;
	if (kernel_thread_start(sound_thread, NULL, &thread) != KERN_SUCCESS) {
		running = false;
		say("sound: no thread\n");
		return;
	}
	thread_deallocate(thread);
}

void
hakios_sound_dsp_down(void)
{
	if (running) {
		take_down();
	}
}

void
hakios_sound_quiesce(void)
{
	hakios_speaker_quiesce();
}

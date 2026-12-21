/*
 * mona's vibration motor: a linear actuator on the PM8350B's own driver ("qcom,hv-haptics", revision 2: HAP520), over
 * SPMI. Included by hakios.haptic.c, whose service for iOS (haptic=5) it serves in place of redwood's AW86927.
 *
 * After Motorola's qcom-hv-haptics.c: haptics_hw_init() and the "constant effect" (DIRECT_PLAY: the amplitude in a
 * register, the drive at the motor's resonance, found by the chip itself). The numbers are the device tree's
 * (/soc/.../qcom,hv-haptics@f000): 2600 mV, a period of 4255 us, the brake ff 3f 1f. Its taps at 5000 mV out of the
 * pattern memory are not used: here a tap is three periods of the same drive.
 *
 * The motor's voltage comes from a boost converter (HBOOST, peripheral 0xf2), which this revision needs told to stay on
 * (SW_CTRL_HBST there): the PMIC's sequencer (PBS) does it, asked through a shared memory of the PMK8350 (SDAM 0x9d00,
 * the device tree's hap_cfg_sdam) as haptics_trigger_pbs() does. On after a play's start, off two seconds after the last.
 *
 * Written to: the two peripherals 0xf0 and 0xf1 of the PM8350B and three registers of that SDAM, and only when the
 * arbiter gives them to this system and the motor driver's revision is the one known here. HBOOST is only read.
 */
#define MH_CFG                  0x3f0           /* slave 3, HAP_CFG */
#define MH_PTN                  0x3f1           /* slave 3, HAP_PTN */
#define MH_SDAM                 0x09d           /* slave 0, hap_cfg_sdam */
#define MH_HBOOST               0x3f2           /* slave 3, HAP_HBST: read only */
#define MH_BOOST_OFF_US         2000000ull
#define MH_VMAX_MV              2600
#define MH_PERIOD_US            4255
#define MH_TAP_MS               13

static bool mona;
static bool mona_playing;
static uint64_t mona_failed;                    /* transfers that did not come through */
static struct { uint32_t id; vm_offset_t read, write; } mh[4] = { { MH_CFG, 0, 0 }, { MH_PTN, 0, 0 },
	{ MH_SDAM, 0, 0 }, { MH_HBOOST, 0, 0 } };
static bool mona_boosted;
static uint64_t mona_stopped_us, mona_started_us;       /* (started: 0 once the swing has been told) */
static unsigned mona_told;

static uint64_t now_us(void);
extern void hakios_spmi_lock(void);
extern void hakios_spmi_unlock(void);

static bool
mh_xfer(vm_offset_t base, bool read, uint8_t reg, uint8_t *byte, bool locked)
{
	uint32_t status = 0;

	if (base == 0) {
		return false;
	}
	if (locked) {
		hakios_spmi_lock();
	}
	if (!read) {
		*(volatile uint32_t *)(base + 0x10) = *byte;
	}
	*(volatile uint32_t *)base = (read ? 1u << 27 : 0) | (uint32_t)reg << 4;
	for (int t = 0; t < 1000 && !((status = *(volatile uint32_t *)(base + 0x08)) & 1); t++) {
		delay_for_interval(1, NSEC_PER_USEC);
	}
	if (read && (status & 0xf) == 1) {
		*byte = (uint8_t)*(volatile uint32_t *)(base + 0x18);
	}
	if (locked) {
		hakios_spmi_unlock();
	}
	if ((status & 0xf) != 1) {
		mona_failed++;
		return false;
	}
	return true;
}

static bool
mh_get(unsigned block, uint8_t reg, uint8_t *value)
{
	return mh_xfer(mh[block].read, true, reg, value, true);
}

static bool
mh_put(unsigned block, uint8_t reg, uint8_t value)
{
	return mh_xfer(mh[block].write, false, reg, &value, true);
}

static bool
mh_bits(unsigned block, uint8_t reg, uint8_t mask, uint8_t value)
{
	uint8_t now = 0, back = 0;

	if (!mh_get(block, reg, &now) || !mh_put(block, reg, (uint8_t)((now & ~mask) | value)) || !mh_get(block, reg, &back)) {
		return false;
	}
	if ((back & mask) != value) {
		say("haptic: mona: %#x of %#x: %#04x written, %#04x read back\n", reg, mh[block].id, value, back);
		return false;
	}
	return true;
}

static bool
mona_is_mona(void)
{
	DTEntry entry = NULL;
	const void *prop = NULL;
	unsigned int size = 0;

	return SecureDTLookupEntry(NULL, "/arm-io", &entry) == kSuccess && entry != NULL &&
	       SecureDTGetProperty(entry, "device_type", &prop, &size) == kSuccess && prop != NULL && size >= 5 &&
	       memcmp(prop, "mona", 5) == 0;
}

/* The channels of the two peripherals in the arbiter's table (SPMI arbiter v7), ours to write through. */
static bool
mona_find(void)
{
	vm_offset_t core = ml_io_map(0x0c400000, 0x3000), owners = ml_io_map(0x0c42d000, 0x4000);
	vm_offset_t observer = ml_io_map(0x0c440000, 0x10000);
	uint32_t channels = *(volatile uint32_t *)(core + 4) & 0x7ff;

	channels = channels > 1024 ? 1024 : channels;
	for (unsigned b = 0; b < 4; b++) {
		int found = -1;

		for (uint32_t i = 0; i < channels; i++) {
			if (((*(volatile uint32_t *)(core + 0x2000 + 4 * i) >> 8) & 0xfff) == mh[b].id &&
			    (b == 3 || (*(volatile uint32_t *)(owners + 4 * i) & 7) == 0)) {
				found = (int)i;
				break;
			}
		}
		if (found < 0) {
			say("haptic: mona: the peripheral %#x is not this system's to %s\n", mh[b].id, b == 3 ? "read" : "write");
			if (b >= 2) {
				continue;       /* (no boost on request, then) */
			}
			return false;
		}
		mh[b].read = observer + (vm_offset_t)found * 0x20;
		if (b != 3) {
			mh[b].write = ml_io_map(0x0c500000 + (vm_offset_t)found * 0x1000, 0x1000);
		}
	}
	return true;
}

/* haptics_boost_vreg_enable(), haptics_trigger_pbs() */
static void
mona_boost(bool on)
{
	uint8_t enabled = 0, follow = 0x80;

	if (mona_boosted == on || mh[2].write == 0) {
		return;
	}
	if (on && mh_get(3, 0x46, &enabled) && mh_get(3, 0x41, &follow) && (enabled & 0x80) && !(follow & 0x80)) {
		return;                         /* always on already ("open loop") */
	}
	if (mh_put(2, 0x42, on ? 1 : 2) /* HAP_VREG_ON_PBS, _OFF_ */ && mh_put(2, 0xe6, 1) && mh_put(2, 0xe5, 1)) {
		mona_boosted = on;
	}
}

/* haptics_wait_hboost_ready(): the converter in standby before it is asked for again; 20 ms at most */
static bool
mona_boost_ready(void)
{
	uint8_t enabled = 0, status = 0;

	if (mona_boosted || mh[3].read == 0) {
		return true;
	}
	for (int i = 0; i < 20; i++) {
		if (mh_get(3, 0x46, &enabled) && !(enabled & 0x80) && mh_get(3, 0x0b, &status) && !(status & 1)) {
			return true;
		}
		wait_ms(1);
	}
	return false;
}

/* What the chip says while it plays: the first plays only. */
static void
mona_tell(const char *what)
{
	uint8_t v[8] = { 0 };

	if (mona_told >= 16) {
		return;
	}
	mona_told++;
	(void)mh_get(0, 0x4c, &v[0]);
	(void)mh_get(0, 0x46, &v[1]);
	(void)mh_get(0, 0x0b, &v[2]);
	(void)mh_get(0, 0x0c, &v[3]);
	(void)mh_get(1, 0x26, &v[4]);
	(void)mh_get(3, 0x46, &v[5]);
	(void)mh_get(3, 0x0b, &v[6]);
	(void)mh_get(3, 0x41, &v[7]);
	say("haptic: mona: %s: play %#04x enable %#04x supply %#04x faults %#04x amplitude %#04x; boost %s: enable %#04x "
	    "status %#04x follow %#04x; %llu transfers failed\n", what, v[0], v[1], v[2], v[3], v[4],
	    mona_boosted ? "asked for" : "not asked for", v[5], v[6], v[7], mona_failed);
}

/*
 * haptics_open_loop_drive_config(): with the converter on already, its "ready" does not come again, and the driver would
 * wait for it: it is told so (VSET_CFG, FORCE_VREG_RDY), and the clock's calibration is started afresh.
 */
static bool
mona_supply_ready(void)
{
	return mh_bits(0, 0x68, 0x01, mona_boosted ? 0x01 : 0) &&
	       (!mona_boosted || (mh_bits(0, 0x72, 0x0c, 0) && mh_bits(0, 0x72, 0x0c, 0x04)));
}

/*
 * The period the chip has for the motor's swing (haptics_get_status_data()), raw. No proof that it moves: it reads much
 * the same when nothing plays.
 */
static void
mona_swing(void)
{
	static unsigned told;
	uint8_t v[3][2] = { { 0 } }, faults = 0;
	static const uint8_t which[3] = { 0, 3, 5 };    /* CAL_TLRA_CL_STS, LAST_GOOD_TLRA_CL_STS, HAP_DRV_STS */

	if (told++ >= 12) {
		return;
	}
	for (int i = 0; i < 3; i++) {
		(void)mh_put(0, 0x71, 0);
		(void)mh_put(0, 0x70, which[i]);
		(void)mh_get(0, 0x09, &v[i][0]);
		(void)mh_get(0, 0x0a, &v[i][1]);
	}
	(void)mh_get(0, 0x0c, &faults);
	say("haptic: mona: 200 ms in: the motor's swing: now %02x%02x, last good %02x%02x; driver %02x%02x; faults %#04x\n",
	    v[0][0], v[0][1], v[1][0], v[1][1], v[2][0], v[2][1], faults);
}

/* From the service's loop: the converter off again when nothing has played for a while. */
static void
mona_tick(uint64_t now)
{
	if (mona_playing && mona_started_us != 0 && now - mona_started_us > 200000) {
		mona_started_us = 0;
		mona_swing();
	}
	if (mona_boosted && !mona_playing && now - mona_stopped_us > MH_BOOST_OFF_US) {
		mona_boost(false);
	}
}

static bool
mona_stop(void)
{
	bool ok = mh_put(0, 0x4c, 0x09);        /* SPMI_PLAY: off, with the brake; source 1, DIRECT_PLAY */

	mona_playing = false;
	mona_stopped_us = now_us();
	return ok;
}

static bool
mona_gain(uint8_t gain)
{
	uint32_t amplitude = (uint32_t)gain * 255 / 0x80;

	return mh_put(1, 0x26, (uint8_t)(amplitude > 255 ? 255 : amplitude));   /* DIRECT_PLAY */
}

static bool
mona_start(bool forever, uint8_t gain)
{
	if (!mona_boost_ready()) {
		mona_tell("the boost converter is busy");
	}
	if (!mona_supply_ready()) {
		mona_tell("the supply's state cannot be set");
	}
	if (!mona_gain(gain) || !mh_put(0, 0x66, 0x07) /* the faults cleared */) {
		return false;
	}
	mona_playing = true;
	if (!mh_put(0, 0x4c, 0x89)) {           /* SPMI_PLAY: on, brake, DIRECT_PLAY (source 0 is the FIFO: empty, silence) */
		(void)mona_stop();
		return false;
	}
	mona_boost(true);
	mona_started_us = forever ? now_us() : 0;
	if (!forever) {
		wait_ms(MH_TAP_MS);
		mona_tell("a tap's end");
		return mona_stop();
	}
	wait_ms(10);
	mona_tell("a vibration, 10 ms in");
	return true;
}

static bool
mona_healthy(const char *when)
{
	uint8_t faults = 0;

	if (!mh_get(0, 0x0c, &faults)) {
		say("haptic: mona: %s: the faults cannot be read\n", when);
		return false;
	}
	if (faults & 0x04) {                    /* (the resonance not found, bit 1, is no danger) */
		say("haptic: mona: %s: SHORT CIRCUIT (%#04x)\n", when, faults);
		return false;
	}
	return true;
}

static bool
mona_setup(void)
{
	static const uint8_t brake[8] = { 0xff, 0x3f, 0x1f, 0, 0, 0, 0, 0 };
	/* (in the clock calibration's automatic mode the period counts in 1/1.024: haptics_adjust_lra_period()) */
	const uint32_t period = MH_PERIOD_US * 1024 / 1000 / 5;
	uint8_t cfg[2] = { 0, 0 }, ptn[2] = { 0, 0 }, enabled = 0, vmax = 0;

	if (!mona_find() || !mh_get(0, 0, &cfg[0]) || !mh_get(0, 1, &cfg[1]) || !mh_get(1, 0, &ptn[0]) ||
	    !mh_get(1, 1, &ptn[1]) || !mh_get(0, 0x46, &enabled) || !mh_get(0, 0x48, &vmax)) {
		say("haptic: mona: the PM8350B's haptics cannot be read\n");
		return false;
	}
	say("haptic: mona: the PM8350B's haptics: configuration %u.%u, pattern %u.%u; as found: enable %#04x, %u mV\n", cfg[1],
	    cfg[0], ptn[1], ptn[0], enabled, vmax * 50);
	if (cfg[1] != 2 || ptn[1] != 2) {
		say("haptic: mona: not the revision known here (2, 2): nothing is written\n");
		return false;
	}
	if (level < 3) {
		return true;
	}
	if (!mona_stop() || !mh_bits(0, 0x48, 0xff, MH_VMAX_MV / 50) || !mh_bits(0, 0x49, 0x13, 0x01) /* a sine */ ||
	    !mh_bits(0, 0x50, 0xcf, 0x41) /* brake mode 1, a sine */ || !mh_bits(0, 0x72, 0x0c, 0x04) /* clock calibration: automatic */ ||
	    !mh_bits(0, 0x5c, 0x0f, (uint8_t)(period >> 8)) || !mh_bits(0, 0x5d, 0xff, (uint8_t)period) ||
	    !mh_bits(0, 0x63, 0x80, 0x80) /* follow the resonance */) {
		return false;
	}
	for (uint8_t i = 0; i < 8; i++) {
		if (!mh_put(1, (uint8_t)(0x70 + i), brake[i])) {
			return false;
		}
	}
	wait_ms(1);
	if (!mh_bits(0, 0x46, 0x80, 0x80)) {
		return false;
	}
	say("haptic: mona: set up: %u mV, %u us, enabled\n", MH_VMAX_MV, MH_PERIOD_US);
	return mona_healthy("after the set-up");
}

/* haptic=4: half a second, and what the chip says meanwhile */
static void
mona_once(void)
{
	uint8_t faults = 0, supply = 0;

	if (mona_start(true, 0x80)) {
		wait_ms(250);
		mona_tell("a quarter of a second in");
		(void)mh_get(0, 0x0c, &faults);
		(void)mh_get(0, 0x0b, &supply);
		wait_ms(250);
	}
	say("haptic: mona: played half a second: %s, faults %#04x, supply %#04x, %llu transfers failed\n",
	    mona_stop() ? "stopped" : "NOT STOPPED", faults, supply, mona_failed);
}

/* On the way out, a panic's too: no lock (its holder may never run again). */
static void
mona_quiesce(void)
{
	uint8_t off = 0, arg = 2, one = 1;

	if (mona_boosted) {
		(void)mh_xfer(mh[2].write, false, 0x42, &arg, false);
		(void)mh_xfer(mh[2].write, false, 0xe6, &one, false);
		(void)mh_xfer(mh[2].write, false, 0xe5, &one, false);
	}
	if (mona_playing) {
		(void)mh_xfer(mh[0].write, false, 0x4c, &off, false);
		(void)mh_xfer(mh[0].write, false, 0x46, &off, false);
	}
}

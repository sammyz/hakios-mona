/*
 * Battery monitor for Xiaomi redwood (POCO X5 Pro).
 *
 * The phone selects PM7325B and qcom,battery-charger over PMIC GLINK/ADSP, not
 * the local PM7250B/QG layout.  The resident UEFI contains the matching
 * Qualcomm charger drivers.  xnuloader owns that firmware context on core 0,
 * polls it, and publishes a read-only cache; XNU only consumes that cache.
 * Charger limits and JEITA protection therefore remain firmware-owned.
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include <sys/hakios.input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern void hakios_spmi_lock(void);
extern void hakios_spmi_unlock(void);

#define LOADER_BATTERY_MAGIC            0x2154544142574452ULL
#define LOADER_BATTERY_VERSION          1
#define LOADER_BATTERY_VALID            (1u << 0)
#define LOADER_BATTERY_PRESENT          (1u << 1)
#define LOADER_BATTERY_CHARGER_PRESENT  (1u << 2)
#define LOADER_BATTERY_VOLTAGE_VALID    (1u << 3)
#define LOADER_BATTERY_CHARGING         (1u << 4)
#define LOADER_BATTERY_SOC_ESTIMATED    (1u << 5)
#define LOADER_PAGE_SIZE                0x4000UL

struct loader_battery {
	uint64_t magic;
	uint32_t version, size;
	volatile uint32_t sequence;
	uint32_t flags;
	int32_t soc_percent, voltage_mv, current_ma, temperature_c;
	uint32_t charger_action, polls, failures, reserved;
};

static volatile struct loader_battery *shared_battery;
static int battery_soc_percent = -1, battery_voltage_mv = -1, battery_current_ma;
static int battery_temperature_c = -273, battery_present, battery_charger_present;
static int battery_charging, battery_soc_estimated, battery_charger_action = -1;
static uint64_t battery_updates, battery_failures;

/* for others in the kernel (the flashlight's thermal guard): -273 while it is not known */
int
hakios_battery_temperature(void)
{
	return battery_temperature_c;
}

SYSCTL_NODE(_kern, OID_AUTO, hakios, CTLFLAG_RW | CTLFLAG_LOCKED, 0, "redwood phone bits");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_soc, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soc_percent, 0, "battery state of charge, 0..100 percent, or -1 if unknown");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_voltage_mv, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_voltage_mv, 0, "battery voltage in millivolts, or -1 if unknown");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_current_ma, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_current_ma, 0, "battery current reported by Qualcomm firmware, in milliamps");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_temperature_c, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_temperature_c, 0, "battery temperature reported by Qualcomm firmware, in Celsius");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_present, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_present, 0, "1 if Qualcomm firmware reports a battery");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_charger_present, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charger_present, 0, "1 if Qualcomm firmware reports an attached charger");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_charging, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charging, 0, "1 while an attached charger is charging a non-full battery");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_soc_estimated, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_soc_estimated, 0, "1 only when SOC had to be estimated from voltage");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_charger_action, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_charger_action, 0, "last Qualcomm charger action, for diagnostics");

static bool
battery_snapshot(struct loader_battery *out)
{
	uint32_t before, after;

	for (unsigned retry = 0; retry < 4; retry++) {
		before = shared_battery->sequence;
		if (before & 1) continue;
		__asm__ volatile ("dmb ishld" ::: "memory");
		memcpy(out, (const void *)(uintptr_t)shared_battery, sizeof(*out));
		__asm__ volatile ("dmb ishld" ::: "memory");
		after = shared_battery->sequence;
		if (before == after && !(after & 1)) return true;
	}
	return false;
}

static void
battery_poll(void)
{
	struct loader_battery sample;

	if (!battery_snapshot(&sample) || sample.magic != LOADER_BATTERY_MAGIC ||
	    sample.version != LOADER_BATTERY_VERSION || sample.size < sizeof(sample) ||
	    !(sample.flags & LOADER_BATTERY_VALID) || sample.soc_percent < 0 || sample.soc_percent > 100) {
		battery_failures++;
		return;
	}
	battery_soc_percent = sample.soc_percent;
	battery_voltage_mv = (sample.flags & LOADER_BATTERY_VOLTAGE_VALID) ? sample.voltage_mv : -1;
	battery_current_ma = sample.current_ma;
	battery_temperature_c = sample.temperature_c;
	battery_present = (sample.flags & LOADER_BATTERY_PRESENT) != 0;
	battery_charger_present = (sample.flags & LOADER_BATTERY_CHARGER_PRESENT) != 0;
	battery_charging = (sample.flags & LOADER_BATTERY_CHARGING) != 0;
	battery_soc_estimated = (sample.flags & LOADER_BATTERY_SOC_ESTIMATED) != 0;
	battery_charger_action = (int)sample.charger_action;
	battery_updates++;
}

/*
 * What the audio DSP's battery manager says (bsd/dev/hakios.adsp.c, with adsp=1 unless battmgr=0):
 * the values that Android shows, from where Android takes them. They are kept here for the sysctls
 * and passed on to the power source that iOS reads (iokit/Kernel/hakios.battery.cpp).
 */
static int battery_full_uah, battery_design_uah, battery_cycles, battery_source_dsp;

SYSCTL_INT(_kern_hakios, OID_AUTO, battery_full_uah, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_full_uah, 0, "the battery's full charge as the fuel gauge has learnt it, in uAh (0 if unknown)");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_design_uah, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_design_uah, 0, "the battery's charge as designed, in uAh (0 if unknown)");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_cycles, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_cycles, 0, "the battery's charge cycles (0 if unknown)");
SYSCTL_INT(_kern_hakios, OID_AUTO, battery_from_dsp, CTLFLAG_RD | CTLFLAG_LOCKED,
    &battery_source_dsp, 0, "1 when the values come from the audio DSP's battery manager");

extern void HakiosBatteryReport(const void *state, unsigned size);     /* iokit/Kernel/hakios.battery.cpp */

void
hakios_battery_report(const struct hakios_battery_state *b)
{
	int percent = (b->percent_hundredths + 50) / 100;

	battery_soc_percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
	battery_voltage_mv = b->voltage_uv / 1000;
	battery_current_ma = b->current_ua / 1000;
	battery_temperature_c = (b->temperature_hundredths + 50) / 100;
	battery_present = b->present != 0;
	battery_charger_present = b->external != 0;
	battery_charging = b->status == 1;      /* POWER_SUPPLY_STATUS_CHARGING */
	battery_soc_estimated = 0;
	battery_charger_action = b->status;
	if (b->full_uah > 0) {
		battery_full_uah = b->full_uah;
	}
	if (b->design_uah > 0) {
		battery_design_uah = b->design_uah;
	}
	if (b->cycles > 0) {
		battery_cycles = b->cycles;
	}
	battery_source_dsp = 1;
	battery_updates++;
	HakiosBatteryReport(b, sizeof(*b));
}

static void
battery_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (unsigned tick = 0;; tick++) {
		battery_poll();
		if (tick % 12 == 0) {
			printf("battery: SOC=%d%%%s, V=%d mV, I=%d mA, T=%d C, battery=%d charger=%d charging=%d "
			    "action=%d (%llu reads, %llu failed)\n", battery_soc_percent,
			    battery_soc_estimated ? " (voltage estimate)" : "", battery_voltage_mv,
			    battery_current_ma, battery_temperature_c, battery_present, battery_charger_present,
			    battery_charging, battery_charger_action, battery_updates, battery_failures);
		}
		delay_for_interval(5000, NSEC_PER_MSEC);
	}
}

static bool
is_mona_platform(void)
{
	DTEntry entry = NULL;
	const void *prop = NULL;
	unsigned int size = 0;

	if (SecureDTLookupEntry(NULL, "/arm-io", &entry) != kSuccess || entry == NULL) {
		return false;
	}
	if (SecureDTGetProperty(entry, "device_type", &prop, &size) != kSuccess || prop == NULL || size < 5) {
		return false;
	}
	return strncmp((const char *)prop, "mona", 4) == 0 && ((const char *)prop)[4] == '\0';
}

/* ---- Mona (SM6475 / parrot): SPMI v7 PMK8350 ADC7 direct battery monitor ------------------------- */

#define MONA_SPMI_CORE_PHYS     0x0c400000UL
#define MONA_SPMI_CNFG_PHYS     0x0c42d000UL
#define MONA_SPMI_OBSRVR_PHYS   0x0c440000UL
#define MONA_SPMI_CHNLS_PHYS    0x0c500000UL
#define MONA_VADC_PPID          0x031u          /* pmk8350@0/vadc@3100 */
#define MONA_ADC7_FULL_SCALE    0x70e4LL
#define MONA_ADC7_VREF_MV       1875LL

static vm_offset_t mona_vadc_obs;
static vm_offset_t mona_vadc_rw;

static bool
mona_spmi_xfer(vm_offset_t base, uint32_t opc, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	uint32_t status = 0;

	hakios_spmi_lock();
	if (opc == 0 && count > 0) {
		uint32_t w = 0;
		for (uint32_t i = 0; i < count && i < 4; i++) {
			w |= (uint32_t)bytes[i] << (8 * i);
		}
		*(volatile uint32_t *)(base + 0x10) = w;
	}
	*(volatile uint32_t *)(base + 0x00) = (opc << 27) | ((uint32_t)reg << 4) | (count - 1);
	for (int t = 0; t < 2000; t++) {
		status = *(volatile uint32_t *)(base + 0x08);
		if (status & 1u) {
			break;
		}
		delay_for_interval(1, NSEC_PER_USEC);
	}
	if ((status & 0x0f) == 1u && opc == 1 && count > 0) {
		uint32_t r = *(volatile uint32_t *)(base + 0x18);
		for (uint32_t i = 0; i < count && i < 4; i++) {
			bytes[i] = (uint8_t)(r >> (8 * i));
		}
	}
	hakios_spmi_unlock();
	return (status & 0x0f) == 1u;
}

static bool
mona_adc7_read_mv(uint8_t sid, uint8_t ch, uint32_t prescale_den, uint32_t prescale_num, int32_t *out_mv)
{
	uint8_t buf[4] = { 0 };
	uint8_t val = 0, st = 0, data[2] = { 0 };

	if (mona_vadc_obs == 0 || mona_vadc_rw == 0) {
		return false;
	}
	if (!mona_spmi_xfer(mona_vadc_obs, 1, 0x40, &val, 1)) {
		return false;
	}
	val = (uint8_t)((val & ~0x0f) | (sid & 0x0f));
	if (!mona_spmi_xfer(mona_vadc_rw, 0, 0x40, &val, 1)) {
		return false;
	}
	if (!mona_spmi_xfer(mona_vadc_obs, 1, 0x42, buf, 4)) {
		return false;
	}
	buf[0] &= ~0x70; /* cal_val=0, cal_method=0 */
	buf[1] &= ~0x07; /* 1 sample */
	buf[2] = ch;
	buf[3] &= ~0x0f; /* 0 settle delay */
	if (!mona_spmi_xfer(mona_vadc_rw, 0, 0x42, buf, 4)) {
		return false;
	}
	val = 0x80;
	if (!mona_spmi_xfer(mona_vadc_rw, 0, 0x46, &val, 1)) {
		return false;
	}
	if (!mona_spmi_xfer(mona_vadc_rw, 0, 0x47, &val, 1)) {
		return false;
	}
	for (int t = 0; t < 100; t++) {
		delay_for_interval(1, NSEC_PER_MSEC);
		if (!mona_spmi_xfer(mona_vadc_obs, 1, 0x08, &st, 1)) {
			return false;
		}
		if (st & 0x80) {
			return false;
		}
		if (st & 0x01) {
			break;
		}
	}
	if (!(st & 0x01) || !mona_spmi_xfer(mona_vadc_obs, 1, 0x50, data, 2)) {
		return false;
	}
	uint16_t code = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
	if (code >= 0x8000u) {
		*out_mv = 0;
		return true;
	}
	*out_mv = (int32_t)(((int64_t)code * MONA_ADC7_VREF_MV * (int64_t)prescale_den) /
	    (MONA_ADC7_FULL_SCALE * (int64_t)prescale_num));
	return true;
}

static int32_t
ocv_to_percent_hundredths(int32_t mv)
{
	static const struct { int32_t mv; int32_t pct; } tbl[] = {
		{ 3400,     0 }, { 3600,   500 }, { 3680,  1500 }, { 3740,  2500 },
		{ 3790,  4000 }, { 3850,  5500 }, { 3950,  7200 }, { 4080,  8600 },
		{ 4200,  9600 }, { 4320, 10000 },
	};
	if (mv <= tbl[0].mv) return 0;
	for (unsigned i = 1; i < sizeof(tbl) / sizeof(tbl[0]); i++) {
		if (mv <= tbl[i].mv) {
			int32_t dm = tbl[i].mv - tbl[i - 1].mv;
			int32_t dp = tbl[i].pct - tbl[i - 1].pct;
			return tbl[i - 1].pct + ((mv - tbl[i - 1].mv) * dp) / dm;
		}
	}
	return 10000;
}

static void
mona_battery_poll(void)
{
	int32_t vbat_mv = 0, usb_mv = 0;

	if (!mona_adc7_read_mv(3, 0x8f, 3, 1, &vbat_mv) || vbat_mv < 2500 || vbat_mv > 5000) {
		battery_failures++;
		return;
	}
	if (!mona_adc7_read_mv(3, 0x11, 16, 1, &usb_mv)) {
		usb_mv = 0;
	}
	int32_t pct = ocv_to_percent_hundredths(vbat_mv);
	bool ext = (usb_mv >= 4000);
	struct hakios_battery_state b = {
		.size = sizeof(b),
		.percent_hundredths = pct,
		.voltage_uv = vbat_mv * 1000,
		.current_ua = 0,
		.temperature_hundredths = 2500,
		.present = 1,
		.external = ext ? 1 : 0,
		.status = ext ? (pct >= 10000 ? 4 : 1) : 2,
		.charge_uah = (5000000LL * pct) / 10000,
		.full_uah = 5000000,
		.design_uah = 5000000,
		.usb_type = ext ? 1 : 0,
		.usb_voltage_uv = usb_mv * 1000,
	};
	hakios_battery_report(&b);
}

static void
mona_battery_thread(__unused void *parameter, __unused wait_result_t result)
{
	for (unsigned tick = 0;; tick++) {
		mona_battery_poll();
		if (tick % 12 == 0) {
			printf("battery(mona): SOC=%d%%, V=%d mV, charger=%d (%llu reads, %llu failed)\n",
			    battery_soc_percent, battery_voltage_mv, battery_charger_present,
			    battery_updates, battery_failures);
		}
		delay_for_interval(5000, NSEC_PER_MSEC);
	}
}

static void
mona_battery_init(void)
{
	vm_offset_t core = ml_io_map(MONA_SPMI_CORE_PHYS, 0x3000UL);
	vm_offset_t cnfg = ml_io_map(MONA_SPMI_CNFG_PHYS, 0x4000UL);
	vm_offset_t obs = ml_io_map(MONA_SPMI_OBSRVR_PHYS, 0x10000UL);
	uint32_t nch = *(volatile uint32_t *)(core + 0x004) & 0x7ff;
	int apid = -1;
	thread_t thread;

	if (nch > 1024) {
		nch = 1024;
	}
	for (uint32_t i = 0; i < nch; i++) {
		uint32_t map = *(volatile uint32_t *)(core + 0x2000 + 4 * i);
		if (((map >> 8) & 0xfff) == MONA_VADC_PPID) {
			uint32_t owner = *(volatile uint32_t *)(cnfg + 4 * i) & 7;
			if (apid < 0 || owner == 0) {
				apid = (int)i;
			}
			if (owner == 0) {
				break;
			}
		}
	}
	if (apid < 0) {
		printf("battery(mona): PMK8350 VADC (0x%03x) not found in SPMI table\n", MONA_VADC_PPID);
		return;
	}
	mona_vadc_obs = obs + (vm_offset_t)apid * 0x20UL;
	mona_vadc_rw = ml_io_map(MONA_SPMI_CHNLS_PHYS + (vm_offset_t)apid * 0x1000UL, 0x1000UL);
	printf("battery(mona): PMK8350 VADC apid=%d owner=%u\n", apid,
	    *(volatile uint32_t *)(cnfg + 4 * (uint32_t)apid) & 7);
	mona_battery_poll();
	if (kernel_thread_start(mona_battery_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

void
hakios_battery_init(void)
{
	uint32_t enabled = 0;
	uint64_t shared_pa = 0;
	vm_offset_t page;
	thread_t thread;

	if (is_mona_platform()) {
		if ((PE_parse_boot_argn("mona_battery", &enabled, sizeof(enabled)) && enabled) ||
		    (PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) && enabled)) {
			mona_battery_init();
		}
		return;
	}
	if (!PE_parse_boot_argn("battery", &enabled, sizeof(enabled)) || !enabled) return;
	if (!PE_parse_boot_argn("battery_shared_pa", &shared_pa, sizeof(shared_pa)) || shared_pa == 0) {
		printf("battery: xnuloader did not provide battery_shared_pa\n");
		return;
	}
	page = ml_io_map((vm_offset_t)(shared_pa & ~(LOADER_PAGE_SIZE - 1)), LOADER_PAGE_SIZE);
	shared_battery = (volatile struct loader_battery *)(page + (shared_pa & (LOADER_PAGE_SIZE - 1)));
	if (shared_battery->magic != LOADER_BATTERY_MAGIC || shared_battery->version != LOADER_BATTERY_VERSION ||
	    shared_battery->size < sizeof(struct loader_battery)) {
		printf("battery: bad xnuloader cache at %#llx (magic %#llx version %u size %u)\n", shared_pa,
		    shared_battery->magic, shared_battery->version, shared_battery->size);
		return;
	}
	printf("battery: Qualcomm UEFI cache at pa %#llx; polling every 5 seconds\n", shared_pa);
	if (kernel_thread_start(battery_thread, NULL, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

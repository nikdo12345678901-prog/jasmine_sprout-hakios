/*
 * Hardware buttons (Power, Volume Down, Volume Up) and PM660 battery/charging monitor
 * for Xiaomi Mi A2 (jasmine-sprout, Qualcomm SDM660, PM660 + PM660L).
 *
 * 100% READ-ONLY on all PMIC peripherals: never writes any PMIC register. The only write
 * performed is the SPMI PMIC Arbiter observer READ command word.
 *
 * Hardware layout from devices/jasmine-sprout/prebuilt/device-tree.dtb:
 *   SPMI PMIC Arbiter (qcom,spmi-pmic-arb @ 0x0800f000, EE 0):
 *     core   = 0x0800f000 (0x1000)   APID->PPID table @ +0x800 (v2/v3) or +0x900 (v5)
 *     cnfg   = 0x0800a000 (0x3000)
 *     obsrvr = 0x09400000 (0x1000000) v2/v3 offset = 0x1000 * ee + 0x8000 * apid
 *   Buttons:
 *     Power (KPDPWR_N)   : PM660 slave 0, pon@800 (0x008), REG_RT_STATUS (0x10) BIT(0)
 *     Vol Down (RESIN_N) : PM660 slave 0, pon@800 (0x008), REG_RT_STATUS (0x10) BIT(1)
 *     Vol Up (GPIO7)     : PM660L slave 2, gpio@c000 pin 7 (0x2c6), REG_RT_STATUS (0x10) !BIT(0)
 *   Battery & Charging (fed to HakiosBattery / IOPMPowerSource via hakios_battery_report):
 *     PM660 Fuel Gauge   : slave 0, 0x040 reg 0x09 (BATT_SOC); 0x041 reg 0xa0..0xa3 (VBATT/IBATT)
 *     PM660 SMB2 Charger : slave 0, 0x010 reg 0x06 (CHGR_STATUS_1); 0x013 reg 0x10 BIT(4) (USBIN_PLUGIN)
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/hakios.audio.h>
#include <sys/hakios.input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);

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

/* ---- SDM660 SPMI PMIC Arbiter ---- */
#define ARB_CORE_PHYS           0x0800f000UL
#define ARB_CORE_SIZE           0x1000UL
#define ARB_CNFG_PHYS           0x0800a000UL
#define ARB_CNFG_SIZE           0x3000UL
#define ARB_CHNLS_PHYS          0x08400000UL
#define ARB_OBSERVER_PHYS       0x09400000UL
#define ARB_SYSTEM              0u

#define ARB_VERSION             0x000u
#define ARB_VERSION_5           0x50000000u
#define ARB_FEATURES            0x004u
#define ARB_MAX_CHANNELS        512u
#define ARB_OWNER(n)            (0x700u + 4u * (n))

#define OBSERVER_COMMAND        0x00u
#define OBSERVER_STATUS         0x08u
#define CHANNEL_WDATA0          0x10u
#define CHANNEL_WDATA1          0x14u
#define OBSERVER_DATA0          0x18u
#define OBSERVER_DATA1          0x1cu
#define STATUS_DONE             0x1u
#define STATUS_FAILURE          0x2u
#define STATUS_DENIED           0x4u
#define STATUS_DROPPED          0x8u
#define COMMAND_WRITE           (0u << 27)
#define COMMAND_READ            (1u << 27)
#define READ_TIMEOUT_US         2000u

/* PM660L WLED4 backlight (0x3d8 ctrl, 0x3d9 sink) */
#define WLED_CTL_MOD_EN         0x46u   /* BIT(7) = module enable */
#define WLED_SNK_CURR_SINK      0x46u   /* [7:4] string enables (0x30 = strings 0,1) */
#define WLED_SNK_SYNC           0x47u   /* [1:0] sync latch for strings 0,1 */
#define WLED_SNK_BRIGHT(n)      (0x57u + (n) * 0x10u) /* 12-bit LE brightness */
#define WLED_MAX_BRIGHTNESS     4095
#define WLED_MIN_BRIGHTNESS     17      /* 0.4% hardware minimum */

/* PM660 Haptics LRA (0x1c0, qcom,pmi8998-haptics) */
#define HAP_EN_CTL_REG          0x46u   /* BIT(7) = HAP_EN */
#define HAP_ACT_TYPE_REG        0x4cu   /* 0 = LRA, 1 = ERM */
#define HAP_WAV_SHAPE_REG       0x4du   /* 1 = sine, 0 = square */
#define HAP_PLAY_MODE_REG       0x4eu   /* [5:4] 0 = DIRECT */
#define HAP_VMAX_CFG_REG        0x51u   /* [5:1] VMAX in 116 mV steps */
#define HAP_ILIM_CFG_REG        0x52u   /* 0 = 400 mA */
#define HAP_RATE_CFG1_REG       0x54u   /* wave_play_rate_us / 5 LSB (0x35 = 150 Hz) */
#define HAP_RATE_CFG2_REG       0x55u   /* wave_play_rate_us / 5 MSB (0x05) */
#define HAP_BRAKE_REG           0x5cu   /* brake pattern (0x0f) */
#define HAP_PLAY_REG            0x70u   /* BIT(7) = PLAY */
#define HAP_SILENT_BELOW        512u
#define HAP_MAX_PULSE_US        250000ULL
#define HAP_ACTIVE_GAP_US       45000ULL

/* Common PMIC peripheral registers */
#define REG_TYPE                0x04u
#define REG_SUBTYPE             0x05u
#define REG_RT_STATUS           0x10u

/* PM660 PON (qcom,pm8998-pon / pm8941-pwrkey) */
#define PON_TYPE                0x01u
#define PON_KPDPWR              0x01u   /* BIT(0) */
#define PON_RESIN               0x02u   /* BIT(1) */

/* PM660L GPIO (qcom,pm660l-gpio) */
#define GPIO_TYPE               0x10u
#define GPIO_LEVEL              0x01u
#define GPIO_REG_MODE           0x40u
#define GPIO_REG_PULL           0x42u
#define GPIO_REG_ENABLE         0x46u

/* PM660 Fuel Gauge (qcom,pmi8998-fg) & SMB2 Charger (qcom,pm660-charger) */
#define FG_BATT_SOC_REG         0x09u   /* on peripheral 0x040: 0..255 -> 0..100% */
#define FG_BATT_INFO_VBATT_LSB  0xa0u   /* on peripheral 0x041: 4 bytes VBATT(16) + IBATT(16) */
#define CHGR_STATUS_1_REG       0x06u   /* on peripheral 0x010: [2:0] charge state */
#define USBIN_PLUGIN_BIT        0x10u   /* on peripheral 0x013 REG_RT_STATUS: BIT(4) */

#define POLL_MS                 16u
#define BATT_TICKS              (5000u / POLL_MS)
#define MINUTE_TICKS            (60000u / POLL_MS)

struct spmi_periph {
	const char *name;
	uint16_t    id;         /* (slave << 8) | periph */
	uint16_t    channel;
	bool        found;
	bool        writable;
	vm_offset_t obs;
	vm_offset_t chnl;
};

static vm_offset_t arb_core, arb_cnfg;
static bool arb_is_v5;

static struct spmi_periph p_pon     = { .name = "PM660 PON",       .id = 0x008 };
static struct spmi_periph p_volup   = { .name = "PM660L GPIO7",    .id = 0x2c6 };
static struct spmi_periph p_fg_soc  = { .name = "PM660 FG_SOC",    .id = 0x040 };
static struct spmi_periph p_fg_info = { .name = "PM660 FG_INFO",   .id = 0x041 };
static struct spmi_periph p_chgr    = { .name = "PM660 SMB2_CHGR", .id = 0x010 };
static struct spmi_periph p_usbin   = { .name = "PM660 SMB2_USB",  .id = 0x013 };
static struct spmi_periph p_wled_c  = { .name = "PM660L WLED_CTL", .id = 0x3d8 };
static struct spmi_periph p_wled_s  = { .name = "PM660L WLED_SNK", .id = 0x3d9 };
static struct spmi_periph p_haptic  = { .name = "PM660 HAPTICS",   .id = 0x1c0 };

static struct {
	uint64_t reads, failed, total_ns, longest_ns;
} bus;

static const char *
spmi_read(const struct spmi_periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	uint64_t start = mach_absolute_time(), now, interval, taken;
	uint32_t status, data[2];
	const char *problem = NULL;

	if (!p->found || !p->obs || count == 0 || count > 8) {
		return "peripheral not mapped";
	}
	nanoseconds_to_absolutetime(READ_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	hakios_spmi_lock();
	wr(p->obs + OBSERVER_COMMAND, COMMAND_READ | ((uint32_t)reg << 4) | (count - 1u));
	do {
		status = rd(p->obs + OBSERVER_STATUS);
		now = mach_absolute_time();
	} while (!(status & STATUS_DONE) && now - start < interval);
	data[0] = rd(p->obs + OBSERVER_DATA0);
	data[1] = count > 4 ? rd(p->obs + OBSERVER_DATA1) : 0;
	hakios_spmi_unlock();

	if (!(status & STATUS_DONE)) {
		problem = "timeout";
	} else if (status & STATUS_DENIED) {
		problem = "denied";
	} else if (status & STATUS_FAILURE) {
		problem = "failure";
	} else if (status & STATUS_DROPPED) {
		problem = "dropped";
	} else {
		for (uint32_t i = 0; i < count; i++) {
			bytes[i] = (uint8_t)(data[i / 4] >> (8u * (i % 4)));
		}
	}
	absolutetime_to_nanoseconds(now - start, &taken);
	bus.reads++;
	bus.total_ns += taken;
	if (taken > bus.longest_ns) {
		bus.longest_ns = taken;
	}
	if (problem != NULL) {
		bus.failed++;
	}
	return problem;
}

static volatile bool pmic_leaving;

static const char *
spmi_write(const struct spmi_periph *p, uint8_t reg, const uint8_t *bytes, uint32_t count)
{
	uint64_t start = mach_absolute_time(), now, interval;
	uint32_t status, w0 = 0, w1 = 0;
	const char *problem = NULL;

	if (!p->found || !p->writable || !p->chnl || count == 0 || count > 8) {
		return "peripheral not writable";
	}
	for (uint32_t i = 0; i < count; i++) {
		if (i < 4) {
			w0 |= (uint32_t)bytes[i] << (8u * i);
		} else {
			w1 |= (uint32_t)bytes[i] << (8u * (i - 4));
		}
	}
	nanoseconds_to_absolutetime(READ_TIMEOUT_US * (uint64_t)NSEC_PER_USEC, &interval);
	for (int tries = 0; tries < 3; tries++) {
		if (!pmic_leaving) {
			hakios_spmi_lock();
		}
		wr(p->chnl + CHANNEL_WDATA0, w0);
		if (count > 4) {
			wr(p->chnl + CHANNEL_WDATA1, w1);
		}
		wr(p->chnl + OBSERVER_COMMAND, COMMAND_WRITE | ((uint32_t)reg << 4) | (count - 1u));
		start = mach_absolute_time();
		do {
			status = rd(p->chnl + OBSERVER_STATUS);
			now = mach_absolute_time();
		} while (!(status & STATUS_DONE) && now - start < interval);
		if (!pmic_leaving) {
			hakios_spmi_unlock();
		}
		if (!(status & STATUS_DONE)) {
			problem = "timeout";
		} else if (status & STATUS_DENIED) {
			problem = "denied";
		} else if (status & STATUS_FAILURE) {
			problem = "failure";
		} else if (status & STATUS_DROPPED) {
			problem = "dropped";
			continue;
		} else {
			problem = NULL;
		}
		break;
	}
	return problem;
}

static inline const char *
spmi_write_u8(const struct spmi_periph *p, uint8_t reg, uint8_t val)
{
	return spmi_write(p, reg, &val, 1);
}

static void
spmi_map_write(struct spmi_periph *p)
{
	if (!p->found || p->chnl) {
		return;
	}
	uint32_t owner = arb_cnfg ? (rd(arb_cnfg + ARB_OWNER(p->channel)) & 7u) : 0u;
	if (owner != ARB_SYSTEM) {
		hakios_tl("sdm660_pmic: %s ch %u owned by EE %u (read-only)\n", p->name, p->channel, owner);
		return;
	}
	vm_offset_t phys = ARB_CHNLS_PHYS + 0x1000UL * ARB_SYSTEM + 0x8000UL * p->channel;
	p->chnl = ml_io_map(phys, 0x1000UL);
	if (p->chnl) {
		p->writable = true;
	}
}

static void
find_channel(struct spmi_periph *p, uint32_t channels)
{
	uint32_t map_base = arb_is_v5 ? 0x900u : 0x800u;

	for (uint32_t n = 0; n < channels; n++) {
		uint32_t map = rd(arb_core + map_base + 4u * n);
		if (map == 0 || ((map >> 8) & 0xfffu) != p->id) {
			continue;
		}
		uint32_t owner = arb_cnfg ? (rd(arb_cnfg + ARB_OWNER(n)) & 7u) : 0u;
		if (!p->found || owner == ARB_SYSTEM) {
			p->found = true;
			p->channel = (uint16_t)n;
		}
	}
	if (p->found) {
		vm_offset_t phys;
		if (arb_is_v5) {
			vm_offset_t off = 0x10000UL * ARB_SYSTEM + 0x80UL * p->channel;
			vm_offset_t page = off & ~0xfffUL;
			vm_offset_t mapped = ml_io_map(ARB_OBSERVER_PHYS + page, 0x1000UL);
			p->obs = mapped ? (mapped + (off & 0xfffUL)) : 0;
			phys = ARB_OBSERVER_PHYS + off;
		} else {
			phys = ARB_OBSERVER_PHYS + 0x1000UL * ARB_SYSTEM + 0x8000UL * p->channel;
			p->obs = ml_io_map(phys, 0x1000UL);
		}
		hakios_tl("sdm660_pmic: %s (id=%#05x) -> ch %u (obs=%#lx)\n",
		    p->name, p->id, p->channel, (unsigned long)phys);
	} else {
		hakios_tl("sdm660_pmic: %s (id=%#05x) NOT FOUND\n", p->name, p->id);
	}
}

struct sdm660_btn {
	const char *name;
	uint32_t    record;
	bool        usable;
	bool        live;
	bool        last;
	bool        down;
	uint64_t    since;
	uint32_t    presses;
};

static struct sdm660_btn btn_power = { .name = "power",       .record = HAKIOS_BUTTON_LOCK };
static struct sdm660_btn btn_vup   = { .name = "volume up",   .record = HAKIOS_BUTTON_VOLUME_UP };
static struct sdm660_btn btn_vdown = { .name = "volume down", .record = HAKIOS_BUTTON_VOLUME_DOWN };

static void
button_look(struct sdm660_btn *b, bool pressed)
{
	uint64_t now = mach_absolute_time(), held = 0;
	bool steady = (pressed == b->last);

	b->last = pressed;
	if (!b->usable || !steady) {
		return;
	}
	if (!b->live) {
		if (!pressed) {
			b->live = true;
			hakios_tl("sdm660_pmic: button %s released -> active\n", b->name);
		}
		return;
	}
	if (pressed == b->down) {
		return;
	}
	b->down = pressed;
	if (pressed) {
		b->since = now;
		b->presses++;
		hakios_tl("sdm660_pmic: button %s PRESSED\n", b->name);
	} else {
		absolutetime_to_nanoseconds(now - b->since, &held);
		hakios_tl("sdm660_pmic: button %s released (%llu ms)\n", b->name, held / NSEC_PER_MSEC);
	}
	hakios_touch_post(pressed ? HAKIOS_BUTTON_DOWN : HAKIOS_BUTTON_UP, b->record, 0, 0);
}

static void
poll_buttons(void)
{
	static unsigned err_count;
	uint8_t st = 0;
	const char *err;

	if (btn_power.usable || btn_vdown.usable) {
		err = spmi_read(&p_pon, REG_RT_STATUS, &st, 1);
		if (err == NULL) {
			button_look(&btn_power, (st & PON_KPDPWR) != 0);
			button_look(&btn_vdown, (st & PON_RESIN) != 0);
		} else if (err_count < 8) {
			err_count++;
			hakios_tl("sdm660_pmic: PON read error: %s\n", err);
		}
	}
	if (btn_vup.usable) {
		err = spmi_read(&p_volup, REG_RT_STATUS, &st, 1);
		if (err == NULL) {
			button_look(&btn_vup, (st & GPIO_LEVEL) == 0);
		} else if (err_count < 8) {
			err_count++;
			hakios_tl("sdm660_pmic: GPIO7 read error: %s\n", err);
		}
	}
}

static void
poll_battery(bool verbose)
{
	uint8_t soc_raw = 0, vi[4] = { 0 }, chgr_st1 = 0, usbin_rt = 0;
	bool have_soc = false, have_vi = false, have_chgr = false, have_usb = false;

	if (p_fg_soc.found && spmi_read(&p_fg_soc, FG_BATT_SOC_REG, &soc_raw, 1) == NULL) {
		have_soc = true;
	}
	if (p_fg_info.found && spmi_read(&p_fg_info, FG_BATT_INFO_VBATT_LSB, vi, 4) == NULL) {
		have_vi = true;
	}
	if (p_chgr.found && spmi_read(&p_chgr, CHGR_STATUS_1_REG, &chgr_st1, 1) == NULL) {
		have_chgr = true;
	}
	if (p_usbin.found && spmi_read(&p_usbin, REG_RT_STATUS, &usbin_rt, 1) == NULL) {
		have_usb = true;
	}
	if (!have_soc) {
		return;
	}

	int32_t pct_h = ((int32_t)soc_raw * 10000 + 127) / 255;
	if (pct_h > 10000) {
		pct_h = 10000;
	}
	int32_t voltage_uv = 3850000;
	int32_t current_ua = 0;
	if (have_vi) {
		uint16_t raw_v = (uint16_t)vi[0] | ((uint16_t)vi[1] << 8);
		int16_t  raw_i = (int16_t)((uint16_t)vi[2] | ((uint16_t)vi[3] << 8));
		int32_t v = (int32_t)(((uint64_t)raw_v * 122070ULL) / 1000ULL);
		if (v >= 2500000 && v <= 5000000) {
			voltage_uv = v;
		}
		/* PMI8998 FG reports positive current on discharge, negative on charge; invert for HakiOS */
		current_ua = -(int32_t)(((int64_t)raw_i * 488281LL) / 1000LL);
	}

	int32_t external = (have_usb && (usbin_rt & USBIN_PLUGIN_BIT)) ? 1 : 0;
	int32_t status = 2; /* DISCHARGING */
	if (have_chgr) {
		uint8_t phase = chgr_st1 & 0x7u;
		if (phase <= 3u) {
			status = 1; /* CHARGING (trickle/pre/fast/taper) */
			external = 1;
		} else if (phase == 4u) {
			status = 4; /* FULL (terminate) */
		} else if (external) {
			status = 3; /* NOT_CHARGING */
		}
	} else if (external) {
		status = (pct_h >= 9950) ? 4 : 1;
	}

	struct hakios_battery_state b;
	bzero(&b, sizeof(b));
	b.size = sizeof(b);
	b.percent_hundredths = pct_h;
	b.voltage_uv = voltage_uv;
	b.current_ua = current_ua;
	b.temperature_hundredths = 2500; /* 25.0 C nominal until ADC temp wired */
	b.present = 1;
	b.external = external;
	b.status = status;
	b.design_uah = 3010000; /* Xiaomi Mi A2 BN36 3010 mAh */
	b.full_uah = 3010000;
	b.charge_uah = (int32_t)(((int64_t)b.full_uah * pct_h) / 10000LL);
	if (external) {
		b.usb_type = 1; /* SDP / USB host */
		b.usb_voltage_uv = 5000000;
		b.usb_current_ua = 500000;
	}
	hakios_battery_report(&b);

	if (verbose) {
		hakios_tl("sdm660_pmic: battery SOC=%d.%02d%% (raw=%#x) V=%d mV I=%d mA chgr1=%#x usbin=%#x ext=%d st=%d\n",
		    pct_h / 100, pct_h % 100, soc_raw, voltage_uv / 1000, current_ua / 1000,
		    chgr_st1, usbin_rt, external, status);
	}
}

/* ---- PM660L WLED4 Backlight & PM660 Haptics (SPMI v3) ---- */

SYSCTL_DECL(_kern_hakios);

static bool wled_ready;
static bool wled_enabled = true;
static int  wled_level = 2047;
static int  wled_saved = 2047;

static int
wled_set_brightness(int level)
{
	if (!wled_ready) {
		return ENXIO;
	}
	if (level < 0) {
		level = 0;
	}
	if (level > WLED_MAX_BRIGHTNESS) {
		level = WLED_MAX_BRIGHTNESS;
	}
	if (level == 0) {
		if (wled_enabled) {
			const char *e = spmi_write_u8(&p_wled_c, WLED_CTL_MOD_EN, 0x00u);
			if (e != NULL) {
				hakios_tl("sdm660_pmic: wled off failed: %s\n", e);
				return EIO;
			}
			wled_enabled = false;
		}
		wled_level = 0;
		return 0;
	}
	int hw = level < WLED_MIN_BRIGHTNESS ? WLED_MIN_BRIGHTNESS : level;
	uint8_t br[2] = { (uint8_t)(hw & 0xff), (uint8_t)((hw >> 8) & 0x0f) };
	const char *e0 = spmi_write(&p_wled_s, WLED_SNK_BRIGHT(0), br, 2);
	const char *e1 = spmi_write(&p_wled_s, WLED_SNK_BRIGHT(1), br, 2);
	const char *es0 = spmi_write_u8(&p_wled_s, WLED_SNK_SYNC, 0x00u);
	const char *es1 = spmi_write_u8(&p_wled_s, WLED_SNK_SYNC, 0x03u);
	if (e0 || e1 || es0 || es1) {
		hakios_tl("sdm660_pmic: wled set(%d) failed (%s/%s/%s/%s)\n",
		    hw, e0 ? e0 : "ok", e1 ? e1 : "ok", es0 ? es0 : "ok", es1 ? es1 : "ok");
		return EIO;
	}
	if (!wled_enabled) {
		const char *en = spmi_write_u8(&p_wled_c, WLED_CTL_MOD_EN, 0x80u);
		if (en != NULL) {
			hakios_tl("sdm660_pmic: wled on failed: %s\n", en);
			return EIO;
		}
		wled_enabled = true;
	}
	wled_level = hw;
	return 0;
}

static int
sysctl_hakios_backlight(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int val = wled_level;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err == 0 && req->newptr != USER_ADDR_NULL) {
		err = wled_set_brightness(val);
	}
	return err;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, backlight,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_backlight, "I", "PM660L WLED4 backlight brightness (0..4095)");

static bool haptic_ready;
static bool haptic_playing;
static volatile uint64_t hap_heard_us, hap_quiet_us, hap_onset_us;
static volatile uint32_t hap_heard_peak;
static volatile uint64_t hap_manual_until_us;

static uint64_t
pmic_now_us(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

static void
haptic_hw_stop(void)
{
	if (!haptic_ready) {
		return;
	}
	(void)spmi_write_u8(&p_haptic, HAP_PLAY_REG, 0x00u);
	(void)spmi_write_u8(&p_haptic, HAP_EN_CTL_REG, 0x00u);
	haptic_playing = false;
}

static void
haptic_hw_start(uint32_t peak)
{
	if (!haptic_ready || pmic_leaving) {
		return;
	}
	/* Map peak (512..32767) to safe LRA VMAX 1.4V..2.6V (steps of 116 mV, bits [5:1]) */
	uint32_t mv = 1400u + (peak > 32767u ? 32767u : peak) * 1200u / 32767u;
	uint8_t vmax = (uint8_t)(((mv / 116u) & 0x1fu) << 1);
	(void)spmi_write_u8(&p_haptic, HAP_VMAX_CFG_REG, vmax);
	(void)spmi_write_u8(&p_haptic, HAP_EN_CTL_REG, 0x80u);
	(void)spmi_write_u8(&p_haptic, HAP_PLAY_REG, 0x80u);
	haptic_playing = true;
}

static void
poll_haptics(void)
{
	if (!haptic_ready || pmic_leaving) {
		return;
	}
	uint64_t now = pmic_now_us();
	bool want = false;
	uint32_t peak = 16000u;

	if (hap_manual_until_us > now) {
		want = true;
	} else if (hap_heard_us != 0 && hap_heard_us >= hap_quiet_us &&
	    now - hap_heard_us < HAP_ACTIVE_GAP_US &&
	    now - hap_onset_us < HAP_MAX_PULSE_US) {
		want = true;
		peak = hap_heard_peak;
	}

	if (want && !haptic_playing) {
		haptic_hw_start(peak);
	} else if (!want && haptic_playing) {
		haptic_hw_stop();
	}
}

static int
sdm660_haptic_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
sdm660_haptic_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
sdm660_haptic_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t samples[256];
	int error = 0;

	while (uio_resid(uio) >= 2) {
		user_ssize_t bytes = uio_resid(uio);
		uint32_t peak = 0;
		if (bytes > (user_ssize_t)sizeof(samples)) {
			bytes = sizeof(samples);
		}
		bytes &= ~(user_ssize_t)1;
		if ((error = uiomove((caddr_t)samples, (int)bytes, uio)) != 0) {
			break;
		}
		for (unsigned i = 0; i < (unsigned)(bytes / 2); i++) {
			uint32_t v = samples[i] < 0 ? (uint32_t)-(int32_t)samples[i] : (uint32_t)samples[i];
			if (v > peak) {
				peak = v;
			}
		}
		if (peak > HAP_SILENT_BELOW) {
			uint64_t now = pmic_now_us();
			if (hap_heard_us == 0 || hap_quiet_us > hap_heard_us || now - hap_heard_us >= HAP_ACTIVE_GAP_US) {
				hap_onset_us = now;
				hap_heard_peak = 0;
			}
			hap_heard_us = now;
			if (peak > hap_heard_peak) {
				hap_heard_peak = peak;
			}
		} else {
			hap_quiet_us = pmic_now_us();
		}
	}
	return error;
}

static const struct cdevsw sdm660_haptic_cdevsw = {
	.d_open     = sdm660_haptic_open,
	.d_close    = sdm660_haptic_close,
	.d_read     = eno_rdwrt,
	.d_write    = sdm660_haptic_write,
	.d_ioctl    = eno_ioctl,
	.d_stop     = eno_stop,
	.d_reset    = eno_reset,
	.d_ttys     = NULL,
	.d_select   = eno_select,
	.d_mmap     = eno_mmap,
	.d_strategy = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type     = 0,
};

static int
sysctl_hakios_haptic_ms(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int ms = 0;
	int err = sysctl_handle_int(oidp, &ms, 0, req);
	if (err == 0 && req->newptr != USER_ADDR_NULL && haptic_ready) {
		if (ms > 0) {
			if (ms > 250) {
				ms = 250;
			}
			hap_manual_until_us = pmic_now_us() + (uint64_t)ms * 1000ULL;
		} else {
			hap_manual_until_us = 0;
			haptic_hw_stop();
		}
	}
	return err;
}

SYSCTL_PROC(_kern_hakios, OID_AUTO, haptic_ms,
    CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_LOCKED,
    NULL, 0, sysctl_hakios_haptic_ms, "I", "Trigger a PM660 LRA haptic pulse (1..250 ms)");

void
hakios_haptic_init(void)
{
	/* Initialized on sdm660_pmic_thread once SPMI arbiter is mapped. */
}

void
hakios_haptic_pretend(uint32_t peak)
{
	uint64_t now = pmic_now_us();
	if (peak <= HAP_SILENT_BELOW) {
		hap_quiet_us = now;
		return;
	}
	if (hap_heard_us == 0 || hap_quiet_us > hap_heard_us || now - hap_heard_us >= HAP_ACTIVE_GAP_US) {
		hap_onset_us = now;
		hap_heard_peak = 0;
	}
	hap_heard_us = now;
	if (peak > hap_heard_peak) {
		hap_heard_peak = peak;
	}
}

void
hakios_haptic_quiesce(void)
{
	pmic_leaving = true;
	haptic_hw_stop();
	if (wled_ready && (!wled_enabled || wled_level < 400)) {
		(void)wled_set_brightness(wled_saved > 400 ? wled_saved : 2047);
	}
}

static void
sdm660_pmic_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t mode = (uint32_t)(uintptr_t)parameter;
	bool do_buttons = (mode & 1u) != 0;
	bool do_battery = (mode & 2u) != 0;

	arb_core = ml_io_map(ARB_CORE_PHYS, ARB_CORE_SIZE);
	arb_cnfg = ml_io_map(ARB_CNFG_PHYS, ARB_CNFG_SIZE);
	if (!arb_core) {
		hakios_tl("sdm660_pmic: ml_io_map(arb_core) failed\n");
		thread_terminate(current_thread());
		return;
	}

	uint32_t version = rd(arb_core + ARB_VERSION);
	arb_is_v5 = (version >= ARB_VERSION_5);
	uint32_t channels = arb_is_v5 ? (rd(arb_core + ARB_FEATURES) & 0x7ffu) : ARB_MAX_CHANNELS;
	if (channels == 0 || channels > ARB_MAX_CHANNELS) {
		channels = ARB_MAX_CHANNELS;
	}
	if (arb_is_v5) {
		arb_core = ml_io_map(ARB_CORE_PHYS, 0x1100UL);
	}
	hakios_tl("sdm660_pmic: SPMI arbiter version=%#x (%s) channels=%u map0=%#x map1=%#x\n",
	    version, arb_is_v5 ? "v5" : "v2/v3", channels,
	    rd(arb_core + (arb_is_v5 ? 0x900u : 0x800u)),
	    rd(arb_core + (arb_is_v5 ? 0x904u : 0x804u)));

	if (do_buttons) {
		find_channel(&p_pon, channels);
		find_channel(&p_volup, channels);

		uint8_t id[2] = { 0 }, st = 0, cfg[8] = { 0 };
		if (p_pon.found && spmi_read(&p_pon, REG_TYPE, id, 2) == NULL) {
			hakios_tl("sdm660_pmic: PON type=%#x subtype=%#x\n", id[0], id[1]);
			if (id[0] == PON_TYPE && spmi_read(&p_pon, REG_RT_STATUS, &st, 1) == NULL) {
				hakios_tl("sdm660_pmic: PON rt_status=%#x (pwr=%u vdown=%u)\n",
				    st, (st & PON_KPDPWR) != 0, (st & PON_RESIN) != 0);
				btn_power.usable = true;
				btn_vdown.usable = true;
				btn_power.last = (st & PON_KPDPWR) != 0;
				btn_vdown.last = (st & PON_RESIN) != 0;
				btn_power.live = !btn_power.last;
				btn_vdown.live = !btn_vdown.last;
			}
		}
		if (p_volup.found && spmi_read(&p_volup, REG_TYPE, id, 2) == NULL) {
			hakios_tl("sdm660_pmic: GPIO7 type=%#x subtype=%#x\n", id[0], id[1]);
			if (id[0] == GPIO_TYPE &&
			    spmi_read(&p_volup, GPIO_REG_MODE, cfg, 8) == NULL &&
			    spmi_read(&p_volup, REG_RT_STATUS, &st, 1) == NULL) {
				uint32_t gmode = cfg[0] & 3u;
				uint32_t gpull = cfg[GPIO_REG_PULL - GPIO_REG_MODE] & 7u;
				bool gen = (cfg[GPIO_REG_ENABLE - GPIO_REG_MODE] & 0x80u) != 0;
				hakios_tl("sdm660_pmic: GPIO7 mode=%u pull=%u en=%u rt=%#x (vup=%u)\n",
				    gmode, gpull, gen, st, (st & GPIO_LEVEL) == 0);
				if (gmode == 0 && gpull < 4u && gen) {
					btn_vup.usable = true;
					btn_vup.last = (st & GPIO_LEVEL) == 0;
					btn_vup.live = !btn_vup.last;
				}
			}
		}
	}

	if (do_battery) {
		find_channel(&p_fg_soc, channels);
		find_channel(&p_fg_info, channels);
		find_channel(&p_chgr, channels);
		find_channel(&p_usbin, channels);
		uint8_t id[2] = { 0 };
		if (p_fg_soc.found && spmi_read(&p_fg_soc, REG_TYPE, id, 2) == NULL) {
			hakios_tl("sdm660_pmic: FG_SOC type=%#x subtype=%#x\n", id[0], id[1]);
		}
		if (p_chgr.found && spmi_read(&p_chgr, REG_TYPE, id, 2) == NULL) {
			hakios_tl("sdm660_pmic: SMB2_CHGR type=%#x subtype=%#x\n", id[0], id[1]);
		}
		poll_battery(true);
	}

	/* PM660L WLED4 backlight (0x3d8 ctrl, 0x3d9 sink) */
	find_channel(&p_wled_c, channels);
	find_channel(&p_wled_s, channels);
	if (p_wled_c.found && p_wled_s.found) {
		spmi_map_write(&p_wled_c);
		spmi_map_write(&p_wled_s);
		uint8_t ctl_en = 0x80, br[2] = { 0xff, 0x07 };
		(void)spmi_read(&p_wled_c, WLED_CTL_MOD_EN, &ctl_en, 1);
		(void)spmi_read(&p_wled_s, WLED_SNK_BRIGHT(0), br, 2);
		wled_enabled = (ctl_en & 0x80u) != 0;
		wled_level = (int)((uint16_t)br[0] | (((uint16_t)br[1] & 0x0fu) << 8));
		wled_saved = wled_level > 0 ? wled_level : 2047;
		if (p_wled_c.writable && p_wled_s.writable) {
			wled_ready = true;
			hakios_tl("sdm660_pmic: PM660L WLED4 backlight ready (initial=%d/4095, en=%u)\n",
			    wled_level, wled_enabled);
		}
	}

	/* PM660 Haptics LRA (0x1c0, qcom,pmi8998-haptics) -> /dev/hakios-haptic */
	find_channel(&p_haptic, channels);
	if (p_haptic.found) {
		spmi_map_write(&p_haptic);
		if (p_haptic.writable) {
			(void)spmi_write_u8(&p_haptic, HAP_PLAY_REG, 0x00u);
			(void)spmi_write_u8(&p_haptic, HAP_EN_CTL_REG, 0x00u);
			(void)spmi_write_u8(&p_haptic, HAP_ACT_TYPE_REG, 0x00u);  /* LRA */
			(void)spmi_write_u8(&p_haptic, HAP_WAV_SHAPE_REG, 0x01u); /* sine */
			(void)spmi_write_u8(&p_haptic, HAP_PLAY_MODE_REG, 0x00u); /* DIRECT */
			(void)spmi_write_u8(&p_haptic, HAP_ILIM_CFG_REG, 0x00u);  /* 400 mA */
			(void)spmi_write_u8(&p_haptic, HAP_RATE_CFG1_REG, 0x35u); /* 6667 us / 5 = 0x535 */
			(void)spmi_write_u8(&p_haptic, HAP_RATE_CFG2_REG, 0x05u);
			(void)spmi_write_u8(&p_haptic, HAP_BRAKE_REG, 0x0fu);
			int major = cdevsw_add(-1, &sdm660_haptic_cdevsw);
			if (major >= 0 &&
			    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-haptic") != NULL) {
				haptic_ready = true;
				hakios_tl("sdm660_pmic: PM660 LRA haptics ready (/dev/hakios-haptic)\n");
			} else {
				hakios_tl("sdm660_pmic: failed to create /dev/hakios-haptic\n");
			}
		}
	}

	if (!btn_power.usable && !btn_vdown.usable && !btn_vup.usable && !p_fg_soc.found && !wled_ready && !haptic_ready) {
		hakios_tl("sdm660_pmic: nothing usable found, stopping\n");
		thread_terminate(current_thread());
		return;
	}

	hakios_tl("sdm660_pmic: watching%s%s%s%s%s%s\n",
	    btn_power.usable ? " power" : "",
	    btn_vup.usable ? " vol-up" : "",
	    btn_vdown.usable ? " vol-down" : "",
	    (do_battery && p_fg_soc.found) ? " battery" : "",
	    wled_ready ? " backlight" : "",
	    haptic_ready ? " haptics" : "");

	for (unsigned tick = 1;; tick++) {
		if (do_buttons) {
			poll_buttons();
		}
		if (haptic_ready) {
			poll_haptics();
		}
		if (do_battery && p_fg_soc.found && (tick % BATT_TICKS) == 0) {
			poll_battery((tick % MINUTE_TICKS) == 0);
		}
		if (tick % MINUTE_TICKS == 0) {
			hakios_tl("sdm660_pmic: presses pwr=%u vup=%u vdn=%u | spmi reads=%llu failed=%llu avg=%llu us\n",
			    btn_power.presses, btn_vup.presses, btn_vdown.presses,
			    bus.reads, bus.failed, bus.reads ? (bus.total_ns / bus.reads / 1000ULL) : 0ULL);
		}
		if (bus.failed >= 1000 && bus.failed * 2 > bus.reads) {
			hakios_tl("sdm660_pmic: too many SPMI errors (%llu/%llu), stopping\n", bus.failed, bus.reads);
			break;
		}
		delay_for_interval(POLL_MS, NSEC_PER_MSEC);
	}
	thread_terminate(current_thread());
}

void
hakios_buttons_init(void)
{
	uint32_t buttons = 0, battery = 0, touch = 0;

	if (!PE_parse_boot_argn("buttons", &buttons, sizeof(buttons))) {
		buttons = PE_parse_boot_argn("touchscreen", &touch, sizeof(touch)) && touch != 0;
	}
	if (!PE_parse_boot_argn("pmic_battery", &battery, sizeof(battery))) {
		battery = buttons; /* monitor PM660 battery/charging whenever buttons/touchscreen is on */
	}
	uint32_t mode = (buttons ? 1u : 0u) | (battery ? 2u : 0u);
	if (mode == 0) {
		return;
	}
	thread_t thread;
	if (kernel_thread_start(sdm660_pmic_thread, (void *)(uintptr_t)mode, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

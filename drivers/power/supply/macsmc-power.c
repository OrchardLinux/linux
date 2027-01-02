// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC Power/Battery Management Driver
 *
 * This driver exposes battery telemetry (voltage, current, temperature, health)
 * and AC adapter status provided by the Apple SMC (System Management Controller)
 * on Apple Silicon systems.
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mfd/macsmc.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "macsmc-pd-port.h"

#define MAX_STRING_LENGTH 256

/*
 * The SMC reports charge in mAh (Coulombs) but energy in mWh (Joules).
 * We lack a register for "Nominal Voltage" or "Energy Accumulator".
 * We use a fixed 3.8V/cell constant to approximate energy stats for userspace,
 * derived from empirical data across supported MacBook models.
 */
#define MACSMC_NOMINAL_CELL_VOLTAGE_MV 3800

/* SMC Key Flags */
#define CHNC_BATTERY_FULL	BIT(0)
#define CHNC_NO_CHARGER		BIT(7)
#define CHNC_NOCHG_CH0C		BIT(14)
#define CHNC_NOCHG_CH0B_CH0K	BIT(15)
#define CHNC_BATTERY_FULL_2	BIT(18)
#define CHNC_BMS_BUSY		BIT(23)
#define CHNC_CHLS_LIMIT		BIT(24)
#define CHNC_NOAC_CH0J		BIT(53)
#define CHNC_NOAC_CH0I		BIT(54)

#define CH0R_LOWER_FLAGS	GENMASK(15, 0)
#define CH0R_NOAC_CH0I		BIT(0)
#define CH0R_NOAC_DISCONNECTED	BIT(4)
#define CH0R_NOAC_CH0J		BIT(5)
#define CH0R_BMS_BUSY		BIT(8)
#define CH0R_NOAC_CH0K		BIT(9)
#define CH0R_NOAC_CHWA		BIT(11)

#define CH0X_CH0C		BIT(0)
#define CH0X_CH0B		BIT(1)

#define ACSt_CAN_BOOT_AP	BIT(2)
#define ACSt_CAN_BOOT_IBOOT	BIT(1)

#define BMDT_SUPPORTED_LEN	6

#define CHWA_CHLS_FIXED_START_OFFSET	5
#define CHLS_MIN_END_THRESHOLD		10
#define CHLS_FORCE_DISCHARGE		0x100
#define CHWA_FIXED_END_THRESHOLD	80
#define CHWA_PROP_WRITE_THRESHOLD	95

#define MACSMC_MAX_BATT_PROPS		50
#define MACSMC_MAX_AC_PROPS		10

/*
 * On the A11 and A12 SMC the OS sets the Lightning input limit: D1AR and
 * D1IR in mA, D1VR in mV, applied by writing D1NO. The SMC does not identify
 * the source; it draws what it is told. 1000 mA at 5 V is the limit this
 * driver has always set, and the floor of every grant. Lightning carries at
 * most 2400 mA at 5 V.
 */
#define MACSMC_D1_DEFAULT_MA		1000
#define MACSMC_D1_MAX_MA		2400
#define MACSMC_D1_VOLTAGE_MV		5000
/* Unplugging reads as CHIS = 0 for about 600 ms; poll while granting more */
#define MACSMC_D1_POLL_MS		250

struct macsmc_power {
	struct device *dev;
	struct apple_smc *smc;

	struct power_supply_desc ac_desc;
	struct power_supply_desc batt_desc;

	struct power_supply *batt;
	struct power_supply *ac;

	char model_name[MAX_STRING_LENGTH];
	char serial_number[MAX_STRING_LENGTH];
	char mfg_date[MAX_STRING_LENGTH];

	/* Supported feature flags based on SMC key presence */
	bool has_bmdn; /* Battery Model Name */
	bool has_chwa; /* Charge limit (Modern firmware) */
	bool has_chls; /* Charge limit (Older firmware) */
	bool has_ch0i; /* Force discharge (Older firmware) */
	bool has_ch0c; /* Inhibit charge (Older firmware) */
	bool has_chte; /* Inhibit charge (Modern firmware) */
	bool has_iq1u; /* Dual-phase charger telemetry (IQ1u) */
	/*
	 * Battery critical key is 1 byte and charge key is little endian
	 * (Modern firmware)
	 */
	bool fw_ge_27;
	bool b0rm_swapped; /* B0RM arrives big-endian */

	u32 b0ap_type; /* SMC key type for power now (si16 or si32) */

	u8 num_cells;
	int nominal_voltage_mv;

	struct notifier_block nb;
	struct work_struct critical_work;
	bool emergency_shutdown_triggered;
	bool orderly_shutdown_triggered;

	/* Lightning input limit set through D1NO (A11, A12) */
	bool has_d1no;
	struct mutex d1_lock; /* protects the d1_* fields and the D1 key writes */
	u32 d1_ma;		/* last completed setting, invalid during withdrawal */
	u32 d1_host_ma;		/* USB host's budget, from vbus_draw */
	u32 d1_source_ma;	/* what the source can supply */
	bool d1_pd_owned;	/* exclude offers until the port is restored */
	u32 d1_pd_generation;	/* zero outside a monitored PDO0 session */
	u32 d1_pd_pending;	/* reserved before acknowledging this selection */
	u32 d1_pd_last;		/* never reuse a previously reserved selection */
	unsigned long d1_pd_until;
	bool d1_withdraw;	/* the default limit still has to be set */
	bool d1_suspended;	/* reject offers until resume */
	bool d1_stopping;	/* unbinding or shutting down */
	struct delayed_work ac_work;
	bool has_ccg2;
	spinlock_t pd_lock;
	struct ccg2_events pd;
	struct dentry *pd_file;
};

/* D1ST is a function key. Only this firmware family has been checked
 * for a read handler which samples RAM without querying the controller.
 */
static bool macsmc_pd_supported(struct apple_smc *smc)
{
	const char *version;

	return IS_ENABLED(CONFIG_MACSMC_D211_LIGHTNING_PD) &&
	       of_device_is_compatible(smc->dev->of_node, "apple,t8015-smc") &&
	       !of_property_read_string(of_chosen, "asahi,iboot2-version", &version) &&
	       !strcmp(version, "iBoot-8422.142.2.700.1");
}

static bool macsmc_pd_key(struct apple_smc *smc, smc_key key, u32 type, u8 size, u8 flags)
{
	struct apple_smc_key_info info;

	return apple_smc_get_key_info(smc, key, &info) >= 0 &&
	       info.type_code == type && info.size == size && info.flags == flags;
}

/* Bit 2 preserves the native order of short, RAM-backed keys. Check
 * the complete layout before assuming which fields require conversion.
 */
static bool macsmc_has_pd_menu(struct apple_smc *smc)
{
	const u32 ui8 = __SMC_KEY('u', 'i', '8', ' ');
	unsigned int i;

	if (!macsmc_pd_key(smc, SMC_KEY(CHIS), SMC_KEY(ui32), 4, 0x84) ||
	    !macsmc_pd_key(smc, SMC_KEY(D1ST), SMC_KEY(ui32), 4, 0x94) ||
	    !macsmc_pd_key(smc, SMC_KEY(D1SS), SMC_KEY(ui32), 4, 0x80) ||
	    !macsmc_pd_key(smc, SMC_KEY(D1SN), ui8, 1, 0x80) ||
	    !macsmc_pd_key(smc, SMC_KEY(D1PI), ui8, 1, 0x80) ||
	    !macsmc_pd_key(smc, SMC_KEY(D1PT), ui8, 1, 0x80) ||
	    !macsmc_pd_key(smc, SMC_KEY(D1PM), SMC_KEY(hex_), 28, 0xc4))
		return false;
	for (i = 0; i < PDO_MAX_OBJECTS; i++)
		if (!macsmc_pd_key(smc, SMC_KEY(D1C0) + i, SMC_KEY(ui32), 4, 0x84))
			return false;
	return true;
}

/*
 * Read only on demand. The controller sends the source menu through the
 * SMC, separately from D1AR/D1VR/D1IR (the charger input configuration).
 * The latter are never a source of USB-PD capabilities.
 */
static int macsmc_read_menu(struct apple_smc *smc, struct ccg2_menu *m)
{
	u32 raw;
	int ret, i;

	ret = apple_smc_read_u32(smc, SMC_KEY(CHIS), &m->online);
	if (ret || !m->online)
		return ret;
	ret = apple_smc_read_u32(smc, SMC_KEY(D1ST), &m->controller);
	if (ret)
		return ret;
	ret = apple_smc_read_u32(smc, SMC_KEY(D1SS), &raw);
	if (ret)
		return ret;
	m->status = ccg2_status_from_smc(raw);
	ret = apple_smc_read_u8(smc, SMC_KEY(D1SN), &m->count);
	if (ret || !m->count)
		return ret;
	if (m->count > PDO_MAX_OBJECTS)
		return -EPROTO;
	for (i = 0; i < m->count; i++) {
		ret = apple_smc_read_u32(smc, SMC_KEY(D1C0) + i, &m->pdo[i]);
		if (ret)
			return ret;
	}
	ret = apple_smc_read_u8(smc, SMC_KEY(D1PT), &m->type);
	if (ret)
		return ret;
	ret = apple_smc_read_u8(smc, SMC_KEY(D1PI), &m->index);
	if (ret)
		return ret;
	ret = apple_smc_read(smc, SMC_KEY(D1PM), m->profile, sizeof(m->profile));
	if (ret < 0)
		return ret;
	return ret == sizeof(m->profile) ? 0 : -EPROTO;
}

/* Reading VQ0u starts a conversion. Sample only on an explicit diagnostic
 * read with a matched profile, never from the notifier or a polling loop.
 */
static bool macsmc_pd_measure(struct apple_smc *smc, u32 mv[2])
{
	struct apple_smc_key_info info;
	u64 sample;
	int i;

	if (!of_device_is_compatible(smc->dev->of_node, "apple,t8015-smc") ||
	    apple_smc_get_key_info(smc, SMC_KEY(VQ0u), &info) < 0 ||
	    info.type_code != SMC_KEY(ioft) || info.size != sizeof(sample) ||
	    !(info.flags & APPLE_SMC_READABLE))
		return false;
	for (i = 0; i < 2; i++) {
		if (apple_smc_read_u64(smc, SMC_KEY(VQ0u), &sample))
			return false;
		mv[i] = ccg2_input_mv(sample);
		if (!mv[i])
			return false;
	}
	return true;
}

static int macsmc_pd_show(struct seq_file *s, void *unused)
{
	struct macsmc_power *power = s->private;
	struct ccg2_menu first = {}, second = {};
	struct ccg2_events events;
	bool measured;
	u32 mv[2];
	int i, ret;

	scoped_guard(spinlock, &power->pd_lock)
		events = power->pd;

	ret = macsmc_read_menu(power->smc, &first);
	if (ret)
		return ret;
	measured = ccg2_matches(&events, &first) && macsmc_pd_measure(power->smc, mv);
	ret = macsmc_read_menu(power->smc, &second);
	if (ret)
		return ret;
	scoped_guard(spinlock, &power->pd_lock) {
		if (events.generation != power->pd.generation)
			return -EAGAIN;
	}
	if (memcmp(&first, &second, offsetofend(struct ccg2_menu, index)))
		return -EAGAIN;

	seq_printf(s, "online=%u D1ST=%#x D1SS=%#x source_objects=%u last_menu_size=%u\n",
		   !!first.online, first.controller, first.status, first.count, events.count);
	seq_printf(s, "events_since_probe vbus=%u boot=%u hard_reset=%u menu=%u selection=%u\n",
		   events.vbus_events, events.boots, events.resets, events.menus,
		   events.selections);
	for (i = 0; i < first.count; i++) {
		u32 pdo = first.pdo[i];

		if (pdo_type(pdo) == PDO_TYPE_FIXED && pdo_fixed_voltage(pdo) &&
		    pdo_fixed_current(pdo))
			seq_printf(s, "offer[%d]=%umV/%umA\n", i,
				   pdo_fixed_voltage(pdo), pdo_fixed_current(pdo));
		else
			seq_printf(s, "offer[%d]=unsupported\n", i);
	}
	if (ccg2_matches(&events, &first))
		seq_printf(s, "selection_event_matches_menu=%u\n", first.index);
	else
		seq_puts(s, "selection_event_matches_menu=unknown\n");
	if (measured) {
		seq_printf(s, "input_samples_mv=%u,%u\n", mv[0], mv[1]);
		seq_printf(s, "both_samples_within_5pct=%s\n",
			   ccg2_input_near_profile(&events, &first, mv) ? "yes" : "no");
	} else {
		seq_puts(s, "input_samples_mv=unknown\nboth_samples_within_5pct=unknown\n");
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(macsmc_pd);

static int macsmc_battery_get_status(struct macsmc_power *power)
{
	u64 nocharge_flags;
	u32 nopower_flags;
	u16 ac_current;
	int charge_limit = 0;
	bool limited = false;
	bool flag;
	int ret;

	/*
	 * B0AV (Voltage) is fundamental. If we can't read it, we assume the
	 * battery is gone. CHCE (Hardware charger present) / CHCC (Hardware
	 * charger capable) are fundamental status flags.
	 * BSFC (System full charge) / CHSC (System charging) are fundamental
	 * status flags.
	 */

	/* Check if power input is inhibited (e.g. BMS balancing cycle) */
	ret = apple_smc_read_u32(power->smc, SMC_KEY(CH0R), &nopower_flags);
	if (!ret && (nopower_flags & CH0R_LOWER_FLAGS & ~CH0R_BMS_BUSY))
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if charger is present */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHCE), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if AC is charge capable */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHCC), &flag);
	if (ret < 0)
		return ret;
	if (!flag) {
		u32 chis = 0;
		bool chsc = false, bsfc = false;
		s16 b0ac = 0;

		/*
		 * Dual-dock iPads with an unelected adapter (AC-W=0xff) can
		 * actively charge via Dock 2 with CHCE=1, CHIS!=0, CHSC=1,
		 * and net battery current B0AC > 0 while CHCC stays 0. Never
		 * report Charging unless hardware proves positive net current.
		 */
		if (apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &chis) < 0 || !chis)
			return POWER_SUPPLY_STATUS_DISCHARGING;
		if (apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &b0ac) < 0)
			return POWER_SUPPLY_STATUS_DISCHARGING;
		if (apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &bsfc) == 0 &&
		    bsfc && b0ac >= 0)
			return POWER_SUPPLY_STATUS_FULL;
		if (b0ac <= 0 ||
		    apple_smc_read_flag(power->smc, SMC_KEY(CHSC), &chsc) < 0 || !chsc)
			return POWER_SUPPLY_STATUS_DISCHARGING;
	}

	/* Check if AC input limit is too low */
	ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-i), &ac_current);
	if (!ret && ac_current < 100)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if battery is full */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &flag);
	if (ret < 0)
		return ret;
	if (flag)
		return POWER_SUPPLY_STATUS_FULL;

	/* Check for user-defined charge limits */
	if (power->has_chls) {
		u16 vu16;

		ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
		if (ret == 0 && (vu16 & 0xff) >= CHLS_MIN_END_THRESHOLD)
			charge_limit = (vu16 & 0xff) - CHWA_CHLS_FIXED_START_OFFSET;
	} else if (power->has_chwa) {
		ret = apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag);
		if (ret == 0 && flag)
			charge_limit = CHWA_FIXED_END_THRESHOLD - CHWA_CHLS_FIXED_START_OFFSET;
	}

	if (charge_limit > 0) {
		u8 buic = 0;

		if (apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &buic) >= 0 &&
		    buic >= charge_limit)
			limited = true;
	}

	/* Check charging inhibitors */
	ret = apple_smc_read_u64(power->smc, SMC_KEY(CHNC), &nocharge_flags);
	if (!ret) {
		if (nocharge_flags & CHNC_BATTERY_FULL)
			return POWER_SUPPLY_STATUS_FULL;
		/* BMS busy shows up as inhibit, but we treat it as charging */
		else if (nocharge_flags == CHNC_BMS_BUSY && !limited)
			return POWER_SUPPLY_STATUS_CHARGING;
		else if (nocharge_flags)
			return POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			return POWER_SUPPLY_STATUS_CHARGING;
	}

	/* Fallback: System charging flag */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHSC), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_NOT_CHARGING;

	return POWER_SUPPLY_STATUS_CHARGING;
}

static int macsmc_battery_get_charge_behaviour(struct macsmc_power *power)
{
	int ret;
	u8 val8;
	u8 chte_buf[4];

	if (power->has_ch0i) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CH0I), &val8);
		if (ret)
			return ret;
		if (val8 & CH0R_NOAC_CH0I)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	}

	if (power->has_chte) {
		ret = apple_smc_read(power->smc, SMC_KEY(CHTE), chte_buf, 4);
		if (ret < 0)
			return ret;

		if (chte_buf[0] == 0x01)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	} else if (power->has_ch0c) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CH0C), &val8);
		if (ret)
			return ret;
		if (val8 & CH0X_CH0C)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	}

	return POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
}

static int macsmc_battery_set_charge_behaviour(struct macsmc_power *power, int val)
{
	int ret;

	switch (val) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		/* Reset all inhibitors to a known-good 'auto' state */
		if (power->has_ch0i) {
			ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 0);
			if (ret)
				return ret;
		}

		if (power->has_chte) {
			ret = apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 0);
			if (ret)
				return ret;
		} else if (power->has_ch0c) {
			ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 0);
			if (ret)
				return ret;
		}
		return 0;

	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		if (power->has_ch0i) {
			ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 0);
			if (ret)
				return ret;
		}
		if (power->has_chte)
			return apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 1);
		else if (power->has_ch0c)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 1);
		else
			return -EOPNOTSUPP;

	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		if (!power->has_ch0i)
			return -EOPNOTSUPP;
		if (power->has_chte) {
			ret = apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 0);
			if (ret)
				return ret;
		} else if (power->has_ch0c) {
			ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 0);
			if (ret)
				return ret;
		}
		return apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 1);

	default:
		return -EINVAL;
	}
}

static int macsmc_battery_get_date(const char *s, int *out)
{
	if (!isdigit(s[0]) || !isdigit(s[1]))
		return -EOPNOTSUPP;

	*out = (s[0] - '0') * 10 + s[1] - '0';
	return 0;
}

static int macsmc_battery_read_bcf0(struct macsmc_power *power, u32 *val)
{
	u8 tval = 0;
	int ret;

	if (power->fw_ge_27) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(BCF0), &tval);
		*val = tval;
		return ret;
	}

	return apple_smc_read_u32(power->smc, SMC_KEY(BCF0), val);
}

static int macsmc_battery_get_capacity_level(struct macsmc_power *power)
{
	bool flag;
	u32 val;
	int ret;

	/* Check for emergency shutdown condition */
	if (macsmc_battery_read_bcf0(power, &val) >= 0 && val)
		return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;

	/* Check AC status for whether we could boot in this state */
	if (apple_smc_read_u32(power->smc, SMC_KEY(ACSt), &val) >= 0) {
		if (!(val & ACSt_CAN_BOOT_IBOOT))
			return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;

		if (!(val & ACSt_CAN_BOOT_AP))
			return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	}

	/* BSFC = Battery System Full Charge */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &flag);
	if (ret < 0)
		return POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;

	if (flag)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	else
		return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
}

static s16 macsmc_swap_b0rm(struct macsmc_power *power, s16 b0rm)
{
	/* B0RM was Big Endian, likely pass through from TI gas gauge */
	return power->b0rm_swapped ? (s16)swab16(b0rm) : b0rm;
}

static int macsmc_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret = 0;
	u8 vu8;
	u16 vu16;
	s16 vs16;
	s32 vs32;
	s64 vs64;
	bool flag;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = macsmc_battery_get_status(power);
		ret = val->intval < 0 ? val->intval : 0;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = macsmc_battery_get_charge_behaviour(power);
		ret = val->intval < 0 ? val->intval : 0;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TE), &vu16);
		val->intval = vu16 == 0xffff ? 0 : vu16 * 60;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TF), &vu16);
		val->intval = vu16 == 0xffff ? 0 : vu16 * 60;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &vu8);
		val->intval = vu8;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		val->intval = macsmc_battery_get_capacity_level(power);
		ret = val->intval < 0 ? val->intval : 0;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &vs16);
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		switch (power->b0ap_type) {
			case __SMC_KEY('s', 'i', '1', '6'):
				ret = apple_smc_read_s16(power->smc, SMC_KEY(B0AP), &vs16);
				val->intval = vs16 * 1000;
				break;
			case __SMC_KEY('s', 'i', '3', '2'):
				ret = apple_smc_read_s32(power->smc, SMC_KEY(B0AP), &vs32);
				val->intval = vs32 * 1000;
				break;
			default:
				return -EINVAL;
		}
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(BITV), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		/* Calculate total max design voltage from per-cell maximum voltage */
		ret = apple_smc_read_u16(power->smc, SMC_KEY(BVVN), &vu16);
		val->intval = vu16 * 1000 * power->num_cells;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN:
		/* Lifetime min */
		ret = apple_smc_read_s16(power->smc, SMC_KEY(BLPM), &vs16);
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		/* Lifetime max */
		ret = apple_smc_read_s16(power->smc, SMC_KEY(BLPX), &vs16);
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RC), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RI), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RV), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0DC), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0FC), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RM), &vu16);
		val->intval = macsmc_swap_b0rm(power, vu16) * 1000;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0DC), &vu16);
		val->intval = vu16 * power->nominal_voltage_mv;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0FC), &vu16);
		val->intval = vu16 * power->nominal_voltage_mv;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RM), &vu16);
		val->intval = macsmc_swap_b0rm(power, vu16) * power->nominal_voltage_mv;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0AT), &vu16);
		val->intval = vu16 - 2732; /* Kelvin x10 to Celsius x10 */
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = apple_smc_read_s64(power->smc, SMC_KEY(BAAC), &vs64);
		val->intval = vs64;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0CT), &vu16);
		val->intval = vu16;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		flag = false;
		ret = apple_smc_read_flag(power->smc, SMC_KEY(BBAD), &flag);
		val->intval = flag ? POWER_SUPPLY_HEALTH_DEAD : POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = power->model_name;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = power->serial_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		ret = macsmc_battery_get_date(&power->mfg_date[0], &val->intval);
		/* The SMC reports the manufacture year as an offset from 1992. */
		val->intval += 1992;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		ret = macsmc_battery_get_date(&power->mfg_date[2], &val->intval);
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		ret = macsmc_battery_get_date(&power->mfg_date[4], &val->intval);
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int macsmc_battery_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return macsmc_battery_set_charge_behaviour(power, val->intval);
	default:
		return -EINVAL;
	}
}

static int macsmc_battery_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return true;
	default:
		return false;
	}
}

static const struct power_supply_desc macsmc_battery_desc_template = {
	.name			= "macsmc-battery",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.get_property		= macsmc_battery_get_property,
	.set_property		= macsmc_battery_set_property,
	.property_is_writeable	= macsmc_battery_property_is_writeable,
};

static int macsmc_ac_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret = 0;
	u16 vu16;
	u32 vu32;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &vu32);
		val->intval = !!vu32;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-n), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (power->has_d1no) {
			guard(mutex)(&power->d1_lock);

			ret = apple_smc_read_u32(power->smc, SMC_KEY(D1IR), &vu32);
			if (!ret)
				val->intval = vu32 * 1000;
			break;
		}
		ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-i), &vu16);
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		scoped_guard(mutex, &power->d1_lock)
			val->intval = min(max(power->d1_host_ma, power->d1_source_ma),
					  MACSMC_D1_MAX_MA) * 1000;
		break;
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		ret = apple_smc_read_u32(power->smc, SMC_KEY(ACPW), &vu32);
		if (!ret && !vu32) {
			u32 chis = 0, d2ap = 0, d2vr = 0, d2ir = 0, cha1 = 0;
			bool chce = false;
			u8 d2id = 1;

			if (apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &chis) == 0 && chis &&
			    apple_smc_read_flag(power->smc, SMC_KEY(CHCE), &chce) == 0 && chce &&
			    apple_smc_read_u32(power->smc, SMC_KEY(D2AP), &d2ap) == 0 &&
			    d2ap == 1 &&
			    apple_smc_read_u8(power->smc, SMC_KEY(D2ID), &d2id) == 0 && d2id == 0 &&
			    apple_smc_read_u32(power->smc, SMC_KEY(D2VR), &d2vr) == 0 && d2vr > 0 &&
			    apple_smc_read_u32(power->smc, SMC_KEY(D2IR), &d2ir) == 0 && d2ir > 0) {
				u64 eff_ma = d2ir;

				if (apple_smc_read_u32(power->smc, SMC_KEY(CHA1), &cha1) == 0 &&
				    cha1 > 0) {
					unsigned int phases = power->has_iq1u ? 2U : 1U;

					eff_ma = min_t(u64, d2ir, (u64)cha1 * phases);
				}
				val->intval = min_t(u64, (u64)d2vr * eff_ma, INT_MAX);
				break;
			}
		}
		val->intval = vu32 * 1000;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

/* The port owner checks the physical route. Keep sole ownership of the
 * charger settings here, under d1_lock. Expire a lost renewal independently
 * of any further request from the port. A stale generation cannot renew.
 */
static bool macsmc_pd_current(struct macsmc_power *power, u32 generation)
{
	guard(spinlock)(&power->pd_lock);
	return generation && generation == power->pd.generation &&
	       power->pd.selected && !power->pd.vbus_off;
}

static int macsmc_ac_set_d1_limit(struct macsmc_power *power, u32 ma)
{
	int ret;

	lockdep_assert_held(&power->d1_lock);

	/* Even a failed first write may have reached the SMC. Never reuse
	 * the cached limit until the entire sequence has completed.
	 */
	power->d1_withdraw = true;
	ret = apple_smc_write_u32(power->smc, SMC_KEY(D1AR), ma);
	if (!ret)
		ret = apple_smc_write_u32(power->smc, SMC_KEY(D1VR), MACSMC_D1_VOLTAGE_MV);
	if (!ret)
		ret = apple_smc_write_u32(power->smc, SMC_KEY(D1IR), ma);
	/* A detach or an expired grant can race the staging writes. */
	if (!ret && power->d1_pd_generation &&
	    (time_after_eq(jiffies, power->d1_pd_until) ||
	     !macsmc_pd_current(power, power->d1_pd_generation)))
		ret = -ESTALE;
	if (!ret)
		ret = apple_smc_write_u8(power->smc, SMC_KEY(D1NO), 1);
	if (ret) {
		dev_err_ratelimited(power->dev, "Failed to set input limit to %u mA: %d\n",
				    ma, ret);
		return ret;
	}

	power->d1_ma = ma;
	power->d1_withdraw = false;
	return 0;
}

/* What the attachment may draw: the larger offer, never below the default. */
static u32 macsmc_ac_d1_target(struct macsmc_power *power)
{
	return clamp(max(power->d1_host_ma, power->d1_source_ma),
		     MACSMC_D1_DEFAULT_MA, MACSMC_D1_MAX_MA);
}

/*
 * Ends both offers and sets the default limit. If the SMC write fails, the
 * withdrawal stays pending: the work retries it, and no offer is accepted
 * until it went through.
 */
static int macsmc_ac_restore_default(struct macsmc_power *power)
{
	int ret;

	lockdep_assert_held(&power->d1_lock);

	power->d1_host_ma = 0;
	power->d1_source_ma = 0;
	power->d1_pd_generation = 0;
	power->d1_pd_pending = 0;
	power->d1_pd_until = 0;

	if (!power->d1_withdraw && power->d1_ma == MACSMC_D1_DEFAULT_MA)
		return 0;

	ret = macsmc_ac_set_d1_limit(power, MACSMC_D1_DEFAULT_MA);
	if (ret) {
		if (!power->d1_stopping)
			queue_delayed_work(system_dfl_wq, &power->ac_work,
					   msecs_to_jiffies(MACSMC_D1_POLL_MS));
		return ret;
	}

	dev_info(power->dev, "Input limit back to %u mA\n", MACSMC_D1_DEFAULT_MA);
	return 0;
}

/*
 * Outside a monitored PD session, the larger of two offers
 * applies:
 *   INPUT_CURRENT_LIMIT: the USB host's budget, as the USB device controller
 *                        reports it from vbus_draw (dwc2 usb-psy-name)
 *   CURRENT_MAX:         what the source can supply, from whoever identified
 *                        it (userspace, a port controller driver)
 * A write replaces only its own offer. Offers above the default need VBUS, and
 * both end when the input goes away.
 */
static int macsmc_ac_set_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  const union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	u32 chis, ma, target, old_offer;
	int ret;

	if (!power->has_d1no)
		return -EINVAL;
	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT &&
	    psp != POWER_SUPPLY_PROP_CURRENT_MAX)
		return -EINVAL;

	ma = min(max(val->intval, 0) / 1000, MACSMC_D1_MAX_MA);

	scoped_guard(mutex, &power->d1_lock) {
		if (power->d1_stopping)
			return -ENODEV;
		if (power->d1_suspended)
			return -EBUSY;
		if (power->d1_withdraw)
			return -EAGAIN;
		if (power->d1_pd_owned || power->d1_pd_generation || power->d1_pd_pending)
			return -EBUSY;

		if (ma > MACSMC_D1_DEFAULT_MA) {
			ret = apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &chis);
			if (ret || !chis) {
				macsmc_ac_restore_default(power);
				return ret ?: -ENODEV;
			}
		}

		old_offer = max(power->d1_host_ma, power->d1_source_ma);
		if (psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)
			power->d1_host_ma = ma;
		else
			power->d1_source_ma = ma;

		target = macsmc_ac_d1_target(power);
		if (target != power->d1_ma) {
			ret = macsmc_ac_set_d1_limit(power, target);
			if (ret) {
				macsmc_ac_restore_default(power);
				return ret;
			}
		} else if (max(power->d1_host_ma, power->d1_source_ma) == old_offer) {
			return 0;
		}

		if (target > MACSMC_D1_DEFAULT_MA)
			queue_delayed_work(system_dfl_wq, &power->ac_work,
					   msecs_to_jiffies(MACSMC_D1_POLL_MS));
	}

	/* Only on a real change: dwc2 sends its budget again on every one */
	power_supply_changed(psy);
	return 0;
}

#if IS_ENABLED(CONFIG_MACSMC_D211_LIGHTNING_PD)
static struct platform_driver macsmc_power_driver;

static int macsmc_pd_match_child(struct device *dev, const void *data)
{
	return dev_is_platform(dev) && !strcmp(to_platform_device(dev)->name, "macsmc-power");
}

/*
 * The port already holds the SMC device lock. Pin the bound child before
 * looking up its devm-managed supply. Keep the reservation across the whole
 * cable routing sequence, including acknowledgement-only trials and errors.
 * The worker may withdraw a grant at any time without ending ownership.
 */
struct power_supply *macsmc_pd_acquire(struct apple_smc *smc)
{
	struct device *dev = device_find_child(smc->dev, NULL, macsmc_pd_match_child);
	struct macsmc_power *power;
	int ret = -EBUSY;

	if (!dev)
		return ERR_PTR(-ENODEV);
	if (!device_trylock(dev))
		goto put;
	if (!device_is_bound(dev) || dev->driver != &macsmc_power_driver.driver) {
		ret = -ENODEV;
		goto unlock;
	}
	power = dev_get_drvdata(dev);
	if (!power || power->smc != smc || !power->has_ccg2 || !power->ac) {
		ret = -ENODEV;
		goto unlock;
	}
	scoped_guard(mutex, &power->d1_lock) {
		if (power->d1_pd_owned || power->d1_stopping || power->d1_suspended ||
		    power->d1_withdraw || power->d1_ma != MACSMC_D1_DEFAULT_MA ||
		    power->d1_host_ma || power->d1_source_ma)
			goto unlock;
		power->d1_pd_owned = true;
	}
	return power->ac;
unlock:
	device_unlock(dev);
put:
	put_device(dev);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(macsmc_pd_acquire);

int macsmc_pd_finish(struct power_supply *ac)
{
	struct macsmc_power *power = power_supply_get_drvdata(ac);
	struct device *dev = power->dev;
	int ret;

	device_lock_assert(dev);
	scoped_guard(mutex, &power->d1_lock) {
		ret = macsmc_ac_restore_default(power);
		power->d1_pd_owned = false;
	}
	device_unlock(dev);
	put_device(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(macsmc_pd_finish);

static int macsmc_pd_battery(struct macsmc_power *power, struct macsmc_pd_budget_input *s)
{
	union power_supply_propval val;
	int ret;

	if (!power->batt)
		return -ENODEV;
	ret = power_supply_get_property(power->batt, POWER_SUPPLY_PROP_TEMP, &val);
	if (ret)
		return ret;
	s->temp = val.intval;
	ret = power_supply_get_property(power->batt, POWER_SUPPLY_PROP_CAPACITY, &val);
	if (ret)
		return ret;
	s->soc = val.intval;
	ret = power_supply_get_property(power->batt, POWER_SUPPLY_PROP_HEALTH, &val);
	if (ret)
		return ret;
	s->health_good = val.intval == POWER_SUPPLY_HEALTH_GOOD;
	ret = power_supply_get_property(power->batt, POWER_SUPPLY_PROP_STATUS, &val);
	if (ret)
		return ret;
	s->charging = val.intval == POWER_SUPPLY_STATUS_CHARGING;
	return 0;
}

static int macsmc_pd_load(struct macsmc_power *power, struct macsmc_pd_budget_input *s)
{
	struct apple_smc *smc = power->smc;
	u8 ack;

	if (apple_smc_read_u32(smc, SMC_KEY(CHIS), &s->chis) ||
	    apple_smc_read_u32(smc, SMC_KEY(CH0R), &s->ch0r) ||
	    apple_smc_read_u32(smc, SMC_KEY(D1AR), &s->d1ar) ||
	    apple_smc_read_u32(smc, SMC_KEY(D1IR), &s->d1ir) ||
	    apple_smc_read_u32(smc, SMC_KEY(D1VR), &s->d1vr) ||
	    apple_smc_read_u32(smc, SMC_KEY(D1SM), &s->d1sm) ||
	    apple_smc_read_u32(smc, SMC_KEY(CHI1), &s->chi1) ||
	    apple_smc_read_u64(smc, SMC_KEY(VQ0u), &s->vq0u[0]) ||
	    apple_smc_read_u64(smc, SMC_KEY(IQ0u), &s->iq0u) ||
	    apple_smc_read_u64(smc, SMC_KEY(VQ0u), &s->vq0u[1]) ||
	    apple_smc_read_u8(smc, SMC_KEY(D1SX), &ack))
		return -EIO;
	return ack ? -ESTALE : 0;
}

int macsmc_pd_session(struct power_supply *ac, struct apple_smc *smc,
		      struct macsmc_pd_budget_input *s, enum macsmc_pd_step step)
{
	struct ccg2_menu first = {}, second = {};
	struct macsmc_power *power;
	struct ccg2_events events;
	bool active, changed = false;
	int ret;
	u32 ma;

	if (!ac || !s || !ac->desc || ac->desc->get_property != macsmc_ac_get_property)
		return -EINVAL;
	power = power_supply_get_drvdata(ac);
	if (!power || power->ac != ac || power->smc != smc || !power->has_ccg2)
		return -ENODEV;
	device_lock_assert(power->dev);
	mutex_lock(&power->d1_lock);
	active = !!power->d1_pd_generation;
	if (!power->d1_pd_owned || power->d1_stopping || power->d1_suspended ||
	    power->d1_withdraw) {
		ret = -EBUSY;
		goto out;
	}
	scoped_guard(spinlock, &power->pd_lock)
		events = power->pd;
	if (step == MACSMC_PD_CAPTURE) {
		ret = -ESTALE;
		if (!active && !power->d1_host_ma && !power->d1_source_ma &&
		    events.selected && !events.index && events.count == 1 &&
		    power->d1_pd_last != events.generation &&
		    !events.vbus_off && events.generation && s->opt_in) {
			power->d1_pd_pending = events.generation;
			power->d1_pd_last = events.generation;
			power->d1_pd_until = jiffies + msecs_to_jiffies(3000);
			mod_delayed_work(system_dfl_wq, &power->ac_work, msecs_to_jiffies(3000));
			s->generation = events.generation;
			ret = 0;
		}
		goto out;
	}
	if (!s->generation || (active && s->generation != power->d1_pd_generation)) {
		ret = -ESTALE;
		goto out;
	}
	if (step == MACSMC_PD_RELEASE) {
		ret = 0;
		if (power->d1_pd_pending == s->generation)
			power->d1_pd_pending = 0;
		if (!active)
			goto out;
		goto withdraw;
	}
	ret = -ESTALE;
	if (!active) {
		if (s->generation != power->d1_pd_pending)
			goto out;
		power->d1_pd_pending = 0;
	}
	if (step != (active ? MACSMC_PD_REFRESH : MACSMC_PD_START) ||
	    time_after_eq(jiffies, power->d1_pd_until) ||
	    events.generation != s->generation)
		goto reject;
	s->host_ma = power->d1_host_ma;
	s->source_ma = power->d1_source_ma;
	ret = macsmc_read_menu(smc, &first);
	if (!ret)
		ret = macsmc_pd_battery(power, s);
	if (!ret)
		ret = macsmc_pd_load(power, s);
	if (!ret)
		ret = macsmc_read_menu(smc, &second);
	if (ret)
		goto reject;
	ret = -ESTALE;
	if (memcmp(&first, &second, offsetofend(struct ccg2_menu, index)) ||
	    time_after_eq(jiffies, power->d1_pd_until) ||
	    !macsmc_pd_current(power, s->generation))
		goto reject;
	if (active) {
		if (!macsmc_pd_budget_refresh(&events, &first, s) ||
		    time_after_eq(jiffies, power->d1_pd_until))
			goto withdraw;
	} else {
		ma = macsmc_pd_budget_ma(&events, &first, s);
		if (!ma || ma > MACSMC_D1_MAX_MA || power->d1_ma != MACSMC_D1_DEFAULT_MA)
			goto out;
		power->d1_pd_generation = s->generation;
		ret = macsmc_ac_set_d1_limit(power, ma);
		if (!ret && time_after_eq(jiffies, power->d1_pd_until))
			ret = -ESTALE;
		if (ret)
			goto withdraw;
		changed = true;
	}
	power->d1_pd_until = jiffies + msecs_to_jiffies(600);
	mod_delayed_work(system_dfl_wq, &power->ac_work, msecs_to_jiffies(100));
	if (!macsmc_pd_current(power, s->generation)) {
		ret = -ESTALE;
		goto withdraw;
	}
	ret = 0;
	goto out;
reject:
	if (!active)
		goto out;
withdraw:
	changed = true;
	if (macsmc_ac_restore_default(power))
		ret = -EIO;
out:
	mutex_unlock(&power->d1_lock);
	if (changed)
		power_supply_changed(ac);
	return ret;
}
EXPORT_SYMBOL_GPL(macsmc_pd_session);
#endif

static int macsmc_ac_property_is_writeable(struct power_supply *psy,
					   enum power_supply_property psp)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);

	return power->has_d1no &&
	       (psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
		psp == POWER_SUPPLY_PROP_CURRENT_MAX);
}

/*
 * Ends the offers once the input is gone. It runs on SMC charger events and,
 * because not every firmware is known to send one on unplug, every
 * MACSMC_D1_POLL_MS while the limit is above the default.
 */
static void macsmc_ac_work(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(to_delayed_work(wrk),
						  struct macsmc_power, ac_work);
	u32 chis;

	scoped_guard(mutex, &power->d1_lock) {
		if (power->d1_stopping || power->d1_suspended)
			return;
		if (power->d1_pd_pending) {
			if (time_after_eq(jiffies, power->d1_pd_until) ||
			    !macsmc_pd_current(power, power->d1_pd_pending))
				power->d1_pd_pending = 0;
			else
				queue_delayed_work(system_dfl_wq, &power->ac_work,
						   msecs_to_jiffies(100));
		}
		if (power->d1_ma == MACSMC_D1_DEFAULT_MA && !power->d1_withdraw)
			return;
		if (power->d1_pd_generation) {
			if (!power->d1_withdraw && time_before(jiffies, power->d1_pd_until) &&
			    macsmc_pd_current(power, power->d1_pd_generation) &&
			    !apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &chis) && chis == 1 &&
			    time_before(jiffies, power->d1_pd_until) &&
			    macsmc_pd_current(power, power->d1_pd_generation)) {
				queue_delayed_work(system_dfl_wq, &power->ac_work,
						   msecs_to_jiffies(100));
				return;
			}
		} else if (!power->d1_withdraw &&
		    !apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &chis) && chis) {
			queue_delayed_work(system_dfl_wq, &power->ac_work,
					   msecs_to_jiffies(MACSMC_D1_POLL_MS));
			return;
		}
		if (macsmc_ac_restore_default(power))
			return;
	}

	if (power->ac)
		power_supply_changed(power->ac);
}

static const struct power_supply_desc macsmc_ac_desc_template = {
	.name			= "macsmc-ac",
	.type			= POWER_SUPPLY_TYPE_MAINS,
	.get_property		= macsmc_ac_get_property,
};

static void macsmc_power_critical_work(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(wrk, struct macsmc_power, critical_work);
	u16 bitv, b0av;
	u32 bcf0;

	if (!power->batt)
		return;

	/*
	 * Avoid duplicate atempts at emergency shutdown
	 */
	if (power->emergency_shutdown_triggered || system_state > SYSTEM_RUNNING)
		return;

	/*
	 * EMERGENCY: Check voltage vs design minimum.
	 * If we are below BITV, the battery is physically exhausted.
	 * We must shut down NOW to protect the filesystem.
	 */
	if (apple_smc_read_u16(power->smc, SMC_KEY(BITV), &bitv) >= 0 &&
	    apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &b0av) >= 0 &&
	    b0av < bitv) {
		power->emergency_shutdown_triggered = true;
		dev_emerg(power->dev,
			  "Battery voltage (%d mV) below design minimum (%d mV)! Emergency shutdown.\n",
			  b0av, bitv);

		/*
		 * Shutdown is now imminent. Kick userspace again and give it some
		 * brief time to (hopefully) flush what's needed, before forcing.
		 */
		hw_protection_trigger("Battery voltage below design minimum", 1500);
	}

	/*
	 * Avoid duplicate attempts at orderly shutdown.
	 * Voltage check is above this as we may want to
	 * "upgrade" an orderly shutdown to a critical power
	 * off if voltage drops.
	 */
	if (power->orderly_shutdown_triggered || system_state > SYSTEM_RUNNING)
		return;

	/*
	 * Check if SMC flagged the battery as empty.
	 * We trigger a graceful shutdown to let the OS save data.
	 */
	if (macsmc_battery_read_bcf0(power, &bcf0) == 0 && bcf0 != 0) {
		power->orderly_shutdown_triggered = true;
		dev_crit(power->dev, "Battery critical (empty flag set). Triggering orderly shutdown.\n");
		orderly_poweroff(true);
	}
}

static int macsmc_power_event(struct notifier_block *nb, unsigned long event, void *data)
{
	struct macsmc_power *power = container_of(nb, struct macsmc_power, nb);

	if (power->has_ccg2) {
		bool changed;

		scoped_guard(spinlock, &power->pd_lock) {
			u32 old = power->pd.generation;

			ccg2_notify(&power->pd, event);
			changed = old != power->pd.generation;
		}
		if (changed)
			mod_delayed_work(system_dfl_wq, &power->ac_work, 0);
	}

	/*
	 * SMC Event IDs are correlated to physical events (e.g. charger
	 * connect/disconnect) but the exact meaning of each ID is predicted.
	 * 0x71... indicates power/battery events.
	 */
	if ((event & 0xffffff00) == 0x71010100 || /* Charger status change */
	    (event & 0xffffff00) == 0x71010200 || /* Wireless charger status change */
	    (event & 0xffff0000) == 0x71060000 || /* Port charge state change */
	    (event & 0xffff0000) == 0x71070000 || /* Charging coil state change */
	    (event & 0xffff0000) == 0x71130000) { /* Connector insert/remove event */
		/* The SMC is busy delivering this event: write from a work */
		if (power->has_d1no)
			mod_delayed_work(system_dfl_wq, &power->ac_work, 0);
		if (power->batt)
			power_supply_changed(power->batt);
		if (power->ac)
			power_supply_changed(power->ac);
		return NOTIFY_OK;
	} else if (event == 0x71020000) {
		/* Critical battery warning */
		if (power->batt)
			schedule_work(&power->critical_work);
		return NOTIFY_OK;
	}

	return NOTIFY_DONE;
}

static int macsmc_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config psy_cfg = {};
	struct apple_smc_key_info info;
	struct macsmc_power *power;
	bool has_battery = false;
	bool has_ac_adapter = false;
	bool has_ac_i;
	int ret = -ENODEV;
	bool flag;
	u16 vu16;
	u32 val32;
	enum power_supply_property *props;
	size_t nprops;

	if (!smc)
		return -ENODEV;

	power = devm_kzalloc_obj(dev, *power);
	if (!power)
		return -ENOMEM;

	power->dev = dev;
	power->smc = smc;
	dev_set_drvdata(dev, power);

	INIT_WORK(&power->critical_work, macsmc_power_critical_work);
	ret = devm_work_autocancel(dev, &power->critical_work, macsmc_power_critical_work);
	if (ret)
		return ret;

	/*
	 * Check for battery presence.
	 * B0AV is a fundamental key.
	 */
	if (apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &vu16) == 0 &&
	    macsmc_battery_get_status(power) > POWER_SUPPLY_STATUS_UNKNOWN)
		has_battery = true;

	/*
	 * Check for AC adapter presence.
	 * CHIS is a fundamental key.
	 */
	if (apple_smc_key_exists(smc, SMC_KEY(CHIS)))
		has_ac_adapter = true;

	if (!has_battery && !has_ac_adapter)
		return -ENODEV;

	if (has_battery) {
		power->batt_desc = macsmc_battery_desc_template;
		props = devm_kzalloc_objs(dev, enum power_supply_property,
					  MACSMC_MAX_BATT_PROPS);
		if (!props)
			return -ENOMEM;

		nprops = 0;

		/* Fundamental properties */
		props[nprops++] = POWER_SUPPLY_PROP_STATUS;
		props[nprops++] = POWER_SUPPLY_PROP_PRESENT;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CURRENT_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_POWER_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CAPACITY;
		props[nprops++] = POWER_SUPPLY_PROP_CAPACITY_LEVEL;
		props[nprops++] = POWER_SUPPLY_PROP_TEMP;
		props[nprops++] = POWER_SUPPLY_PROP_CYCLE_COUNT;
		props[nprops++] = POWER_SUPPLY_PROP_SCOPE;
		props[nprops++] = POWER_SUPPLY_PROP_SERIAL_NUMBER;

		/* Extended properties usually present */
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_COUNTER;

		/* Detect features based on key availability */
		if (apple_smc_key_exists(smc, SMC_KEY(B0TE))) /* A11 iOS 15.0+ */
			props[nprops++] = POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW;
		if (apple_smc_key_exists(smc, SMC_KEY(B0TF))) /* Unavailable on A11 */
			props[nprops++] = POWER_SUPPLY_PROP_TIME_TO_FULL_NOW;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RC))) /* Unavailable on A11 */
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RI))) /* Unavailable on A11 */
			props[nprops++] = POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RV))) /* Unavailable on A11 */
			props[nprops++] = POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE;
		if (apple_smc_key_exists(smc, SMC_KEY(BBAD))) /* A11 iOS 14.0+ */
			props[nprops++] = POWER_SUPPLY_PROP_HEALTH;
		if (apple_smc_key_exists(smc, SMC_KEY(BITV))) /* Unavailable on A11 */
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN;
		if (apple_smc_key_exists(smc, SMC_KEY(BVVN))) /* A11 iOS 14.0+ */
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN;
		if (apple_smc_key_exists(smc, SMC_KEY(BMDN))) /* Unavailable on A11 */
			power->has_bmdn = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CHTE)))
			power->has_chte = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CH0C)))
			power->has_ch0c = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CH0I)))
			power->has_ch0i = true;

		ret = apple_smc_get_key_info(power->smc, SMC_KEY(BCF0), &info);
		if (ret) {
			dev_err(&pdev->dev, "Failed to determine BCF0 key size\n");
			return ret;
		}
		if (info.size == 1)
			power->fw_ge_27 = true;
		else if (info.size == 4)
			power->fw_ge_27 = false;
		else {
			dev_err(&pdev->dev, "Unexpected BCF0 key size %d\n", info.size);
			return -EIO;
		}

		/*
		 * Older Mac SMC firmware passes B0RM through big-endian. The
		 * T8015 SMC keeps a 4-byte BCF0 but sends B0RM as a native ui16,
		 * like B0FC.
		 */
		power->b0rm_swapped = !power->fw_ge_27 &&
			!of_device_is_compatible(dev->parent->of_node, "apple,t8015-smc");
		/*
		 * Firmware does not always follow BCF0: the A12 iPhones' SMC has
		 * a 4 byte BCF0 and a little-endian B0RM. Where the keys read,
		 * take the order that lands closer to BUIC percent of B0FC.
		 */
		{
			u16 rm, fc;
			u8 uic;

			if (apple_smc_read_u16(smc, SMC_KEY(B0RM), &rm) >= 0 &&
			    apple_smc_read_u16(smc, SMC_KEY(B0FC), &fc) >= 0 &&
			    apple_smc_read_u8(smc, SMC_KEY(BUIC), &uic) >= 0 && fc && uic) {
				int want = fc * uic / 100;

				power->b0rm_swapped = abs((int)swab16(rm) - want) < abs((int)rm - want);
			}
		}

		/* B0AP changed from si16 to si32 in iOS 15.0 so detect it here */
		ret = apple_smc_get_key_info(smc, SMC_KEY(B0AP), &info);
		if (!ret)
			power->b0ap_type = info.type_code;

		/* Reset "Optimised Battery Charging" flags to default state */
		if (power->has_chte)
			apple_smc_write_u32(smc, SMC_KEY(CHTE), 0);
		else if (power->has_ch0c)
			apple_smc_write_u8(smc, SMC_KEY(CH0C), 0);

		if (power->has_ch0i)
			apple_smc_write_u8(smc, SMC_KEY(CH0I), 0);

		apple_smc_write_u8(smc, SMC_KEY(CH0K), 0);
		apple_smc_write_u8(smc, SMC_KEY(CH0B), 0);

		/* Configure charge behaviour if supported */
		if (power->has_ch0i || power->has_ch0c || power->has_chte) {
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;

			power->batt_desc.charge_behaviours =
				BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);

			if (power->has_ch0i)
				power->batt_desc.charge_behaviours |=
					BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);

			if (power->has_chte || power->has_ch0c)
				power->batt_desc.charge_behaviours |=
					BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
		}

		/* Detect charge limit method (CHWA vs CHLS) */
		if (apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag) == 0)
			power->has_chwa = true;
		else if (apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16) >= 0)
			power->has_chls = true;

		/* Fetch identity strings */
		if (power->has_bmdn) {
			apple_smc_read(smc, SMC_KEY(BMDN), power->model_name,
				       sizeof(power->model_name) - 1);

			props[nprops++] = POWER_SUPPLY_PROP_MODEL_NAME;
		}
		/* BMDT is 4 byte in Apple A11 and is of an unknown format */
		ret = apple_smc_get_key_info(smc, SMC_KEY(BMDT), &info);
		if (!ret && info.size == BMDT_SUPPORTED_LEN) {
			apple_smc_read(smc, SMC_KEY(BMDT), power->mfg_date,
				       sizeof(power->mfg_date) - 1);

			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_YEAR;
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_MONTH;
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_DAY;
		}

		/*
		 * On Apple A11, iOS 16 reading more than 0x80 bytes from SMC
		 * SRAM causes SError so check the key size first.
		 */
		ret = apple_smc_get_key_info(smc, SMC_KEY(BMSN), &info);
		if (!ret) {
			apple_smc_read(smc, SMC_KEY(BMSN), power->serial_number,
				       min(info.size, sizeof(power->serial_number) - 1));
		}

		if (nprops > MACSMC_MAX_BATT_PROPS)
			return -ENOMEM;

		power->batt_desc.properties = props;
		power->batt_desc.num_properties = nprops;

		apple_smc_read_u8(power->smc, SMC_KEY(BNCB), &power->num_cells);
		power->nominal_voltage_mv = MACSMC_NOMINAL_CELL_VOLTAGE_MV * power->num_cells;

		/* Enable critical shutdown notifications by reading status once */
		macsmc_battery_read_bcf0(power, &val32);

		psy_cfg.drv_data = power;
		power->batt = devm_power_supply_register(dev, &power->batt_desc, &psy_cfg);
		if (IS_ERR(power->batt)) {
			dev_err_probe(dev, PTR_ERR(power->batt),
				      "Failed to register battery\n");
			/* Don't return failure yet; try AC registration first */
			power->batt = NULL;
		}
	}

	if (has_ac_adapter) {
		power->ac_desc = macsmc_ac_desc_template;
		props = devm_kzalloc_objs(dev, enum power_supply_property,
					  MACSMC_MAX_AC_PROPS);
		if (!props)
			return -ENOMEM;

		nprops = 0;

		/* Online status is fundamental */
		props[nprops++] = POWER_SUPPLY_PROP_ONLINE;

		/* Input power limits are usually available */
		if (apple_smc_key_exists(power->smc, SMC_KEY(ACPW)))
			props[nprops++] = POWER_SUPPLY_PROP_INPUT_POWER_LIMIT;
		if (apple_smc_key_exists(power->smc, SMC_KEY(IQ1u)))
			power->has_iq1u = true;

		/* macOS 15.4+ firmware dropped legacy AC keys (AC-n, AC-i) */
		has_ac_i = apple_smc_read_u16(power->smc, SMC_KEY(AC-n), &vu16) >= 0;
		if (has_ac_i) {
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
			props[nprops++] = POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
		}

		/*
		 * On T8015 and T8020, AC requires manual configuration. There
		 * is a D2* version of keys with the seemingly same effect.
		 */
		if (apple_smc_key_exists(power->smc, SMC_KEY(D1NO))) {
			power->has_d1no = true;

			ret = devm_mutex_init(dev, &power->d1_lock);
			if (ret)
				return ret;
			ret = devm_delayed_work_autocancel(dev, &power->ac_work,
							   macsmc_ac_work);
			if (ret)
				return ret;

			/* Lightning charging needs this initial setting. Defer
			 * retries until the supply pointer is ready for the work.
			 */
			scoped_guard(mutex, &power->d1_lock)
				macsmc_ac_set_d1_limit(power, MACSMC_D1_DEFAULT_MA);

			if (!has_ac_i)
				props[nprops++] = POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
			props[nprops++] = POWER_SUPPLY_PROP_CURRENT_MAX;
			power->ac_desc.set_property = macsmc_ac_set_property;
			power->ac_desc.property_is_writeable = macsmc_ac_property_is_writeable;
		}

		if (nprops > MACSMC_MAX_AC_PROPS)
			return -ENOMEM;

		power->ac_desc.properties = props;
		power->ac_desc.num_properties = nprops;

		psy_cfg.drv_data = power;
		power->ac = devm_power_supply_register(dev, &power->ac_desc, &psy_cfg);
		if (IS_ERR(power->ac)) {
			dev_err_probe(dev, PTR_ERR(power->ac),
				      "Failed to register AC adapter\n");
			power->ac = NULL;
		}
	}

	/* Final check: did we register anything? */
	if (!power->batt && !power->ac)
		return -ENODEV;

	if (power->has_d1no) {
		guard(mutex)(&power->d1_lock);

		if (power->d1_withdraw)
			queue_delayed_work(system_dfl_wq, &power->ac_work,
					   msecs_to_jiffies(MACSMC_D1_POLL_MS));
	}

	if (power->has_d1no && macsmc_pd_supported(smc) &&
	    macsmc_has_pd_menu(smc)) {
		spin_lock_init(&power->pd_lock);
		power->has_ccg2 = true;
	}

	power->nb.notifier_call = macsmc_power_event;
	blocking_notifier_chain_register(&smc->event_handlers, &power->nb);
	if (power->has_ccg2)
		power->pd_file = debugfs_create_file("macsmc-lightning-pd", 0400, NULL,
						     power, &macsmc_pd_fops);

	return 0;
}

static void macsmc_power_shutdown(struct platform_device *pdev)
{
	struct macsmc_power *power = dev_get_drvdata(&pdev->dev);

	if (!power->has_d1no)
		return;

	/*
	 * Refuse offers while the supply is still registered. Once the
	 * worker is gone we can only retry synchronously, before SMC teardown.
	 */
	scoped_guard(mutex, &power->d1_lock) {
		if (power->d1_stopping)
			return;
		power->d1_stopping = true;
		if (macsmc_ac_restore_default(power) && macsmc_ac_restore_default(power))
			dev_err(power->dev, "Could not restore the default Lightning input limit\n");
	}
	disable_delayed_work_sync(&power->ac_work);
}

static void macsmc_power_remove(struct platform_device *pdev)
{
	struct macsmc_power *power = dev_get_drvdata(&pdev->dev);

	debugfs_remove(power->pd_file);
	blocking_notifier_chain_unregister(&power->smc->event_handlers, &power->nb);
	macsmc_power_shutdown(pdev);
}

/* Sleep can hide a change of source. Keep offers blocked until resume. */
static int macsmc_power_suspend(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);
	int ret;

	if (power->has_ccg2) {
		guard(spinlock)(&power->pd_lock);
		ccg2_forget(&power->pd);
	}

	if (power->has_d1no) {
		guard(mutex)(&power->d1_lock);

		ret = macsmc_ac_restore_default(power);
		if (ret)
			return ret;
		power->d1_suspended = true;
	}

	return 0;
}

static int macsmc_power_resume(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);

	if (power->has_d1no) {
		guard(mutex)(&power->d1_lock);

		power->d1_suspended = false;
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(macsmc_power_pm_ops, macsmc_power_suspend, macsmc_power_resume);

static const struct platform_device_id macsmc_power_id[] = {
	{ .name = "macsmc-power" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(platform, macsmc_power_id);

static struct platform_driver macsmc_power_driver = {
	.driver = {
		.name = "macsmc-power",
		.pm = pm_sleep_ptr(&macsmc_power_pm_ops),
	},
	.id_table = macsmc_power_id,
	.probe = macsmc_power_probe,
	.remove = macsmc_power_remove,
	.shutdown = macsmc_power_shutdown,
};
module_platform_driver(macsmc_power_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC battery and power management driver");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("Michael Reeves <michael.reeves077@gmail.com>");

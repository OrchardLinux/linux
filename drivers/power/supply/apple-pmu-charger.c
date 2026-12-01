// SPDX-License-Identifier: GPL-2.0
/*
 * USB charging on the Dialog PMUs of the iPad mini 1 (D1946) and the
 * iPhone 5 (D1972).
 *
 * D1946 (iPad mini 1): the USB input current limit, register 0x3d.
 *
 * iBEC hands over with 0x3d at 0x02, about 100 mA, and nothing in Linux used
 * to raise it, so the iPad drained on any cable -- measured -386 mA on a
 * host port and -388 mA on a wall charger that charges iOS at +1082 mA.
 * The charger itself is already on: 0x3f and the temperature bands
 * 0x4b..0x53 are left as iBoot set them, and so is the input-suspend pair
 * 0x1b bit 2 / 0x1c bit 7.  This driver only moves the input limit, the
 * way iBEC's own apply step does it (0x9ff0c540 in the 12H321 iBEC):
 *
 *   code = (8 * mA - 600) / 100, then iBEC's correction: below 0x49 as is,
 *   0x49..0x4a -> 0x48, 0x4b..0x6e -> -2, 0x6f..0x72 -> 0x6e, 0x73 and up
 *   -> -4; under 100 mA it is 0x02, and nothing goes above 2100 mA.
 *
 *   Upwards it ramps, 8 codes every 10 ms.  If 0x3d then reads back 0x02
 *   the PMU has dropped the limit itself because VBUS sagged; iBEC and
 *   iOS (AppleD1946PMUPowerSource::handleInterrupt) both treat that as
 *   "this source cannot give more" and back off 8 codes.  So does this.
 *
 * Online is 0x0a bit 6: 0x6b plugged, 0x03 or 0x23 not.  The target is
 * 1000 mA; a source that cannot give it sags, and the limit then stays 8
 * codes under where it sagged until the cable comes out.  Above 45 C on the
 * battery gauge (or with no reading) it drops to 100 mA until below 40 C.
 * 0x3d is the only register written on the D1946.
 *
 * D1972 (iPhone 5): iOS 8.4.1 (12H321) splits the job between
 * AppleD1972PMUPowerSource (AppleDialogPMU kext) and AppleARMPMUCharger /
 * AppleARMPMUPowerSource (AppleARMPlatform kext).  This file does what they
 * do; the addresses are in that kernelcache.
 *
 *  - Input current limit, register 0x3f (setInputCurrentLimit, 0x80d1526c):
 *    a read-modify-write of 0x1b bit 2 (input suspend: set below 70 mA,
 *    cleared otherwise; 0x80d153a8), then 0x3f = (mA - 70) / 10, 0xff from
 *    2620 mA.  Before that the request is corrected by the unit's
 *    usb-input-limit-calibration from the ADT's /charger node (0x80d152c8,
 *    three 16.16 mA words: what 100, 500 and 1000 mA measured), at most
 *    +-15%.
 *  - What is asked for: the source's rating, capped by usb-input-limit-max
 *    (no such property on the N42: 1000 mA; 0x804cd2b4).  iOS rates a
 *    standard host 100 mA until the USB stack configures (then what the
 *    host granted), a CDP 1500 mA, a DCP what it measures and an Apple
 *    brick by its ID (500/1000/1000/2100/2400 mA, 0x804cd128); all of the
 *    chargers end at the 1000 mA cap.  Linux sees none of that yet, so the
 *    request is the cap; a host that cannot give it sags (below).
 *  - Ramp (0x804c9858 with the step 0x80d15488): 100 mA steps, each one
 *    after 0.1 ms per mA of the previous step (10 ms), rounded up to 10 mA.
 *    From nothing it first sets 100 mA, then ramps.
 *  - Sag (0x80d150e4, 0x804c7b8c, 0x804c7c50): the PMU drops 0x3f to 0x03
 *    when VBUS sags.  If 0x0f bit 0 is set, the last code was 0x0d or more
 *    and 0x3f reads 0x03 within 500 ms of a step, iOS caps the source 100 mA
 *    under the step ("limiting USB input current to %lu mA") for 300 s,
 *    and drops the cap when the cable goes (0x804c8eb4).
 *  - Charge current, register 0x43, 30 mA/LSB (0x80d151d4): the charge
 *    limit, never above what 0x43 held at start (0x80d15000: 0x1e, 900 mA
 *    on the N42).  The limit is charge-limits[AppleChargeRateLimitIndex]
 *    (ADT /charger <900 570 420 270>; the index is thermal policy from
 *    userspace, here charge_control_limit), lowered by a ChargeTable when
 *    one is supplied (0x804c8f80) -- the N42 has none.  0x45 bits 5:0 x 30
 *    is the charge current in use (0x80d15234; iOS "ChargerConfiguration").
 *  - Charge end and charge timer (0x804ca78c, every 60 s update): with the
 *    cable in and the gauge not charging, 0x0b bit 3 (done) below 95% and
 *    within 15 h of attach sets 0x1b bit 2 and re-evaluates the source
 *    (0x80d15760); what clears the bit again in iOS was not found, here
 *    the input limit is re-applied after 100 ms; 0x0f bit 5 (timer expired) for 300 s, below 90% (or
 *    below 95% within 15 h), restarts the timer by writing 0x46 & 0x08 and
 *    then 0x46 back (0x80d15714).
 *  - 0x0b bit 4 is the PMU's own battery-temperature verdict
 *    ("HighOrLowTemperature", 0x80d15684); iOS only reports it.
 *
 * Only on Linux: no PMU interrupt reaches this driver, so it polls status
 * 0x0a..0x11 (the block iOS reads, 0x80d10c98) once a second, every 100 ms
 * inside a sag window.  A drop to 0x03 outside the window re-ramps from
 * 100 mA, with the window applying to each new step.  And the gauge guard:
 * a battery reading above 45 C, outside -20..70 C or missing sets the charge
 * limit to 0 (the action a ChargeTable takes outside its range) until three
 * readings in a row are under 40 C.  iOS never writes 0x43 = 0 on this unit,
 * so what code 0 does in the PMU is unverified.  The guard is checked every
 * poll; the charge current is rewritten when it flips.
 *
 * Common rules:
 *  - Nothing is written until armed (module parameter, default off); until
 *    then the driver logs what it would set.  Disarming puts back what it
 *    found at probe.
 *  - pmu_chg_write() refuses every register outside the chip's list (D1946:
 *    0x3d; D1972: 0x3f, 0x43, 0x46 and only bit 2 of 0x1b).  The event
 *    registers 0x01..0x09, which clear on read, are never read.
 */
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/apple-pmu-i2c.h>

#define PMU_STATUS0		0x0a	/* bit 6: VBUS there */
#define PMU_STATUS0_VBUS	BIT(6)
#define PMU_INSUSP0		0x1b	/* bit 2: input suspend */
#define PMU_INSUSP1		0x1c	/* bit 7: input suspend */
#define PMU_ICHG		0x3f	/* charge current setting */

#define ILIM_STEP_MS		10
#define ILIM_HARD_MAX_MA	2100
#define ILIM_DEFAULT_MA		1000

#define POLL_MS			1000
#define HOT_DECI_C		450
#define COOL_DECI_C		400

/* D1972 gauge guard: outside -20..+70 C is no reading; three cool readings leave it. */
#define GUARD_MIN_DECI_C	(-200)
#define GUARD_MAX_DECI_C	700
#define COOL_SAMPLES		3

/* D1972 registers and status bits (status block 0x0a..0x11 = s[0..7]) */
#define D1972_SUSPEND		0x1b
#define D1972_SUSPEND_USB	BIT(2)
#define D1972_ILIM		0x3f
#define D1972_ICHG		0x43
#define D1972_ICHG_NOW		0x45
#define D1972_CHG_TIMER		0x46
#define D1972_NSTATUS		8
#define D1972_S0_VBUS		BIT(6)	/* s[0] = 0x0a */
#define D1972_S1_CHARGING	(BIT(1) | BIT(2))	/* s[1] = 0x0b */
#define D1972_S1_CHG_END	BIT(3)
#define D1972_S1_TEMP		BIT(4)
#define D1972_S3_ILIM_REG	BIT(5)	/* s[3] = 0x0d */
#define D1972_S5_ILIM_ACT	BIT(0)	/* s[5] = 0x0f */
#define D1972_S5_CHG_TO		BIT(5)

#define D1972_ILIM_MAX_MA	2620	/* 0x80d15480 */
#define D1972_ILIM_SAGGED	0x03
#define D1972_SAG_MIN_CODE	0x0d
#define D1972_ICHG_LSB_MA	30
#define D1972_ICHG_MASK		0x3f
#define D1972_SAG_WINDOW_MS	500
#define D1972_BACKOFF_S		300
#define D1972_UPDATE_S		60
#define D1972_DEBOUNCE_MS	100
#define D1972_SAG_POLL_MS	100
#define D1972_TO_HOLD_S		300
#define D1972_RECHARGE_S	54000

struct pmu_chg_chip {
	const char *name;
	u8 status_reg;
	u8 vbus_mask;
	u8 ilim_reg;
	u8 min_code;		/* < 100 mA; also the PMU's own VBUS-sag drop value */
	u8 ramp_step;		/* codes per ramp step (~100 mA) */
	unsigned int max_ma;
	u8 (*ma_to_code)(unsigned int ma);
	unsigned int (*code_to_ma)(u8 code);
	bool ios_policy;	/* D1972: AppleD1972PMUPowerSource + AppleARMPMUCharger */
};

/* D1946: iBEC's encoding, 0x9ff0c618..0x9ff0c662 (register 0x3d) */
static u8 d1946_ma_to_code(unsigned int ma)
{
	unsigned int code;

	ma = min_t(unsigned int, ma, ILIM_HARD_MAX_MA);
	if (ma < 100)
		return 0x02;
	code = (8 * ma - 600) / 100;
	if (code >= 0x73)
		return code - 4;
	if (code > 0x6e)
		return 0x6e;
	if (code >= 0x4b)
		return code - 2;
	if (code > 0x48)
		return 0x48;
	return code;
}

static unsigned int d1946_code_to_ma(u8 code)
{
	return code <= 0x02 ? 100 : (code * 100 + 600) / 8;
}

/* D1972 register 0x3f: (mA - 70) / 10, so a code is 70 + 10 * code mA. */
static unsigned int d1972_code_to_ma(u8 code)
{
	return 70 + code * 10;
}

static const struct pmu_chg_chip pmu_chg_d1946 = {
	.name       = "d1946",
	.status_reg = PMU_STATUS0,
	.vbus_mask  = PMU_STATUS0_VBUS,
	.ilim_reg   = 0x3d,
	.min_code   = 0x02,
	.ramp_step  = 8,
	.max_ma     = ILIM_HARD_MAX_MA,
	.ma_to_code = d1946_ma_to_code,
	.code_to_ma = d1946_code_to_ma,
};

static const struct pmu_chg_chip pmu_chg_d1972 = {
	.name       = "d1972",
	.status_reg = PMU_STATUS0,
	.vbus_mask  = D1972_S0_VBUS,
	.ilim_reg   = D1972_ILIM,
	.min_code   = D1972_ILIM_SAGGED,
	.max_ma     = D1972_ILIM_MAX_MA,
	.code_to_ma = d1972_code_to_ma,
	.ios_policy = true,
};

static bool d1972_armed;
module_param(d1972_armed, bool, 0644);
MODULE_PARM_DESC(d1972_armed, "enable D1972 charger writes (default off)");

static bool armed = true;
module_param(armed, bool, 0644);
MODULE_PARM_DESC(armed, "enable D1946 charger writes (default on)");

static int max_input_ma = ILIM_DEFAULT_MA;
module_param(max_input_ma, int, 0644);
MODULE_PARM_DESC(max_input_ma, "ceiling for input_current_limit, 100..2100 mA (default 1000)");

struct pmu_chg {
	struct device *dev;
	struct regmap *map;
	const struct pmu_chg_chip *chip;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;		/* everything below */
	unsigned int req_ma;		/* asked for: default or input_current_limit */
	u8 probe_code;			/* ILIM register as iBoot left it */
	u8 last_written;		/* 0 = nothing written while online */
	u8 ceiling;			/* D1946: after a sag, until unplugged; 0xff = none */
	bool online;
	bool was_armed;
	bool hot;
	u8 cool_samples;		/* D1972 gauge guard: cool readings in a row */
	u8 logged_code;			/* last "would set" logged, to say it once */

	/* D1972 */
	u32 cal[3];			/* usb-input-limit-calibration, 16.16 mA */
	bool has_cal;
	u32 limits[4];			/* charge-limits, mA */
	unsigned int nlimits;
	unsigned int limit_idx;		/* AppleChargeRateLimitIndex */
	unsigned int ilim_max_ma;	/* usb-input-limit-max */
	u8 ichg_cap;			/* 0x43 bits 5:0 at probe */
	u8 probe_ichg;			/* 0x43 at probe */
	bool probe_suspend;		/* 0x1b bit 2 at probe */
	u8 status[D1972_NSTATUS];	/* 0x0a..0x11 */
	unsigned int cur_ma;		/* input limit last set; 0 = none yet */
	unsigned int step_ma;		/* size of the last step */
	unsigned long step_at;		/* jiffies of the last set */
	unsigned int backoff_ma;	/* sag cap; 0 = none */
	unsigned long backoff_at;
	unsigned long attach_at;	/* 0 = no cable */
	unsigned long to_at;		/* charge timer seen expired; 0 = not */
	unsigned long update_at;	/* next charger update */
	bool update_now;
	u8 last_ilim;			/* last 0x3f written */
	u8 logged_ichg;
	unsigned int logged_ma;
	bool chg_end, chg_to, tfault;	/* last logged status */
};

static bool pmu_chg_armed(struct pmu_chg *c)
{
	return c->chip == &pmu_chg_d1972 ? READ_ONCE(d1972_armed) : READ_ONCE(armed);
}

static bool pmu_chg_writable(struct pmu_chg *c, unsigned int reg)
{
	if (reg == c->chip->ilim_reg)
		return true;
	return c->chip->ios_policy &&
	       (reg == D1972_ICHG || reg == D1972_CHG_TIMER);
}

static int pmu_chg_write(struct pmu_chg *c, unsigned int reg, u8 val)
{
	int ret;

	if (!pmu_chg_writable(c, reg)) {
		dev_err(c->dev, "refusing PMU write 0x%02x = 0x%02x\n", reg, val);
		return -EPERM;
	}
	ret = regmap_write(c->map, reg, val);
	if (!ret && reg == c->chip->ilim_reg)
		c->last_written = val;
	return ret;
}

static int pmu_chg_read(struct pmu_chg *c, unsigned int reg, u8 *val)
{
	unsigned int v;
	int ret = regmap_read(c->map, reg, &v);

	if (!ret)
		*val = v;
	return ret;
}

static void pmu_chg_log_vbus(struct pmu_chg *c, u8 ilim, bool is_armed)
{
	static const unsigned int regs[] = { PMU_INSUSP0, PMU_INSUSP1, PMU_ICHG };
	unsigned int i;
	int ret;
	u8 val;

	dev_info(c->dev, "VBUS on: 0x%02x = 0x%02x, %s\n", c->chip->ilim_reg, ilim,
		 is_armed ? "armed" : "disarmed");
	if (c->chip != &pmu_chg_d1946)
		return;
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = pmu_chg_read(c, regs[i], &val);
		if (ret)
			dev_warn(c->dev, "VBUS on: failed to read 0x%02x: %d\n",
				 regs[i], ret);
		else
			dev_info(c->dev, "VBUS on: 0x%02x = 0x%02x\n", regs[i], val);
	}
}

/* The only bit of 0x1b this driver touches: the USB input suspend. */
static int d1972_set_suspend(struct pmu_chg *c, bool suspend)
{
	return regmap_update_bits(c->map, D1972_SUSPEND, D1972_SUSPEND_USB,
				  suspend ? D1972_SUSPEND_USB : 0);
}

static void pmu_chg_sagged(struct pmu_chg *c, u8 at)
{
	c->ceiling = max_t(int, c->chip->min_code, at - c->chip->ramp_step);
	dev_warn(c->dev, "VBUS sagged at 0x%02x: limiting USB input current to %u mA until unplugged\n",
		 at, c->chip->code_to_ma(c->ceiling));
}

/* D1946: ramp ILIM from cur up to target, ramp_step codes every 10 ms, watching for a sag. */
static void pmu_chg_ramp(struct pmu_chg *c, u8 cur, u8 target)
{
	while (cur < target) {
		u8 next = min_t(int, cur + c->chip->ramp_step, target), rb;

		if (pmu_chg_write(c, c->chip->ilim_reg, next))
			return;
		msleep(ILIM_STEP_MS);
		if (pmu_chg_read(c, c->chip->ilim_reg, &rb))
			return;
		if (rb == c->chip->min_code && next > c->chip->min_code) {
			pmu_chg_sagged(c, next);
			if (c->ceiling < next)
				pmu_chg_write(c, c->chip->ilim_reg, c->ceiling);
			return;
		}
		if (rb != next) {
			dev_warn(c->dev, "0x%02x reads 0x%02x after writing 0x%02x; stopping the ramp\n",
				 c->chip->ilim_reg, rb, next);
			return;
		}
		cur = rb;
	}
}

static int pmu_chg_battery_prop(enum power_supply_property psp, int *val)
{
	union power_supply_propval v = {};
	struct power_supply *bat = power_supply_get_by_name("battery");
	int ret;

	if (!bat)
		return -ENODEV;
	ret = power_supply_get_property(bat, psp, &v);
	power_supply_put(bat);
	if (!ret)
		*val = v.intval;
	return ret;
}

/* D1972 gauge guard (Linux only, see the top of the file). */
static bool pmu_chg_battery_hot_guarded(struct pmu_chg *c)
{
	int t = 0;
	int ret = pmu_chg_battery_prop(POWER_SUPPLY_PROP_TEMP, &t);

	if (!ret && (t < GUARD_MIN_DECI_C || t > GUARD_MAX_DECI_C))
		ret = -ERANGE;

	if (ret) {
		/* no reading: the guard holds, and the cool count starts over */
		if (!c->hot)
			dev_warn(c->dev, "battery temperature unavailable (%d%s): charge limit 0\n",
				 ret == -ERANGE ? t : ret,
				 ret == -ERANGE ? " deci-C, out of range" : "");
		c->hot = true;
		c->cool_samples = 0;
		return true;
	}

	if (t > HOT_DECI_C) {
		if (!c->hot)
			dev_warn(c->dev, "battery at %s%d.%d C: charge limit 0\n",
				 t < 0 ? "-" : "", abs(t) / 10, abs(t) % 10);
		c->hot = true;
		c->cool_samples = 0;
	} else if (c->hot) {
		if (t < COOL_DECI_C && ++c->cool_samples >= COOL_SAMPLES) {
			c->hot = false;
			c->cool_samples = 0;
			dev_info(c->dev, "battery back to %s%d.%d C (%d readings in a row)\n",
				 t < 0 ? "-" : "", abs(t) / 10, abs(t) % 10, COOL_SAMPLES);
		} else if (t >= COOL_DECI_C) {
			c->cool_samples = 0;
		}
	}
	return c->hot;
}

/* D1946: above 45 C, or no reading, the input limit drops to 100 mA until below 40 C. */
static bool pmu_chg_battery_hot(struct pmu_chg *c)
{
	int t;

	if (pmu_chg_battery_prop(POWER_SUPPLY_PROP_TEMP, &t)) {
		/* Missing temperature is not permission to raise the input limit. */
		c->hot = true;
	} else if (!c->hot && t > HOT_DECI_C) {
		c->hot = true;
		dev_warn(c->dev, "battery at %d.%d C: input limited to 100 mA\n",
			 t / 10, t % 10);
	} else if (c->hot && t < COOL_DECI_C) {
		c->hot = false;
		dev_info(c->dev, "battery back to %d.%d C\n", t / 10, t % 10);
	}
	return c->hot;
}

static unsigned int pmu_chg_ceiling_ma(struct pmu_chg *c)
{
	unsigned int ma = clamp(READ_ONCE(max_input_ma), 100, (int)c->chip->max_ma);

	if (c->chip->ios_policy)
		ma = min(ma, c->ilim_max_ma);
	return ma;
}

static u8 pmu_chg_target(struct pmu_chg *c)
{
	unsigned int ma = min(c->req_ma, pmu_chg_ceiling_ma(c));
	u8 code = c->chip->ma_to_code(ma);

	if (c->ceiling != 0xff)
		code = min(code, c->ceiling);
	if (pmu_chg_battery_hot(c))
		code = c->chip->min_code;
	return code;
}

/*
 * ---- D1972 ----
 */

/*
 * AppleD1972PMUPowerSource 0x80d152c8: the 0x3f code for mA, after the
 * unit's calibration.  cal[0] is what 100 mA measured, cal[1] and cal[2]
 * what 500 and 1000 mA measured, all 16.16 mA.
 */
static u8 d1972_ilim_code(const struct pmu_chg *c, unsigned int ma, bool *suspend)
{
	if (c->has_cal) {
		unsigned int adj = 0;

		if (ma < 330 && c->cal[0]) {
			unsigned int at100 = (c->cal[0] + 0xffff) >> 16;

			if (at100 != 100)
				adj = ma + 100 - at100;
		} else if (ma >= 330 && c->cal[1] && c->cal[2]) {
			s32 span = c->cal[2] - c->cal[1];
			s32 per500 = span / 500;
			s32 num = (s32)(ma * 0x10000 - c->cal[1] + span);

			if (per500)
				adj = (s32)div64_s64((s64)num << 16, per500) >> 16;
		}
		if (adj) {
			if (adj > ma * 115 / 100)
				ma = ma * 115 / 100;
			else if (adj < ma * 85 / 100)
				ma = ma * 85 / 100;
			else
				ma = adj;
		}
	}
	*suspend = ma < 70;
	if (ma >= D1972_ILIM_MAX_MA)
		return 0xff;
	if (ma < 70)
		return 0;
	return (ma * 10 - 700) / 100;
}

/* AppleD1972PMUPowerSource 0x80d15488: one ramp step from cur towards target. */
static unsigned int d1972_step(unsigned int cur, unsigned int target, unsigned int max_step)
{
	unsigned int ma;

	if (target < cur) {
		ma = cur - min(cur - target, max_step);
		if (ma < 100)
			return 0;
		if (ma < 200)
			return 100;
		if (ma >= D1972_ILIM_MAX_MA)
			return 70 + 0xff * 10;
		return 70 + (ma - 70) / 10 * 10;
	}
	ma = min(cur + max_step, target);
	if (cur < 100)
		return 100;
	if (ma > D1972_ILIM_MAX_MA)
		return D1972_ILIM_MAX_MA;
	return DIV_ROUND_UP(ma, 10) * 10;
}

/* setInputCurrentLimit, 0x80d1526c: 0x1b bit 2, then 0x3f. */
static int d1972_set_ilim(struct pmu_chg *c, unsigned int ma)
{
	bool suspend;
	u8 code = d1972_ilim_code(c, ma, &suspend);
	int ret;

	ret = d1972_set_suspend(c, suspend);
	if (!ret)
		ret = pmu_chg_write(c, D1972_ILIM, code);
	if (ret) {
		dev_err(c->dev, "failed to set input current limit to %umA: %d\n", ma, ret);
		return ret;
	}
	c->last_ilim = code;
	c->step_ma = ma > c->cur_ma ? ma - c->cur_ma : c->cur_ma - ma;
	c->cur_ma = ma;
	c->step_at = jiffies;
	return 0;
}

static int d1972_read_status(struct pmu_chg *c)
{
	int i, ret;

	/* iOS reads the block in one go; single reads are the proven path here */
	for (i = 0; i < D1972_NSTATUS; i++) {
		ret = pmu_chg_read(c, PMU_STATUS0 + i, &c->status[i]);
		if (ret) {
			dev_err_ratelimited(c->dev, "status 0x%02x read failed: %d\n",
					    PMU_STATUS0 + i, ret);
			return ret;
		}
	}
	return 0;
}

/* What the source is asked for: the cap (see the top of the file), or 100 mA with no cable. */
static unsigned int d1972_target_ma(struct pmu_chg *c)
{
	unsigned int ma = c->online ? min(c->req_ma, pmu_chg_ceiling_ma(c)) : 100;

	if (c->backoff_ma && c->backoff_ma < ma)
		ma = c->backoff_ma;
	return ma;
}

/*
 * handleInterrupt 0x80d150e4 + 0x804c7b8c: a sag is 0x0f bit 0, a last code
 * of 0x0d or more and 0x3f back at 0x03.  Inside 500 ms of a step it caps
 * the source 100 mA under that step for 300 s.
 */
static bool d1972_check_sag(struct pmu_chg *c)
{
	u8 rb;

	if (!(c->status[5] & D1972_S5_ILIM_ACT) || c->last_ilim < D1972_SAG_MIN_CODE)
		return false;
	if (pmu_chg_read(c, D1972_ILIM, &rb) || rb != D1972_ILIM_SAGGED)
		return false;

	c->last_ilim = D1972_ILIM_SAGGED;
	if (c->cur_ma > 100 &&
	    time_before(jiffies, c->step_at + msecs_to_jiffies(D1972_SAG_WINDOW_MS))) {
		/* the ramp then sets the cap: a step down from the current limit */
		unsigned int cap = d1972_step(c->cur_ma, 100, 100);

		if (cap != c->backoff_ma) {
			c->backoff_ma = cap;
			dev_warn(c->dev, "limiting USB input current to %u mA\n", cap);
		}
		c->backoff_at = jiffies;
	} else {
		/* the PMU holds 100 mA now: ramp again from there */
		dev_info(c->dev, "0x3f dropped to 0x03 at %u mA outside a step: ramping again\n",
			 c->cur_ma);
		c->cur_ma = 100;
		c->step_ma = 100;
	}
	return true;
}

/* 0x804c9858: towards the target in steps, checking for a sag after each one. */
static void d1972_ramp(struct pmu_chg *c)
{
	unsigned int target, next;
	int guard = 64;

	if (!c->cur_ma) {
		/* from nothing: 100 mA first, then the ramp after the debounce */
		target = d1972_target_ma(c);
		if (d1972_set_ilim(c, target < 100 ? 0 : 100))
			return;
		c->step_ma = 100;
		msleep(D1972_DEBOUNCE_MS);
	}

	while (guard--) {
		target = d1972_target_ma(c);
		if (c->cur_ma == target)
			return;
		if (target > c->cur_ma) {
			next = d1972_step(c->cur_ma, target, 100);
		} else if ((c->status[3] & D1972_S3_ILIM_REG) &&
			   (c->status[5] & D1972_S5_ILIM_ACT)) {
			/* in input regulation: down in 100 mA steps */
			next = max(d1972_step(c->cur_ma, 100, 100), 100U);
		} else {
			next = target;
		}
		if (d1972_set_ilim(c, next))
			return;
		msleep(max(DIV_ROUND_UP(c->step_ma, 10), 1U));
		if (d1972_read_status(c))
			return;
		d1972_check_sag(c);
	}
	dev_warn(c->dev, "input limit ramp did not settle at %u mA\n", c->cur_ma);
}

/* 0x804c940c / 0x80d151d4: the charge current, 30 mA steps, capped by 0x43 at start. */
static u8 d1972_ichg_code(struct pmu_chg *c)
{
	unsigned int ma = c->nlimits ? c->limits[min(c->limit_idx, c->nlimits - 1)] : UINT_MAX;
	u8 code;

	if (c->hot)	/* gauge guard, evaluated once per poll in d1972_work() */
		ma = 0;
	code = ma > 0x762 ? D1972_ICHG_MASK : ma / D1972_ICHG_LSB_MA;
	return min(code, c->ichg_cap);
}

/* 0x804ca78c: restart a finished charge or an expired charge timer. */
static void d1972_recharge(struct pmu_chg *c)
{
	bool end = c->status[1] & D1972_S1_CHG_END;
	bool to = c->status[5] & D1972_S5_CHG_TO;
	unsigned long now = jiffies;
	int soc, st;

	if ((!end && !to) || !c->cur_ma)
		return;
	if (!pmu_chg_battery_prop(POWER_SUPPLY_PROP_STATUS, &st) &&
	    st == POWER_SUPPLY_STATUS_CHARGING)
		return;
	if (pmu_chg_battery_prop(POWER_SUPPLY_PROP_CAPACITY, &soc))
		return;

	if (to) {
		if (!c->to_at)
			c->to_at = now | 1;
		if (soc >= 90 &&
		    (soc >= 95 || !c->attach_at ||
		     time_after_eq(now, c->attach_at + D1972_RECHARGE_S * HZ)))
			return;
		if (time_after(now, c->to_at + D1972_TO_HOLD_S * HZ)) {
			u8 v;

			dev_info(c->dev, "charge timer expired at %d%%: restarting it\n", soc);
			if (!pmu_chg_read(c, D1972_CHG_TIMER, &v) &&
			    !pmu_chg_write(c, D1972_CHG_TIMER, v & 0x08))
				pmu_chg_write(c, D1972_CHG_TIMER, v);
			c->to_at = 0;
		}
		return;
	}

	if (soc >= 95 || !c->attach_at ||
	    time_after_eq(now, c->attach_at + D1972_RECHARGE_S * HZ))
		return;
	dev_info(c->dev, "charge done at %d%%: starting a new charge\n", soc);
	if (d1972_set_suspend(c, true))
		return;
	msleep(D1972_DEBOUNCE_MS);
	d1972_set_ilim(c, c->cur_ma);	/* clears 0x1b bit 2 again */
}

static void d1972_log_status(struct pmu_chg *c)
{
	bool end = c->status[1] & D1972_S1_CHG_END;
	bool to = c->status[5] & D1972_S5_CHG_TO;
	bool tfault = c->status[1] & D1972_S1_TEMP;

	if (tfault != c->tfault)
		dev_info(c->dev, "PMU battery temperature %s\n",
			 tfault ? "out of the charging range (HighOrLowTemperature)" : "back in range");
	if (end != c->chg_end)
		dev_info(c->dev, "charge %s\n", end ? "done" : "no longer done");
	if (to != c->chg_to)
		dev_info(c->dev, "charge timer %s\n", to ? "expired" : "running");
	c->tfault = tfault;
	c->chg_end = end;
	c->chg_to = to;
}

static void d1972_disarm(struct pmu_chg *c)
{
	if (pmu_chg_write(c, D1972_ICHG, c->probe_ichg) ||
	    d1972_set_suspend(c, c->probe_suspend) ||
	    pmu_chg_write(c, D1972_ILIM, c->probe_code))
		return;	/* restoration stays pending for the next poll */
	dev_info(c->dev, "disarmed: 0x3f, 0x43 and 0x1b bit 2 back to 0x%02x, 0x%02x, %d\n",
		 c->probe_code, c->probe_ichg, c->probe_suspend);
	c->was_armed = false;
	c->cur_ma = 0;
	c->logged_ma = 0;
	c->logged_code = 0;
	c->logged_ichg = 0;
	c->update_now = true;
}

/* returns the delay to the next poll */
static unsigned int d1972_work(struct pmu_chg *c, bool *changed)
{
	bool is_armed = pmu_chg_armed(c), online, update, was_hot;
	unsigned int target;
	u8 ichg;

	if (c->was_armed && !is_armed) {
		d1972_disarm(c);
		return POLL_MS;
	}
	if (d1972_read_status(c))
		return POLL_MS;
	d1972_log_status(c);

	was_hot = c->hot;
	if (pmu_chg_battery_hot_guarded(c) != was_hot)
		c->update_now = true;	/* rewrite the charge current now */

	online = !!(c->status[0] & D1972_S0_VBUS);
	*changed = online != c->online;
	c->online = online;
	if (*changed) {
		/* 0x804c8eb4: a new cable starts without a cap */
		c->backoff_ma = 0;
		c->to_at = 0;
		c->attach_at = online ? jiffies | 1 : 0;
		c->update_now = true;
	}

	target = d1972_target_ma(c);
	if (!is_armed) {
		bool s;
		u8 code = d1972_ilim_code(c, target, &s);

		ichg = d1972_ichg_code(c);
		if (online && (code != c->logged_code || ichg != c->logged_ichg)) {
			dev_info(c->dev, "disarmed: would set 0x43 = 0x%02x (%u mA charge), 0x3f = 0x%02x (%u mA asked, %u mA set)\n",
				 ichg, ichg * D1972_ICHG_LSB_MA, code, target,
				 d1972_code_to_ma(code));
			c->logged_code = code;
			c->logged_ichg = ichg;
		}
		return POLL_MS;
	}
	c->was_armed = true;

	if (c->backoff_ma &&
	    time_after(jiffies, c->backoff_at + D1972_BACKOFF_S * HZ)) {
		dev_info(c->dev, "USB input current cap of %u mA expired\n", c->backoff_ma);
		c->backoff_ma = 0;
	}

	/* the charger update (0x804c940c): charge current first, then the input limit */
	update = c->update_now || time_after_eq(jiffies, c->update_at);
	if (update) {
		c->update_now = false;
		c->update_at = jiffies + D1972_UPDATE_S * HZ;
		ichg = d1972_ichg_code(c);
		if (!pmu_chg_write(c, D1972_ICHG, ichg) && ichg != c->logged_ichg) {
			dev_info(c->dev, "charge current %u mA (0x43 = 0x%02x)\n",
				 ichg * D1972_ICHG_LSB_MA, ichg);
			c->logged_ichg = ichg;
		}
	}

	if (c->cur_ma)
		d1972_check_sag(c);
	d1972_ramp(c);
	if (update && online)
		d1972_recharge(c);

	if (c->cur_ma != c->logged_ma) {
		dev_info(c->dev, "USB input current limit %u mA (0x3f = 0x%02x)\n",
			 c->cur_ma, c->last_ilim);
		c->logged_ma = c->cur_ma;
	}
	if (time_before(jiffies, c->step_at + msecs_to_jiffies(D1972_SAG_WINDOW_MS)))
		return D1972_SAG_POLL_MS;
	return POLL_MS;
}

static void pmu_chg_work(struct work_struct *w)
{
	struct pmu_chg *c = container_of(to_delayed_work(w), struct pmu_chg, work);
	bool is_armed = pmu_chg_armed(c), online, changed = false;
	unsigned int delay = POLL_MS;
	u8 st, cur, target;

	mutex_lock(&c->lock);
	if (c->chip->ios_policy) {
		delay = d1972_work(c, &changed);
		goto out;
	}
	if (c->was_armed && !is_armed) {
		if (pmu_chg_write(c, c->chip->ilim_reg, c->probe_code))
			goto out; /* Leave restoration pending for the next poll. */
		dev_info(c->dev, "disarmed: 0x%02x back to 0x%02x\n",
			 c->chip->ilim_reg, c->probe_code);
		c->last_written = 0;
		c->logged_code = 0;
		c->was_armed = false;
		goto out;
	}
	if (pmu_chg_read(c, c->chip->status_reg, &st) ||
	    pmu_chg_read(c, c->chip->ilim_reg, &cur))
		goto out;
	online = !!(st & c->chip->vbus_mask);
	changed = online != c->online;
	c->online = online;
	if (changed) {
		/* a source's sag is that source's: a new cable starts afresh */
		c->ceiling = 0xff;
		if (online) {
			pmu_chg_log_vbus(c, cur, is_armed);
			c->last_written = 0;	/* a new session: a low 0x3d now is not a sag */
		}
	}

	if (!online)
		goto out;

	target = pmu_chg_target(c);
	if (!is_armed) {
		if (cur != target && target != c->logged_code) {
			dev_info(c->dev, "disarmed: would set 0x%02x 0x%02x -> 0x%02x (%u mA)\n",
				 c->chip->ilim_reg, cur, target,
				 c->chip->code_to_ma(target));
			c->logged_code = target;
		}
		goto out;
	}
	c->was_armed = true;

	/* steady state: the PMU dropped what we set, so the source sagged */
	if (cur == c->chip->min_code && c->last_written > c->chip->min_code) {
		pmu_chg_sagged(c, c->last_written);
		target = min(target, c->ceiling);
	}
	if (cur < target)
		pmu_chg_ramp(c, cur, target);
	else if (cur > target)
		pmu_chg_write(c, c->chip->ilim_reg, target);
out:
	mutex_unlock(&c->lock);
	if (changed)
		power_supply_changed(c->psy);
	schedule_delayed_work(&c->work, msecs_to_jiffies(delay));
}

static int pmu_chg_get(struct power_supply *psy, enum power_supply_property psp,
		       union power_supply_propval *val)
{
	struct pmu_chg *c = power_supply_get_drvdata(psy);
	u8 v;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = c->online;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = c->req_ma * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		/* 0x80d15234: 0x45 bits 5:0 x 30 mA */
		if (pmu_chg_read(c, D1972_ICHG_NOW, &v))
			return -EIO;
		val->intval = (v & D1972_ICHG_MASK) * D1972_ICHG_LSB_MA * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		val->intval = c->limit_idx;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		val->intval = c->nlimits ? c->nlimits - 1 : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static int pmu_chg_set(struct power_supply *psy, enum power_supply_property psp,
		       const union power_supply_propval *val)
{
	struct pmu_chg *c = power_supply_get_drvdata(psy);
	int ma = val->intval / 1000;

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (ma < 100 || ma > pmu_chg_ceiling_ma(c))
			return -ERANGE;
		mutex_lock(&c->lock);
		c->req_ma = ma;
		c->logged_code = 0;
		mutex_unlock(&c->lock);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		if (val->intval < 0 || (unsigned int)val->intval >= max(c->nlimits, 1U))
			return -ERANGE;
		mutex_lock(&c->lock);
		c->limit_idx = val->intval;
		c->update_now = true;
		mutex_unlock(&c->lock);
		break;
	default:
		return -EINVAL;
	}
	mod_delayed_work(system_wq, &c->work, 0);
	return 0;
}

static int pmu_chg_writeable(struct power_supply *psy, enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT;
}

static enum power_supply_property pmu_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static enum power_supply_property d1972_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
};

static char *pmu_chg_supplied_to[] = { "battery" };

static const struct power_supply_desc pmu_chg_desc = {
	.name = "apple-pmu-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = pmu_chg_props,
	.num_properties = ARRAY_SIZE(pmu_chg_props),
	.get_property = pmu_chg_get,
	.set_property = pmu_chg_set,
	.property_is_writeable = pmu_chg_writeable,
};

static const struct power_supply_desc d1972_desc = {
	.name = "apple-pmu-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = d1972_props,
	.num_properties = ARRAY_SIZE(d1972_props),
	.get_property = pmu_chg_get,
	.set_property = pmu_chg_set,
	.property_is_writeable = pmu_chg_writeable,
};

/*
 * The ADT's /charger node: usb-input-limit-calibration is per unit (raw ADT
 * bytes, little-endian, as the bootloader copies them; absent = none, as in
 * iOS), charge-limits and usb-input-limit-max are per board.
 */
static int d1972_probe(struct pmu_chg *c)
{
	struct device_node *np = c->dev->of_node;
	const u8 *cal;
	int len, n;
	u8 v;

	cal = of_get_property(np, "apple,usb-input-limit-calibration", &len);
	if (cal && len >= 12) {
		c->cal[0] = get_unaligned_le32(cal);
		c->cal[1] = get_unaligned_le32(cal + 4);
		c->cal[2] = get_unaligned_le32(cal + 8);
		c->has_cal = c->cal[0] || c->cal[1] || c->cal[2];
	}

	n = of_property_count_u32_elems(np, "apple,charge-limits");
	if (n > 0) {
		c->nlimits = min_t(int, n, ARRAY_SIZE(c->limits));
		of_property_read_u32_array(np, "apple,charge-limits", c->limits, c->nlimits);
	}

	c->ilim_max_ma = ILIM_DEFAULT_MA;
	of_property_read_u32(np, "apple,usb-input-limit-max", &c->ilim_max_ma);
	c->ilim_max_ma = clamp_t(unsigned int, c->ilim_max_ma, 100, D1972_ILIM_MAX_MA - 1);

	/* 0x80d15000: the charge-current cap is what 0x43 holds now, 0x1f if unreadable */
	if (pmu_chg_read(c, D1972_ICHG, &c->probe_ichg))
		return -EIO;
	c->ichg_cap = c->probe_ichg & D1972_ICHG_MASK;
	if (pmu_chg_read(c, D1972_SUSPEND, &v))
		return -EIO;
	c->probe_suspend = v & D1972_SUSPEND_USB;
	c->update_at = jiffies;
	return 0;
}

static int pmu_chg_probe(struct platform_device *pdev)
{
	struct apple_pmu_i2c *pmu = dev_get_drvdata(pdev->dev.parent);
	const struct pmu_chg_chip *chip = of_device_get_match_data(&pdev->dev);
	struct power_supply_config cfg = {};
	struct pmu_chg *c;
	u8 st;
	int ret;

	if (!chip)
		return -ENODEV;

	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = &pdev->dev;
	c->map = pmu->regmap;
	c->chip = chip;
	c->req_ma = ILIM_DEFAULT_MA;
	c->ceiling = 0xff;
	mutex_init(&c->lock);

	if (pmu_chg_read(c, chip->ilim_reg, &c->probe_code) ||
	    pmu_chg_read(c, chip->status_reg, &st))
		return -EIO;
	c->online = !!(st & chip->vbus_mask);
	if (chip->ios_policy) {
		ret = d1972_probe(c);
		if (ret)
			return ret;
		c->req_ma = c->ilim_max_ma;
		c->attach_at = c->online ? jiffies | 1 : 0;
		c->update_now = true;
	}
	if (c->online)
		pmu_chg_log_vbus(c, c->probe_code, pmu_chg_armed(c));

	cfg.drv_data = c;
	cfg.of_node = pdev->dev.of_node;
	cfg.supplied_to = pmu_chg_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(pmu_chg_supplied_to);
	c->psy = devm_power_supply_register(&pdev->dev,
					    chip->ios_policy ? &d1972_desc : &pmu_chg_desc, &cfg);
	if (IS_ERR(c->psy))
		return PTR_ERR(c->psy);
	platform_set_drvdata(pdev, c);

	ret = devm_delayed_work_autocancel(&pdev->dev, &c->work, pmu_chg_work);
	if (ret)
		return ret;
	schedule_delayed_work(&c->work, msecs_to_jiffies(POLL_MS));
	if (chip->ios_policy)
		dev_info(&pdev->dev, "%s: 0x3f = 0x%02x, 0x43 = 0x%02x, 0x1b bit 2 = %d at probe; VBUS %s; calibration %08x %08x %08x%s; input max %u mA; %s\n",
			 chip->name, c->probe_code, c->probe_ichg, c->probe_suspend,
			 c->online ? "on" : "off", c->cal[0], c->cal[1], c->cal[2],
			 c->has_cal ? "" : " (none)", c->ilim_max_ma,
			 pmu_chg_armed(c) ? "armed" : "disarmed (log only)");
	else
		dev_info(&pdev->dev, "%s: 0x%02x = 0x%02x (%u mA) at probe, VBUS %s, %s\n",
			 chip->name, chip->ilim_reg, c->probe_code,
			 chip->code_to_ma(c->probe_code),
			 c->online ? "on" : "off", pmu_chg_armed(c) ? "armed" : "disarmed (log only)");
	return 0;
}

static const struct of_device_id pmu_chg_of_match[] = {
	{ .compatible = "apple,pmu-d1946-charger", .data = &pmu_chg_d1946 },
	{ .compatible = "apple,pmu-d1972-charger", .data = &pmu_chg_d1972 },
	{ }
};
MODULE_DEVICE_TABLE(of, pmu_chg_of_match);

static struct platform_driver pmu_chg_driver = {
	.probe = pmu_chg_probe,
	.driver = {
		.name = "apple-pmu-charger",
		.of_match_table = pmu_chg_of_match,
	},
};
module_platform_driver(pmu_chg_driver);

MODULE_DESCRIPTION("Apple Dialog PMU (D1946/D1972) USB charging");
MODULE_LICENSE("GPL");

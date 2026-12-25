// SPDX-License-Identifier: GPL-2.0
/*
 * Apple Dialog PMU USB charger (D1881, D1946, D1972, D1974, D2018;
 * extensible by match data).
 *
 * iBEC hands over with the PMU USB input current limit at 0x02 (~100 mA).
 * Rather than applying a fixed limit regardless of what is plugged in, this
 * driver identifies each attached power source before raising the limit:
 *
 *  - Start every attachment (and probe, unplug, or fast swap) at 100 mA
 *    (code 0x02), holding the USB gadget pull-up off via usb-role-switch
 *    when wired so D+/D- dividers are not disturbed.
 *  - Sample D- and D+ through the S5L USB PHY data monitor (otgphyctrl +0x48)
 *    and the PMU's 12-bit ADC to classify Apple BrickID chargers using iOS
 *    AppleARMPMUCharger / iBEC thresholds (500 / 1000 / 2100 / 2400 mA).
 *  - On phy-version >= 4 PHYs, run BC1.2 primary detection (1500 mA).
 *  - Otherwise release the USB gadget so a USB host (Mac, PC, or hub)
 *    enumerates and reports its allowed current through dwc2's vbus_draw
 *    path (100 mA unconfigured, 500 mA configured, 2 mA suspended, or up to
 *    the board maximum when an Apple host sends vendor request 0x40).
 *  - If no USB host enumerates within 1.5 s, passively sample D- once while
 *    the gadget's 1.5 kOhm D+ pull-up is active (zero active USB traffic):
 *    a BC1.2 DCP charger with shorted D+/D- pulls D- high (>= 1500 mV) and
 *    is granted 1500 mA; an unidentified source falls back to 500 mA.
 *  - Ramp upwards 8 codes (~100 mA) every 10 ms, capping at the board DT
 *    input-current-limit-microamp (and chip hard max), keeping VBUS sag
 *    backoff (0x02 readback -> step down 8 codes) as a safety net, and
 *    derating to 100 mA above 45 C (or on missing battery temperature) until
 *    below 40 C.
 *  - A board without the data monitor PHY ("dmon" in phys) has no way to
 *    tell sources apart, so it keeps the fixed 1000 mA target the driver
 *    always gave it (iBEC's value for a charger it does not know; a Mac's
 *    port gave it without a sag), with the same sag backoff, instead of
 *    the 500 mA fallback for unidentified sources.
 *  - The D1946 (K93, P105) is wired like that by default.  Its BrickID path
 *    is experimental and opt-in (d1946_brickid=1, with the data monitor PHY
 *    and the role switch in the DT).  It is strict: only BrickID 1..5 where
 *    two consecutive ADC samples independently classify to the same valid
 *    ID within validated absolute voltage windows (<= 100 mV spread, with
 *    0x000/0xfff rejected, inclusive 50 ms deadline, and VBUS verified
 *    before and after) raises the limit from the ADC; any error, timeout,
 *    unconfirmed park, or unrecognised source stays at 100 mA until a USB
 *    host configures the gadget (500 mA), or the 500 mA fallback when no
 *    host answers.
 *
 * Register write rules:
 *  - Only the chip's input-limit register (ilim_reg), during ADC
 *    sampling its ADC control register (adc.ctl_reg), and on the D1881, the
 *    D1946 and the D2018 the input suspend bit (insusp_reg, only ever
 *    cleared) are written.
 *  - Clear-on-read PMU event registers (0x01..0x09 on D1946 and D1972,
 *    0x01..0x0a on D1974, 0x01..0x07 on D1881) are never read.
 */
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/apple-s5l-usb.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>
#include <linux/apple-pmu-i2c.h>

/* Dialog D1946 (iPad 2 K93, iPad mini 1 P105) */
#define D1946_STATUS0		0x0a	/* bit 6: VBUS present */
#define D1946_STATUS0_VBUS	BIT(6)
#define D1946_INSUSP0		0x1b	/* bit 2: input suspend */
#define D1946_INSUSP0_SUSPEND	BIT(2)
#define D1946_INSUSP1		0x1c	/* bit 7: input suspend */
#define D1946_ILIM		0x3d
#define D1946_ICHG		0x3f
/*
 * 12-bit ADC, from 9.3.5 (13G36) K93 AppleD1946PMU::_readADCGated
 * (0x811082ac) and iBoot-2817.60.2 iBEC (0x9ff0d0d8), which agree:
 *   - 0x43 is control: bit 5 = START, bits 4:0 = channel.  Channel 6 (USB
 *     DMON) is started with 0x26.  Bit 6 is a pre-step for channel 3 only.
 *   - iBEC polls 0x43 until START clears within 50 ms, then clears 0x43.
 *   - 0x44 low nibble = bits 3:0, 0x45 = bits 11:4;
 *     ch 6 mV = 40 + (raw * 5000) / 4096 (XNU 0x81108e32).
 * Not yet exercised from Linux on hardware: see d1946_brickid.
 */
#define D1946_ADC_CTL		0x43
#define D1946_ADC_START		BIT(5)
#define D1946_ADC_CH_MASK	0x1f
#define D1946_ADC_LO		0x44
#define D1946_ADC_HI		0x45
#define D1946_ADC_CH_DMON	6
#define D1946_ADC_RAW_MAX	0x0fff
#define D1946_HARD_MAX_MA	2100

/*
 * Dialog D1972 (iPhone 5: N41/N42).  From AppleD1972PMUPowerSource
 * (iPhone5,2 12H321 and 14G61):
 *   - 0x0a bit 6 is VBUS online, as on the D1946 (14G61 0x810e9ec8).
 *   - 0x3f is the USB input current limit, linear: code = (mA - 70) / 10,
 *     0xff from 2620 mA (14G61 0x810e9bf4..0x810e9c2f).  On a VBUS sag the
 *     PMU drops it to 0x03 (100 mA; 14G61 0x810e99e6).
 *   - 0x1b bit 2 is input suspend; 0x43 is the charge current, 30 mA/LSB.
 */
#define D1972_STATUS0		0x0a	/* bit 6: VBUS present */
#define D1972_STATUS0_VBUS	BIT(6)
#define D1972_INSUSP0		0x1b	/* bit 2: input suspend */
#define D1972_ILIM		0x3f
#define D1972_ICHG		0x43
#define D1972_MIN_CODE		0x03	/* 100 mA; also the PMU's own sag value */
#define D1972_HARD_MAX_MA	2620

/*
 * Dialog D1974 (iPad 3: J1/J2/J2A).  Verified from 13G37 iBEC
 * (0xbff0d59c, 0xbff0d704, 0xbff0d05c) and 12H321 AppleD1974PMU:
 *   - 0x00 low nibble is chip revision (rev 0 caps ilim code at 0xb2).
 *   - 0x0b bit 3 is VBUS online (0x01..0x0a are clear-on-read events).
 *   - 0x3e is USB input current limit (drops to 0x02 on VBUS sag / unplug).
 *   - 0x1f bit 2 is input suspend; 0x40 is charge current setting.
 *   - 0x44 is 12-bit ADC control (bit 5 = START, bits 4:0 = channel);
 *     0x45 low nibble = bits 3:0, 0x46 = bits 11:4; ch 6 = USB DMON,
 *     mV = 40 + (raw * 5000) / 4096.
 */
#define D1974_CHIP_ID		0x00
#define D1974_STATUS0		0x0b	/* bit 3: VBUS present */
#define D1974_STATUS0_VBUS	BIT(3)
#define D1974_INSUSP0		0x1f	/* bit 2: input suspend */
#define D1974_ILIM		0x3e
#define D1974_ICHG		0x40
#define D1974_ADC_CTL		0x44
#define D1974_ADC_START		BIT(5)
#define D1974_ADC_CH_MASK	0x1f
#define D1974_ADC_LO		0x45
#define D1974_ADC_HI		0x46
#define D1974_ADC_CH_DMON	6
#define D1974_HARD_MAX_MA	2400
#define D1974_REV0_MAX_CODE	0xb2

/*
 * Dialog D2018 (iPad 4: P101/P102/P103).  From iOS 10.2.1's
 * AppleD2018PMUPowerSource (0x80958224) and read on a P103 under Linux:
 *   - 0x42 is the USB input current limit, code = (8 * mA - 600) / 100,
 *     with none of iBEC's D1946 corrections, up to 0xff; iBoot leaves 0x01
 *     and the PMU puts 0x02 (100 mA) back on a replug.
 *   - 0x0b bit 6 is VBUS online: 0x6b with a cable in, and it follows an
 *     unplug and replug within the poll (0x01..0x0a are the events).
 *   - 0x1f bit 2 is input suspend (iOS sets it below 75 mA; never here).
 *   - Armed on a Mac's port with the gauge's temperature: 0x42 ramped to
 *     0x4a (1000 mA) with no sag and the battery charged.
 * Its ADC's data monitor channel is not known: no adc entry, so the board
 * keeps the fixed target with sag backoff.  The P103's ADT /charger gives
 * usb-input-limit-max 0x960 (2400 mA), as the iPad 3's does.
 */
#define D2018_STATUS0		0x0b	/* bit 6: VBUS present */
#define D2018_STATUS0_VBUS	BIT(6)
#define D2018_INSUSP0		0x1f	/* bit 2: input suspend */
#define D2018_INSUSP0_SUSPEND	BIT(2)
#define D2018_ILIM		0x42
#define D2018_HARD_MAX_MA	2400

/*
 * Dialog D1881 (iPhone 4S: N94).  From AppleD1881PMUPowerSource (iPhone4,1
 * 12H321):
 *   - 0x3e is the USB input current limit, the D1972's code:
 *     (mA - 70) / 10, 0xff from 2620 mA (0x80cec3a0, 0x80cec3fc).  iBoot
 *     leaves 0x03 (100 mA), and the PMU puts it back on a VBUS sag.
 *   - 0x01..0x07 are the events (0x80ce7e8c), 0x08..0x0d the status
 *     (0x80ce7e7c).  0x09 bit 0 is VBUS online: the interrupt handler
 *     (0x80cebfc8) takes 0x03 in 0x3e for a sag only while it is set.
 *   - 0x15 bit 2 is input suspend, set below 70 mA (0x80cec4d4).
 *   - 0x3f is the charge current, 30 mA/LSB, bit 6 charging off.
 * On an N94 0x3e = 0x2b (500 mA) on a computer's port took the battery from
 * -253 mA to +243 mA.  Its ADC is not described: no adc entry.
 */
#define D1881_STATUS0		0x09	/* bit 0: VBUS present */
#define D1881_STATUS0_VBUS	BIT(0)
#define D1881_INSUSP0		0x15	/* bit 2: input suspend */
#define D1881_INSUSP0_SUSPEND	BIT(2)
#define D1881_ILIM		0x3e
#define D1881_ICHG		0x3f
#define D1881_MIN_CODE		0x03	/* 100 mA; also the PMU's own sag value */
#define D1881_HARD_MAX_MA	1000	/* the iPhone's own charger */

#define ILIM_MIN_CODE		0x02	/* D1946/D1974 ~100 mA; their sag value */
#define ILIM_STEP		8	/* D1946/D1974 codes per ramp step (~100 mA) */
#define ILIM_STEP_MS		10
#define ILIM_HANDOFF_MA		100
#define ILIM_FALLBACK_MA	500
#define ILIM_UNDETECTED_MA	1000	/* no D+/D- wiring: the fixed target */
#define ILIM_BC12_DCP_MA	1500

#define ATTACH_SETTLE_MS	50
#define DMON_SETTLE_MS		2
#define DMON_BC12_SETTLE_MS	42
#define ADC_TIMEOUT_MS		50
#define DCP_WAIT_MS		1500
#define POLL_ONLINE_MS		250
#define POLL_OFFLINE_MS		1000
#define HOT_DECI_C		450
#define COOL_DECI_C		400

/* Apple BrickID / BC1.2 thresholds (AppleARMPMUCharger / iBEC) */
#define BRICK_FLOOR_MV		1000
#define BRICK_ID_TABLE_MAX	5	/* XNU grants 1000 mA to IDs above it */
#define BRICK_STRICT_SAMPLE_DELTA_MV	100
#define BRICK_STRICT_2V0_MIN_MV	1700
#define BRICK_STRICT_2V0_MAX_MV	2300
#define BRICK_STRICT_2V7_MIN_MV	2400
#define BRICK_STRICT_2V7_MAX_MV	3000
#define BRICK_STRICT_3V3_MIN_MV	2900
#define BRICK_STRICT_3V3_MAX_MV	3500
#define BRICK_BIN0_MAX_MV	2220
#define BRICK_BIN1_MAX_MV	2890
#define BC12_PRI_MIN_MV		251
#define BC12_PRI_MAX_MV		799
#define SHORTED_DCP_DM_MV	1500

static bool armed = true;
module_param(armed, bool, 0644);
MODULE_PARM_DESC(armed, "write PMU USB input current limit (default on; off: log only)");

static bool d1946_brickid;
module_param(d1946_brickid, bool, 0444);
MODULE_PARM_DESC(d1946_brickid, "experimental D1946 BrickID ADC detection (default off)");

static int max_input_ma;
module_param(max_input_ma, int, 0644);
MODULE_PARM_DESC(max_input_ma, "optional ceiling in mA (0 = use board DT max, else 100..2400)");

struct pmu_chg;

struct pmu_chg_adc {
	u8 ctl_reg;
	u8 start_bit;
	u8 ch_mask;
	u8 lo_reg;
	u8 hi_reg;
	u8 dmon_ch;
	unsigned int mv_offset;
	unsigned int mv_fullscale;
};

struct pmu_chg_chip {
	const char *name;
	u8 status0_reg;
	u8 vbus_mask;
	u8 ilim_reg;
	u8 min_code;		/* ~100 mA; the PMU drops ilim_reg here on a sag */
	u8 ramp_step;		/* codes per ramp step (~100 mA) */
	u8 log_regs[3];
	u8 n_log_regs;
	u8 insusp_reg;		/* with insusp_mask: input suspend, cleared at VBUS on */
	u8 insusp_mask;
	bool has_chip_rev;
	/*
	 * ADC source detection is opt-in and needs the role switch, requires
	 * two independently validated samples within strict voltage windows,
	 * grants only BrickID 1..BRICK_ID_TABLE_MAX, has no shorted-DCP grant,
	 * and re-identifies from 100 mA after ramp drops, disarm, thermal
	 * derating, or suspend/resume.
	 */
	bool strict_detect;
	unsigned int hard_max_ma;
	u8 (*ma_to_code)(const struct pmu_chg *c, unsigned int ma);
	unsigned int (*code_to_ma)(const struct pmu_chg *c, u8 code);
	struct pmu_chg_adc adc;
};

struct pmu_chg {
	struct device *dev;
	struct regmap *map;
	const struct pmu_chg_chip *chip;
	struct phy *dmon_phy;
	struct usb_role_switch *role_sw;
	struct power_supply *psy;
	struct delayed_work work;
	struct mutex lock;		/* serializes state and PMU/DMON accesses */
	unsigned int board_max_ma;	/* DT input-current-limit-microamp / chip max */
	unsigned int source_ma;		/* BrickID, BC1.2 DCP, or unidentified fallback */
	unsigned int usb_ma;		/* USB host vbus_draw allowance */
	enum power_supply_usb_type usb_type;
	unsigned long usb_enable_jiffies;
	u8 chip_rev;			/* reg 0x00 low nibble (when has_chip_rev) */
	u8 probe_code;			/* ilim_reg as iBEC left it */
	u8 cur_code;			/* last observed ilim_reg value */
	u8 last_written;		/* 0 = nothing written while online */
	u8 ceiling;			/* after a sag, until unplugged; 0xff = none */
	bool detect;			/* D+/D- source detection is usable */
	bool stopping;			/* teardown in progress; do not touch HW or requeue */
	bool park_pending;		/* 100 mA park failed; retry before escalating */
	bool thermal_parked;		/* derated to 100 mA while hot; re-identify on cool */
	bool identified_armed;		/* current identification was performed while armed */
	u8 brick_id;			/* last strict BrickID (1..5), or 0 */
	enum power_supply_usb_type sag_prev_type;
	unsigned int sag_prev_ma;
	u8 sag_prev_brick_id;
	u8 sag_pending_at;		/* non-zero: ramp dropped, apply sag once source resolves */
	bool online;
	bool identified;
	bool usb_on;
	bool usb_enumerated;
	bool dcp_checked;
	bool was_armed;
	bool hot;
	u8 logged_code;			/* last "would set" logged, to say it once */
};

/*
 * D1946 iBEC encoding, 0x9ff0c618..0x9ff0c662 (0x9ff0cf14..0x9ff0cf68 in
 * the K93's iBoot-2817.60.2).  XNU's AppleD1946PMU (0x8110b2e4) writes the
 * linear code with no correction: 0xa2 for 2100 mA where this gives 0x9e.
 * Which one the chip follows is not measured.  The lower code is at most
 * 2100 mA under both readings (2050 mA if the chip is linear); 0xa2 would be
 * 2150 mA if iBEC's correction is the true one.  Do not raise it unmeasured.
 */
static u8 d1946_ma_to_code(const struct pmu_chg *c, unsigned int ma)
{
	unsigned int code;

	ma = min_t(unsigned int, ma, D1946_HARD_MAX_MA);
	if (ma < 100)
		return ILIM_MIN_CODE;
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

static unsigned int d1946_code_to_ma(const struct pmu_chg *c, u8 code)
{
	return code <= ILIM_MIN_CODE ? 100 : (code * 100 + 600) / 8;
}

/* D1974 iBEC encoding, 0xbff0d7a2..0xbff0d836 (13G37) */
static u8 d1974_ma_to_code(const struct pmu_chg *c, unsigned int ma)
{
	unsigned int code;

	ma = min_t(unsigned int, ma, D1974_HARD_MAX_MA);
	if (ma < 100)
		return ILIM_MIN_CODE;
	code = (8 * ma - 600) / 100;
	if (code >= 0xaa)
		code -= 5;
	else if (code >= 0x72)
		code -= 4;
	else if (code >= 0x36)
		code -= 3;
	else if (code >= 0x0e)
		code -= 1;
	if (code >= 0xb3 && c->chip_rev == 0)
		code = D1974_REV0_MAX_CODE;
	return code;
}

/* Inverse of D1974 iBEC offset table for sysfs reporting and logging. */
static unsigned int d1974_code_to_ma(const struct pmu_chg *c, u8 code)
{
	unsigned int raw = code;

	if (code <= ILIM_MIN_CODE)
		return 100;
	if (code >= 0xa5)
		raw += 5;
	else if (code >= 0x6e)
		raw += 4;
	else if (code >= 0x33)
		raw += 3;
	else if (code >= 0x0d)
		raw += 1;
	return (raw * 100 + 600) / 8;
}

/* D1972: linear, 10 mA per code from 70 mA */
static u8 d1972_ma_to_code(const struct pmu_chg *c, unsigned int ma)
{
	ma = min_t(unsigned int, ma, D1972_HARD_MAX_MA);
	if (ma <= 100)
		return D1972_MIN_CODE;
	return min_t(unsigned int, (ma - 70) / 10, 0xff);
}

static unsigned int d1972_code_to_ma(const struct pmu_chg *c, u8 code)
{
	return code <= D1972_MIN_CODE ? 100 : 70 + code * 10;
}

/* D2018: the D1946's code without iBEC's corrections */
static u8 d2018_ma_to_code(const struct pmu_chg *c, unsigned int ma)
{
	ma = min_t(unsigned int, ma, D2018_HARD_MAX_MA);
	if (ma <= 100)
		return ILIM_MIN_CODE;
	return min_t(unsigned int, (8 * ma - 600) / 100, 0xff);
}

/* D1881: the D1972's code */
static u8 d1881_ma_to_code(const struct pmu_chg *c, unsigned int ma)
{
	ma = min_t(unsigned int, ma, D1881_HARD_MAX_MA);
	if (ma <= 100)
		return D1881_MIN_CODE;
	return (ma - 70) / 10;
}

static const struct pmu_chg_chip pmu_d1881_chip = {
	.name = "D1881",
	.status0_reg = D1881_STATUS0,
	.vbus_mask = D1881_STATUS0_VBUS,
	.ilim_reg = D1881_ILIM,
	.min_code = D1881_MIN_CODE,
	.ramp_step = 10,
	.log_regs = { D1881_INSUSP0, D1881_ICHG },
	.n_log_regs = 2,
	.insusp_reg = D1881_INSUSP0,
	.insusp_mask = D1881_INSUSP0_SUSPEND,
	.hard_max_ma = D1881_HARD_MAX_MA,
	.ma_to_code = d1881_ma_to_code,
	.code_to_ma = d1972_code_to_ma,
};

static const struct pmu_chg_chip pmu_d1946_chip = {
	.name = "D1946",
	.status0_reg = D1946_STATUS0,
	.vbus_mask = D1946_STATUS0_VBUS,
	.ilim_reg = D1946_ILIM,
	.min_code = ILIM_MIN_CODE,
	.ramp_step = ILIM_STEP,
	.log_regs = { D1946_INSUSP0, D1946_INSUSP1, D1946_ICHG },
	.n_log_regs = 3,
	.insusp_reg = D1946_INSUSP0,
	.insusp_mask = D1946_INSUSP0_SUSPEND,
	.strict_detect = true,
	.hard_max_ma = D1946_HARD_MAX_MA,
	.ma_to_code = d1946_ma_to_code,
	.code_to_ma = d1946_code_to_ma,
	.adc = {
		.ctl_reg = D1946_ADC_CTL,
		.start_bit = D1946_ADC_START,
		.ch_mask = D1946_ADC_CH_MASK,
		.lo_reg = D1946_ADC_LO,
		.hi_reg = D1946_ADC_HI,
		.dmon_ch = D1946_ADC_CH_DMON,
		.mv_offset = 40,
		.mv_fullscale = 5000,
	},
};

/*
 * The D1972 has an ADC, but its data monitor channel is not known, so it
 * has no adc entry: the board keeps the fixed target with sag backoff.
 */
static const struct pmu_chg_chip pmu_d1972_chip = {
	.name = "D1972",
	.status0_reg = D1972_STATUS0,
	.vbus_mask = D1972_STATUS0_VBUS,
	.ilim_reg = D1972_ILIM,
	.min_code = D1972_MIN_CODE,
	.ramp_step = 10,
	.log_regs = { D1972_INSUSP0, D1972_ICHG },
	.n_log_regs = 2,
	.hard_max_ma = D1972_HARD_MAX_MA,
	.ma_to_code = d1972_ma_to_code,
	.code_to_ma = d1972_code_to_ma,
};

static const struct pmu_chg_chip pmu_d1974_chip = {
	.name = "D1974",
	.status0_reg = D1974_STATUS0,
	.vbus_mask = D1974_STATUS0_VBUS,
	.ilim_reg = D1974_ILIM,
	.min_code = ILIM_MIN_CODE,
	.ramp_step = ILIM_STEP,
	.log_regs = { D1974_INSUSP0, D1974_ICHG },
	.n_log_regs = 2,
	.has_chip_rev = true,
	.hard_max_ma = D1974_HARD_MAX_MA,
	.ma_to_code = d1974_ma_to_code,
	.code_to_ma = d1974_code_to_ma,
	.adc = {
		.ctl_reg = D1974_ADC_CTL,
		.start_bit = D1974_ADC_START,
		.ch_mask = D1974_ADC_CH_MASK,
		.lo_reg = D1974_ADC_LO,
		.hi_reg = D1974_ADC_HI,
		.dmon_ch = D1974_ADC_CH_DMON,
		.mv_offset = 40,
		.mv_fullscale = 5000,
	},
};

static const struct pmu_chg_chip pmu_d2018_chip = {
	.name = "D2018",
	.status0_reg = D2018_STATUS0,
	.vbus_mask = D2018_STATUS0_VBUS,
	.ilim_reg = D2018_ILIM,
	.min_code = ILIM_MIN_CODE,
	.ramp_step = ILIM_STEP,
	.log_regs = { D2018_INSUSP0 },
	.n_log_regs = 1,
	.insusp_reg = D2018_INSUSP0,
	.insusp_mask = D2018_INSUSP0_SUSPEND,
	.hard_max_ma = D2018_HARD_MAX_MA,
	.ma_to_code = d2018_ma_to_code,
	.code_to_ma = d1946_code_to_ma,
};

static unsigned int pmu_chg_code_to_ma(const struct pmu_chg *c, u8 code)
{
	return c->chip->code_to_ma(c, code);
}

static unsigned int pmu_chg_max_ma(const struct pmu_chg *c)
{
	int cap = READ_ONCE(max_input_ma);

	if (cap > 0)
		return min_t(unsigned int, c->board_max_ma,
			     clamp(cap, ILIM_HANDOFF_MA, (int)c->chip->hard_max_ma));
	return c->board_max_ma;
}

static unsigned int pmu_chg_allowed_ma(const struct pmu_chg *c)
{
	unsigned int cap;

	if (!c->online)
		return 0;
	cap = pmu_chg_max_ma(c);
	if (c->chip->strict_detect && !c->detect)
		cap = min_t(unsigned int, cap, ILIM_UNDETECTED_MA);
	return min(max(c->source_ma, c->usb_ma), cap);
}

static int pmu_chg_write(struct pmu_chg *c, unsigned int reg, u8 val)
{
	int ret;

	if (reg != c->chip->ilim_reg) {
		dev_err(c->dev, "refusing PMU write 0x%02x = 0x%02x: only 0x%02x is ours\n",
			reg, val, c->chip->ilim_reg);
		return -EPERM;
	}
	ret = regmap_write(c->map, reg, val);
	if (!ret) {
		c->last_written = val;
		c->cur_code = val;
	}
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

/*
 * Park ilim_reg at min_code (100 mA) and confirm via readback on strict
 * chips.  Tracks unconfirmed parking so later polls retry before any
 * escalation is permitted.
 */
static int pmu_chg_park(struct pmu_chg *c, const char *reason)
{
	u8 rb = 0;
	int ret;

	ret = pmu_chg_write(c, c->chip->ilim_reg, c->chip->min_code);
	if (ret) {
		c->park_pending = true;
		dev_err(c->dev, "%s: failed to park 0x%02x at 0x%02x: %d\n",
			reason, c->chip->ilim_reg, c->chip->min_code, ret);
		return ret;
	}
	if (c->chip->strict_detect) {
		ret = pmu_chg_read(c, c->chip->ilim_reg, &rb);
		if (ret || rb > c->chip->min_code) {
			c->park_pending = true;
			dev_err(c->dev,
				"%s: park readback failed (ret=%d, 0x%02x=0x%02x)\n",
				reason, ret, c->chip->ilim_reg, rb);
			return ret ? ret : -EIO;
		}
		c->cur_code = rb;
	}
	c->park_pending = false;
	return 0;
}

/*
 * Single 12-bit conversion on the PMU's ADC channel (e.g. D1974 reg 0x44..0x46,
 * iBEC 0xbff0d05c / AppleD1974PMU 0x80f43904).  Always clears ctl_reg on exit.
 */
static int pmu_chg_adc_read_mv(struct pmu_chg *c, u8 ch, unsigned int *mv_out)
{
	const struct pmu_chg_adc *adc = &c->chip->adc;
	ktime_t deadline;
	unsigned int v = adc->start_bit, raw;
	u8 lo, hi;
	int ret, clean_ret;

	if (!adc->ctl_reg)
		return -EOPNOTSUPP;

	ret = regmap_write(c->map, adc->ctl_reg, adc->start_bit | (ch & adc->ch_mask));
	if (ret)
		return ret;

	deadline = ktime_add_ms(ktime_get(), ADC_TIMEOUT_MS);
	for (;;) {
		usleep_range(1000, 1500);
		ret = regmap_read(c->map, adc->ctl_reg, &v);
		if (ret)
			goto clear;
		if (ktime_after(ktime_get(), deadline)) {
			ret = -ETIMEDOUT;
			goto clear;
		}
		if (!(v & adc->start_bit))
			break;
	}

	ret = pmu_chg_read(c, adc->lo_reg, &lo);
	if (ret)
		goto clear;
	ret = pmu_chg_read(c, adc->hi_reg, &hi);
	if (ret)
		goto clear;

	raw = ((unsigned int)hi << 4) | (lo & 0x0f);
	if (c->chip->strict_detect && (raw == 0 || raw >= D1946_ADC_RAW_MAX)) {
		dev_warn(c->dev, "ADC ch %u saturated/zero raw=0x%03x; rejecting\n",
			 ch, raw);
		ret = -ERANGE;
		goto clear;
	}
	*mv_out = adc->mv_offset + (raw * adc->mv_fullscale) / 4096;

clear:
	clean_ret = regmap_write(c->map, adc->ctl_reg, 0);
	if (clean_ret) {
		dev_warn(c->dev, "failed to clear ADC ctl 0x%02x: %d\n",
			 adc->ctl_reg, clean_ret);
		if (!ret && c->chip->strict_detect)
			ret = clean_ret;
	}
	return ret;
}

/* Whether the board is wired for D+/D- source detection. */
static bool pmu_chg_can_detect(const struct pmu_chg *c)
{
	return c->detect;
}

/* Sample one USB data-monitor mode through the S5L PHY + PMU ADC. */
static int pmu_chg_measure_dmon(struct pmu_chg *c,
				enum apple_s5l_usbphy_dmon_mode mode,
				unsigned int settle_ms,
				unsigned int *mv_out)
{
	int ret, off_ret;

	if (!pmu_chg_can_detect(c))
		return -EOPNOTSUPP;

	ret = apple_s5l_usbphy_set_dmon(c->dmon_phy, mode);
	if (ret)
		return ret;

	msleep(settle_ms);
	ret = pmu_chg_adc_read_mv(c, c->chip->adc.dmon_ch, mv_out);
	off_ret = apple_s5l_usbphy_set_dmon(c->dmon_phy, APPLE_S5L_USBPHY_DMON_OFF);
	if (off_ret) {
		dev_warn(c->dev, "failed to turn off USB DMON: %d\n", off_ret);
		if (!ret && c->chip->strict_detect)
			ret = off_ret;
	}
	return ret;
}

static unsigned int pmu_chg_brick_bin(unsigned int mv)
{
	if (mv <= BRICK_BIN0_MAX_MV)
		return 0;
	if (mv <= BRICK_BIN1_MAX_MV)
		return 1;
	return 2;
}

/*
 * Apple USB-A BrickID classifier (12H321 AppleARMPMUCharger 0x804c7ba8 +
 * 0x804c8014, 13G37 iBEC 0xbff22d84).  Returns granted mA, or 0 if no valid
 * BrickID divider signature is present.
 */
static unsigned int pmu_chg_classify_brick(unsigned int dp_mv, unsigned int dm_mv,
					   unsigned int *id_out)
{
	static const unsigned int brick_ma[5] = { 500, 1000, 1000, 2100, 2400 };
	unsigned int ratio, id;

	if (dp_mv < BRICK_FLOOR_MV || dm_mv < BRICK_FLOOR_MV)
		return 0;

	ratio = (1000 * dm_mv) / dp_mv;
	if (ratio < 500 || ratio > 2000)
		return 0;

	if (ratio >= 1291 && ratio <= 1505)
		id = 2;
	else if (ratio >= 665 && ratio <= 775)
		id = 4;
	else
		id = 1 + pmu_chg_brick_bin(dm_mv) + 3 * pmu_chg_brick_bin(dp_mv);

	*id_out = id;
	if (id >= 1 && id <= ARRAY_SIZE(brick_ma))
		return brick_ma[id - 1];
	return 1000;
}

/*
 * Validated absolute D+/D- voltage windows for Apple BrickID 1..5 in strict
 * mode so out-of-range or saturated ratios can never grant high current.
 */
static bool pmu_chg_strict_brick_valid(unsigned int id,
				       unsigned int dp_mv, unsigned int dm_mv)
{
	switch (id) {
	case 1:	/* 2.0 V / 2.0 V -> 500 mA */
		return dp_mv >= BRICK_STRICT_2V0_MIN_MV && dp_mv <= BRICK_STRICT_2V0_MAX_MV &&
		       dm_mv >= BRICK_STRICT_2V0_MIN_MV && dm_mv <= BRICK_STRICT_2V0_MAX_MV;
	case 2:	/* 2.0 V / 2.7 V -> 1000 mA (Apple 5 W) */
		return dp_mv >= BRICK_STRICT_2V0_MIN_MV && dp_mv <= BRICK_STRICT_2V0_MAX_MV &&
		       dm_mv >= BRICK_STRICT_2V7_MIN_MV && dm_mv <= BRICK_STRICT_2V7_MAX_MV;
	case 3:	/* 2.0 V / 3.3 V -> 1000 mA */
		return dp_mv >= BRICK_STRICT_2V0_MIN_MV && dp_mv <= BRICK_STRICT_2V0_MAX_MV &&
		       dm_mv >= BRICK_STRICT_3V3_MIN_MV && dm_mv <= BRICK_STRICT_3V3_MAX_MV;
	case 4:	/* 2.7 V / 2.0 V -> 2100 mA (Apple 10 W) */
		return dp_mv >= BRICK_STRICT_2V7_MIN_MV && dp_mv <= BRICK_STRICT_2V7_MAX_MV &&
		       dm_mv >= BRICK_STRICT_2V0_MIN_MV && dm_mv <= BRICK_STRICT_2V0_MAX_MV;
	case 5:	/* 2.7 V / 2.7 V -> 2100 mA on D1946 (Apple 12 W) */
		return dp_mv >= BRICK_STRICT_2V7_MIN_MV && dp_mv <= BRICK_STRICT_2V7_MAX_MV &&
		       dm_mv >= BRICK_STRICT_2V7_MIN_MV && dm_mv <= BRICK_STRICT_2V7_MAX_MV;
	default:
		return false;
	}
}

static void pmu_chg_set_usb(struct pmu_chg *c, bool on)
{
	int ret;

	if (c->role_sw) {
		ret = usb_role_switch_set_role(c->role_sw,
					       on ? USB_ROLE_DEVICE : USB_ROLE_NONE);
		if (ret)
			dev_warn(c->dev, "cannot set USB role %s: %d\n",
				 on ? "device" : "none", ret);
		c->usb_on = on || ret;
	} else {
		c->usb_on = on;
	}

	if (!c->usb_on) {
		c->usb_ma = 0;
		c->usb_enumerated = false;
	} else {
		c->usb_enable_jiffies = jiffies;
	}
}

/*
 * Hold the gadget pull-up off for a D+/D- measurement.  A strict chip does
 * not classify dividers that a pull-up still on may distort.
 */
static bool pmu_chg_quiet_usb(struct pmu_chg *c)
{
	pmu_chg_set_usb(c, false);
	return !c->usb_on || !c->chip->strict_detect;
}

static void pmu_chg_clear_pending_sag(struct pmu_chg *c)
{
	c->sag_pending_at = 0;
	c->sag_prev_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	c->sag_prev_ma = 0;
	c->sag_prev_brick_id = 0;
}

static void pmu_chg_reset_session(struct pmu_chg *c)
{
	c->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	c->source_ma = 0;
	c->usb_ma = 0;
	c->brick_id = 0;
	c->usb_enumerated = false;
	c->dcp_checked = false;
	c->identified = false;
	c->identified_armed = false;
	c->thermal_parked = false;
	c->ceiling = 0xff;
	c->last_written = 0;
	c->logged_code = 0;
}

static void pmu_chg_log_vbus(struct pmu_chg *c, u8 ilim, bool is_armed)
{
	unsigned int i;
	int ret;
	u8 val;

	dev_info(c->dev, "VBUS on: 0x%02x = 0x%02x, %s\n", c->chip->ilim_reg, ilim,
		 is_armed ? "armed" : "disarmed");
	for (i = 0; i < c->chip->n_log_regs; i++) {
		unsigned int reg = c->chip->log_regs[i];

		ret = pmu_chg_read(c, reg, &val);
		if (ret)
			dev_warn(c->dev, "VBUS on: failed to read 0x%02x: %d\n",
				 reg, ret);
		else
			dev_info(c->dev, "VBUS on: 0x%02x = 0x%02x\n", reg, val);
	}
}

/*
 * iOS leaves the USB input suspended when it goes to sleep on the battery,
 * and a boot it starts in that state (kloader with no cable) hands the bit
 * over set: a source plugged in later then feeds neither the system nor the
 * battery, whatever the input limit says.  Nothing else here would clear it.
 * Caller holds c->lock.
 */
static void pmu_chg_resume_input(struct pmu_chg *c)
{
	u8 val;
	int ret;

	if (!c->chip->insusp_mask || pmu_chg_read(c, c->chip->insusp_reg, &val) ||
	    !(val & c->chip->insusp_mask))
		return;
	/* Not pmu_chg_write(): that one is for the input limit and tracks it. */
	ret = regmap_update_bits(c->map, c->chip->insusp_reg, c->chip->insusp_mask, 0);
	if (ret)
		dev_warn(c->dev, "VBUS on: input left suspended (0x%02x = 0x%02x): %d\n",
			 c->chip->insusp_reg, val, ret);
	else
		dev_info(c->dev, "VBUS on: input was suspended (0x%02x = 0x%02x): resumed\n",
			 c->chip->insusp_reg, val);
}

/*
 * Identify the newly attached power source with the input limit parked at
 * 100 mA and the USB gadget pull-up held off.  Caller holds c->lock.
 */
static void pmu_chg_identify(struct pmu_chg *c, bool is_armed)
{
	unsigned int dp_mv = 0, dm_mv = 0, dp2_mv = 0, dm2_mv = 0;
	unsigned int pri_mv = 0, brick_id = 0, brick_id2 = 0;
	unsigned int brick_ma, brick_ma2;
	u8 st = 0;
	int ret;

	pmu_chg_reset_session(c);

	/* Start every attachment conservative at 100 mA. */
	if (is_armed && (c->cur_code > c->chip->min_code || c->park_pending)) {
		ret = pmu_chg_park(c, "identify");
		if (ret && c->chip->strict_detect)
			return;
	}
	if (is_armed)
		pmu_chg_resume_input(c);

	/*
	 * Hold USB pull-up off while measuring D+/D- so the 1.5 kOhm D+
	 * pull-up does not distort Apple BrickID voltage dividers.
	 */
	if (pmu_chg_can_detect(c) && pmu_chg_quiet_usb(c)) {
		msleep(ATTACH_SETTLE_MS);

		ret = pmu_chg_read(c, c->chip->status0_reg, &st);
		if (ret || !(st & c->chip->vbus_mask)) {
			c->online = false;
			if (!ret)
				pmu_chg_clear_pending_sag(c);
			return;
		}

		ret = pmu_chg_measure_dmon(c, APPLE_S5L_USBPHY_DMON_DM,
					   DMON_SETTLE_MS, &dm_mv);
		if (!ret)
			ret = pmu_chg_measure_dmon(c, APPLE_S5L_USBPHY_DMON_DP,
						   DMON_SETTLE_MS, &dp_mv);
		if (!ret && c->chip->strict_detect) {
			ret = pmu_chg_measure_dmon(c, APPLE_S5L_USBPHY_DMON_DM,
						   DMON_SETTLE_MS, &dm2_mv);
			if (!ret)
				ret = pmu_chg_measure_dmon(c, APPLE_S5L_USBPHY_DMON_DP,
							   DMON_SETTLE_MS, &dp2_mv);
			if (!ret && (abs((int)dp_mv - (int)dp2_mv) > BRICK_STRICT_SAMPLE_DELTA_MV ||
				     abs((int)dm_mv - (int)dm2_mv) > BRICK_STRICT_SAMPLE_DELTA_MV)) {
				dev_warn(c->dev,
					 "inconsistent D+/D- samples (%u/%u vs %u/%u mV); rejecting\n",
					 dp_mv, dm_mv, dp2_mv, dm2_mv);
				ret = -EAGAIN;
			}
		}
		if (!ret && c->chip->strict_detect) {
			int st_ret = pmu_chg_read(c, c->chip->status0_reg, &st);

			if (st_ret || !(st & c->chip->vbus_mask)) {
				c->online = false;
				if (!st_ret)
					pmu_chg_clear_pending_sag(c);
				return;
			}
		}
		if (ret) {
			dev_warn(c->dev, "D+/D- measurement failed: %d\n", ret);
		} else {
			brick_ma = pmu_chg_classify_brick(dp_mv, dm_mv, &brick_id);
			if (brick_ma && c->chip->strict_detect) {
				brick_ma2 = pmu_chg_classify_brick(dp2_mv, dm2_mv, &brick_id2);
				if (!brick_ma2 || brick_id != brick_id2 ||
				    brick_id > BRICK_ID_TABLE_MAX ||
				    !pmu_chg_strict_brick_valid(brick_id, dp_mv, dm_mv) ||
				    !pmu_chg_strict_brick_valid(brick_id2, dp2_mv, dm2_mv)) {
					dev_info(c->dev,
						 "BrickID %u/%u (D+ %u/%u mV, D- %u/%u mV) failed strict validation: not granted\n",
						 brick_id, brick_id2, dp_mv, dp2_mv, dm_mv, dm2_mv);
					brick_ma = 0;
				}
			}
			if (brick_ma) {
				c->usb_type = POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID;
				c->brick_id = brick_id;
				c->source_ma = min(brick_ma, pmu_chg_max_ma(c));
				c->identified = true;
				c->identified_armed = is_armed;
				dev_info(c->dev,
					 "source: Apple BrickID %u (D+ %u mV, D- %u mV), %u mA\n",
					 brick_id, dp_mv, dm_mv, c->source_ma);
				return;
			}

			/* Hardware BC1.2 primary detection on phy-version >= 4 */
			ret = pmu_chg_measure_dmon(c, APPLE_S5L_USBPHY_DMON_BC12_PRIMARY,
						   DMON_BC12_SETTLE_MS, &pri_mv);
			if (!ret && pri_mv >= BC12_PRI_MIN_MV && pri_mv <= BC12_PRI_MAX_MV) {
				c->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
				c->source_ma = min_t(unsigned int, ILIM_BC12_DCP_MA,
						     pmu_chg_max_ma(c));
				c->identified = true;
				c->identified_armed = is_armed;
				pmu_chg_set_usb(c, true);
				dev_info(c->dev,
					 "source: BC1.2 charging port (primary %u mV), %u mA\n",
					 pri_mv, c->source_ma);
				return;
			}

			dev_info(c->dev,
				 "source: no BrickID (D+ %u mV, D- %u mV); awaiting USB host\n",
				 dp_mv, dm_mv);
		}
	}

	/* No BrickID or hardware BC1.2: release USB so a host can enumerate. */
	pmu_chg_set_usb(c, true);
	c->identified = true;
	c->identified_armed = is_armed;

	/*
	 * Without D+/D- wiring nothing here can tell a charger from a host
	 * port, and the 1.5 s check below would end at the 500 mA fallback on
	 * every source. Keep the fixed target such boards always had; a source
	 * that cannot give it sags and gets the usual backoff.
	 */
	if (!pmu_chg_can_detect(c)) {
		c->source_ma = min_t(unsigned int, ILIM_UNDETECTED_MA,
				     pmu_chg_max_ma(c));
		dev_info(c->dev, "source: not detectable on this board, %u mA\n",
			 c->source_ma);
	}
}

/*
 * After DCP_WAIT_MS with no USB host bus reset or configuration, passively
 * check whether the gadget's 1.5 kOhm D+ pull-up has pulled D- high (shorted
 * D+/D- BC1.2 DCP charger) or left D- low (unidentified wall charger).
 * Only ever runs when !c->usb_enumerated, so active USB sessions are untouched.
 */
static bool pmu_chg_check_no_host(struct pmu_chg *c)
{
	unsigned int dm_mv = 0;
	int ret;

	if (!c->online || !c->identified || c->usb_enumerated ||
	    c->source_ma || c->dcp_checked)
		return false;

	if (time_before(jiffies, c->usb_enable_jiffies + msecs_to_jiffies(DCP_WAIT_MS)))
		return false;

	c->dcp_checked = true;

	if (pmu_chg_can_detect(c) && !c->chip->strict_detect) {
		ret = pmu_chg_measure_dmon(c, APPLE_S5L_USBPHY_DMON_DM,
					   DMON_SETTLE_MS, &dm_mv);
		if (!ret && dm_mv >= SHORTED_DCP_DM_MV) {
			c->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
			c->source_ma = min_t(unsigned int, ILIM_BC12_DCP_MA,
					     pmu_chg_max_ma(c));
			pmu_chg_set_usb(c, false);
			dev_info(c->dev,
				 "source: BC1.2 DCP (shorted D+/D-, D- %u mV), %u mA\n",
				 dm_mv, c->source_ma);
			return true;
		}
		dev_info(c->dev,
			 "source: unidentified (no USB host, D- %u mV), %u mA fallback\n",
			 dm_mv, ILIM_FALLBACK_MA);
	} else {
		dev_info(c->dev, "source: unidentified, %u mA fallback\n",
			 ILIM_FALLBACK_MA);
	}

	c->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	c->source_ma = min_t(unsigned int, ILIM_FALLBACK_MA, pmu_chg_max_ma(c));
	return true;
}

static void pmu_chg_sagged(struct pmu_chg *c, u8 at)
{
	c->ceiling = max_t(int, c->chip->min_code, at - c->chip->ramp_step);
	dev_warn(c->dev, "VBUS sagged at 0x%02x: limiting USB input current to %u mA until unplugged\n",
		 at, pmu_chg_code_to_ma(c, c->ceiling));
}

static void pmu_chg_resolve_pending_sag(struct pmu_chg *c)
{
	bool resolved = false, same_source = false;

	if (!c->sag_pending_at || !c->identified)
		return;

	if (c->usb_type == POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID) {
		resolved = true;
		same_source = c->sag_prev_type == POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID &&
			      c->brick_id == c->sag_prev_brick_id &&
			      c->source_ma == c->sag_prev_ma && c->brick_id > 0;
	} else if (c->usb_enumerated && c->usb_ma > ILIM_HANDOFF_MA) {
		resolved = true;
		same_source = c->sag_prev_type == c->usb_type &&
			      c->usb_ma == c->sag_prev_ma;
	} else if (c->dcp_checked && c->source_ma > 0) {
		resolved = true;
		same_source = c->sag_prev_type == c->usb_type &&
			      c->source_ma == c->sag_prev_ma;
	}

	if (!resolved)
		return;
	if (same_source)
		pmu_chg_sagged(c, c->sag_pending_at);
	pmu_chg_clear_pending_sag(c);
}

/* Ramp ilim_reg from cur up to target, ~100 mA every 10 ms, watching for a sag. */
static void pmu_chg_ramp(struct pmu_chg *c, u8 cur, u8 target)
{
	while (cur < target) {
		u8 next = min_t(int, cur + c->chip->ramp_step, target), rb;

		if (pmu_chg_write(c, c->chip->ilim_reg, next))
			return;
		msleep(ILIM_STEP_MS);
		if (pmu_chg_read(c, c->chip->ilim_reg, &rb))
			return;
		c->cur_code = rb;
		if (rb == c->chip->min_code && next > c->chip->min_code) {
			if (c->chip->strict_detect && pmu_chg_can_detect(c)) {
				dev_warn(c->dev,
					 "0x%02x fell to 0x%02x during ramp at 0x%02x; staying at 100 mA to re-identify\n",
					 c->chip->ilim_reg, rb, next);
				c->sag_prev_type = c->usb_type;
				c->sag_prev_ma = pmu_chg_allowed_ma(c);
				c->sag_prev_brick_id = c->brick_id;
				c->sag_pending_at = next;
				c->identified = false;
				c->source_ma = 0;
				c->brick_id = 0;
				c->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
				c->last_written = c->chip->min_code;
				return;
			}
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

static bool pmu_chg_battery_hot(struct pmu_chg *c)
{
	union power_supply_propval t;
	struct power_supply *bat = power_supply_get_by_name("battery");

	if (!bat) {
		c->hot = true;
		return true;
	}
	if (power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &t)) {
		/* Missing temperature is not permission to raise the input limit.
		 * Keep the existing hysteresis before accepting a cool sample again.
		 * The minimum input profile is derating, not proven charge cutoff.
		 */
		c->hot = true;
	} else {
		if (!c->hot && t.intval > HOT_DECI_C) {
			c->hot = true;
			dev_warn(c->dev, "battery at %d.%d C: input limited to 100 mA\n",
				 t.intval / 10, t.intval % 10);
		} else if (c->hot && t.intval < COOL_DECI_C) {
			c->hot = false;
			dev_info(c->dev, "battery back to %d.%d C\n", t.intval / 10, t.intval % 10);
		}
	}
	power_supply_put(bat);
	return c->hot;
}

static u8 pmu_chg_target(struct pmu_chg *c)
{
	unsigned int ma = pmu_chg_allowed_ma(c);
	u8 code;

	if (ma <= ILIM_HANDOFF_MA)
		return c->chip->min_code;

	code = c->chip->ma_to_code(c, ma);
	if (c->ceiling != 0xff)
		code = min(code, c->ceiling);
	if (pmu_chg_battery_hot(c))
		code = c->chip->min_code;
	return code;
}

static void pmu_chg_work(struct work_struct *w)
{
	struct pmu_chg *c = container_of(to_delayed_work(w), struct pmu_chg, work);
	bool is_armed = READ_ONCE(armed), online, changed = false;
	unsigned int poll_ms = POLL_OFFLINE_MS;
	u8 st, cur, target, old_code;

	mutex_lock(&c->lock);
	if (c->stopping) {
		mutex_unlock(&c->lock);
		return;
	}
	old_code = c->cur_code;

	if (c->was_armed && !is_armed) {
		if (c->chip->strict_detect && pmu_chg_can_detect(c)) {
			pmu_chg_reset_session(c);
			pmu_chg_clear_pending_sag(c);
		} else {
			c->last_written = 0;
			c->logged_code = 0;
		}
		c->was_armed = false;
		changed = true;
		if (pmu_chg_park(c, "disarm"))
			goto out;
		dev_info(c->dev, "disarmed: 0x%02x back to 0x%02x (%u mA)\n",
			 c->chip->ilim_reg, c->chip->min_code,
			 pmu_chg_code_to_ma(c, c->chip->min_code));
		goto out;
	}

	if (pmu_chg_read(c, c->chip->status0_reg, &st) ||
	    pmu_chg_read(c, c->chip->ilim_reg, &cur))
		goto out;
	c->cur_code = cur;

	online = !!(st & c->chip->vbus_mask);
	if (online != c->online) {
		c->online = online;
		changed = true;
		if (online) {
			pmu_chg_log_vbus(c, cur, is_armed);
			pmu_chg_identify(c, is_armed);
			if (!c->online || !c->identified)
				goto out;
			if (pmu_chg_read(c, c->chip->ilim_reg, &cur))
				goto out;
			c->cur_code = cur;
		} else {
			dev_info(c->dev, "VBUS off: dropping 0x%02x to 0x%02x\n",
				 c->chip->ilim_reg, c->chip->min_code);
			if (is_armed && (cur > c->chip->min_code || c->park_pending))
				pmu_chg_park(c, "vbus-off");
			pmu_chg_reset_session(c);
			pmu_chg_clear_pending_sag(c);
			pmu_chg_set_usb(c, false);
			goto out;
		}
	}

	if (!online) {
		if (is_armed && c->park_pending)
			pmu_chg_park(c, "offline-retry");
		goto out;
	}

	poll_ms = POLL_ONLINE_MS;

	/*
	 * In strict mode, never escalate a grant that was established while
	 * disarmed or while thermally parked at 100 mA: the source could have
	 * been swapped while parked without triggering an ilim drop.
	 */
	if (c->chip->strict_detect && c->park_pending) {
		c->identified = false;
		if (is_armed && pmu_chg_park(c, "online-park-retry"))
			goto out;
	}

	if (c->chip->strict_detect && pmu_chg_can_detect(c) && c->identified) {
		if (is_armed && !c->identified_armed && c->source_ma > ILIM_FALLBACK_MA) {
			dev_info(c->dev, "re-identifying before arming strict grant\n");
			c->identified = false;
		} else if (c->thermal_parked && !pmu_chg_battery_hot(c)) {
			dev_info(c->dev, "re-identifying after thermal derating cleared\n");
			c->thermal_parked = false;
			c->identified = false;
		}
	}

	/* First work run after probe, resume, disarm/thermal clear, or ramp-drop. */
	if (!c->identified) {
		pmu_chg_identify(c, is_armed);
		changed = true;
		if (!c->online || !c->identified)
			goto out;
		if (pmu_chg_read(c, c->chip->ilim_reg, &cur))
			goto out;
		c->cur_code = cur;
	}

	/*
	 * Steady state: if the PMU dropped ilim back to 0x02, it was either a
	 * VBUS sag on the current charger or a fast unplug/replug within one
	 * poll interval.
	 *
	 * During a USB host session (a computer or hub port) it is a sag: an
	 * unplug ends the session through vbus_draw(0) before this runs. Step
	 * the host-port limit down and keep it there until unplug; never drop
	 * the USB link for it, USB serial and SSH run over it. A board that
	 * cannot detect sources has nothing to re-identify either.
	 */
	if (is_armed && cur == c->chip->min_code && c->last_written > c->chip->min_code &&
	    (c->usb_enumerated || !pmu_chg_can_detect(c))) {
		pmu_chg_sagged(c, c->last_written);
		c->last_written = c->chip->min_code;
		changed = true;
	} else if (is_armed && cur == c->chip->min_code &&
		   c->last_written > c->chip->min_code) {
		/*
		 * A dedicated source: re-identify so a stale grant never
		 * carries across a swap; if the same source returns, apply
		 * sag backoff.
		 */
		enum power_supply_usb_type prev_type = c->usb_type;
		unsigned int prev_source = pmu_chg_allowed_ma(c);
		u8 prev_brick_id = c->brick_id;
		u8 sagged_at = c->last_written;

		dev_info(c->dev, "0x%02x dropped to 0x%02x from 0x%02x; re-identifying\n",
			 c->chip->ilim_reg, cur, sagged_at);
		c->sag_prev_type = prev_type;
		c->sag_prev_ma = prev_source;
		c->sag_prev_brick_id = prev_brick_id;
		c->sag_pending_at = sagged_at;
		pmu_chg_identify(c, is_armed);
		changed = true;
		if (!c->online || !c->identified)
			goto out;
		if (pmu_chg_read(c, c->chip->ilim_reg, &cur))
			goto out;
		c->cur_code = cur;
	}

	if (pmu_chg_check_no_host(c))
		changed = true;

	pmu_chg_resolve_pending_sag(c);

	target = pmu_chg_target(c);
	if (c->chip->strict_detect && pmu_chg_can_detect(c) && c->hot) {
		c->thermal_parked = true;
		if (c->source_ma > ILIM_FALLBACK_MA) {
			c->source_ma = 0;
			c->brick_id = 0;
			c->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		}
	}
	if (!is_armed) {
		if (cur != target && target != c->logged_code) {
			dev_info(c->dev, "disarmed: would set 0x%02x 0x%02x -> 0x%02x (%u mA)\n",
				 c->chip->ilim_reg, cur, target,
				 pmu_chg_code_to_ma(c, target));
			c->logged_code = target;
		}
		goto out;
	}
	c->was_armed = true;

	if (cur < target)
		pmu_chg_ramp(c, cur, target);
	else if (cur > target)
		pmu_chg_write(c, c->chip->ilim_reg, target);

	if (c->cur_code != old_code)
		changed = true;

out:
	if (!c->stopping)
		queue_delayed_work(system_freezable_wq, &c->work,
				   msecs_to_jiffies(poll_ms));
	mutex_unlock(&c->lock);
	if (changed)
		power_supply_changed(c->psy);
}

static int pmu_chg_get(struct power_supply *psy, enum power_supply_property psp,
		       union power_supply_propval *val)
{
	struct pmu_chg *c = power_supply_get_drvdata(psy);

	mutex_lock(&c->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = c->online;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = c->online ? c->usb_type : POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = pmu_chg_allowed_ma(c) * 1000;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = pmu_chg_code_to_ma(c, c->cur_code) * 1000;
		break;
	default:
		mutex_unlock(&c->lock);
		return -EINVAL;
	}
	mutex_unlock(&c->lock);
	return 0;
}

/*
 * In-kernel USB gadget vbus_draw callback from dwc2 (via usb-psy-name):
 * receives 0 on disconnect, 100 mA on reset/unconfigured, 500 mA on
 * SET_CONFIGURATION, 2 mA on suspend, or 500 + extra on an Apple host's
 * 0x40 vendor grant.  Not writable from userspace.
 */
static int pmu_chg_set(struct power_supply *psy, enum power_supply_property psp,
		       const union power_supply_propval *val)
{
	struct pmu_chg *c = power_supply_get_drvdata(psy);
	unsigned int report_ma, accept_ma, old_ma;
	bool changed = false;

	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)
		return -EINVAL;

	mutex_lock(&c->lock);
	if (c->stopping) {
		mutex_unlock(&c->lock);
		return 0;
	}
	old_ma = c->usb_ma;
	report_ma = max(val->intval, 0) / 1000;
	accept_ma = c->online && c->usb_on ? min(report_ma, pmu_chg_max_ma(c)) : 0;

	if (c->online && c->usb_on && report_ma > 0) {
		c->usb_enumerated = true;
		c->dcp_checked = true;
		if (c->usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN) {
			c->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
			/* Undetectable boards keep their fixed target. */
			if (pmu_chg_can_detect(c))
				c->source_ma = 0;
			changed = true;
		}
	} else if (report_ma == 0) {
		c->usb_enumerated = false;
	}

	c->usb_ma = accept_ma;
	if (c->usb_ma != old_ma) {
		dev_info(c->dev, "USB host allowance: %u mA (reported %u mA)\n",
			 c->usb_ma, report_ma);
		c->logged_code = 0;
		changed = true;
	}
	if (changed && !c->stopping)
		mod_delayed_work(system_freezable_wq, &c->work, 0);
	mutex_unlock(&c->lock);

	if (changed)
		power_supply_changed(psy);
	return 0;
}

static enum power_supply_property pmu_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static char *pmu_chg_supplied_to[] = { "battery" };

static const struct power_supply_desc pmu_chg_desc = {
	.name = "apple-pmu-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
	.properties = pmu_chg_props,
	.num_properties = ARRAY_SIZE(pmu_chg_props),
	.get_property = pmu_chg_get,
	.set_property = pmu_chg_set,
};

static void pmu_chg_put_role_switch(void *data)
{
	usb_role_switch_put(data);
}

static int pmu_chg_probe(struct platform_device *pdev)
{
	struct apple_pmu_i2c *pmu = dev_get_drvdata(pdev->dev.parent);
	const struct pmu_chg_chip *chip = of_device_get_match_data(&pdev->dev);
	struct power_supply_config cfg = {};
	struct pmu_chg *c;
	u32 dt_max_ua;
	u8 st, id = 0;
	int ret;

	if (!chip)
		return -EINVAL;

	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = &pdev->dev;
	c->map = pmu->regmap;
	c->chip = chip;
	c->board_max_ma = chip->hard_max_ma;
	if (!of_property_read_u32(pdev->dev.of_node,
				  "input-current-limit-microamp", &dt_max_ua))
		c->board_max_ma = clamp_t(unsigned int, dt_max_ua / 1000,
					  ILIM_HANDOFF_MA, chip->hard_max_ma);
	c->ceiling = 0xff;
	c->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	mutex_init(&c->lock);

	c->dmon_phy = devm_phy_optional_get(&pdev->dev, "dmon");
	if (IS_ERR(c->dmon_phy))
		return dev_err_probe(&pdev->dev, PTR_ERR(c->dmon_phy),
				     "USB data monitor PHY not ready\n");

	c->role_sw = usb_role_switch_get(&pdev->dev);
	if (IS_ERR(c->role_sw))
		return dev_err_probe(&pdev->dev, PTR_ERR(c->role_sw),
				     "USB role switch not ready\n");
	if (c->role_sw) {
		ret = devm_add_action_or_reset(&pdev->dev, pmu_chg_put_role_switch,
					       c->role_sw);
		if (ret)
			return ret;
	}

	c->detect = c->dmon_phy && chip->adc.ctl_reg;
	if (chip->strict_detect) {
		c->detect = c->detect && c->role_sw && d1946_brickid;
		dev_info(&pdev->dev, "BrickID detection %s\n",
			 c->detect ? "on (experimental)" : "off");
	}

	if (pmu_chg_read(c, chip->ilim_reg, &c->probe_code) ||
	    pmu_chg_read(c, chip->status0_reg, &st))
		return -EIO;
	c->cur_code = c->probe_code;
	if (chip->has_chip_rev && !pmu_chg_read(c, D1974_CHIP_ID, &id))
		c->chip_rev = id & 0x0f;
	c->online = !!(st & chip->vbus_mask);
	if (c->online)
		pmu_chg_log_vbus(c, c->probe_code, READ_ONCE(armed));
	else
		pmu_chg_set_usb(c, false);

	cfg.drv_data = c;
	cfg.fwnode = dev_fwnode(&pdev->dev);
	cfg.supplied_to = pmu_chg_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(pmu_chg_supplied_to);
	c->psy = devm_power_supply_register(&pdev->dev, &pmu_chg_desc, &cfg);
	if (IS_ERR(c->psy))
		return PTR_ERR(c->psy);
	platform_set_drvdata(pdev, c);

	ret = devm_delayed_work_autocancel(&pdev->dev, &c->work, pmu_chg_work);
	if (ret)
		return ret;
	/* Identify immediately when VBUS is already present at probe. */
	queue_delayed_work(system_freezable_wq, &c->work,
			   c->online ? 0 : msecs_to_jiffies(POLL_OFFLINE_MS));

	dev_info(&pdev->dev,
		 "%s: 0x%02x = 0x%02x (%u mA) at probe, status0 0x%02x (VBUS %s), max %u mA, %s\n",
		 chip->name, chip->ilim_reg, c->probe_code,
		 pmu_chg_code_to_ma(c, c->probe_code), st,
		 c->online ? "on" : "off", c->board_max_ma,
		 armed ? "armed" : "disarmed (log only)");
	return 0;
}

static void pmu_chg_teardown(struct pmu_chg *c, const char *reason)
{
	mutex_lock(&c->lock);
	c->stopping = true;
	mutex_unlock(&c->lock);
	cancel_delayed_work_sync(&c->work);
	mutex_lock(&c->lock);
	if (READ_ONCE(armed))
		pmu_chg_park(c, reason);
	pmu_chg_set_usb(c, true);
	mutex_unlock(&c->lock);
}

static void pmu_chg_remove(struct platform_device *pdev)
{
	struct pmu_chg *c = platform_get_drvdata(pdev);

	if (c)
		pmu_chg_teardown(c, "remove");
}

static void pmu_chg_shutdown(struct platform_device *pdev)
{
	struct pmu_chg *c = platform_get_drvdata(pdev);

	if (c)
		pmu_chg_teardown(c, "shutdown");
}

static int pmu_chg_resume(struct device *dev)
{
	struct pmu_chg *c = dev_get_drvdata(dev);

	if (!c || !c->chip->strict_detect || !c->detect)
		return 0;

	mutex_lock(&c->lock);
	if (!c->stopping) {
		if (READ_ONCE(armed))
			pmu_chg_park(c, "resume");
		pmu_chg_reset_session(c);
		pmu_chg_clear_pending_sag(c);
		mod_delayed_work(system_freezable_wq, &c->work, 0);
	}
	mutex_unlock(&c->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pmu_chg_pm_ops, NULL, pmu_chg_resume);

static const struct of_device_id pmu_chg_of_match[] = {
	{ .compatible = "apple,pmu-d1881-charger", .data = &pmu_d1881_chip },
	{ .compatible = "apple,pmu-d1946-charger", .data = &pmu_d1946_chip },
	{ .compatible = "apple,pmu-d1972-charger", .data = &pmu_d1972_chip },
	{ .compatible = "apple,pmu-d1974-charger", .data = &pmu_d1974_chip },
	{ .compatible = "apple,pmu-d2018-charger", .data = &pmu_d2018_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, pmu_chg_of_match);

static struct platform_driver pmu_chg_driver = {
	.probe = pmu_chg_probe,
	.remove = pmu_chg_remove,
	.shutdown = pmu_chg_shutdown,
	.driver = {
		.name = "apple-pmu-charger",
		.of_match_table = pmu_chg_of_match,
		.pm = pm_sleep_ptr(&pmu_chg_pm_ops),
	},
};
module_platform_driver(pmu_chg_driver);

MODULE_DESCRIPTION("Apple Dialog PMU adaptive USB charger (D1946/D1974)");
MODULE_LICENSE("GPL");

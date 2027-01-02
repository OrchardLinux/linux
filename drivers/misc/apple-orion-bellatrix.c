// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple Orion Bellatrix Smart Connector Controller Driver
 *
 * Manages the Apple Bellatrix ("orion,bellatrix") Smart Connector IC over I2C:
 *   - Accessory attach/detach & fault detection (AOP GPIO level-high IRQ)
 *   - Safe 5V accessory power ramp (50 mA -> Digital ID check -> 1000 mA)
 *   - Low-Speed IDBus 0xF0/0xF1 HSAID link-upgrade handshake
 *   - High-Speed HSAID UART analog mux switching & safety teardown
 *
 * Hardware safety fences (Phase 2b):
 *   - NEVER modifies CONFIG2 (0x01) bits [1:0] (input power / pass-through).
 *   - ALWAYS starts accessory power at 50 mA and verifies Digital ID CRC-8 +
 *     BD/HSAID capability + zero FAULTA/FAULTB before raising to high current.
 *   - Unconditionally drops 5V boost GPIO LOW, sets ACC_PWR_DISABLE=1, and
 *     exits HS mode on detach, fault, suspend, remove, or shutdown.
 *
 * Copyright (C) 2026 Orchard Contributors
 */

#include <linux/apple-orion.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

static bool allow_hinge_charging;
module_param(allow_hinge_charging, bool, 0644);
MODULE_PARM_DESC(allow_hinge_charging,
		 "Allow 5V Smart Connector hinge pass-through charging (default: false)");

static bool allow_hinge_hv;
module_param(allow_hinge_hv, bool, 0644);
MODULE_PARM_DESC(allow_hinge_hv,
		 "Allow opt-in 9V (22.5W) Smart Connector hinge charging via CHHV/PDO[2] (default: false)");

static bool clear_fake_d1;
module_param(clear_fake_d1, bool, 0644);
MODULE_PARM_DESC(clear_fake_d1,
		 "Diagnostic: clear phantom Dock 1 claim before Dock 2 Stage 0/Phase 1 if D1FS==D1FV==D1AP==0 (default: false)");

static bool probe_d2db_pulse;
module_param(probe_d2db_pulse, bool, 0644);
MODULE_PARM_DESC(probe_d2db_pulse,
		 "Diagnostic: pulse D2DB 1->0 (~100 ms) across Dock 2 Phase 1 contract wait (default: false)");

static bool probe_2pdo_d2sc;
module_param(probe_2pdo_d2sc, bool, 0644);
MODULE_PARM_DESC(probe_2pdo_d2sc,
		 "Diagnostic: publish 2-PDO (5V+9V) D2SC in Phase 1 while keeping 5V-only Request/FET fence (default: false)");

static bool probe_post_chis_recommit;
module_param(probe_post_chis_recommit, bool, 0644);
MODULE_PARM_DESC(probe_post_chis_recommit,
		 "Diagnostic: enforce >=50 ms gap after 0x71010201 before Phase 1 and re-commit Phase 2 at +250 ms if CHIS==1 (default: false)");

static bool probe_post_vbus_d2sc;
module_param(probe_post_vbus_d2sc, bool, 0644);
MODULE_PARM_DESC(probe_post_vbus_d2sc,
		 "Diagnostic: probe post-VBUS (CHIS==1) 1-PDO -> 2-PDO -> 1-PDO D2SC+D2NO=1 with D2DB=0 under 5V fence (default: false)");

static unsigned int auto_chi1_5v_ma;
module_param(auto_chi1_5v_ma, uint, 0644);
MODULE_PARM_DESC(auto_chi1_5v_ma,
		 "Opt-in 5V hinge CHI1 input current cap in mA to auto-arm after Stage B Phase 2 when D2PS==0 (0=disabled, safe J320 value=900)");

/* Bellatrix I2C Register Map */
#define BELLATRIX_REG_CONFIG		0x00
#define BELLATRIX_REG_CONFIG2		0x01
#define BELLATRIX_REG_PWROUT		0x02
#define BELLATRIX_REG_TWKMINHSAID	0x03
#define BELLATRIX_REG_IDBUS_CMD		0x05
#define BELLATRIX_REG_HS_CFG		0x06
#define BELLATRIX_REG_STATUS0		0x0c
#define BELLATRIX_REG_EVENT0		0x0d
#define BELLATRIX_REG_EVENT0_MASK	0x0e
#define BELLATRIX_REG_FAULTA		0x10
#define BELLATRIX_REG_FAULTB		0x11
#define BELLATRIX_REG_STATUS1		0x16
#define BELLATRIX_REG_STATUS2		0x17
#define BELLATRIX_REG_IDBUS_FIFO	0x20
#define BELLATRIX_REG_IDBUS_RXLEN	0x60
#define BELLATRIX_REG_IDBUS_TXCTL	0x61
#define BELLATRIX_REG_SYSID_2		0x73
#define BELLATRIX_REG_DIGID_FIFO	0x74
#define BELLATRIX_REG_ADC_CMD		0xa0
#define BELLATRIX_REG_ADC_STATUS	0xa2
#define BELLATRIX_REG_ADC_LOW		0xa4
#define BELLATRIX_REG_ADC_HIGH		0xa5
#define BELLATRIX_REG_CHIP_REV		0xd1

/* Silicon IDs and constants */
#define BELLATRIX_CHIP_ID_VALUE		0x74
#define BELLATRIX_CHIP_REV_11		0x11
#define BELLATRIX_CHIP_REV_A0		0xa0
#define BELLATRIX_TWKMINHSAID_A0	0x38
#define BELLATRIX_DIGID_MAGIC		0x75

/* Reg 0x00 CONFIG bits */
#define BELLATRIX_CFG_SUSPEND		BIT(0)
#define BELLATRIX_CFG_HS_MODE		BIT(2)
#define BELLATRIX_CFG_ADC_EN		BIT(4)
#define BELLATRIX_CFG_DATANOCHECK_ACC	BIT(5)

/* Reg 0x01 CONFIG2 bits */
#define BELLATRIX_CFG2_IN_PWR_CONNECT	BIT(0) /* connectInputPower */
#define BELLATRIX_CFG2_IN_PWR_MASK	GENMASK(1, 0)
#define BELLATRIX_CFG2_ROLE_CONSUMER	BIT(4) /* Sink / Consumer preferred */
#define BELLATRIX_CFG2_ROLE_PROVIDER	BIT(5) /* Source / Provider preferred */
#define BELLATRIX_CFG2_ROLE_MASK	GENMASK(5, 4)
#define BELLATRIX_CFG2_ACC_PWR_DISABLE	BIT(6) /* active-low: 0=ON, 1=OFF */

/* Reg 0x02 PWROUT current limit selectors */
#define BELLATRIX_PWROUT_MASK		GENMASK(2, 0)
#define BELLATRIX_PWROUT_50MA		0x00
#define BELLATRIX_PWROUT_LOW_HIGH	0x02 /* < 1000 mA */
#define BELLATRIX_PWROUT_1000MA		0x03 /* 1000..1999 mA */
#define BELLATRIX_PWROUT_2000MA		0x04 /* >= 2000 mA */

/* Reg 0x05 IDBUS_CMD */
#define BELLATRIX_IDBUS_CMD_BREAK	0x04 /* sendBreak (+20 ms) */
#define BELLATRIX_IDBUS_CMD_BUS_RESET	0x08 /* sendBusReset (+500 us, 0x00) */

/* Reg 0x06 HS_CFG bits [5:4] (rev 0xA0 polarity: 0x00=HS, 0x20=LS) */
#define BELLATRIX_HS_CFG_MASK		GENMASK(5, 4)
#define BELLATRIX_HS_CFG_HS		0x00
#define BELLATRIX_HS_CFG_LS_A0		0x20

/* Reg 0x0C STATUS0 bits (CON_DET_L active-low: 0=connected, 1=detached) */
#define BELLATRIX_STATUS0_NO_CON_DET	BIT(2)

/* Reg 0x11 FAULTB bits (rev 0xA0/0x11 interruptAction semantics) */
#define BELLATRIX_FAULTB_DOCK_REM	BIT(2) /* non-fatal "Dock Removed?" observed on detach */
#define BELLATRIX_FAULTB_EXT_VBUS	BIT(3) /* secondary/USB-C ext_vbus transition (tbnz #3) */
#define BELLATRIX_FAULTB_PCDNAF		BIT(4) /* PCDNAF: set CONFIG.DNC for 10 s (tbz #4) */

/* Reg 0x16 STATUS1 bits */
#define BELLATRIX_STATUS1_EXT_VBUS	BIT(1) /* secondary/USB-C ext_vbus */
#define BELLATRIX_STATUS1_ACC_PWR_CONN	BIT(3) /* acc_pwr input switch active */

/* Reg 0x17 STATUS2 bits (AppleOrionIC::getConDet role polarity) */
#define BELLATRIX_STATUS2_PROVIDER	BIT(0) /* role 2: host Provider */
#define BELLATRIX_STATUS2_CONSUMER	BIT(1) /* role 1: acc_pwr Consumer */

/* Internal ADC1 Smart Connector acc_pwr VBUS measurement (6 mV per LSB) */
#define BELLATRIX_ADC_CH_VBUS		1
#define BELLATRIX_ADC_DONE		BIT(0)
#define BELLATRIX_ADC_MV_PER_LSB	6
#define BELLATRIX_VBUS_PRESENT_MV	2500
#define BELLATRIX_VBUS_5V_MIN_MV	4400
#define BELLATRIX_VBUS_5V_MAX_MV	5600
#define BELLATRIX_VBUS_5V_NOMINAL_MV	5000
#define BELLATRIX_VBUS_9V_DIAG_MV	9000
#define BELLATRIX_VBUS_9V_NOMINAL_MV	9000U
#define BELLATRIX_VBUS_9V_ADC_MIN_MV	5800
#define BELLATRIX_VBUS_9V_SETTLE_MIN_MV	7500U
#define BELLATRIX_VBUS_9V_STEADY_MIN_MV	7800U
#define BELLATRIX_VBUS_9V_MAX_MV	9600U
#define BELLATRIX_VBUS_9V_SETTLE_MS	300U
#define BELLATRIX_VBUS_9V_SETTLE_POLL_MS 20U
#define BELLATRIX_VBUS_5V_EXIT_MS	500U
#define BELLATRIX_VBUS_5V_EXIT_POLL_MS	20U
#define BELLATRIX_HV_PREFLIGHT_WAIT_MS	200U
#define BELLATRIX_BTEMP_KELVIN_OFFSET	2732
#define BELLATRIX_BTEMP_MAX_DECI_C	420 /* 42.0 C (B0AT <= 3152) */
#define BELLATRIX_VBUS_POLL_ATTEMPTS	10
#define BELLATRIX_VBUS_POLL_INTERVAL_MS	10
#define BELLATRIX_ACC_PWR_CONN_POLLS	5
#define BELLATRIX_ACC_PWR_CONN_POLL_MS	10
#define BELLATRIX_BOOST_ADC_RETRIES	3
#define BELLATRIX_BOOST_ADC_RETRY_MS	10
#define BELLATRIX_MAX_INPUT_MA		2500
#define BELLATRIX_SMC_PHASE1_BASE_MA	500
#define BELLATRIX_SMC_D2FC_ORION	0xe0024005U
#define BELLATRIX_SMC_D2FC_USB_PD	0xe0004007U
#define BELLATRIX_SMC_D2DE_LEN		32
#define BELLATRIX_SMC_CONTRACT_WAIT_MS	500
#define BELLATRIX_SMC_D2DB_PULSE_MS	100
#define BELLATRIX_SMC_VBUS_GAP_MS	50
#define BELLATRIX_SMC_RECOMMIT_DELAY_MS	250
#define BELLATRIX_SMC_POST_VBUS_DELAY_MS 250
#define BELLATRIX_SMC_DIAG_DELAY_MS	2000
#define BELLATRIX_CHI1_UNSET		0xffffffffU
#define BELLATRIX_CHI1_STEPDOWN_MA	480U
#define BELLATRIX_CHI1_STEPDOWN_POLL_MS	20U
#define BELLATRIX_CHI1_STEPDOWN_WAIT_MS	500U
#define BELLATRIX_CHI1_MIN_MA		480U
#define BELLATRIX_CHI1_PROBE_MIN_MA	750U
#define BELLATRIX_CHI1_MAX_MA		2000U
#define BELLATRIX_CHI1_COLD_MAX_MA	1150U
#define BELLATRIX_CHI1_VBUS_MIN_MV	4500U
#define BELLATRIX_AUTO_CHI1_VBUS_MIN_MV	4550U
#define BELLATRIX_CHI1_VBUS_MAX_MV	5600U
#define BELLATRIX_CHI1_WRITE_TOTAL_MAX_MA 2350U
#define BELLATRIX_CHI1_GUARD_TOTAL_MAX_MA 2450U
#define BELLATRIX_CHI1_SETTLE_MS	2000U
#define BELLATRIX_CHI1_GUARD_INTERVAL_MS 2000U
#define BELLATRIX_AUTO_CHI1_DELAY_MS	2500U
#define BELLATRIX_CHI1_RESTORE_RETRIES	3
#define BELLATRIX_CHI1_GUARD_MAX_RETRIES 3
#define BELLATRIX_CHI1_RESTORE_RETRY_MS	1000U

enum bellatrix_chi1_scale {
	CHI1_SCALE_UNKNOWN = 0,
	CHI1_SCALE_PER_PHASE,
	CHI1_SCALE_TOTAL_BUS,
};

/* Reg 0x0D EVENT0 bits (bits [3:0] & 7 read-to-clear; bits [6:4] W0C) */
#define BELLATRIX_EVENT0_ACC_PWR	BIT(0)
#define BELLATRIX_EVENT0_IDBUS_WAKE	BIT(1)
#define BELLATRIX_EVENT0_CON_DET	BIT(2)
#define BELLATRIX_EVENT0_DIGITAL_ID	BIT(3)
#define BELLATRIX_EVENT0_IDBUS_RX_RDY	BIT(4)
#define BELLATRIX_EVENT0_CRC_ERR	BIT(5)
#define BELLATRIX_EVENT0_DIGID_TIMEOUT	BIT(6)
#define BELLATRIX_EVENT0_IO_FAULT	BIT(7)
#define BELLATRIX_EVENT0_W0C_MASK	GENMASK(6, 4)
#define BELLATRIX_EVENT0_RX_VALID_MASK	GENMASK(5, 3)

/* Reg 0x0E EVENT0_MASK presets */
#define BELLATRIX_EVENT0_MASK_ACTIVE	0x81
#define BELLATRIX_EVENT0_MASK_SLEEP	0xff

/* Low-Speed IDBus 0xF0 / 0xF1 handshake constants */
#define HSAID_LS_OP_LINK_REQ		0xf0
#define HSAID_LS_OP_LINK_RSP		0xf1
#define HSAID_LS_LINK_STATE_ENABLE	0x01
#define HSAID_LS_HOST_RX_MAX_DEFAULT	0x03f9 /* 1017 bytes */
#define HSAID_LS_LINK_REQ_LEN		7
#define HSAID_LS_LINK_RSP_LEN		6
#define HSAID_MAX_FRAME_PAYLOAD		1024

/* Timing & retry constants (verified on live J320 hardware) */
#define BELLATRIX_CONDET_SETTLE_MS	250
#define BELLATRIX_DIGID_TIMEOUT_MS	1500
#define BELLATRIX_POST_BOOST_WAKE_MS	1000
#define BELLATRIX_POST_BOOST_POLL_MS	10
#define BELLATRIX_POST_BOOST_SETTLE_MS	30
#define BELLATRIX_LS_TIMEOUT_MS		500
#define BELLATRIX_LS_MAX_ATTEMPTS	4
#define BELLATRIX_HS_LATCH_RETRIES	10
#define BELLATRIX_DETACH_DEBOUNCE_MS	50
#define BELLATRIX_ROLE_SWAP_TIMEOUT_MS	1000
#define BELLATRIX_PCDNAF_DNC_CLEAR_MS	10000
#define BELLATRIX_DIGID_NOTIFY_COOLDOWN_MS	1000
#define BELLATRIX_DIGID_RECOVERY_MAX	3

static const unsigned int bellatrix_recheck_delays_ms[] = { 250, 500, 1000 };

#if IS_ENABLED(CONFIG_MFD_MACSMC)
struct bellatrix_smc_cached_key {
	smc_key key;
	u32 type_code;
	u8 size;
	u8 flags;
	bool exists;
};

static const smc_key bellatrix_cached_smc_keys[] = {
	/* Dock 2 control/publish/teardown */
	SMC_KEY(D2AP), SMC_KEY(D2ID), SMC_KEY(D2IG), SMC_KEY(D2SM),
	SMC_KEY(D2AR), SMC_KEY(D2SC), SMC_KEY(D2IR), SMC_KEY(D2VR),
	SMC_KEY(D2FC), SMC_KEY(D2DE), SMC_KEY(D2BD), SMC_KEY(D2os),
	SMC_KEY(D2DB), SMC_KEY(D2NO),
	/* Dock 2 runtime diag snapshot */
	SMC_KEY(D2CY), SMC_KEY(D2ER), SMC_KEY(D2PT), SMC_KEY(D2PS),
	SMC_KEY(D2PI), SMC_KEY(D2AI),
	/* Dock 1 probe/clear/diag */
	SMC_KEY(D1SM), SMC_KEY(D1FS), SMC_KEY(D1FV), SMC_KEY(D1AP),
	SMC_KEY(D1ID), SMC_KEY(D1AR), SMC_KEY(D1VR), SMC_KEY(D1IR),
	SMC_KEY(D1NO), SMC_KEY(D1PS),
	/* Charger / HV / AC / sensor keys */
	SMC_KEY(CHIS), SMC_KEY(CH0R), SMC_KEY(CHHV), SMC_KEY(CHI1),
	SMC_KEY(CHI2), SMC_KEY(CHA1), SMC_KEY(CHAS), SMC_KEY(CHCE),
	SMC_KEY(CHCR), SMC_KEY(CHCC), SMC_KEY(ACPW), _SMC_KEY("AC-W"),
	SMC_KEY(VBUS), SMC_KEY(VQ0u), SMC_KEY(IQ0u), SMC_KEY(IQ1u),
	SMC_KEY(B0AT),
};
#endif

struct apple_orion {
	struct i2c_client *client;
	struct gpio_desc *boost_gpio;
	struct apple_smc *smc;
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct notifier_block smc_nb;
	bool smc_nb_registered;
	struct bellatrix_smc_cached_key smc_key_cache[ARRAY_SIZE(bellatrix_cached_smc_keys)];
	size_t smc_key_cache_count;
#endif
#ifdef CONFIG_DEBUG_FS
	struct dentry *debugfs_dir;
#endif
	struct blocking_notifier_head notifier;

	/*
	 * op_lock serializes external operations (activate, deactivate,
	 * suspend, resume, remove, shutdown) and is NEVER taken from the IRQ
	 * thread, allowing disable_irq() without ABBA deadlock.
	 */
	struct mutex op_lock;
	/* lock protects hardware I2C sequences and shared state. */
	struct mutex lock;

	int irq;
	bool irq_enabled;
	bool connected;
	bool hs_active;
	bool activating;
	bool swap_dropped_hs;
	bool suspended;
	bool removing;
	bool has_d2ap;
	bool has_d2ps;
	bool has_d2os;
	bool has_d1sm;
	bool has_chis;
	bool has_ch0r;
	bool has_chhv;
	bool has_chi1;
	bool has_cha1;
	bool has_vq0u;
	bool has_iq0u;
	bool has_iq1u;
	bool has_btemp;
	bool has_chce;
	bool has_chcr;
	bool has_chcc;
	bool has_acpw;
	bool d2ap_asserted;
	bool d2db_asserted;
	bool boost_active;
	bool input_fet_closed;
	bool smc_stage0_sent;
	bool smc_phase1_sent;
	u32 smc_phase1_ma;
	bool smc_published;
	u32 smc_published_ma;
	bool hv_active;
	bool hv_armed;
	bool chhv_armed;
	bool hv_exiting;
	bool hv_failed;
	bool hv_precond_warned;
	u32 contract_mv;
	bool hv_preflight_ran;
	bool hv_preflight_pass;
	bool hv_preflight_busy;
	char hv_preflight_status[256];
	u32 chi1_override_ma;
	enum bellatrix_chi1_scale chi1_scale;
	unsigned long chi1_set_jiffies;
	bool chi1_restore_pending;
	unsigned int chi1_restore_retries;
	bool fake_d1_cleared;
	bool ext_vbus_present;
	unsigned long vbus_event_jiffies;
	struct completion smc_contract_done;
	u8 smc_contract_pdo_idx;
	bool smc_contract_received;
	unsigned long last_digid_notify_jiffies;
	unsigned int digid_recovery_count;
	/*
	 * Matches AppleOrionBellatrix::_cfg2Shadow ([+0x128]): tracks
	 * ACC_PWR_DISABLE (bit 6) and IN_PWR_MASK (bits [1:0]); role-swap
	 * request bits [5:4] are always kept 0 in cfg2_shadow.
	 */
	u8 cfg2_shadow;
	/*
	 * 2-stage Host->Sink PR_Swap state (AppleOrionIC::_roleSwapState):
	 *   0 = idle
	 *   1 = setPowerRole(1) written (boost still ON), awaiting CON_DET #1
	 *   2 = CON_DET #1 seen (HS_CFG=0x20), awaiting CON_DET #2 Consumer
	 */
	unsigned int role_swap_state;
	/* Internal fence token: only true while lock is held in input-power helpers */
	bool allow_cfg2_in_pwr_write;

	struct delayed_work dnc_clear_work;
	struct delayed_work recheck_work;
	struct delayed_work role_swap_timeout_work;
	struct delayed_work smc_diag_work;
	struct delayed_work recommit_work;
	struct delayed_work post_vbus_work;
	struct delayed_work auto_chi1_work;
	struct delayed_work chi1_guard_work;
	unsigned int recheck_step;

	u8 chip_rev;
	u32 acc_pwr_limit_ma;
	u32 acc_sw_limit_ma;

	unsigned int empty_irq_count;
};

static struct i2c_driver apple_orion_bellatrix_driver;

static inline bool bellatrix_is_connected(u8 st0)
{
	return !(st0 & BELLATRIX_STATUS0_NO_CON_DET);
}

static inline bool bellatrix_is_consumer_vbus(u8 st0, u8 st2)
{
	return bellatrix_is_connected(st0) &&
	       !(st2 & BELLATRIX_STATUS2_PROVIDER) &&
	       !!(st2 & BELLATRIX_STATUS2_CONSUMER);
}

static inline bool bellatrix_is_ext_vbus_rev(const struct apple_orion *orion)
{
	return orion->chip_rev == BELLATRIX_CHIP_REV_A0 ||
	       orion->chip_rev == BELLATRIX_CHIP_REV_11;
}

static inline u8 bellatrix_fatal_faultb_mask(const struct apple_orion *orion,
					     u8 fb)
{
	if (bellatrix_is_ext_vbus_rev(orion))
		fb &= ~(BELLATRIX_FAULTB_EXT_VBUS | BELLATRIX_FAULTB_DOCK_REM);
	fb &= ~BELLATRIX_FAULTB_PCDNAF;
	return fb;
}

static int bellatrix_set_dnc(struct apple_orion *orion, bool enable);

static void bellatrix_handle_pcdnaf_locked(struct apple_orion *orion, u8 fb,
					   u8 st0, u8 st1, u8 st2)
{
	struct device *dev = &orion->client->dev;
	int ret;

	ret = bellatrix_set_dnc(orion, true);
	dev_info_ratelimited(dev,
			     "PCDNAF event (FB=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x); set CONFIG.DNC (%d), clear in %u ms\n",
			     fb, st0, st1, st2, ret,
			     BELLATRIX_PCDNAF_DNC_CLEAR_MS);
	if (!orion->suspended)
		mod_delayed_work(system_wq, &orion->dnc_clear_work,
				 msecs_to_jiffies(BELLATRIX_PCDNAF_DNC_CLEAR_MS));
}

static u8 bellatrix_pwrout_sel_for_ma(u32 ma)
{
	if (ma >= 2000)
		return BELLATRIX_PWROUT_2000MA;
	if (ma >= 1000)
		return BELLATRIX_PWROUT_1000MA;
	if (ma >= 500)
		return BELLATRIX_PWROUT_LOW_HIGH;
	return BELLATRIX_PWROUT_50MA;
}

static u8 bellatrix_cur_limit_code(u32 ma)
{
	if (ma >= 1000)
		return 2;
	if (ma >= 500)
		return 1;
	return 0;
}

/*
 * Bellatrix requires an I2C STOP between the 1-byte register subaddress write
 * and the read transaction, executed inside a single locked adapter segment so
 * shared-bus audio amplifiers (MAX98728 on i2c2) cannot interleave.
 */
static int bellatrix_read_regs(struct apple_orion *orion, u8 reg,
			       u8 *buf, size_t len)
{
	struct i2c_client *client = orion->client;
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = I2C_M_STOP,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret;

	if (!buf || !len || len > 128)
		return -EINVAL;

	i2c_lock_bus(client->adapter, I2C_LOCK_SEGMENT);
	ret = __i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	i2c_unlock_bus(client->adapter, I2C_LOCK_SEGMENT);

	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int bellatrix_read_reg(struct apple_orion *orion, u8 reg, u8 *val)
{
	return bellatrix_read_regs(orion, reg, val, 1);
}

static int bellatrix_write_regs(struct apple_orion *orion, u8 start_reg,
				const u8 *data, size_t len)
{
	struct i2c_client *client = orion->client;
	u8 buf[129];
	struct i2c_msg msg;
	int ret;

	if (!data || !len || len > 128)
		return -EINVAL;

	/*
	 * HARD SAFETY FENCE: CONFIG2 (0x01) bits [1:0] (connectInputPower /
	 * setPreferredInput) may ONLY be modified through the controlled
	 * input-power helpers, and enabling them is strictly forbidden while
	 * host 5V boost is active (ACC_PWR_DISABLE=0 or boost_active) or when
	 * allow_hinge_charging is disabled.
	 */
	if (start_reg <= BELLATRIX_REG_CONFIG2 &&
	    start_reg + len > BELLATRIX_REG_CONFIG2) {
		u8 cur_cfg2;
		u8 new_cfg2 = data[BELLATRIX_REG_CONFIG2 - start_reg];

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &cur_cfg2);
		if (ret)
			return ret;
		if ((new_cfg2 ^ cur_cfg2) & BELLATRIX_CFG2_IN_PWR_MASK) {
			if (!orion->allow_cfg2_in_pwr_write) {
				dev_err(&client->dev,
					"SAFETY FENCE: blocked write changing CONFIG2 bits[1:0] (0x%02x -> 0x%02x)\n",
					cur_cfg2, new_cfg2);
				return -EPERM;
			}
			if ((new_cfg2 & BELLATRIX_CFG2_IN_PWR_MASK) &&
			    (!(new_cfg2 & BELLATRIX_CFG2_ACC_PWR_DISABLE) ||
			     orion->boost_active ||
			     orion->irq <= 0 ||
			     !READ_ONCE(allow_hinge_charging))) {
				dev_err(&client->dev,
					"SAFETY FENCE: refused enabling CONFIG2 IN_PWR (cfg2=0x%02x boost=%u irq=%d allow=%u)\n",
					new_cfg2, orion->boost_active,
					orion->irq,
					READ_ONCE(allow_hinge_charging));
				return -EPERM;
			}
		}
		if ((new_cfg2 & BELLATRIX_CFG2_IN_PWR_MASK) &&
		    !(new_cfg2 & BELLATRIX_CFG2_ACC_PWR_DISABLE)) {
			dev_err(&client->dev,
				"SAFETY FENCE: refused clearing ACC_PWR_DISABLE while IN_PWR active (cfg2=0x%02x)\n",
				new_cfg2);
			return -EPERM;
		}
	}

	buf[0] = start_reg;
	memcpy(&buf[1], data, len);

	msg.addr = client->addr;
	msg.flags = 0;
	msg.len = len + 1;
	msg.buf = buf;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;

	return 0;
}

static int bellatrix_write_reg(struct apple_orion *orion, u8 reg, u8 val)
{
	return bellatrix_write_regs(orion, reg, &val, 1);
}

static void bellatrix_clear_events_and_faults(struct apple_orion *orion)
{
	u8 ev0, fa, fb;

	/*
	 * EVENT0 (0x0D): bits [3:0] & 7 are read-to-clear; bits [6:4] are W0C.
	 * FAULTA (0x10) & FAULTB (0x11): W0C (write 0x00 to clear).
	 */
	if (bellatrix_read_reg(orion, BELLATRIX_REG_EVENT0, &ev0) == 0 &&
	    (ev0 & BELLATRIX_EVENT0_W0C_MASK))
		bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0, 0x00);

	if (bellatrix_read_reg(orion, BELLATRIX_REG_FAULTA, &fa) == 0 && fa)
		bellatrix_write_reg(orion, BELLATRIX_REG_FAULTA, 0x00);

	if (bellatrix_read_reg(orion, BELLATRIX_REG_FAULTB, &fb) == 0 && fb)
		bellatrix_write_reg(orion, BELLATRIX_REG_FAULTB, 0x00);
}

static int bellatrix_check_faults(struct apple_orion *orion, u8 *status0_out)
{
	u8 fa = 0, fb = 0, st0 = 0, st1 = 0, st2 = 0, fatal_fb;
	int ret;

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_FAULTA, &fa);
	if (ret)
		return ret;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_FAULTB, &fb);
	if (ret)
		return ret;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	if (ret)
		return ret;

	if (status0_out)
		*status0_out = st0;

	fatal_fb = bellatrix_fatal_faultb_mask(orion, fb);
	if (fa || fatal_fb) {
		dev_err(&orion->client->dev,
			"fault detected: FAULTA=0x%02x FAULTB=0x%02x (fatal=0x%02x) STATUS0=0x%02x\n",
			fa, fb, fatal_fb, st0);
		return -EIO;
	}

	if (fb) {
		bellatrix_write_reg(orion, BELLATRIX_REG_FAULTB, 0x00);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		if (fb & BELLATRIX_FAULTB_PCDNAF)
			bellatrix_handle_pcdnaf_locked(orion, fb, st0, st1, st2);
		if (bellatrix_is_ext_vbus_rev(orion) &&
		    (fb & BELLATRIX_FAULTB_EXT_VBUS))
			dev_info_ratelimited(&orion->client->dev,
					     "non-fatal EXT_VBUS in fault check (FB=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
					     fb, st0, st1, st2);
		if (bellatrix_is_ext_vbus_rev(orion) &&
		    (fb & BELLATRIX_FAULTB_DOCK_REM))
			dev_info_ratelimited(&orion->client->dev,
					     "non-fatal DOCK_REM in fault check (FB=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
					     fb, st0, st1, st2);
	}

	return 0;
}

static int bellatrix_read_vbus_mv_retry_locked(struct apple_orion *orion,
					       int *vbus_mv, u16 *raw_out);

static int bellatrix_set_power_provider(struct apple_orion *orion,
					bool enable, u8 pwrout_sel,
					u8 role_bits)
{
	struct device *dev = &orion->client->dev;
	u8 reg02, reg01, st2 = 0, shadow, wire_cfg2;
	int ret;

	if (enable && (orion->input_fet_closed || orion->smc_published ||
		       orion->smc_phase1_sent || orion->d2ap_asserted ||
		       orion->hv_active || orion->hv_armed ||
		       orion->chhv_armed || orion->hv_preflight_busy)) {
		dev_err(dev,
			"refusing host 5V boost while hinge input power is active (fet=%u p1=%u smc=%u d2ap=%u hv=%u armed=%u chhv=%u pf=%u)\n",
			orion->input_fet_closed, orion->smc_phase1_sent,
			orion->smc_published, orion->d2ap_asserted,
			orion->hv_active, orion->hv_armed, orion->chhv_armed,
			orion->hv_preflight_busy);
		return -EBUSY;
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
	if (ret) {
		if (!enable) {
			gpiod_set_value_cansleep(orion->boost_gpio, 0);
			orion->boost_active = false;
		}
		return ret;
	}

	if (enable) {
		bool boost_off;

		if (reg01 & BELLATRIX_CFG2_IN_PWR_MASK) {
			dev_err(dev,
				"refusing host 5V boost while CONFIG2 IN_PWR is set (0x%02x)\n",
				reg01);
			return -EBUSY;
		}

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		if (ret)
			return ret;
		if (st2 & BELLATRIX_STATUS2_CONSUMER) {
			dev_err(dev,
				"refusing host 5V boost while STATUS2[1] Consumer is set (ST2=0x%02x CFG2=0x%02x)\n",
				st2, reg01);
			return -EBUSY;
		}

		boost_off = !orion->boost_active ||
			    !!(reg01 & BELLATRIX_CFG2_ACC_PWR_DISABLE) ||
			    gpiod_get_value_cansleep(orion->boost_gpio) == 0;
		if (boost_off) {
			int vbus_mv = 0, adc_ret;
			u16 raw = 0;

			adc_ret = bellatrix_read_vbus_mv_retry_locked(orion,
								      &vbus_mv,
								      &raw);
			if (adc_ret != 0 ||
			    vbus_mv >= BELLATRIX_VBUS_PRESENT_MV) {
				dev_err(dev,
					"refusing host 5V boost: fail-closed ADC1 fence (adc_ret=%d vbus=%d mV raw=%u ST2=0x%02x CFG2=0x%02x)\n",
					adc_ret, vbus_mv, raw, st2, reg01);
				return -EBUSY;
			}
		}
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_PWROUT, &reg02);
	if (ret) {
		if (!enable) {
			gpiod_set_value_cansleep(orion->boost_gpio, 0);
			orion->boost_active = false;
		}
		return ret;
	}

	reg02 = (reg02 & ~BELLATRIX_PWROUT_MASK) |
		(pwrout_sel & BELLATRIX_PWROUT_MASK);
	ret = bellatrix_write_reg(orion, BELLATRIX_REG_PWROUT, reg02);
	if (ret) {
		if (!enable) {
			gpiod_set_value_cansleep(orion->boost_gpio, 0);
			orion->boost_active = false;
		}
		return ret;
	}

	/*
	 * Match AppleOrionBellatrix::setPowerProviderMode(): preserve bits
	 * [1:0] (IN_PWR), update shadow bit 6 (ACC_PWR_DISABLE: 0=ON, 1=OFF),
	 * clear role-swap bits [5:4] in wire write unless requested, then drive
	 * boost GPIO AFTER CONFIG2 write.
	 */
	shadow = (orion->cfg2_shadow & ~(BELLATRIX_CFG2_ROLE_MASK |
					 BELLATRIX_CFG2_ACC_PWR_DISABLE |
					 BELLATRIX_CFG2_IN_PWR_MASK)) |
		 (reg01 & BELLATRIX_CFG2_IN_PWR_MASK);
	if (!enable)
		shadow |= BELLATRIX_CFG2_ACC_PWR_DISABLE;

	wire_cfg2 = (shadow & ~BELLATRIX_CFG2_ROLE_MASK) |
		    (role_bits & BELLATRIX_CFG2_ROLE_MASK);

	ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2, wire_cfg2);
	if (ret) {
		if (!enable) {
			gpiod_set_value_cansleep(orion->boost_gpio, 0);
			orion->boost_active = false;
		}
		return ret;
	}

	orion->cfg2_shadow = shadow;
	gpiod_set_value_cansleep(orion->boost_gpio, enable ? 1 : 0);
	orion->boost_active = enable;

	return 0;
}

static int bellatrix_read_vbus_mv_locked(struct apple_orion *orion,
					 int *vbus_mv, u16 *raw_out)
{
	u8 saved_cfg = 0, adc_st = 0, lo = 0, hi = 0;
	bool restore_cfg = false;
	unsigned int attempt;
	u16 raw;
	int ret;

	lockdep_assert_held(&orion->lock);

	/*
	 * Match AppleOrionBellatrix::getVBUSVoltageGated(): do NOT write
	 * BELLATRIX_REG_CONFIG (0x00) while an accessory is connected, as
	 * toggling CONFIG in active/HS mode stalls ADC completion on rev
	 * 0xA0/0x11. Only perform the CONFIG |= 0x11 (ADC_EN | SUSPEND)
	 * enable/restore dance when disconnected and ADC_EN is clear.
	 */
	if (!READ_ONCE(orion->connected)) {
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG,
					 &saved_cfg);
		if (ret)
			return ret;

		if (!(saved_cfg & BELLATRIX_CFG_ADC_EN)) {
			ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG,
						  saved_cfg |
						  BELLATRIX_CFG_ADC_EN |
						  BELLATRIX_CFG_SUSPEND);
			if (ret)
				return ret;
			restore_cfg = true;
		}
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_ADC_STATUS, &adc_st);
	if (ret)
		goto restore_cfg;

	ret = bellatrix_write_reg(orion, BELLATRIX_REG_ADC_CMD,
				  BELLATRIX_ADC_CH_VBUS);
	if (ret)
		goto restore_cfg;

	ret = -ETIMEDOUT;
	for (attempt = 0; attempt < 6; attempt++) {
		int r = bellatrix_read_reg(orion, BELLATRIX_REG_ADC_STATUS,
					   &adc_st);
		if (r) {
			ret = r;
			goto restore_cfg;
		}
		if (adc_st & BELLATRIX_ADC_DONE) {
			ret = 0;
			break;
		}
		if (attempt < 5)
			usleep_range(10000, 12000);
	}
	if (ret)
		goto restore_cfg;

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_ADC_LOW, &lo);
	if (ret)
		goto restore_cfg;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_ADC_HIGH, &hi);
	if (ret)
		goto restore_cfg;

	raw = ((u16)(hi & 0x03) << 8) | lo;
	if (raw_out)
		*raw_out = raw;
	*vbus_mv = (int)raw * BELLATRIX_ADC_MV_PER_LSB;

restore_cfg:
	if (restore_cfg)
		bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG, saved_cfg);
	return ret;
}

static int bellatrix_read_vbus_mv_retry_locked(struct apple_orion *orion,
					       int *vbus_mv, u16 *raw_out)
{
	unsigned int attempt;
	int ret = -ETIMEDOUT;

	lockdep_assert_held(&orion->lock);

	for (attempt = 0; attempt < BELLATRIX_BOOST_ADC_RETRIES; attempt++) {
		ret = bellatrix_read_vbus_mv_locked(orion, vbus_mv, raw_out);
		if (ret == 0)
			return 0;
		if (attempt + 1 < BELLATRIX_BOOST_ADC_RETRIES)
			msleep(BELLATRIX_BOOST_ADC_RETRY_MS);
	}

	return ret;
}

struct bellatrix_snap {
	u8 cfg0;
	u8 cfg2;
	u8 st0;
	u8 st1;
	u8 st2;
	int adc_mv;
	int adc_ret;
};

static void bellatrix_read_snapshot_locked(struct apple_orion *orion,
					   struct bellatrix_snap *s)
{
	lockdep_assert_held(&orion->lock);

	memset(s, 0, sizeof(*s));
	bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &s->cfg0);
	bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &s->cfg2);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &s->st0);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &s->st1);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &s->st2);
	s->adc_ret = bellatrix_read_vbus_mv_locked(orion, &s->adc_mv, NULL);
}

#if IS_ENABLED(CONFIG_MFD_MACSMC)
struct bellatrix_d2os {
	__le16 ir_ma;
	__le16 vr_mv;
	__le32 brick_id;
	__le32 family_code;
} __packed;
static_assert(sizeof(struct bellatrix_d2os) == 12);

struct bellatrix_chhv {
	__le32 enable_hv;
	__le32 voltage_mv;
} __packed;
static_assert(sizeof(struct bellatrix_chhv) == 8);

static bool bellatrix_hv_keys_ready(const struct apple_orion *orion)
{
	return orion->smc && orion->has_chhv && orion->has_chi1 &&
	       orion->has_cha1 && orion->has_vq0u && orion->has_iq0u &&
	       orion->has_iq1u && orion->has_chis && orion->has_ch0r &&
	       orion->has_d2ap && orion->has_btemp;
}

static int bellatrix_smc_write_u8_uncond(struct apple_orion *orion,
					 smc_key key, u8 val)
{
	int ret;

	ret = apple_smc_write_u8(orion->smc, key, val);
	return ret < 0 ? ret : 0;
}

static const struct bellatrix_smc_cached_key *
bellatrix_smc_cache_find(const struct apple_orion *orion, smc_key key)
{
	size_t i;

	for (i = 0; i < orion->smc_key_cache_count; i++) {
		if (orion->smc_key_cache[i].key == key)
			return &orion->smc_key_cache[i];
	}
	return NULL;
}

static int bellatrix_smc_write_opt(struct apple_orion *orion, smc_key key,
				   const void *buf, size_t size)
{
	const struct bellatrix_smc_cached_key *entry;
	int ret;

	if (!orion->smc)
		return -ENODEV;

	entry = bellatrix_smc_cache_find(orion, key);
	if (!entry || !entry->exists)
		return -ENOENT;
	if (!(entry->flags & APPLE_SMC_WRITABLE))
		return -EACCES;
	if (entry->size != size)
		return -EINVAL;

	ret = apple_smc_write(orion->smc, key, buf, size);
	return ret < 0 ? ret : 0;
}

static int bellatrix_smc_write_opt_u8(struct apple_orion *orion,
				      smc_key key, u8 val)
{
	return bellatrix_smc_write_opt(orion, key, &val, sizeof(val));
}

static int bellatrix_smc_write_opt_u32(struct apple_orion *orion,
				       smc_key key, u32 val)
{
	/*
	 * AppleSMC RTKit scalar u32 keys (verified live on J320:
	 * D2VR=88130000 -> 5000, D2AR=64000000 -> 100) are little-endian in
	 * shared memory, matching AppleSMCChargerPS on arm64e and macsmc-power.
	 */
	__le32 le_val = cpu_to_le32(val);

	return bellatrix_smc_write_opt(orion, key, &le_val, sizeof(le_val));
}

static int bellatrix_smc_read_opt_u8(struct apple_orion *orion,
				     smc_key key, u8 *val_out)
{
	const struct bellatrix_smc_cached_key *entry;
	u8 val = 0;
	int ret;

	if (!orion->smc)
		return -ENODEV;

	entry = bellatrix_smc_cache_find(orion, key);
	if (!entry || !entry->exists)
		return -ENOENT;
	if (!(entry->flags & APPLE_SMC_READABLE))
		return -EACCES;
	if (entry->size != sizeof(val))
		return -EINVAL;

	ret = apple_smc_read(orion->smc, key, &val, sizeof(val));
	if (ret < 0)
		return ret;
	if (ret != sizeof(val))
		return -EIO;

	*val_out = val;
	return 0;
}

static int bellatrix_smc_read_opt_u32(struct apple_orion *orion,
				      smc_key key, u32 *val_out)
{
	const struct bellatrix_smc_cached_key *entry;
	__le32 le_val = 0;
	int ret;

	if (!orion->smc)
		return -ENODEV;

	entry = bellatrix_smc_cache_find(orion, key);
	if (!entry || !entry->exists)
		return -ENOENT;
	if (!(entry->flags & APPLE_SMC_READABLE))
		return -EACCES;
	if (entry->size != sizeof(le_val))
		return -EINVAL;

	ret = apple_smc_read(orion->smc, key, &le_val, sizeof(le_val));
	if (ret < 0)
		return ret;
	if (ret != sizeof(le_val))
		return -EIO;

	*val_out = le32_to_cpu(le_val);
	return 0;
}

static bool bellatrix_smc_has_ioft_key(const struct apple_orion *orion,
				       smc_key key)
{
	if (key == SMC_KEY(VQ0u))
		return orion->has_vq0u;
	if (key == SMC_KEY(IQ0u))
		return orion->has_iq0u;
	if (key == SMC_KEY(IQ1u))
		return orion->has_iq1u;
	return false;
}

static int bellatrix_smc_read_cached_u8(struct apple_orion *orion,
					bool has_key, smc_key key,
					u8 *val_out)
{
	u8 val = 0;
	int ret;

	if (!orion->smc)
		return -ENODEV;
	if (!has_key)
		return -ENOENT;

	ret = apple_smc_read(orion->smc, key, &val, sizeof(val));
	if (ret < 0)
		return ret;
	if (ret != sizeof(val))
		return -EIO;

	*val_out = val;
	return 0;
}

static int bellatrix_smc_read_cached_u16(struct apple_orion *orion,
					 bool has_key, smc_key key,
					 u16 *val_out)
{
	__le16 le_val = 0;
	int ret;

	if (!orion->smc)
		return -ENODEV;
	if (!has_key)
		return -ENOENT;

	ret = apple_smc_read(orion->smc, key, &le_val, sizeof(le_val));
	if (ret < 0)
		return ret;
	if (ret != sizeof(le_val))
		return -EIO;

	*val_out = le16_to_cpu(le_val);
	return 0;
}

static int bellatrix_smc_read_cached_u32(struct apple_orion *orion,
					 bool has_key, smc_key key,
					 u32 *val_out)
{
	__le32 le_val = 0;
	int ret;

	if (!orion->smc)
		return -ENODEV;
	if (!has_key)
		return -ENOENT;

	ret = apple_smc_read(orion->smc, key, &le_val, sizeof(le_val));
	if (ret < 0)
		return ret;
	if (ret != sizeof(le_val))
		return -EIO;

	*val_out = le32_to_cpu(le_val);
	return 0;
}

/*
 * Battery temperature from SMC B0AT (u16 Kelvin x 10 -> Celsius x 10),
 * matching drivers/power/supply/macsmc-power.c. Zero GET_KEY_INFO calls.
 */
static int bellatrix_smc_read_btemp_deci_c(struct apple_orion *orion,
					   int *deci_c_out)
{
	u16 b0at = 0;
	int ret;

	ret = bellatrix_smc_read_cached_u16(orion, orion->has_btemp,
					    SMC_KEY(B0AT), &b0at);
	if (ret)
		return ret;

	*deci_c_out = (int)b0at - BELLATRIX_BTEMP_KELVIN_OFFSET;
	return 0;
}

/*
 * Read an Apple SMC 48.16 fixed-point unsigned sensor key (type "ioft",
 * e.g. VQ0u/IQ0u/IQ1u) and convert Volts/Amps to milli-units (mV/mA),
 * matching drivers/hwmon/macsmc-hwmon.c:134. Uses probe-cached key metadata
 * so hot paths never invoke apple_smc_get_key_info().
 */
static int bellatrix_smc_read_ioft_milli(struct apple_orion *orion,
					 smc_key key, u32 *milli_out)
{
	__le64 le_val = 0;
	u64 scaled;
	int ret;

	if (!orion->smc)
		return -ENODEV;
	if (!bellatrix_smc_has_ioft_key(orion, key))
		return -ENOENT;

	ret = apple_smc_read(orion->smc, key, &le_val, sizeof(le_val));
	if (ret < 0)
		return ret;
	if (ret != sizeof(le_val))
		return -EIO;

	scaled = mul_u64_u32_div(le64_to_cpu(le_val), 1000, 65536);
	if (scaled > U32_MAX)
		return -EOVERFLOW;

	*milli_out = (u32)scaled;
	return 0;
}

/*
 * Write SMC CHHV ({__le32 enable_hv, __le32 voltage_mv}, 8 bytes LE).
 * HARD SAFETY FENCE (RE14 §1.4): NEVER write CHHV={0, 5000} while
 * CONFIG2[0]==1 AND VQ0u > 5600 mV (would lower D2559 OVP below live 9V).
 */
static int bellatrix_smc_write_chhv_locked(struct apple_orion *orion,
					   bool enable_hv, u32 voltage_mv)
{
	struct device *dev = &orion->client->dev;
	struct bellatrix_chhv chhv = {
		.enable_hv = cpu_to_le32(enable_hv ? 1U : 0U),
		.voltage_mv = cpu_to_le32(voltage_mv),
	};
	int ret;

	lockdep_assert_held(&orion->lock);

	if (!orion->smc)
		return -ENODEV;
	if (!orion->has_chhv)
		return -ENOENT;

	if (!enable_hv) {
		u8 reg01 = 0;

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
		if (ret) {
			dev_err(dev,
				"SAFETY FENCE: refused CHHV={0,%u}: CONFIG2 unreadable (%d)\n",
				voltage_mv, ret);
			return -EPERM;
		}
		if (reg01 & BELLATRIX_CFG2_IN_PWR_CONNECT) {
			u32 vq0u_mv = 0;
			int ret_vq0 = bellatrix_smc_read_ioft_milli(orion,
								    SMC_KEY(VQ0u),
								    &vq0u_mv);

			if (ret_vq0 || vq0u_mv > BELLATRIX_CHI1_VBUS_MAX_MV) {
				dev_err(dev,
					"SAFETY FENCE: blocked CHHV={0,%u} while CONFIG2[0]=1 and VQ0u=%u mV (err=%d)\n",
					voltage_mv, vq0u_mv, ret_vq0);
				return -EPERM;
			}
		}
	}

	ret = apple_smc_write(orion->smc, SMC_KEY(CHHV), &chhv, sizeof(chhv));
	if (ret < 0)
		return ret;
	orion->chhv_armed = enable_hv;
	return 0;
}

static void bellatrix_log_hv_telemetry_locked(struct apple_orion *orion,
					      const char *tag)
{
	struct device *dev = &orion->client->dev;
	u8 chce = 0, chcr = 0, chcc = 0;
	u32 acpw = 0, chis = 0, ch0r = 0, cha1 = 0;
	u32 vq0u = 0, iq0u = 0, iq1u = 0;
	int btemp = 0;
	int r_chce, r_chcr, r_chcc, r_acpw, r_chis, r_ch0r, r_cha1;
	int r_vq0, r_iq0, r_iq1, r_bt;

	lockdep_assert_held(&orion->lock);

	if (!orion->smc)
		return;

	r_chce = bellatrix_smc_read_cached_u8(orion, orion->has_chce,
					      SMC_KEY(CHCE), &chce);
	r_chcr = bellatrix_smc_read_cached_u8(orion, orion->has_chcr,
					      SMC_KEY(CHCR), &chcr);
	r_chcc = bellatrix_smc_read_cached_u8(orion, orion->has_chcc,
					      SMC_KEY(CHCC), &chcc);
	r_acpw = bellatrix_smc_read_cached_u32(orion, orion->has_acpw,
					       SMC_KEY(ACPW), &acpw);
	r_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
					       SMC_KEY(CHIS), &chis);
	r_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
					       SMC_KEY(CH0R), &ch0r);
	r_cha1 = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
					       SMC_KEY(CHA1), &cha1);
	r_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0u);
	r_iq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ0u), &iq0u);
	r_iq1 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ1u), &iq1u);
	r_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);

	dev_info(dev,
		 "HV telemetry (%s): contract=%u mV hv=%u armed=%u chhv=%u exiting=%u failed=%u CHIS=%u(%d) CH0R=0x%x(%d) CHA1=%u(%d) CHCE=%u(%d) CHCR=%u(%d) CHCC=%u(%d) ACPW=%u(%d) VQ0u=%u(%d) IQ0u=%u(%d) IQ1u=%u(%d) B0AT=%d.%dC(%d)\n",
		 tag, orion->contract_mv, orion->hv_active, orion->hv_armed,
		 orion->chhv_armed, orion->hv_exiting, orion->hv_failed,
		 chis, r_chis, ch0r, r_ch0r, cha1, r_cha1,
		 chce, r_chce, chcr, r_chcr, chcc, r_chcc, acpw, r_acpw,
		 vq0u, r_vq0, iq0u, r_iq0, iq1u, r_iq1,
		 btemp / 10, abs(btemp % 10), r_bt);
}

static int bellatrix_smc_write_d2sc_post_vbus_locked(struct apple_orion *orion,
						     u32 max_ma,
						     bool include_9v_pdo)
{
	struct {
		__le16 max_ma;
		__le16 mv;
	} pdos[7] = { };
	int ret_sc, ret_no;

	static_assert(sizeof(pdos) == 28);
	lockdep_assert_held(&orion->lock);

	if (!orion->smc || !orion->has_d2ap)
		return -ENODEV;

	max_ma = min_t(u32, max_ma ? max_ma : BELLATRIX_MAX_INPUT_MA,
		       BELLATRIX_MAX_INPUT_MA);
	pdos[0].max_ma = cpu_to_le16(max_ma);
	pdos[0].mv = cpu_to_le16(BELLATRIX_VBUS_5V_NOMINAL_MV);
	if (include_9v_pdo) {
		pdos[1].max_ma = cpu_to_le16(max_ma);
		pdos[1].mv = cpu_to_le16(BELLATRIX_VBUS_9V_DIAG_MV);
	}

	ret_sc = bellatrix_smc_write_opt(orion, SMC_KEY(D2SC),
					 pdos, sizeof(pdos));
	if (ret_sc)
		return ret_sc;

	ret_no = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2NO), 1);
	return ret_no;
}

static void bellatrix_smc_fmt_key_brief(struct apple_orion *orion, smc_key key,
					bool decimal, char *out, size_t out_len)
{
	const struct bellatrix_smc_cached_key *entry;
	u8 buf[8];
	int ret;

	entry = bellatrix_smc_cache_find(orion, key);
	if (!entry || !entry->exists) {
		snprintf(out, out_len, "err=%d", -ENOENT);
		return;
	}
	if (!(entry->flags & APPLE_SMC_READABLE)) {
		snprintf(out, out_len, "err=%d", -EACCES);
		return;
	}
	if (!entry->size || entry->size > sizeof(buf)) {
		snprintf(out, out_len, "sz=%u", entry->size);
		return;
	}

	ret = apple_smc_read(orion->smc, key, buf, entry->size);
	if (ret < 0) {
		snprintf(out, out_len, "err=%d", ret);
		return;
	}

	if (entry->size == 1) {
		snprintf(out, out_len, decimal ? "%u" : "0x%02x", buf[0]);
	} else if (entry->size == 2) {
		snprintf(out, out_len, decimal ? "%u" : "0x%04x",
			 get_unaligned_le16(buf));
	} else if (entry->size == 4) {
		snprintf(out, out_len, decimal ? "%u" : "0x%08x",
			 get_unaligned_le32(buf));
	} else if (entry->size == 8) {
		snprintf(out, out_len, "0x%016llx",
			 (unsigned long long)get_unaligned_le64(buf));
	} else {
		size_t pos = 0;
		u8 i;

		for (i = 0; i < entry->size && pos + 3 < out_len; i++)
			pos += scnprintf(out + pos, out_len - pos, "%02x",
					 buf[i]);
	}
}

static void bellatrix_smc_log_diag_snapshot(struct apple_orion *orion,
					    const char *tag)
{
	struct device *dev = &orion->client->dev;
	char d2cy[24], d2er[24], d2pt[24], d2ps[24], d2pi[24], d2ai[24];
	char chce[24], chcc[24], acpw[24], ac_w[24], chi1[24], chi2[24];
	char chas[24], chcr[24], vbus[24];
	char d1ar[24], d1vr[24], d1ir[24], d1ps[24];

	if (!orion->smc)
		return;

	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D2CY), false, d2cy, sizeof(d2cy));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D2ER), false, d2er, sizeof(d2er));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D2PT), false, d2pt, sizeof(d2pt));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D2PS), false, d2ps, sizeof(d2ps));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D2PI), false, d2pi, sizeof(d2pi));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D2AI), false, d2ai, sizeof(d2ai));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(CHCE), true, chce, sizeof(chce));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(CHCC), true, chcc, sizeof(chcc));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(ACPW), true, acpw, sizeof(acpw));
	bellatrix_smc_fmt_key_brief(orion, _SMC_KEY("AC-W"), true, ac_w, sizeof(ac_w));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(CHI1), true, chi1, sizeof(chi1));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(CHI2), true, chi2, sizeof(chi2));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(CHAS), false, chas, sizeof(chas));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(CHCR), false, chcr, sizeof(chcr));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(VBUS), false, vbus, sizeof(vbus));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D1AR), true, d1ar, sizeof(d1ar));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D1VR), true, d1vr, sizeof(d1vr));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D1IR), true, d1ir, sizeof(d1ir));
	bellatrix_smc_fmt_key_brief(orion, SMC_KEY(D1PS), false, d1ps, sizeof(d1ps));

	dev_info(dev,
		 "SMC diag (%s): D2CY=%s D2ER=%s D2PT=%s D2PS=%s D2PI=%s D2AI=%s CHCE=%s CHCC=%s ACPW=%s AC-W=%s CHI1=%s CHI2=%s CHAS=%s CHCR=%s VBUS=%s D1AR=%s D1VR=%s D1IR=%s D1PS=%s\n",
		 tag, d2cy, d2er, d2pt, d2ps, d2pi, d2ai,
		 chce, chcc, acpw, ac_w, chi1, chi2, chas, chcr, vbus,
		 d1ar, d1vr, d1ir, d1ps);
}

static void bellatrix_smc_maybe_clear_fake_d1_locked(struct apple_orion *orion)
{
	struct device *dev = &orion->client->dev;
	u8 d1fs = 0;
	u32 d1fv = 0, d1ap = 0;
	int ret_d1fs, ret_d1fv, ret_d1ap;
	int ret_d1id, ret_d1ar, ret_d1vr, ret_d1ir, ret_d1no;

	lockdep_assert_held(&orion->lock);

	if (!READ_ONCE(clear_fake_d1) || orion->fake_d1_cleared || !orion->smc)
		return;

	ret_d1fs = bellatrix_smc_read_opt_u8(orion, SMC_KEY(D1FS), &d1fs);
	ret_d1fv = bellatrix_smc_read_opt_u32(orion, SMC_KEY(D1FV), &d1fv);
	ret_d1ap = bellatrix_smc_read_opt_u32(orion, SMC_KEY(D1AP), &d1ap);

	if (ret_d1fs || ret_d1fv || ret_d1ap ||
	    d1fs != 0 || d1fv != 0 || d1ap != 0) {
		dev_warn(dev,
			 "clear_fake_d1 REFUSED: unsafe or unreadable Dock 1 state (D1FS=%u(err=%d) D1FV=%u(err=%d) D1AP=%u(err=%d))\n",
			 d1fs, ret_d1fs, d1fv, ret_d1fv, d1ap, ret_d1ap);
		return;
	}

	ret_d1id = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D1ID), 1);
	ret_d1ar = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D1AR), 0);
	ret_d1vr = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D1VR), 0);
	ret_d1ir = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D1IR), 0);
	ret_d1no = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D1NO), 1);

	orion->fake_d1_cleared = true;
	dev_info(dev,
		 "clear_fake_d1 cleared phantom Dock 1 (D1FS=0 D1FV=0 D1AP=0): D1ID=1(err=%d) D1AR=0(err=%d) D1VR=0(err=%d) D1IR=0(err=%d) D1NO=1(err=%d)\n",
		 ret_d1id, ret_d1ar, ret_d1vr, ret_d1ir, ret_d1no);
}

static int bellatrix_smc_set_d2ap_locked(struct apple_orion *orion,
					 bool present, bool *skipped_out)
{
	u32 target = present ? 1U : 0U;
	u32 cur = 0;
	int ret;

	lockdep_assert_held(&orion->lock);

	if (skipped_out)
		*skipped_out = false;

	if (!orion->smc || !orion->has_d2ap)
		return -ENODEV;

	/*
	 * Live J320 SMC rejects redundant 0 -> 0 D2AP writes with -EIO (-5).
	 * Read D2AP first so redundant 0 -> 0 (e.g. probe teardown) and
	 * 1 -> 1 (e.g. Consumer attach -> Stage A -> Stage B) writes are
	 * skipped cleanly while always writing real 0 <-> 1 transitions.
	 */
	ret = bellatrix_smc_read_opt_u32(orion, SMC_KEY(D2AP), &cur);
	if (ret == 0 && (cur != 0) == present) {
		orion->d2ap_asserted = present;
		if (skipped_out)
			*skipped_out = true;
		return 0;
	}

	ret = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2AP), target);
	if (!ret)
		orion->d2ap_asserted = present;
	return ret;
}

static bool bellatrix_smc_opt_err(int ret)
{
	return ret && ret != -ENOENT && ret != -EACCES && ret != -EEXIST;
}

static int bellatrix_smc_stage0_d2_locked(struct apple_orion *orion)
{
	static const char d2de[BELLATRIX_SMC_D2DE_LEN] = "orion";
	struct device *dev = &orion->client->dev;
	struct bellatrix_d2os d2os = { };
	bool has_d2os, has_d1sm, d2ap_skipped = false;
	int ret_d2ap, ret_d2id, ret_d2ig, ret_d2sm, ret_d2ar;
	int ret_d2ir, ret_d2vr, ret_d2fc, ret_d2de, ret_d2bd, ret_d2os;
	int ret_d2no;

	lockdep_assert_held(&orion->lock);

	if (!orion->smc || !orion->has_d2ap)
		return -ENODEV;

	if (orion->smc_stage0_sent || orion->smc_phase1_sent ||
	    orion->smc_published)
		return 0;

	bellatrix_smc_maybe_clear_fake_d1_locked(orion);

	/*
	 * Match RE11a Stage 0 (IOAccessoryPowerSourceItemOrion on Consumer
	 * VBUS attach, BEFORE USB-PD): assert D2AP=1 and publish 500 mA /
	 * 5000 mV baseline with D2FC=0xe0024005, D2DE="orion", D2NO=1, and
	 * NO D2SC write.
	 */
	ret_d2ap = bellatrix_smc_set_d2ap_locked(orion, true, &d2ap_skipped);
	if (ret_d2ap) {
		dev_warn(dev,
			 "SMC Dock 2 Stage 0 aborted: D2AP=1 failed (err=%d, skip=%u)\n",
			 ret_d2ap, d2ap_skipped);
		return ret_d2ap;
	}

	d2os.ir_ma = cpu_to_le16(BELLATRIX_SMC_PHASE1_BASE_MA);
	d2os.vr_mv = cpu_to_le16(BELLATRIX_VBUS_5V_NOMINAL_MV);
	d2os.brick_id = cpu_to_le32(0);
	d2os.family_code = cpu_to_le32(BELLATRIX_SMC_D2FC_ORION);

	has_d2os = orion->has_d2os;
	has_d1sm = orion->has_d1sm;

	ret_d2id = bellatrix_smc_write_u8_uncond(orion, SMC_KEY(D2ID), 0);
	ret_d2ig = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2IG), 0);
	if (has_d1sm)
		ret_d2sm = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2SM),
						       BELLATRIX_VBUS_5V_NOMINAL_MV);
	else
		ret_d2sm = -ENOENT;
	if (!has_d2os)
		ret_d2ar = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2AR),
						       BELLATRIX_SMC_PHASE1_BASE_MA);
	else
		ret_d2ar = -EEXIST;
	ret_d2ir = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2IR),
					       BELLATRIX_SMC_PHASE1_BASE_MA);
	ret_d2vr = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2VR),
					       BELLATRIX_VBUS_5V_NOMINAL_MV);
	ret_d2fc = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2FC),
					       BELLATRIX_SMC_D2FC_ORION);
	ret_d2de = bellatrix_smc_write_opt(orion, SMC_KEY(D2DE),
					   d2de, sizeof(d2de));
	ret_d2bd = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2BD), 0);
	if (has_d2os)
		ret_d2os = bellatrix_smc_write_opt(orion, SMC_KEY(D2os),
						   &d2os, sizeof(d2os));
	else
		ret_d2os = -ENOENT;
	ret_d2no = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2NO), 1);

	orion->smc_stage0_sent = true;
	dev_info(dev,
		 "SMC Dock 2 Stage 0 (base %u mA @ %u mV, D2FC=0x%08x \"orion\", no D2SC): D2AP=1(err=%d,skip=%u) D2ID=%d D2IG=%d D2SM=%d D2AR=%d D2IR=%d D2VR=%d D2FC=%d D2DE=%d D2BD=%d D2os=%d D2NO=%d\n",
		 BELLATRIX_SMC_PHASE1_BASE_MA, BELLATRIX_VBUS_5V_NOMINAL_MV,
		 BELLATRIX_SMC_D2FC_ORION, ret_d2ap, d2ap_skipped,
		 ret_d2id, ret_d2ig, ret_d2sm, ret_d2ar, ret_d2ir, ret_d2vr,
		 ret_d2fc, ret_d2de, ret_d2bd, ret_d2os, ret_d2no);

	if (ret_d2id)
		return ret_d2id;
	return ret_d2no;
}

static int bellatrix_smc_phase1_d2_locked(struct apple_orion *orion, u32 pdo_ma,
					  bool include_9v_pdo, bool pulse_d2db,
					  int *d2ap_ret_out)
{
	static const char d2de[BELLATRIX_SMC_D2DE_LEN] = "orion";
	struct device *dev = &orion->client->dev;
	struct {
		__le16 max_ma;
		__le16 mv;
	} pdos[7] = { };
	struct bellatrix_d2os d2os = { };
	bool has_d2os, has_d1sm, d2ap_skipped = false;
	int ret_d2ap, ret_d2id, ret_d2ig, ret_d2sm, ret_d2ar, ret_d2sc;
	int ret_d2ir, ret_d2vr, ret_d2fc, ret_d2de, ret_d2bd, ret_d2os;
	int ret_d2db = -EEXIST, ret_d2no;

	static_assert(sizeof(pdos) == 28);
	lockdep_assert_held(&orion->lock);

	if (d2ap_ret_out)
		*d2ap_ret_out = -ENODEV;

	if (!orion->smc || !orion->has_d2ap)
		return -ENODEV;

	bellatrix_smc_maybe_clear_fake_d1_locked(orion);

	pdo_ma = min_t(u32, pdo_ma ? pdo_ma : BELLATRIX_MAX_INPUT_MA,
		       BELLATRIX_MAX_INPUT_MA);
	pdos[0].max_ma = cpu_to_le16(pdo_ma);
	pdos[0].mv = cpu_to_le16(BELLATRIX_VBUS_5V_NOMINAL_MV);
	if (include_9v_pdo) {
		/*
		 * Opt-in RE12a/RE12b diagnostic probe ONLY (probe_2pdo_d2sc=1):
		 * publish 5V + 9V PDO slots while CONFIG2[0]=0 and ep4 PD
		 * Request remains strictly locked to 5V PDO[1].
		 */
		pdos[1].max_ma = cpu_to_le16(pdo_ma);
		pdos[1].mv = cpu_to_le16(BELLATRIX_VBUS_9V_DIAG_MV);
	}

	d2os.ir_ma = cpu_to_le16(BELLATRIX_SMC_PHASE1_BASE_MA);
	d2os.vr_mv = cpu_to_le16(BELLATRIX_VBUS_5V_NOMINAL_MV);
	d2os.brick_id = cpu_to_le32(0);
	d2os.family_code = cpu_to_le32(BELLATRIX_SMC_D2FC_ORION);

	has_d2os = orion->has_d2os;
	has_d1sm = orion->has_d1sm;

	/*
	 * RE11a Phase 1 (Source_Capabilities / Stage A, BEFORE CONFIG2[0]=1
	 * and PD Request): assert D2AP=1 (if not already 1), publish 500 mA
	 * baseline + D2SC + D2FC=0xe0024005 / D2DE="orion" (NEVER 0/"" while
	 * hasPower==1) + D2NO=1 so SMC orion.cpp selects a PDO and emits
	 * 0x710a02xx. Never write SMC-owned RO keys (D2PE/PN/PS/PI/AI/PM/PT/
	 * ER/UD/SD/NF/OG); D2DB is written ONLY when probe_d2db_pulse=1.
	 */
	ret_d2ap = bellatrix_smc_set_d2ap_locked(orion, true, &d2ap_skipped);
	if (d2ap_ret_out)
		*d2ap_ret_out = ret_d2ap;
	ret_d2id = bellatrix_smc_write_u8_uncond(orion, SMC_KEY(D2ID), 0);
	ret_d2ig = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2IG), 0);
	if (has_d1sm)
		ret_d2sm = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2SM),
						       BELLATRIX_VBUS_5V_NOMINAL_MV);
	else
		ret_d2sm = -ENOENT;
	if (!has_d2os)
		ret_d2ar = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2AR),
						       BELLATRIX_SMC_PHASE1_BASE_MA);
	else
		ret_d2ar = -EEXIST;
	ret_d2sc = bellatrix_smc_write_opt(orion, SMC_KEY(D2SC),
					   pdos, sizeof(pdos));
	ret_d2ir = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2IR),
					       BELLATRIX_SMC_PHASE1_BASE_MA);
	ret_d2vr = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2VR),
					       BELLATRIX_VBUS_5V_NOMINAL_MV);
	ret_d2fc = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2FC),
					       BELLATRIX_SMC_D2FC_ORION);
	ret_d2de = bellatrix_smc_write_opt(orion, SMC_KEY(D2DE),
					   d2de, sizeof(d2de));
	ret_d2bd = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2BD), 0);
	if (has_d2os)
		ret_d2os = bellatrix_smc_write_opt(orion, SMC_KEY(D2os),
						   &d2os, sizeof(d2os));
	else
		ret_d2os = -ENOENT;
	if (pulse_d2db) {
		ret_d2db = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2DB), 1);
		if (!ret_d2db)
			orion->d2db_asserted = true;
	}
	ret_d2no = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2NO), 1);

	dev_info(dev,
		 "SMC Dock 2 Phase 1 (%sPDO0 %u mA @ %u mV%s, base %u mA, D2FC=0x%08x \"orion\"): D2AP=1(err=%d,skip=%u) D2ID=%d D2IG=%d D2SM=%d D2AR=%d D2SC=%d D2IR=%d D2VR=%d D2FC=%d D2DE=%d D2BD=%d D2os=%d D2DB=%d D2NO=%d\n",
		 include_9v_pdo ? "2-PDO probe: " : "",
		 pdo_ma, BELLATRIX_VBUS_5V_NOMINAL_MV,
		 include_9v_pdo ? " + PDO1 9000 mV [5V fence active]" : "",
		 BELLATRIX_SMC_PHASE1_BASE_MA, BELLATRIX_SMC_D2FC_ORION,
		 ret_d2ap, d2ap_skipped, ret_d2id, ret_d2ig, ret_d2sm,
		 ret_d2ar, ret_d2sc, ret_d2ir, ret_d2vr, ret_d2fc, ret_d2de,
		 ret_d2bd, ret_d2os, ret_d2db, ret_d2no);

	if (ret_d2ap)
		return ret_d2ap;
	if (ret_d2id)
		return ret_d2id;
	if (bellatrix_smc_opt_err(ret_d2sc))
		return ret_d2sc;
	return ret_d2no;
}

static int bellatrix_smc_phase2_d2_locked(struct apple_orion *orion, u32 max_ma,
					  u32 mv, int *d2ap_ret_out)
{
	static const char d2de[BELLATRIX_SMC_D2DE_LEN] = "pd charger";
	struct device *dev = &orion->client->dev;
	struct bellatrix_d2os d2os = { };
	bool has_d2os, has_d1sm, d2ap_skipped = false;
	int ret_d2ap, ret_d2id, ret_d2ig, ret_d2sm, ret_d2ar, ret_d2ir;
	int ret_d2vr, ret_d2fc, ret_d2de, ret_d2bd, ret_d2os, ret_d2no;

	lockdep_assert_held(&orion->lock);

	if (d2ap_ret_out)
		*d2ap_ret_out = -ENODEV;

	if (!orion->smc || !orion->has_d2ap)
		return -ENODEV;

	max_ma = min_t(u32, max_ma, BELLATRIX_MAX_INPUT_MA);
	if (!mv)
		mv = BELLATRIX_VBUS_5V_NOMINAL_MV;

	d2os.ir_ma = cpu_to_le16(max_ma);
	d2os.vr_mv = cpu_to_le16(mv);
	d2os.brick_id = cpu_to_le32(0);
	d2os.family_code = cpu_to_le32(BELLATRIX_SMC_D2FC_USB_PD);

	has_d2os = orion->has_d2os;
	has_d1sm = orion->has_d1sm;

	/*
	 * RE10 Phase 2 (PS_RDY / Stage B, AFTER contract confirmed):
	 * STRICTLY OMIT D2SC (matching AppleSMCChargerPS::handlePowerSourceDetect
	 * isPdoUpdateNeeded=0 -> tbz w28, #0, 0x91b8560)! Writing D2NO=1
	 * without rewriting D2SC tells SMC orion.cpp the PD contract is live,
	 * transitioning D2PS/D2PI/D2AI/ACPW/CHCC autonomously.
	 */
	ret_d2ap = bellatrix_smc_set_d2ap_locked(orion, true, &d2ap_skipped);
	if (d2ap_ret_out)
		*d2ap_ret_out = ret_d2ap;
	ret_d2id = bellatrix_smc_write_u8_uncond(orion, SMC_KEY(D2ID), 0);
	ret_d2ig = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2IG), 0);
	if (has_d1sm)
		ret_d2sm = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2SM),
						       mv);
	else
		ret_d2sm = -ENOENT;
	if (!has_d2os)
		ret_d2ar = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2AR),
						       max_ma);
	else
		ret_d2ar = -EEXIST;
	ret_d2ir = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2IR), max_ma);
	ret_d2vr = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2VR), mv);
	ret_d2fc = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2FC),
					       BELLATRIX_SMC_D2FC_USB_PD);
	ret_d2de = bellatrix_smc_write_opt(orion, SMC_KEY(D2DE),
					   d2de, sizeof(d2de));
	ret_d2bd = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2BD), 0);
	if (has_d2os)
		ret_d2os = bellatrix_smc_write_opt(orion, SMC_KEY(D2os),
						   &d2os, sizeof(d2os));
	else
		ret_d2os = -ENOENT;
	ret_d2no = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2NO), 1);

	dev_info(dev,
		 "SMC Dock 2 Phase 2 (%u mA @ %u mV, D2SC omitted): D2AP=1(err=%d,skip=%u) D2ID=%d D2IG=%d D2SM=%d D2AR=%d D2IR=%d D2VR=%d D2FC=%d D2DE=%d D2BD=%d D2os=%d D2NO=%d\n",
		 max_ma, mv,
		 ret_d2ap, d2ap_skipped, ret_d2id, ret_d2ig, ret_d2sm,
		 ret_d2ar, ret_d2ir, ret_d2vr, ret_d2fc, ret_d2de, ret_d2bd,
		 ret_d2os, ret_d2no);

	if (ret_d2ap)
		return ret_d2ap;
	if (ret_d2id)
		return ret_d2id;
	return ret_d2no;
}

static void bellatrix_smc_disable_d2_locked(struct apple_orion *orion)
{
	static const char zero_d2de[BELLATRIX_SMC_D2DE_LEN] = { };
	struct device *dev = &orion->client->dev;
	u8 zero_pdos[28] = { };
	struct bellatrix_d2os zero_d2os = { };
	bool has_d2os, d2ap_skipped = false;
	int ret_d2id, ret_d2ar, ret_d2sc, ret_d2ir, ret_d2vr;
	int ret_d2fc, ret_d2de, ret_d2bd, ret_d2os, ret_d2db = -EEXIST;
	int ret_d2no, ret_d2ap;

	lockdep_assert_held(&orion->lock);

	if (!orion->smc || !orion->has_d2ap)
		return;

	has_d2os = orion->has_d2os;

	/*
	 * Exact Dock 2 teardown order before opening CONFIG2[1:0]:
	 * D2ID=1 -> D2AR=0 (if !D2os) -> D2SC=0 -> D2IR=0 -> D2VR=0 ->
	 * D2FC=0 -> D2DE=0 -> D2BD=0 (if !D2os) -> D2os=0 (if D2os) ->
	 * D2DB=0 (if probe_d2db_pulse set it) -> D2NO=1 (commit strobe to SMC
	 * orion.cpp) -> D2AP=0 (ONLY when live D2AP != 0, skipping redundant
	 * 0 -> 0 writes that return -EIO).
	 */
	ret_d2id = bellatrix_smc_write_u8_uncond(orion, SMC_KEY(D2ID), 1);
	if (!has_d2os)
		ret_d2ar = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2AR), 0);
	else
		ret_d2ar = -EEXIST;
	ret_d2sc = bellatrix_smc_write_opt(orion, SMC_KEY(D2SC),
					   zero_pdos, sizeof(zero_pdos));
	ret_d2ir = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2IR), 0);
	ret_d2vr = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2VR), 0);
	ret_d2fc = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2FC), 0);
	ret_d2de = bellatrix_smc_write_opt(orion, SMC_KEY(D2DE),
					   zero_d2de, sizeof(zero_d2de));
	if (!has_d2os)
		ret_d2bd = bellatrix_smc_write_opt_u32(orion, SMC_KEY(D2BD), 0);
	else
		ret_d2bd = -EEXIST;
	if (has_d2os)
		ret_d2os = bellatrix_smc_write_opt(orion, SMC_KEY(D2os),
						   &zero_d2os, sizeof(zero_d2os));
	else
		ret_d2os = -ENOENT;
	if (orion->d2db_asserted) {
		ret_d2db = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2DB), 0);
		orion->d2db_asserted = false;
	}
	ret_d2no = bellatrix_smc_write_opt_u8(orion, SMC_KEY(D2NO), 1);
	ret_d2ap = bellatrix_smc_set_d2ap_locked(orion, false, &d2ap_skipped);

	if (ret_d2id || ret_d2no || ret_d2ap ||
	    bellatrix_smc_opt_err(ret_d2ar) ||
	    bellatrix_smc_opt_err(ret_d2sc) ||
	    bellatrix_smc_opt_err(ret_d2ir) ||
	    bellatrix_smc_opt_err(ret_d2vr) ||
	    bellatrix_smc_opt_err(ret_d2fc) ||
	    bellatrix_smc_opt_err(ret_d2de) ||
	    bellatrix_smc_opt_err(ret_d2bd) ||
	    bellatrix_smc_opt_err(ret_d2os) ||
	    bellatrix_smc_opt_err(ret_d2db))
		dev_warn(dev,
			 "SMC Dock 2 teardown warnings: D2ID=%d D2AR=%d D2SC=%d D2IR=%d D2VR=%d D2FC=%d D2DE=%d D2BD=%d D2os=%d D2DB=%d D2NO=%d D2AP=0(err=%d,skip=%u)\n",
			 ret_d2id, ret_d2ar, ret_d2sc, ret_d2ir, ret_d2vr,
			 ret_d2fc, ret_d2de, ret_d2bd, ret_d2os, ret_d2db,
			 ret_d2no, ret_d2ap, d2ap_skipped);
	else
		dev_info(dev,
			 "SMC Dock 2 disabled: D2ID=%d D2AR=%d D2SC=%d D2IR=%d D2VR=%d D2FC=%d D2DE=%d D2BD=%d D2os=%d D2DB=%d D2NO=%d D2AP=0(err=%d,skip=%u)\n",
			 ret_d2id, ret_d2ar, ret_d2sc, ret_d2ir, ret_d2vr,
			 ret_d2fc, ret_d2de, ret_d2bd, ret_d2os, ret_d2db,
			 ret_d2no, ret_d2ap, d2ap_skipped);
}
#else
static int bellatrix_smc_write_opt_u8(struct apple_orion *orion,
				      smc_key key, u8 val)
{
	return -ENODEV;
}

static int bellatrix_smc_write_opt_u32(struct apple_orion *orion,
				       smc_key key, u32 val)
{
	return -ENODEV;
}

static int bellatrix_smc_read_opt_u8(struct apple_orion *orion,
				     smc_key key, u8 *val_out)
{
	return -ENODEV;
}

static int bellatrix_smc_read_opt_u32(struct apple_orion *orion,
				      smc_key key, u32 *val_out)
{
	return -ENODEV;
}

static bool bellatrix_hv_keys_ready(const struct apple_orion *orion)
{
	return false;
}

static int bellatrix_smc_read_cached_u8(struct apple_orion *orion,
					bool has_key, smc_key key,
					u8 *val_out)
{
	return -ENODEV;
}

static int bellatrix_smc_read_cached_u16(struct apple_orion *orion,
					 bool has_key, smc_key key,
					 u16 *val_out)
{
	return -ENODEV;
}

static int bellatrix_smc_read_cached_u32(struct apple_orion *orion,
					 bool has_key, smc_key key,
					 u32 *val_out)
{
	return -ENODEV;
}

static int bellatrix_smc_read_btemp_deci_c(struct apple_orion *orion,
					   int *deci_c_out)
{
	return -ENODEV;
}

static int bellatrix_smc_read_ioft_milli(struct apple_orion *orion,
					 smc_key key, u32 *milli_out)
{
	return -ENODEV;
}

static int bellatrix_smc_write_chhv_locked(struct apple_orion *orion,
					   bool enable_hv, u32 voltage_mv)
{
	return -ENODEV;
}

static void bellatrix_log_hv_telemetry_locked(struct apple_orion *orion,
					      const char *tag)
{
}

static int bellatrix_smc_write_d2sc_post_vbus_locked(struct apple_orion *orion,
						     u32 max_ma,
						     bool include_9v_pdo)
{
	return -ENODEV;
}

static void bellatrix_smc_log_diag_snapshot(struct apple_orion *orion,
					    const char *tag)
{
}

static int bellatrix_smc_stage0_d2_locked(struct apple_orion *orion)
{
	return -ENODEV;
}

static int bellatrix_smc_phase1_d2_locked(struct apple_orion *orion, u32 pdo_ma,
					  bool include_9v_pdo, bool pulse_d2db,
					  int *d2ap_ret_out)
{
	if (d2ap_ret_out)
		*d2ap_ret_out = -ENODEV;
	return -ENODEV;
}

static int bellatrix_smc_phase2_d2_locked(struct apple_orion *orion, u32 max_ma,
					  u32 mv, int *d2ap_ret_out)
{
	if (d2ap_ret_out)
		*d2ap_ret_out = -ENODEV;
	return -ENODEV;
}

static void bellatrix_smc_disable_d2_locked(struct apple_orion *orion)
{
}
#endif

static void bellatrix_smc_diag_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 smc_diag_work);
	bool active;

	mutex_lock(&orion->lock);
	active = !orion->suspended && orion->smc_published;
	mutex_unlock(&orion->lock);

	if (active)
		bellatrix_smc_log_diag_snapshot(orion, "post-Phase2+2s");
}

static const char *bellatrix_chi1_scale_str(enum bellatrix_chi1_scale scale)
{
	switch (scale) {
	case CHI1_SCALE_PER_PHASE:
		return "per-phase";
	case CHI1_SCALE_TOTAL_BUS:
		return "total-bus";
	default:
		return "unknown";
	}
}

static bool bellatrix_chi1_eval_scale_locked(struct apple_orion *orion,
					     u32 cha1, int ret_cha1,
					     u64 total_in_ma)
{
	struct device *dev = &orion->client->dev;

	lockdep_assert_held(&orion->lock);

	if (orion->chi1_override_ma >= BELLATRIX_CHI1_MIN_MA &&
	    total_in_ma >= ((u64)orion->chi1_override_ma * 3U) / 2U) {
		if (orion->chi1_scale != CHI1_SCALE_PER_PHASE) {
			orion->chi1_scale = CHI1_SCALE_PER_PHASE;
			dev_warn(dev,
				 "CHI1 scale latched as per-phase (override=%u mA total=%llu mA)\n",
				 orion->chi1_override_ma,
				 (unsigned long long)total_in_ma);
		}
		return orion->chi1_override_ma > BELLATRIX_CHI1_COLD_MAX_MA;
	}

	if (orion->chi1_scale == CHI1_SCALE_UNKNOWN &&
	    orion->chi1_override_ma >= BELLATRIX_CHI1_PROBE_MIN_MA &&
	    orion->chi1_override_ma <= BELLATRIX_CHI1_COLD_MAX_MA &&
	    time_after_eq(jiffies,
			  orion->chi1_set_jiffies +
			  msecs_to_jiffies(BELLATRIX_CHI1_SETTLE_MS)) &&
	    ret_cha1 == 0 && cha1 == orion->chi1_override_ma &&
	    total_in_ma >= BELLATRIX_CHI1_MIN_MA &&
	    total_in_ma <= ((u64)orion->chi1_override_ma * 115U) / 100U) {
		orion->chi1_scale = CHI1_SCALE_TOTAL_BUS;
		dev_info(dev,
			 "CHI1 scale verified as total-bus (override=%u mA CHA1=%u total=%llu mA)\n",
			 orion->chi1_override_ma, cha1,
			 (unsigned long long)total_in_ma);
	}

	return false;
}

static void bellatrix_irq_disable_op(struct apple_orion *orion);
static void bellatrix_irq_enable_op(struct apple_orion *orion);

/*
 * Single non-blocking CHI1 = 480 mA step-down write (up to 3 immediate
 * retries, ZERO msleep, ZERO CHA1 poll). Safe under lock+disable_irq and in
 * emergency OVP disconnect before opening CONFIG2[0]=0.
 */
static int bellatrix_chi1_write_stepdown_locked(struct apple_orion *orion,
						const char *reason)
{
	struct device *dev = &orion->client->dev;
	int attempt, ret = -ENODEV;

	lockdep_assert_held(&orion->lock);

#if IS_ENABLED(CONFIG_MFD_MACSMC)
	if (!orion->smc || !orion->has_chi1)
		return -ENODEV;

	for (attempt = 0; attempt < BELLATRIX_CHI1_RESTORE_RETRIES; attempt++) {
		ret = apple_smc_write_u32(orion->smc, SMC_KEY(CHI1),
					  BELLATRIX_CHI1_STEPDOWN_MA);
		if (ret == 0)
			return 0;
	}
	dev_err(dev,
		"CHI1 step-down write (%u mA) failed after %d attempts (%s, err=%d)\n",
		BELLATRIX_CHI1_STEPDOWN_MA,
		BELLATRIX_CHI1_RESTORE_RETRIES, reason, ret);
	return ret;
#else
	(void)dev;
	(void)attempt;
	return ret;
#endif
}

/* Non-blocking single CHA1 <= 480 mA check (ZERO msleep, ZERO GET_KEY_INFO). */
static int bellatrix_chi1_check_cha1_locked(struct apple_orion *orion,
					    u32 *cha1_out)
{
	u32 cha1 = 0;
	int ret;

	lockdep_assert_held(&orion->lock);

	if (cha1_out)
		*cha1_out = 0;

#if IS_ENABLED(CONFIG_MFD_MACSMC)
	if (!orion->smc)
		return -ENODEV;
	if (!orion->has_cha1)
		return 0;

	ret = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
					    SMC_KEY(CHA1), &cha1);
	if (cha1_out)
		*cha1_out = cha1;
	if (ret)
		return ret;
	return cha1 <= BELLATRIX_CHI1_STEPDOWN_MA ? 0 : -EAGAIN;
#else
	(void)cha1;
	(void)ret;
	return -ENODEV;
#endif
}

/*
 * Deterministic CHI1 hardware DAC step-down (RE14 §1.5, op_lock+lock held):
 * Write CHI1 = 480 mA and poll CHA1 <= 480 mA (up to 500 ms in 20 ms steps),
 * RELEASING lock, IRQ mask, and op_lock across every msleep so Bellatrix IRQ
 * and concurrent teardowns are never stalled (RT19 Blocker #2).
 */
static int bellatrix_chi1_stepdown_op_locked(struct apple_orion *orion,
					     const char *reason, u32 *cha1_out)
{
	struct device *dev = &orion->client->dev;
	u32 cha1 = 0;
	int ret;
	unsigned int elapsed_ms = 0;

	lockdep_assert_held(&orion->op_lock);
	lockdep_assert_held(&orion->lock);

	if (cha1_out)
		*cha1_out = 0;

	if (orion->removing || orion->suspended)
		return -ESHUTDOWN;

	ret = bellatrix_chi1_write_stepdown_locked(orion, reason);
	if (ret)
		return ret;

	for (;;) {
		ret = bellatrix_chi1_check_cha1_locked(orion, &cha1);
		if (cha1_out)
			*cha1_out = cha1;
		if (ret == 0)
			return 0;
		if (elapsed_ms >= BELLATRIX_CHI1_STEPDOWN_WAIT_MS)
			break;

		mutex_unlock(&orion->lock);
		if (!orion->suspended && !orion->removing)
			bellatrix_irq_enable_op(orion);
		mutex_unlock(&orion->op_lock);

		msleep(BELLATRIX_CHI1_STEPDOWN_POLL_MS);
		elapsed_ms += BELLATRIX_CHI1_STEPDOWN_POLL_MS;

		mutex_lock(&orion->op_lock);
		bellatrix_irq_disable_op(orion);
		mutex_lock(&orion->lock);

		if (orion->removing || orion->suspended)
			return -ESHUTDOWN;
	}

	dev_warn(dev,
		 "CHI1 step-down poll timed out after %u ms (%s, CHA1=%u err=%d)\n",
		 elapsed_ms, reason, cha1, ret);
	return ret == -EAGAIN ? -ETIMEDOUT : ret;
}

/*
 * True when no active charger input is feeding the SMC buck (Bellatrix input
 * FET is open, HV is inactive/disarmed, and SMC confirms CHIS==0 with either
 * Bellatrix unplugged (!connected || !ext_vbus_present) or VQ0u < 2500 mV).
 *
 * On J320 SMC firmware, CHA1 freezes at its last active value when CHIS==0
 * (e.g. after AC unplug or FET open), so polling CHA1 <= 480 times out
 * indefinitely while unplugged. With no charger input present, releasing
 * CHI1=0xffffffff after writing CHI1=480 is safe and avoids infinite
 * chi1_guard_work retry storms across unplug/suspend/resume.
 */
static bool bellatrix_smc_input_absent_locked(struct apple_orion *orion)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	u32 chis = 0, vq0u_mv = 0;
	int ret_chis = -ENODEV, ret_vq0 = -ENODEV;

	lockdep_assert_held(&orion->lock);

	if (orion->input_fet_closed || orion->hv_active || orion->hv_armed ||
	    orion->chhv_armed || orion->hv_exiting)
		return false;

	if (!orion->smc)
		return true;

	if (orion->has_chis) {
		ret_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
							 SMC_KEY(CHIS), &chis);
		if (ret_chis == 0 && chis != 0)
			return false;
	}

	if (!READ_ONCE(orion->connected) || !orion->ext_vbus_present)
		return (ret_chis == 0 && chis == 0) || !orion->has_chis;

	if (orion->has_vq0u) {
		ret_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u),
							&vq0u_mv);
		if (ret_chis == 0 && chis == 0 &&
		    ret_vq0 == 0 && vq0u_mv < BELLATRIX_VBUS_PRESENT_MV)
			return true;
	}

	return false;
#else
	return true;
#endif
}

static int bellatrix_chi1_release_locked(struct apple_orion *orion,
					 const char *reason)
{
	struct device *dev = &orion->client->dev;
	int attempt, ret = -ENODEV;

	lockdep_assert_held(&orion->lock);

#if IS_ENABLED(CONFIG_MFD_MACSMC)
	if (orion->smc && orion->has_chi1) {
		for (attempt = 0; attempt < BELLATRIX_CHI1_RESTORE_RETRIES;
		     attempt++) {
			ret = apple_smc_write_u32(orion->smc, SMC_KEY(CHI1),
						  BELLATRIX_CHI1_UNSET);
			if (ret == 0)
				break;
		}
	}
#else
	(void)attempt;
#endif

	if (ret == 0) {
		dev_info(dev,
			 "CHI1 stepped down (480 mA) and released to 0xffffffff (%s, prev=%u mA)\n",
			 reason, orion->chi1_override_ma);
		orion->chi1_override_ma = 0;
		orion->chi1_restore_pending = false;
		orion->chi1_restore_retries = 0;
		if (!orion->hv_active)
			cancel_delayed_work(&orion->chi1_guard_work);
		return 0;
	}

	if (!orion->removing && !orion->suspended) {
		orion->chi1_restore_retries++;
		if (orion->chi1_restore_retries <
		    BELLATRIX_CHI1_GUARD_MAX_RETRIES) {
			orion->chi1_restore_pending = true;
			dev_err(dev,
				"CHI1 release to 0xffffffff failed after %d attempts (%s, retry %u/%u, prev=%u mA, err=%d); retrying in %u ms\n",
				BELLATRIX_CHI1_RESTORE_RETRIES, reason,
				orion->chi1_restore_retries,
				BELLATRIX_CHI1_GUARD_MAX_RETRIES,
				orion->chi1_override_ma, ret,
				BELLATRIX_CHI1_RESTORE_RETRY_MS);
			mod_delayed_work(system_wq, &orion->chi1_guard_work,
					 msecs_to_jiffies(BELLATRIX_CHI1_RESTORE_RETRY_MS));
		} else {
			dev_err(dev,
				"CHI1 release to 0xffffffff gave up after %u retries (%s, prev=%u mA, err=%d); disarming guard\n",
				orion->chi1_restore_retries, reason,
				orion->chi1_override_ma, ret);
			orion->chi1_override_ma = 0;
			orion->chi1_restore_pending = false;
			orion->chi1_restore_retries = 0;
			if (!orion->hv_active)
				cancel_delayed_work(&orion->chi1_guard_work);
		}
	} else {
		orion->chi1_restore_pending = true;
		dev_err(dev,
			"CHI1 release to 0xffffffff failed during teardown (%s, prev=%u mA, err=%d)\n",
			reason, orion->chi1_override_ma, ret);
	}

	return ret;
}

static int bellatrix_chi1_restore_op_locked(struct apple_orion *orion,
					    const char *reason,
					    bool force_write)
{
	struct device *dev = &orion->client->dev;
	u32 cha1 = 0;
	int ret;

	lockdep_assert_held(&orion->op_lock);
	lockdep_assert_held(&orion->lock);

	if (orion->removing || orion->suspended)
		return -ESHUTDOWN;

	if (!force_write && !orion->chi1_override_ma &&
	    !orion->chi1_restore_pending) {
		if (!orion->hv_active)
			cancel_delayed_work(&orion->chi1_guard_work);
		return 0;
	}

	/*
	 * When charger input is absent (FET open, CHIS==0, unplugged or
	 * VQ0u < 2500 mV), J320 SMC freezes CHA1 at its last active value.
	 * Write CHI1=480 once and release CHI1=0xffffffff immediately without
	 * a futile 500 ms CHA1 poll.
	 */
	if (bellatrix_smc_input_absent_locked(orion)) {
		ret = bellatrix_chi1_write_stepdown_locked(orion, reason);
		if (ret == 0) {
			int cha1_ret = bellatrix_chi1_check_cha1_locked(orion,
									&cha1);

			if (cha1_ret == -EAGAIN)
				dev_info(dev,
					 "CHI1 restore (%s): charger input absent (frozen CHA1=%u); releasing CHI1=0xffffffff\n",
					 reason, cha1);
			if (cha1_ret == 0 || cha1_ret == -EAGAIN)
				return bellatrix_chi1_release_locked(orion,
								     reason);
			ret = cha1_ret;
		}
	} else {
		ret = bellatrix_chi1_stepdown_op_locked(orion, reason, &cha1);
		if (ret == 0)
			return bellatrix_chi1_release_locked(orion, reason);
		if (ret == -ESHUTDOWN || orion->removing || orion->suspended)
			return -ESHUTDOWN;
		if (ret == -ETIMEDOUT &&
		    bellatrix_smc_input_absent_locked(orion)) {
			dev_info(dev,
				 "CHI1 restore (%s): charger input absent after poll (frozen CHA1=%u); releasing CHI1=0xffffffff\n",
				 reason, cha1);
			return bellatrix_chi1_release_locked(orion, reason);
		}
	}

	if (orion->removing || orion->suspended) {
		orion->chi1_restore_pending = true;
		dev_err(dev,
			"CHI1 deterministic step-down failed during teardown (%s, prev=%u mA, CHA1=%u, err=%d); leaving CHI1=480\n",
			reason, orion->chi1_override_ma, cha1, ret);
		return ret;
	}

	orion->chi1_restore_retries++;
	if (orion->chi1_restore_retries < BELLATRIX_CHI1_GUARD_MAX_RETRIES) {
		/* NEVER write CHI1=0xffffffff while live input may be active */
		orion->chi1_restore_pending = true;
		dev_err(dev,
			"CHI1 deterministic step-down failed (%s, retry %u/%u, prev=%u mA, CHA1=%u, err=%d); retrying in %u ms\n",
			reason, orion->chi1_restore_retries,
			BELLATRIX_CHI1_GUARD_MAX_RETRIES,
			orion->chi1_override_ma, cha1, ret,
			BELLATRIX_CHI1_RESTORE_RETRY_MS);
		mod_delayed_work(system_wq, &orion->chi1_guard_work,
				 msecs_to_jiffies(BELLATRIX_CHI1_RESTORE_RETRY_MS));
		return ret;
	}

	if (ret == -ETIMEDOUT && !orion->input_fet_closed &&
	    !orion->hv_active && !orion->hv_armed && !orion->chhv_armed &&
	    !orion->hv_exiting) {
		dev_warn(dev,
			 "CHI1 step-down timed out %u times with input FET open (%s, prev=%u mA, CHA1=%u); releasing CHI1=0xffffffff and disarming guard\n",
			 orion->chi1_restore_retries, reason,
			 orion->chi1_override_ma, cha1);
		return bellatrix_chi1_release_locked(orion, reason);
	}

	dev_err(dev,
		"CHI1 deterministic step-down gave up after %u retries (%s, prev=%u mA, CHA1=%u, fet=%u, err=%d); leaving CHI1=480 and stopping retries\n",
		orion->chi1_restore_retries, reason, orion->chi1_override_ma,
		cha1, orion->input_fet_closed, ret);
	orion->chi1_override_ma = 0;
	orion->chi1_restore_pending = false;
	orion->chi1_restore_retries = 0;
	if (!orion->hv_active)
		cancel_delayed_work(&orion->chi1_guard_work);
	return ret;
}

static void bellatrix_open_input_fet_locked(struct apple_orion *orion,
					    bool cfg2_valid, u8 reg01)
{
	struct device *dev = &orion->client->dev;
	int ret;

	lockdep_assert_held(&orion->lock);

	if (orion->input_fet_closed ||
	    (cfg2_valid && (reg01 & BELLATRIX_CFG2_IN_PWR_MASK))) {
		u8 clr_val = cfg2_valid ? reg01 : orion->cfg2_shadow;

		orion->allow_cfg2_in_pwr_write = true;
		ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2,
					  clr_val & ~(BELLATRIX_CFG2_IN_PWR_MASK |
						      BELLATRIX_CFG2_ROLE_MASK));
		orion->allow_cfg2_in_pwr_write = false;
		if (ret)
			dev_err(dev, "failed to clear CONFIG2 IN_PWR: %d\n", ret);
	}

	orion->cfg2_shadow &= ~BELLATRIX_CFG2_IN_PWR_MASK;
	orion->input_fet_closed = false;
}

/*
 * Software-only input-power state cleanup when suspend()/remove()/shutdown()
 * has already performed hardware/SMC teardown while locks were dropped across
 * a sleep. Never touches I2C or SMC.
 */
static void bellatrix_clear_input_power_sw_state_locked(struct apple_orion *orion)
{
	lockdep_assert_held(&orion->lock);

	cancel_delayed_work(&orion->smc_diag_work);
	cancel_delayed_work(&orion->recommit_work);
	cancel_delayed_work(&orion->post_vbus_work);
	cancel_delayed_work(&orion->auto_chi1_work);

	orion->cfg2_shadow &= ~BELLATRIX_CFG2_IN_PWR_MASK;
	orion->input_fet_closed = false;
	orion->hv_active = false;
	orion->hv_armed = false;
	orion->hv_exiting = false;
	orion->hv_precond_warned = false;
	orion->contract_mv = 0;
	orion->smc_stage0_sent = false;
	orion->smc_phase1_sent = false;
	orion->smc_phase1_ma = 0;
	orion->smc_published = false;
	orion->smc_published_ma = 0;
	orion->d2ap_asserted = false;
	orion->d2db_asserted = false;
	orion->fake_d1_cleared = false;
	if (!READ_ONCE(orion->connected) || !READ_ONCE(allow_hinge_charging))
		orion->hv_failed = false;
	WRITE_ONCE(orion->vbus_event_jiffies, 0);
	complete_all(&orion->smc_contract_done);
}

/*
 * Strict reverse teardown order for hinge input power (RE14 §1.4 + RT19 #2):
 *   1. Single non-blocking CHI1=480 write (NO 500 ms poll while FET closed!)
 *   2. Emergency/OVP/fault: OPEN CONFIG2[0]=0 IMMEDIATELY (<1 ms isolation),
 *      then clear D2* + D2AP=0. Graceful teardown: clear D2* + D2AP=0 (0
 *      GET_KEY_INFO, 0 sleeps), then open CONFIG2[0]=0 immediately.
 *   3. Write CHHV={0, 5000} (100% OVP-safe because CONFIG2[0]==0; chhv_armed
 *      clears ONLY if write returns 0, staying fail-closed on failure).
 *   4. ONLY AFTER FET is open, check CHA1 <= 480: write CHI1=0xffffffff ONLY
 *      if CHA1 <= 480 confirmed, else leave chi1_restore_pending=true for
 *      chi1_guard_work retry (ZERO msleep under lock+disable_irq).
 */
static void bellatrix_disconnect_input_power_locked(struct apple_orion *orion,
						    bool force_smc_clear,
						    bool emergency_fet_first)
{
	struct device *dev = &orion->client->dev;
	u8 reg01 = 0;
	bool cfg2_valid, need_smc_clear, need_chi1, need_chhv_off;
	u32 cha1 = 0;
	int chi1_wr_ret = 0, ret;

	lockdep_assert_held(&orion->lock);

	cancel_delayed_work(&orion->smc_diag_work);
	cancel_delayed_work(&orion->recommit_work);
	cancel_delayed_work(&orion->post_vbus_work);
	cancel_delayed_work(&orion->auto_chi1_work);

	need_chi1 = orion->chi1_override_ma != 0 ||
		    orion->chi1_restore_pending ||
		    orion->hv_active || orion->hv_armed ||
		    orion->hv_exiting || orion->hv_preflight_busy;
	need_chhv_off = orion->hv_active || orion->hv_armed ||
			orion->chhv_armed ||
			orion->contract_mv > BELLATRIX_VBUS_5V_NOMINAL_MV;

	/* Step 1: Single non-blocking CHI1=480 write (NO pre-FET-open poll!) */
	if (need_chi1)
		chi1_wr_ret = bellatrix_chi1_write_stepdown_locked(orion,
								   "disconnect");

	cfg2_valid = (bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2,
					 &reg01) == 0);
	need_smc_clear = force_smc_clear || orion->smc_published ||
			 orion->smc_phase1_sent || orion->smc_stage0_sent ||
			 orion->d2ap_asserted || orion->d2db_asserted ||
			 (!orion->input_fet_closed && cfg2_valid &&
			  (reg01 & BELLATRIX_CFG2_IN_PWR_MASK));

	if (emergency_fet_first) {
		/* Step 2a (OVP/fault): Open CONFIG2[0]=0 IMMEDIATELY (<1 ms) */
		bellatrix_open_input_fet_locked(orion, cfg2_valid, reg01);
		/* Step 2b: Clear SMC Dock 2 keys + D2AP=0 */
		if (need_smc_clear)
			bellatrix_smc_disable_d2_locked(orion);
	} else {
		/* Step 2a (graceful): Clear SMC Dock 2 keys + D2AP=0 (0 sleeps) */
		if (need_smc_clear)
			bellatrix_smc_disable_d2_locked(orion);
		/* Step 2b: Open CONFIG2[0]=0 immediately */
		bellatrix_open_input_fet_locked(orion, cfg2_valid, reg01);
	}

	/* Step 3: Write CHHV={0, 5000} STRICTLY AFTER CONFIG2[0]=0 */
	if (need_chhv_off) {
		ret = bellatrix_smc_write_chhv_locked(orion, false,
						      BELLATRIX_VBUS_5V_NOMINAL_MV);
		if (ret)
			dev_err(dev,
				"CHHV={0,5000} revert failed after FET open (%d); keeping chhv_armed=%u fail-closed\n",
				ret, orion->chhv_armed);
	}
	orion->hv_active = false;
	orion->hv_armed = false;
	orion->hv_exiting = false;
	orion->hv_precond_warned = false;
	orion->contract_mv = 0;

	/*
	 * Step 4: ONLY AFTER FET open & CHHV={0,5000}, verify CHA1 <= 480.
	 * NEVER write CHI1=0xffffffff if step-down failed or CHA1 > 480;
	 * keep chi1_restore_pending=true so chi1_guard_work retries cleanly.
	 */
	if (need_chi1) {
		int cha1_ret = (chi1_wr_ret == 0)
			       ? bellatrix_chi1_check_cha1_locked(orion, &cha1)
			       : chi1_wr_ret;

		if (cha1_ret == 0) {
			bellatrix_chi1_release_locked(orion, "disconnect");
		} else if (chi1_wr_ret == 0 && cha1_ret == -EAGAIN &&
			   bellatrix_smc_input_absent_locked(orion)) {
			dev_info(dev,
				 "disconnect: charger input absent (frozen CHA1=%u); releasing CHI1=0xffffffff\n",
				 cha1);
			bellatrix_chi1_release_locked(orion,
						      "disconnect-unplugged");
		} else {
			orion->chi1_restore_pending = true;
			if (!orion->removing && !orion->suspended) {
				dev_warn(dev,
					 "disconnect deferring CHI1=0xffffffff: CHA1=%u (err=%d); retrying via chi1_guard_work in %u ms\n",
					 cha1, cha1_ret,
					 BELLATRIX_CHI1_RESTORE_RETRY_MS);
				mod_delayed_work(system_wq,
						 &orion->chi1_guard_work,
						 msecs_to_jiffies(BELLATRIX_CHI1_RESTORE_RETRY_MS));
			} else {
				dev_warn(dev,
					 "disconnect leaving CHI1=480 during teardown: CHA1=%u (err=%d)\n",
					 cha1, cha1_ret);
			}
		}
	} else {
		cancel_delayed_work(&orion->chi1_guard_work);
	}

	orion->smc_stage0_sent = false;
	orion->smc_phase1_sent = false;
	orion->smc_phase1_ma = 0;
	orion->smc_published = false;
	orion->smc_published_ma = 0;
	orion->d2ap_asserted = false;
	orion->d2db_asserted = false;
	orion->fake_d1_cleared = false;
	if (!READ_ONCE(orion->connected) || !READ_ONCE(allow_hinge_charging))
		orion->hv_failed = false;
	WRITE_ONCE(orion->vbus_event_jiffies, 0);
	/* Wake any Phase 1 contract waiter promptly on disconnect/fault */
	complete_all(&orion->smc_contract_done);
}

static int bellatrix_set_dnc(struct apple_orion *orion, bool enable)
{
	u8 reg00, new00;
	int ret;

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &reg00);
	if (ret)
		return ret;

	new00 = enable ? (reg00 | BELLATRIX_CFG_DATANOCHECK_ACC)
		       : (reg00 & ~BELLATRIX_CFG_DATANOCHECK_ACC);
	if (new00 != reg00)
		return bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG, new00);

	return 0;
}

static int bellatrix_idbus_send_break(struct apple_orion *orion)
{
	int ret;

	ret = bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_CMD,
				  BELLATRIX_IDBUS_CMD_BREAK);
	if (ret)
		return ret;
	msleep(20);
	return 0;
}

static int bellatrix_idbus_send_bus_reset(struct apple_orion *orion)
{
	int ret;

	ret = bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_CMD,
				  BELLATRIX_IDBUS_CMD_BUS_RESET);
	if (ret)
		return ret;
	usleep_range(500, 600);
	return bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_CMD, 0x00);
}

/*
 * Unconditional hardware safety teardown: drops 5V boost GPIO LOW, disables
 * ACC_PWR (preserving CONFIG2 bits [1:0]), resets PWROUT to 50 mA, restores
 * Low-Speed HS_CFG (0x20) before clearing HS_MODE and DNC.
 */
static void bellatrix_safety_teardown_locked(struct apple_orion *orion,
					     bool enter_suspend,
					     bool force_d2_clear)
{
	u8 reg01, reg02, reg06, reg00;

	/* 0. Disconnect hinge input power first (SMC D2ID=1/zero/D2NO=1 before CONFIG2[1:0]=0) */
	bellatrix_disconnect_input_power_locked(orion, force_d2_clear, false);

	/* 1. Unconditionally drop 5V boost GPIO LOW */
	gpiod_set_value_cansleep(orion->boost_gpio, 0);
	orion->boost_active = false;

	/*
	 * 2. Disable accessory power rail (ACC_PWR_DISABLE=1), clear role
	 * bits [5:4], preserve [1:0]
	 */
	if (bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01) == 0) {
		u8 new01 = (reg01 & ~BELLATRIX_CFG2_ROLE_MASK) |
			   BELLATRIX_CFG2_ACC_PWR_DISABLE;
		bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2, new01);
		orion->cfg2_shadow = new01;
	} else {
		orion->cfg2_shadow = (orion->cfg2_shadow &
				      ~BELLATRIX_CFG2_ROLE_MASK) |
				     BELLATRIX_CFG2_ACC_PWR_DISABLE;
	}

	/* 3. Reset PWROUT back to safe 50 mA */
	if (bellatrix_read_reg(orion, BELLATRIX_REG_PWROUT, &reg02) == 0) {
		u8 new02 = (reg02 & ~BELLATRIX_PWROUT_MASK) |
			   BELLATRIX_PWROUT_50MA;
		bellatrix_write_reg(orion, BELLATRIX_REG_PWROUT, new02);
	}

	/* 4. Restore HS_CFG to Low-Speed (0x20) BEFORE clearing CONFIG HS_MODE */
	if (bellatrix_read_reg(orion, BELLATRIX_REG_HS_CFG, &reg06) == 0) {
		u8 new06 = (reg06 & ~BELLATRIX_HS_CFG_MASK) |
			   BELLATRIX_HS_CFG_LS_A0;
		bellatrix_write_reg(orion, BELLATRIX_REG_HS_CFG, new06);
	}

	if (bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &reg00) == 0) {
		u8 new00 = reg00 & ~(BELLATRIX_CFG_HS_MODE |
				     BELLATRIX_CFG_DATANOCHECK_ACC);
		if (enter_suspend)
			new00 |= BELLATRIX_CFG_SUSPEND;
		bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG, new00);
	}

	if (enter_suspend)
		bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0_MASK,
				    BELLATRIX_EVENT0_MASK_SLEEP);

	orion->hs_active = false;
	orion->swap_dropped_hs = false;
	orion->role_swap_state = 0;
	cancel_delayed_work(&orion->role_swap_timeout_work);
	orion->empty_irq_count = 0;
}

static int bellatrix_init_ic_locked(struct apple_orion *orion,
				    bool force_d2_clear)
{
	struct device *dev = &orion->client->dev;
	u8 chip_id = 0, chip_rev = 0, reg00 = 0, reg06 = 0;
	int ret;

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_SYSID_2, &chip_id);
	if (ret)
		return ret;
	if (chip_id != BELLATRIX_CHIP_ID_VALUE) {
		dev_err(dev, "unexpected Bellatrix chip ID 0x%02x (expected 0x74)\n",
			chip_id);
		return -ENODEV;
	}

	/* Start from a known safe power-off Low-Speed state */
	bellatrix_safety_teardown_locked(orion, false, force_d2_clear);

	/* Exit suspend (clear bit 0) with HS_MODE & DNC clear */
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &reg00);
	if (ret)
		return ret;
	reg00 &= ~(BELLATRIX_CFG_SUSPEND | BELLATRIX_CFG_HS_MODE |
		   BELLATRIX_CFG_DATANOCHECK_ACC);
	ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG, reg00);
	if (ret)
		return ret;

	/* Silicon rev 0xA0 requires TWKMINHSAID (0x03) = 0x38 */
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CHIP_REV, &chip_rev);
	if (ret)
		return ret;
	orion->chip_rev = chip_rev;
	if (chip_rev == BELLATRIX_CHIP_REV_A0) {
		ret = bellatrix_write_reg(orion, BELLATRIX_REG_TWKMINHSAID,
					  BELLATRIX_TWKMINHSAID_A0);
		if (ret)
			return ret;
	}

	/* Ensure Low-Speed mode in HS_CFG (0x20 for rev 0xA0) */
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_HS_CFG, &reg06);
	if (ret)
		return ret;
	reg06 = (reg06 & ~BELLATRIX_HS_CFG_MASK) | BELLATRIX_HS_CFG_LS_A0;
	ret = bellatrix_write_reg(orion, BELLATRIX_REG_HS_CFG, reg06);
	if (ret)
		return ret;

	bellatrix_clear_events_and_faults(orion);
	ret = bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0_MASK,
				  BELLATRIX_EVENT0_MASK_ACTIVE);
	if (ret)
		return ret;

	return 0;
}

static bool bellatrix_wait_condet_locked(struct apple_orion *orion,
					 unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u8 st0 = BELLATRIX_STATUS0_NO_CON_DET;

	for (;;) {
		if (bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0) == 0 &&
		    bellatrix_is_connected(st0))
			return true;
		if (time_after_eq(jiffies, deadline))
			break;
		usleep_range(10000, 12000);
	}

	return false;
}

static int bellatrix_read_and_verify_digid_locked(struct apple_orion *orion,
						  u8 digital_id[6])
{
	struct device *dev = &orion->client->dev;
	unsigned long start = jiffies;
	unsigned long deadline = start + msecs_to_jiffies(BELLATRIX_DIGID_TIMEOUT_MS);
	unsigned long wake_at = start + msecs_to_jiffies(BELLATRIX_DIGID_TIMEOUT_MS / 2);
	bool sent_wake = false;

	while (time_before(jiffies, deadline)) {
		u8 st0 = 0, ev0 = 0, raw[8];
		int ret;

		ret = bellatrix_check_faults(orion, &st0);
		if (ret)
			return ret;
		if (!bellatrix_is_connected(st0))
			return -ENODEV;

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_EVENT0, &ev0);
		if (ret)
			return ret;
		if (ev0 & BELLATRIX_EVENT0_W0C_MASK)
			bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
					    (u8)~(ev0 & BELLATRIX_EVENT0_W0C_MASK));

		if (bellatrix_read_regs(orion, BELLATRIX_REG_DIGID_FIFO,
					raw, sizeof(raw)) == 0 &&
		    raw[0] == BELLATRIX_DIGID_MAGIC &&
		    apple_orion_crc8(raw, 7) == raw[7]) {
			const u8 *id = &raw[1];
			bool bd = !!(id[2] & BIT(0));
			bool hsaid = !!(id[4] & BIT(0));

			memcpy(digital_id, id, 6);
			dev_dbg(dev, "Digital ID valid (BD=%u HSAID=%u)\n",
				bd, hsaid);

			if (!bd || !hsaid) {
				dev_warn(dev,
					 "accessory lacks BulkData (BD=%u) or HSAID (HSAID=%u)\n",
					 bd, hsaid);
				return -EOPNOTSUPP;
			}
			return 0;
		}

		if (!sent_wake && time_after_eq(jiffies, wake_at)) {
			bellatrix_idbus_send_break(orion);
			bellatrix_idbus_send_bus_reset(orion);
			sent_wake = true;
		}

		msleep(20);
	}

	{
		struct bellatrix_snap snap;

		bellatrix_read_snapshot_locked(orion, &snap);
		dev_err(dev,
			"timed out waiting for valid Bellatrix Digital ID (CFG0=0x%02x CFG2=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ADC1=%d mV (ret=%d))\n",
			snap.cfg0, snap.cfg2, snap.st0, snap.st1, snap.st2,
			snap.adc_mv, snap.adc_ret);
	}
	return -ETIMEDOUT;
}

static int bellatrix_wait_post_boost_wake_locked(struct apple_orion *orion)
{
	struct device *dev = &orion->client->dev;
	unsigned long start = jiffies;
	unsigned long deadline = start + msecs_to_jiffies(BELLATRIX_POST_BOOST_WAKE_MS);

	while (time_before(jiffies, deadline)) {
		u8 st0 = 0, ev0 = 0;
		int ret;

		msleep(BELLATRIX_POST_BOOST_POLL_MS);

		ret = bellatrix_check_faults(orion, &st0);
		if (ret)
			return ret;
		if (!bellatrix_is_connected(st0))
			return -ENODEV;

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_EVENT0, &ev0);
		if (ret)
			return ret;

		if (ev0 & BELLATRIX_EVENT0_W0C_MASK)
			bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
					    (u8)~(ev0 & BELLATRIX_EVENT0_W0C_MASK));

		if (ev0 & (BELLATRIX_EVENT0_DIGITAL_ID |
			   BELLATRIX_EVENT0_IDBUS_RX_RDY)) {
			dev_dbg(dev, "accessory MCU wake at +%u ms (EVENT0=0x%02x)\n",
				jiffies_to_msecs(jiffies - start), ev0);
			msleep(BELLATRIX_POST_BOOST_SETTLE_MS);
			return 0;
		}
	}

	dev_dbg(dev, "no fresh DIG_ID/RX_RDY within %u ms (warm MCU); proceeding\n",
		BELLATRIX_POST_BOOST_WAKE_MS);
	return 0;
}

static int bellatrix_ls_link_upgrade_locked(struct apple_orion *orion,
					    struct apple_orion_hsaid_params *params,
					    u8 cur_limit_code)
{
	struct device *dev = &orion->client->dev;
	u8 tx_f0[HSAID_LS_LINK_REQ_LEN];
	u8 packed[HSAID_LS_LINK_REQ_LEN + 2];
	u8 start_reg = BELLATRIX_REG_IDBUS_RXLEN - HSAID_LS_LINK_REQ_LEN;
	int last_err = -ETIMEDOUT;
	unsigned int attempt, i;

	tx_f0[0] = HSAID_LS_OP_LINK_REQ;
	tx_f0[1] = HSAID_LS_LINK_STATE_ENABLE;
	tx_f0[2] = 0x00;
	put_unaligned_be16(HSAID_LS_HOST_RX_MAX_DEFAULT, &tx_f0[3]);
	tx_f0[5] = 0x00;
	tx_f0[6] = cur_limit_code;

	/* Reversed TX right-aligned before reg 0x60, followed by 0x60 & 0x61 */
	for (i = 0; i < HSAID_LS_LINK_REQ_LEN; i++)
		packed[HSAID_LS_LINK_REQ_LEN - 1 - i] = tx_f0[i];
	packed[HSAID_LS_LINK_REQ_LEN] = (HSAID_LS_LINK_RSP_LEN - 1) << 1;
	packed[HSAID_LS_LINK_REQ_LEN + 1] = ((HSAID_LS_LINK_REQ_LEN - 1) << 1) | 1;

	for (attempt = 1; attempt <= BELLATRIX_LS_MAX_ATTEMPTS; attempt++) {
		unsigned long deadline;
		bool attempt_failed = false;
		int ret;

		if (attempt > 1) {
			dev_dbg(dev, "retrying LS 0xF0 link-upgrade (%u/%u after sendBreak)\n",
				attempt, BELLATRIX_LS_MAX_ATTEMPTS);
			ret = bellatrix_idbus_send_break(orion);
			if (ret)
				return ret;
		}

		bellatrix_clear_events_and_faults(orion);

		ret = bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_FIFO, 0x00);
		if (ret)
			return ret;

		ret = bellatrix_write_regs(orion, start_reg, packed, sizeof(packed));
		if (ret)
			return ret;

		deadline = jiffies + msecs_to_jiffies(BELLATRIX_LS_TIMEOUT_MS);
		while (time_before(jiffies, deadline)) {
			u8 ev0 = 0, st0 = 0;

			ret = bellatrix_check_faults(orion, &st0);
			if (ret)
				return ret;
			if (!bellatrix_is_connected(st0))
				return -ENODEV;

			ret = bellatrix_read_reg(orion, BELLATRIX_REG_EVENT0, &ev0);
			if (ret)
				return ret;

			if (ev0 & BELLATRIX_EVENT0_CRC_ERR) {
				if (ev0 & BELLATRIX_EVENT0_W0C_MASK)
					bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
							    (u8)~(ev0 & BELLATRIX_EVENT0_W0C_MASK));
				bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_RXLEN, 0x01);
				last_err = -EBADMSG;
				attempt_failed = true;
				break;
			}

			if (ev0 & BELLATRIX_EVENT0_DIGITAL_ID) {
				if (ev0 & BELLATRIX_EVENT0_W0C_MASK)
					bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
							    (u8)~(ev0 & BELLATRIX_EVENT0_W0C_MASK));
				bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_RXLEN, 0x01);
				last_err = -EAGAIN;
				attempt_failed = true;
				break;
			}

			if ((ev0 & BELLATRIX_EVENT0_RX_VALID_MASK) ==
			    BELLATRIX_EVENT0_IDBUS_RX_RDY) {
				u8 rx_buf[HSAID_LS_LINK_RSP_LEN + 1];
				u16 tx_max;

				ret = bellatrix_read_regs(orion, BELLATRIX_REG_IDBUS_FIFO,
							  rx_buf, sizeof(rx_buf));
				if (ev0 & BELLATRIX_EVENT0_W0C_MASK)
					bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
							    (u8)~(ev0 & BELLATRIX_EVENT0_W0C_MASK));
				if (ret)
					return ret;

				if (rx_buf[0] == BELLATRIX_DIGID_MAGIC) {
					bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_RXLEN, 0x01);
					last_err = -EAGAIN;
					attempt_failed = true;
					break;
				}

				if (rx_buf[0] != HSAID_LS_OP_LINK_RSP) {
					dev_err(dev, "unexpected LS link response 0x%02x\n",
						rx_buf[0]);
					return -EPROTO;
				}

				tx_max = get_unaligned_be16(&rx_buf[2]);
				if (!tx_max || tx_max > HSAID_MAX_FRAME_PAYLOAD)
					tx_max = HSAID_LS_HOST_RX_MAX_DEFAULT;

				params->link_state = rx_buf[1];
				params->tx_max_len = tx_max;
				params->preamble_bytes = (u16)rx_buf[4] + 1;
				params->link_flags = rx_buf[5];

				dev_dbg(dev,
					"0xF1 link rsp: state=0x%02x tx_max=%u pre=%u flags=0x%02x\n",
					params->link_state, params->tx_max_len,
					params->preamble_bytes, params->link_flags);
				return 0;
			}

			if ((ev0 & BELLATRIX_EVENT0_DIGID_TIMEOUT) &&
			    !(ev0 & BELLATRIX_EVENT0_IDBUS_RX_RDY))
				bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
						    (u8)~BELLATRIX_EVENT0_DIGID_TIMEOUT);

			usleep_range(2000, 3000);
		}

		if (!attempt_failed) {
			bellatrix_write_reg(orion, BELLATRIX_REG_IDBUS_RXLEN, 0x01);
			last_err = -ETIMEDOUT;
		}
	}

	dev_err(dev, "Low-Speed 0xF0/0xF1 handshake failed after %u attempts (%d)\n",
		BELLATRIX_LS_MAX_ATTEMPTS, last_err);
	return last_err;
}

static int bellatrix_enter_hs_mode_locked(struct apple_orion *orion)
{
	struct device *dev = &orion->client->dev;
	u8 reg06 = 0, reg00 = 0, verify00 = 0;
	unsigned int iter;
	int ret;

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_HS_CFG, &reg06);
	if (ret)
		return ret;

	/* High-Speed mode: HS_CFG bits [5:4] = 0x00, 1 ms settle, then CONFIG |= 0x04 */
	reg06 = (reg06 & ~BELLATRIX_HS_CFG_MASK) | BELLATRIX_HS_CFG_HS;
	ret = bellatrix_write_reg(orion, BELLATRIX_REG_HS_CFG, reg06);
	if (ret)
		return ret;
	usleep_range(1000, 1500);

	for (iter = 0; iter < BELLATRIX_HS_LATCH_RETRIES; iter++) {
		u8 target00;

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &reg00);
		if (ret)
			return ret;

		target00 = reg00 | BELLATRIX_CFG_HS_MODE;
		if (reg00 != target00) {
			ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG,
						  target00);
			if (ret)
				return ret;
		}

		if (iter == 0)
			usleep_range(1000, 1500);
		else
			msleep(100);

		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &verify00);
		if (ret)
			return ret;
		if (verify00 & BELLATRIX_CFG_HS_MODE) {
			orion->hs_active = true;
			orion->swap_dropped_hs = false;
			orion->digid_recovery_count = 0;
			orion->last_digid_notify_jiffies = 0;
			dev_dbg(dev, "entered HS mode (0x06=0x%02x 0x00=0x%02x)\n",
				reg06, verify00);
			return 0;
		}
	}

	dev_err(dev, "HS_MODE failed to latch (CONFIG=0x%02x)\n", verify00);
	return -EIO;
}

static void bellatrix_exit_hs_mode_locked(struct apple_orion *orion)
{
	u8 reg06 = 0, reg00 = 0, verify00 = 0;
	unsigned int iter;

	lockdep_assert_held(&orion->lock);

	/* Match AppleOrionBellatrix::setHighSpeedMode(false) (0x9018988) */
	if (bellatrix_read_reg(orion, BELLATRIX_REG_HS_CFG, &reg06) == 0) {
		reg06 = (reg06 & ~BELLATRIX_HS_CFG_MASK) |
			BELLATRIX_HS_CFG_LS_A0;
		bellatrix_write_reg(orion, BELLATRIX_REG_HS_CFG, reg06);
	}
	usleep_range(1000, 1500);

	if (bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &reg00) == 0 &&
	    (reg00 & BELLATRIX_CFG_HS_MODE)) {
		u8 target00 = reg00 & ~BELLATRIX_CFG_HS_MODE;

		bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG, target00);
		for (iter = 0; iter < BELLATRIX_HS_LATCH_RETRIES; iter++) {
			usleep_range(100, 150);
			if (bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG,
					       &verify00) == 0 &&
			    !(verify00 & BELLATRIX_CFG_HS_MODE))
				break;
		}
	}

	orion->hs_active = false;
	orion->swap_dropped_hs = false;
}

static void bellatrix_irq_disable_op(struct apple_orion *orion)
{
	lockdep_assert_held(&orion->op_lock);

	if (orion->irq > 0 && orion->irq_enabled) {
		disable_irq(orion->irq);
		orion->irq_enabled = false;
	}
}

static void bellatrix_irq_enable_op(struct apple_orion *orion)
{
	lockdep_assert_held(&orion->op_lock);

	if (orion->irq > 0 && !orion->irq_enabled) {
		orion->irq_enabled = true;
		enable_irq(orion->irq);
	}
}

static void bellatrix_dnc_clear_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 dnc_clear_work);
	struct device *dev = &orion->client->dev;
	int ret;

	mutex_lock(&orion->lock);
	if (orion->suspended) {
		mutex_unlock(&orion->lock);
		return;
	}

	if (orion->hs_active) {
		dev_dbg(dev, "PCDNAF 10 s timer elapsed while HS active; keeping CONFIG.DNC\n");
		mutex_unlock(&orion->lock);
		return;
	}

	ret = bellatrix_set_dnc(orion, false);
	dev_info_ratelimited(dev, "cleared CONFIG.DNC after PCDNAF timer (%d)\n",
			     ret);
	mutex_unlock(&orion->lock);
}

static void bellatrix_recheck_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 recheck_work);
	struct device *dev = &orion->client->dev;
	u8 st0 = 0, st1 = 0, st2 = 0;
	bool attached = false;
	int ret;

	mutex_lock(&orion->lock);
	if (orion->suspended || READ_ONCE(orion->connected)) {
		mutex_unlock(&orion->lock);
		return;
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	if (!ret) {
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		if (bellatrix_is_connected(st0)) {
			dev_info(dev,
				 "Smart Connector accessory re-detected on delayed re-check #%u (ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
				 orion->recheck_step + 1, st0, st1, st2);
			WRITE_ONCE(orion->connected, true);
			orion->ext_vbus_present =
				bellatrix_is_consumer_vbus(st0, st2);
			orion->digid_recovery_count = 0;
			orion->last_digid_notify_jiffies = 0;
			attached = true;
		}
	}

	if (!attached) {
		orion->recheck_step++;
		if (orion->recheck_step < ARRAY_SIZE(bellatrix_recheck_delays_ms)) {
			unsigned int delay_ms = bellatrix_recheck_delays_ms[orion->recheck_step];

			mod_delayed_work(system_wq, &orion->recheck_work,
					 msecs_to_jiffies(delay_ms));
		}
	}
	mutex_unlock(&orion->lock);

	if (attached)
		blocking_notifier_call_chain(&orion->notifier,
					     APPLE_ORION_EVENT_ATTACH, NULL);
}

static void bellatrix_schedule_recheck_locked(struct apple_orion *orion)
{
	if (orion->suspended)
		return;
	orion->recheck_step = 0;
	mod_delayed_work(system_wq, &orion->recheck_work,
			 msecs_to_jiffies(bellatrix_recheck_delays_ms[0]));
}

static void bellatrix_role_swap_timeout_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 role_swap_timeout_work);
	struct device *dev = &orion->client->dev;
	u8 st0 = 0, st1 = 0, st2 = 0, cfg0 = 0, cfg2 = 0;
	unsigned long notify_event = 0;
	bool now_connected, now_ext_vbus;

	unsigned int prev_swap_state;
	bool had_swap_drop;

	mutex_lock(&orion->lock);
	if (orion->suspended || !orion->role_swap_state) {
		mutex_unlock(&orion->lock);
		return;
	}

	prev_swap_state = orion->role_swap_state;
	had_swap_drop = orion->swap_dropped_hs;

	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &cfg0);
	bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &cfg2);

	now_connected = bellatrix_is_connected(st0);
	now_ext_vbus = bellatrix_is_consumer_vbus(st0, st2);

	dev_warn(dev,
		 "PR_Swap timeout in state %u (ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG0=0x%02x CFG2=0x%02x conn=%u ext=%u hs=%u swap_drop=%u)\n",
		 prev_swap_state, st0, st1, st2, cfg0, cfg2,
		 now_connected, now_ext_vbus, orion->hs_active, had_swap_drop);

	orion->role_swap_state = 0;

	if (now_ext_vbus) {
		bellatrix_set_power_provider(orion, false,
					     BELLATRIX_PWROUT_50MA, 0);
		bellatrix_exit_hs_mode_locked(orion);
		WRITE_ONCE(orion->connected, true);
		orion->ext_vbus_present = true;
		notify_event = APPLE_ORION_EVENT_HS_RESET;
	} else if (!now_connected) {
		WRITE_ONCE(orion->connected, false);
		orion->hv_failed = false;
		bellatrix_safety_teardown_locked(orion, false, false);
		orion->ext_vbus_present = false;
		orion->digid_recovery_count = 0;
		orion->last_digid_notify_jiffies = 0;
		notify_event = APPLE_ORION_EVENT_DETACH;
		bellatrix_schedule_recheck_locked(orion);
	} else {
		bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2,
				    orion->cfg2_shadow & ~BELLATRIX_CFG2_ROLE_MASK);
		if (prev_swap_state >= 2 || had_swap_drop ||
		    !(cfg0 & BELLATRIX_CFG_HS_MODE)) {
			bellatrix_exit_hs_mode_locked(orion);
			notify_event = APPLE_ORION_EVENT_HS_RESET;
		} else {
			orion->swap_dropped_hs = false;
		}
	}

	mutex_unlock(&orion->lock);

	if (notify_event)
		blocking_notifier_call_chain(&orion->notifier, notify_event,
					     NULL);
}

static irqreturn_t bellatrix_irq_thread(int irq, void *data)
{
	struct apple_orion *orion = data;
	struct device *dev = &orion->client->dev;
	u8 ev0 = 0, fa = 0, fb = 0, fatal_fb = 0;
	u8 st0 = 0, st1 = 0, st2 = 0, cfg0 = 0, cfg2 = 0;
	unsigned long notify_event = 0;
	bool now_connected, now_ext_vbus, prev_ext_vbus;
	bool has_fault, hs_dropped, real_event;
	int ret;

	mutex_lock(&orion->lock);

	if (orion->suspended) {
		mutex_unlock(&orion->lock);
		return IRQ_NONE;
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_EVENT0, &ev0);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_FAULTA, &fa);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_FAULTB, &fb);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG, &cfg0);
	if (ret)
		goto err_i2c;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &cfg2);
	if (ret)
		goto err_i2c;

	/* Clear W0C bits so level-high AOP GPIO IRQ deasserts cleanly */
	if (ev0 & BELLATRIX_EVENT0_W0C_MASK)
		bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0,
				    (u8)~(ev0 & BELLATRIX_EVENT0_W0C_MASK));
	if (fa)
		bellatrix_write_reg(orion, BELLATRIX_REG_FAULTA, 0x00);
	if (fb)
		bellatrix_write_reg(orion, BELLATRIX_REG_FAULTB, 0x00);

	/*
	 * Match AppleOrionBellatrix::interruptAction (0x9017710..7730):
	 * rev 0xA0 silicon auto-clears CONFIG[2] (HS_MODE) on CON_DET without
	 * resetting HS_CFG (0x06)[5:4]; unconditionally restore Low-Speed mux
	 * (0x20) on every EVENT0_CON_DET.
	 */
	if ((ev0 & BELLATRIX_EVENT0_CON_DET) &&
	    orion->chip_rev == BELLATRIX_CHIP_REV_A0) {
		u8 reg06 = 0;

		if (bellatrix_read_reg(orion, BELLATRIX_REG_HS_CFG, &reg06) == 0)
			bellatrix_write_reg(orion, BELLATRIX_REG_HS_CFG,
					    (reg06 & ~BELLATRIX_HS_CFG_MASK) |
					    BELLATRIX_HS_CFG_LS_A0);
	}

	now_connected = bellatrix_is_connected(st0);
	now_ext_vbus = bellatrix_is_consumer_vbus(st0, st2);
	hs_dropped = (orion->hs_active || orion->swap_dropped_hs) &&
		     !(cfg0 & BELLATRIX_CFG_HS_MODE);

	/*
	 * Match AppleOrionBellatrix::interruptAction on rev 0xA0/0x11:
	 * - FAULTB[3] (0x08, tbnz #3) is the secondary ext_vbus transition.
	 * - FAULTB[4] (0x10, tbz #4) is PCDNAF (set CONFIG.DNC for 10 s).
	 * - FAULTB[2] (0x04) falls into Apple's non-fatal "Dock Removed?"
	 *   branch (!(fb & BIT(3))) and fires 50 ms after detach with boost
	 *   off; all other FAULTB bits (0, 1, 5..7) and all FAULTA bits
	 *   remain fatal and trigger safety teardown.
	 */
	if (bellatrix_is_ext_vbus_rev(orion) &&
	    (fb & BELLATRIX_FAULTB_DOCK_REM))
		dev_info_ratelimited(dev,
				     "non-fatal DOCK_REM event (rev=0x%02x FB=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
				     orion->chip_rev, fb, st0, st1, st2);

	if (bellatrix_is_ext_vbus_rev(orion) &&
	    (fb & BELLATRIX_FAULTB_EXT_VBUS))
		dev_info_ratelimited(dev,
				     "EXT_VBUS event (rev=0x%02x FB=0x%02x ST1=0x%02x ST2=0x%02x ext=%u->%u)\n",
				     orion->chip_rev, fb, st1, st2,
				     orion->ext_vbus_present, now_ext_vbus);

	if (fb & BELLATRIX_FAULTB_PCDNAF)
		bellatrix_handle_pcdnaf_locked(orion, fb, st0, st1, st2);

	fatal_fb = bellatrix_fatal_faultb_mask(orion, fb);
	has_fault = (fa != 0 || fatal_fb != 0);
	real_event = (ev0 || fa || fb || hs_dropped ||
		      now_connected != orion->connected ||
		      now_ext_vbus != orion->ext_vbus_present);

	if (real_event) {
		orion->empty_irq_count = 0;
		dev_info_ratelimited(dev,
				     "IRQ: EV0=0x%02x FA=0x%02x FB=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG0=0x%02x CFG2=0x%02x (conn=%u->%u ext=%u->%u hs=%u swap=%u)\n",
				     ev0, fa, fb, st0, st1, st2, cfg0, cfg2,
				     orion->connected, now_connected,
				     orion->ext_vbus_present, now_ext_vbus,
				     orion->hs_active, orion->role_swap_state);
	} else {
		orion->empty_irq_count++;
		dev_dbg(dev,
			"empty IRQ #%u: EV0=0x%02x FA=0x%02x FB=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG0=0x%02x CFG2=0x%02x\n",
			orion->empty_irq_count, ev0, fa, fb, st0, st1, st2,
			cfg0, cfg2);
		if (orion->empty_irq_count >= 5) {
			dev_warn_ratelimited(dev,
					     "spurious empty level-high IRQ burst (count=%u EV0=0x%02x FA=0x%02x FB=0x%02x); backing off 50 ms\n",
					     orion->empty_irq_count,
					     ev0, fa, fb);
			mutex_unlock(&orion->lock);
			msleep(50);
			return IRQ_HANDLED;
		}
	}

	/*
	 * 2-stage Host->Sink PR_Swap state machine (RE8 Q1/Q3):
	 * - Stage 1 (CON_DET #1): HS_CFG=0x20 written above; if Consumer is
	 *   not yet confirmed (detach bounce or CONFIG2[5:4]==0x10 still in
	 *   flight), suppress detach and advance role_swap_state = 2.
	 * - Stage 2 (CON_DET #2, or coalesced Consumer confirmation): call
	 *   setPowerProviderMode(0, 0) (PWROUT=0x00, shadow|=0x40,
	 *   CONFIG2=shadow&~0x30, boost_gpio=0), drop HS_MODE, and emit
	 *   APPLE_ORION_EVENT_HS_RESET so hid-apple-hsaid tears down the
	 *   Provider session and runs fresh Consumer-role re-enumeration.
	 */
	if (!has_fault && orion->role_swap_state) {
		bool swap_still_active =
			(cfg2 & BELLATRIX_CFG2_ROLE_MASK) == BELLATRIX_CFG2_ROLE_CONSUMER;

		if (now_ext_vbus &&
		    (orion->role_swap_state == 2 || !swap_still_active)) {
			struct bellatrix_snap snap;

			orion->role_swap_state = 0;
			orion->swap_dropped_hs = false;
			cancel_delayed_work(&orion->role_swap_timeout_work);
			bellatrix_set_power_provider(orion, false,
						     BELLATRIX_PWROUT_50MA, 0);
			bellatrix_exit_hs_mode_locked(orion);
			if (ev0 & BELLATRIX_EVENT0_DIGITAL_ID)
				bellatrix_set_dnc(orion, true);
			cancel_delayed_work(&orion->recheck_work);
			WRITE_ONCE(orion->connected, true);
			orion->ext_vbus_present = true;
			notify_event = APPLE_ORION_EVENT_HS_RESET;
			bellatrix_read_snapshot_locked(orion, &snap);
			dev_info(dev,
				 "PR_Swap Stage 2 Consumer confirmed (CFG0=0x%02x CFG2=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ADC1=%d mV (ret=%d)); boost OFF, HS dropped, notifying HSAID\n",
				 snap.cfg0, snap.cfg2, snap.st0, snap.st1,
				 snap.st2, snap.adc_mv, snap.adc_ret);
			mutex_unlock(&orion->lock);
			blocking_notifier_call_chain(&orion->notifier,
						     notify_event, NULL);
			return IRQ_HANDLED;
		}

		if (orion->role_swap_state == 1) {
			if ((ev0 & BELLATRIX_EVENT0_CON_DET) || now_ext_vbus) {
				orion->role_swap_state = 2;
				dev_info_ratelimited(dev,
						     "PR_Swap Stage 1 CON_DET (EV0=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG0=0x%02x CFG2=0x%02x); HS_CFG=0x20, awaiting CON_DET #2\n",
						     ev0, st0, st1, st2, cfg0, cfg2);
			} else {
				dev_dbg(dev,
					"PR_Swap Stage 1 non-CON_DET IRQ ignored (EV0=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG0=0x%02x CFG2=0x%02x)\n",
					ev0, st0, st1, st2, cfg0, cfg2);
			}
		} else {
			dev_info_ratelimited(dev,
					     "PR_Swap Stage 2 pending (EV0=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG0=0x%02x CFG2=0x%02x); suppressing detach\n",
					     ev0, st0, st1, st2, cfg0, cfg2);
		}
		if (hs_dropped) {
			orion->swap_dropped_hs = true;
			orion->hs_active = false;
		}
		mutex_unlock(&orion->lock);
		return IRQ_HANDLED;
	}

	/*
	 * Gate detach strictly on EVENT0.CON_DET and perform iPadOS's 50 ms
	 * STATUS0/STATUS1/STATUS2 debounce re-read before tearing down power
	 * or hinge input charging.
	 */
	if (!has_fault && !now_connected &&
	    (orion->connected || orion->hs_active)) {
		if (!(ev0 & BELLATRIX_EVENT0_CON_DET)) {
			dev_info_ratelimited(dev,
					     "ignoring transient !CON_DET without EVENT0_CON_DET (EV0=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
					     ev0, st0, st1, st2);
			now_connected = true;
		} else {
			u8 db_st0 = st0, db_st1 = st1, db_st2 = st2;

			msleep(BELLATRIX_DETACH_DEBOUNCE_MS);
			if (bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &db_st0) == 0 &&
			    bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &db_st1) == 0 &&
			    bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &db_st2) == 0) {
				st0 = db_st0;
				st1 = db_st1;
				st2 = db_st2;
				now_connected = bellatrix_is_connected(st0);
				now_ext_vbus =
					bellatrix_is_consumer_vbus(st0, st2);
				if (now_connected)
					dev_info_ratelimited(dev,
							     "CON_DET bounce cancelled after %u ms debounce (ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
							     BELLATRIX_DETACH_DEBOUNCE_MS,
							     st0, st1, st2);
			}
		}
	}

	prev_ext_vbus = orion->ext_vbus_present;

	if ((orion->input_fet_closed || orion->smc_published ||
	     orion->smc_phase1_sent || orion->smc_stage0_sent ||
	     orion->d2ap_asserted || orion->hv_active || orion->hv_armed ||
	     orion->chhv_armed || orion->hv_exiting ||
	     orion->chi1_override_ma || orion->chi1_restore_pending) &&
	    (!now_ext_vbus || has_fault || !now_connected)) {
		dev_warn(dev, "hinge input power fault/drop (fet=%u s0=%u p1=%u smc=%u d2ap=%u hv=%u armed=%u chhv=%u exit=%u ext=%u fault=%u conn=%u); disconnecting\n",
			 orion->input_fet_closed, orion->smc_stage0_sent,
			 orion->smc_phase1_sent, orion->smc_published,
			 orion->d2ap_asserted, orion->hv_active,
			 orion->hv_armed, orion->chhv_armed, orion->hv_exiting,
			 now_ext_vbus, has_fault, now_connected);
		if (!now_connected) {
			WRITE_ONCE(orion->connected, false);
			orion->hv_failed = false;
		} else if (orion->hv_active || orion->hv_armed ||
			   orion->chhv_armed || orion->hv_exiting) {
			orion->hv_failed = true;
		}
		if (!now_ext_vbus)
			orion->ext_vbus_present = false;
		bellatrix_disconnect_input_power_locked(orion, false, has_fault);
	}

	if (has_fault) {
		dev_warn(dev, "hardware fault (FAULTA=0x%02x FAULTB=0x%02x fatal=0x%02x); tearing down power\n",
			 fa, fb, fatal_fb);
		WRITE_ONCE(orion->connected, now_connected);
		if (!now_connected)
			orion->hv_failed = false;
		bellatrix_safety_teardown_locked(orion, false, false);
		orion->ext_vbus_present = now_ext_vbus;
		orion->digid_recovery_count = 0;
		orion->last_digid_notify_jiffies = 0;
		notify_event = now_connected ? APPLE_ORION_EVENT_FAULT
					     : APPLE_ORION_EVENT_DETACH;
		if (!now_connected)
			bellatrix_schedule_recheck_locked(orion);
	} else if (!now_connected && (orion->connected || orion->hs_active)) {
		dev_info(dev, "Smart Connector accessory detached (ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
			 st0, st1, st2);
		WRITE_ONCE(orion->connected, false);
		orion->hv_failed = false;
		bellatrix_safety_teardown_locked(orion, false, false);
		orion->ext_vbus_present = false;
		orion->digid_recovery_count = 0;
		orion->last_digid_notify_jiffies = 0;
		notify_event = APPLE_ORION_EVENT_DETACH;
		bellatrix_schedule_recheck_locked(orion);
	} else if (now_connected && !orion->connected) {
		dev_info(dev, "Smart Connector accessory attached (ext=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x)\n",
			 now_ext_vbus, st0, st1, st2);
		cancel_delayed_work(&orion->recheck_work);
		WRITE_ONCE(orion->connected, true);
		orion->ext_vbus_present = now_ext_vbus;
		orion->digid_recovery_count = 0;
		orion->last_digid_notify_jiffies = 0;
		notify_event = APPLE_ORION_EVENT_ATTACH;
	} else if (now_connected) {
		if (ev0 & BELLATRIX_EVENT0_DIGITAL_ID)
			bellatrix_set_dnc(orion, true);

		if (hs_dropped ||
		    (orion->hs_active &&
		     (ev0 & (BELLATRIX_EVENT0_DIGITAL_ID |
			     BELLATRIX_EVENT0_IDBUS_WAKE)))) {
			dev_info(dev,
				 "HS_MODE dropped in IRQ (EV0=0x%02x CFG0=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ext=%u); resetting HSAID session\n",
				 ev0, cfg0, st0, st1, st2, now_ext_vbus);
			if (now_ext_vbus && orion->boost_active)
				bellatrix_set_power_provider(orion, false,
							     BELLATRIX_PWROUT_50MA,
							     0);
			bellatrix_exit_hs_mode_locked(orion);
			orion->ext_vbus_present = now_ext_vbus;
			notify_event = APPLE_ORION_EVENT_HS_RESET;
		} else if (!orion->hs_active && !orion->activating &&
			   !orion->role_swap_state &&
			   (ev0 & BELLATRIX_EVENT0_DIGITAL_ID) &&
			   orion->digid_recovery_count < BELLATRIX_DIGID_RECOVERY_MAX &&
			   (!orion->last_digid_notify_jiffies ||
			    time_after_eq(jiffies,
					  orion->last_digid_notify_jiffies +
					  msecs_to_jiffies(BELLATRIX_DIGID_NOTIFY_COOLDOWN_MS)))) {
			orion->digid_recovery_count++;
			orion->last_digid_notify_jiffies = jiffies ? jiffies : 1;
			orion->ext_vbus_present = now_ext_vbus;
			if (now_ext_vbus && orion->boost_active)
				bellatrix_set_power_provider(orion, false,
							     BELLATRIX_PWROUT_50MA,
							     0);
			dev_info(dev,
				 "fresh DIGITAL_ID IRQ while connected & !hs_active (recovery %u/%u EV0=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ext=%u); notifying HSAID\n",
				 orion->digid_recovery_count,
				 BELLATRIX_DIGID_RECOVERY_MAX,
				 ev0, st0, st1, st2, now_ext_vbus);
			notify_event = APPLE_ORION_EVENT_HS_RESET;
		} else if (now_ext_vbus != prev_ext_vbus) {
			orion->ext_vbus_present = now_ext_vbus;
			if (now_ext_vbus && orion->boost_active)
				bellatrix_set_power_provider(orion, false,
							     BELLATRIX_PWROUT_50MA,
							     0);
			if (now_ext_vbus && READ_ONCE(allow_hinge_charging) &&
			    orion->smc && orion->has_d2ap)
				bellatrix_smc_stage0_d2_locked(orion);
			notify_event = now_ext_vbus
				       ? APPLE_ORION_EVENT_EXT_VBUS_ATTACH
				       : APPLE_ORION_EVENT_EXT_VBUS_DETACH;
		}
	}

	mutex_unlock(&orion->lock);

	if (notify_event)
		blocking_notifier_call_chain(&orion->notifier, notify_event, NULL);

	return IRQ_HANDLED;

err_i2c:
	mutex_unlock(&orion->lock);
	dev_err_ratelimited(dev, "I2C error in Bellatrix IRQ handler: %d\n", ret);
	/* Back off briefly to prevent a tight level-high IRQ spin on bus error */
	msleep(50);
	return IRQ_HANDLED;
}

/*
 * =========================================================================
 * Exported Consumer API
 * =========================================================================
 */

struct apple_orion *apple_orion_get_by_phandle(struct device *dev,
					       const char *propname)
{
	struct device_node *np;
	struct i2c_client *client;
	struct apple_orion *orion;

	if (!dev || !dev->of_node || !propname)
		return ERR_PTR(-EINVAL);

	np = of_parse_phandle(dev->of_node, propname, 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	if (client->dev.driver != &apple_orion_bellatrix_driver.driver) {
		put_device(&client->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	orion = i2c_get_clientdata(client);
	if (!orion) {
		put_device(&client->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	if (!try_module_get(THIS_MODULE)) {
		put_device(&client->dev);
		return ERR_PTR(-ENODEV);
	}

	if (!device_link_add(dev, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		module_put(THIS_MODULE);
		put_device(&client->dev);
		return ERR_PTR(-ENODEV);
	}

	return orion;
}
EXPORT_SYMBOL_GPL(apple_orion_get_by_phandle);

void apple_orion_put(struct apple_orion *orion)
{
	if (!orion)
		return;

	put_device(&orion->client->dev);
	module_put(THIS_MODULE);
}
EXPORT_SYMBOL_GPL(apple_orion_put);

int apple_orion_register_notifier(struct apple_orion *orion,
				  struct notifier_block *nb)
{
	if (!orion || !nb)
		return -EINVAL;

	return blocking_notifier_chain_register(&orion->notifier, nb);
}
EXPORT_SYMBOL_GPL(apple_orion_register_notifier);

int apple_orion_unregister_notifier(struct apple_orion *orion,
				    struct notifier_block *nb)
{
	if (!orion || !nb)
		return -EINVAL;

	return blocking_notifier_chain_unregister(&orion->notifier, nb);
}
EXPORT_SYMBOL_GPL(apple_orion_unregister_notifier);

bool apple_orion_is_connected(struct apple_orion *orion)
{
	if (!orion)
		return false;

	return READ_ONCE(orion->connected);
}
EXPORT_SYMBOL_GPL(apple_orion_is_connected);

int apple_orion_activate_hsaid(struct apple_orion *orion,
			       struct apple_orion_hsaid_params *params)
{
	struct device *dev;
	u8 st0 = 0, st1 = 0, st2 = 0;
	int vbus_mv = 0, adc_ret;
	u16 raw = 0;
	bool consumer_role;
	int ret;

	if (!orion || !params)
		return -EINVAL;

	dev = &orion->client->dev;
	memset(params, 0, sizeof(*params));

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->suspended) {
		ret = -ESHUTDOWN;
		goto out_unlock;
	}

	orion->activating = true;

	/* Ensure Bellatrix starts cleanly in Low-Speed with boost OFF */
	ret = bellatrix_init_ic_locked(orion, false);
	if (ret)
		goto out_teardown;

	if (!bellatrix_wait_condet_locked(orion, BELLATRIX_CONDET_SETTLE_MS)) {
		WRITE_ONCE(orion->connected, false);
		orion->hv_failed = false;
		orion->ext_vbus_present = false;
		ret = -ENODEV;
		goto out_teardown;
	}
	WRITE_ONCE(orion->connected, true);

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	if (ret)
		goto out_teardown;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
	if (ret)
		goto out_teardown;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	if (ret)
		goto out_teardown;

	consumer_role = bellatrix_is_consumer_vbus(st0, st2);
	adc_ret = bellatrix_read_vbus_mv_retry_locked(orion, &vbus_mv, &raw);
	orion->ext_vbus_present = consumer_role;

	/*
	 * HARD FAIL-CLOSED BOOST GUARD (RE8 Q1 + S17a #4c):
	 * If Bellatrix is in Consumer role OR ADC1 >= 2500 mV OR ADC1 read
	 * fails (adc_ret != 0), NEVER call set_power_provider(true) and NEVER
	 * drive boost_gpio=1! Keep boost_gpio=0, PWROUT=0x00,
	 * ACC_PWR_DISABLE=1 (0x40), and run Consumer-role HSAID bring-up with
	 * LS 0xF0 cur_limit_code=0.
	 */
	if (consumer_role || adc_ret != 0 ||
	    vbus_mv >= BELLATRIX_VBUS_PRESENT_MV) {
		dev_info(dev,
			 "Consumer/live-VBUS HSAID bring-up (boost OFF): consumer=%u adc_ret=%d vbus=%d mV raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x\n",
			 consumer_role, adc_ret, vbus_mv, raw, st0, st1, st2);

		ret = bellatrix_set_power_provider(orion, false,
						   BELLATRIX_PWROUT_50MA, 0);
		if (ret)
			goto out_teardown;

		/*
		 * Match AppleOrionIC::processVBUSStatusChange() + RE11a Stage 0:
		 * assert D2AP=1 and publish Stage 0 baseline (500 mA / 5000 mV,
		 * D2FC=0xe0024005, D2DE="orion", D2NO=1, NO D2SC) on Consumer
		 * VBUS attach before PD negotiation begins.
		 */
		if (consumer_role && READ_ONCE(allow_hinge_charging) &&
		    orion->smc && orion->has_d2ap)
			bellatrix_smc_stage0_d2_locked(orion);

		ret = bellatrix_check_faults(orion, NULL);
		if (ret)
			goto out_teardown;

		ret = bellatrix_read_and_verify_digid_locked(orion,
							     params->digital_id);
		if (ret)
			goto out_teardown;

		ret = bellatrix_set_dnc(orion, true);
		if (ret)
			goto out_teardown;

		ret = bellatrix_ls_link_upgrade_locked(orion, params, 0);
		if (ret)
			goto out_teardown;
	} else {
		/* Safety Step 1: 50 mA initial power + 5V boost */
		{
			u8 sel = bellatrix_pwrout_sel_for_ma(orion->acc_pwr_limit_ma);

			ret = bellatrix_set_power_provider(orion, true, sel, 0);
		}
		if (ret)
			goto out_teardown;
		msleep(20);

		ret = bellatrix_check_faults(orion, NULL);
		if (ret)
			goto out_teardown;

		/* Safety Step 2: Verify Digital ID CRC-8 + BD & HSAID before high current */
		ret = bellatrix_read_and_verify_digid_locked(orion,
							     params->digital_id);
		if (ret)
			goto out_teardown;

		/* Erratum #6: Set CONFIG DNC (0x20) after valid Digital ID */
		ret = bellatrix_set_dnc(orion, true);
		if (ret)
			goto out_teardown;

		/* Safety Step 3: Ramp to high current (1000 mA) and wait for MCU wake */
		{
			u8 sel = bellatrix_pwrout_sel_for_ma(orion->acc_sw_limit_ma);

			ret = bellatrix_set_power_provider(orion, true, sel, 0);
		}
		if (ret)
			goto out_teardown;

		ret = bellatrix_wait_post_boost_wake_locked(orion);
		if (ret)
			goto out_teardown;

		/* Step 4: Low-Speed 0xF0 -> 0xF1 HSAID link-upgrade handshake */
		{
			u8 code = bellatrix_cur_limit_code(orion->acc_sw_limit_ma);

			ret = bellatrix_ls_link_upgrade_locked(orion, params,
							       code);
		}
		if (ret)
			goto out_teardown;
	}

	/* Step 5: Switch Bellatrix DATA mux to High-Speed UART */
	ret = bellatrix_enter_hs_mode_locked(orion);
	if (ret)
		goto out_teardown;

	bellatrix_clear_events_and_faults(orion);
	bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0_MASK,
			    BELLATRIX_EVENT0_MASK_ACTIVE);
	orion->empty_irq_count = 0;

	{
		struct bellatrix_snap snap;

		bellatrix_read_snapshot_locked(orion, &snap);
		dev_info(dev,
			 "HSAID activated (role=%s tx_max=%u preamble=%u CFG0=0x%02x CFG2=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ADC1=%d mV (ret=%d))\n",
			 (consumer_role || adc_ret != 0 ||
			  vbus_mv >= BELLATRIX_VBUS_PRESENT_MV) ? "consumer" : "provider",
			 params->tx_max_len, params->preamble_bytes,
			 snap.cfg0, snap.cfg2, snap.st0, snap.st1, snap.st2,
			 snap.adc_mv, snap.adc_ret);
	}
	goto out_unlock;

out_teardown:
	{
		struct bellatrix_snap snap;

		bellatrix_read_snapshot_locked(orion, &snap);
		dev_warn(dev,
			 "HSAID activation failed (ret=%d CFG0=0x%02x CFG2=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ADC1=%d mV (ret=%d))\n",
			 ret, snap.cfg0, snap.cfg2, snap.st0, snap.st1,
			 snap.st2, snap.adc_mv, snap.adc_ret);
	}
	bellatrix_safety_teardown_locked(orion, false, false);
	bellatrix_clear_events_and_faults(orion);
	bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0_MASK,
			    BELLATRIX_EVENT0_MASK_ACTIVE);
out_unlock:
	orion->activating = false;
	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_orion_activate_hsaid);

void apple_orion_deactivate_hsaid(struct apple_orion *orion)
{
	if (!orion)
		return;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	bellatrix_safety_teardown_locked(orion, false, false);
	if (!orion->suspended) {
		bellatrix_clear_events_and_faults(orion);
		bellatrix_write_reg(orion, BELLATRIX_REG_EVENT0_MASK,
				    BELLATRIX_EVENT0_MASK_ACTIVE);
	}

	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
	cancel_delayed_work_sync(&orion->chi1_guard_work);
	cancel_delayed_work_sync(&orion->auto_chi1_work);
	cancel_delayed_work_sync(&orion->post_vbus_work);
	cancel_delayed_work_sync(&orion->recommit_work);
	cancel_delayed_work_sync(&orion->smc_diag_work);
}
EXPORT_SYMBOL_GPL(apple_orion_deactivate_hsaid);

bool apple_orion_hinge_charging_allowed(struct apple_orion *orion)
{
	if (!orion)
		return false;

	return READ_ONCE(allow_hinge_charging) && orion->has_d2ap &&
	       orion->irq > 0;
}
EXPORT_SYMBOL_GPL(apple_orion_hinge_charging_allowed);

int apple_orion_get_ext_vbus(struct apple_orion *orion,
			     bool *ext_vbus, int *vbus_mv)
{
	u8 st0 = 0, st2 = 0;
	int ret;

	if (!orion)
		return -EINVAL;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->suspended) {
		ret = -ESHUTDOWN;
		goto out_unlock;
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	if (ret)
		goto out_unlock;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	if (ret)
		goto out_unlock;

	orion->ext_vbus_present = bellatrix_is_consumer_vbus(st0, st2);
	if (ext_vbus)
		*ext_vbus = orion->ext_vbus_present;

	if (vbus_mv)
		ret = bellatrix_read_vbus_mv_locked(orion, vbus_mv, NULL);

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_orion_get_ext_vbus);

int apple_orion_set_host_boost(struct apple_orion *orion, bool enable)
{
	struct device *dev;
	u8 reg01 = 0, st0 = 0, st1 = 0, st2 = 0;
	bool notify_hs_reset = false;
	int ret;

	if (!orion)
		return -EINVAL;

	dev = &orion->client->dev;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->suspended) {
		ret = -ESHUTDOWN;
		goto out_unlock;
	}

	if (enable) {
		bool boost_off, consumer_role;

		if (!READ_ONCE(orion->connected)) {
			ret = -ENODEV;
			goto out_unlock;
		}
		if (orion->input_fet_closed || orion->smc_published ||
		    orion->smc_phase1_sent || orion->d2ap_asserted ||
		    orion->hv_active || orion->hv_armed ||
		    orion->chhv_armed || orion->hv_preflight_busy) {
			dev_warn(dev, "cannot enable host boost while input power is active (fet=%u p1=%u smc=%u d2ap=%u hv=%u armed=%u chhv=%u pf=%u)\n",
				 orion->input_fet_closed, orion->smc_phase1_sent,
				 orion->smc_published, orion->d2ap_asserted,
				 orion->hv_active, orion->hv_armed,
				 orion->chhv_armed, orion->hv_preflight_busy);
			ret = -EBUSY;
			goto out_unlock;
		}
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
		if (ret)
			goto out_unlock;
		if (reg01 & BELLATRIX_CFG2_IN_PWR_MASK) {
			ret = -EBUSY;
			goto out_unlock;
		}
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
		if (ret)
			goto out_unlock;
		if (!bellatrix_is_connected(st0)) {
			WRITE_ONCE(orion->connected, false);
			ret = -ENODEV;
			goto out_unlock;
		}
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
		if (ret)
			goto out_unlock;
		if (st1 & BELLATRIX_STATUS1_ACC_PWR_CONN) {
			dev_warn(dev,
				 "cannot enable host boost while acc_pwr input switch is connected (ST1=0x%02x CFG2=0x%02x)\n",
				 st1, reg01);
			ret = -EBUSY;
			goto out_unlock;
		}
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		if (ret)
			goto out_unlock;

		consumer_role = bellatrix_is_consumer_vbus(st0, st2) ||
				!!(st2 & BELLATRIX_STATUS2_CONSUMER);
		if (consumer_role) {
			orion->ext_vbus_present = true;
			dev_warn(dev,
				 "refusing host 5V boost while Bellatrix STATUS2[1] Consumer is set (ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
				 st0, st1, st2, reg01);
			ret = -EBUSY;
			goto out_unlock;
		}

		boost_off = !orion->boost_active ||
			    !!(reg01 & BELLATRIX_CFG2_ACC_PWR_DISABLE) ||
			    gpiod_get_value_cansleep(orion->boost_gpio) == 0;

		/*
		 * Guard against driving host 5V boost into live external 5V on
		 * Smart Connector acc_pwr using physical ADC1 (6 mV/LSB) when
		 * host boost is OFF. Retry transient ADC1 errors up to 3 times
		 * (10 ms apart) and fail CLOSED (-EBUSY) on any ADC1 error OR
		 * VBUS >= 2500 mV regardless of STATUS2 or STATUS1[3].
		 */
		if (boost_off) {
			int vbus_mv = 0;
			u16 raw = 0;
			int adc_ret;

			adc_ret = bellatrix_read_vbus_mv_retry_locked(orion,
								      &vbus_mv,
								      &raw);
			if (adc_ret != 0) {
				orion->ext_vbus_present = false;
				dev_warn(dev,
					 "refusing host 5V boost: ADC1 acc_pwr read failed after %u attempts (%d, ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
					 BELLATRIX_BOOST_ADC_RETRIES, adc_ret,
					 st0, st1, st2, reg01);
				ret = -EBUSY;
				goto out_unlock;
			}
			if (vbus_mv >= BELLATRIX_VBUS_PRESENT_MV) {
				orion->ext_vbus_present = false;
				dev_warn(dev,
					 "refusing host 5V boost with live acc_pwr VBUS=%d mV (raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
					 vbus_mv, raw, st0, st1, st2, reg01);
				ret = -EBUSY;
				goto out_unlock;
			}
		}

		if ((reg01 & BELLATRIX_CFG2_ROLE_MASK) == BELLATRIX_CFG2_ROLE_CONSUMER) {
			/*
			 * Match AppleOrionManager::setPowerRole(2) only when a
			 * one-shot Consumer request (0x10) is still pending.
			 */
			ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2,
						  (orion->cfg2_shadow & ~BELLATRIX_CFG2_ROLE_MASK) |
						  BELLATRIX_CFG2_ROLE_PROVIDER |
						  BELLATRIX_CFG2_ACC_PWR_DISABLE);
			if (ret)
				goto out_unlock;
			usleep_range(1000, 1500);
		}
		ret = bellatrix_set_power_provider(
			orion, true,
			bellatrix_pwrout_sel_for_ma(orion->acc_sw_limit_ma), 0);
		if (!ret) {
			bool was_swap_dropped = orion->swap_dropped_hs;
			struct bellatrix_snap snap;

			orion->role_swap_state = 0;
			cancel_delayed_work(&orion->role_swap_timeout_work);
			if (was_swap_dropped) {
				bellatrix_exit_hs_mode_locked(orion);
				notify_hs_reset = true;
			}
			bellatrix_read_snapshot_locked(orion, &snap);
			dev_info(dev,
				 "host 5V boost enabled (CFG0=0x%02x CFG2=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ADC1=%d mV (ret=%d))\n",
				 snap.cfg0, snap.cfg2, snap.st0, snap.st1,
				 snap.st2, snap.adc_mv, snap.adc_ret);
		}
	} else {
		/*
		 * 2-stage PR_Swap Host->Sink (RE8 Q3 / RE5 setPowerRole(1)):
		 * - If already in Consumer role (STATUS0[2]==0 && STATUS2[1]==1),
		 *   jump straight to setPowerProviderMode(0, 0).
		 * - Otherwise set role_swap_state=1, arm bounded timeout, and
		 *   write ONLY CONFIG2 = (shadow & ~0x20) | 0x10 while keeping
		 *   boost_gpio ON and leaving shadow/PWROUT/bit 6 untouched.
		 */
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
		if (ret)
			goto out_unlock;
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		if (ret)
			goto out_unlock;

		if (bellatrix_is_consumer_vbus(st0, st2)) {
			orion->role_swap_state = 0;
			orion->swap_dropped_hs = false;
			cancel_delayed_work(&orion->role_swap_timeout_work);
			orion->ext_vbus_present = true;
			ret = bellatrix_set_power_provider(orion, false,
							   BELLATRIX_PWROUT_50MA,
							   0);
			if (!ret && orion->hs_active) {
				bellatrix_exit_hs_mode_locked(orion);
				notify_hs_reset = true;
			}
		} else {
			u8 wire_cfg2 = (orion->cfg2_shadow &
					~BELLATRIX_CFG2_ROLE_PROVIDER) |
				       BELLATRIX_CFG2_ROLE_CONSUMER;

			orion->role_swap_state = 1;
			orion->swap_dropped_hs = false;
			ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2,
						  wire_cfg2);
			if (ret) {
				orion->role_swap_state = 0;
			} else {
				struct bellatrix_snap snap;

				mod_delayed_work(system_wq,
						 &orion->role_swap_timeout_work,
						 msecs_to_jiffies(BELLATRIX_ROLE_SWAP_TIMEOUT_MS));
				bellatrix_read_snapshot_locked(orion, &snap);
				dev_info(dev,
					 "PR_Swap Stage 1 setPowerRole(1) written (CFG2 wr=0x%02x shadow=0x%02x boost=%u CFG0=0x%02x CFG2=0x%02x ST0=0x%02x ST1=0x%02x ST2=0x%02x ADC1=%d mV (ret=%d))\n",
					 wire_cfg2, orion->cfg2_shadow,
					 orion->boost_active,
					 snap.cfg0, snap.cfg2, snap.st0,
					 snap.st1, snap.st2,
					 snap.adc_mv, snap.adc_ret);
			}
		}
	}

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);

	if (notify_hs_reset)
		blocking_notifier_call_chain(&orion->notifier,
					     APPLE_ORION_EVENT_HS_RESET, NULL);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_orion_set_host_boost);

static int bellatrix_check_input_vbus_fence_locked(struct apple_orion *orion,
						   int *vbus_mv_out,
						   u16 *raw_out,
						   u8 *st0_out, u8 *st1_out,
						   u8 *st2_out, u8 *reg01_out)
{
	struct device *dev = &orion->client->dev;
	u8 st0 = 0, st1 = 0, st2 = 0, reg01 = 0;
	int vbus_mv = 0, last_adc_ret = -ETIMEDOUT;
	u16 raw = 0;
	unsigned int poll;
	bool vbus_in_window = false;
	int ret;

	lockdep_assert_held(&orion->lock);

	ret = bellatrix_check_faults(orion, &st0);
	if (ret)
		return ret;
	if (!bellatrix_is_connected(st0)) {
		WRITE_ONCE(orion->connected, false);
		return -ENODEV;
	}

	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
	if (ret)
		return ret;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	if (ret)
		return ret;
	ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
	if (ret)
		return ret;

	if (!bellatrix_is_consumer_vbus(st0, st2)) {
		orion->ext_vbus_present = false;
		dev_warn(dev,
			 "refusing hinge input power: acc_pwr Consumer role absent (ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			 st0, st1, st2, reg01);
		return -ENOLINK;
	}
	orion->ext_vbus_present = true;

	/* Enforce host 5V boost OFF before measuring VBUS or closing IN_PWR */
	if (orion->boost_active) {
		ret = bellatrix_set_power_provider(orion, false,
						   BELLATRIX_PWROUT_50MA, 0);
		if (ret)
			return ret;
		usleep_range(5000, 6000);
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
		if (ret)
			return ret;
	}

	if (!(reg01 & BELLATRIX_CFG2_ACC_PWR_DISABLE) ||
	    gpiod_get_value_cansleep(orion->boost_gpio) != 0) {
		dev_err(dev,
			"SAFETY FENCE: host boost not fully off (ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			st0, st1, st2, reg01);
		return -EBUSY;
	}

	/*
	 * Strict 5V voltage fence on ADC1 (acc_pwr, 6 mV/LSB) before publishing
	 * to SMC or closing CONFIG2[0]: poll up to 10 x 10 ms (100 ms).
	 */
	for (poll = 0; poll < BELLATRIX_VBUS_POLL_ATTEMPTS; poll++) {
		last_adc_ret = bellatrix_read_vbus_mv_locked(orion, &vbus_mv,
							     &raw);
		if (last_adc_ret == 0 &&
		    vbus_mv >= BELLATRIX_VBUS_5V_MIN_MV &&
		    vbus_mv <= BELLATRIX_VBUS_5V_MAX_MV) {
			vbus_in_window = true;
			break;
		}
		if (poll + 1 < BELLATRIX_VBUS_POLL_ATTEMPTS)
			msleep(BELLATRIX_VBUS_POLL_INTERVAL_MS);
	}

	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);

	if (!vbus_in_window) {
		if (last_adc_ret) {
			dev_warn(dev,
				 "failed to read Bellatrix ADC1 acc_pwr VBUS after %u polls: err=%d (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
				 BELLATRIX_VBUS_POLL_ATTEMPTS, last_adc_ret,
				 vbus_mv, raw, st0, st1, st2, reg01);
			return last_adc_ret;
		}
		dev_warn(dev,
			 "SAFETY FENCE: hinge acc_pwr VBUS outside 5V window (%d..%d mV) after %u polls (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			 BELLATRIX_VBUS_5V_MIN_MV,
			 BELLATRIX_VBUS_5V_MAX_MV,
			 BELLATRIX_VBUS_POLL_ATTEMPTS,
			 vbus_mv, raw, st0, st1, st2, reg01);
		return -ERANGE;
	}

	if (!bellatrix_is_consumer_vbus(st0, st2)) {
		orion->ext_vbus_present = false;
		dev_warn(dev,
			 "SAFETY FENCE: acc_pwr Consumer role lost during ADC1 poll (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			 vbus_mv, raw, st0, st1, st2, reg01);
		return -ENOLINK;
	}
	if (!(reg01 & BELLATRIX_CFG2_ACC_PWR_DISABLE) ||
	    gpiod_get_value_cansleep(orion->boost_gpio) != 0) {
		dev_err(dev,
			"SAFETY FENCE: host boost re-enabled during ADC1 poll (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			vbus_mv, raw, st0, st1, st2, reg01);
		return -EBUSY;
	}

	if (vbus_mv_out)
		*vbus_mv_out = vbus_mv;
	if (raw_out)
		*raw_out = raw;
	if (st0_out)
		*st0_out = st0;
	if (st1_out)
		*st1_out = st1;
	if (st2_out)
		*st2_out = st2;
	if (reg01_out)
		*reg01_out = reg01;

	return 0;
}

static int bellatrix_connect_input_fet_locked(struct apple_orion *orion,
					      int *vbus_mv_out, u16 *raw_out)
{
	struct device *dev = &orion->client->dev;
	u8 st0 = 0, st1 = 0, st2 = 0, reg01 = 0;
	int vbus_mv = 0;
	u16 raw = 0;
	unsigned int poll;
	bool acc_pwr_conn = false;
	int ret;

	lockdep_assert_held(&orion->lock);

	ret = bellatrix_check_input_vbus_fence_locked(orion, &vbus_mv, &raw,
						      &st0, &st1, &st2, &reg01);
	if (ret)
		return ret;

	if (vbus_mv_out)
		*vbus_mv_out = vbus_mv;
	if (raw_out)
		*raw_out = raw;

	if (orion->input_fet_closed &&
	    (reg01 & BELLATRIX_CFG2_IN_PWR_CONNECT) &&
	    (st1 & BELLATRIX_STATUS1_ACC_PWR_CONN))
		return 0;

	/* Clear role-swap preference bits [5:4] as we close IN_PWR_CONNECT */
	orion->allow_cfg2_in_pwr_write = true;
	ret = bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2,
				  (reg01 & ~(BELLATRIX_CFG2_IN_PWR_MASK |
					     BELLATRIX_CFG2_ROLE_MASK)) |
				  BELLATRIX_CFG2_IN_PWR_CONNECT);
	orion->allow_cfg2_in_pwr_write = false;
	if (ret) {
		dev_err(dev,
			"failed to close CONFIG2 IN_PWR_CONNECT: err=%d (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			ret, vbus_mv, raw, st0, st1, st2, reg01);
		return ret;
	}
	orion->cfg2_shadow = (orion->cfg2_shadow &
			      ~(BELLATRIX_CFG2_IN_PWR_MASK |
				BELLATRIX_CFG2_ROLE_MASK)) |
			     BELLATRIX_CFG2_ACC_PWR_DISABLE |
			     BELLATRIX_CFG2_IN_PWR_CONNECT;

	/*
	 * Verify STATUS1[3] (ACC_PWR_CONN, 0x08, e.g. 0xc1 -> 0xc9) latches
	 * after CONFIG2[0]=1; unwind CONFIG2[0] on failure.
	 */
	for (poll = 0; poll < BELLATRIX_ACC_PWR_CONN_POLLS; poll++) {
		if (bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1,
				       &st1) == 0 &&
		    (st1 & BELLATRIX_STATUS1_ACC_PWR_CONN)) {
			acc_pwr_conn = true;
			break;
		}
		if (poll + 1 < BELLATRIX_ACC_PWR_CONN_POLLS)
			msleep(BELLATRIX_ACC_PWR_CONN_POLL_MS);
	}

	if (!acc_pwr_conn) {
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
		dev_err(dev,
			"CONFIG2[0] failed to latch STATUS1[3] ACC_PWR_CONN after %u polls (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x); clearing CONFIG2[0]\n",
			BELLATRIX_ACC_PWR_CONN_POLLS, vbus_mv, raw,
			st0, st1, st2, reg01);
		orion->cfg2_shadow &= ~BELLATRIX_CFG2_IN_PWR_MASK;
		orion->allow_cfg2_in_pwr_write = true;
		bellatrix_write_reg(orion, BELLATRIX_REG_CONFIG2,
				    reg01 & ~(BELLATRIX_CFG2_IN_PWR_MASK |
					      BELLATRIX_CFG2_ROLE_MASK));
		orion->allow_cfg2_in_pwr_write = false;
		orion->input_fet_closed = false;
		return -EIO;
	}

	orion->input_fet_closed = true;
	return 0;
}

static void bellatrix_recommit_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 recommit_work);
	struct device *dev = &orion->client->dev;
	bool do_log = false;
	u32 chis = 0;
	int ret_chis, ret_p2, d2ap_ret = -ENODEV;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->suspended || !READ_ONCE(orion->connected) ||
	    !READ_ONCE(allow_hinge_charging) ||
	    !READ_ONCE(probe_post_chis_recommit) ||
	    !orion->smc_published || !orion->input_fet_closed ||
	    !orion->smc || !orion->has_d2ap)
		goto out_unlock;

	ret_chis = bellatrix_smc_read_opt_u32(orion, SMC_KEY(CHIS), &chis);
	if (ret_chis || chis != 1) {
		dev_info(dev,
			 "SMC Dock 2 +250 ms post-CHIS recommit skipped: CHIS=%u (err=%d)\n",
			 chis, ret_chis);
		goto out_unlock;
	}

	ret_p2 = bellatrix_smc_phase2_d2_locked(orion, orion->smc_published_ma,
						orion->contract_mv ? orion->contract_mv
								   : BELLATRIX_VBUS_5V_NOMINAL_MV,
						&d2ap_ret);
	dev_info(dev,
		 "SMC Dock 2 +250 ms post-CHIS Phase 2 recommit (max_ma=%u, D2SC omitted): ret=%d D2AP=%d\n",
		 orion->smc_published_ma, ret_p2, d2ap_ret);
	do_log = true;

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	if (do_log)
		bellatrix_smc_log_diag_snapshot(orion, "post-recommit");
	mutex_unlock(&orion->op_lock);
}

static bool bellatrix_post_vbus_live_locked(struct apple_orion *orion)
{
	lockdep_assert_held(&orion->lock);

	return !orion->suspended && !orion->removing &&
	       READ_ONCE(orion->connected) &&
	       READ_ONCE(allow_hinge_charging) &&
	       orion->input_fet_closed && orion->smc_published &&
	       !orion->hv_active && !orion->hv_armed && !orion->chhv_armed &&
	       !orion->hv_exiting && orion->smc && orion->has_d2ap;
}

static bool bellatrix_post_vbus_can_continue_locked(struct apple_orion *orion)
{
	return bellatrix_post_vbus_live_locked(orion) &&
	       READ_ONCE(probe_post_vbus_d2sc);
}

static void bellatrix_post_vbus_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 post_vbus_work);
	struct device *dev = &orion->client->dev;
	bool a1_got_contract = false, do_final_log = false;
	bool d2sc_2pdo_dirty = false;
	u32 chis = 0, max_ma;
	u8 ac_w = 0;
	int ret, ret_chis, ret_acw, ret_p2, d2ap_ret = -ENODEV;
	ktime_t start;
	unsigned long wait_ret;
	s64 elapsed_ms;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (!bellatrix_post_vbus_can_continue_locked(orion))
		goto out_unlock;

	ret_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
						 SMC_KEY(CHIS), &chis);
	if (ret_chis || chis != 1) {
		dev_info(dev,
			 "SMC Dock 2 Gate A post-VBUS D2SC probe skipped: CHIS=%u (err=%d)\n",
			 chis, ret_chis);
		goto out_unlock;
	}

	max_ma = min_t(u32,
		       orion->smc_published_ma ? orion->smc_published_ma
					       : BELLATRIX_MAX_INPUT_MA,
		       BELLATRIX_MAX_INPUT_MA);

	/*
	 * Step A1 (1-PDO post-VBUS, D2DB stays 0): write 1-PDO D2SC + D2NO=1
	 * after CONFIG2[0]==1 & CHIS==1 and wait up to 500 ms for 0x710a02xx.
	 */
	WRITE_ONCE(orion->smc_contract_received, false);
	WRITE_ONCE(orion->smc_contract_pdo_idx, 0xff);
	reinit_completion(&orion->smc_contract_done);
	start = ktime_get();

	ret = bellatrix_smc_write_d2sc_post_vbus_locked(orion, max_ma, false);
	if (ret) {
		dev_warn(dev,
			 "SMC Dock 2 Gate A Step A1 (1-PDO post-VBUS) failed (%d)\n",
			 ret);
		goto out_unlock;
	}

	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);

	wait_ret = wait_for_completion_timeout(&orion->smc_contract_done,
					       msecs_to_jiffies(BELLATRIX_SMC_CONTRACT_WAIT_MS));

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	elapsed_ms = ktime_ms_delta(ktime_get(), start);
	if (!bellatrix_post_vbus_can_continue_locked(orion)) {
		dev_warn(dev,
			 "SMC Dock 2 Gate A Step A1 cancelled after %lld ms (susp=%u conn=%u allow=%u fet=%u pub=%u)\n",
			 elapsed_ms, orion->suspended,
			 READ_ONCE(orion->connected),
			 READ_ONCE(allow_hinge_charging),
			 orion->input_fet_closed, orion->smc_published);
		if (!READ_ONCE(allow_hinge_charging) && !orion->suspended)
			bellatrix_disconnect_input_power_locked(orion, false,
								false);
		goto out_unlock;
	}

	a1_got_contract = (wait_ret != 0 &&
			   READ_ONCE(orion->smc_contract_received));
	if (a1_got_contract) {
		u8 pdo_idx = READ_ONCE(orion->smc_contract_pdo_idx);

		dev_info(dev,
			 "SMC Dock 2 Gate A Step A1 (1-PDO post-VBUS): contract 0x710a02%02x arrived (pdo_idx=%u, elapsed=%lld ms)\n",
			 pdo_idx, pdo_idx, elapsed_ms);
	} else {
		dev_info(dev,
			 "SMC Dock 2 Gate A Step A1 (1-PDO post-VBUS): contract 0x710a02xx timed out after %u ms (elapsed=%lld ms)\n",
			 BELLATRIX_SMC_CONTRACT_WAIT_MS, elapsed_ms);
	}

	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	bellatrix_smc_log_diag_snapshot(orion, "post-vbus-1pdo");
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (!bellatrix_post_vbus_can_continue_locked(orion)) {
		if (!READ_ONCE(allow_hinge_charging) && !orion->suspended)
			bellatrix_disconnect_input_power_locked(orion, false,
								false);
		goto out_unlock;
	}

	/*
	 * Step A2 (2-PDO post-VBUS, 5V-locked on ep4, D2DB stays 0): only if
	 * no 0x710a02xx arrived in Step A1 and SMC still reports AC-W == 0xff.
	 */
	ret_acw = bellatrix_smc_read_opt_u8(orion, _SMC_KEY("AC-W"), &ac_w);
	if (!a1_got_contract && ret_acw == 0 && ac_w == 0xff) {
		WRITE_ONCE(orion->smc_contract_received, false);
		WRITE_ONCE(orion->smc_contract_pdo_idx, 0xff);
		reinit_completion(&orion->smc_contract_done);
		start = ktime_get();
		d2sc_2pdo_dirty = true;

		ret = bellatrix_smc_write_d2sc_post_vbus_locked(orion, max_ma,
								true);
		if (ret) {
			dev_warn(dev,
				 "SMC Dock 2 Gate A Step A2 (2-PDO post-VBUS) failed (%d); proceeding to 1-PDO finalize\n",
				 ret);
		} else {
			mutex_unlock(&orion->lock);
			if (!orion->suspended)
				bellatrix_irq_enable_op(orion);
			mutex_unlock(&orion->op_lock);

			wait_ret = wait_for_completion_timeout(
				&orion->smc_contract_done,
				msecs_to_jiffies(BELLATRIX_SMC_CONTRACT_WAIT_MS));

			mutex_lock(&orion->op_lock);
			bellatrix_irq_disable_op(orion);
			mutex_lock(&orion->lock);

			elapsed_ms = ktime_ms_delta(ktime_get(), start);
			if (!bellatrix_post_vbus_can_continue_locked(orion)) {
				dev_warn(dev,
					 "SMC Dock 2 Gate A Step A2 cancelled after %lld ms (susp=%u rem=%u conn=%u allow=%u probe=%u fet=%u pub=%u)\n",
					 elapsed_ms, orion->suspended,
					 orion->removing,
					 READ_ONCE(orion->connected),
					 READ_ONCE(allow_hinge_charging),
					 READ_ONCE(probe_post_vbus_d2sc),
					 orion->input_fet_closed,
					 orion->smc_published);
				if (!READ_ONCE(allow_hinge_charging) &&
				    !orion->suspended) {
					bellatrix_disconnect_input_power_locked(orion,
										false,
										false);
					goto out_unlock;
				}
				if (d2sc_2pdo_dirty &&
				    bellatrix_post_vbus_live_locked(orion))
					goto do_step_a3;
				goto out_unlock;
			}

			if (wait_ret && READ_ONCE(orion->smc_contract_received)) {
				u8 pdo_idx = READ_ONCE(orion->smc_contract_pdo_idx);

				dev_info(dev,
					 "SMC Dock 2 Gate A Step A2 (2-PDO post-VBUS, 5V fence): contract 0x710a02%02x arrived (pdo_idx=%u, elapsed=%lld ms)\n",
					 pdo_idx, pdo_idx, elapsed_ms);
			} else {
				dev_info(dev,
					 "SMC Dock 2 Gate A Step A2 (2-PDO post-VBUS, 5V fence): contract 0x710a02xx timed out after %u ms (elapsed=%lld ms)\n",
					 BELLATRIX_SMC_CONTRACT_WAIT_MS,
					 elapsed_ms);
			}

			mutex_unlock(&orion->lock);
			if (!orion->suspended)
				bellatrix_irq_enable_op(orion);
			bellatrix_smc_log_diag_snapshot(orion, "post-vbus-2pdo");
			bellatrix_irq_disable_op(orion);
			mutex_lock(&orion->lock);

			if (!bellatrix_post_vbus_can_continue_locked(orion)) {
				if (!READ_ONCE(allow_hinge_charging) &&
				    !orion->suspended) {
					bellatrix_disconnect_input_power_locked(orion,
										false,
										false);
					goto out_unlock;
				}
				if (d2sc_2pdo_dirty &&
				    bellatrix_post_vbus_live_locked(orion))
					goto do_step_a3;
				goto out_unlock;
			}
		}
	}

do_step_a3:
	/*
	 * Step A3 (5V 1-PDO finalize): ALWAYS restore clean 1-PDO D2SC +
	 * Phase 2 (D2FC=0xe0004007, "pd charger", D2NO=1) so D2SC/D2PM never
	 * remains stuck on an unrequested 9V PDO.
	 */
	ret = bellatrix_smc_write_d2sc_post_vbus_locked(orion, max_ma, false);
	ret_p2 = bellatrix_smc_phase2_d2_locked(orion, max_ma,
						BELLATRIX_VBUS_5V_NOMINAL_MV,
						&d2ap_ret);
	dev_info(dev,
		 "SMC Dock 2 Gate A Step A3 (5V 1-PDO finalize, max_ma=%u): d2sc_1pdo=%d phase2=%d D2AP=%d\n",
		 max_ma, ret, ret_p2, d2ap_ret);
	do_final_log = true;

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	if (do_final_log)
		bellatrix_smc_log_diag_snapshot(orion, "post-vbus-final");
	mutex_unlock(&orion->op_lock);
}

static int bellatrix_hv_check_steady_locked(struct apple_orion *orion,
					    const char *source,
					    bool *soft_exit_out)
{
	struct device *dev = &orion->client->dev;
	u8 st0 = 0, st2 = 0;
	int adc_mv = 0, btemp = 0;
	u32 chis = 0, ch0r = 0, cha1 = 0, vq0u_mv = 0, iq0_ma = 0, iq1_ma = 0;
	u64 total_in_ma = 0;
	int ret_fault, ret_st2, ret_adc, ret_chis, ret_ch0r;
	int ret_vq0, ret_iq0, ret_iq1, ret_cha1, ret_bt;
	bool per_phase_trip = false;
	bool hard_fault = false, under_fault = false;

	lockdep_assert_held(&orion->lock);

	if (soft_exit_out)
		*soft_exit_out = false;

	if (!READ_ONCE(allow_hinge_charging)) {
		dev_info(dev,
			 "HV guard (%s): allow_hinge_charging=0 -> disconnecting hinge input\n",
			 source);
		orion->hv_failed = false;
		bellatrix_disconnect_input_power_locked(orion, false, false);
		return -EPERM;
	}

	if (!READ_ONCE(orion->connected)) {
		orion->hv_failed = false;
		bellatrix_disconnect_input_power_locked(orion, false, false);
		return -ENODEV;
	}

	/*
	 * Blocker #1: If controlled 9V->5V exit is already in flight, never
	 * falsely latch hv_failed or drop CONFIG2[0] on slewing VQ0u.
	 */
	if (orion->hv_exiting) {
		if (soft_exit_out)
			*soft_exit_out = true;
		return -ECANCELED;
	}

	if (orion->hv_failed || !orion->hv_active || !orion->input_fet_closed ||
	    !orion->smc_published || !orion->smc) {
		if (orion->hv_active || orion->hv_armed || orion->chhv_armed ||
		    orion->input_fet_closed) {
			orion->hv_failed = true;
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
		}
		return -EIO;
	}

	ret_fault = bellatrix_check_faults(orion, &st0);
	ret_st2 = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	ret_adc = bellatrix_read_vbus_mv_locked(orion, &adc_mv, NULL);
	ret_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
						 SMC_KEY(CHIS), &chis);
	ret_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
						 SMC_KEY(CH0R), &ch0r);
	ret_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0u_mv);
	ret_iq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ0u), &iq0_ma);
	ret_iq1 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ1u), &iq1_ma);
	ret_cha1 = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
						 SMC_KEY(CHA1), &cha1);
	ret_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);
	total_in_ma = (u64)iq0_ma + (u64)iq1_ma;

	if (ret_fault || !bellatrix_is_connected(st0) || ret_st2 ||
	    !bellatrix_is_consumer_vbus(st0, st2) ||
	    ret_ch0r || ch0r != 0 ||
	    ret_vq0 || vq0u_mv > BELLATRIX_VBUS_9V_MAX_MV ||
	    ret_iq0 || ret_iq1 ||
	    total_in_ma > BELLATRIX_CHI1_GUARD_TOTAL_MAX_MA ||
	    ret_bt || btemp > BELLATRIX_BTEMP_MAX_DECI_C) {
		hard_fault = true;
	} else if (orion->chi1_override_ma > 0) {
		per_phase_trip = bellatrix_chi1_eval_scale_locked(orion, cha1,
								  ret_cha1,
								  total_in_ma);
		if (per_phase_trip)
			hard_fault = true;
	}

	if (!hard_fault && !READ_ONCE(allow_hinge_hv)) {
		dev_info(dev,
			 "HV guard (%s): allow_hinge_hv=0 -> writing CHI1=480 for controlled 9V->5V exit\n",
			 source);
		bellatrix_chi1_write_stepdown_locked(orion, "hv-soft-exit");
		if (soft_exit_out)
			*soft_exit_out = true;
		return -ECANCELED;
	}

	if (ret_adc || adc_mv < BELLATRIX_VBUS_9V_ADC_MIN_MV ||
	    ret_chis || chis != 1 ||
	    vq0u_mv < BELLATRIX_VBUS_9V_STEADY_MIN_MV)
		under_fault = true;

	if (hard_fault || under_fault) {
		dev_warn(dev,
			 "HV 9V guard tripped (%s) -> latching hv_failed & emergency FET-open disconnect (fault=%d ST0=0x%02x ST2=0x%02x ADC1=%d(%d) CHIS=%u(%d) CH0R=0x%x(%d) VQ0u=%u(%d) IQ0u=%u(%d) IQ1u=%u(%d) total=%llu B0AT=%d.%dC(%d) pp=%u)\n",
			 source, ret_fault, st0, st2, adc_mv, ret_adc,
			 chis, ret_chis, ch0r, ret_ch0r, vq0u_mv, ret_vq0,
			 iq0_ma, ret_iq0, iq1_ma, ret_iq1,
			 (unsigned long long)total_in_ma,
			 btemp / 10, abs(btemp % 10), ret_bt, per_phase_trip);
		bellatrix_log_hv_telemetry_locked(orion, "hv-guard-trip");
		orion->hv_failed = true;
		bellatrix_disconnect_input_power_locked(orion, false, true);
		return -ERANGE;
	}

	return 0;
}

static int bellatrix_apply_chi1_limit_ma_locked(struct apple_orion *orion,
						unsigned int target_ma,
						u32 vq0_5v_min_mv,
						const char *reason)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct device *dev = &orion->client->dev;
	u32 chis = 0, ch0r = 0, cha1 = 0;
	u32 vq0u_mv = 0, iq0_ma = 0, iq1_ma = 0;
	u32 vq0_min, vq0_max;
	u64 total_in_ma;
	int adc_mv = 0, btemp = 0;
	int ret, ret_chis, ret_ch0r, ret_adc, ret_vq0, ret_iq0, ret_iq1;
	int ret_cha1, ret_bt = 0;

	lockdep_assert_held(&orion->lock);

	if (!orion->smc)
		return -ENODEV;
	if (target_ma < BELLATRIX_CHI1_MIN_MA ||
	    target_ma > BELLATRIX_CHI1_MAX_MA)
		return -EINVAL;
	if (orion->suspended || orion->removing)
		return -ESHUTDOWN;
	if (!READ_ONCE(allow_hinge_charging))
		return -EPERM;
	if (!orion->has_chi1)
		return -ENOENT;
	if (orion->hv_preflight_busy ||
	    orion->chi1_restore_pending ||
	    (orion->hv_armed && !orion->hv_active) ||
	    (orion->chhv_armed && !orion->hv_active) ||
	    orion->hv_exiting)
		return -EBUSY;
	if (!READ_ONCE(orion->connected) || !orion->input_fet_closed ||
	    !orion->smc_published)
		return -EAGAIN;

	if (orion->hv_active && target_ma > BELLATRIX_CHI1_COLD_MAX_MA) {
		dev_warn(dev,
			 "CHI1 override %u mA (%s) refused at 9V (-ERANGE): per-phase ceiling is %u mA\n",
			 target_ma, reason, BELLATRIX_CHI1_COLD_MAX_MA);
		return -ERANGE;
	}

	ret_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
						 SMC_KEY(CHIS), &chis);
	if (ret_chis || chis != 1) {
		dev_warn(dev,
			 "CHI1 override %u mA (%s) refused: CHIS=%u (err=%d)\n",
			 target_ma, reason, chis, ret_chis);
		return -EAGAIN;
	}

	if (orion->has_ch0r) {
		ret_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
							 SMC_KEY(CH0R), &ch0r);
		if (ret_ch0r || ch0r != 0) {
			dev_warn(dev,
				 "CHI1 override %u mA (%s) refused: CH0R=0x%x (err=%d)\n",
				 target_ma, reason, ch0r, ret_ch0r);
			return -EAGAIN;
		}
	}

	ret_adc = bellatrix_read_vbus_mv_locked(orion, &adc_mv, NULL);
	if (orion->hv_active) {
		if (ret_adc || adc_mv < BELLATRIX_VBUS_9V_ADC_MIN_MV) {
			dev_warn(dev,
				 "CHI1 override %u mA (%s) refused at 9V: ADC1=%d mV (err=%d, min=%d mV)\n",
				 target_ma, reason, adc_mv, ret_adc,
				 BELLATRIX_VBUS_9V_ADC_MIN_MV);
			return -EAGAIN;
		}
		vq0_min = BELLATRIX_VBUS_9V_STEADY_MIN_MV;
		vq0_max = BELLATRIX_VBUS_9V_MAX_MV;
	} else {
		if (ret_adc || adc_mv < BELLATRIX_VBUS_5V_MIN_MV ||
		    adc_mv > BELLATRIX_VBUS_5V_MAX_MV) {
			dev_warn(dev,
				 "CHI1 override %u mA (%s) refused: ADC1=%d mV (err=%d, window=%u..%u mV)\n",
				 target_ma, reason, adc_mv, ret_adc,
				 BELLATRIX_VBUS_5V_MIN_MV,
				 BELLATRIX_VBUS_5V_MAX_MV);
			return -EAGAIN;
		}
		vq0_min = max_t(u32, BELLATRIX_CHI1_VBUS_MIN_MV, vq0_5v_min_mv);
		vq0_max = BELLATRIX_CHI1_VBUS_MAX_MV;
	}

	ret_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0u_mv);
	if (ret_vq0 || vq0u_mv < vq0_min || vq0u_mv > vq0_max) {
		dev_warn(dev,
			 "CHI1 override %u mA (%s) refused: VQ0u=%u mV (err=%d, window=%u..%u mV)\n",
			 target_ma, reason, vq0u_mv, ret_vq0, vq0_min, vq0_max);
		return -EAGAIN;
	}

	if (orion->has_btemp) {
		ret_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);
		if (ret_bt || btemp > BELLATRIX_BTEMP_MAX_DECI_C) {
			dev_warn(dev,
				 "CHI1 override %u mA (%s) refused: B0AT=%d.%dC (err=%d, max=42.0C)\n",
				 target_ma, reason, btemp / 10, abs(btemp % 10),
				 ret_bt);
			return -ERANGE;
		}
	}

	ret_iq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ0u), &iq0_ma);
	ret_iq1 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ1u), &iq1_ma);
	if (ret_iq0 || ret_iq1) {
		dev_warn(dev,
			 "CHI1 override %u mA (%s) refused: IQ0u/IQ1u unreadable (iq0_err=%d iq1_err=%d)\n",
			 target_ma, reason, ret_iq0, ret_iq1);
		return -EAGAIN;
	}
	total_in_ma = (u64)iq0_ma + (u64)iq1_ma;
	ret_cha1 = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
						 SMC_KEY(CHA1), &cha1);

	/*
	 * Dual-phase safety interlock: evaluate per-phase latch (sticky) and
	 * positive total-bus proof (750..1150 mA settled >=2s + CHA1 match +
	 * total_in in [500, 115%]) before ever allowing >1150 mA.
	 */
	if (bellatrix_chi1_eval_scale_locked(orion, cha1, ret_cha1,
					     total_in_ma)) {
		bellatrix_chi1_restore_op_locked(orion, "per-phase-trip", true);
		return -ERANGE;
	}

	if (target_ma > BELLATRIX_CHI1_COLD_MAX_MA &&
	    orion->chi1_scale != CHI1_SCALE_TOTAL_BUS) {
		dev_warn(dev,
			 "CHI1 override %u mA (%s) refused (-ERANGE): scale=%s (prev=%u mA CHA1=%u(err=%d) IQ0u=%u mA IQ1u=%u mA total=%llu mA)\n",
			 target_ma, reason,
			 bellatrix_chi1_scale_str(orion->chi1_scale),
			 orion->chi1_override_ma, cha1, ret_cha1,
			 iq0_ma, iq1_ma, (unsigned long long)total_in_ma);
		return -ERANGE;
	}

	if (total_in_ma > BELLATRIX_CHI1_WRITE_TOTAL_MAX_MA) {
		dev_warn(dev,
			 "CHI1 override %u mA (%s) refused (-ERANGE): live total input %llu mA exceeds %u mA cap (IQ0u=%u IQ1u=%u)\n",
			 target_ma, reason, (unsigned long long)total_in_ma,
			 BELLATRIX_CHI1_WRITE_TOTAL_MAX_MA,
			 iq0_ma, iq1_ma);
		return -ERANGE;
	}

	ret = apple_smc_write_u32(orion->smc, SMC_KEY(CHI1), target_ma);
	if (ret) {
		dev_warn(dev, "CHI1 write %u mA (%s) failed (%d)\n",
			 target_ma, reason, ret);
		return ret;
	}

	orion->chi1_override_ma = target_ma;
	orion->chi1_set_jiffies = jiffies;
	orion->chi1_restore_retries = 0;
	ret_cha1 = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
						 SMC_KEY(CHA1), &cha1);
	dev_info(dev,
		 "CHI1 override set (%s): CHI1=%u mA (0x%08x) CHA1=%u(err=%d) ADC1=%d mV VQ0u=%u mV IQ0u=%u mA IQ1u=%u mA total=%llu mA B0AT=%d.%dC hv=%u scale=%s\n",
		 reason, target_ma, target_ma, cha1, ret_cha1, adc_mv, vq0u_mv,
		 iq0_ma, iq1_ma, (unsigned long long)total_in_ma,
		 btemp / 10, abs(btemp % 10), orion->hv_active,
		 bellatrix_chi1_scale_str(orion->chi1_scale));
	bellatrix_log_hv_telemetry_locked(orion, reason);
	mod_delayed_work(system_wq, &orion->chi1_guard_work,
			 msecs_to_jiffies(BELLATRIX_CHI1_GUARD_INTERVAL_MS));
	return 0;
#else
	return -ENODEV;
#endif
}

static void bellatrix_auto_chi1_work_fn(struct work_struct *work)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 auto_chi1_work);
	struct device *dev = &orion->client->dev;
	unsigned int target_ma;
	u8 d2ps = 0;
	int ret;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	target_ma = READ_ONCE(auto_chi1_5v_ma);
	if (!target_ma || orion->suspended || orion->removing ||
	    !READ_ONCE(allow_hinge_charging) ||
	    orion->hv_active || orion->hv_armed || orion->chhv_armed ||
	    orion->hv_exiting || orion->hv_preflight_busy ||
	    orion->chi1_restore_pending || orion->chi1_override_ma ||
	    !READ_ONCE(orion->connected) || !orion->ext_vbus_present ||
	    !orion->input_fet_closed || !orion->smc_published ||
	    orion->contract_mv != BELLATRIX_VBUS_5V_NOMINAL_MV ||
	    !orion->smc)
		goto out_unlock;

	ret = bellatrix_smc_read_cached_u8(orion, orion->has_d2ps,
					   SMC_KEY(D2PS), &d2ps);
	if (ret) {
		dev_info(dev,
			 "auto CHI1 %u mA skipped: D2PS unreadable (err=%d)\n",
			 target_ma, ret);
		goto out_unlock;
	}
	if (d2ps != 0) {
		dev_info(dev,
			 "auto CHI1 %u mA skipped: native SMC Dock 2 contract active (D2PS=0x%02x)\n",
			 target_ma, d2ps);
		goto out_unlock;
	}

	ret = bellatrix_apply_chi1_limit_ma_locked(orion, target_ma,
						   BELLATRIX_AUTO_CHI1_VBUS_MIN_MV,
						   "auto-chi1");
	if (ret)
		dev_info(dev, "auto CHI1 %u mA not applied (%d)\n",
			 target_ma, ret);

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
#endif
}

static void bellatrix_chi1_guard_work_fn(struct work_struct *work)
{
	struct apple_orion *orion = container_of(to_delayed_work(work),
						 struct apple_orion,
						 chi1_guard_work);
	struct device *dev = &orion->client->dev;
	u32 vq0u_mv = 0, iq0_ma = 0, iq1_ma = 0, cha1 = 0;
	u64 total_in_ma = 0;
	int btemp = 0, ret_bt = 0;
	int ret_vq0 = -ENODEV, ret_iq0 = -ENODEV, ret_iq1 = -ENODEV;
	int ret_cha1 = -ENODEV;
	bool precond_ok, fault = false, per_phase_trip = false;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->suspended || orion->removing ||
	    (!orion->hv_active && !orion->chi1_override_ma &&
	     !orion->chi1_restore_pending))
		goto out_unlock;

	/*
	 * Blocker #2: Process chi1_restore_pending FIRST so failed "off"
	 * retries are NEVER starved when hv_active is true at 9V!
	 */
	if (orion->chi1_restore_pending) {
		int rret = bellatrix_chi1_restore_op_locked(orion, "retry",
							    true);

		if (orion->suspended || orion->removing)
			goto out_unlock;
		if (rret && !orion->hv_active)
			goto out_unlock;
	}

	/*
	 * Blocker #1: Skip steady-state 9V/5V VBUS guard while a controlled
	 * 9V->5V slew is in flight so slewing VQ0u never trips hv_failed.
	 */
	if (orion->hv_exiting)
		goto out_unlock;

	if (orion->hv_active) {
		bool soft_exit = false;
		int hv_ret = bellatrix_hv_check_steady_locked(orion, "2s-guard",
							      &soft_exit);
		if (hv_ret == 0 || soft_exit) {
			unsigned int next_ms = orion->chi1_restore_pending
					       ? BELLATRIX_CHI1_RESTORE_RETRY_MS
					       : BELLATRIX_CHI1_GUARD_INTERVAL_MS;
			mod_delayed_work(system_wq, &orion->chi1_guard_work,
					 msecs_to_jiffies(next_ms));
		}
		goto out_unlock;
	}

	if (orion->hv_armed || orion->chhv_armed || orion->hv_preflight_busy) {
		if (orion->chi1_override_ma)
			mod_delayed_work(system_wq, &orion->chi1_guard_work,
					 msecs_to_jiffies(BELLATRIX_CHI1_GUARD_INTERVAL_MS));
		goto out_unlock;
	}

	if (orion->chi1_restore_pending || !orion->chi1_override_ma)
		goto out_unlock;

	precond_ok = READ_ONCE(orion->connected) &&
		     READ_ONCE(allow_hinge_charging) &&
		     orion->input_fet_closed &&
		     orion->smc_published &&
		     orion->smc != NULL;

	if (!precond_ok) {
		if (!READ_ONCE(orion->connected) ||
		    !READ_ONCE(allow_hinge_charging))
			orion->hv_failed = false;
		fault = true;
	} else {
		ret_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u),
							&vq0u_mv);
		ret_iq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ0u),
							&iq0_ma);
		ret_iq1 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ1u),
							&iq1_ma);
		ret_cha1 = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
							 SMC_KEY(CHA1), &cha1);
		if (orion->has_btemp)
			ret_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);
		total_in_ma = (u64)iq0_ma + (u64)iq1_ma;
		if (ret_vq0 || ret_iq0 || ret_iq1 ||
		    vq0u_mv < BELLATRIX_CHI1_VBUS_MIN_MV ||
		    vq0u_mv > BELLATRIX_CHI1_VBUS_MAX_MV ||
		    total_in_ma > BELLATRIX_CHI1_GUARD_TOTAL_MAX_MA ||
		    (orion->has_btemp &&
		     (ret_bt || btemp > BELLATRIX_BTEMP_MAX_DECI_C))) {
			fault = true;
		} else {
			per_phase_trip = bellatrix_chi1_eval_scale_locked(orion,
									  cha1,
									  ret_cha1,
									  total_in_ma);
			if (per_phase_trip)
				fault = true;
		}
	}

	if (fault) {
		dev_warn(dev,
			 "CHI1 guard tripped -> stepping down CHI1=480->0xffffffff (prev=%u mA precond=%u per_phase_trip=%u VQ0u=%u(err=%d) IQ0u=%u(err=%d) IQ1u=%u(err=%d) total=%llu mA B0AT=%d.%dC(%d))\n",
			 orion->chi1_override_ma, precond_ok, per_phase_trip,
			 vq0u_mv, ret_vq0, iq0_ma, ret_iq0, iq1_ma, ret_iq1,
			 (unsigned long long)total_in_ma,
			 btemp / 10, abs(btemp % 10), ret_bt);
		bellatrix_chi1_restore_op_locked(orion, "guard-trip", true);
		goto out_unlock;
	}

	mod_delayed_work(system_wq, &orion->chi1_guard_work,
			 msecs_to_jiffies(BELLATRIX_CHI1_GUARD_INTERVAL_MS));

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
}

/*
 * Two-phase RE11a/RE11b + RE14 9V HV hinge input power control (reusing the
 * existing 11-symbol exported ABI via flag bits packed into max_ma).
 */
int apple_orion_set_input_power(struct apple_orion *orion,
				bool enable, bool ext_vbus, u32 max_ma)
{
	struct device *dev;
	u8 st0 = 0, st1 = 0, st2 = 0, reg01 = 0;
	int vbus_mv = 0, d2ap_ret = -ENODEV;
	bool is_phase1, is_hv9v, is_hv_prep_exit, is_hv_exit, is_hv_check;
	bool is_hv_fail, log_post_phase2 = false;
	u32 req_ma;
	u16 raw = 0;
	int ret;

	if (!orion)
		return -EINVAL;

	dev = &orion->client->dev;

	is_hv9v = !!(max_ma & APPLE_ORION_INPUT_PWR_HV_9V);
	is_hv_prep_exit = !!(max_ma & APPLE_ORION_INPUT_PWR_HV_PREP_EXIT);
	is_hv_exit = !!(max_ma & APPLE_ORION_INPUT_PWR_HV_EXIT);
	is_hv_check = !!(max_ma & APPLE_ORION_INPUT_PWR_HV_CHECK);
	is_hv_fail = !!(max_ma & APPLE_ORION_INPUT_PWR_HV_FAIL);
	is_phase1 = (max_ma == 0) || !!(max_ma & APPLE_ORION_INPUT_PWR_PHASE1);
	req_ma = max_ma & APPLE_ORION_INPUT_PWR_MA_MASK;

	/* Lock-free zero-side-effect fast path when 9V HV is disabled */
	if (enable && is_phase1 && is_hv9v && !READ_ONCE(allow_hinge_hv))
		return -EOPNOTSUPP;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (!enable) {
		bool was_active = orion->input_fet_closed ||
				  orion->smc_published ||
				  orion->smc_phase1_sent ||
				  orion->smc_stage0_sent ||
				  orion->d2ap_asserted ||
				  orion->d2db_asserted ||
				  orion->hv_active ||
				  orion->hv_armed ||
				  orion->chhv_armed ||
				  orion->hv_exiting ||
				  orion->chi1_override_ma != 0 ||
				  orion->chi1_restore_pending;
		bool restore_pending;

		if (orion->suspended || orion->removing)
			bellatrix_clear_input_power_sw_state_locked(orion);
		else
			bellatrix_disconnect_input_power_locked(orion, false, false);
		restore_pending = orion->chi1_restore_pending;
		mutex_unlock(&orion->lock);
		if (!orion->suspended && !orion->removing)
			bellatrix_irq_enable_op(orion);
		mutex_unlock(&orion->op_lock);
		if (!restore_pending)
			cancel_delayed_work_sync(&orion->chi1_guard_work);
		cancel_delayed_work_sync(&orion->post_vbus_work);
		cancel_delayed_work_sync(&orion->recommit_work);
		cancel_delayed_work_sync(&orion->smc_diag_work);
		if (was_active)
			usleep_range(10000, 12000);
		return 0;
	}

	if (!READ_ONCE(allow_hinge_charging)) {
		orion->hv_failed = false;
		if (orion->suspended || orion->removing)
			bellatrix_clear_input_power_sw_state_locked(orion);
		else if (orion->hv_active || orion->hv_armed || orion->chhv_armed ||
			 orion->hv_exiting || orion->input_fet_closed)
			bellatrix_disconnect_input_power_locked(orion, false,
								false);
		ret = -EPERM;
		goto out_unlock;
	}
	if (orion->irq <= 0) {
		dev_warn(dev, "refusing hinge input power without valid Bellatrix IRQ\n");
		ret = -ENODEV;
		goto out_unlock;
	}
	if (!ext_vbus) {
		ret = -EINVAL;
		goto out_unlock;
	}
	if (orion->suspended || orion->removing || !READ_ONCE(orion->connected)) {
		if (!READ_ONCE(orion->connected))
			orion->hv_failed = false;
		ret = (orion->suspended || orion->removing) ? -ESHUTDOWN : -ENODEV;
		goto out_unlock;
	}

	/* 1 s watchdog HV telemetry + allow_hinge_hv check */
	if (is_hv_check) {
		bool soft_exit = false;

		ret = bellatrix_hv_check_steady_locked(orion, "1s-watchdog",
						       &soft_exit);
		goto out_unlock;
	}

	/* Controlled 9V -> 5V step 1: clamp CHI1=480 -> CHA1<=480 before Request PDO[1] */
	if (is_hv_prep_exit) {
		u32 cha1 = 0;
		bool restore_pending;

		if (is_hv_fail)
			orion->hv_failed = true;
		/*
		 * Blocker #1: Set hv_exiting=true BEFORE cancelling guard work
		 * or unlocking across sleep so 2s guard never trips on slewing
		 * VQ0u; keep chhv_armed tracked and chi1_limit_ma blocked.
		 */
		orion->hv_exiting = true;
		cancel_delayed_work(&orion->chi1_guard_work);

		ret = bellatrix_chi1_stepdown_op_locked(orion, "hv-prep-exit",
							&cha1);
		if (orion->suspended || orion->removing) {
			bellatrix_clear_input_power_sw_state_locked(orion);
			ret = -ESHUTDOWN;
			goto out_unlock;
		}
		if (ret || !READ_ONCE(orion->connected) ||
		    !READ_ONCE(allow_hinge_charging) ||
		    !orion->input_fet_closed) {
			dev_warn(dev,
				 "HV controlled exit prep failed (CHA1=%u err=%d conn=%u fet=%u); escalating to fault disconnect\n",
				 cha1, ret, READ_ONCE(orion->connected),
				 orion->input_fet_closed);
			orion->hv_failed = true;
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
			if (!ret)
				ret = !READ_ONCE(orion->connected) ? -ENODEV
								   : -EIO;
			goto out_unlock;
		}

		restore_pending = orion->chi1_restore_pending;
		mutex_unlock(&orion->lock);
		if (!orion->suspended && !orion->removing)
			bellatrix_irq_enable_op(orion);
		mutex_unlock(&orion->op_lock);
		if (!restore_pending)
			cancel_delayed_work_sync(&orion->chi1_guard_work);
		return 0;
	}

	/* Controlled 9V -> 5V step 2: verify VQ0u<=5600 -> CHHV={0,5000} -> CHI1=0xffffffff */
	if (is_hv_exit) {
		u32 cha1 = 0, vq0u_mv = 0;
		unsigned int elapsed_ms = 0;
		bool vbus_safe_5v = false;
		int step_ret, ret_vq0 = -ENODEV;

		if (is_hv_fail)
			orion->hv_failed = true;
		orion->hv_exiting = true;

		step_ret = bellatrix_chi1_stepdown_op_locked(orion,
							     "hv-exit-5v",
							     &cha1);
		if (orion->suspended || orion->removing) {
			bellatrix_clear_input_power_sw_state_locked(orion);
			ret = -ESHUTDOWN;
			goto out_unlock;
		}
		if (!READ_ONCE(orion->connected) ||
		    !READ_ONCE(allow_hinge_charging)) {
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
			ret = !READ_ONCE(allow_hinge_charging) ? -EPERM : -ENODEV;
			goto out_unlock;
		}

		/*
		 * Blocker #1: If a real fault already dropped CONFIG2[0] during
		 * the slew, NEVER return 0 (would enter zombie HSAID_PD_ACTIVE_5V).
		 */
		if (!orion->input_fet_closed) {
			dev_warn(dev,
				 "HV controlled exit aborted: input FET already dropped during slew\n");
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
			ret = -EIO;
			goto out_unlock;
		}

		for (;;) {
			ret_vq0 = bellatrix_smc_read_ioft_milli(orion,
								SMC_KEY(VQ0u),
								&vq0u_mv);
			if (ret_vq0 == 0 &&
			    vq0u_mv <= BELLATRIX_CHI1_VBUS_MAX_MV) {
				vbus_safe_5v = true;
				break;
			}
			if (elapsed_ms >= BELLATRIX_VBUS_5V_EXIT_MS)
				break;

			/* Blocker #2: release locks & IRQ mask across sleep */
			mutex_unlock(&orion->lock);
			if (!orion->suspended)
				bellatrix_irq_enable_op(orion);
			mutex_unlock(&orion->op_lock);

			msleep(BELLATRIX_VBUS_5V_EXIT_POLL_MS);
			elapsed_ms += BELLATRIX_VBUS_5V_EXIT_POLL_MS;

			mutex_lock(&orion->op_lock);
			bellatrix_irq_disable_op(orion);
			mutex_lock(&orion->lock);

			if (orion->suspended || orion->removing ||
			    !READ_ONCE(orion->connected) ||
			    !READ_ONCE(allow_hinge_charging) ||
			    !orion->input_fet_closed) {
				dev_warn(dev,
					 "HV controlled exit interrupted during VQ0u slew poll (susp=%u rem=%u conn=%u allow=%u fet=%u)\n",
					 orion->suspended, orion->removing,
					 READ_ONCE(orion->connected),
					 READ_ONCE(allow_hinge_charging),
					 orion->input_fet_closed);
				orion->hv_exiting = false;
				if (orion->suspended || orion->removing) {
					bellatrix_clear_input_power_sw_state_locked(orion);
					ret = -ESHUTDOWN;
				} else {
					bellatrix_disconnect_input_power_locked(orion,
										false,
										true);
					ret = !READ_ONCE(allow_hinge_charging) ? -EPERM :
					      (!READ_ONCE(orion->connected) ? -ENODEV : -EIO);
				}
				goto out_unlock;
			}
		}

		if (!vbus_safe_5v) {
			dev_err(dev,
				"HV controlled exit failed: VQ0u=%u mV (err=%d) still > %u mV after %u ms -> opening CONFIG2[0]=0 FIRST\n",
				vq0u_mv, ret_vq0,
				BELLATRIX_CHI1_VBUS_MAX_MV, elapsed_ms);
			orion->hv_failed = true;
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
			ret = -ETIMEDOUT;
			goto out_unlock;
		}

		ret = bellatrix_smc_write_chhv_locked(orion, false,
						      BELLATRIX_VBUS_5V_NOMINAL_MV);
		if (ret) {
			dev_err(dev,
				"HV controlled exit CHHV={0,5000} write failed (%d); disconnecting\n",
				ret);
			orion->hv_failed = true;
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
			goto out_unlock;
		}

		orion->hv_active = false;
		orion->hv_armed = false;
		orion->hv_exiting = false;
		/*
		 * Blocker #2: NEVER write CHI1=0xffffffff if CHI1 step-down
		 * failed; keep chi1_restore_pending=true for chi1_guard_work.
		 */
		if (step_ret == 0) {
			bellatrix_chi1_release_locked(orion, "hv-exit-5v");
		} else {
			orion->chi1_restore_pending = true;
			dev_warn(dev,
				 "HV controlled exit deferring CHI1=0xffffffff: step-down failed (CHA1=%u err=%d); retrying in %u ms\n",
				 cha1, step_ret,
				 BELLATRIX_CHI1_RESTORE_RETRY_MS);
			if (!orion->removing && !orion->suspended)
				mod_delayed_work(system_wq,
						 &orion->chi1_guard_work,
						 msecs_to_jiffies(BELLATRIX_CHI1_RESTORE_RETRY_MS));
		}

		{
			u32 ma_5v = min_t(u32,
					  req_ma ? req_ma : BELLATRIX_MAX_INPUT_MA,
					  BELLATRIX_MAX_INPUT_MA);

			orion->contract_mv = BELLATRIX_VBUS_5V_NOMINAL_MV;
			ret = bellatrix_smc_phase2_d2_locked(orion, ma_5v,
							     BELLATRIX_VBUS_5V_NOMINAL_MV,
							     &d2ap_ret);
			if (ret) {
				bellatrix_disconnect_input_power_locked(orion,
									true,
									false);
				goto out_unlock;
			}
			orion->smc_published = true;
			orion->smc_published_ma = ma_5v;
			bellatrix_log_hv_telemetry_locked(orion, "hv-exit-5v");
		}
		ret = 0;
		goto out_unlock;
	}

	/*
	 * 9V HV Phase 1 prep (at proven 5V, CONFIG2[0]==1, BEFORE PD Request PDO[2]):
	 *   - Refuse -EOPNOTSUPP (zero side effects) if !allow_hinge_hv, hv_failed,
	 *     missing probe-cached SMC keys, or 5V contract not established.
	 *   - Step CHI1=480 -> confirm CHA1<=480 (locks released across sleep).
	 *   - Write CHHV={1, 9000} BEFORE returning 0; verify ret==0, CHIS==1, CH0R==0.
	 */
	if (is_phase1 && is_hv9v) {
		u32 chis = 0, ch0r = 0, cha1 = 0, vq0u_mv = 0;
		int btemp = 0, r_chis, r_ch0r, r_vq0, r_bt;

		if (orion->hv_preflight_busy) {
			ret = -EBUSY;
			goto out_unlock;
		}
		if (!READ_ONCE(allow_hinge_hv) || orion->hv_failed ||
		    !bellatrix_hv_keys_ready(orion) ||
		    !orion->input_fet_closed || !orion->smc_published ||
		    orion->hv_active || orion->hv_armed || orion->chhv_armed ||
		    orion->hv_exiting || orion->chi1_restore_pending) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}

		ret = bellatrix_check_faults(orion, &st0);
		if (ret || !bellatrix_is_connected(st0)) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		if (ret || !bellatrix_is_consumer_vbus(st0, st2)) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}
		ret = bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
		if (ret || !(reg01 & BELLATRIX_CFG2_IN_PWR_CONNECT)) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}

		r_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
						       SMC_KEY(CHIS), &chis);
		r_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
						       SMC_KEY(CH0R), &ch0r);
		r_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u),
						      &vq0u_mv);
		r_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);
		if (r_chis || chis != 1 || r_ch0r || ch0r != 0 ||
		    r_vq0 || vq0u_mv < BELLATRIX_CHI1_VBUS_MIN_MV ||
		    vq0u_mv > BELLATRIX_CHI1_VBUS_MAX_MV ||
		    r_bt || btemp > BELLATRIX_BTEMP_MAX_DECI_C) {
			if (!orion->hv_precond_warned) {
				orion->hv_precond_warned = true;
				dev_warn_ratelimited(dev,
						     "HV 9V Phase 1 prep refused: CHIS=%u(%d) CH0R=0x%x(%d) VQ0u=%u(%d) B0AT=%d.%dC(%d)\n",
						     chis, r_chis, ch0r, r_ch0r,
						     vq0u_mv, r_vq0,
						     btemp / 10,
						     abs(btemp % 10), r_bt);
			}
			if (r_bt == 0 && btemp > BELLATRIX_BTEMP_MAX_DECI_C)
				orion->hv_failed = true;
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}

		/*
		 * (a) Set hv_armed BEFORE unlocked step-down sleep so
		 * chi1_limit_ma returns -EBUSY and host boost stays blocked
		 * across the entire Phase 1 prep window (RT19b Finding #2).
		 */
		orion->hv_armed = true;
		ret = bellatrix_chi1_stepdown_op_locked(orion, "hv-phase1-prep",
							&cha1);
		if (ret) {
			orion->hv_armed = false;
			orion->hv_failed = true;
			orion->chi1_restore_pending = true;
			if (!orion->removing && !orion->suspended)
				mod_delayed_work(system_wq,
						 &orion->chi1_guard_work,
						 msecs_to_jiffies(BELLATRIX_CHI1_RESTORE_RETRY_MS));
			goto out_unlock;
		}

		if (orion->removing || orion->suspended) {
			orion->hv_armed = false;
			ret = -ESHUTDOWN;
			goto out_unlock;
		}

		if (!READ_ONCE(orion->connected) ||
		    !READ_ONCE(allow_hinge_charging) ||
		    !READ_ONCE(allow_hinge_hv) || orion->hv_failed ||
		    !orion->input_fet_closed || !orion->smc_published ||
		    orion->hv_active || !orion->hv_armed || orion->chhv_armed ||
		    orion->hv_exiting) {
			orion->hv_armed = false;
			if (!orion->hv_active && !orion->chhv_armed)
				bellatrix_chi1_release_locked(orion,
							      "hv-phase1-cancel");
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}

		if (orion->chi1_override_ma > BELLATRIX_CHI1_STEPDOWN_MA) {
			dev_err(dev,
				"HV 9V Phase 1 refused: chi1_override_ma=%u > %u mA\n",
				orion->chi1_override_ma,
				BELLATRIX_CHI1_STEPDOWN_MA);
			orion->hv_armed = false;
			ret = -EBUSY;
			goto out_unlock;
		}

		/* (b) Write CHHV={1, 9000} before PD Request PDO[2] (sets chhv_armed) */
		ret = bellatrix_smc_write_chhv_locked(orion, true,
						      BELLATRIX_VBUS_9V_NOMINAL_MV);
		if (!ret) {
			r_chis = bellatrix_smc_read_cached_u32(orion,
							       orion->has_chis,
							       SMC_KEY(CHIS),
							       &chis);
			r_ch0r = bellatrix_smc_read_cached_u32(orion,
							       orion->has_ch0r,
							       SMC_KEY(CH0R),
							       &ch0r);
			if (r_chis || chis != 1 || r_ch0r || ch0r != 0)
				ret = -EIO;
		}
		if (ret) {
			int r_rev = 0;

			dev_err(dev,
				"HV 9V Phase 1 CHHV={1,9000} failed (%d, CHIS=%u CH0R=0x%x); reverting CHHV={0,5000} at 5V & latching hv_failed\n",
				ret, chis, ch0r);
			if (orion->chhv_armed) {
				r_rev = bellatrix_smc_write_chhv_locked(
					orion, false,
					BELLATRIX_VBUS_5V_NOMINAL_MV);
				if (r_rev)
					dev_err(dev,
						"HV 9V Phase 1 CHHV={0,5000} revert failed (%d); keeping chhv_armed=1 fail-closed\n",
						r_rev);
			}
			bellatrix_chi1_release_locked(orion, "hv-phase1-fail");
			orion->hv_armed = false;
			orion->hv_failed = true;
			goto out_unlock;
		}

		orion->hv_precond_warned = false;
		orion->chi1_override_ma = 0;
		dev_info(dev,
			 "HV 9V Phase 1 armed (CHI1=480 CHA1=%u CHHV={1,9000} CHIS=1 CH0R=0 VQ0u=%u mV B0AT=%d.%dC); ready for PD Request PDO[2]\n",
			 cha1, vq0u_mv, btemp / 10, abs(btemp % 10));
		bellatrix_log_hv_telemetry_locked(orion, "hv-phase1-armed");
		ret = 0;
		goto out_unlock;
	}

	/*
	 * 9V HV Phase 2 confirm (after PDO[2] Accept + PS_RDY):
	 * Poll up to 300 ms for VQ0u in 7500..9600 mV, ADC1 >= 5800 mV,
	 * CHIS == 1, CH0R == 0, B0AT <= 42.0 C (releasing locks across sleep).
	 */
	if (!is_phase1 && is_hv9v) {
		u32 chis = 0, ch0r = 0, vq0u_mv = 0;
		int btemp = 0, r_chis = -ENODEV, r_ch0r = -ENODEV;
		int r_vq0 = -ENODEV, r_bt = -ENODEV, r_adc = -ENODEV;
		int r_fault = 0;
		unsigned int elapsed_ms = 0;
		bool settled = false, hard_fault = false;

		if (!orion->hv_armed || !orion->input_fet_closed ||
		    !bellatrix_hv_keys_ready(orion) ||
		    !READ_ONCE(allow_hinge_hv) || orion->hv_failed ||
		    orion->hv_exiting ||
		    orion->chi1_override_ma > BELLATRIX_CHI1_STEPDOWN_MA) {
			if (orion->chi1_override_ma > BELLATRIX_CHI1_STEPDOWN_MA) {
				dev_err(dev,
					"HV 9V Phase 2 refused: chi1_override_ma=%u > %u mA\n",
					orion->chi1_override_ma,
					BELLATRIX_CHI1_STEPDOWN_MA);
				orion->hv_failed = true;
				bellatrix_disconnect_input_power_locked(orion,
									false,
									true);
			}
			ret = -EINVAL;
			goto out_unlock;
		}

		req_ma = min_t(u32,
			       req_ma ? req_ma : BELLATRIX_MAX_INPUT_MA,
			       BELLATRIX_MAX_INPUT_MA);

		for (;;) {
			r_fault = bellatrix_check_faults(orion, &st0);
			bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
			bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
			r_adc = bellatrix_read_vbus_mv_locked(orion, &vbus_mv,
							      &raw);
			r_chis = bellatrix_smc_read_cached_u32(orion,
							       orion->has_chis,
							       SMC_KEY(CHIS),
							       &chis);
			r_ch0r = bellatrix_smc_read_cached_u32(orion,
							       orion->has_ch0r,
							       SMC_KEY(CH0R),
							       &ch0r);
			r_vq0 = bellatrix_smc_read_ioft_milli(orion,
							      SMC_KEY(VQ0u),
							      &vq0u_mv);
			r_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);

			if (r_fault || !bellatrix_is_connected(st0) ||
			    !bellatrix_is_consumer_vbus(st0, st2) ||
			    !(reg01 & BELLATRIX_CFG2_IN_PWR_CONNECT) ||
			    (r_ch0r == 0 && ch0r != 0) ||
			    (r_vq0 == 0 && vq0u_mv > BELLATRIX_VBUS_9V_MAX_MV) ||
			    (r_bt == 0 && btemp > BELLATRIX_BTEMP_MAX_DECI_C)) {
				hard_fault = true;
				break;
			}

			if (r_adc == 0 &&
			    vbus_mv >= BELLATRIX_VBUS_9V_ADC_MIN_MV &&
			    r_chis == 0 && chis == 1 &&
			    r_ch0r == 0 && ch0r == 0 &&
			    r_vq0 == 0 &&
			    vq0u_mv >= BELLATRIX_VBUS_9V_SETTLE_MIN_MV &&
			    vq0u_mv <= BELLATRIX_VBUS_9V_MAX_MV &&
			    r_bt == 0 && btemp <= BELLATRIX_BTEMP_MAX_DECI_C) {
				settled = true;
				break;
			}

			if (elapsed_ms >= BELLATRIX_VBUS_9V_SETTLE_MS)
				break;

			/* Blocker #2: release locks & IRQ mask across sleep */
			mutex_unlock(&orion->lock);
			if (!orion->suspended)
				bellatrix_irq_enable_op(orion);
			mutex_unlock(&orion->op_lock);

			msleep(BELLATRIX_VBUS_9V_SETTLE_POLL_MS);
			elapsed_ms += BELLATRIX_VBUS_9V_SETTLE_POLL_MS;

			mutex_lock(&orion->op_lock);
			bellatrix_irq_disable_op(orion);
			mutex_lock(&orion->lock);

			if (orion->suspended || orion->removing ||
			    !READ_ONCE(orion->connected) ||
			    !READ_ONCE(allow_hinge_charging) ||
			    !READ_ONCE(allow_hinge_hv) ||
			    !orion->hv_armed || !orion->input_fet_closed ||
			    orion->hv_failed || orion->hv_exiting) {
				hard_fault = true;
				break;
			}
		}

		if (orion->suspended || orion->removing) {
			bellatrix_clear_input_power_sw_state_locked(orion);
			ret = -ESHUTDOWN;
			goto out_unlock;
		}

		if (!settled ||
		    orion->chi1_override_ma > BELLATRIX_CHI1_STEPDOWN_MA) {
			dev_err(dev,
				"HV 9V Phase 2 settle failed after %u ms (hard=%u fault=%d ADC1=%d(%d) VQ0u=%u(%d) CHIS=%u(%d) CH0R=0x%x(%d) B0AT=%d.%dC(%d) chi1=%u); latching hv_failed\n",
				elapsed_ms, hard_fault, r_fault, vbus_mv, r_adc,
				vq0u_mv, r_vq0, chis, r_chis, ch0r, r_ch0r,
				btemp / 10, abs(btemp % 10), r_bt,
				orion->chi1_override_ma);
			bellatrix_log_hv_telemetry_locked(orion, "hv-phase2-fail");
			orion->hv_failed = true;
			if (hard_fault || r_chis != 0 || chis == 0 ||
			    orion->chi1_override_ma > BELLATRIX_CHI1_STEPDOWN_MA) {
				bellatrix_disconnect_input_power_locked(orion,
									false,
									true);
				ret = (r_vq0 == 0 &&
				       vq0u_mv > BELLATRIX_VBUS_9V_MAX_MV)
				      ? -ERANGE : -EIO;
			} else {
				ret = -ETIMEDOUT;
			}
			goto out_unlock;
		}

		orion->hv_active = true;
		orion->hv_armed = false;
		orion->contract_mv = BELLATRIX_VBUS_9V_NOMINAL_MV;

		ret = bellatrix_smc_phase2_d2_locked(orion, req_ma,
						     BELLATRIX_VBUS_9V_NOMINAL_MV,
						     &d2ap_ret);
		if (ret) {
			dev_err(dev,
				"HV 9V SMC Phase 2 failed (%d, D2AP=%d); disconnecting safely\n",
				ret, d2ap_ret);
			orion->hv_failed = true;
			bellatrix_disconnect_input_power_locked(orion, true,
								true);
			goto out_unlock;
		}

		orion->smc_published = true;
		orion->smc_published_ma = req_ma;
		cancel_delayed_work(&orion->post_vbus_work);
		if (!orion->suspended)
			mod_delayed_work(system_wq, &orion->chi1_guard_work,
					 msecs_to_jiffies(BELLATRIX_CHI1_GUARD_INTERVAL_MS));

		dev_info(dev,
			 "hinge 9V HV input power active (Phase 2: VQ0u=%u mV ADC1=%d mV raw=%u max_ma=%u B0AT=%d.%dC D2VR=9000 D2FC=0x%08x D2NO=1)\n",
			 vq0u_mv, vbus_mv, raw, req_ma,
			 btemp / 10, abs(btemp % 10),
			 BELLATRIX_SMC_D2FC_USB_PD);
		bellatrix_log_hv_telemetry_locked(orion, "hv-phase2-active");
		ret = 0;
		goto out_unlock;
	}

	/*
	 * Stage A / Phase 1: check 5V fence -> write SMC D2SC + D2FC=0xe0024005
	 * + D2NO=1 -> wait up to 500 ms for 0x710a02xx (orion->lock released) ->
	 * close CONFIG2[0] (ST1[3]=1) -> return for PD Request.
	 */
	if (is_phase1) {
		u32 pdo_ma = min_t(u32,
				   req_ma ? req_ma : BELLATRIX_MAX_INPUT_MA,
				   BELLATRIX_MAX_INPUT_MA);
		bool use_2pdo = READ_ONCE(probe_2pdo_d2sc) &&
				!orion->input_fet_closed;
		bool use_d2db = READ_ONCE(probe_d2db_pulse) &&
				!READ_ONCE(probe_post_vbus_d2sc);
		ktime_t phase1_start;
		unsigned long wait_ret;
		s64 elapsed_ms;

		/*
		 * Opt-in RE12b H4 gap: if 0x71010201 arrived less than 50 ms
		 * ago, sleep the remaining ms before starting Phase 1.
		 */
		if (READ_ONCE(probe_post_chis_recommit)) {
			unsigned long vbus_j = READ_ONCE(orion->vbus_event_jiffies);
			unsigned long now_j = jiffies;
			unsigned long target_j = vbus_j +
				msecs_to_jiffies(BELLATRIX_SMC_VBUS_GAP_MS);
			unsigned int rem_ms = 0;

			if (vbus_j && time_after_eq(now_j, vbus_j) &&
			    time_before(now_j, target_j))
				rem_ms = min_t(unsigned int,
					       jiffies_to_msecs(target_j - now_j),
					       BELLATRIX_SMC_VBUS_GAP_MS);
			if (rem_ms > 0) {
				dev_info(dev,
					 "SMC Dock 2 post-0x71010201 gap wait: sleeping %u ms before Phase 1\n",
					 rem_ms);
				mutex_unlock(&orion->lock);
				if (!orion->suspended)
					bellatrix_irq_enable_op(orion);
				mutex_unlock(&orion->op_lock);
				msleep(rem_ms);
				mutex_lock(&orion->op_lock);
				bellatrix_irq_disable_op(orion);
				mutex_lock(&orion->lock);

				if (orion->suspended || orion->removing ||
				    !READ_ONCE(orion->connected) ||
				    !READ_ONCE(allow_hinge_charging)) {
					dev_warn(dev,
						 "SMC Dock 2 Phase 1 gap wait cancelled (susp=%u rem=%u conn=%u allow=%u)\n",
						 orion->suspended,
						 orion->removing,
						 READ_ONCE(orion->connected),
						 READ_ONCE(allow_hinge_charging));
					if (orion->suspended || orion->removing) {
						bellatrix_clear_input_power_sw_state_locked(orion);
						ret = -ESHUTDOWN;
					} else {
						bellatrix_disconnect_input_power_locked(orion,
											false,
											false);
						ret = !READ_ONCE(allow_hinge_charging) ?
							-EPERM : -ENODEV;
					}
					goto out_unlock;
				}
			}
		}

		ret = bellatrix_check_input_vbus_fence_locked(orion, &vbus_mv,
							      &raw, &st0, &st1,
							      &st2, &reg01);
		if (ret) {
			if (orion->input_fet_closed || orion->smc_published ||
			    orion->smc_phase1_sent || orion->smc_stage0_sent)
				bellatrix_disconnect_input_power_locked(orion,
									false,
									false);
			goto out_unlock;
		}

		WRITE_ONCE(orion->smc_contract_received, false);
		WRITE_ONCE(orion->smc_contract_pdo_idx, 0xff);
		reinit_completion(&orion->smc_contract_done);
		phase1_start = ktime_get();

		ret = bellatrix_smc_phase1_d2_locked(orion, pdo_ma, use_2pdo,
						     use_d2db, &d2ap_ret);
		if (ret) {
			bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
			bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
			bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
			bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
			dev_err(dev,
				"SMC Dock 2 Phase 1 failed (%d, D2AP=1 err=%d); unwinding (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
				ret, d2ap_ret, vbus_mv, raw,
				st0, st1, st2, reg01);
			bellatrix_disconnect_input_power_locked(orion, true,
								false);
			goto out_unlock;
		}

		/*
		 * Writing D2SC + D2NO=1 transitions SMC into pending-contract
		 * state (including during Stage B renegotiation), so clear
		 * smc_published until Phase 2 runs on PS_RDY.
		 */
		orion->smc_phase1_sent = true;
		orion->smc_phase1_ma = pdo_ma;
		orion->smc_published = false;
		orion->smc_published_ma = 0;

		/*
		 * Release orion->lock (and re-enable Bellatrix IRQ) while
		 * waiting up to 500 ms for SMC 0x710a02xx contract selection.
		 * When probe_d2db_pulse=1 set D2DB=1 before Phase 1 D2NO=1,
		 * split the wait: 100 ms -> write D2DB=0 (NO D2NO) -> 400 ms.
		 */
		if (orion->d2db_asserted) {
			mutex_unlock(&orion->lock);
			if (!orion->suspended)
				bellatrix_irq_enable_op(orion);
			mutex_unlock(&orion->op_lock);

			wait_ret = wait_for_completion_timeout(
				&orion->smc_contract_done,
				msecs_to_jiffies(BELLATRIX_SMC_D2DB_PULSE_MS));

			mutex_lock(&orion->op_lock);
			bellatrix_irq_disable_op(orion);
			mutex_lock(&orion->lock);

			if (!wait_ret && !orion->suspended && !orion->removing &&
			    READ_ONCE(orion->connected) &&
			    READ_ONCE(allow_hinge_charging) &&
			    orion->smc_phase1_sent && orion->d2db_asserted) {
				int ret_d2db;

				ret_d2db = bellatrix_smc_write_opt_u8(orion,
								      SMC_KEY(D2DB),
								      0);
				if (!ret_d2db)
					orion->d2db_asserted = false;
				dev_info(dev,
					 "SMC Dock 2 D2DB 1->0 pulse (no D2NO, err=%d, elapsed=%lld ms)\n",
					 ret_d2db,
					 ktime_ms_delta(ktime_get(), phase1_start));

				mutex_unlock(&orion->lock);
				if (!orion->suspended)
					bellatrix_irq_enable_op(orion);
				mutex_unlock(&orion->op_lock);

				wait_ret = wait_for_completion_timeout(
					&orion->smc_contract_done,
					msecs_to_jiffies(BELLATRIX_SMC_CONTRACT_WAIT_MS -
							 BELLATRIX_SMC_D2DB_PULSE_MS));

				mutex_lock(&orion->op_lock);
				bellatrix_irq_disable_op(orion);
				mutex_lock(&orion->lock);
			}
		} else {
			mutex_unlock(&orion->lock);
			if (!orion->suspended)
				bellatrix_irq_enable_op(orion);
			mutex_unlock(&orion->op_lock);

			wait_ret = wait_for_completion_timeout(
				&orion->smc_contract_done,
				msecs_to_jiffies(BELLATRIX_SMC_CONTRACT_WAIT_MS));

			mutex_lock(&orion->op_lock);
			bellatrix_irq_disable_op(orion);
			mutex_lock(&orion->lock);
		}

		elapsed_ms = ktime_ms_delta(ktime_get(), phase1_start);
		if (orion->suspended || orion->removing ||
		    !READ_ONCE(orion->connected) ||
		    !READ_ONCE(allow_hinge_charging) || !orion->smc_phase1_sent) {
			dev_warn(dev,
				 "SMC Dock 2 Phase 1 contract wait cancelled after %lld ms (susp=%u rem=%u conn=%u allow=%u p1=%u)\n",
				 elapsed_ms, orion->suspended, orion->removing,
				 READ_ONCE(orion->connected),
				 READ_ONCE(allow_hinge_charging),
				 orion->smc_phase1_sent);
			if (orion->suspended || orion->removing) {
				bellatrix_clear_input_power_sw_state_locked(orion);
				ret = -ESHUTDOWN;
			} else {
				bellatrix_disconnect_input_power_locked(orion, false, false);
				ret = !READ_ONCE(allow_hinge_charging) ? -EPERM : -ENODEV;
			}
			goto out_unlock;
		}

		/* Clear D2DB=0 (no D2NO) if contract arrived before 100 ms */
		if (orion->d2db_asserted) {
			int ret_d2db = bellatrix_smc_write_opt_u8(orion,
								  SMC_KEY(D2DB),
								  0);
			if (!ret_d2db)
				orion->d2db_asserted = false;
			dev_info(dev,
				 "SMC Dock 2 D2DB 1->0 pulse post-contract (no D2NO, err=%d, elapsed=%lld ms)\n",
				 ret_d2db, elapsed_ms);
		}

		if (wait_ret && READ_ONCE(orion->smc_contract_received)) {
			u8 pdo_idx = READ_ONCE(orion->smc_contract_pdo_idx);

			dev_info(dev,
				 "SMC Dock 2 contract 0x710a02%02x arrived (pdo_idx=%u, elapsed=%lld ms)\n",
				 pdo_idx, pdo_idx, elapsed_ms);

			/*
			 * HARD 5V SAFETY FENCE (RE12a Rank #1 / RE12b H1):
			 * If 2-PDO diagnostic probe triggered a non-5V contract
			 * (e.g. 0x710a0201) while CONFIG2[0]=0, NEVER request
			 * 9V — immediately rewrite 5V-only D2SC + D2NO=1 and
			 * wait up to 500 ms for 0x710a0200 before closing FET.
			 */
			if (use_2pdo && pdo_idx != 0) {
				ktime_t rw_start;
				unsigned long rw_wait;
				s64 rw_elapsed;

				dev_warn(dev,
					 "2-PDO PROBE: SMC selected non-5V PDO idx=%u (0x710a02%02x) with CONFIG2[0]=0; enforcing 5V safety fence -> rewriting 5V-only D2SC + D2NO=1\n",
					 pdo_idx, pdo_idx);

				WRITE_ONCE(orion->smc_contract_received, false);
				WRITE_ONCE(orion->smc_contract_pdo_idx, 0xff);
				reinit_completion(&orion->smc_contract_done);
				rw_start = ktime_get();

				ret = bellatrix_smc_phase1_d2_locked(orion,
								     pdo_ma,
								     false,
								     false,
								     &d2ap_ret);
				if (ret) {
					dev_err(dev,
						"2-PDO PROBE: 5V-only D2SC rewrite failed (%d); unwinding SMC Dock 2\n",
						ret);
					bellatrix_disconnect_input_power_locked(orion, true, false);
					goto out_unlock;
				}

				mutex_unlock(&orion->lock);
				if (!orion->suspended)
					bellatrix_irq_enable_op(orion);
				mutex_unlock(&orion->op_lock);

				rw_wait = wait_for_completion_timeout(
					&orion->smc_contract_done,
					msecs_to_jiffies(BELLATRIX_SMC_CONTRACT_WAIT_MS));

				mutex_lock(&orion->op_lock);
				bellatrix_irq_disable_op(orion);
				mutex_lock(&orion->lock);

				rw_elapsed = ktime_ms_delta(ktime_get(), rw_start);
				if (orion->suspended || orion->removing ||
				    !READ_ONCE(orion->connected) ||
				    !READ_ONCE(allow_hinge_charging) ||
				    !orion->smc_phase1_sent) {
					dev_warn(dev,
						 "2-PDO PROBE: 5V-only D2SC wait cancelled after %lld ms (susp=%u rem=%u conn=%u allow=%u p1=%u)\n",
						 rw_elapsed, orion->suspended,
						 orion->removing,
						 READ_ONCE(orion->connected),
						 READ_ONCE(allow_hinge_charging),
						 orion->smc_phase1_sent);
					if (orion->suspended || orion->removing) {
						bellatrix_clear_input_power_sw_state_locked(orion);
						ret = -ESHUTDOWN;
					} else {
						bellatrix_disconnect_input_power_locked(orion,
											false,
											false);
						ret = !READ_ONCE(allow_hinge_charging) ?
							-EPERM : -ENODEV;
					}
					goto out_unlock;
				}

				if (rw_wait && READ_ONCE(orion->smc_contract_received)) {
					u8 new_idx = READ_ONCE(orion->smc_contract_pdo_idx);

					dev_info(dev,
						 "2-PDO PROBE: 5V-only contract 0x710a02%02x arrived (pdo_idx=%u, elapsed=%lld ms)\n",
						 new_idx, new_idx, rw_elapsed);
				} else {
					dev_info(dev,
						 "2-PDO PROBE: 5V-only contract 0x710a0200 timed out after %u ms (elapsed=%lld ms); closing CONFIG2[0]=1 under 5V fence\n",
						 BELLATRIX_SMC_CONTRACT_WAIT_MS,
						 rw_elapsed);
				}
			}
		} else {
			dev_info(dev,
				 "SMC Dock 2 contract 0x710a02xx timed out after %u ms (elapsed=%lld ms); closing CONFIG2[0]=1\n",
				 BELLATRIX_SMC_CONTRACT_WAIT_MS, elapsed_ms);
		}

		ret = bellatrix_connect_input_fet_locked(orion, &vbus_mv, &raw);
		if (ret) {
			dev_err(dev,
				"CONFIG2[0] input FET close failed after Phase 1 (%d); unwinding SMC Dock 2\n",
				ret);
			bellatrix_disconnect_input_power_locked(orion, true, false);
			goto out_unlock;
		}

		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);

		dev_info(dev,
			 "hinge 5V SMC Phase 1 + input FET ready (Stage A: pdo_ma=%u vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x D2AP=1(err=%d); awaiting PS_RDY)\n",
			 pdo_ma, vbus_mv, raw, st0, st1, st2, reg01, d2ap_ret);
		goto out_unlock;
	}

	/* Stage B / Phase 2: publishPowerSource on PS_RDY (D2SC strictly omitted) */
	req_ma = min_t(u32, req_ma, BELLATRIX_MAX_INPUT_MA);

	ret = bellatrix_connect_input_fet_locked(orion, &vbus_mv, &raw);
	if (ret) {
		if (orion->input_fet_closed || orion->smc_published ||
		    orion->smc_phase1_sent)
			bellatrix_disconnect_input_power_locked(orion, false,
								false);
		goto out_unlock;
	}

	if (orion->smc_published && orion->smc_published_ma == req_ma &&
	    orion->contract_mv == BELLATRIX_VBUS_5V_NOMINAL_MV &&
	    !orion->hv_active) {
		ret = 0;
		goto out_unlock;
	}

	/* Defensive fallback if Stage B was invoked without prior Stage A */
	if (!orion->smc_phase1_sent) {
		ret = bellatrix_smc_phase1_d2_locked(orion, req_ma, false,
						     false, &d2ap_ret);
		if (ret) {
			dev_err(dev,
				"SMC Dock 2 fallback Phase 1 failed (%d, D2AP=1 err=%d); reopening CONFIG2 IN_PWR\n",
				ret, d2ap_ret);
			bellatrix_disconnect_input_power_locked(orion, true,
								false);
			goto out_unlock;
		}
		orion->smc_phase1_sent = true;
		orion->smc_phase1_ma = req_ma;
	}

	ret = bellatrix_smc_phase2_d2_locked(orion, req_ma,
					     BELLATRIX_VBUS_5V_NOMINAL_MV,
					     &d2ap_ret);
	if (ret) {
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
		bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
		bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);
		dev_err(dev,
			"SMC Dock 2 Phase 2 failed (%d, D2AP=1 err=%d); reopening CONFIG2 IN_PWR (vbus_mv=%d raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x)\n",
			ret, d2ap_ret, vbus_mv, raw, st0, st1, st2, reg01);
		bellatrix_disconnect_input_power_locked(orion, true, false);
		goto out_unlock;
	}

	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1);
	bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2);
	bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01);

	orion->smc_published = true;
	orion->smc_published_ma = req_ma;
	orion->contract_mv = BELLATRIX_VBUS_5V_NOMINAL_MV;
	orion->role_swap_state = 0;
	orion->swap_dropped_hs = false;
	cancel_delayed_work(&orion->role_swap_timeout_work);
	log_post_phase2 = true;
	if (!orion->suspended) {
		mod_delayed_work(system_wq, &orion->smc_diag_work,
				 msecs_to_jiffies(BELLATRIX_SMC_DIAG_DELAY_MS));
		if (READ_ONCE(probe_post_chis_recommit))
			mod_delayed_work(system_wq, &orion->recommit_work,
					 msecs_to_jiffies(BELLATRIX_SMC_RECOMMIT_DELAY_MS));
		if (READ_ONCE(probe_post_vbus_d2sc))
			mod_delayed_work(system_wq, &orion->post_vbus_work,
					 msecs_to_jiffies(BELLATRIX_SMC_POST_VBUS_DELAY_MS));
		if (READ_ONCE(auto_chi1_5v_ma) &&
		    READ_ONCE(allow_hinge_charging) && !orion->hv_active)
			mod_delayed_work(system_wq, &orion->auto_chi1_work,
					 msecs_to_jiffies(BELLATRIX_AUTO_CHI1_DELAY_MS));
	}
	dev_info(dev,
		 "hinge 5V input power published (Stage B Phase 2: vbus_mv=%d raw=%u max_ma=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x CFG2=0x%02x D2AP=1(err=%d) D2FC=0x%08x D2NO=1)\n",
		 vbus_mv, raw, req_ma, st0, st1, st2, reg01,
		 d2ap_ret, BELLATRIX_SMC_D2FC_USB_PD);

out_unlock:
	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	if (log_post_phase2)
		bellatrix_smc_log_diag_snapshot(orion, "post-Phase2");
	mutex_unlock(&orion->op_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_orion_set_input_power);

/*
 * =========================================================================
 * I2C Driver Probe / Remove / Shutdown / PM
 * =========================================================================
 */

#ifdef CONFIG_DEBUG_FS
#if IS_ENABLED(CONFIG_MFD_MACSMC)
struct bellatrix_smc_diag_key {
	const char *name;
	smc_key key;
};

static const struct bellatrix_smc_diag_key bellatrix_smc_diag_keys[] = {
	/* Dock 2 */
	{ "D2CY", SMC_KEY(D2CY) }, { "D2ER", SMC_KEY(D2ER) },
	{ "D2PT", SMC_KEY(D2PT) }, { "D2DB", SMC_KEY(D2DB) },
	{ "D2PM", SMC_KEY(D2PM) }, { "D2PR", SMC_KEY(D2PR) },
	{ "D2PS", SMC_KEY(D2PS) }, { "D2PI", SMC_KEY(D2PI) },
	{ "D2AI", SMC_KEY(D2AI) }, { "D2AP", SMC_KEY(D2AP) },
	{ "D2PE", SMC_KEY(D2PE) }, { "D2PN", SMC_KEY(D2PN) },
	{ "D2NF", SMC_KEY(D2NF) }, { "D2ID", SMC_KEY(D2ID) },
	{ "D2IG", SMC_KEY(D2IG) }, { "D2VR", SMC_KEY(D2VR) },
	{ "D2AR", SMC_KEY(D2AR) }, { "D2IR", SMC_KEY(D2IR) },
	{ "D2FC", SMC_KEY(D2FC) }, { "D2NO", SMC_KEY(D2NO) },
	{ "D2OG", SMC_KEY(D2OG) }, { "D2UD", SMC_KEY(D2UD) },
	{ "D2SD", SMC_KEY(D2SD) }, { "D2Ep", SMC_KEY(D2Ep) },
	{ "D2Dp", SMC_KEY(D2Dp) }, { "D2CX", SMC_KEY(D2CX) },
	{ "D2CZ", SMC_KEY(D2CZ) }, { "D2Au", SMC_KEY(D2Au) },
	{ "D2BD", SMC_KEY(D2BD) }, { "D2DE", SMC_KEY(D2DE) },
	/* Charger / AC */
	{ "CHIS", SMC_KEY(CHIS) }, { "CHCE", SMC_KEY(CHCE) },
	{ "CHCC", SMC_KEY(CHCC) }, { "CHNC", SMC_KEY(CHNC) },
	{ "CH0R", SMC_KEY(CH0R) }, { "CH0C", SMC_KEY(CH0C) },
	{ "CH0I", SMC_KEY(CH0I) }, { "CHSC", SMC_KEY(CHSC) },
	{ "CHI0", SMC_KEY(CHI0) }, { "CHI1", SMC_KEY(CHI1) },
	{ "CHI2", SMC_KEY(CHI2) }, { "CHA1", SMC_KEY(CHA1) },
	{ "CHAS", SMC_KEY(CHAS) }, { "CHHV", SMC_KEY(CHHV) },
	{ "CHIM", SMC_KEY(CHIM) }, { "B0AT", SMC_KEY(B0AT) },
	{ "CHCR", SMC_KEY(CHCR) }, { "CH0V", SMC_KEY(CH0V) },
	{ "CHBI", SMC_KEY(CHBI) }, { "CHBV", SMC_KEY(CHBV) },
	{ "VBUS", SMC_KEY(VBUS) }, { "ACPW", SMC_KEY(ACPW) },
	{ "AC-N", _SMC_KEY("AC-N") }, { "AC-W", _SMC_KEY("AC-W") },
	{ "AC-I", _SMC_KEY("AC-I") },
	/* Dock 1 */
	{ "D1AP", SMC_KEY(D1AP) }, { "D1PE", SMC_KEY(D1PE) },
	{ "D1PN", SMC_KEY(D1PN) }, { "D1PS", SMC_KEY(D1PS) },
	{ "D1PI", SMC_KEY(D1PI) }, { "D1AI", SMC_KEY(D1AI) },
	{ "D1VR", SMC_KEY(D1VR) }, { "D1AR", SMC_KEY(D1AR) },
	{ "D1IR", SMC_KEY(D1IR) }, { "D1ID", SMC_KEY(D1ID) },
	{ "D1NO", SMC_KEY(D1NO) }, { "D1CY", SMC_KEY(D1CY) },
	{ "D1ER", SMC_KEY(D1ER) }, { "D1PT", SMC_KEY(D1PT) },
	{ "D1FS", SMC_KEY(D1FS) }, { "D1FV", SMC_KEY(D1FV) },
	{ "D1EC", SMC_KEY(D1EC) },
};

static bool bellatrix_smc_key_allowed(smc_key key)
{
	static const char * const prefixes[] = {
		"D1", "D2", "CH", "AC", "OR", "PD", "VB", "VP",
		"VQ", "IQ", "MB", "VD", "ID", "BC", "PB", "PM",
	};
	char name[4];
	size_t i;

	name[0] = (char)((key >> 24) & 0xff);
	name[1] = (char)((key >> 16) & 0xff);
	name[2] = (char)((key >> 8) & 0xff);
	name[3] = (char)(key & 0xff);

	for (i = 0; i < 4; i++) {
		if (name[i] < 0x20 || name[i] > 0x7e)
			return false;
	}

	/* Explicitly skip serial/UUID/PII keys within the allowlisted prefixes */
	if ((name[0] == 'D' &&
	     tolower((unsigned char)name[2]) == 'i' &&
	     tolower((unsigned char)name[3]) == 's') ||
	    (tolower((unsigned char)name[2]) == 's' &&
	     tolower((unsigned char)name[3]) == 'n') ||
	    (name[0] == 'A' && name[1] == 'C' &&
	     tolower((unsigned char)name[2]) == 'i' &&
	     tolower((unsigned char)name[3]) == 'd'))
		return false;

	for (i = 0; i < ARRAY_SIZE(prefixes); i++) {
		if (name[0] == prefixes[i][0] && name[1] == prefixes[i][1])
			return true;
	}

	return false;
}
#endif

static int bellatrix_smc_dock_diag_show(struct seq_file *s, void *unused)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct apple_orion *orion = s->private;
	size_t i;

	if (!orion || !orion->smc) {
		seq_puts(s, "smc: unavailable\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(bellatrix_smc_diag_keys); i++) {
		const struct bellatrix_smc_diag_key *k =
			&bellatrix_smc_diag_keys[i];
		struct apple_smc_key_info info;
		u8 buf[128];
		unsigned int j;
		int ret;

		ret = apple_smc_get_key_info(orion->smc, k->key, &info);
		if (ret < 0) {
			seq_printf(s, "%-4s: err=%d\n", k->name, ret);
			continue;
		}
		if (!(info.flags & APPLE_SMC_READABLE)) {
			seq_printf(s, "%-4s: err=%d (sz=%u fl=0x%02x)\n",
				   k->name, -EACCES, info.size, info.flags);
			continue;
		}
		if (info.size > sizeof(buf)) {
			seq_printf(s, "%-4s: err=%d (sz=%u fl=0x%02x)\n",
				   k->name, -E2BIG, info.size, info.flags);
			continue;
		}
		if (!info.size) {
			seq_printf(s, "%-4s: empty (sz=0 fl=0x%02x)\n",
				   k->name, info.flags);
			continue;
		}

		ret = apple_smc_read(orion->smc, k->key, buf, info.size);
		if (ret < 0) {
			seq_printf(s, "%-4s: err=%d (sz=%u fl=0x%02x)\n",
				   k->name, ret, info.size, info.flags);
			continue;
		}

		seq_printf(s, "%-4s: ", k->name);
		if (info.size == 1)
			seq_printf(s, "0x%02x (%u)", buf[0], buf[0]);
		else if (info.size == 2)
			seq_printf(s, "0x%04x (%u)",
				   get_unaligned_le16(buf),
				   get_unaligned_le16(buf));
		else if (info.size == 4)
			seq_printf(s, "0x%08x (%u)",
				   get_unaligned_le32(buf),
				   get_unaligned_le32(buf));
		else if (info.size == 8)
			seq_printf(s, "0x%016llx (%llu)",
				   (unsigned long long)get_unaligned_le64(buf),
				   (unsigned long long)get_unaligned_le64(buf));
		else
			seq_puts(s, "bytes");

		seq_printf(s, " [sz=%u fl=0x%02x hex=", info.size, info.flags);
		for (j = 0; j < info.size; j++)
			seq_printf(s, "%02x", buf[j]);
		seq_puts(s, "]\n");
	}
#else
	seq_puts(s, "smc: disabled\n");
#endif
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(bellatrix_smc_dock_diag);

static int bellatrix_smc_keys_dump_show(struct seq_file *s, void *unused)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct apple_orion *orion = s->private;
	__be32 raw_count = 0;
	u32 key_count, i;
	int ret;

	if (!orion || !orion->smc) {
		seq_puts(s, "smc: unavailable\n");
		return 0;
	}

	ret = apple_smc_read(orion->smc, _SMC_KEY("#KEY"), &raw_count,
			     sizeof(raw_count));
	if (ret < 0) {
		seq_printf(s, "#KEY: err=%d\n", ret);
		return 0;
	}
	if (ret != sizeof(raw_count)) {
		seq_printf(s, "#KEY: short_read=%d\n", ret);
		return 0;
	}

	key_count = min_t(u32, be32_to_cpu(raw_count), 4096U);

	for (i = 0; i < key_count; i++) {
		struct apple_smc_key_info info;
		smc_key key = 0;
		char name[5];
		u8 buf[128];
		size_t max_len;
		unsigned int j;

		ret = apple_smc_get_key_by_index(orion->smc, (int)i, &key);
		if (ret < 0)
			continue;
		if (!bellatrix_smc_key_allowed(key))
			continue;

		name[0] = (char)((key >> 24) & 0xff);
		name[1] = (char)((key >> 16) & 0xff);
		name[2] = (char)((key >> 8) & 0xff);
		name[3] = (char)(key & 0xff);
		name[4] = '\0';

		ret = apple_smc_get_key_info(orion->smc, key, &info);
		if (ret < 0) {
			seq_printf(s, "%s [info_err=%d]: <err>\n", name, ret);
			continue;
		}

		if (info.type_code == _SMC_KEY("ch8*") &&
		    key != SMC_KEY(D2DE) && key != SMC_KEY(D1DE)) {
			seq_printf(s, "%s [sz=%u fl=0x%02x type=ch8*]: <redacted>\n",
				   name, info.size, info.flags);
			continue;
		}

		max_len = (key == SMC_KEY(D2OG)) ? 128 : 32;
		if (!(info.flags & APPLE_SMC_READABLE)) {
			seq_printf(s, "%s [sz=%u fl=0x%02x]: <unreadable>\n",
				   name, info.size, info.flags);
			continue;
		}
		if (!info.size) {
			seq_printf(s, "%s [sz=0 fl=0x%02x]: <empty>\n",
				   name, info.flags);
			continue;
		}
		if (info.size > max_len) {
			seq_printf(s, "%s [sz=%u fl=0x%02x]: <oversize>\n",
				   name, info.size, info.flags);
			continue;
		}

		ret = apple_smc_read(orion->smc, key, buf, info.size);
		if (ret < 0) {
			seq_printf(s, "%s [sz=%u fl=0x%02x]: <err=%d>\n",
				   name, info.size, info.flags, ret);
			continue;
		}

		seq_printf(s, "%s [sz=%u fl=0x%02x]: ", name, info.size,
			   info.flags);
		for (j = 0; j < info.size; j++)
			seq_printf(s, "%02x", buf[j]);
		seq_putc(s, '\n');
	}
#else
	seq_puts(s, "smc: disabled\n");
#endif
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(bellatrix_smc_keys_dump);

static int bellatrix_chi1_limit_ma_show(struct seq_file *s, void *unused)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct apple_orion *orion = s->private;
	u32 override_ma, contract_mv;
	u32 chi1 = 0, cha1 = 0, vq0u_mv = 0, iq0_ma = 0, iq1_ma = 0;
	int btemp = 0;
	int ret_chi1, ret_cha1, ret_vq0, ret_iq0, ret_iq1, ret_bt;
	enum bellatrix_chi1_scale scale;
	bool suspended, hv_active, hv_failed;

	if (!orion || !orion->smc) {
		seq_puts(s, "smc: unavailable\n");
		return 0;
	}

	mutex_lock(&orion->op_lock);
	mutex_lock(&orion->lock);
	suspended = orion->suspended;
	override_ma = orion->chi1_override_ma;
	scale = orion->chi1_scale;
	contract_mv = orion->contract_mv;
	hv_active = orion->hv_active;
	hv_failed = orion->hv_failed;
	mutex_unlock(&orion->lock);

	if (suspended) {
		mutex_unlock(&orion->op_lock);
		seq_puts(s, "suspended\n");
		return 0;
	}

	ret_chi1 = bellatrix_smc_read_cached_u32(orion, orion->has_chi1,
						 SMC_KEY(CHI1), &chi1);
	ret_cha1 = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
						 SMC_KEY(CHA1), &cha1);
	ret_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0u_mv);
	ret_iq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ0u), &iq0_ma);
	ret_iq1 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(IQ1u), &iq1_ma);
	ret_bt = bellatrix_smc_read_btemp_deci_c(orion, &btemp);
	mutex_unlock(&orion->op_lock);

	seq_printf(s, "override_ma=%u ", override_ma);
	if (ret_chi1 == 0)
		seq_printf(s, "CHI1=0x%08x ", chi1);
	else
		seq_printf(s, "CHI1=err(%d) ", ret_chi1);
	if (ret_cha1 == 0)
		seq_printf(s, "CHA1=%u ", cha1);
	else
		seq_printf(s, "CHA1=err(%d) ", ret_cha1);
	if (ret_vq0 == 0)
		seq_printf(s, "VQ0u=%u ", vq0u_mv);
	else
		seq_printf(s, "VQ0u=err(%d) ", ret_vq0);
	if (ret_iq0 == 0)
		seq_printf(s, "IQ0u=%u ", iq0_ma);
	else
		seq_printf(s, "IQ0u=err(%d) ", ret_iq0);
	if (ret_iq1 == 0)
		seq_printf(s, "IQ1u=%u ", iq1_ma);
	else
		seq_printf(s, "IQ1u=err(%d) ", ret_iq1);
	if (ret_iq0 == 0 && ret_iq1 == 0)
		seq_printf(s, "total_in=%llu ",
			   (unsigned long long)((u64)iq0_ma + (u64)iq1_ma));
	else
		seq_puts(s, "total_in=err ");
	seq_printf(s, "mode=%s contract_mv=%u hv=%u hv_failed=%u ",
		   bellatrix_chi1_scale_str(scale), contract_mv,
		   hv_active, hv_failed);
	if (ret_bt == 0)
		seq_printf(s, "B0AT=%d.%dC\n", btemp / 10, abs(btemp % 10));
	else
		seq_printf(s, "B0AT=err(%d)\n", ret_bt);
#else
	seq_puts(s, "smc: disabled\n");
#endif
	return 0;
}

static ssize_t bellatrix_chi1_limit_ma_write(struct file *file,
					     const char __user *ubuf,
					     size_t count, loff_t *ppos)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct seq_file *sf = file->private_data;
	struct apple_orion *orion = sf ? sf->private : NULL;
	char buf[32], *s;
	u32 ma = 0;
	int ret;

	if (!orion || !orion->smc)
		return -ENODEV;

	if (!count || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	s = strim(buf);
	if (!*s)
		return -EINVAL;

	if (sysfs_streq(s, "off")) {
		ma = 0;
	} else {
		ret = kstrtou32(s, 10, &ma);
		if (ret)
			return ret;
	}

	if (ma == 0) {
		bool keep_guard = false;

		mutex_lock(&orion->op_lock);
		bellatrix_irq_disable_op(orion);
		mutex_lock(&orion->lock);
		if (orion->suspended || orion->removing) {
			ret = -ESHUTDOWN;
		} else if (orion->hv_preflight_busy ||
			   (orion->hv_armed && !orion->hv_active) ||
			   (orion->chhv_armed && !orion->hv_active) ||
			   orion->hv_exiting) {
			ret = -EBUSY;
			keep_guard = orion->chi1_restore_pending ||
				     orion->hv_active;
		} else {
			ret = bellatrix_chi1_restore_op_locked(orion,
							       "debugfs-off",
							       true);
			keep_guard = orion->chi1_restore_pending ||
				     orion->hv_active;
		}
		mutex_unlock(&orion->lock);
		if (!orion->suspended && !orion->removing)
			bellatrix_irq_enable_op(orion);
		mutex_unlock(&orion->op_lock);
		if (!keep_guard)
			cancel_delayed_work_sync(&orion->chi1_guard_work);
		return ret ? ret : (ssize_t)count;
	}

	if (ma < BELLATRIX_CHI1_MIN_MA || ma > BELLATRIX_CHI1_MAX_MA)
		return -EINVAL;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	ret = bellatrix_apply_chi1_limit_ma_locked(orion, ma,
						   BELLATRIX_CHI1_VBUS_MIN_MV,
						   "chi1-set");

	mutex_unlock(&orion->lock);
	if (!orion->suspended && !orion->removing)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
	return ret ? ret : (ssize_t)count;
#else
	return -ENODEV;
#endif
}
DEFINE_SHOW_STORE_ATTRIBUTE(bellatrix_chi1_limit_ma);

static int bellatrix_hv_preflight_5v_show(struct seq_file *s, void *unused)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct apple_orion *orion = s->private;
	bool ran, pass, hv_active, hv_armed, chhv_armed, hv_failed;
	u32 contract_mv;
	char status[256];

	if (!orion || !orion->smc) {
		seq_puts(s, "status=unavailable\n");
		return 0;
	}

	mutex_lock(&orion->lock);
	ran = orion->hv_preflight_ran;
	pass = orion->hv_preflight_pass;
	hv_active = orion->hv_active;
	hv_armed = orion->hv_armed;
	chhv_armed = orion->chhv_armed;
	hv_failed = orion->hv_failed;
	contract_mv = orion->contract_mv;
	strscpy(status, orion->hv_preflight_status, sizeof(status));
	mutex_unlock(&orion->lock);

	if (!ran)
		seq_printf(s,
			   "status=not_run allow_hv=%u hv_active=%u hv_armed=%u chhv_armed=%u hv_failed=%u contract_mv=%u\n",
			   READ_ONCE(allow_hinge_hv), hv_active, hv_armed,
			   chhv_armed, hv_failed, contract_mv);
	else
		seq_printf(s,
			   "%s (pass=%u allow_hv=%u hv_active=%u hv_armed=%u chhv_armed=%u hv_failed=%u contract_mv=%u)\n",
			   status, pass, READ_ONCE(allow_hinge_hv), hv_active,
			   hv_armed, chhv_armed, hv_failed, contract_mv);
#else
	seq_puts(s, "status=disabled\n");
#endif
	return 0;
}

static ssize_t bellatrix_hv_preflight_5v_write(struct file *file,
					       const char __user *ubuf,
					       size_t count, loff_t *ppos)
{
#if IS_ENABLED(CONFIG_MFD_MACSMC)
	struct seq_file *sf = file->private_data;
	struct apple_orion *orion = sf ? sf->private : NULL;
	struct device *dev;
	char buf[32], *s;
	u8 reg01 = 0;
	u32 cha1_step = 0, cha1_post = 0;
	u32 chis_base = 0, ch0r_base = 0, vq0_base = 0;
	u32 chis_hv = 0, ch0r_hv = 0, vq0_hv = 0;
	u32 chis_post = 0, ch0r_post = 0, vq0_post = 0;
	int r_step, r_rel, r_cha1_post;
	int r_chis, r_ch0r, r_vq0, r_on, r_off;
	bool preflight_owned = false;
	int ret = 0;

	if (!orion || !orion->smc)
		return -ENODEV;

	dev = &orion->client->dev;

	if (!count || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	s = strim(buf);
	if (!*s)
		return -EINVAL;

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->hv_preflight_busy) {
		ret = -EBUSY;
		goto out_unlock;
	}
	orion->hv_preflight_busy = true;
	preflight_owned = true;
	orion->hv_preflight_ran = true;
	orion->hv_preflight_pass = false;

	if (orion->suspended || orion->removing) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail err=-ESHUTDOWN reason=suspended_or_removing");
		ret = -ESHUTDOWN;
		goto out_unlock;
	}
	if (!READ_ONCE(allow_hinge_charging)) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail err=-EPERM reason=allow_hinge_charging_disabled");
		ret = -EPERM;
		goto out_unlock;
	}
	if (orion->hv_active || orion->hv_armed || orion->chhv_armed ||
	    orion->hv_exiting || orion->chi1_restore_pending ||
	    orion->contract_mv > BELLATRIX_VBUS_5V_NOMINAL_MV) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail err=-EBUSY reason=not_at_5v(hv=%u armed=%u chhv=%u exit=%u pending=%u contract=%u)",
			  orion->hv_active, orion->hv_armed, orion->chhv_armed,
			  orion->hv_exiting, orion->chi1_restore_pending,
			  orion->contract_mv);
		ret = -EBUSY;
		goto out_unlock;
	}
	if (!READ_ONCE(orion->connected) || !orion->input_fet_closed ||
	    !orion->smc_published ||
	    bellatrix_read_reg(orion, BELLATRIX_REG_CONFIG2, &reg01) != 0 ||
	    !(reg01 & BELLATRIX_CFG2_IN_PWR_CONNECT)) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail err=-EAGAIN reason=5v_fet_not_active(conn=%u fet=%u pub=%u cfg2=0x%02x)",
			  READ_ONCE(orion->connected), orion->input_fet_closed,
			  orion->smc_published, reg01);
		ret = -EAGAIN;
		goto out_unlock;
	}
	if (!bellatrix_hv_keys_ready(orion)) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail err=-ENOENT reason=missing_smc_keys(chhv=%u chi1=%u cha1=%u vq0u=%u iq0u=%u iq1u=%u chis=%u ch0r=%u d2ap=%u b0at=%u)",
			  orion->has_chhv, orion->has_chi1, orion->has_cha1,
			  orion->has_vq0u, orion->has_iq0u, orion->has_iq1u,
			  orion->has_chis, orion->has_ch0r, orion->has_d2ap,
			  orion->has_btemp);
		ret = -ENOENT;
		goto out_unlock;
	}

	/*
	 * Step 0a (CHI1 step-down proof at 5V):
	 * CHI1=480 -> poll CHA1<=480 -> CHI1=0xffffffff -> wait 200 ms -> CHA1<=480
	 */
	r_step = bellatrix_chi1_stepdown_op_locked(orion, "preflight-0a",
						   &cha1_step);
	if (r_step) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=%d reason=chi1_stepdown_failed(cha1=%u)",
			  r_step, cha1_step);
		ret = r_step;
		goto out_unlock;
	}
	if (orion->removing || orion->suspended) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=-ESHUTDOWN reason=suspended_or_removing");
		ret = -ESHUTDOWN;
		goto out_unlock;
	}
	if (!orion->input_fet_closed || orion->hv_active || orion->hv_armed ||
	    orion->chhv_armed || orion->hv_exiting ||
	    orion->contract_mv > BELLATRIX_VBUS_5V_NOMINAL_MV ||
	    !orion->smc_published) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=-EBUSY reason=not_at_5v_after_stepdown(fet=%u pub=%u hv=%u armed=%u chhv=%u exit=%u contract=%u)",
			  orion->input_fet_closed, orion->smc_published,
			  orion->hv_active, orion->hv_armed, orion->chhv_armed,
			  orion->hv_exiting, orion->contract_mv);
		ret = -EBUSY;
		goto out_unlock;
	}
	if (!READ_ONCE(orion->connected) || !READ_ONCE(allow_hinge_charging)) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=-ECANCELED reason=interrupted_during_stepdown");
		ret = -ECANCELED;
		goto out_unlock;
	}
	r_rel = bellatrix_chi1_release_locked(orion, "preflight-0a");
	if (r_rel) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=%d reason=chi1_release_failed(cha1=%u)",
			  r_rel, cha1_step);
		ret = r_rel;
		goto out_unlock;
	}

	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);

	msleep(BELLATRIX_HV_PREFLIGHT_WAIT_MS);

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->removing || orion->suspended) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=-ESHUTDOWN reason=suspended_or_removing");
		ret = -ESHUTDOWN;
		goto out_unlock;
	}
	if (!orion->input_fet_closed || orion->hv_active || orion->hv_armed ||
	    orion->chhv_armed || orion->hv_exiting ||
	    orion->contract_mv > BELLATRIX_VBUS_5V_NOMINAL_MV ||
	    !orion->smc_published) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=-EBUSY reason=not_at_5v_after_wait(fet=%u pub=%u hv=%u armed=%u chhv=%u exit=%u contract=%u)",
			  orion->input_fet_closed, orion->smc_published,
			  orion->hv_active, orion->hv_armed, orion->chhv_armed,
			  orion->hv_exiting, orion->contract_mv);
		ret = -EBUSY;
		goto out_unlock;
	}
	if (!READ_ONCE(orion->connected) || !READ_ONCE(allow_hinge_charging)) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=-ECANCELED reason=interrupted_during_wait");
		ret = -ECANCELED;
		goto out_unlock;
	}

	r_cha1_post = bellatrix_smc_read_cached_u32(orion, orion->has_cha1,
						    SMC_KEY(CHA1), &cha1_post);
	if (r_cha1_post || cha1_post > BELLATRIX_CHI1_STEPDOWN_MA) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0a err=%d reason=cha1_post_release_high(cha1=%u)",
			  r_cha1_post ? r_cha1_post : -EIO, cha1_post);
		ret = r_cha1_post ? r_cha1_post : -EIO;
		goto out_unlock;
	}

	/*
	 * Step 0b (CHHV 5V round-trip proof):
	 * Verify baseline CHIS==1, CH0R==0, VQ0u in 4500..5600 mV;
	 * write CHHV={1, 9000} (latches chhv_armed=true immediately!) -> wait
	 * 200 ms (locks released) -> verify CHIS/CH0R/VQ0u -> write
	 * CHHV={0, 5000} (clears chhv_armed ONLY on ret==0).
	 */
	r_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
					       SMC_KEY(CHIS), &chis_base);
	r_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
					       SMC_KEY(CH0R), &ch0r_base);
	r_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0_base);
	if (r_chis || chis_base != 1 || r_ch0r || ch0r_base != 0 ||
	    r_vq0 || vq0_base < BELLATRIX_CHI1_VBUS_MIN_MV ||
	    vq0_base > BELLATRIX_CHI1_VBUS_MAX_MV) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_base err=-EAGAIN chis=%u(%d) ch0r=0x%x(%d) vq0u=%u(%d)",
			  chis_base, r_chis, ch0r_base, r_ch0r, vq0_base, r_vq0);
		ret = -EAGAIN;
		goto out_unlock;
	}

	r_on = bellatrix_smc_write_chhv_locked(orion, true,
					       BELLATRIX_VBUS_9V_NOMINAL_MV);
	if (r_on) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_on err=%d chhv_on=%d base_vq0u=%u",
			  r_on, r_on, vq0_base);
		ret = r_on;
		goto out_unlock;
	}

	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);

	msleep(BELLATRIX_HV_PREFLIGHT_WAIT_MS);

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);

	if (orion->removing || orion->suspended) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_hv err=-ESHUTDOWN reason=suspended_or_removing chhv_armed=%u",
			  orion->chhv_armed);
		ret = -ESHUTDOWN;
		goto out_unlock;
	}
	if (!orion->input_fet_closed || orion->hv_active || orion->hv_armed ||
	    orion->hv_exiting ||
	    orion->contract_mv > BELLATRIX_VBUS_5V_NOMINAL_MV) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_hv err=-EBUSY reason=unsafe_state_after_wait(fet=%u hv=%u armed=%u exit=%u contract=%u chhv_armed=%u)",
			  orion->input_fet_closed, orion->hv_active,
			  orion->hv_armed, orion->hv_exiting,
			  orion->contract_mv, orion->chhv_armed);
		ret = -EBUSY;
		goto out_unlock;
	}

	r_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
					       SMC_KEY(CHIS), &chis_hv);
	r_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
					       SMC_KEY(CH0R), &ch0r_hv);
	r_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0_hv);

	/*
	 * Always revert CHHV={0, 5000} (safety-fenced on VQ0u <= 5600 mV).
	 * If revert fails (-EPERM/-EIO), orion->chhv_armed REMAINS true so
	 * host boost stays blocked and disconnect/rmmod retries CHHV={0,5000}.
	 */
	r_off = orion->chhv_armed
		? bellatrix_smc_write_chhv_locked(orion, false,
						  BELLATRIX_VBUS_5V_NOMINAL_MV)
		: 0;
	if (r_off) {
		orion->hv_failed = true;
		if (r_off == -EPERM)
			bellatrix_disconnect_input_power_locked(orion, false,
								true);
	}

	if (!READ_ONCE(orion->connected) || !READ_ONCE(allow_hinge_charging)) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_hv err=-ECANCELED reason=interrupted chhv_off=%d chhv_armed=%u",
			  r_off, orion->chhv_armed);
		ret = -ECANCELED;
		goto out_unlock;
	}

	if (r_chis || chis_hv != 1 || r_ch0r || ch0r_hv != 0 ||
	    r_vq0 || vq0_hv < BELLATRIX_CHI1_VBUS_MIN_MV ||
	    vq0_hv > BELLATRIX_CHI1_VBUS_MAX_MV) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_hv err=-EIO chis=%u(%d) ch0r=0x%x(%d) vq0u=%u(%d) chhv_off=%d",
			  chis_hv, r_chis, ch0r_hv, r_ch0r, vq0_hv, r_vq0, r_off);
		ret = -EIO;
		goto out_unlock;
	}
	if (r_off) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_off err=%d chhv_off=%d hv_vq0u=%u",
			  r_off, r_off, vq0_hv);
		ret = r_off;
		goto out_unlock;
	}

	r_chis = bellatrix_smc_read_cached_u32(orion, orion->has_chis,
					       SMC_KEY(CHIS), &chis_post);
	r_ch0r = bellatrix_smc_read_cached_u32(orion, orion->has_ch0r,
					       SMC_KEY(CH0R), &ch0r_post);
	r_vq0 = bellatrix_smc_read_ioft_milli(orion, SMC_KEY(VQ0u), &vq0_post);
	if (r_chis || chis_post != 1 || r_ch0r || ch0r_post != 0 ||
	    r_vq0 || vq0_post < BELLATRIX_CHI1_VBUS_MIN_MV ||
	    vq0_post > BELLATRIX_CHI1_VBUS_MAX_MV) {
		scnprintf(orion->hv_preflight_status,
			  sizeof(orion->hv_preflight_status),
			  "status=fail step=0b_post err=-EIO chis=%u(%d) ch0r=0x%x(%d) vq0u=%u(%d)",
			  chis_post, r_chis, ch0r_post, r_ch0r, vq0_post, r_vq0);
		ret = -EIO;
		goto out_unlock;
	}

	orion->hv_preflight_pass = true;
	scnprintf(orion->hv_preflight_status,
		  sizeof(orion->hv_preflight_status),
		  "status=pass step0a=pass(cha1_step=%u,cha1_post=%u) step0b=pass(base_vq0u=%u,hv_vq0u=%u,post_vq0u=%u,chis=%u,ch0r=0x%x,chhv_on=%d,chhv_off=%d)",
		  cha1_step, cha1_post, vq0_base, vq0_hv, vq0_post,
		  chis_post, ch0r_post, r_on, r_off);
	dev_info(dev, "Gate 0 hv_preflight_5v PASSED: %s\n",
		 orion->hv_preflight_status);
	bellatrix_log_hv_telemetry_locked(orion, "hv-preflight-5v");

out_unlock:
	if (preflight_owned)
		orion->hv_preflight_busy = false;
	if (ret && preflight_owned)
		dev_warn(dev, "Gate 0 hv_preflight_5v FAILED (%d): %s\n",
			 ret, orion->hv_preflight_status);
	mutex_unlock(&orion->lock);
	if (!orion->suspended)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);
	return ret ? ret : (ssize_t)count;
#else
	return -ENODEV;
#endif
}
DEFINE_SHOW_STORE_ATTRIBUTE(bellatrix_hv_preflight_5v);

static void bellatrix_debugfs_remove(void *data)
{
	struct apple_orion *orion = data;

	debugfs_remove(orion->debugfs_dir);
	orion->debugfs_dir = NULL;
}

static void bellatrix_debugfs_init(struct apple_orion *orion)
{
	struct device *dev = &orion->client->dev;
	int ret;

	orion->debugfs_dir = debugfs_create_dir("apple-orion-bellatrix", NULL);
	if (IS_ERR_OR_NULL(orion->debugfs_dir)) {
		orion->debugfs_dir = NULL;
		return;
	}

	ret = devm_add_action_or_reset(dev, bellatrix_debugfs_remove, orion);
	if (ret)
		return;

	debugfs_create_file("smc_dock_diag", 0400, orion->debugfs_dir, orion,
			    &bellatrix_smc_dock_diag_fops);
	debugfs_create_file("smc_keys_dump", 0400, orion->debugfs_dir, orion,
			    &bellatrix_smc_keys_dump_fops);
	debugfs_create_file("chi1_limit_ma", 0600, orion->debugfs_dir, orion,
			    &bellatrix_chi1_limit_ma_fops);
	debugfs_create_file("hv_preflight_5v", 0600, orion->debugfs_dir, orion,
			    &bellatrix_hv_preflight_5v_fops);
}
#else
static void bellatrix_debugfs_remove(void *data)
{
}

static void bellatrix_debugfs_init(struct apple_orion *orion)
{
}
#endif

#if IS_ENABLED(CONFIG_MFD_MACSMC)
static int bellatrix_smc_event(struct notifier_block *nb,
			       unsigned long action, void *data)
{
	struct apple_orion *orion = container_of(nb, struct apple_orion,
						 smc_nb);
	struct device *dev = &orion->client->dev;
	u32 event = (u32)action;

	if ((event & 0xff000000U) != 0x71000000U)
		return NOTIFY_DONE;

	if ((event & 0xffffff00U) == 0x710a0200U) {
		u8 pdo_idx = event & 0xffU;

		WRITE_ONCE(orion->smc_contract_pdo_idx, pdo_idx);
		WRITE_ONCE(orion->smc_contract_received, true);
		dev_info(dev, "SMC event 0x%08x (Dock 2 contract PDO idx=%u)\n",
			 event, pdo_idx);
		complete_all(&orion->smc_contract_done);
	} else if ((event & 0xffffff00U) == 0x71010200U) {
		if (event == 0x71010201U)
			WRITE_ONCE(orion->vbus_event_jiffies,
				   jiffies ? jiffies : 1);
		else if (event == 0x71010200U)
			WRITE_ONCE(orion->vbus_event_jiffies, 0);
		dev_info(dev, "SMC event 0x%08x (Dock 2 ext power state=%u)\n",
			 event, event & 0xffU);
	} else {
		dev_info(dev, "SMC event 0x%08x\n", event);
	}

	return NOTIFY_OK;
}

static void bellatrix_unregister_smc_notifier(void *data)
{
	struct apple_orion *orion = data;

	if (orion->smc && orion->smc_nb_registered) {
		blocking_notifier_chain_unregister(&orion->smc->event_handlers,
						   &orion->smc_nb);
		orion->smc_nb_registered = false;
	}
}

static void bellatrix_put_smc_dev(void *data)
{
	put_device(data);
}

static bool bellatrix_smc_cache_has(const struct apple_orion *orion,
				    smc_key key, u8 size, u8 req_flags,
				    u32 req_type)
{
	const struct bellatrix_smc_cached_key *e =
		bellatrix_smc_cache_find(orion, key);

	if (!e || !e->exists)
		return false;
	if (size && e->size != size)
		return false;
	if ((e->flags & req_flags) != req_flags)
		return false;
	if (req_type && e->type_code != req_type)
		return false;
	return true;
}

static void bellatrix_smc_populate_cache(struct apple_orion *orion)
{
	size_t i;

	orion->smc_key_cache_count = ARRAY_SIZE(bellatrix_cached_smc_keys);
	for (i = 0; i < orion->smc_key_cache_count; i++) {
		struct bellatrix_smc_cached_key *e = &orion->smc_key_cache[i];
		struct apple_smc_key_info info;

		memset(e, 0, sizeof(*e));
		e->key = bellatrix_cached_smc_keys[i];
		if (apple_smc_get_key_info(orion->smc, e->key, &info) == 0) {
			e->exists = true;
			e->size = info.size;
			e->flags = info.flags;
			e->type_code = info.type_code;
		}
	}
}

static int bellatrix_acquire_smc(struct apple_orion *orion)
{
	struct device *dev = &orion->client->dev;
	struct device_node *np;
	struct platform_device *smc_pdev;
	struct apple_smc *smc;
	int ret;

	np = of_parse_phandle(dev->of_node, "apple,smc", 0);
	if (!np)
		return 0;

	smc_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!smc_pdev)
		return -EPROBE_DEFER;

	smc = platform_get_drvdata(smc_pdev);
	if (!smc) {
		put_device(&smc_pdev->dev);
		return -EPROBE_DEFER;
	}

	ret = devm_add_action_or_reset(dev, bellatrix_put_smc_dev,
				       &smc_pdev->dev);
	if (ret)
		return ret;

	if (!device_link_add(dev, &smc_pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -ENODEV;

	orion->smc = smc;
	bellatrix_smc_populate_cache(orion);
	orion->has_d2ap = bellatrix_smc_cache_has(orion, SMC_KEY(D2AP),
						  0, 0, 0);
	orion->has_d2ps = bellatrix_smc_cache_has(orion, SMC_KEY(D2PS),
						  sizeof(u8),
						  APPLE_SMC_READABLE, 0);
	orion->has_d2os = bellatrix_smc_cache_has(orion, SMC_KEY(D2os),
						  0, 0, 0);
	orion->has_d1sm = bellatrix_smc_cache_has(orion, SMC_KEY(D1SM),
						  0, 0, 0);
	orion->has_chis = bellatrix_smc_cache_has(orion, SMC_KEY(CHIS),
						  sizeof(u32),
						  APPLE_SMC_READABLE, 0);
	orion->has_ch0r = bellatrix_smc_cache_has(orion, SMC_KEY(CH0R),
						  sizeof(u32),
						  APPLE_SMC_READABLE, 0);
	orion->has_chhv = bellatrix_smc_cache_has(orion, SMC_KEY(CHHV),
						  sizeof(struct bellatrix_chhv),
						  APPLE_SMC_WRITABLE, 0);
	orion->has_chi1 = bellatrix_smc_cache_has(orion, SMC_KEY(CHI1),
						  sizeof(u32),
						  APPLE_SMC_READABLE |
						  APPLE_SMC_WRITABLE, 0);
	orion->has_cha1 = bellatrix_smc_cache_has(orion, SMC_KEY(CHA1),
						  sizeof(u32),
						  APPLE_SMC_READABLE, 0);
	orion->has_vq0u = bellatrix_smc_cache_has(orion, SMC_KEY(VQ0u),
						  sizeof(__le64),
						  APPLE_SMC_READABLE,
						  _SMC_KEY("ioft"));
	orion->has_iq0u = bellatrix_smc_cache_has(orion, SMC_KEY(IQ0u),
						  sizeof(__le64),
						  APPLE_SMC_READABLE,
						  _SMC_KEY("ioft"));
	orion->has_iq1u = bellatrix_smc_cache_has(orion, SMC_KEY(IQ1u),
						  sizeof(__le64),
						  APPLE_SMC_READABLE,
						  _SMC_KEY("ioft"));
	orion->has_btemp = bellatrix_smc_cache_has(orion, SMC_KEY(B0AT),
						   sizeof(u16),
						   APPLE_SMC_READABLE, 0);
	orion->has_chce = bellatrix_smc_cache_has(orion, SMC_KEY(CHCE),
						  sizeof(u8),
						  APPLE_SMC_READABLE, 0);
	orion->has_chcr = bellatrix_smc_cache_has(orion, SMC_KEY(CHCR),
						  sizeof(u8),
						  APPLE_SMC_READABLE, 0);
	orion->has_chcc = bellatrix_smc_cache_has(orion, SMC_KEY(CHCC),
						  sizeof(u8),
						  APPLE_SMC_READABLE, 0);
	orion->has_acpw = bellatrix_smc_cache_has(orion, SMC_KEY(ACPW),
						  sizeof(u32),
						  APPLE_SMC_READABLE, 0);

	orion->smc_nb.notifier_call = bellatrix_smc_event;
	ret = blocking_notifier_chain_register(&smc->event_handlers,
					       &orion->smc_nb);
	if (ret)
		return ret;
	orion->smc_nb_registered = true;

	ret = devm_add_action_or_reset(dev, bellatrix_unregister_smc_notifier,
				       orion);
	if (ret)
		return ret;

	dev_dbg(dev,
		"linked Apple SMC (D2AP=%u CHIS=%u CH0R=%u CHHV=%u CHI1=%u CHA1=%u VQ0u=%u IQ0u=%u IQ1u=%u B0AT=%u)\n",
		orion->has_d2ap, orion->has_chis, orion->has_ch0r,
		orion->has_chhv, orion->has_chi1, orion->has_cha1,
		orion->has_vq0u, orion->has_iq0u, orion->has_iq1u,
		orion->has_btemp);
	return 0;
}
#else
static void bellatrix_unregister_smc_notifier(void *data)
{
}

static int bellatrix_acquire_smc(struct apple_orion *orion)
{
	return 0;
}
#endif

static int apple_orion_bellatrix_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct apple_orion *orion;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "plain I2C transfers unsupported\n");

	orion = devm_kzalloc(dev, sizeof(*orion), GFP_KERNEL);
	if (!orion)
		return -ENOMEM;

	orion->client = client;
	orion->irq = client->irq;
	BLOCKING_INIT_NOTIFIER_HEAD(&orion->notifier);
	init_completion(&orion->smc_contract_done);
	INIT_DELAYED_WORK(&orion->dnc_clear_work, bellatrix_dnc_clear_work_fn);
	INIT_DELAYED_WORK(&orion->recheck_work, bellatrix_recheck_work_fn);
	INIT_DELAYED_WORK(&orion->role_swap_timeout_work,
			  bellatrix_role_swap_timeout_work_fn);
	INIT_DELAYED_WORK(&orion->smc_diag_work, bellatrix_smc_diag_work_fn);
	INIT_DELAYED_WORK(&orion->recommit_work, bellatrix_recommit_work_fn);
	INIT_DELAYED_WORK(&orion->post_vbus_work, bellatrix_post_vbus_work_fn);
	INIT_DELAYED_WORK(&orion->auto_chi1_work, bellatrix_auto_chi1_work_fn);
	INIT_DELAYED_WORK(&orion->chi1_guard_work, bellatrix_chi1_guard_work_fn);

	ret = devm_mutex_init(dev, &orion->op_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &orion->lock);
	if (ret)
		return ret;

	/* Acquire 5V boost GPIO initialized LOW atomically */
	orion->boost_gpio = devm_gpiod_get(dev, "boost", GPIOD_OUT_LOW);
	if (IS_ERR(orion->boost_gpio))
		return dev_err_probe(dev, PTR_ERR(orion->boost_gpio),
				     "failed to get boost GPIO\n");

	ret = bellatrix_acquire_smc(orion);
	if (ret)
		return dev_err_probe(dev, ret, "failed to acquire Apple SMC\n");

	orion->acc_pwr_limit_ma = 50;
	orion->acc_sw_limit_ma = 1000;
	device_property_read_u32(dev, "apple,acc-pwr-current-limit-ma",
				 &orion->acc_pwr_limit_ma);
	device_property_read_u32(dev, "apple,acc-sw-current-limit-ma",
				 &orion->acc_sw_limit_ma);

	mutex_lock(&orion->lock);
	ret = bellatrix_init_ic_locked(orion, true);
	if (ret) {
		mutex_unlock(&orion->lock);
		return dev_err_probe(dev, ret, "failed to initialize Bellatrix\n");
	}
	WRITE_ONCE(orion->connected,
		   bellatrix_wait_condet_locked(orion, BELLATRIX_CONDET_SETTLE_MS));
	if (READ_ONCE(orion->connected)) {
		u8 st0 = 0, st1 = 0, st2 = 0;
		int vbus_mv = 0, adc_ret;
		u16 raw = 0;
		bool consumer_role = false;

		if (bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0, &st0) == 0 &&
		    bellatrix_read_reg(orion, BELLATRIX_REG_STATUS1, &st1) == 0 &&
		    bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2, &st2) == 0)
			consumer_role = bellatrix_is_consumer_vbus(st0, st2);

		adc_ret = bellatrix_read_vbus_mv_retry_locked(orion, &vbus_mv,
							      &raw);
		orion->ext_vbus_present = consumer_role;
		if (consumer_role || adc_ret != 0 ||
		    vbus_mv >= BELLATRIX_VBUS_PRESENT_MV)
			dev_info(dev,
				 "probe fail-closed boost guard active (consumer=%u adc_ret=%d vbus=%d mV raw=%u ST0=0x%02x ST1=0x%02x ST2=0x%02x); boost remains OFF\n",
				 consumer_role, adc_ret, vbus_mv, raw,
				 st0, st1, st2);
	}
	mutex_unlock(&orion->lock);

	if (orion->irq > 0) {
		ret = devm_request_threaded_irq(dev, orion->irq, NULL,
						bellatrix_irq_thread,
						IRQF_ONESHOT,
						dev_name(dev), orion);
		if (ret) {
			mutex_lock(&orion->lock);
			bellatrix_safety_teardown_locked(orion, true, true);
			mutex_unlock(&orion->lock);
			return dev_err_probe(dev, ret, "failed to request IRQ\n");
		}
		orion->irq_enabled = true;
	}

	i2c_set_clientdata(client, orion);
	bellatrix_debugfs_init(orion);

	dev_info(dev, "Apple Orion Bellatrix rev 0x%02x ready (connected=%u)\n",
		 orion->chip_rev, READ_ONCE(orion->connected));
	return 0;
}

static void apple_orion_bellatrix_remove(struct i2c_client *client)
{
	struct apple_orion *orion = i2c_get_clientdata(client);

	bellatrix_debugfs_remove(orion);
	bellatrix_unregister_smc_notifier(orion);

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);
	orion->removing = true;
	orion->suspended = true;
	WRITE_ONCE(orion->connected, false);
	bellatrix_safety_teardown_locked(orion, true, true);
	mutex_unlock(&orion->lock);
	mutex_unlock(&orion->op_lock);

	cancel_delayed_work_sync(&orion->chi1_guard_work);
	cancel_delayed_work_sync(&orion->auto_chi1_work);
	cancel_delayed_work_sync(&orion->post_vbus_work);
	cancel_delayed_work_sync(&orion->recommit_work);
	cancel_delayed_work_sync(&orion->smc_diag_work);
	cancel_delayed_work_sync(&orion->role_swap_timeout_work);
	cancel_delayed_work_sync(&orion->recheck_work);
	cancel_delayed_work_sync(&orion->dnc_clear_work);

	blocking_notifier_call_chain(&orion->notifier,
				     APPLE_ORION_EVENT_DETACH, NULL);
}

static void apple_orion_bellatrix_shutdown(struct i2c_client *client)
{
	struct apple_orion *orion = i2c_get_clientdata(client);

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);
	orion->removing = true;
	orion->suspended = true;
	bellatrix_safety_teardown_locked(orion, true, true);
	mutex_unlock(&orion->lock);
	mutex_unlock(&orion->op_lock);

	cancel_delayed_work_sync(&orion->chi1_guard_work);
	cancel_delayed_work_sync(&orion->auto_chi1_work);
	cancel_delayed_work_sync(&orion->post_vbus_work);
	cancel_delayed_work_sync(&orion->recommit_work);
	cancel_delayed_work_sync(&orion->smc_diag_work);
	cancel_delayed_work_sync(&orion->role_swap_timeout_work);
	cancel_delayed_work_sync(&orion->recheck_work);
	cancel_delayed_work_sync(&orion->dnc_clear_work);
}

static int apple_orion_bellatrix_suspend(struct device *dev)
{
	struct apple_orion *orion = dev_get_drvdata(dev);

	/* Notify consumers first so UART/HID traffic quiesces cleanly */
	blocking_notifier_call_chain(&orion->notifier,
				     APPLE_ORION_EVENT_SUSPEND, NULL);

	mutex_lock(&orion->op_lock);
	bellatrix_irq_disable_op(orion);
	mutex_lock(&orion->lock);
	orion->suspended = true;
	bellatrix_safety_teardown_locked(orion, true, false);
	mutex_unlock(&orion->lock);
	mutex_unlock(&orion->op_lock);

	cancel_delayed_work_sync(&orion->chi1_guard_work);
	cancel_delayed_work_sync(&orion->auto_chi1_work);
	cancel_delayed_work_sync(&orion->post_vbus_work);
	cancel_delayed_work_sync(&orion->recommit_work);
	cancel_delayed_work_sync(&orion->smc_diag_work);
	cancel_delayed_work_sync(&orion->role_swap_timeout_work);
	cancel_delayed_work_sync(&orion->recheck_work);
	cancel_delayed_work_sync(&orion->dnc_clear_work);

	return 0;
}

static int apple_orion_bellatrix_resume(struct device *dev)
{
	struct apple_orion *orion = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&orion->op_lock);
	mutex_lock(&orion->lock);

	orion->suspended = false;
	orion->hv_exiting = false;
	orion->hv_precond_warned = false;
	orion->digid_recovery_count = 0;
	orion->last_digid_notify_jiffies = 0;
	ret = bellatrix_init_ic_locked(orion, false);
	if (ret) {
		dev_err(dev, "failed to reinitialize Bellatrix on resume: %d\n", ret);
		orion->suspended = true;
		WRITE_ONCE(orion->connected, false);
		orion->ext_vbus_present = false;
		orion->hv_failed = false;
	} else {
		WRITE_ONCE(orion->connected,
			   bellatrix_wait_condet_locked(orion,
							BELLATRIX_CONDET_SETTLE_MS));
		if (!READ_ONCE(orion->connected)) {
			orion->ext_vbus_present = false;
			orion->hv_failed = false;
		} else {
			u8 st0 = 0, st2 = 0;

			if (bellatrix_read_reg(orion, BELLATRIX_REG_STATUS0,
					       &st0) == 0 &&
			    bellatrix_read_reg(orion, BELLATRIX_REG_STATUS2,
					       &st2) == 0)
				orion->ext_vbus_present =
					bellatrix_is_consumer_vbus(st0, st2);
			else
				orion->ext_vbus_present = false;
		}

		if (orion->chi1_override_ma || orion->chi1_restore_pending) {
			u32 cha1 = 0;
			int wr_ret = bellatrix_chi1_write_stepdown_locked(orion,
									  "resume");
			int cha1_ret = (wr_ret == 0)
				       ? bellatrix_chi1_check_cha1_locked(orion,
									  &cha1)
				       : wr_ret;

			if (cha1_ret == 0) {
				bellatrix_chi1_release_locked(orion, "resume");
			} else if (wr_ret == 0 && cha1_ret == -EAGAIN &&
				   bellatrix_smc_input_absent_locked(orion)) {
				dev_info(dev,
					 "resume: charger input absent (frozen CHA1=%u); releasing CHI1=0xffffffff\n",
					 cha1);
				bellatrix_chi1_release_locked(orion,
							      "resume-unplugged");
			} else {
				orion->chi1_restore_pending = true;
				mod_delayed_work(system_wq,
						 &orion->chi1_guard_work,
						 msecs_to_jiffies(BELLATRIX_CHI1_RESTORE_RETRY_MS));
			}
		}
	}

	mutex_unlock(&orion->lock);
	if (!ret)
		bellatrix_irq_enable_op(orion);
	mutex_unlock(&orion->op_lock);

	if (!ret)
		blocking_notifier_call_chain(&orion->notifier,
					     APPLE_ORION_EVENT_RESUME, NULL);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_orion_bellatrix_pm_ops,
				apple_orion_bellatrix_suspend,
				apple_orion_bellatrix_resume);

static const struct of_device_id apple_orion_bellatrix_of_match[] = {
	{ .compatible = "apple,j320-orion-bellatrix" },
	{ .compatible = "apple,orion-bellatrix" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_orion_bellatrix_of_match);

static struct i2c_driver apple_orion_bellatrix_driver = {
	.driver = {
		.name = "apple-orion-bellatrix",
		.of_match_table = apple_orion_bellatrix_of_match,
		.pm = pm_sleep_ptr(&apple_orion_bellatrix_pm_ops),
	},
	.probe = apple_orion_bellatrix_probe,
	.remove = apple_orion_bellatrix_remove,
	.shutdown = apple_orion_bellatrix_shutdown,
};
module_i2c_driver(apple_orion_bellatrix_driver);

MODULE_AUTHOR("N0mad <39080654+n0mahd@users.noreply.github.com>");
MODULE_DESCRIPTION("Apple Orion Bellatrix Smart Connector controller driver");
MODULE_LICENSE("GPL");

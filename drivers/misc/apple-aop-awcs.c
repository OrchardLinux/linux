// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple AOP Wireless Charging Support (AWCS) Driver (Apple Pencil 2 / Mahi)
 *
 * Talks to the AOP firmware's "wireless_chrg" SPU HID service (STM32 Mahi
 * 13.56 MHz NFC-WLC inductive TX charger) via AFK/EPIC SET_PROPERTY (0x0b),
 * SET_REPORT (0x07), HID input reports (0xc4), and AOP->AP reports (0xe0).
 *
 * Copyright (C) 2026 Orchard Contributors
 */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hex.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/soc/apple/aop.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* AFK/EPIC subtypes for SPU HID / AWCS */
#define AWCS_EPIC_SET_REPORT		0x07
#define AWCS_EPIC_REPORT_HID		0xc4
#define AWCS_EPIC_REPORT_AOP		0xe0

/* AWCS SPU HID / AOP property keys and control subcommands */
#define AWCS_PROP_CONTROL		0xd1
#define AWCS_CTRL_SUB_START		0x00

/* STM32 Mahi HID report IDs */
#define AWCS_REP_C26			0x81
#define AWCS_REP_TX_RESET_CMD		0x83
#define AWCS_REP_CHARGE_RATE		0x84
#define AWCS_REP_GENERIC_EVENT		0x85
#define AWCS_REP_OOBP			0x86
#define AWCS_REP_ATTACH			0x90
#define AWCS_REP_TX_RESET_IND		0x91
#define AWCS_REP_CONTEXT_STATE		0x92
#define AWCS_REP_DRIVER_READY		0x93
#define AWCS_REP_SYSTEM_STATE		0x96

/* Host context state bits (report 0x92; AWCES::setContextState) */
#define AWCS_CTX_NOT_AIRPLANE		BIT(0)	/* !airplaneMode */
#define AWCS_CTX_BT_ON			BIT(1)	/* bluetoothOn */
#define AWCS_CTX_DEFAULT		(AWCS_CTX_NOT_AIRPLANE | \
					 AWCS_CTX_BT_ON)

/* Charge rates (report 0x84) */
#define AWCS_CHARGE_RATE_LOW		1
#define AWCS_CHARGE_RATE_HIGH		3

/* Host system state bits (report 0x96; AWCES::setSystemState) */
#define AWCS_SYS_STATE_COVER_CLOSED	BIT(2)	/* smartCoverClosed */
#define AWCS_SYS_STATE_COVER_VALID	BIT(3)	/* smartCoverValid */
#define AWCS_SYS_STATE_SLOW_LPP		BIT(8)	/* noRecentPencilDetection */
#define AWCS_SYS_STATE_LPP_VALID	BIT(9)	/* noRecentValid */
#define AWCS_SYS_STATE_AWAKE		(AWCS_SYS_STATE_COVER_VALID | \
					 AWCS_SYS_STATE_LPP_VALID)
#define AWCS_SYS_STATE_SLEEP		(AWCS_SYS_STATE_COVER_CLOSED | \
					 AWCS_SYS_STATE_COVER_VALID | \
					 AWCS_SYS_STATE_SLOW_LPP | \
					 AWCS_SYS_STATE_LPP_VALID)

/* C26 stream 8 OOBP framing (report 0x81) */
#define AWCS_C26_STREAM_OOBP		8
#define AWCS_C26_TYPE_DATA		0
#define AWCS_C26_TYPE_ACK		1
#define AWCS_C26_OOBP_REQ_V2		0x10
#define AWCS_C26_OOBP_REQ_V3		0x11
#define AWCS_C26_OOBP_CMD_BDADDR	0x00
#define AWCS_C26_OOBP_CMD_PART1		0x03
#define AWCS_C26_OOBP_CMD_PART2		0x06

/* AWCS AOP->AP report IDs (EPIC subtype 0xe0) */
#define AWCS_AOP_REP_FW_INFO		4
#define AWCS_AOP_REP_EFFICIENCY		6
#define AWCS_AOP_REP_FOD		8

/* Protocol sizing, timeouts, and rate limits */
#define AWCS_MAX_SET_PAYLOAD		64
#define AWCS_OOBP_MAX_DATA_LEN		32
#define AWCS_OOBP_TIMEOUT_MS		3000
#define AWCS_SELF_RESET_GRACE_MS	1500
#define AWCS_REINIT_MIN_INTERVAL_MS	2000
#define AWCS_REINIT_WINDOW_MS		60000
#define AWCS_REINIT_MAX_PER_WINDOW	6

struct apple_aop_awcs {
	struct device *dev;
	struct apple_aop_service service;

	/* Serializes all AOP EPIC calls (init, FOD, OOBP, suspend/resume) */
	struct mutex io_lock;
	/* Protects shared state between report callbacks, work, and sysfs */
	spinlock_t state_lock;

	bool suspended;
	bool legacy_oobp;
	bool attached;
	u64 uid;
	u64 oobp_ver;
	u64 c26_caps;
	u64 platform_id;
	u8 charge_rate;
	bool fod_throttled;
	unsigned int fod_count;
	bool has_rx_temp;
	s16 rx_temp;

	/* OOB pairing state (Optimized v1 0x86 or C26 stream 8 0x81) */
	struct completion oobp_done;
	struct completion c26_ack_done;
	bool oobp_in_flight;
	bool oobp_has_result;
	bool oobp_has_raw_status;
	int oobp_status;
	u8 oobp_raw_status;
	u8 oobp_bdaddr[6];
	u8 oobp_data[AWCS_OOBP_MAX_DATA_LEN];
	size_t oobp_data_len;
	bool c26_has_bdaddr;
	bool c26_has_part2;
	u8 c26_part2[16];

	/* Self-reset 0x91 suppression and rate-limited re-init on 0x91 TxReset */
	unsigned long last_self_reset_jiffies;
	bool have_self_reset_ts;
	unsigned long reinit_window_start;
	unsigned long last_reinit_jiffies;
	unsigned int reinit_window_count;
	bool have_reinit_ts;

	struct work_struct reinit_work;
	struct work_struct fod_work;
	struct work_struct detach_work;
};

static int awcs_set_property_status(struct apple_aop_awcs *awcs, u32 key,
				    const void *value, size_t len, u32 *status)
{
	u8 req[8 + AWCS_MAX_SET_PAYLOAD];

	if (len > AWCS_MAX_SET_PAYLOAD)
		return -EINVAL;

	put_unaligned_le32(0, req);
	put_unaligned_le32(key, req + 4);
	if (len)
		memcpy(req + 8, value, len);

	return apple_aop_call_status(&awcs->service, APPLE_AOP_SET_PROPERTY,
				     req, 8 + len, NULL, 0, status);
}

static int awcs_set_report(struct apple_aop_awcs *awcs, u8 report_id,
			   const void *payload, size_t payload_len)
{
	u8 req[4 + 1 + AWCS_MAX_SET_PAYLOAD];
	u32 status = 0;
	int ret;

	if (payload_len > AWCS_MAX_SET_PAYLOAD)
		return -EINVAL;

	put_unaligned_le32(0, req);
	req[4] = report_id;
	if (payload_len)
		memcpy(&req[5], payload, payload_len);

	ret = apple_aop_call_status(&awcs->service, AWCS_EPIC_SET_REPORT,
				    req, 5 + payload_len, NULL, 0, &status);
	if (ret) {
		dev_err(awcs->dev,
			"SET_REPORT(0x%02x) len=%zu failed: %d\n",
			report_id, payload_len, ret);
		return ret;
	}
	if (status) {
		dev_err(awcs->dev,
			"SET_REPORT(0x%02x) len=%zu AOP status=0x%08x\n",
			report_id, payload_len, status);
		return -EIO;
	}
	return 0;
}

static int awcs_set_system_state_locked(struct apple_aop_awcs *awcs, u32 bits)
{
	__le32 le = cpu_to_le32(bits);

	lockdep_assert_held(&awcs->io_lock);
	return awcs_set_report(awcs, AWCS_REP_SYSTEM_STATE, &le, sizeof(le));
}

static int awcs_set_context_state_locked(struct apple_aop_awcs *awcs, u32 bits)
{
	__le32 le = cpu_to_le32(bits);

	lockdep_assert_held(&awcs->io_lock);
	return awcs_set_report(awcs, AWCS_REP_CONTEXT_STATE, &le, sizeof(le));
}

static int awcs_set_charge_rate_locked(struct apple_aop_awcs *awcs, u8 rate)
{
	unsigned long flags;
	u8 prev_rate;
	int ret;

	lockdep_assert_held(&awcs->io_lock);
	ret = awcs_set_report(awcs, AWCS_REP_CHARGE_RATE, &rate, sizeof(rate));
	if (!ret) {
		spin_lock_irqsave(&awcs->state_lock, flags);
		prev_rate = awcs->charge_rate;
		awcs->charge_rate = rate;
		spin_unlock_irqrestore(&awcs->state_lock, flags);
		if (prev_rate != rate)
			dev_info(awcs->dev,
				 "AWCS 0x84 charge rate %u -> %u\n",
				 prev_rate, rate);
	}
	return ret;
}

static int awcs_initialize_device_locked(struct apple_aop_awcs *awcs)
{
	static const u8 zeros4[4] = { 0, 0, 0, 0 };
	static const u8 ctrl_start[1] = { AWCS_CTRL_SUB_START };
	bool fod_throttled, legacy_oobp;
	u8 target_rate;
	u32 status = 0;
	unsigned long flags;
	int ret;

	lockdep_assert_held(&awcs->io_lock);

	/*
	 * 1. SET_PROPERTY(0xd1, [0x00]): AWCES::handleStart parity (no-op on
	 * Mahi/J320). Inline GET_REPORT(0xbb) is intentionally skipped because
	 * AOP firmware requires OOB EPIC (category 0x30) with non-NULL reply
	 * buffers and rejects inline 0x10 calls with kIOReturnBadArgument.
	 */
	ret = awcs_set_property_status(awcs, AWCS_PROP_CONTROL,
				       ctrl_start, sizeof(ctrl_start), &status);
	if (ret) {
		dev_err(awcs->dev, "SET_PROPERTY(0xd1, [0x00]) failed: %d\n",
			ret);
		return ret;
	}
	if (status)
		dev_warn(awcs->dev,
			 "SET_PROPERTY(0xd1, [0x00]) AOP status=0x%08x (continuing)\n",
			 status);

	/* 2. SET_REPORT(0x96): awake + cover open + 100 ms LPP (0x00000208) */
	ret = awcs_set_system_state_locked(awcs, AWCS_SYS_STATE_AWAKE);
	if (ret) {
		dev_err(awcs->dev, "SET_REPORT(0x96 awake=0x%04lx) failed: %d\n",
			AWCS_SYS_STATE_AWAKE, ret);
		return ret;
	}

	/* 3. SET_REPORT(0x92): context state = BT ON + Airplane OFF (0x00000003) */
	ret = awcs_set_context_state_locked(awcs, AWCS_CTX_DEFAULT);
	if (ret) {
		dev_err(awcs->dev, "SET_REPORT(0x92 ctx=0x%02lx) failed: %d\n",
			AWCS_CTX_DEFAULT, ret);
		return ret;
	}

	/* 4. SET_REPORT(0x84): preserve Low (1) if FOD-throttled, else High (3) */
	spin_lock_irqsave(&awcs->state_lock, flags);
	fod_throttled = awcs->fod_throttled;
	legacy_oobp = awcs->legacy_oobp;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	target_rate = fod_throttled ? AWCS_CHARGE_RATE_LOW
				    : AWCS_CHARGE_RATE_HIGH;
	ret = awcs_set_charge_rate_locked(awcs, target_rate);
	if (ret) {
		dev_err(awcs->dev, "SET_REPORT(0x84 rate=%u) failed: %d\n",
			target_rate, ret);
		return ret;
	}

	/*
	 * 5. SET_REPORT(0x83): sendAccessoryReset. Record the self-reset
	 * timestamp before sending so an async 0x91 TxReset notification
	 * arriving before the EPIC reply is suppressed, then refresh after.
	 */
	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->last_self_reset_jiffies = jiffies;
	awcs->have_self_reset_ts = true;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	ret = awcs_set_report(awcs, AWCS_REP_TX_RESET_CMD,
			      zeros4, sizeof(zeros4));
	if (ret) {
		dev_err(awcs->dev, "SET_REPORT(0x83 reset) failed: %d\n", ret);
		return ret;
	}

	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->last_self_reset_jiffies = jiffies;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	/* 6. SET_REPORT(0x93): sendDriverReady */
	ret = awcs_set_report(awcs, AWCS_REP_DRIVER_READY,
			      zeros4, sizeof(zeros4));
	if (ret) {
		dev_err(awcs->dev, "SET_REPORT(0x93 ready) failed: %d\n", ret);
		return ret;
	}

	dev_info(awcs->dev,
		 "AWCS initialized (sys_state=0x%04lx ctx_state=0x%02lx charge_rate=%u fod_throttled=%u legacy_oobp=%u)\n",
		 AWCS_SYS_STATE_AWAKE, AWCS_CTX_DEFAULT, target_rate,
		 fod_throttled, legacy_oobp);
	return 0;
}

static void awcs_reinit_work_fn(struct work_struct *work)
{
	struct apple_aop_awcs *awcs = container_of(work, struct apple_aop_awcs,
						   reinit_work);
	unsigned long flags;
	bool susp;

	mutex_lock(&awcs->io_lock);
	spin_lock_irqsave(&awcs->state_lock, flags);
	susp = awcs->suspended;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (!susp) {
		dev_info(awcs->dev, "re-initializing AWCS after 0x91 TxReset\n");
		awcs_initialize_device_locked(awcs);
	}
	mutex_unlock(&awcs->io_lock);
}

static void awcs_fod_work_fn(struct work_struct *work)
{
	struct apple_aop_awcs *awcs = container_of(work, struct apple_aop_awcs,
						   fod_work);
	unsigned long flags;
	bool throttle;
	int ret;

	mutex_lock(&awcs->io_lock);
	spin_lock_irqsave(&awcs->state_lock, flags);
	throttle = !awcs->suspended && awcs->fod_throttled;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (throttle) {
		ret = awcs_set_charge_rate_locked(awcs, AWCS_CHARGE_RATE_LOW);
		if (ret)
			dev_warn(awcs->dev, "failed to drop charge rate on FOD: %d\n",
				 ret);
	}
	mutex_unlock(&awcs->io_lock);
}

static void awcs_detach_work_fn(struct work_struct *work)
{
	struct apple_aop_awcs *awcs = container_of(work, struct apple_aop_awcs,
						   detach_work);
	unsigned long flags;
	bool restore_high;
	int ret;

	mutex_lock(&awcs->io_lock);
	spin_lock_irqsave(&awcs->state_lock, flags);
	restore_high = !awcs->suspended && !awcs->fod_throttled &&
		       awcs->charge_rate != AWCS_CHARGE_RATE_HIGH;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (restore_high) {
		ret = awcs_set_charge_rate_locked(awcs, AWCS_CHARGE_RATE_HIGH);
		if (ret)
			dev_warn(awcs->dev,
				 "failed to restore charge rate on detach: %d\n",
				 ret);
	}
	mutex_unlock(&awcs->io_lock);

	kobject_uevent(&awcs->dev->kobj, KOBJ_CHANGE);
}

static void awcs_handle_attach(struct apple_aop_awcs *awcs,
			       const u8 *data, size_t len)
{
	bool attached;
	u64 caps = 0, uid = 0, oobp_ver = 0, platform_id = 0;
	unsigned long flags;
	size_t pos;

	if (len < 2)
		return;

	attached = data[1] != 0;
	for (pos = 2; pos + 9 <= len; pos += 9) {
		u8 desc_type = data[pos];
		u64 val = get_unaligned_le64(&data[pos + 1]);

		switch (desc_type) {
		case 0:
			caps = val;
			break;
		case 1:
			uid = val;
			break;
		case 2:
			oobp_ver = val;
			break;
		case 3:
			platform_id = val;
			break;
		default:
			break;
		}
	}

	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->attached = attached;
	if (attached) {
		awcs->c26_caps = caps;
		awcs->uid = uid;
		awcs->oobp_ver = oobp_ver;
		awcs->platform_id = platform_id;
	} else {
		awcs->c26_caps = 0;
		awcs->uid = 0;
		awcs->oobp_ver = 0;
		awcs->platform_id = 0;
		awcs->fod_throttled = false;
		awcs->oobp_has_result = false;
		awcs->oobp_has_raw_status = false;
		awcs->oobp_data_len = 0;
		awcs->oobp_status = 0;
		awcs->oobp_raw_status = 0;
		if (awcs->oobp_in_flight) {
			awcs->oobp_status = -ENODEV;
			awcs->oobp_in_flight = false;
			complete(&awcs->c26_ack_done);
			complete(&awcs->oobp_done);
		}
	}
	if (!awcs->suspended)
		schedule_work(&awcs->detach_work);
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (attached)
		dev_info(awcs->dev,
			 "Pencil attached (oobp_ver=%llu caps=0x%llx platform_id=0x%llx)\n",
			 oobp_ver, caps, platform_id);
	else
		dev_info(awcs->dev, "Pencil detached\n");
}

static void awcs_handle_oobp_v1(struct apple_aop_awcs *awcs,
				const u8 *data, size_t len)
{
	unsigned long flags;
	u8 raw_status = 0;

	spin_lock_irqsave(&awcs->state_lock, flags);
	if (len >= 40) {
		raw_status = data[1];
		awcs->oobp_raw_status = raw_status;
		awcs->oobp_has_raw_status = true;
		awcs->oobp_status = raw_status ? -EIO : 0;
		memcpy(awcs->oobp_bdaddr, &data[2], 6);
		memcpy(awcs->oobp_data, &data[8], 32);
		awcs->oobp_data_len = 32;
		awcs->oobp_has_result = true;
	} else if (len >= 2) {
		raw_status = data[1];
		awcs->oobp_raw_status = raw_status;
		awcs->oobp_has_raw_status = true;
		awcs->oobp_status = -EIO;
		awcs->oobp_data_len = 0;
		awcs->oobp_has_result = true;
	} else {
		spin_unlock_irqrestore(&awcs->state_lock, flags);
		dev_warn_ratelimited(awcs->dev,
				     "AWCS 0x86 OOBP short report (len=%zu)\n",
				     len);
		return;
	}
	awcs->oobp_in_flight = false;
	complete(&awcs->oobp_done);
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (len >= 40 && !raw_status)
		dev_info_ratelimited(awcs->dev,
				     "AWCS 0x86 OOBP reply ok (status=0x%02x len=%zu)\n",
				     raw_status, len);
	else
		dev_warn_ratelimited(awcs->dev,
				     "AWCS 0x86 OOBP reply error (status=0x%02x len=%zu)\n",
				     raw_status, len);
}

static void awcs_handle_c26(struct apple_aop_awcs *awcs,
			    const u8 *data, size_t len)
{
	unsigned long flags;
	u8 stream, type;
	const u8 *payload;
	size_t plen;
	int done_status = 0;
	size_t done_len = 0;
	bool completed = false;
	bool log_cmd = false;
	u8 cmd = 0;

	if (len < 3) {
		dev_warn_ratelimited(awcs->dev,
				     "AWCS 0x81 C26 short report (len=%zu)\n",
				     len);
		return;
	}

	stream = data[1];
	type = data[2];
	payload = &data[3];
	plen = len - 3;

	if (stream != AWCS_C26_STREAM_OOBP)
		return;

	spin_lock_irqsave(&awcs->state_lock, flags);
	if (type == AWCS_C26_TYPE_ACK) {
		complete(&awcs->c26_ack_done);
		spin_unlock_irqrestore(&awcs->state_lock, flags);
		dev_info_ratelimited(awcs->dev,
				     "AWCS 0x81 C26 OOBP ack (len=%zu)\n",
				     len);
		return;
	}

	if (type == AWCS_C26_TYPE_DATA && plen >= 1) {
		cmd = payload[0];
		log_cmd = true;

		switch (cmd) {
		case AWCS_C26_OOBP_CMD_BDADDR:
			if (plen >= 7) {
				memcpy(awcs->oobp_bdaddr, &payload[1], 6);
				awcs->c26_has_bdaddr = true;
			}
			break;
		case AWCS_C26_OOBP_CMD_PART2:
			if (plen >= 17) {
				memcpy(awcs->c26_part2, &payload[1], 16);
				awcs->c26_has_part2 = true;
			}
			break;
		case AWCS_C26_OOBP_CMD_PART1:
			if (plen >= 17) {
				memcpy(awcs->oobp_data, &payload[1], 16);
				if (awcs->c26_has_part2) {
					memcpy(awcs->oobp_data + 16,
					       awcs->c26_part2, 16);
					awcs->oobp_data_len = 32;
				} else {
					awcs->oobp_data_len = 16;
				}
				awcs->oobp_has_raw_status = false;
				awcs->oobp_raw_status = 0;
				awcs->oobp_status = awcs->c26_has_bdaddr ? 0 : -EPROTO;
				awcs->oobp_has_result = true;
				awcs->oobp_in_flight = false;
				done_status = awcs->oobp_status;
				done_len = awcs->oobp_data_len;
				completed = true;
				complete(&awcs->oobp_done);
			}
			break;
		default:
			break;
		}
	}
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (completed) {
		if (!done_status)
			dev_info_ratelimited(awcs->dev,
					     "AWCS 0x81 C26 OOBP complete (status=%d data_len=%zu len=%zu)\n",
					     done_status, done_len, len);
		else
			dev_warn_ratelimited(awcs->dev,
					     "AWCS 0x81 C26 OOBP incomplete (status=%d data_len=%zu len=%zu)\n",
					     done_status, done_len, len);
	} else if (log_cmd) {
		dev_info_ratelimited(awcs->dev,
				     "AWCS 0x81 C26 OOBP data (cmd=0x%02x plen=%zu len=%zu)\n",
				     cmd, plen, len);
	} else {
		dev_warn_ratelimited(awcs->dev,
				     "AWCS 0x81 C26 OOBP unexpected frame (type=0x%02x plen=%zu len=%zu)\n",
				     type, plen, len);
	}
}

static void awcs_handle_tx_reset(struct apple_aop_awcs *awcs,
				 const u8 *data, size_t len)
{
	unsigned long now = jiffies;
	unsigned long flags;
	bool suspended = false;
	bool suppressed = false;
	bool allow = false;
	u8 reason = len >= 2 ? data[1] : 0;

	spin_lock_irqsave(&awcs->state_lock, flags);
	if (awcs->suspended) {
		suspended = true;
	} else if (awcs->have_self_reset_ts &&
		   time_before(now, awcs->last_self_reset_jiffies +
			       msecs_to_jiffies(AWCS_SELF_RESET_GRACE_MS))) {
		suppressed = true;
	} else {
		if (!awcs->have_reinit_ts ||
		    time_after_eq(now, awcs->reinit_window_start +
				  msecs_to_jiffies(AWCS_REINIT_WINDOW_MS))) {
			awcs->reinit_window_start = now;
			awcs->reinit_window_count = 0;
		}
		if ((!awcs->have_reinit_ts ||
		     time_after_eq(now, awcs->last_reinit_jiffies +
				   msecs_to_jiffies(AWCS_REINIT_MIN_INTERVAL_MS))) &&
		    awcs->reinit_window_count < AWCS_REINIT_MAX_PER_WINDOW) {
			awcs->have_reinit_ts = true;
			awcs->last_reinit_jiffies = now;
			awcs->reinit_window_count++;
			allow = true;
			schedule_work(&awcs->reinit_work);
		}
	}
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (suspended)
		return;

	if (suppressed) {
		dev_dbg(awcs->dev,
			"AWCS 0x91 TxReset (reason=0x%02x) suppressed during self-reset window\n",
			reason);
	} else if (allow) {
		dev_info_ratelimited(awcs->dev,
				     "AWCS 0x91 TxReset (reason=0x%02x); scheduling re-init\n",
				     reason);
	} else {
		dev_warn_ratelimited(awcs->dev,
				     "AWCS 0x91 TxReset (reason=0x%02x) rate-limited\n",
				     reason);
	}
}

static void awcs_handle_hid_report(struct apple_aop_awcs *awcs,
				   const u8 *data, size_t len)
{
	if (!len)
		return;

	switch (data[0]) {
	case AWCS_REP_ATTACH:
		awcs_handle_attach(awcs, data, len);
		break;
	case AWCS_REP_OOBP:
		awcs_handle_oobp_v1(awcs, data, len);
		break;
	case AWCS_REP_C26:
		awcs_handle_c26(awcs, data, len);
		break;
	case AWCS_REP_TX_RESET_IND:
		awcs_handle_tx_reset(awcs, data, len);
		break;
	case AWCS_REP_GENERIC_EVENT:
		dev_dbg(awcs->dev, "AWCS 0x85 generic event (%zu bytes)\n", len);
		break;
	default:
		dev_dbg(awcs->dev, "AWCS HID report 0x%02x (%zu bytes)\n",
			data[0], len);
		break;
	}
}

static void awcs_handle_aop_report(struct apple_aop_awcs *awcs,
				   const u8 *data, size_t len)
{
	unsigned long flags;
	u8 id;

	if (!len)
		return;

	id = data[0];
	switch (id) {
	case AWCS_AOP_REP_FW_INFO:
		if (len >= 3) {
			u16 fw_info = get_unaligned_le16(&data[1]);

			dev_info_ratelimited(awcs->dev,
					     "AWCS FWInfo=0x%04x (%s)\n",
					     fw_info,
					     fw_info == 0 ? "Mahi self-managed"
							  : "managed");
		}
		break;

	case AWCS_AOP_REP_EFFICIENCY:
		if (len >= 3) {
			s16 temp = (s16)get_unaligned_le16(&data[1]);

			spin_lock_irqsave(&awcs->state_lock, flags);
			awcs->rx_temp = temp;
			awcs->has_rx_temp = true;
			spin_unlock_irqrestore(&awcs->state_lock, flags);
		}
		dev_dbg(awcs->dev, "AWCS 0xe0 efficiency report (%zu bytes)\n",
			len);
		break;

	case AWCS_AOP_REP_FOD: {
		unsigned int count;

		spin_lock_irqsave(&awcs->state_lock, flags);
		awcs->fod_count++;
		awcs->fod_throttled = true;
		count = awcs->fod_count;
		if (!awcs->suspended)
			schedule_work(&awcs->fod_work);
		spin_unlock_irqrestore(&awcs->state_lock, flags);

		dev_warn_ratelimited(awcs->dev,
				     "AWCS FOD violation #%u (%zu bytes); dropping charge rate to 0x84=1\n",
				     count, len);
		dev_dbg(awcs->dev, "AWCS FOD violation #%u raw=%*ph\n",
			count, (int)min_t(size_t, len, 32), data);
		break;
	}

	default:
		dev_dbg(awcs->dev, "AWCS 0xe0 AOP report id=%u (%zu bytes)\n",
			id, len);
		break;
	}
}

static void awcs_aop_report_cb(void *cookie, u16 subtype,
			       const void *data, size_t len)
{
	struct apple_aop_awcs *awcs = cookie;

	if (subtype == AWCS_EPIC_REPORT_HID)
		awcs_handle_hid_report(awcs, data, len);
	else if (subtype == AWCS_EPIC_REPORT_AOP)
		awcs_handle_aop_report(awcs, data, len);
}

/* Sysfs attributes */

static ssize_t attached_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	bool attached;

	spin_lock_irqsave(&awcs->state_lock, flags);
	attached = awcs->attached;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "%u\n", attached);
}
static DEVICE_ATTR_RO(attached);

static ssize_t uid_show(struct device *dev,
			struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	u64 uid;

	spin_lock_irqsave(&awcs->state_lock, flags);
	uid = awcs->uid;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (uid <= U32_MAX)
		return sysfs_emit(buf, "%08llx\n", uid);
	return sysfs_emit(buf, "%016llx\n", uid);
}
static DEVICE_ATTR_ADMIN_RO(uid);

static ssize_t oobp_ver_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	u64 ver;

	spin_lock_irqsave(&awcs->state_lock, flags);
	ver = awcs->oobp_ver;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "%llu\n", ver);
}
static DEVICE_ATTR_RO(oobp_ver);

static ssize_t c26_caps_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	u64 caps;

	spin_lock_irqsave(&awcs->state_lock, flags);
	caps = awcs->c26_caps;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "0x%llx\n", caps);
}
static DEVICE_ATTR_RO(c26_caps);

static ssize_t platform_id_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	u64 platform_id;

	spin_lock_irqsave(&awcs->state_lock, flags);
	platform_id = awcs->platform_id;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "0x%llx\n", platform_id);
}
static DEVICE_ATTR_RO(platform_id);

static ssize_t legacy_oobp_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	bool legacy;

	spin_lock_irqsave(&awcs->state_lock, flags);
	legacy = awcs->legacy_oobp;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "%u\n", legacy);
}
static DEVICE_ATTR_RO(legacy_oobp);

static ssize_t fod_count_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int count;

	spin_lock_irqsave(&awcs->state_lock, flags);
	count = awcs->fod_count;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "%u\n", count);
}
static DEVICE_ATTR_RO(fod_count);

static ssize_t rx_temp_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	bool valid;
	s16 temp;

	spin_lock_irqsave(&awcs->state_lock, flags);
	valid = awcs->has_rx_temp;
	temp = awcs->rx_temp;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (!valid)
		return sysfs_emit(buf, "unknown\n");
	return sysfs_emit(buf, "%d\n", temp);
}
static DEVICE_ATTR_RO(rx_temp);

static ssize_t charge_rate_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	u8 rate;

	spin_lock_irqsave(&awcs->state_lock, flags);
	rate = awcs->charge_rate;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	return sysfs_emit(buf, "%u\n", rate);
}
static DEVICE_ATTR_RO(charge_rate);

static ssize_t oobp_result_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	bool has_result, has_raw_status;
	int status;
	u8 raw_status;
	u8 bdaddr[6];
	u8 data[AWCS_OOBP_MAX_DATA_LEN];
	size_t data_len;

	spin_lock_irqsave(&awcs->state_lock, flags);
	has_result = awcs->oobp_has_result;
	has_raw_status = awcs->oobp_has_raw_status;
	status = awcs->oobp_status;
	raw_status = awcs->oobp_raw_status;
	memcpy(bdaddr, awcs->oobp_bdaddr, sizeof(bdaddr));
	data_len = min_t(size_t, awcs->oobp_data_len, sizeof(data));
	if (data_len)
		memcpy(data, awcs->oobp_data, data_len);
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (!has_result)
		return sysfs_emit(buf, "none\n");
	if (status) {
		if (has_raw_status)
			return sysfs_emit(buf, "error %d status 0x%02x\n",
					  status, raw_status);
		return sysfs_emit(buf, "error %d\n", status);
	}
	return sysfs_emit(buf, "ok %pM %*phN\n", bdaddr, (int)data_len, data);
}
static DEVICE_ATTR_ADMIN_RO(oobp_result);

static int awcs_parse_bdaddr(const char *str, u8 out[6])
{
	char hex[13];
	size_t n = 0;

	while (*str) {
		unsigned char c = (unsigned char)*str++;

		if (c == ':' || c == '-' || isspace(c))
			continue;
		if (!isxdigit(c) || n >= 12)
			return -EINVAL;
		hex[n++] = c;
	}
	if (n != 12)
		return -EINVAL;
	hex[12] = '\0';

	return hex2bin(out, hex, 6);
}

static ssize_t oobp_start_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	u8 host_bdaddr[6];
	unsigned long flags, wait_ret;
	bool attached, susp, legacy;
	u64 oobp_ver;
	int ret;

	ret = awcs_parse_bdaddr(buf, host_bdaddr);
	if (ret)
		return ret;

	ret = mutex_lock_interruptible(&awcs->io_lock);
	if (ret)
		return ret;

	spin_lock_irqsave(&awcs->state_lock, flags);
	attached = awcs->attached;
	susp = awcs->suspended;
	oobp_ver = awcs->oobp_ver;
	legacy = awcs->legacy_oobp;
	if (attached && !susp) {
		awcs->oobp_in_flight = true;
		awcs->oobp_has_result = false;
		awcs->oobp_has_raw_status = false;
		awcs->oobp_status = 0;
		awcs->oobp_raw_status = 0;
		awcs->oobp_data_len = 0;
		awcs->c26_has_bdaddr = false;
		awcs->c26_has_part2 = false;
		reinit_completion(&awcs->oobp_done);
		reinit_completion(&awcs->c26_ack_done);
	}
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	if (susp) {
		ret = -EBUSY;
		goto out_unlock;
	}
	if (!attached) {
		ret = -ENODEV;
		goto out_unlock;
	}

	if (oobp_ver == 1) {
		/* Optimized OOBP v1: SET 0x86 [host_bdaddr[6]] -> IN 0x86 (40B) */
		ret = awcs_set_report(awcs, AWCS_REP_OOBP,
				      host_bdaddr, sizeof(host_bdaddr));
		if (ret)
			goto out_abort;
	} else {
		/* C26 OOBP v2/v3 over stream 8: SET 0x81 [8, 0, 1, 0x10|0x11, bdaddr[6]] */
		u8 c26_tx[10];

		c26_tx[0] = AWCS_C26_STREAM_OOBP;
		c26_tx[1] = AWCS_C26_TYPE_DATA;
		c26_tx[2] = 0x01;
		c26_tx[3] = legacy ? AWCS_C26_OOBP_REQ_V2 : AWCS_C26_OOBP_REQ_V3;
		memcpy(&c26_tx[4], host_bdaddr, 6);

		ret = awcs_set_report(awcs, AWCS_REP_C26,
				      c26_tx, sizeof(c26_tx));
		if (ret)
			goto out_abort;

		wait_ret = wait_for_completion_timeout(&awcs->c26_ack_done,
						       msecs_to_jiffies(AWCS_OOBP_TIMEOUT_MS));
		if (!wait_ret) {
			dev_warn(awcs->dev,
				 "AWCS 0x81 C26 OOBP ack timeout (oobp_ver=%llu legacy=%u)\n",
				 oobp_ver, legacy);
			ret = -ETIMEDOUT;
			goto out_abort;
		}
	}

	wait_ret = wait_for_completion_timeout(&awcs->oobp_done,
					       msecs_to_jiffies(AWCS_OOBP_TIMEOUT_MS));
	if (!wait_ret) {
		dev_warn(awcs->dev,
			 "AWCS %s OOBP reply timeout (oobp_ver=%llu legacy=%u)\n",
			 oobp_ver == 1 ? "0x86" : "0x81", oobp_ver, legacy);
		ret = -ETIMEDOUT;
		goto out_abort;
	}

	spin_lock_irqsave(&awcs->state_lock, flags);
	ret = awcs->oobp_status;
	spin_unlock_irqrestore(&awcs->state_lock, flags);
	goto out_unlock;

out_abort:
	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->oobp_in_flight = false;
	awcs->oobp_has_raw_status = false;
	awcs->oobp_raw_status = 0;
	awcs->oobp_status = ret;
	awcs->oobp_has_result = true;
	spin_unlock_irqrestore(&awcs->state_lock, flags);
out_unlock:
	mutex_unlock(&awcs->io_lock);
	return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_WO(oobp_start);

static struct attribute *awcs_attrs[] = {
	&dev_attr_attached.attr,
	&dev_attr_uid.attr,
	&dev_attr_oobp_ver.attr,
	&dev_attr_c26_caps.attr,
	&dev_attr_platform_id.attr,
	&dev_attr_legacy_oobp.attr,
	&dev_attr_fod_count.attr,
	&dev_attr_rx_temp.attr,
	&dev_attr_charge_rate.attr,
	&dev_attr_oobp_result.attr,
	&dev_attr_oobp_start.attr,
	NULL
};

static const struct attribute_group awcs_attr_group = {
	.attrs = awcs_attrs,
};

/* Platform driver probe, remove, and PM */

static int apple_aop_awcs_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct apple_aop_awcs *awcs;
	int ret;

	if (!service)
		return -ENODEV;

	awcs = devm_kzalloc(dev, sizeof(*awcs), GFP_KERNEL);
	if (!awcs)
		return -ENOMEM;

	awcs->dev = dev;
	awcs->service = *service;
	spin_lock_init(&awcs->state_lock);
	init_completion(&awcs->oobp_done);
	init_completion(&awcs->c26_ack_done);
	INIT_WORK(&awcs->reinit_work, awcs_reinit_work_fn);
	INIT_WORK(&awcs->fod_work, awcs_fod_work_fn);
	INIT_WORK(&awcs->detach_work, awcs_detach_work_fn);

	ret = devm_mutex_init(dev, &awcs->io_lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, awcs);

	ret = apple_aop_listen(&awcs->service, awcs_aop_report_cb, awcs);
	if (ret)
		return dev_err_probe(dev, ret, "failed to listen to wireless_chrg\n");

	mutex_lock(&awcs->io_lock);
	ret = awcs_initialize_device_locked(awcs);
	mutex_unlock(&awcs->io_lock);
	if (ret) {
		unsigned long flags;

		spin_lock_irqsave(&awcs->state_lock, flags);
		awcs->suspended = true;
		spin_unlock_irqrestore(&awcs->state_lock, flags);
		apple_aop_unlisten(&awcs->service);
		cancel_work_sync(&awcs->reinit_work);
		cancel_work_sync(&awcs->fod_work);
		cancel_work_sync(&awcs->detach_work);
		return dev_err_probe(dev, ret, "failed to initialize AWCS device\n");
	}

	ret = device_add_group(dev, &awcs_attr_group);
	if (ret) {
		unsigned long flags;

		spin_lock_irqsave(&awcs->state_lock, flags);
		awcs->suspended = true;
		spin_unlock_irqrestore(&awcs->state_lock, flags);
		apple_aop_unlisten(&awcs->service);
		cancel_work_sync(&awcs->reinit_work);
		cancel_work_sync(&awcs->fod_work);
		cancel_work_sync(&awcs->detach_work);
		return ret;
	}

	return 0;
}

static void apple_aop_awcs_remove(struct platform_device *pdev)
{
	struct apple_aop_awcs *awcs = platform_get_drvdata(pdev);
	unsigned long flags;

	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->suspended = true;
	if (awcs->oobp_in_flight) {
		awcs->oobp_status = -ENODEV;
		awcs->oobp_in_flight = false;
		complete(&awcs->c26_ack_done);
		complete(&awcs->oobp_done);
	}
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	device_remove_group(&pdev->dev, &awcs_attr_group);
	apple_aop_unlisten(&awcs->service);
	cancel_work_sync(&awcs->reinit_work);
	cancel_work_sync(&awcs->fod_work);
	cancel_work_sync(&awcs->detach_work);

	mutex_lock(&awcs->io_lock);
	awcs_set_system_state_locked(awcs, AWCS_SYS_STATE_SLEEP);
	mutex_unlock(&awcs->io_lock);
}

/*
 * Child platform device of apple-aop: Linux PM core guarantees this suspend
 * callback runs BEFORE apple_aop_suspend() stops AFK endpoints, so report
 * 0x96 with sleep bits reaches STM32 Mahi while the endpoint is still live.
 */
static int apple_aop_awcs_suspend(struct device *dev)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->suspended = true;
	if (awcs->oobp_in_flight) {
		awcs->oobp_status = -ESHUTDOWN;
		awcs->oobp_in_flight = false;
		complete(&awcs->c26_ack_done);
		complete(&awcs->oobp_done);
	}
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	cancel_work_sync(&awcs->reinit_work);
	cancel_work_sync(&awcs->fod_work);
	cancel_work_sync(&awcs->detach_work);

	mutex_lock(&awcs->io_lock);
	ret = awcs_set_system_state_locked(awcs, AWCS_SYS_STATE_SLEEP);
	mutex_unlock(&awcs->io_lock);
	if (ret)
		dev_warn(dev, "SET_REPORT(0x96 sleep) failed on suspend: %d\n",
			 ret);

	return 0;
}

static int apple_aop_awcs_resume(struct device *dev)
{
	struct apple_aop_awcs *awcs = dev_get_drvdata(dev);
	unsigned long flags;
	int ret;

	mutex_lock(&awcs->io_lock);
	spin_lock_irqsave(&awcs->state_lock, flags);
	awcs->suspended = false;
	spin_unlock_irqrestore(&awcs->state_lock, flags);

	ret = awcs_set_system_state_locked(awcs, AWCS_SYS_STATE_AWAKE);
	mutex_unlock(&awcs->io_lock);
	if (ret)
		dev_warn(dev, "SET_REPORT(0x96 awake) failed on resume: %d\n",
			 ret);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_aop_awcs_pm_ops,
				apple_aop_awcs_suspend,
				apple_aop_awcs_resume);

static const struct of_device_id apple_aop_awcs_of_match[] = {
	{ .compatible = "apple,t8027-awcs" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_awcs_of_match);

static struct platform_driver apple_aop_awcs_driver = {
	.driver = {
		.name = "apple-aop-awcs",
		.of_match_table = apple_aop_awcs_of_match,
		.pm = pm_sleep_ptr(&apple_aop_awcs_pm_ops),
	},
	.probe = apple_aop_awcs_probe,
	.remove = apple_aop_awcs_remove,
};
module_platform_driver(apple_aop_awcs_driver);

MODULE_AUTHOR("N0mad <39080654+n0mahd@users.noreply.github.com>");
MODULE_DESCRIPTION("Apple AOP Wireless Charging Support (AWCS / Pencil 2) driver");
MODULE_LICENSE("GPL");

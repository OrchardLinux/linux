// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2026 Orchard Linux Contributors
 */

#include <linux/build_bug.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/jiffies.h>
#include <linux/netdevice.h>
#include <linux/rtnetlink.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <defs.h>

#include "awdl.h"
#include "bus.h"
#include "cfg80211.h"
#include "common.h"
#include "core.h"
#include "debug.h"
#include "feature.h"
#include "fweh.h"
#include "fwil.h"
#include "fwil_types.h"
#include "proto.h"

#define BRCMF_AWDL_DEFAULT_BSSCFG_IDX		3
#define BRCMF_AWDL_DEFAULT_IF_INDEX		2
#define BRCMF_AWDL_IF_WAIT_MS			3000
#define BRCMF_AWDL_IF_DEL_WAIT_MS		500

#define BRCMF_AWDL_IFCREATE_VER_3		3
#define BRCMF_AWDL_IFCREATE_TYPE_AWDL		2
#define BRCMF_AWDL_IFCREATE_FLAGS		0x1a

#define BRCMF_AWDL_CONFIG_DEFAULT		0x00000073
#define BRCMF_AWDL_AF_RSSI_DEFAULT		(-60)
#define BRCMF_AWDL_PRESENCE_MODE_DEFAULT	1

#define BRCMF_AWDL_SELF_METRIC_DEFAULT		60
#define BRCMF_AWDL_RSSI_CLOSE_SYNC		(-45)
#define BRCMF_AWDL_RSSI_PAD			5
#define BRCMF_AWDL_RSSI_EDGE_SYNC		(-55)
#define BRCMF_AWDL_RSSI_CLOSE_RANGE		(-50)
#define BRCMF_AWDL_RSSI_MID_RANGE		(-70)
#define BRCMF_AWDL_MAX_HIGH_MASTER_CLOSE	1
#define BRCMF_AWDL_MAX_HIGH_MASTER_MID		3
#define BRCMF_AWDL_MAX_TREE_DEPTH		4

#define BRCMF_AWDL_MASTER_CHANNEL_DEFAULT	6
#define BRCMF_AWDL_AW_PERIOD_DEFAULT		64
#define BRCMF_AWDL_AF_PERIOD_DEFAULT		110
#define BRCMF_AWDL_AW_EXT_LENGTH_DEFAULT	16
#define BRCMF_AWDL_AW_CMN_LENGTH_DEFAULT	16

#define BRCMF_AWDL_CHAN_SEQ_SLOTS		16
#define BRCMF_AWDL_CHAN_SEQ_STEP_COUNT		3
#define BRCMF_AWDL_CHAN_SEQ_FILL_NONE		0xffff

#define BRCMF_AWDL_EVT_REG_AW			BIT(0)
#define BRCMF_AWDL_EVT_REG_ROLE			BIT(1)
#define BRCMF_AWDL_EVT_REG_EVENT		BIT(2)

#define BRCMF_AWDL_AW_FLAG_END			BIT(0)

static const u8 brcmf_awdl_bssid[ETH_ALEN] = {
	0x00, 0x25, 0x00, 0xff, 0x94, 0x73
};

static const u8 brcmf_awdl_apple_oui[3] = {
	0x00, 0x17, 0xf2
};

static const u8 brcmf_awdl_default_chan_seq[BRCMF_AWDL_CHAN_SEQ_SLOTS] = {
	6, 6, 6, 6, 0, 0, 44, 44, 44, 44, 0, 0, 149, 149, 149, 149
};

struct brcmf_awdl_if_le {
	__le32 bsscfg_idx;
	__le32 enable;
	u8 bssid[ETH_ALEN];
	__le16 pad;
	__le32 reserved;
} __packed;

static_assert(sizeof(struct brcmf_awdl_if_le) == 20);

struct brcmf_awdl_iface_create_v3_le {
	__le16 ver;
	__le16 len;
	__le16 fixed_len;
	u8 iftype;
	u8 wlc_index;
	__le32 flags;
	u8 mac_addr[ETH_ALEN];
	u8 bssid[ETH_ALEN];
	u8 if_index;
	u8 pad[3];
} __packed;

static_assert(sizeof(struct brcmf_awdl_iface_create_v3_le) == 28);

struct brcmf_awdl_af_hdr {
	u8 da[ETH_ALEN];
	u8 category;
	u8 oui[3];
} __packed;

static_assert(sizeof(struct brcmf_awdl_af_hdr) == 10);

struct brcmf_awdl_election_tree_le {
	u8 flags;
	__le16 eid;
	__le32 self_metric;
	s8 close_sync;
	s8 rsvd0;
	s8 edge_sync;
	s8 close_range;
	s8 mid_range;
	u8 max_high_master_close;
	u8 max_high_master_mid;
	u8 max_tree_depth;
	u8 top_master[ETH_ALEN];
	__le32 top_master_metric;
	u8 cur_tree_depth;
	u8 rsvd1;
	u8 private_top_master[ETH_ALEN];
	u8 reserved[9];
} __packed;

static_assert(sizeof(struct brcmf_awdl_election_tree_le) == 42);

struct brcmf_awdl_sync_params_le {
	u8 type;
	__le16 len;
	u8 rsvd0[3];
	u8 mst_channel;
	u8 rsvd1;
	__le16 aw_period;
	__le16 action_frame_period;
	__le16 rsvd2;
	__le16 aw_ext_length;
	__le16 aw_cmn_length;
	__le16 rsvd3;
	u8 min_ext;
	u8 max_ext_multi;
	u8 max_ext_uni;
	u8 max_ext_af;
	u8 rsvd4[6];
	u8 presence_mode;
	u8 rsvd5;
	__le16 aw_counter;
	__le16 rsvd6;
} __packed;

static_assert(sizeof(struct brcmf_awdl_sync_params_le) == 36);

struct brcmf_awdl_extcounts {
	u8 min_ext;
	u8 max_ext_multi;
	u8 max_ext_uni;
	u8 max_ext_af;
} __packed;

static_assert(sizeof(struct brcmf_awdl_extcounts) == 4);

struct brcmf_awdl_chan_seq_simple {
	u8 count_m1;
	u8 encoding;
	u8 dup_count;
	u8 step_count;
	__le16 fill_chan;
	u8 channels[BRCMF_AWDL_CHAN_SEQ_SLOTS];
} __packed;

static_assert(sizeof(struct brcmf_awdl_chan_seq_simple) == 22);

struct brcmf_awdl_aw_event_le {
	__le32 fw_time;
	u8 master[ETH_ALEN];
	__le16 aw_counter;
	u8 ext_count;
	u8 role;
	u8 flags;
	__le16 chanspec;
	s8 rssi;
	__le32 rx_bcn_count;
	__le32 tsf_drift;
	__le16 reserved;
} __packed;

static_assert(sizeof(struct brcmf_awdl_aw_event_le) == 28);

static const char *brcmf_awdl_aw_role_str(u8 role)
{
	switch (role) {
	case 0:
		return "master";
	case 1:
		return "slave";
	case 2:
		return "ne_master";
	default:
		return "unknown";
	}
}

static const char *brcmf_awdl_role_status_str(u32 status)
{
	switch (status) {
	case 0:
		return "slave";
	case 1:
		return "ne_master";
	case 2:
		return "master";
	default:
		return "unknown";
	}
}

static const char *brcmf_awdl_event_status_str(u32 status)
{
	switch (status) {
	case 0:
		return "scan";
	case 1:
		return "action_frame_rx";
	case 2:
		return "probe_resp_rx";
	case 3:
		return "phycal";
	case 9:
		return "peer_sync";
	case 0x13:
		return "dfsp_suspect";
	case 0x14:
		return "dfsp_resume";
	default:
		return "unknown";
	}
}

static int brcmf_awdl_notify_aw(struct brcmf_if *ifp,
				const struct brcmf_event_msg *evtmsg,
				void *data)
{
	struct brcmf_pub *drvr = ifp->drvr;
	const struct brcmf_awdl_aw_event_le *aw = data;

	if (evtmsg->datalen < sizeof(*aw)) {
		dev_dbg_ratelimited(drvr->bus_if->dev,
				    "awdl: AW event short payload (%u B)\n",
				    evtmsg->datalen);
		return 0;
	}

	dev_info_ratelimited(drvr->bus_if->dev,
			     "awdl: AW %s cnt=%u ext=%u role=%s chspec=0x%04x rssi=%d master=%pM bcn=%u\n",
			     (aw->flags & BRCMF_AWDL_AW_FLAG_END) ? "end" : "start",
			     le16_to_cpu(aw->aw_counter), aw->ext_count,
			     brcmf_awdl_aw_role_str(aw->role),
			     le16_to_cpu(aw->chanspec), aw->rssi,
			     aw->master, le32_to_cpu(aw->rx_bcn_count));
	return 0;
}

static int brcmf_awdl_notify_role(struct brcmf_if *ifp,
				  const struct brcmf_event_msg *evtmsg,
				  void *data)
{
	struct brcmf_pub *drvr = ifp->drvr;

	dev_info_ratelimited(drvr->bus_if->dev,
			     "awdl: role=%s (%u) reason=%u\n",
			     brcmf_awdl_role_status_str(evtmsg->status),
			     evtmsg->status, evtmsg->reason);
	return 0;
}

static int brcmf_awdl_notify_event(struct brcmf_if *ifp,
				   const struct brcmf_event_msg *evtmsg,
				   void *data)
{
	struct brcmf_pub *drvr = ifp->drvr;

	dev_info_ratelimited(drvr->bus_if->dev,
			     "awdl: event=%s (%u) reason=%u len=%u\n",
			     brcmf_awdl_event_status_str(evtmsg->status),
			     evtmsg->status, evtmsg->reason, evtmsg->datalen);
	return 0;
}

bool brcmf_awdl_is_active(struct brcmf_pub *drvr)
{
	struct brcmf_awdl_info *awdl;

	if (!drvr)
		return false;

	awdl = READ_ONCE(drvr->awdl);
	return awdl && READ_ONCE(awdl->active);
}

bool brcmf_awdl_is_awdl_if(const struct brcmf_if *ifp)
{
	struct brcmf_awdl_info *awdl;

	if (!ifp || !ifp->drvr)
		return false;

	awdl = READ_ONCE(ifp->drvr->awdl);
	if (!awdl)
		return false;

	return READ_ONCE(awdl->ifp) == ifp ||
	       (!ifp->vif && READ_ONCE(awdl->if_created) &&
		ifp->bsscfgidx == awdl->fw_bsscfgidx &&
		ifp->ifidx == awdl->fw_ifidx);
}

static int brcmf_netdev_awdl_open(struct net_device *ndev)
{
	struct brcmf_if *ifp = netdev_priv(ndev);
	struct brcmf_pub *drvr = ifp->drvr;
	struct brcmf_awdl_info *awdl = drvr->awdl;
	struct brcmf_if *pri_ifp;
	int err;

	if (drvr->bus_if->state != BRCMF_BUS_UP) {
		bphy_err(drvr, "awdl: bus is not ready\n");
		return -EAGAIN;
	}

	if (!awdl)
		return -ENODEV;

	pri_ifp = brcmf_get_ifp(drvr, 0);
	if (!pri_ifp || !pri_ifp->ndev)
		return -ENODEV;

	mutex_lock(&awdl->lock);

	WRITE_ONCE(awdl->active, true);
	awdl->awdl_on_pri = false;
	awdl->pm_saved = false;

	brcmf_set_mpc(pri_ifp, 0);

	if (!brcmf_fil_cmd_int_get(pri_ifp, BRCMF_C_GET_PM, &awdl->saved_pm))
		awdl->pm_saved = true;

	err = brcmf_fil_cmd_int_set(pri_ifp, BRCMF_C_SET_PM, PM_OFF);
	if (err)
		brcmf_dbg(INFO, "awdl: set PM_OFF failed (%d)\n", err);

	if (!netif_running(pri_ifp->ndev)) {
		err = brcmf_fil_cmd_int_set(pri_ifp, BRCMF_C_UP, 1);
		if (err) {
			bphy_err(drvr, "awdl: BRCMF_C_UP failed (%d)\n", err);
			goto fail_unlock;
		}
	}

	err = brcmf_fweh_activate_events(pri_ifp);
	if (err) {
		bphy_err(drvr, "awdl: activate events failed (%d)\n", err);
		goto fail_unlock;
	}

	err = brcmf_fil_iovar_int_set(ifp, "awdl_presencemode",
				      BRCMF_AWDL_PRESENCE_MODE_DEFAULT);
	if (err)
		brcmf_dbg(INFO, "awdl: set awdl_presencemode failed (%d)\n",
			  err);

	err = brcmf_fil_iovar_int_set(ifp, "awdl", 1);
	if (err) {
		brcmf_dbg(INFO, "awdl: set awdl=1 on ifidx %d failed (%d), trying primary\n",
			  ifp->ifidx, err);
		err = brcmf_fil_iovar_int_set(pri_ifp, "awdl", 1);
		if (err) {
			bphy_err(drvr, "awdl: set awdl=1 failed (%d)\n", err);
			goto fail_unlock;
		}
		awdl->awdl_on_pri = true;
	}

	err = brcmf_fil_iovar_int_set(ifp, "awdl_aftxmode", 0);
	if (err)
		brcmf_dbg(INFO, "awdl: set awdl_aftxmode=0 failed (%d)\n", err);

	brcmf_net_setcarrier(ifp, true);
	mutex_unlock(&awdl->lock);
	return 0;

fail_unlock:
	WRITE_ONCE(awdl->active, false);
	if (awdl->pm_saved) {
		brcmf_fil_cmd_int_set(pri_ifp, BRCMF_C_SET_PM, awdl->saved_pm);
		awdl->pm_saved = false;
	}
	if (!brcmf_is_apmode_operating(drvr->wiphy))
		brcmf_set_mpc(pri_ifp, 1);
	mutex_unlock(&awdl->lock);
	return err;
}

static int brcmf_netdev_awdl_stop(struct net_device *ndev)
{
	struct brcmf_if *ifp = netdev_priv(ndev);
	struct brcmf_pub *drvr = ifp->drvr;
	struct brcmf_awdl_info *awdl = drvr->awdl;
	struct brcmf_if *pri_ifp = brcmf_get_ifp(drvr, 0);
	struct brcmf_if *target;
	int err;

	brcmf_net_setcarrier(ifp, false);

	if (!awdl)
		return 0;

	mutex_lock(&awdl->lock);
	if (READ_ONCE(awdl->active)) {
		if (drvr->bus_if->state == BRCMF_BUS_UP) {
			target = (awdl->awdl_on_pri && pri_ifp) ? pri_ifp : ifp;
			err = brcmf_fil_iovar_int_set(target, "awdl", 0);
			if (err)
				brcmf_dbg(INFO, "awdl: set awdl=0 failed (%d)\n",
					  err);

			if (awdl->pm_saved && pri_ifp)
				brcmf_fil_cmd_int_set(pri_ifp, BRCMF_C_SET_PM,
						      awdl->saved_pm);
		}

		WRITE_ONCE(awdl->active, false);
		awdl->awdl_on_pri = false;
		awdl->pm_saved = false;

		if (drvr->bus_if->state == BRCMF_BUS_UP && pri_ifp) {
			if (!brcmf_is_apmode_operating(drvr->wiphy))
				brcmf_set_mpc(pri_ifp, 1);
			brcmf_fweh_activate_events(pri_ifp);
		}
	}
	mutex_unlock(&awdl->lock);
	return 0;
}

static const struct net_device_ops brcmf_netdev_ops_awdl = {
	.ndo_open = brcmf_netdev_awdl_open,
	.ndo_stop = brcmf_netdev_awdl_stop,
	.ndo_start_xmit = brcmf_netdev_start_xmit,
	.ndo_set_mac_address = brcmf_netdev_set_mac_address,
};

bool brcmf_awdl_handle_if_event(struct brcmf_pub *drvr,
				const struct brcmf_event_msg *emsg,
				const struct brcmf_if_event *ifevent)
{
	struct brcmf_awdl_info *awdl;
	unsigned long flags;
	bool handled = false;

	if (!drvr || (ifevent->ifidx == 0 && ifevent->bsscfgidx == 0))
		return false;

	awdl = READ_ONCE(drvr->awdl);
	if (!awdl)
		return false;

	spin_lock_irqsave(&awdl->if_event_lock, flags);
	if (ifevent->action == BRCMF_E_IF_ADD && awdl->if_creating) {
		awdl->fw_ifidx = ifevent->ifidx;
		awdl->fw_bsscfgidx = ifevent->bsscfgidx;
		awdl->fw_role = ifevent->role;
		awdl->fw_flags = ifevent->flags;
		strscpy(awdl->fw_ifname, emsg->ifname, sizeof(awdl->fw_ifname));
		awdl->if_created = true;
		awdl->if_creating = false;
		complete(&awdl->if_event_comp);
		handled = true;
	} else if (ifevent->action == BRCMF_E_IF_DEL &&
		   (awdl->if_destroying || awdl->ifp) &&
		   ifevent->bsscfgidx == awdl->fw_bsscfgidx &&
		   ifevent->ifidx == awdl->fw_ifidx) {
		complete(&awdl->if_del_comp);
		handled = true;
	} else if (ifevent->action == BRCMF_E_IF_CHANGE &&
		   awdl->ifp &&
		   ifevent->bsscfgidx == awdl->fw_bsscfgidx &&
		   ifevent->ifidx == awdl->fw_ifidx) {
		handled = true;
	}
	spin_unlock_irqrestore(&awdl->if_event_lock, flags);

	return handled;
}

static int brcmf_awdl_create_fw_if(struct brcmf_awdl_info *awdl,
				   struct brcmf_if *pri_ifp)
{
	struct brcmf_pub *drvr = awdl->drvr;
	struct brcmf_awdl_if_le awdl_if = {};
	struct brcmf_awdl_iface_create_v3_le iface_v3 = {};
	unsigned long flags;
	unsigned long rem;
	int err;

	spin_lock_irqsave(&awdl->if_event_lock, flags);
	awdl->if_creating = true;
	awdl->if_created = false;
	reinit_completion(&awdl->if_event_comp);
	spin_unlock_irqrestore(&awdl->if_event_lock, flags);

	awdl_if.bsscfg_idx = cpu_to_le32(BRCMF_AWDL_DEFAULT_BSSCFG_IDX);
	awdl_if.enable = cpu_to_le32(1);
	memcpy(awdl_if.bssid, brcmf_awdl_bssid, ETH_ALEN);

	err = brcmf_fil_iovar_data_set(pri_ifp, "awdl_if", &awdl_if,
				       sizeof(awdl_if));
	if (err) {
		brcmf_dbg(INFO, "awdl_if failed (%d), falling back to interface_create v3\n",
			  err);
		iface_v3.ver = cpu_to_le16(BRCMF_AWDL_IFCREATE_VER_3);
		iface_v3.len = cpu_to_le16(sizeof(iface_v3));
		iface_v3.fixed_len = cpu_to_le16(sizeof(iface_v3));
		iface_v3.iftype = BRCMF_AWDL_IFCREATE_TYPE_AWDL;
		iface_v3.flags = cpu_to_le32(BRCMF_AWDL_IFCREATE_FLAGS);
		memcpy(iface_v3.mac_addr, awdl->mac_addr, ETH_ALEN);
		memcpy(iface_v3.bssid, brcmf_awdl_bssid, ETH_ALEN);
		iface_v3.if_index = BRCMF_AWDL_DEFAULT_IF_INDEX;

		err = brcmf_fil_iovar_data_get(pri_ifp, "interface_create",
					       &iface_v3, sizeof(iface_v3));
		if (err) {
			bphy_err(drvr, "awdl: interface_create v3 failed (%d)\n",
				 err);
			goto fail_clear;
		}
		awdl->used_if_create = true;
	}

	rem = wait_for_completion_timeout(&awdl->if_event_comp,
					  msecs_to_jiffies(BRCMF_AWDL_IF_WAIT_MS));

	spin_lock_irqsave(&awdl->if_event_lock, flags);
	awdl->if_creating = false;
	spin_unlock_irqrestore(&awdl->if_event_lock, flags);

	if (!rem || !awdl->if_created) {
		bphy_err(drvr, "awdl: timed out waiting for BRCMF_E_IF_ADD\n");
		return -ETIMEDOUT;
	}

	if (awdl->fw_ifidx == 0 && awdl->fw_bsscfgidx == 0) {
		bphy_err(drvr, "awdl: refusing primary interface indices\n");
		awdl->if_created = false;
		return -EINVAL;
	}

	brcmf_dbg(INFO, "awdl: fw interface created ifidx=%u bsscfgidx=%u role=%u ifname=%s\n",
		  awdl->fw_ifidx, awdl->fw_bsscfgidx, awdl->fw_role,
		  awdl->fw_ifname);
	return 0;

fail_clear:
	spin_lock_irqsave(&awdl->if_event_lock, flags);
	awdl->if_creating = false;
	spin_unlock_irqrestore(&awdl->if_event_lock, flags);
	return err;
}

static void brcmf_awdl_destroy_fw_if(struct brcmf_awdl_info *awdl)
{
	struct brcmf_pub *drvr = awdl->drvr;
	struct brcmf_awdl_if_le awdl_if = {};
	struct brcmf_if *target_ifp;
	unsigned long flags;
	int err;

	if (!awdl->if_created || drvr->bus_if->state != BRCMF_BUS_UP)
		return;

	target_ifp = awdl->ifp ? awdl->ifp : brcmf_get_ifp(drvr, 0);
	if (!target_ifp)
		return;

	spin_lock_irqsave(&awdl->if_event_lock, flags);
	awdl->if_destroying = true;
	reinit_completion(&awdl->if_del_comp);
	spin_unlock_irqrestore(&awdl->if_event_lock, flags);

	if (awdl->used_if_create) {
		if (!awdl->ifp) {
			err = -ENODEV;
		} else {
			err = brcmf_fil_iovar_data_set(awdl->ifp,
						       "interface_remove",
						       NULL, 0);
		}
	} else {
		awdl_if.bsscfg_idx = cpu_to_le32(awdl->fw_bsscfgidx);
		awdl_if.enable = cpu_to_le32(0);
		err = brcmf_fil_iovar_data_set(target_ifp, "awdl_if", &awdl_if,
					       sizeof(awdl_if));
	}

	if (err)
		brcmf_dbg(INFO, "awdl: firmware interface teardown returned %d\n",
			  err);
	else
		wait_for_completion_timeout(&awdl->if_del_comp,
					    msecs_to_jiffies(BRCMF_AWDL_IF_DEL_WAIT_MS));

	spin_lock_irqsave(&awdl->if_event_lock, flags);
	awdl->if_destroying = false;
	awdl->if_created = false;
	spin_unlock_irqrestore(&awdl->if_event_lock, flags);
}

static int brcmf_awdl_configure_params(struct brcmf_awdl_info *awdl)
{
	struct brcmf_if *ifp = awdl->ifp;
	struct brcmf_pub *drvr = awdl->drvr;
	struct brcmf_awdl_af_hdr af_hdr = {};
	struct brcmf_awdl_election_tree_le tree = {};
	struct brcmf_awdl_sync_params_le sync = {};
	struct brcmf_awdl_extcounts ext = {
		.min_ext = 0,
		.max_ext_multi = 3,
		.max_ext_uni = 3,
		.max_ext_af = 3,
	};
	struct brcmf_awdl_chan_seq_simple cseq = {};
	int err;

	err = brcmf_c_set_cur_etheraddr(ifp, awdl->mac_addr);
	if (err)
		return err;

	eth_broadcast_addr(af_hdr.da);
	af_hdr.category = WLAN_CATEGORY_VENDOR_SPECIFIC;
	memcpy(af_hdr.oui, brcmf_awdl_apple_oui, sizeof(af_hdr.oui));
	err = brcmf_fil_iovar_data_set(ifp, "awdl_af_hdr", &af_hdr,
				       sizeof(af_hdr));
	if (err) {
		bphy_err(drvr, "awdl: set awdl_af_hdr failed (%d)\n", err);
		return err;
	}

	err = brcmf_fil_iovar_int_set(ifp, "awdl_config",
				      BRCMF_AWDL_CONFIG_DEFAULT);
	if (err) {
		bphy_err(drvr, "awdl: set awdl_config failed (%d)\n", err);
		return err;
	}

	err = brcmf_fil_iovar_int_set(ifp, "awdl_af_rssi",
				      (u32)(s32)BRCMF_AWDL_AF_RSSI_DEFAULT);
	if (err) {
		bphy_err(drvr, "awdl: set awdl_af_rssi failed (%d)\n", err);
		return err;
	}

	tree.self_metric = cpu_to_le32(BRCMF_AWDL_SELF_METRIC_DEFAULT);
	tree.close_sync = BRCMF_AWDL_RSSI_CLOSE_SYNC;
	tree.rsvd0 = BRCMF_AWDL_RSSI_PAD;
	tree.edge_sync = BRCMF_AWDL_RSSI_EDGE_SYNC;
	tree.close_range = BRCMF_AWDL_RSSI_CLOSE_RANGE;
	tree.mid_range = BRCMF_AWDL_RSSI_MID_RANGE;
	tree.max_high_master_close = BRCMF_AWDL_MAX_HIGH_MASTER_CLOSE;
	tree.max_high_master_mid = BRCMF_AWDL_MAX_HIGH_MASTER_MID;
	tree.max_tree_depth = BRCMF_AWDL_MAX_TREE_DEPTH;
	memcpy(tree.top_master, awdl->mac_addr, ETH_ALEN);
	tree.top_master_metric = cpu_to_le32(BRCMF_AWDL_SELF_METRIC_DEFAULT);

	err = brcmf_fil_iovar_data_set(ifp, "awdl_election_tree", &tree,
				       sizeof(tree));
	if (err) {
		bphy_err(drvr, "awdl: set awdl_election_tree failed (%d)\n",
			 err);
		return err;
	}

	sync.len = cpu_to_le16(sizeof(sync));
	sync.mst_channel = BRCMF_AWDL_MASTER_CHANNEL_DEFAULT;
	sync.aw_period = cpu_to_le16(BRCMF_AWDL_AW_PERIOD_DEFAULT);
	sync.action_frame_period = cpu_to_le16(BRCMF_AWDL_AF_PERIOD_DEFAULT);
	sync.aw_ext_length = cpu_to_le16(BRCMF_AWDL_AW_EXT_LENGTH_DEFAULT);
	sync.aw_cmn_length = cpu_to_le16(BRCMF_AWDL_AW_CMN_LENGTH_DEFAULT);
	sync.min_ext = ext.min_ext;
	sync.max_ext_multi = ext.max_ext_multi;
	sync.max_ext_uni = ext.max_ext_uni;
	sync.max_ext_af = ext.max_ext_af;
	sync.presence_mode = BRCMF_AWDL_PRESENCE_MODE_DEFAULT;

	err = brcmf_fil_iovar_data_set(ifp, "awdl_sync_params", &sync,
				       sizeof(sync));
	if (err) {
		bphy_err(drvr, "awdl: set awdl_sync_params failed (%d)\n", err);
		return err;
	}

	err = brcmf_fil_iovar_data_set(ifp, "awdl_extcounts", &ext,
				       sizeof(ext));
	if (err) {
		bphy_err(drvr, "awdl: set awdl_extcounts failed (%d)\n", err);
		return err;
	}

	cseq.count_m1 = BRCMF_AWDL_CHAN_SEQ_SLOTS - 1;
	cseq.encoding = 0;
	cseq.dup_count = 0;
	cseq.step_count = BRCMF_AWDL_CHAN_SEQ_STEP_COUNT;
	cseq.fill_chan = cpu_to_le16(BRCMF_AWDL_CHAN_SEQ_FILL_NONE);
	memcpy(cseq.channels, brcmf_awdl_default_chan_seq,
	       sizeof(cseq.channels));

	err = brcmf_fil_iovar_data_set(ifp, "awdl_chan_seq", &cseq,
				       sizeof(cseq));
	if (err) {
		bphy_err(drvr, "awdl: set awdl_chan_seq failed (%d)\n", err);
		return err;
	}

	err = brcmf_fil_iovar_int_set(ifp, "awdl_presencemode",
				      BRCMF_AWDL_PRESENCE_MODE_DEFAULT);
	if (err) {
		bphy_err(drvr, "awdl: set awdl_presencemode failed (%d)\n",
			 err);
		return err;
	}

	return 0;
}

static int brcmf_awdl_register_events(struct brcmf_awdl_info *awdl,
				      struct brcmf_if *pri_ifp)
{
	struct brcmf_pub *drvr = awdl->drvr;
	int err;

	err = brcmf_fweh_register(drvr, BRCMF_E_AWDL_AW,
				  brcmf_awdl_notify_aw);
	if (err)
		return err;
	awdl->events_registered |= BRCMF_AWDL_EVT_REG_AW;

	err = brcmf_fweh_register(drvr, BRCMF_E_AWDL_ROLE,
				  brcmf_awdl_notify_role);
	if (err)
		return err;
	awdl->events_registered |= BRCMF_AWDL_EVT_REG_ROLE;

	err = brcmf_fweh_register(drvr, BRCMF_E_AWDL_EVENT,
				  brcmf_awdl_notify_event);
	if (err)
		return err;
	awdl->events_registered |= BRCMF_AWDL_EVT_REG_EVENT;

	return brcmf_fweh_activate_events(pri_ifp);
}

static void brcmf_awdl_unregister_events(struct brcmf_awdl_info *awdl)
{
	struct brcmf_pub *drvr = awdl->drvr;
	struct brcmf_if *pri_ifp;

	if (!drvr->fweh)
		return;

	if (awdl->events_registered & BRCMF_AWDL_EVT_REG_EVENT)
		brcmf_fweh_unregister(drvr, BRCMF_E_AWDL_EVENT);
	if (awdl->events_registered & BRCMF_AWDL_EVT_REG_ROLE)
		brcmf_fweh_unregister(drvr, BRCMF_E_AWDL_ROLE);
	if (awdl->events_registered & BRCMF_AWDL_EVT_REG_AW)
		brcmf_fweh_unregister(drvr, BRCMF_E_AWDL_AW);
	awdl->events_registered = 0;

	if (drvr->bus_if->state == BRCMF_BUS_UP) {
		pri_ifp = brcmf_get_ifp(drvr, 0);
		if (pri_ifp)
			brcmf_fweh_activate_events(pri_ifp);
	}
}

int brcmf_awdl_attach(struct brcmf_pub *drvr)
{
	struct brcmf_awdl_info *awdl;
	struct brcmf_if *pri_ifp;
	struct brcmf_if *ifp;
	int err;

	if (!drvr || drvr->awdl)
		return 0;

	pri_ifp = brcmf_get_ifp(drvr, 0);
	if (!pri_ifp)
		return 0;

	/* awdl_enable (default 0) is a temporary Draft-PR experimental gate
	 * while awdl=1 activation is stabilized; it will be removed before
	 * Ready so AWDL is purely BRCMF_FEAT_AWDL-driven.
	 */
	if (!drvr->settings->awdl_enable ||
	    !brcmf_feat_is_enabled(pri_ifp, BRCMF_FEAT_AWDL))
		return 0;

	awdl = kzalloc_obj(*awdl);
	if (!awdl)
		return -ENOMEM;

	awdl->drvr = drvr;
	mutex_init(&awdl->lock);
	spin_lock_init(&awdl->if_event_lock);
	init_completion(&awdl->if_event_comp);
	init_completion(&awdl->if_del_comp);
	eth_random_addr(awdl->mac_addr);

	WRITE_ONCE(drvr->awdl, awdl);

	err = brcmf_awdl_create_fw_if(awdl, pri_ifp);
	if (err)
		goto fail;

	ifp = brcmf_add_if(drvr, awdl->fw_bsscfgidx, awdl->fw_ifidx, false,
			   "awdl%d", awdl->mac_addr);
	if (IS_ERR(ifp)) {
		err = PTR_ERR(ifp);
		goto fail;
	}
	WRITE_ONCE(awdl->ifp, ifp);

	brcmf_proto_add_if(drvr, ifp);
	brcmf_proto_configure_addr_mode(drvr, ifp->ifidx, ADDR_DIRECT);

	err = brcmf_awdl_configure_params(awdl);
	if (err)
		goto fail;

	err = brcmf_awdl_register_events(awdl, pri_ifp);
	if (err)
		goto fail;

	err = brcmf_net_awdl_attach(ifp, &brcmf_netdev_ops_awdl);
	if (err)
		goto fail;

	brcmf_info("awdl: registered %s (ifidx=%d bsscfgidx=%d mac=%pM)\n",
		   ifp->ndev->name, ifp->ifidx, ifp->bsscfgidx,
		   awdl->mac_addr);
	return 0;

fail:
	bphy_err(drvr, "awdl: attach failed (%d), leaving primary interface active\n",
		 err);
	brcmf_awdl_detach(drvr);
	return err;
}

void brcmf_awdl_detach(struct brcmf_pub *drvr)
{
	struct brcmf_awdl_info *awdl;
	struct brcmf_if *ifp;

	if (!drvr || !drvr->awdl)
		return;

	awdl = drvr->awdl;
	ifp = awdl->ifp;

	if (ifp && ifp->ndev && ifp->ndev->reg_state == NETREG_REGISTERED) {
		rtnl_lock();
		dev_close(ifp->ndev);
		rtnl_unlock();
	}

	brcmf_awdl_destroy_fw_if(awdl);
	brcmf_awdl_unregister_events(awdl);

	if (ifp) {
		brcmf_remove_interface(ifp, false);
		WRITE_ONCE(awdl->ifp, NULL);
	}

	WRITE_ONCE(drvr->awdl, NULL);
	if (drvr->fweh && drvr->fweh->event_work.func)
		flush_work(&drvr->fweh->event_work);
	kfree(awdl);
}

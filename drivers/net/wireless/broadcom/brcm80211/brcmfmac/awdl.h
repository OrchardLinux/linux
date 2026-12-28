/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2026 Orchard Linux Contributors
 */

#ifndef BRCMFMAC_AWDL_H
#define BRCMFMAC_AWDL_H

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/if.h>
#include <linux/if_ether.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct brcmf_pub;
struct brcmf_if;
struct brcmf_event_msg;
struct brcmf_if_event;
struct sk_buff;

#define BRCMF_AWDL_MAX_PEERS			8
#define BRCMF_AWDL_DATA_ENCAP_LEN		16

enum brcmf_awdl_peer_state {
	BRCMF_AWDL_PEER_UNUSED = 0,
	BRCMF_AWDL_PEER_PENDING_ADD,
	BRCMF_AWDL_PEER_ACTIVE,
};

struct brcmf_awdl_peer {
	u8 addr[ETH_ALEN];
	u8 state;
};

/**
 * struct brcmf_awdl_info - Apple AWDL virtual interface state.
 *
 * @drvr: parent driver instance.
 * @ifp: AWDL virtual interface object.
 * @lock: serializes AWDL lifecycle and firmware state transitions.
 * @if_event_lock: protects BRCMF_E_IF handoff fields.
 * @if_event_comp: signals BRCMF_E_IF_ADD capture during attach.
 * @if_del_comp: signals BRCMF_E_IF_DEL capture during detach.
 * @peer_lock: protects @peers table.
 * @peers: fixed-size table of discovered AWDL peers.
 * @peer_work: worker programming newly discovered peers into firmware.
 * @tx_seqno: 12-bit sequence counter for outbound AWDL data frames.
 * @mac_addr: locally-administered unicast MAC address for awdl0.
 * @fw_ifname: firmware-reported interface name (e.g. wl0.3).
 * @fw_ifidx: firmware-assigned interface index.
 * @fw_bsscfgidx: firmware-assigned bsscfg index.
 * @fw_role: firmware-reported interface role.
 * @fw_flags: firmware-reported interface event flags.
 * @if_creating: true while awaiting BRCMF_E_IF_ADD for AWDL creation.
 * @if_created: true once firmware confirmed AWDL interface creation.
 * @if_destroying: true while tearing down firmware AWDL interface.
 * @used_if_create: true if interface_create v3 was used instead of awdl_if.
 * @active: true while awdl0 is open and firmware AWDL sync is active.
 * @awdl_on_pri: true if awdl=1 was enabled via the primary interface fallback.
 * @pm_saved: true if @saved_pm holds a valid pre-AWDL PM setting.
 * @saved_pm: primary interface PM mode saved prior to AWDL activation.
 * @events_registered: bitmask of registered AWDL fweh event handlers.
 */
struct brcmf_awdl_info {
	struct brcmf_pub *drvr;
	struct brcmf_if *ifp;
	struct mutex lock; /* serializes AWDL lifecycle transitions */
	spinlock_t if_event_lock; /* protects BRCMF_E_IF handoff fields */
	struct completion if_event_comp;
	struct completion if_del_comp;
	spinlock_t peer_lock; /* protects peers table */
	struct brcmf_awdl_peer peers[BRCMF_AWDL_MAX_PEERS];
	struct work_struct peer_work;
	atomic_t tx_seqno;
	u8 mac_addr[ETH_ALEN];
	char fw_ifname[IFNAMSIZ];
	u8 fw_ifidx;
	u8 fw_bsscfgidx;
	u8 fw_role;
	u8 fw_flags;
	bool if_creating;
	bool if_created;
	bool if_destroying;
	bool used_if_create;
	bool active;
	bool awdl_on_pri;
	bool pm_saved;
	u32 saved_pm;
	u8 events_registered;
};

int brcmf_awdl_attach(struct brcmf_pub *drvr);
void brcmf_awdl_detach(struct brcmf_pub *drvr);
bool brcmf_awdl_is_active(struct brcmf_pub *drvr);
bool brcmf_awdl_is_awdl_if(const struct brcmf_if *ifp);
bool brcmf_awdl_handle_if_event(struct brcmf_pub *drvr,
				const struct brcmf_event_msg *emsg,
				const struct brcmf_if_event *ifevent);
void brcmf_awdl_rx_decap(struct sk_buff *skb);

#endif /* BRCMFMAC_AWDL_H */

/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __MACSMC_CCG2_H
#define __MACSMC_CCG2_H

#include <linux/swab.h>
#include <linux/usb/pd.h>

/* A hard reset can deliver the new PDO0 menu before VBUS returns.
 * Track only the ordering seen on D211. No selection crosses an edge.
 */
enum ccg2_recovery {
	CCG2_IDLE,
	CCG2_BOOT,
	CCG2_TYPE_C,
	CCG2_HARD_RESET,
	CCG2_VBUS_OFF,
	CCG2_TYPE_C_OFF,
	CCG2_MENU_OFF,
};

/* A menu describes the source, not a grant. Indices in notifications start
 * at zero. Keep an explicit validity flag so that 0 never selects a PDO
 * just because the driver loaded after the cable was inserted.
 */
struct ccg2_events {
	/* Lifetime counts survive unplug so a failed attach can be diagnosed. */
	u32 vbus_events;
	u32 boots;
	u32 resets;
	u32 menus;
	u32 selections;
	u32 generation;
	enum ccg2_recovery recovery;
	u8 count;
	u8 index;
	bool selected;
	bool vbus_off; /* A witnessed loss needs a new VBUS-on notification. */
};

/* D1PM holds one little-endian voltage/current pair per menu slot. */
struct ccg2_profile {
	__le16 mv;
	__le16 ma;
};

struct ccg2_menu {
	u32 pdo[PDO_MAX_OBJECTS];
	struct ccg2_profile profile[PDO_MAX_OBJECTS];
	u32 online;
	u32 controller; /* D1ST, native order */
	u32 status; /* D1SS in firmware RAM order, as in the iOS diagnostic */
	u8 type;
	u8 count;
	u8 index;
};

/* For the verified key layout, the SMC reverses D1SS on the mailbox.
 * D1Cn has the native-order flag and D1PM is a byte array.
 */
static inline u32 ccg2_status_from_smc(u32 raw)
{
	return swab32(raw);
}

static inline void ccg2_forget(struct ccg2_events *e)
{
	e->generation++;
	e->recovery = CCG2_IDLE;
	e->count = 0;
	e->index = 0;
	e->selected = false;
}

/* No SMC command may run from its notifier. */
static inline void ccg2_notify(struct ccg2_events *e, u32 event)
{
	enum ccg2_recovery prev = e->recovery;
	u32 group = event & 0xffffff00;
	u8 arg = event;

	switch (group) {
	case 0x71010100: /* Port 1 VBUS */
		e->vbus_events++;
		ccg2_forget(e);
		if (!arg && prev == CCG2_HARD_RESET)
			e->recovery = CCG2_VBUS_OFF;
		else if (arg == 1 && prev == CCG2_MENU_OFF)
			e->count = 1;
		e->vbus_off = arg != 1;
		break;
	case 0x71040200: /* Port controller boot */
		e->boots++;
		ccg2_forget(e);
		if (!arg && !e->vbus_off)
			e->recovery = CCG2_BOOT;
		break;
	case 0x71040300: /* PD hard reset */
		e->resets++;
		ccg2_forget(e);
		if (!arg && prev == CCG2_TYPE_C)
			e->recovery = CCG2_HARD_RESET;
		break;
	case 0x71040400: /* Type-C current change */
		ccg2_forget(e);
		if (!arg && prev == CCG2_BOOT)
			e->recovery = CCG2_TYPE_C;
		else if (!arg && (prev == CCG2_VBUS_OFF || prev == CCG2_TYPE_C_OFF))
			e->recovery = CCG2_TYPE_C_OFF;
		break;
	case 0x71060000: /* Ordinary arrival may precede the selection. */
		if (arg || e->selected)
			ccg2_forget(e);
		break;
	case 0x71010000: /* External power status */
	case 0x71040600: /* Capabilities changed */
		ccg2_forget(e);
		break;
	case 0x71040500: /* New menu, including a repeated one of the same size */
		e->menus++;
		ccg2_forget(e);
		if (!e->vbus_off && arg <= PDO_MAX_OBJECTS)
			e->count = arg;
		else if (arg == 1 && (prev == CCG2_TYPE_C_OFF || prev == CCG2_MENU_OFF))
			e->recovery = CCG2_MENU_OFF;
		break;
	case 0x71040900: /* Controller selection */
		e->selections++;
		if (arg >= e->count) {
			ccg2_forget(e);
			break;
		}
		e->generation++;
		e->recovery = CCG2_IDLE;
		e->selected = true;
		e->index = arg;
		break;
	case 0x710a0100: /* Charger reports a port 1 contract change */
		if (!e->selected || arg != e->index)
			ccg2_forget(e);
		else
			e->generation++;
		break;
	default:
		/* Unknown controller transitions cannot preserve a match. */
		if ((event & 0xffff0000) == 0x71040000 ||
		    (event & 0xffff0000) == 0x71060000 ||
		    (event & 0xffff0000) == 0x71130000)
			ccg2_forget(e);
	}
}

/*
 * The input ADC returns truncated Q48.16 volts in 25 or 75 mV steps.
 * Reject both full scales because the result does not identify the range.
 * Zero denotes an unusable reading. Never use this to authorize a request.
 */
static inline u32 ccg2_input_mv(u64 raw)
{
	u32 mv;

	if (!raw || raw >= (255ULL * 75 << 16) / 1000)
		return 0;
	mv = (raw * 1000 + 32768) >> 16;
	if (mv == 255 * 25 || mv % (mv < 255 * 25 ? 25 : 75))
		return 0;
	if (raw != ((u64)mv << 16) / 1000)
		return 0;
	return mv;
}

/* Diagnostic cross-check only. None of these fields measures VBUS. */
static inline bool ccg2_matches(const struct ccg2_events *e, const struct ccg2_menu *m)
{
	unsigned int i;

	if (m->online != 1 || m->type != 2 || !e->selected || m->count > PDO_MAX_OBJECTS ||
	    e->count != m->count || m->index >= m->count || m->index != e->index)
		return false;

	/* D1ST bits 0, 1, 2 and 9 mean boot, attach, capabilities and
	 * matched request. Bits 16..23 carry the index, 24..27 the type.
	 * Only recognize the observed steady state. This excludes pending,
	 * deferred and fallback states as well as unverified extra flags.
	 */
	if (m->controller != (0x02000207U | ((u32)m->index << 16)))
		return false;

	/* D1SS bytes: menu valid, requested index, phase, confirmed index.
	 * Phase 1 is a pending request. Require phase 2 and agreement with D1PI.
	 */
	if ((m->status & 0xff) != 1 || (u8)(m->status >> 8) != m->index ||
	    (u8)(m->status >> 16) != 2 || (m->status >> 24) != m->index)
		return false;

	/* D1MV/MI/MP describe the most powerful offer. Compare the indexed
	 * menu instead. The SMC rounds D1PM current down to 10 mA in D1Cn.
	 */
	if (pdo_fixed_voltage(m->pdo[0]) != 5000)
		return false;
	for (i = 0; i < m->count; i++) {
		u32 pdo = m->pdo[i];
		u16 mv = le16_to_cpu(m->profile[i].mv);
		u16 ma = le16_to_cpu(m->profile[i].ma);

		if (pdo_type(pdo) != PDO_TYPE_FIXED || !pdo_fixed_current(pdo) ||
		    pdo_fixed_voltage(pdo) != mv || pdo_fixed_current(pdo) != ma / 10 * 10)
			return false;
		if (i && mv <= pdo_fixed_voltage(m->pdo[i - 1]))
			return false;
	}
	return true;
}

/* Diagnostic proximity only. Both independent input samples must be
 * within 5% of the selected nominal voltage. The window is a reporting
 * convention. It cannot establish PS_RDY, cable losses or current grant.
 */
static inline bool ccg2_input_near_profile(const struct ccg2_events *e,
					   const struct ccg2_menu *m, const u32 mv[2])
{
	u32 nominal, tolerance;

	if (!ccg2_matches(e, m))
		return false;
	nominal = pdo_fixed_voltage(m->pdo[m->index]);
	tolerance = nominal / 20;
	return mv[0] >= nominal - tolerance && mv[0] <= nominal + tolerance &&
	       mv[1] >= nominal - tolerance && mv[1] <= nominal + tolerance;
}

#endif

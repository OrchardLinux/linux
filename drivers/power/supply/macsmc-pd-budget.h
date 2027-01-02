/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __MACSMC_PD_BUDGET_H
#define __MACSMC_PD_BUDGET_H

#include "macsmc-ccg2.h"

/* Set opt_in only for the verified D211 / Mac and an explicit request.
 * route_verified covers the cable ID, orientation and CC switch readbacks.
 * ack_verified requires CH0R=0x10, CHI1=0 and a successful D1SX exchange.
 * Save generation at that exchange, then verify the menu and load across
 * the eight samples before taking the final event snapshot.
 */
struct macsmc_pd_budget_input {
	bool opt_in, route_verified, ack_verified, charging, health_good;
	u8 status, ack_before, ack_after;
	u32 generation, host_ma, source_ma, samples;
	u32 chis, ch0r, d1ar, d1ir, d1vr, d1sm, chi1;
	u64 vq0u[2], iq0u; /* SMC Q48.16 volts and amps */
	int soc, temp; /* percent and tenths of a degree Celsius */
};

static inline bool macsmc_pd_budget_valid(const struct ccg2_events *e,
					 const struct ccg2_menu *m,
					 const struct macsmc_pd_budget_input *s,
					 bool active)
{
	u64 max_iq = active ? (2400ULL << 16) / 1000 : (5ULL << 14);
	u32 limit = active ? 2400 : 1000;
	u32 mv[2];

	if (!s->opt_in || !s->route_verified || s->status != 0xa3 ||
	    !s->ack_verified || s->ack_before != 0xfc || s->ack_after ||
	    s->samples < 8 || !s->generation || s->generation != e->generation ||
	    e->vbus_off || s->host_ma || s->source_ma)
		return false;

	if (!s->charging || !s->health_good || s->soc < 10 || s->soc >= 80 ||
	    s->temp < 150 || s->temp >= 350)
		return false;

	if (s->chis != 1 || s->ch0r || s->d1ar != limit || s->d1ir != limit ||
	    s->chi1 != limit || s->d1vr != 5000 || s->d1sm != 5000 ||
	    !s->iq0u || s->iq0u > max_iq)
		return false;

	if (m->count != 1 || m->index || m->pdo[0] != 0x260190ff ||
	    le16_to_cpu(m->profile[0].ma) != 2550)
		return false;

	mv[0] = ccg2_input_mv(s->vq0u[0]);
	mv[1] = ccg2_input_mv(s->vq0u[1]);
	return ccg2_input_near_profile(e, m, mv);
}

/* A start proposal only. Zero declines, 2400 is the Lightning cap. */
static inline u32 macsmc_pd_budget_ma(const struct ccg2_events *e,
				     const struct ccg2_menu *m,
				     const struct macsmc_pd_budget_input *s)
{
	return macsmc_pd_budget_valid(e, m, s, false) ? 2400 : 0;
}

/* Keep the initial ACK evidence and generation. Recheck the physical
 * route, menu, two voltage samples, load and battery on every refresh.
 */
static inline bool macsmc_pd_budget_refresh(const struct ccg2_events *e,
					   const struct ccg2_menu *m,
					   const struct macsmc_pd_budget_input *s)
{
	return macsmc_pd_budget_valid(e, m, s, true);
}

#endif

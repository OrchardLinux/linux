/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MACSMC_PD_PORT_H
#define __MACSMC_PD_PORT_H
#include "macsmc-pd-budget.h"

struct apple_smc;
struct power_supply;

enum macsmc_pd_step {
	MACSMC_PD_CAPTURE, MACSMC_PD_START, MACSMC_PD_REFRESH, MACSMC_PD_RELEASE,
};

/* Acquire with the SMC device locked. Finish after restoring the route. */
struct power_supply *macsmc_pd_acquire(struct apple_smc *smc);
int macsmc_pd_finish(struct power_supply *ac);

/* Optional in-kernel D211 port owner. CAPTURE stamps the controller
 * generation just before D1SX. START requires active, acknowledged PDO0.
 * Refresh with live route readbacks, then RELEASE before resetting CCG2.
 * The acquire/finish pair holds the supply parent device lock.
 */
int macsmc_pd_session(struct power_supply *ac, struct apple_smc *smc,
		      struct macsmc_pd_budget_input *s, enum macsmc_pd_step step);
#endif

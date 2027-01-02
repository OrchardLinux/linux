/* SPDX-License-Identifier: GPL-2.0-only */
/* Supervised development window only. The controller monitor owns the
 * physical route and never programs voltage or charger current. The
 * Mac SMC supply driver owns the expiring current allowance.
 */
static struct power_supply *session_ac;
static struct macsmc_pd_budget_input request;
static struct {
	int capture, start, refresh, release;
	u32 samples, min_mv, max_ma, elapsed;
	u64 sum_mw;
} window = {
	.capture = -ECANCELED, .start = -ECANCELED, .refresh = -ECANCELED,
	.release = -ECANCELED, .min_mv = 0xffffffff,
};

static int __init check_live(struct i2c_client *c, int epoch)
{
	int ret = switch_state(c, 0x80, 1);

	if (ret || atomic_read(&notice_count) != epoch ||
	    (atomic_read(&probe_seen) & EV_CHANGE))
		return ret ?: -ESTALE;
	return 0;
}

static void __init monitor_input(struct i2c_client *c, struct apple_smc *smc,
				 struct power_supply *ac, int epoch)
{
	ktime_t start;
	int i;

	if (!budget || window.capture || acceptance.result || acceptance.write ||
	    acceptance.finish || acceptance.samples != 8 || check_live(c, epoch))
		return;
	request.route_verified = true;
	request.status = 0xa3;
	request.ack_verified = true;
	request.ack_before = acceptance.before;
	request.ack_after = acceptance.after;
	request.samples = acceptance.samples;
	start = ktime_get();
	window.start = macsmc_pd_session(ac, smc, &request, MACSMC_PD_START);
	if (window.start)
		return;
	for (i = 0; i < 80; i++) {
		u32 mv, ma;

		window.refresh = check_live(c, epoch);
		if (window.refresh || ktime_ms_delta(ktime_get(), start) >= 10000)
			break;
		msleep(100);
		window.refresh = check_live(c, epoch);
		if (window.refresh)
			break;
		window.refresh = macsmc_pd_session(ac, smc, &request, MACSMC_PD_REFRESH);
		if (window.refresh)
			break;
		mv = ccg2_input_mv(request.vq0u[1]);
		ma = (request.iq0u * 1000 + 32768) >> 16;
		window.min_mv = min(mv, window.min_mv);
		window.max_ma = max(ma, window.max_ma);
		window.sum_mw += (mv * ma + 500) / 1000;
		window.samples++;
	}
	window.elapsed = ktime_ms_delta(ktime_get(), start);
}

static void __init matched_session(struct i2c_client *c, struct apple_smc *smc,
				   struct controller_trial *r)
{
	struct power_supply *ac = session_ac;
	int epoch = atomic_read(&notice_count);

	if (budget) {
		request.opt_in = true;
		window.capture = macsmc_pd_session(ac, smc, &request, MACSMC_PD_CAPTURE);
		if (window.capture)
			return;
	}
	acceptance.result = check_accept(c, smc, r, epoch);
	if (!acceptance.result)
		acceptance.finish = verify_accept(c, smc, r);
	if (!budget)
		return;
	monitor_input(c, smc, ac, epoch);
	/* Even a failed acknowledgment can leave a pending reservation.
	 * Drop the reservation or active limit before stopping CCG2.
	 */
	window.release = macsmc_pd_session(ac, smc, &request, MACSMC_PD_RELEASE);
	if (window.release)
		pr_err("lightning-session: input release unconfirmed, unplug the cable\n");
}

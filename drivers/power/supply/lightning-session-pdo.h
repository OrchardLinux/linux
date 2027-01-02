/* SPDX-License-Identifier: GPL-2.0-only */
/* Validate the SMC's request for OS acknowledgment of PDO0. This
 * cannot request a higher voltage. Reread the menu after D1SX. On
 * any failure the caller reasserts reset, including a lost ACK reply.
 */
struct pd_accept {
	int result, write, finish;
	u8 before, after;
	u32 samples;
	struct supply_sample active;
};
static struct pd_accept acceptance = {
	.result = -ECANCELED, .write = -ECANCELED, .finish = -ECANCELED,
	.before = 0xff, .after = 0xff,
};

static bool __init matched_profile(const struct controller_trial *r)
{
	return rec.count == 1 && r->last_count == 1 && rec.index == 0 && rec.type == 2 &&
	       rec.pdo == 0x260190ff && rec.mv == 5000 && rec.ma == 2550 &&
	       r->observed == 0x02000207 && r->last_status == 0x01000200 &&
	       rec.menu_ms && rec.selected_ms >= rec.menu_ms && rec.online == 1 &&
	       rec.limit == 5000 && rec.status == 0xa3 &&
	       (!rec.dropped || rec.returned);
}

static bool __init near_five(u64 sample)
{
	return sample >= (19ULL << 14) && sample <= (21ULL << 14);
}

static int __init check_accept(struct i2c_client *c, struct apple_smc *smc,
			       struct controller_trial *r, int epoch)
{
	struct supply_sample hold = {};
	struct pd_accept *a = &acceptance;
	u32 cap;
	int ret;

	if (!ack || !enable || a->write != -ECANCELED || !gates.enabled ||
	    !gates.tested || !matched_profile(r) || rec.stable != 2 ||
	    !near_five(rec.sense[0]) || !near_five(rec.sense[1]) ||
	    rec.hold != 0x10 || rec.effective || rec.elapsed >= 3200 ||
	    atomic_read(&probe_seen) & EV_CHANGE)
		return -EINVAL;
	ret = supply_sample(smc, &hold);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(D1SM), &cap);
	if (ret)
		return ret;
	if (cap != 5000 || hold.online != 1 || hold.hold != 0x10 || hold.effective ||
	    hold.limit != 1000 || hold.advertised != 1000 || hold.target != 5000 ||
	    !near_five(hold.vin) || hold.iin > (5ULL << 14))
		return -ERANGE;
	ret = apple_smc_read_u8(smc, SMC_KEY(D1SX), &a->before);
	if (!ret)
		ret = switch_state(c, 0x80, 1);
	if (ret || a->before != 0xfc || atomic_read(&notice_count) != epoch)
		return ret ?: -ESTALE;

	a->write = apple_smc_write_u8(smc, SMC_KEY(D1SX), 0);
	if (a->write)
		return a->write;
	ret = apple_smc_read_u8(smc, SMC_KEY(D1SX), &a->after);
	if (ret || a->after)
		return ret ?: -EPROTO;
	return 0;
}

static int __init verify_accept(struct i2c_client *c, struct apple_smc *smc,
				struct controller_trial *r)
{
	struct pd_accept *a = &acceptance;
	unsigned int seen, i;
	int ret, epoch;

	if (a->result || a->write || a->after)
		return -EINVAL;
	epoch = atomic_read(&notice_count);
	for (i = 0; i < 8; i++) {
		msleep(50);
		seen = atomic_read(&probe_seen);
		if (epoch != atomic_read(&notice_count))
			return -ESTALE;
		if (seen & EV_CHANGE || atomic_read(&resets) > 1)
			return -ESTALE;
		ret = switch_state(c, 0x80, 1);
		if (!ret)
			ret = supply_sample(smc, &a->active);
		if (ret)
			return ret;
		if (!normal_supply(&a->active))
			return -ERANGE;
		rec.stable = 1;
		ret = sample_offer(smc, r);
		if (ret)
			return ret;
		if (!matched_profile(r) || rec.stable != 2 || epoch != atomic_read(&notice_count))
			return -ESTALE;
		a->samples++;
	}
	return 0;
}

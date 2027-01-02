/* SPDX-License-Identifier: GPL-2.0-only */
/* Supervised Mac observation. Do not send a reset request, a selection
 * or an acknowledgment. Stop on the second reset, a changed contact or
 * any offer outside the one fixed PDO seen on this source under iOS.
 */
struct pd_recovery {
	u32 reset_ms, menu_ms, selected_ms, elapsed, online, hold, effective;
	u32 pdo, mv, ma, limit, observed, raw, hard, index, type;
	u8 status, event, dropped, returned, edges, count, stable;
	u64 sense[2];
};
static struct pd_recovery rec;

static int __init controller_check(ktime_t begin)
{
	unsigned int seen = atomic_read(&probe_seen);

	rec.elapsed = ktime_ms_delta(ktime_get(), begin);
	if (rec.elapsed >= 3400)
		return -ETIMEDOUT;
	if ((seen & EV_CHANGE) || atomic_read(&resets) > 1)
		return -ECANCELED;
	if (rec.elapsed > 300 && !(seen & EV_BOOT))
		return -ENODEV;
	if (seen & EV_RESET) {
		if (!(seen & EV_ATTACH) || !(seen & EV_BOOT))
			return -EPROTO;
		if (!rec.hard) {
			rec.reset_ms = rec.elapsed;
			rec.hard = 1;
			rec.stable = 0;
		}
	}
	if ((seen & EV_LINK) && !rec.hard)
		return -ESTALE;
	if ((seen & EV_SELECTED) && !(seen & EV_MENU))
		return -EPROTO;
	if ((seen & EV_MENU) && !rec.menu_ms)
		rec.menu_ms = rec.elapsed;
	if ((seen & EV_SELECTED) && !rec.selected_ms)
		rec.selected_ms = rec.elapsed;
	return 0;
}

static int __init physical_path(struct i2c_client *c)
{
	u8 pair[2], value;
	int ret = read_switch(c, 1, 0x81, &value);

	if (!ret)
		ret = read_switch(c, 4, 0x80, &value);
	if (!ret)
		ret = read_switch(c, 7, 1, &value);
	if (!ret)
		ret = read_switch(c, 5, 0, &value);
	if (!ret)
		ret = cached_read(c, 0x0c, pair, 2);
	if (ret)
		return ret;
	rec.status = pair[0];
	rec.event = pair[1];
	if ((rec.event & ~1) || (rec.status != 0xa3 && rec.status != 0xa0))
		return -ESTALE;
	if (rec.event && ++rec.edges > 2)
		return -ESTALE;
	if (rec.status == 0xa0 || rec.event) {
		if (!rec.hard || rec.returned)
			return -ESTALE;
		rec.stable = 0;
	}
	if (rec.status == 0xa0)
		rec.dropped = 1;
	else if (rec.dropped)
		rec.returned = 1;
	return 0;
}

static int __init sample_offer(struct apple_smc *smc, struct controller_trial *r)
{
	__le16 pairs[14] = {};
	u8 count, index, type;
	int ret;

	ret = apple_smc_read_u32(smc, SMC_KEY(D1ST), &r->observed);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(D1SS), &r->last_status);
	if (!ret)
		ret = apple_smc_read_u8(smc, SMC_KEY(D1SN), &count);
	if (ret)
		return ret;
	r->last_count = count;
	if ((r->observed & (BIT(31) | (0xffU << 16))) || count > 1)
		return -EPROTO;
	if (!count) {
		rec.stable = 0;
		return 0;
	}
	rec.count = count;
	ret = apple_smc_read_u32(smc, SMC_KEY(D1C0), &rec.pdo);
	if (!ret)
		ret = apple_smc_read_u8(smc, SMC_KEY(D1PI), &index);
	if (!ret)
		ret = apple_smc_read_u8(smc, SMC_KEY(D1PT), &type);
	if (ret)
		return ret;
	rec.index = index;
	rec.type = type;
	ret = apple_smc_read(smc, SMC_KEY(D1PM), pairs, sizeof(pairs));
	if (ret != sizeof(pairs))
		return ret < 0 ? ret : -EIO;
	rec.mv = le16_to_cpu(pairs[0]);
	rec.ma = le16_to_cpu(pairs[1]);
	if (rec.pdo >> 30 || ((rec.pdo >> 10) & 0x3ff) != 100 ||
	    rec.mv != 5000 || !rec.ma || rec.ma > 3000 ||
	    (rec.pdo & 0x3ff) != rec.ma / 10)
		return -EPROTO;
	if (!rec.selected_ms || !rec.menu_ms || !rec.online || rec.status != 0xa3 ||
	    r->observed != 0x02000207 || r->last_status != 0x01000200 ||
	    index || type != 2) {
		rec.stable = 0;
		return 0;
	}
	if (rec.stable >= ARRAY_SIZE(rec.sense))
		return -EOVERFLOW;
	ret = apple_smc_read_u64(smc, SMC_KEY(VQ0u), &rec.sense[rec.stable]);
	if (ret)
		return ret;
	if (rec.sense[rec.stable] < (9ULL << 15) ||
	    rec.sense[rec.stable] > (11ULL << 15))
		return -ERANGE;
	rec.stable++;
	return 0;
}

static int __init observe_source(struct i2c_client *c, struct apple_smc *smc,
				 struct controller_trial *r, ktime_t begin)
{
	struct {
		smc_key key;
		u32 low, high;
		u32 *save;
	} fields[] = {
		{ SMC_KEY(CHIS), 0, 1, &rec.online },
		{ SMC_KEY(CH0R), 0, 16, &rec.hold },
		{ SMC_KEY(CHI1), 0, 1000, &rec.effective },
		{ SMC_KEY(D1IR), 1000, 1000, NULL },
		{ SMC_KEY(D1AR), 1000, 1000, NULL },
		{ SMC_KEY(D1VR), 5000, 5000, NULL },
		{ SMC_KEY(D1SM), 5000, 5000, &rec.limit },
	};
	unsigned int i, j;
	u32 value;
	int ret, epoch;

	for (i = 0; i < 170; i++) {
		ret = controller_check(begin);
		if (ret)
			return ret;
		msleep(20);
		ret = controller_check(begin);
		if (ret)
			return ret;
		epoch = atomic_read(&notice_count);
		ret = physical_path(c);
		if (ret)
			return ret;
		for (j = 0; j < ARRAY_SIZE(fields); j++) {
			ret = controller_check(begin);
			if (ret)
				return ret;
			ret = apple_smc_read_u32(smc, fields[j].key, &value);
			if (ret)
				return ret;
			if (fields[j].save)
				*fields[j].save = value;
			if (value < fields[j].low || value > fields[j].high ||
			    (j == 0 && !value && !rec.hard) ||
			    (j == 1 && (value & ~16U)) ||
			    (j == 2 && value != 1000 && !rec.hard && !rec.hold)) {
				r->guard_num = j + 1;
				return -ERANGE;
			}
		}
		ret = controller_check(begin);
		if (!ret)
			ret = sample_offer(smc, r);
		if (ret)
			return ret;
		r->passes++;
		ret = controller_check(begin);
		if (ret)
			return ret;
		if (epoch != atomic_read(&notice_count))
			rec.stable = 0;
		if (rec.stable == 2) {
			ret = physical_path(c);
			if (ret)
				return ret;
			return rec.stable == 2 && epoch == atomic_read(&notice_count) ?
			       -ENODATA : -ESTALE;
		}
	}
	return -ETIMEDOUT;
}

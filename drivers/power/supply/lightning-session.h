/* SPDX-License-Identifier: GPL-2.0-only */
#include "lightning-baseline.h"

/* The port owns the route and controller. macsmc-power owns the input limit. */

struct supply_sample {
	u32 online, hold, advertised, limit, target, effective;
	u64 vin, iin;
};

struct controller_trial {
	int initial, arm, reset, retry, final;
	u32 flags, count, cursor, status;
	u32 observed, last_count, guard_num, last_status, passes;
	int monitor;
	int marker;
	s64 ms;
	struct supply_sample pre, post;
};

enum probe_event {
	EV_BOOT = BIT(0),
	EV_ATTACH = BIT(1),
	EV_MENU = BIT(2),
	EV_SELECTED = BIT(3),
	EV_LINK = BIT(4),
	EV_RESET = BIT(5),
	EV_CHANGE = BIT(6),
	EV_PORT = BIT(7),
};

static atomic_t probe_seen = ATOMIC_INIT(0);

static atomic_t notice_count = ATOMIC_INIT(0);
static u32 notices[32];
static atomic_t resets = ATOMIC_INIT(0);

static int trial_notify(struct notifier_block *nb, unsigned long event, void *ptr)
{
	unsigned int bit;
	int n;

	/* The unqualified port-state notification also occurs on ordinary
	 * power arrival. Recheck the physical path and input limits at the
	 * next monitor iteration. Any other 0x7106 value remains fatal.
	 */
	switch (event & 0xffffff00) {
	case 0x71060000:
		bit = event == 0x71060000 ? EV_PORT : EV_CHANGE;
		break;
	case 0x71040200:
		bit = EV_BOOT;
		break;
	case 0x71040400:
		bit = EV_ATTACH;
		break;
	case 0x71040500:
		bit = event == 0x71040501 ? EV_MENU : EV_CHANGE;
		break;
	case 0x71040900:
		bit = event == 0x71040900 ? EV_SELECTED : EV_CHANGE;
		break;
	case 0x71010100:
		bit = event <= 0x71010101 ? EV_LINK : EV_CHANGE;
		break;
	case 0x71040300:
		atomic_inc(&resets);
		if ((atomic_read(&probe_seen) & (EV_BOOT | EV_ATTACH | EV_MENU | EV_SELECTED)) !=
		    (EV_BOOT | EV_ATTACH))
			bit = EV_CHANGE;
		else
			bit = EV_RESET;
		break;
	default:
		if ((event & 0xffff0000) != 0x71040000 &&
		    (event & 0xffff0000) != 0x71060000 &&
		    (event & 0xffff0000) != 0x71130000 &&
		    (event & 0xffffff00) != 0x71010000 &&
		    (event & 0xffffff00) != 0x710a0100)
			return NOTIFY_DONE;
		bit = EV_CHANGE;
	}
	n = atomic_inc_return(&notice_count);
	if (n > 0 && n <= (int)ARRAY_SIZE(notices))
		notices[n - 1] = (u32)event;
	else
		bit |= EV_CHANGE;
	atomic_or(bit, &probe_seen);
	return NOTIFY_DONE;
}

static struct notifier_block trial_nb = { .notifier_call = trial_notify };

static int __init supply_sample(struct apple_smc *smc, struct supply_sample *s)
{
	int ret;

	ret = apple_smc_read_u32(smc, SMC_KEY(CH0R), &s->hold);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(D1AR), &s->advertised);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(D1IR), &s->limit);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(D1VR), &s->target);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(CHI1), &s->effective);
	if (!ret)
		ret = apple_smc_read_u64(smc, SMC_KEY(VQ0u), &s->vin);
	if (!ret)
		ret = apple_smc_read_u64(smc, SMC_KEY(IQ0u), &s->iin);
	if (!ret)
		ret = apple_smc_read_u32(smc, SMC_KEY(CHIS), &s->online);
	return ret;
}

static bool __init normal_supply(const struct supply_sample *s)
{
	return s->online == 1 && !s->hold && s->advertised == 1000 &&
	       s->limit == 1000 && s->target == 5000 && s->effective == 1000 &&
	       s->vin >= (9ULL << 15) && s->vin <= (11ULL << 15) && s->iin <= (5ULL << 14);
}

/* Require an initial cold firmware state or a cleared controller menu.
 * The cursor is a 50-entry ring position. It cannot identify a cable.
 */
static bool __init controller_idle(const struct pd_state *s)
{
	if (s->limit != 5000 || s->cutoff != 80 || s->proxy || s->count || s->cursor >= 50)
		return false;
	if (!s->flags)
		return !s->status && !s->cursor;
	return (s->flags == 1 || s->flags == 0x207) && s->status == 0xff;
}

static bool __init stopped(const struct pd_state *s)
{
	return s->online == 1 && controller_idle(s);
}

static bool __init idle_cable(const struct cable *p, const struct pd_state *s, bool matched)
{
	return matched && p->rev == 0x89 && p->status == 0xa3 && !p->ctrl &&
	       !p->dx && !p->acc && !p->dcp && !p->misc && !p->reg07 &&
	       stopped(s);
}

struct route_record {
	u8 edge[2], before, usb0, cc, back, final;
	int route, restore, retry, revert;
	bool attempted, stable;
	u32 elapsed;
};
static struct route_record path_result = {
	.route = -ECANCELED, .restore = -ECANCELED, .retry = -ECANCELED,
	.revert = -ECANCELED, .final = 0xff,
};
static struct controller_trial trial = {
	.initial = -ECANCELED, .arm = -ECANCELED, .monitor = -ECANCELED,
	.reset = -ECANCELED, .retry = -ECANCELED, .final = -ECANCELED,
	.marker = -ECANCELED,
};
static int checked = -ECANCELED;
static bool idle;

/* Require no new events since the recorded cold insertion and the
 * previous VBUS edge. This relies on the same supervised connection
 * with no other readers and unchanged software on both ends.
 */
static int __init same_contact(struct i2c_client *c, u8 event, u8 *pair)
{
	int ret = cached_read(c, 0x0c, pair, 2);

	if (ret)
		return ret;
	return pair[0] == 0xa3 && pair[1] == event ? 0 : -ESTALE;
}

static int __init confirm_route(struct i2c_client *c, u8 expected)
{
	u8 pair[2], dx;
	int ret = cached_read(c, 0x01, &dx, 1);

	if (ret || dx != expected)
		return ret ?: -EREMOTEIO;
	return same_contact(c, 0, pair);
}

static int __init set_route(struct i2c_client *c, u8 value, u8 *observed)
{
	u8 tx[] = { 0x01, value };
	int ret;

	if (value != 0 && value != 1 && value != 0x81)
		return -EINVAL;
	ret = tx_buffer(c, tx, sizeof(tx));
	if (!ret)
		ret = cached_read(c, 0x01, observed, 1);
	return ret ?: (*observed != value ? -EREMOTEIO : 0);
}

/*
 * D211 rev 89. Only the two exact iOS shadow values for the awake
 * branch can be expressed here. Reads are cross-checks, never the
 * source of an arbitrary write value. Treat a failed transfer as
 * possibly committed. A stuck-zero read rejects the entire route.
 */
struct gate_record {
	bool tested, touched4, touched7, enabled, uncertain;
	u8 test_on, test_off, actual4, actual7, final4, final7;
	int check, clear7, clear4, retry7, retry4;
};
static struct gate_record gates = {
	.check = -ECANCELED, .clear7 = -ECANCELED, .clear4 = -ECANCELED,
	.retry7 = -ECANCELED, .retry4 = -ECANCELED,
};

static int __init read_switch(struct i2c_client *c, u8 reg, u8 expected, u8 *out)
{
	int ret = cached_read(c, reg, out, 1);

	return ret ?: (*out == expected ? 0 : -EREMOTEIO);
}

static int __init switch_state(struct i2c_client *c, u8 reg4, u8 reg7)
{
	u8 value;
	int ret = read_switch(c, 4, reg4, &value);

	if (!ret)
		ret = read_switch(c, 7, reg7, &value);
	if (!ret)
		ret = confirm_route(c, 0x81);
	return ret;
}

static int __init gate_write(struct i2c_client *c, u8 reg, u8 value, u8 *out)
{
	u8 tx[] = { reg, value };
	int ret;

	if ((reg != 4 || (value && value != 0x80)) &&
	    (reg != 7 || (value && value != 1)))
		return -EINVAL;
	ret = tx_buffer(c, tx, sizeof(tx));
	if (ret)
		return ret;
	return read_switch(c, reg, value, out);
}

static int __init check_shadow(struct i2c_client *c)
{
	int ret = switch_state(c, 0, 0);

	if (ret || atomic_read(&probe_seen))
		return ret ?: -ECANCELED;
	/* CCG2 stays stopped and 07 stays closed for this entire check. */
	gates.touched4 = true;
	ret = gate_write(c, 4, 0x80, &gates.test_on);
	if (!ret)
		ret = switch_state(c, 0x80, 0);
	if (!ret)
		ret = gate_write(c, 4, 0, &gates.test_off);
	if (!ret)
		ret = switch_state(c, 0, 0);
	if (!ret && atomic_read(&probe_seen))
		ret = -ECANCELED;
	if (!ret) {
		gates.touched4 = false;
		gates.tested = true;
	}
	return ret;
}

static int __init connect_cc(struct i2c_client *c)
{
	u8 old;
	int ret;

	if (!gates.tested || gates.check || atomic_read(&probe_seen))
		return -ECANCELED;
	ret = switch_state(c, 0, 0);
	if (ret || atomic_read(&probe_seen))
		return ret ?: -ECANCELED;
	gates.touched4 = true;
	ret = gate_write(c, 4, 0x80, &gates.actual4);
	if (!ret)
		ret = switch_state(c, 0x80, 0);
	if (!ret)
		ret = read_switch(c, 7, 0, &old);
	if (ret || atomic_read(&probe_seen))
		return ret ?: -ECANCELED;
	gates.touched7 = true;
	ret = gate_write(c, 7, old | 1, &gates.actual7);
	if (!ret)
		ret = switch_state(c, 0x80, 1);
	gates.enabled = !ret;
	return ret;
}

static int __init clear_cc(struct i2c_client *c)
{
	u8 old;
	int ret = cached_read(c, 7, &old, 1);

	if (ret || (old & ~1))
		return ret ?: -ESTALE;
	if (!old)
		return read_switch(c, 7, 0, &gates.final7);
	return gate_write(c, 7, old & ~1, &gates.final7);
}

static int __init disconnect_cc(struct i2c_client *c)
{
	int ret = 0;

	if (gates.touched7) {
		gates.clear7 = clear_cc(c);
		if (gates.clear7)
			gates.retry7 = clear_cc(c);
		ret = gates.clear7;
	}
	if (gates.touched4) {
		gates.clear4 = gate_write(c, 4, 0, &gates.final4);
		if (gates.clear4)
			gates.retry4 = gate_write(c, 4, 0, &gates.final4);
		ret = ret ?: gates.clear4;
	}
	gates.uncertain = (gates.touched7 && gates.clear7 && gates.retry7) ||
			  (gates.touched4 && gates.clear4 && gates.retry4) ||
			  (gates.touched4 && gates.check);
	if (gates.uncertain)
		return -EIO;
	return ret;
}

#include "lightning-handoff.h"
#include "lightning-session-pdo.h"
#include "lightning-window.h"

/* Paired release and assertion in one syscall. A failed release may have
 * already reached the PMU, so always issue the stop, including on timeout.
 * Acknowledge only a newly matched Mac PDO0 on explicit request.
 */
static void __init controller_pulse(struct i2c_client *c, struct apple_smc *smc,
				    struct controller_trial *r)
{
	ktime_t begin;

	if (r->initial || !normal_supply(&r->pre) || atomic_read(&probe_seen) ||
	    !enable || !gates.tested || !gates.enabled)
		return;
	begin = ktime_get();
	r->arm = apple_smc_write_u8(smc, SMC_KEY(D1DR), 0);
	if (!r->arm)
		r->monitor = observe_source(c, smc, r, begin);
	if (!r->arm && ack && r->monitor == -ENODATA && rec.stable == 2)
		matched_session(c, smc, r);
	r->reset = apple_smc_write_u8(smc, SMC_KEY(D1DR), 1);
	if (r->reset)
		r->retry = apple_smc_write_u8(smc, SMC_KEY(D1DR), 1);
	r->ms = ktime_ms_delta(ktime_get(), begin);
	if (r->reset && r->retry)
		pr_err("lightning-session: CCG2 stop unconfirmed, disconnect cable\n");
}

/* Require tested DX and gate readbacks before controller release.
 * Clear in reverse order on every exit, including ambiguous I/O errors.
 */
static int __init test_route(struct i2c_client *c, struct apple_smc *smc,
			     struct controller_trial *r)
{
	struct route_record *p = &path_result;
	ktime_t start;
	int ret;

	if (!compare.same || compare.first || compare.second ||
	    compare.flags[0] != 0x80 || compare.flags[1] ||
	    exchange.stale || !exchange.restored || !exchange.supported || exchange.busy ||
	    p->edge[0] != 0xa3 || p->edge[1] != 0 || p->attempted ||
	    r->initial || !normal_supply(&r->pre) || atomic_read(&probe_seen))
		return -EINVAL;
	ret = verify_link(c, cable_id, sizeof(cable_id));
	if (!ret)
		ret = confirm_route(c, 0);
	if (ret || atomic_read(&probe_seen))
		return ret ?: -EAGAIN;

	start = ktime_get();
	p->attempted = true;
	ret = set_route(c, 1, &p->before);
	if (!ret)
		ret = confirm_route(c, 1);
	if (!ret && !atomic_read(&probe_seen)) {
		/* Re-select the existing USB0 lane on entry to the CC branch. */
		ret = set_route(c, 1, &p->usb0);
		if (!ret)
			ret = confirm_route(c, 1);
		if (!ret && !atomic_read(&probe_seen)) {
			ret = set_route(c, 0x81, &p->cc);
			if (!ret)
				ret = confirm_route(c, 0x81);
			if (!ret) {
				gates.check = check_shadow(c);
				ret = gates.check;
			}
			if (!ret && enable)
				ret = connect_cc(c);
			if (!ret && enable && gates.enabled && !atomic_read(&probe_seen))
				controller_pulse(c, smc, r);
			if (!ret && enable) {
				ret = r->arm ?: r->reset;
				if (!ret && r->monitor != -ETIMEDOUT && r->monitor != -ENODATA)
					ret = r->monitor ?: -ECANCELED;
			}
			if (disconnect_cc(c))
				ret = -EIO;
			if (!ret)
				ret = switch_state(c, 0, 0);
			if (!ret && ((atomic_read(&probe_seen) & EV_CHANGE) ||
				     (rec.dropped && !rec.returned)))
				ret = -ESTALE;
			if (!ret && !enable && atomic_read(&probe_seen))
				ret = -ESTALE;
			if (!ret)
				p->revert = set_route(c, 1, &p->back);
			ret = ret ?: p->revert;
		} else if (!ret) {
			ret = -ECANCELED;
		}
	} else if (!ret) {
		ret = -ECANCELED;
	}

	p->restore = set_route(c, 0, &p->final);
	if (p->restore)
		p->retry = set_route(c, 0, &p->final);
	p->elapsed = ktime_ms_delta(ktime_get(), start);
	if (p->restore && p->retry)
		return -EIO;
	p->stable = !confirm_route(c, 0) && !verify_link(c, cable_id, sizeof(cable_id));
	if (!p->stable || gates.uncertain)
		return -ESTALE;
	return ret ?: p->restore;
}

static void __init postcheck(struct apple_smc *smc, struct controller_trial *r)
{
	msleep(350);
	r->final = supply_sample(smc, &r->post);
	if (!r->final && !normal_supply(&r->post))
		r->final = -ERANGE;
	r->marker = read_key(smc, SMC_KEY(D1ST), 4, &r->flags);
	if (!r->marker)
		r->marker = read_key(smc, SMC_KEY(D1DT), 1, &r->cursor);
	if (!r->marker)
		r->marker = read_key(smc, SMC_KEY(D1SS), 4, &r->status);
	if (!r->marker)
		r->marker = read_key(smc, SMC_KEY(D1SN), 1, &r->count);
}

static int __init run_trial(struct i2c_client *c, struct controller_trial *r)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "apple,t8015-smc");
	struct platform_device *pdev __free(platform_device_put) =
		np ? of_find_device_by_node(np) : NULL;
	struct apple_smc_key_info info;
	struct apple_smc *smc;
	struct pd_state repeat = {};
	int ret;

	if (!pdev)
		return -ENODEV;
	ACQUIRE(device_try, smc_lock)(&pdev->dev);
	ret = ACQUIRE_ERR(device_try, &smc_lock);
	if (ret)
		return ret;
	if (!device_is_bound(&pdev->dev) || strcmp(pdev->dev.driver->name, "macsmc"))
		return -ENODEV;
	smc = dev_get_drvdata(&pdev->dev);
	if (!smc)
		return -ENODEV;
	ret = apple_smc_get_key_info(smc, SMC_KEY(D1DR), &info);
	if (ret < 0 || info.size != 1 || info.flags != 0x50)
		return -EPROTO;
	if (ack) {
		ret = apple_smc_get_key_info(smc, SMC_KEY(D1SX), &info);
		if (ret < 0 || info.size != 1 || info.flags != 0xd0 ||
		    info.type_code != __SMC_KEY('u', 'i', '8', ' '))
			return -EPROTO;
	}
	session_ac = macsmc_pd_acquire(smc);
	if (IS_ERR(session_ac))
		return PTR_ERR(session_ac);
	ret = blocking_notifier_chain_register(&smc->event_handlers, &trial_nb);
	if (ret) {
		macsmc_pd_finish(session_ac);
		return ret;
	}
	r->initial = supply_sample(smc, &r->pre);
	if (!r->initial) {
		ret = apple_smc_read_u32(smc, SMC_KEY(CHIS), &repeat.online);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1ST), 4, &repeat.flags);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1SS), 4, &repeat.status);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1SN), 1, &repeat.count);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1SM), 4, &repeat.limit);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1SP), 1, &repeat.proxy);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1SW), 1, &repeat.cutoff);
		if (!ret)
			ret = read_key(smc, SMC_KEY(D1DT), 1, &repeat.cursor);
		if (!ret && stopped(&repeat)) {
			path_result.route = test_route(c, smc, r);
			if (path_result.attempted)
				postcheck(smc, r);
		} else if (!ret) {
			ret = -EBUSY;
		}
	}
	blocking_notifier_chain_unregister(&smc->event_handlers, &trial_nb);
	if (macsmc_pd_finish(session_ac)) {
		pr_err("lightning-session: default input limit unconfirmed, unplug the cable\n");
		return -EIO;
	}
	ret = ret ?: r->initial ?: path_result.route ?: r->final ?: r->marker;
	if (ret)
		return ret;
	/* Report the operation separately from the physical unwind. */
	if (r->monitor != -ENODATA)
		return r->monitor ?: -EPROTO;
	if (budget && window.capture)
		return window.capture;
	if (acceptance.result || acceptance.write || acceptance.finish)
		return acceptance.result ?: acceptance.write ?: acceptance.finish;
	if (budget && (window.start || window.refresh || window.release || window.samples != 80))
		return window.release ?: window.start ?: window.refresh ?: -ETIMEDOUT;
	if ((r->flags != 1 && r->flags != 0x207) || r->status != 0xff || r->count ||
	    r->cursor >= 50)
		return -ESTALE;
	if ((!enable && atomic_read(&probe_seen)) ||
	    (atomic_read(&probe_seen) & EV_CHANGE) || atomic_read(&resets) > 1)
		return -ECANCELED;
	return 0;
}

static void __init print_sample(const char *tag, int error, const struct supply_sample *s)
{
	size_t len = strlen(report);

	scnprintf(report + len, sizeof(report) - len,
		  "%s=%d CHIS=%u CH0R=%#x D1AR=%u D1IR=%u D1VR=%u CHI1=%u VQ0u=%#llx IQ0u=%#llx\n",
		  tag, error, s->online, s->hold, s->advertised, s->limit,
		  s->target, s->effective, s->vin, s->iin);
}

static void __init print_controller(struct controller_trial r)
{
	size_t len = strlen(report);

	scnprintf(report + len, sizeof(report) - len,
		  "idle=%d check=%d arm=%d monitor=%d reset=%d retry=%d ms=%lld events=%#x\n"
		  "passes=%u guard=%u D1ST=%#x D1SN=%u D1SS=%#x\n"
		  "marker=%d D1ST=%#x D1DT=%u D1SS=%#x D1SN=%u\n",
		  idle, checked, r.arm, r.monitor, r.reset, r.retry, r.ms, atomic_read(&probe_seen),
		  r.passes, r.guard_num, r.observed, r.last_count, r.last_status,
		  r.marker, r.flags, r.cursor, r.status, r.count);
	len = strlen(report);
	len += scnprintf(report + len, sizeof(report) - len,
			 "timer=%d smc=", atomic_read(&notice_count));
	for (int i = 0; i < min_t(int, ARRAY_SIZE(notices), atomic_read(&notice_count)); i++)
		len += scnprintf(report + len, sizeof(report) - len,
				 "%s%#x", i ? "," : "", notices[i]);
	scnprintf(report + len, sizeof(report) - len,
		  "\nstatus=%#x event=%#x edges=%u down=%u up=%u\n"
		  "reset_ms=%u menu_ms=%u selected_ms=%u elapsed_ms=%u\n"
		  "confirm=%u count=%u index=%u type=%u pdo=%#x mv=%u ma=%u\n"
		  "CHIS=%u CH0R=%#x CHI1=%u VQ0u=%#llx,%#llx\n",
		  rec.status, rec.event, rec.edges, rec.dropped, rec.returned,
		  rec.reset_ms, rec.menu_ms, rec.selected_ms, rec.elapsed,
		  rec.stable, rec.count, rec.index, rec.type, rec.pdo, rec.mv, rec.ma,
		  rec.online, rec.hold, rec.effective, rec.sense[0], rec.sense[1]);
	len = strlen(report);
	scnprintf(report + len, sizeof(report) - len,
		  "paired=%d before=%#x write=%d after=%#x verify=%d samples=%u\n",
		  acceptance.result, acceptance.before, acceptance.write, acceptance.after,
		  acceptance.finish, acceptance.samples);
	len = strlen(report);
	scnprintf(report + len, sizeof(report) - len,
		  "pin=%u capture=%d start=%d refresh=%d release=%d ms=%u\n"
		  "min_mv=%u max_ma=%u mean_mw=%llu\n",
		  window.samples, window.capture, window.start, window.refresh, window.release,
		  window.elapsed, window.min_mv, window.max_ma,
		  window.samples ? window.sum_mw / window.samples : 0);
	print_sample("active", acceptance.finish, &acceptance.active);
	print_sample("pre", r.initial, &r.pre);
	print_sample("post", r.final, &r.post);
}

// SPDX-License-Identifier: GPL-2.0-only
/* D211 one-shot powered return after witnessed unpowered insertion. */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mfd/macsmc.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/timekeeping.h>

#include "apple_tristar_idbus.h"
#include "macsmc-pd-port.h"

#define BUS_PATH "/soc/i2c@236d08000"
#define HYDRA_ADDR 0x1a

static int overlay_id;
static char report[3072];
static bool done;
static bool budget;
module_param(budget, bool, 0);
MODULE_PARM_DESC(budget, "Allow one monitored 5 V PDO0 current window, subject to battery guards");
static bool ack;
module_param(ack, bool, 0);
MODULE_PARM_DESC(ack, "Acknowledge only the verified 5 V Mac index at unchanged limits");
static bool enable;
module_param(enable, bool, 0);
MODULE_PARM_DESC(enable, "Check 07 and CCG2 only after a verified shadow cycle");
static bool cc;
module_param(cc, bool, 0);
MODULE_PARM_DESC(cc, "One D211 DX and shadow cycle");
static bool query;
module_param(query, bool, 0);
MODULE_PARM_DESC(query, "Query twice before the USB0 check");

static int snapshot_get(char *buf, const struct kernel_param *kp)
{
	/* Pair with release after the final report update. */
	if (!smp_load_acquire(&done))
		return -EAGAIN;
	return sysfs_emit(buf, "%s\n", report);
}

static const struct kernel_param_ops snapshot_ops = { .get = snapshot_get };
module_param_cb(snapshot, &snapshot_ops, NULL, 0400);
MODULE_PARM_DESC(snapshot, "One frozen snapshot. Reading here never accesses hardware");

struct pd_state {
	u32 online, flags, status, limit, cutoff, cursor, count, proxy;
};

/* D1ST reads controller state from RAM on this iBoot. */
static int __init read_key(struct apple_smc *smc, smc_key key, u8 size, u32 *out)
{
	struct apple_smc_key_info info;
	__le32 value = 0;
	int ret;

	ret = apple_smc_get_key_info(smc, key, &info);
	if (ret < 0)
		return ret;
	if (key == SMC_KEY(D1ST)) {
		if (info.flags != 0x94 || info.size != 4)
			return -EPROTO;
	} else if (!(info.flags & APPLE_SMC_READABLE) || (info.flags & APPLE_SMC_FUNCTION)) {
		return -EACCES;
	}
	if (info.size != size || (size != 1 && size != 4))
		return -EMSGSIZE;
	ret = apple_smc_read(smc, key, &value, info.size);
	if (ret != info.size)
		return ret < 0 ? ret : -EPROTO;
	*out = le32_to_cpu(value);
	return 0;
}

static int __init pd_state(struct pd_state *s)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "apple,t8015-smc");
	struct platform_device *pdev __free(platform_device_put) =
		np ? of_find_device_by_node(np) : NULL;
	struct apple_smc *smc;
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
	ret = apple_smc_read_u32(smc, SMC_KEY(CHIS), &s->online);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1ST), 4, &s->flags);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1SS), 4, &s->status);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1SN), 1, &s->count);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1SM), 4, &s->limit);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1SW), 1, &s->cutoff);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1DT), 1, &s->cursor);
	if (!ret)
		ret = read_key(smc, SMC_KEY(D1SP), 1, &s->proxy);
	return ret;
}

struct cable {
	u8 rev, ctrl, status, dx, acc, dcp, misc, reg07, dig, cache[8];
};

static int __init cached_read(struct i2c_client *c, u8 reg, u8 *buf, u16 len)
{
	struct i2c_msg msgs[] = {
		{ .addr = c->addr, .len = 1, .buf = &reg },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret = __i2c_transfer(c->adapter, msgs, ARRAY_SIZE(msgs));

	return ret == ARRAY_SIZE(msgs) ? 0 : ret < 0 ? ret : -EIO;
}

/* Register selectors only. Skip the fault/event registers. Register 4 is
 * observed as on the A12 idle check. It never seeds the software shadow.
 */
static int __init sample(struct i2c_client *c, struct cable *p)
{
	int ret = cached_read(c, 0x0f, &p->rev, 1);

	if (ret || p->rev != 0x89)
		return ret ?: -ENODEV;
	ret = cached_read(c, 0x05, &p->ctrl, 1);
	if (ret || p->ctrl)
		return ret ?: -EBUSY;
	ret = cached_read(c, 0x0c, &p->status, 1);
	if (ret || (p->status != 0xa3 && p->status != 0xa0))
		return ret ?: -EAGAIN;
	ret = cached_read(c, 0x01, &p->dx, 1);
	if (!ret)
		ret = cached_read(c, 0x02, &p->acc, 1);
	if (!ret)
		ret = cached_read(c, 0x03, &p->dcp, 1);
	if (!ret)
		ret = cached_read(c, 0x04, &p->misc, 1);
	if (!ret)
		ret = cached_read(c, 0x07, &p->reg07, 1);
	if (!ret)
		ret = cached_read(c, 0x06, &p->dig, 1);
	if (!ret)
		ret = cached_read(c, 0x20, p->cache, sizeof(p->cache));
	return ret;
}

static int __init cold_online(u32 *value)
{
	struct pd_state state;
	int ret = pd_state(&state);

	if (!ret)
		*value = state.online;
	return ret;
}

#include "lightning-cold-start.h"
#include "lightning-session.h"

static int __init read_cable(struct cable *p, struct pd_state *s)
{
	struct device_node *np __free(device_node) = of_find_node_by_path(BUS_PATH);
	struct platform_device *pdev __free(platform_device_put) =
		np ? of_find_device_by_node(np) : NULL;
	struct i2c_adapter *adap;
	struct i2c_client *client;
	struct cable check = {};
	u8 status = 0;
	int ret;

	if (!pdev || !of_device_is_compatible(np, "apple,t8015-i2c") ||
	    of_get_child_count(np) || of_property_present(np, "resets"))
		return -ENODEV;
	/* Unbind can wait for the final adapter reference while holding this lock. */
	guard(device)(&pdev->dev);
	if (!device_is_registered(&pdev->dev) || !device_is_bound(&pdev->dev) ||
	    strcmp(pdev->dev.driver->name, "i2c-apple"))
		return -ENODEV;
	adap = of_get_i2c_adapter_by_node(np);
	if (!adap)
		return -ENXIO;
	ret = -EOPNOTSUPP;
	if (adap->dev.parent != &pdev->dev || !i2c_check_functionality(adap, I2C_FUNC_I2C))
		goto put;
	client = i2c_new_dummy_device(adap, HYDRA_ADDR);
	if (IS_ERR(client)) {
		ret = PTR_ERR(client);
		goto put;
	}
	ret = -EBUSY;
	if (i2c_trylock_bus(adap, I2C_LOCK_SEGMENT)) {
		ret = witness_cold(client);
		if (!ret)
			ret = pd_state(s);
		if (!ret && !stopped(s))
			ret = -ESTALE;
		if (!ret)
			ret = sample(client, p);
		if (!ret)
			ret = sample(client, &check);
		if (!ret)
			ret = cached_read(client, 0x0c, &status, 1);
		if (!ret && (memcmp(p, &check, sizeof(check)) || status != p->status))
			ret = -EAGAIN;
		idle = !ret && idle_cable(p, s, quiet(p) &&
		       !memcmp(p->cache, cable_id, sizeof(cable_id)));
		if (idle && query) {
			/* The observer consumed the single VBUS edge. */
			exchange.error = cached_read(client, 0x0c, path_result.edge, 2);
			if (!exchange.error && (path_result.edge[0] != 0xa3 ||
						path_result.edge[1] != 0))
				exchange.error = -ESTALE;
			if (!exchange.error)
				exchange.error = compare_queries(client, p);
			if (cc && !exchange.error)
				checked = run_trial(client, &trial);
		}
		i2c_unlock_bus(adap, I2C_LOCK_SEGMENT);
	}
	memzero_explicit(&check, sizeof(check));
	i2c_unregister_device(client);
put:
	i2c_put_adapter(adap);
	return ret;
}

static bool __init matches_symbol(struct device_node *symbols, const char *label,
				  const char *path)
{
	const char *name;

	return !of_property_read_string(symbols, label, &name) && !strcmp(name, path);
}

static bool __init supported(void)
{
	struct device_node *symbols __free(device_node) = of_find_node_by_path("/__symbols__");
	struct device_node *existing __free(device_node) = of_find_node_by_path(BUS_PATH);
	const char *version;

	return !existing && symbols && of_machine_is_compatible("apple,d211") &&
	       of_machine_is_compatible("apple,t8015") &&
	       !of_property_read_string(of_chosen, "asahi,iboot2-version", &version) &&
	       !strcmp(version, "iBoot-8422.142.2.700.1") &&
	       matches_symbol(symbols, "clkref", "/clock-ref") &&
	       matches_symbol(symbols, "aic", "/soc/interrupt-controller@232100000") &&
	       matches_symbol(symbols, "ps_smc_i2cm1",
			      "/soc/power-management@235200000/power-controller@800a8") &&
	       region_intersects(0x236d08000ULL, 0x1000, IORESOURCE_MEM,
				 IORES_DESC_NONE) == REGION_DISJOINT;
}

static int __init lightning_init(void)
{
	struct pd_state before = {}, after = {};
	struct cable p = {};
	int start, end, added = -ECANCELED, read = -ECANCELED, removed = 0;
	bool stable, match;
	int result;

	if (!query || !cc || !enable || !ack || !supported())
		return -ENODEV;
	start = pd_state(&before);
	/* No attempt if the SMC already reports PD activity. */
	if (!start && !before.online && controller_idle(&before)) {
		added = of_overlay_fdt_apply(__dtbo_lightning_bus_begin,
					     __dtbo_lightning_bus_end - __dtbo_lightning_bus_begin,
					     &overlay_id, NULL);
		if (!added)
			read = read_cable(&p, &before);
		if (overlay_id)
			removed = of_overlay_remove(&overlay_id);
	}
	end = pd_state(&after);
	stable = !start && !end && after.online == before.online &&
		 after.limit == before.limit && after.count == before.count &&
		 after.status == before.status && after.cutoff == before.cutoff &&
		 after.proxy == before.proxy && after.flags == trial.flags &&
		 after.cursor == trial.cursor && !checked;
	match = !read && stable && !removed && p.dig == cable_id[1] &&
		!memcmp(p.cache, cable_id, sizeof(cable_id));
	scnprintf(report, sizeof(report),
		  "before=%d CHIS=%u D1ST=%#x D1SS=%#x D1SN=%u D1SM=%d D1SW=%d D1DT=%d D1SP=%d\n"
		  "add=%d read=%d remove=%d overlay=%d rev=%#x ctrl=%#x status=%#x dx=%#x bit07_0=%u cache=%s\n"
		  "after=%d CHIS=%u D1ST=%#x D1SS=%#x D1SN=%u stable=%d\n",
		  start, before.online, before.flags, before.status, before.count,
		  (int)before.limit, (int)before.cutoff, (int)before.cursor, (int)before.proxy,
		  added, read, removed, overlay_id, p.rev, p.ctrl, p.status, p.dx, p.reg07 & 1,
		  match ? "usb-c" : "unknown", end, after.online, after.flags, after.status,
		  after.count, stable);
	scnprintf(report + strlen(report), sizeof(report) - strlen(report),
		  "acc=%#x dcp=%#x reg4_read=%#x reg07=%#x query=%u\n"
		  "result=%d step=%u stage=%u initial_event=%#x event=%#x fresh_id=%d state=%d\n"
		  "support_bit=%d busy_bits=%d final_id=%d consistent=%d events=%#x,%#x,%#x\n",
		  p.acc, p.dcp, p.misc, p.reg07, query, exchange.error, exchange.step,
		  exchange.stage, exchange.stale, exchange.event, exchange.id, exchange.state,
		  exchange.supported, exchange.busy, exchange.restored,
		  match && !overlay_id && !exchange.error && exchange.restored,
		  exchange.events[0], exchange.events[1], exchange.events[2]);
	scnprintf(report + strlen(report), sizeof(report) - strlen(report),
		  "first=%d second=%d matching_state=%d first_flags=%#x second_flags=%#x elapsed_ms=%u\n",
		  compare.first, compare.second, compare.same, compare.flags[0], compare.flags[1],
		  compare.interval);
	scnprintf(report + strlen(report), sizeof(report) - strlen(report),
		  "route=%d edge=%#x,%#x attempted=%d dx=%#x,%#x,%#x,%#x,%#x\n"
		  "revert=%d restore=%d retry=%d stable=%d interval_ms=%u\n",
		  path_result.route, path_result.edge[0], path_result.edge[1],
		  path_result.attempted, path_result.before, path_result.usb0,
		  path_result.cc, path_result.back, path_result.final, path_result.revert,
		  path_result.restore, path_result.retry, path_result.stable, path_result.elapsed);
	scnprintf(report + strlen(report), sizeof(report) - strlen(report),
		  "mux=%d test=%#x,%#x passed=%d selected=%d reg4=%#x reg7=%#x\n"
		  "clear7=%d retry7=%d clear4=%d retry4=%d final=%#x,%#x uncertain=%d\n",
		  gates.check, gates.test_on, gates.test_off, gates.tested,
		  gates.enabled, gates.actual4, gates.actual7, gates.clear7, gates.retry7,
		  gates.clear4, gates.retry4, gates.final4, gates.final7, gates.uncertain);
	print_controller(trial);
	strim(report);
	result = start ?: added ?: read ?: checked ?: removed ?: end;
	if (!result && !match)
		result = -ESTALE;
	if (result)
		pr_err("lightning-session: session failed (%d), overlay removal %d\n",
		       result, removed);
	memzero_explicit(&p, sizeof(p));
	/* Publish the complete immutable snapshot to parameter readers. */
	smp_store_release(&done, true);
	/* Retain the removal callback if the overlay still needs cleanup. */
	return overlay_id ? 0 : result;
}
module_init(lightning_init);

static void __exit lightning_exit(void)
{
	if (overlay_id && of_overlay_remove(&overlay_id))
		pr_err("lightning-session: failed to remove overlay %d\n", overlay_id);
}
module_exit(lightning_exit);

MODULE_DESCRIPTION("Experimental D211 Lightning routing and monitored 5 V PD session");
MODULE_LICENSE("GPL");

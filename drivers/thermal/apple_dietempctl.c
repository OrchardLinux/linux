// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A8/A9/A10 die temperature controller.
 *
 * This is iOS's AppleDieTempController with its single ("legacy") loop, as
 * the iPhone 7 (D101) runs it: AppleDieTempController::start at
 * 0xfffffff005c6bad0, the loop body at 0xfffffff005c6ccb8, the PI update at
 * 0xfffffff005c6d170 and applyMitigations at 0xfffffff005c6d1c4 in the
 * iPhone9,3 iOS 15.8 19H422 kernelcache (identical in iOS 14.1 18A8395).
 *
 * One PI loop holds the hottest die sensor at the target, the sensors'
 * 100 C alarm temperature. Every iteration:
 *
 *	T = max over the sensors of T_i		(hundredths of a degree C)
 *	e = T - target
 *	I = clamp(I + kits * e, 0, 2^32)
 *	u = clamp(kp * e + I, 0, 2^32)		(effort, 2^32 = full)
 *	eff = u >> 8
 *
 * and the effort limits the CPU and the GPU together:
 *
 *	CPU factor = 0x10000 - (eff >> 8)	(16.16, 1 - u)
 *	CPU ceiling = f_min + (f_max - f_min) * factor / 0x10000
 *	GPU power = floor(100 * factor / 0x10000) % of its maximum
 *
 * The loop runs every loop-interval (10 ms) while the effort or the
 * integral is non-zero or the hottest sensor is at or above the release
 * temperature (80 C), and stops otherwise. iOS then arms each sensor's
 * hardware alarm at the target, whose interrupt starts the loop again.
 * The sensor driver leaves the alarm registers to the boot chain, so this
 * driver polls the sensors every DTC_IDLE_POLL_MS instead and starts the
 * loop when the hottest one reaches the target.
 *
 * Differences from iOS:
 * - The CPU ceiling is the highest operating point at or below it. iOS's
 *   power manager (ApplePMGR_applyDVDFactorLimit) alternates between the
 *   two neighbouring states within each 8 ms window instead, so that the
 *   average frequency is the ceiling.
 * - iOS's AGX caps the GPU's measured power. Without a GPU power model,
 *   the cap here is the fastest operating point whose f * V^2 is at most
 *   that share of the fastest one's: the power cap at full GPU load.
 * - A sensor read fails where iOS would read a stale code; a failed sensor
 *   counts as 30 C, the value iOS substitutes for an invalid code.
 */

#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "apple_s8003_thermal.h"

#define DTC_MAX_SENSORS		8
/* No alarm interrupt: how often the idle loop looks at the sensors */
#define DTC_IDLE_POLL_MS	250
/* iOS's reading for an invalid code, in hundredths of a degree C */
#define DTC_INVALID_TEMP	3000
#define DTC_PCT_NONE		101
#define DTC_MIN_TIMEOUT_MS	15000
#define DTC_FULL		(1LL << 32)
#define DTC_ONE			0x10000U	/* 1.0 in 16.16 */

/* AppleDieTempController::start defaults, for absent properties */
#define DTC_DEFAULT_TARGET	100000		/* alarm-temp, millidegrees */
#define DTC_DEFAULT_RELEASE	80000		/* loop-release-temp */
#define DTC_DEFAULT_INTERVAL	10		/* loop-interval, ms */
#define DTC_DEFAULT_KP		0x80000		/* loop-kp, 16.16 */
#define DTC_DEFAULT_KITS	0x10000		/* loop-kits, 16.16 */

struct apple_dtc {
	struct device *dev;
	struct s8003_sensor *sensor[DTC_MAX_SENSORS];
	unsigned int nsensors;

	/* DT temperatures in millidegrees C and gains in 16.16 fixed point */
	s32 alarm_mc;
	s32 release_mc;
	u32 failsafe_target_mc;
	u32 kp;
	u32 kits;
	unsigned int interval_ms;

	struct workqueue_struct *wq;
	struct delayed_work work;
	struct mutex lock;	/* serializes the loop, heartbeat and userspace limits */
	struct delayed_work watchdog;
	ktime_t deadline;	/* CLOCK_BOOTTIME, includes suspend */
	u32 heartbeat_ms;	/* zero until armed, or after expiry */
	bool failsafe;
	u32 ext_cpu_pct;
	u32 ext_gpu_pct;
	s32 ext_die_target_mc;	/* alarm when there is no reduction */
	bool stopping;
	bool active;

	s32 temp[DTC_MAX_SENSORS];
	s32 hottest;
	s64 integral;		/* 0..2^32 */
	s64 effort;		/* u, 0..2^32 */
	u32 eff;		/* u >> 8, 0..2^24 */

	/* IOReport "DieTempControl" */
	u64 starts;
	u64 actions;
	u64 ticks;
	ktime_t last_tick;
	s64 cadence_us;
	s64 cadence_max_us;

	/* CPU: a frequency ceiling on one cpufreq policy */
	struct freq_qos_request cpu_req;
	unsigned int *cpu_freqs;	/* kHz, ascending */
	unsigned int cpu_nfreqs;
	u32 cpu_limit;		/* 100 * Q16 factor, preserving exact percentages */
	unsigned int cpu_cap;		/* kHz, 0 = none */

	/* GPU: the frequency ceiling of a power cap, a devfreq QoS request */
	struct device *gpu;
	struct dev_pm_qos_request gpu_req;
	u32 gpu_max_power_mw;
	unsigned int gpu_pct;
	s32 gpu_cap;			/* kHz */
};

static s32 dtc_target_mc(struct apple_dtc *dtc)
{
	return dtc->failsafe ? dtc->failsafe_target_mc : dtc->ext_die_target_mc;
}

static s32 dtc_read_hottest(struct apple_dtc *dtc)
{
	s32 hottest = S32_MIN;
	unsigned int i;

	for (i = 0; i < dtc->nsensors; i++) {
		int mc;

		/*
		 * Millidegrees to hundredths, truncated toward zero: the same
		 * as iOS's Q6 * 100 / 64, since the sensor driver truncates
		 * Q6 * 1000 / 64 toward zero.
		 */
		if (apple_s8003_thermal_read(dtc->sensor[i], &mc))
			dtc->temp[i] = DTC_INVALID_TEMP;
		else
			dtc->temp[i] = mc / 10;
		hottest = max(hottest, dtc->temp[i]);
	}

	return hottest;
}

/* The highest CPU operating point at or below the linear ceiling */
static unsigned int dtc_cpu_cap(struct apple_dtc *dtc, u32 limit)
{
	unsigned int fmin = dtc->cpu_freqs[0];
	unsigned int fmax = dtc->cpu_freqs[dtc->cpu_nfreqs - 1];
	unsigned int ceiling, cap = fmin;
	unsigned int i;

	if (limit >= 100 * DTC_ONE)
		return 0;

	ceiling = fmin + div_u64((u64)(fmax - fmin) * limit, 100 * DTC_ONE);
	for (i = 0; i < dtc->cpu_nfreqs; i++)
		if (dtc->cpu_freqs[i] <= ceiling)
			cap = dtc->cpu_freqs[i];
	return cap;
}

/* Dynamic power at full load, up to a constant: f * V^2 */
static u64 dtc_opp_power(unsigned long hz, unsigned long uv)
{
	u64 mv = uv ? uv / 1000 : 1;

	return (u64)(hz / 1000) * mv * mv;
}

/*
 * The fastest GPU operating point whose full-load power is at most @pct
 * percent of the fastest one's, or the slowest. The GPU driver adds the
 * operating points when it probes, so they are looked up each time.
 */
static s32 dtc_gpu_cap(struct apple_dtc *dtc, unsigned int pct)
{
	unsigned long freq = ULONG_MAX, cap = 0;
	struct dev_pm_opp *opp;
	u64 peak, budget;

	if (pct >= 100)
		return PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE;

	opp = dev_pm_opp_find_freq_floor(dtc->gpu, &freq);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	peak = dtc_opp_power(freq, dev_pm_opp_get_voltage(opp));
	dev_pm_opp_put(opp);

	/*
	 * Scale f * V^2 so the fastest OPP draws gpu-max-power-mw.
	 * Convert the whole-mW budget back to the same units as the OPPs.
	 * Older DTs supply no mW reference: use the power ratio directly.
	 */
	if (dtc->gpu_max_power_mw) {
		u32 mw = div_u64((u64)dtc->gpu_max_power_mw * pct, 100);

		budget = mul_u64_u64_div_u64(peak, mw, dtc->gpu_max_power_mw);
	} else {
		budget = div_u64(peak * pct, 100);
	}

	for (freq = 0; ; freq++) {
		opp = dev_pm_opp_find_freq_ceil(dtc->gpu, &freq);
		if (IS_ERR(opp))
			break;
		if (!cap || dtc_opp_power(freq, dev_pm_opp_get_voltage(opp)) <= budget)
			cap = freq;
		dev_pm_opp_put(opp);
	}

	/* Rounded up, so that devfreq's floor lookup keeps this point */
	return cap ? (s32)DIV_ROUND_UP(cap, 1000) : -EAGAIN;
}

/* applyMitigations: an actuator changes only when its value changes */
static void dtc_apply(struct apple_dtc *dtc)
{
	u32 factor = DTC_ONE - (dtc->eff >> 8);
	u32 limit = 100 * factor;
	u32 pct = limit >> 16;
	bool acted = false;

	if (!dtc->failsafe) {
		limit = min(limit, dtc->ext_cpu_pct * DTC_ONE);
		pct = min(pct, dtc->ext_gpu_pct);
	}

	if (dtc->cpu_nfreqs && limit != dtc->cpu_limit) {
		unsigned int cap = dtc_cpu_cap(dtc, limit);

		if (cap == dtc->cpu_cap) {
			dtc->cpu_limit = limit;
		} else if (freq_qos_update_request(&dtc->cpu_req,
						   cap ?: FREQ_QOS_MAX_DEFAULT_VALUE) >= 0) {
			dtc->cpu_limit = limit;
			dtc->cpu_cap = cap;
			acted = true;
		}
	}

	/* AppleDieTempController_setGPUMaxPower_SetMaxGPUUtilization */
	if (dtc->gpu && pct != dtc->gpu_pct) {
		s32 cap = dtc_gpu_cap(dtc, pct);

		/* Retry on the next poll if the OPPs are not ready. */
		if (cap == dtc->gpu_cap) {
			dtc->gpu_pct = pct;
		} else if (cap >= 0 && dev_pm_qos_update_request(&dtc->gpu_req, cap) >= 0) {
			dtc->gpu_pct = pct;
			dtc->gpu_cap = cap;
			acted = true;
		}
	}

	if (acted)
		dtc->actions++;
}

/* Called with lock held. A late writer also observes the expired lease. */
static void dtc_check_heartbeat(struct apple_dtc *dtc)
{
	if (!dtc->heartbeat_ms || ktime_before(ktime_get_boottime(), dtc->deadline))
		return;

	dtc->heartbeat_ms = 0;
	dtc->ext_cpu_pct = DTC_PCT_NONE;
	dtc->ext_gpu_pct = DTC_PCT_NONE;
	dtc->ext_die_target_mc = dtc->alarm_mc;
	dtc->failsafe = true;
	dtc_apply(dtc);
	dev_warn(dtc->dev, "heartbeat expired, using die target %u mC\n",
		 dtc->failsafe_target_mc);
}

static void dtc_arm_watchdog(struct apple_dtc *dtc)
{
	s64 ms = ktime_ms_delta(dtc->deadline, ktime_get_boottime());

	/* msecs_to_jiffies() treats values above INT_MAX as infinite. */
	mod_delayed_work(dtc->wq, &dtc->watchdog,
			 msecs_to_jiffies(clamp_t(s64, ms + 1, 1, INT_MAX)));
}

static void dtc_watchdog(struct work_struct *work)
{
	struct apple_dtc *dtc = container_of(to_delayed_work(work),
					     struct apple_dtc, watchdog);

	guard(mutex)(&dtc->lock);
	if (dtc->stopping)
		return;

	dtc_check_heartbeat(dtc);
	if (dtc->heartbeat_ms)
		dtc_arm_watchdog(dtc);
}

/* One loop iteration */
static void dtc_tick(struct apple_dtc *dtc, s32 hottest)
{
	s64 e = (s64)hottest - dtc_target_mc(dtc) / 10;
	s64 integral, u;
	ktime_t now = ktime_get();

	if (dtc->ticks) {
		dtc->cadence_us = ktime_us_delta(now, dtc->last_tick);
		dtc->cadence_max_us = max(dtc->cadence_max_us, dtc->cadence_us);
	}
	dtc->last_tick = now;
	dtc->ticks++;

	integral = clamp_t(s64, dtc->integral + (s64)dtc->kits * e, 0, DTC_FULL);
	u = clamp_t(s64, (s64)dtc->kp * e + integral, 0, DTC_FULL);

	dtc->hottest = hottest;
	dtc->integral = integral;
	dtc->effort = u;
	dtc->eff = u >> 8;
}

static void dtc_work(struct work_struct *work)
{
	struct apple_dtc *dtc = container_of(to_delayed_work(work),
					     struct apple_dtc, work);
	unsigned int next_ms;
	s32 hottest;

	mutex_lock(&dtc->lock);
	if (dtc->stopping)
		goto out;

	dtc_check_heartbeat(dtc);
	hottest = dtc_read_hottest(dtc);

	if (!dtc->active) {
		/* The alarm: any sensor at the target starts the loop */
		if (hottest < dtc_target_mc(dtc) / 10) {
			dtc->hottest = hottest;
			next_ms = DTC_IDLE_POLL_MS;
			goto queue;
		}
		dtc->active = true;
		dtc->starts++;
		dtc->ticks = 0;
		dtc->cadence_us = 0;
	}

	dtc_tick(dtc, hottest);

	if (dtc->eff || dtc->integral || hottest >= dtc->release_mc / 10) {
		next_ms = dtc->interval_ms;
	} else {
		/* Idle until a sensor reaches the target again */
		dtc->active = false;
		next_ms = DTC_IDLE_POLL_MS;
	}

queue:
	dtc_apply(dtc);
	/* Relative to the end of the iteration, as iOS re-arms its timer */
	queue_delayed_work(dtc->wq, &dtc->work, msecs_to_jiffies(next_ms));
out:
	mutex_unlock(&dtc->lock);
}

static u32 *dtc_pct_limit(struct apple_dtc *dtc, struct device_attribute *attr);

static ssize_t ext_pct_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "%u\n", *dtc_pct_limit(dtc, attr));
}

static ssize_t ext_pct_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);
	u32 pct;
	int ret;

	ret = kstrtou32(buf, 10, &pct);
	if (ret)
		return ret;
	if (pct > DTC_PCT_NONE)
		return -ERANGE;

	guard(mutex)(&dtc->lock);
	dtc_check_heartbeat(dtc);
	*dtc_pct_limit(dtc, attr) = pct;
	dtc_apply(dtc);
	return count;
}
static DEVICE_ATTR(ext_cpu_pct, 0644, ext_pct_show, ext_pct_store);
static DEVICE_ATTR(ext_gpu_pct, 0644, ext_pct_show, ext_pct_store);

static u32 *dtc_pct_limit(struct apple_dtc *dtc, struct device_attribute *attr)
{
	return attr == &dev_attr_ext_cpu_pct ? &dtc->ext_cpu_pct : &dtc->ext_gpu_pct;
}

static ssize_t ext_die_target_mc_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "%d\n", dtc->ext_die_target_mc);
}

static ssize_t ext_die_target_mc_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);
	s32 target;
	int ret;

	ret = kstrtos32(buf, 10, &target);
	if (ret)
		return ret;

	guard(mutex)(&dtc->lock);
	dtc_check_heartbeat(dtc);
	/* 0, or the percent attributes' "none" value 101, clears the reduction. */
	if (target <= DTC_PCT_NONE)
		target = dtc->alarm_mc;
	target = clamp(target, dtc->release_mc, dtc->alarm_mc);
	if (target != dtc->ext_die_target_mc) {
		dtc->ext_die_target_mc = target;
		if (!dtc->active && !dtc->failsafe)
			mod_delayed_work(dtc->wq, &dtc->work, 0);
	}
	return count;
}
static DEVICE_ATTR_RW(ext_die_target_mc);

static ssize_t heartbeat_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "%u\n", dtc->heartbeat_ms);
}

static ssize_t heartbeat_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);
	u32 period;
	int ret;

	ret = kstrtou32(buf, 10, &period);
	if (ret)
		return ret;
	if (!period)
		return -EINVAL;

	guard(mutex)(&dtc->lock);
	dtc_check_heartbeat(dtc);
	if (dtc->failsafe) {
		if (!dtc->active)
			mod_delayed_work(dtc->wq, &dtc->work, 0);
		dtc->failsafe = false;
		dtc_apply(dtc);
	}
	dtc->heartbeat_ms = period;
	dtc->deadline = ktime_add_ms(ktime_get_boottime(),
				     max_t(u64, 3ULL * period, DTC_MIN_TIMEOUT_MS));
	dtc_arm_watchdog(dtc);
	return count;
}
static DEVICE_ATTR_RW(heartbeat);

static ssize_t failsafe_target_mc_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", dtc->failsafe_target_mc);
}
static DEVICE_ATTR_RO(failsafe_target_mc);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct apple_dtc *dtc = dev_get_drvdata(dev);

	guard(mutex)(&dtc->lock);
	return sysfs_emit(buf, "active=%u sensors=%u hottest_mc=%d target_mc=%d "
			  "eff=%u cpu_cap_khz=%u gpu_cap_khz=%d "
			  "heartbeat_ms=%u failsafe=%u starts=%llu actions=%llu ticks=%llu\n",
			  dtc->active, dtc->nsensors, dtc->hottest * 10, dtc_target_mc(dtc),
			  dtc->eff, dtc->cpu_cap,
			  dtc->gpu_cap == PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE ? 0 : dtc->gpu_cap,
			  dtc->heartbeat_ms, dtc->failsafe, dtc->starts, dtc->actions, dtc->ticks);
}
static DEVICE_ATTR_RO(status);

static struct attribute *apple_dtc_attrs[] = {
	&dev_attr_ext_cpu_pct.attr,
	&dev_attr_ext_gpu_pct.attr,
	&dev_attr_ext_die_target_mc.attr,
	&dev_attr_heartbeat.attr,
	&dev_attr_failsafe_target_mc.attr,
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(apple_dtc);

static int dtc_status_show(struct seq_file *m, void *unused)
{
	struct apple_dtc *dtc = m->private;
	unsigned int i;

	mutex_lock(&dtc->lock);
	seq_printf(m, "state: %s\n", dtc->active ? "active" : "idle");
	seq_printf(m, "starts: %llu\nactions: %llu\nticks: %llu\n",
		   dtc->starts, dtc->actions, dtc->ticks);
	seq_printf(m, "cadence_us: %lld (max %lld)\n",
		   dtc->cadence_us, dtc->cadence_max_us);
	seq_printf(m, "target: %d\nrelease: %d\n",
		   dtc_target_mc(dtc) / 10, dtc->release_mc / 10);
	seq_printf(m, "kp: 0x%x\nkits: 0x%x\ninterval_ms: %u\n",
		   dtc->kp, dtc->kits, dtc->interval_ms);
	seq_printf(m, "hottest: %d\nsensors:", dtc->hottest);
	for (i = 0; i < dtc->nsensors; i++)
		seq_printf(m, " %d", dtc->temp[i]);
	seq_printf(m, "\nintegral: %lld\neffort: %lld\neff: %u\n",
		   dtc->integral, dtc->effort, dtc->eff);
	if (dtc->cpu_nfreqs)
		seq_printf(m, "cpu_factor: 0x%x\ncpu_cap_khz: %u\n",
			   dtc->cpu_limit / 100, dtc->cpu_cap);
	if (dtc->gpu)
		seq_printf(m, "gpu_pct: %u\ngpu_cap_khz: %d\n", dtc->gpu_pct,
			   dtc->gpu_cap == PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE ?
			   0 : dtc->gpu_cap);
	mutex_unlock(&dtc->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dtc_status);

static void dtc_stop(void *data)
{
	struct apple_dtc *dtc = data;

	mutex_lock(&dtc->lock);
	dtc->stopping = true;
	mutex_unlock(&dtc->lock);
	cancel_delayed_work_sync(&dtc->watchdog);
	cancel_delayed_work_sync(&dtc->work);
}

static void dtc_debugfs_remove(void *dentry)
{
	debugfs_remove_recursive(dentry);
}

static int dtc_get_sensors(struct apple_dtc *dtc)
{
	struct device_node *np = dtc->dev->of_node;
	int i, n;

	n = of_count_phandle_with_args(np, "thermal-sensors",
				       "#thermal-sensor-cells");
	if (n <= 0 || n > DTC_MAX_SENSORS)
		return dev_err_probe(dtc->dev, -EINVAL,
				     "need 1 to %d thermal-sensors\n",
				     DTC_MAX_SENSORS);

	for (i = 0; i < n; i++) {
		struct of_phandle_args args;
		struct s8003_sensor *s;
		int ret;

		ret = of_parse_phandle_with_args(np, "thermal-sensors",
						 "#thermal-sensor-cells", i,
						 &args);
		if (ret)
			return ret;
		s = apple_s8003_thermal_get(dtc->dev, &args);
		of_node_put(args.np);
		if (IS_ERR(s))
			return dev_err_probe(dtc->dev, PTR_ERR(s),
					     "sensor %d\n", i);
		dtc->sensor[i] = s;
	}
	dtc->nsensors = n;

	return 0;
}

static void dtc_cpu_remove(void *data)
{
	struct apple_dtc *dtc = data;

	freq_qos_remove_request(&dtc->cpu_req);
}

static int dtc_get_cpu(struct apple_dtc *dtc)
{
	struct device *dev = dtc->dev;
	struct cpufreq_frequency_table *pos;
	struct cpufreq_policy *policy;
	struct device_node *cpu_np;
	unsigned int n = 0;
	int cpu, ret;

	cpu_np = of_parse_phandle(dev->of_node, "apple,cpu", 0);
	if (!cpu_np)
		return 0;
	cpu = of_cpu_node_to_id(cpu_np);
	of_node_put(cpu_np);
	if (cpu < 0)
		return dev_err_probe(dev, cpu, "invalid apple,cpu\n");

	policy = cpufreq_cpu_get(cpu);
	if (!policy)
		return dev_err_probe(dev, -EPROBE_DEFER, "no cpufreq policy\n");

	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		n++;
	if (!n) {
		cpufreq_cpu_put(policy);
		return dev_err_probe(dev, -ENODEV, "no CPU frequencies\n");
	}

	dtc->cpu_freqs = devm_kcalloc(dev, n, sizeof(*dtc->cpu_freqs),
				      GFP_KERNEL);
	if (!dtc->cpu_freqs) {
		cpufreq_cpu_put(policy);
		return -ENOMEM;
	}

	/* Sorted, as PMGR's state table is from slowest to fastest */
	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		unsigned int f = pos->frequency, i = dtc->cpu_nfreqs;

		while (i && dtc->cpu_freqs[i - 1] > f) {
			dtc->cpu_freqs[i] = dtc->cpu_freqs[i - 1];
			i--;
		}
		dtc->cpu_freqs[i] = f;
		dtc->cpu_nfreqs++;
	}

	/*
	 * Like cpufreq_cooling, keep the request but not the reference:
	 * holding the policy would block its removal.
	 */
	ret = freq_qos_add_request(&policy->constraints, &dtc->cpu_req,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	cpufreq_cpu_put(policy);
	if (ret < 0) {
		dtc->cpu_nfreqs = 0;
		return dev_err_probe(dev, ret, "CPU frequency request\n");
	}
	dtc->cpu_limit = 100 * DTC_ONE;

	return devm_add_action_or_reset(dev, dtc_cpu_remove, dtc);
}

static void dtc_gpu_remove(void *data)
{
	struct apple_dtc *dtc = data;

	dev_pm_qos_remove_request(&dtc->gpu_req);
	put_device(dtc->gpu);
}

static int dtc_get_gpu(struct apple_dtc *dtc)
{
	struct device *dev = dtc->dev;
	struct platform_device *pdev;
	struct device_node *gpu_np;
	int ret;

	gpu_np = of_parse_phandle(dev->of_node, "apple,gpu", 0);
	if (!gpu_np)
		return 0;
	if (!of_device_is_available(gpu_np)) {
		of_node_put(gpu_np);
		return 0;
	}
	pdev = of_find_device_by_node(gpu_np);
	of_node_put(gpu_np);
	if (!pdev)
		return dev_err_probe(dev, -EPROBE_DEFER, "no GPU device\n");

	/* devfreq applies it once the GPU driver adds its devfreq device */
	ret = dev_pm_qos_add_request(&pdev->dev, &dtc->gpu_req,
				     DEV_PM_QOS_MAX_FREQUENCY,
				     PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE);
	if (ret < 0) {
		put_device(&pdev->dev);
		return dev_err_probe(dev, ret, "GPU frequency request\n");
	}
	dtc->gpu = &pdev->dev;
	dtc->gpu_pct = 100;
	dtc->gpu_cap = PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE;

	return devm_add_action_or_reset(dev, dtc_gpu_remove, dtc);
}

static int apple_dtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_dtc *dtc;
	struct dentry *dentry;
	u32 target = DTC_DEFAULT_TARGET, release = DTC_DEFAULT_RELEASE;
	u32 interval = DTC_DEFAULT_INTERVAL;
	int ret;

	dtc = devm_kzalloc(dev, sizeof(*dtc), GFP_KERNEL);
	if (!dtc)
		return -ENOMEM;
	dtc->dev = dev;

	dtc->kp = DTC_DEFAULT_KP;
	dtc->kits = DTC_DEFAULT_KITS;
	of_property_read_u32(np, "apple,target-millicelsius", &target);
	of_property_read_u32(np, "apple,release-millicelsius", &release);
	of_property_read_u32(np, "apple,loop-interval-ms", &interval);
	of_property_read_u32(np, "apple,loop-kp", &dtc->kp);
	of_property_read_u32(np, "apple,loop-kits", &dtc->kits);
	if (!interval || target > 200000 || release > target)
		return dev_err_probe(dev, -EINVAL, "invalid loop parameters\n");
	dtc->alarm_mc = target;
	dtc->release_mc = release;
	dtc->ext_die_target_mc = target;
	dtc->ext_cpu_pct = DTC_PCT_NONE;
	dtc->ext_gpu_pct = DTC_PCT_NONE;
	dtc->failsafe_target_mc = DTC_DEFAULT_TARGET;
	of_property_read_u32(np, "apple,failsafe-target-millicelsius",
			     &dtc->failsafe_target_mc);
	if (dtc->failsafe_target_mc > 200000)
		return dev_err_probe(dev, -EINVAL, "invalid failsafe target\n");
	of_property_read_u32(np, "apple,gpu-max-power-mw", &dtc->gpu_max_power_mw);
	dtc->interval_ms = interval;

	ret = devm_mutex_init(dev, &dtc->lock);
	if (ret)
		return ret;

	ret = dtc_get_sensors(dtc);
	if (ret)
		return ret;
	ret = dtc_get_cpu(dtc);
	if (ret)
		return ret;
	ret = dtc_get_gpu(dtc);
	if (ret)
		return ret;

	/* A thermal loop: high priority, stopped across system suspend */
	dtc->wq = devm_alloc_workqueue(dev, "apple-dietempctl",
				       WQ_UNBOUND | WQ_HIGHPRI | WQ_FREEZABLE, 1);
	if (!dtc->wq)
		return -ENOMEM;
	INIT_DELAYED_WORK(&dtc->work, dtc_work);
	INIT_DELAYED_WORK(&dtc->watchdog, dtc_watchdog);
	ret = devm_add_action(dev, dtc_stop, dtc);
	if (ret)
		return ret;

	dentry = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("status", 0444, dentry, dtc, &dtc_status_fops);
	ret = devm_add_action_or_reset(dev, dtc_debugfs_remove, dentry);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, dtc);
	queue_delayed_work(dtc->wq, &dtc->work, 0);
	dev_info(dev, "%u sensors, target %u mC, release %u mC, kp 0x%x, kits 0x%x, %u ms\n",
		 dtc->nsensors, target, release, dtc->kp, dtc->kits, interval);

	return 0;
}

static const struct of_device_id apple_dtc_of_match[] = {
	{ .compatible = "apple,t7000-dietempctl" },
	{ .compatible = "apple,s8000-dietempctl" },
	{ .compatible = "apple,s8003-dietempctl" },
	{ .compatible = "apple,t8010-dietempctl" },
	{ .compatible = "apple,dietempctl" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_dtc_of_match);

static struct platform_driver apple_dtc_driver = {
	.probe = apple_dtc_probe,
	.driver = {
		.name = "apple-dietempctl",
		.of_match_table = apple_dtc_of_match,
		.dev_groups = apple_dtc_groups,
	},
};
module_platform_driver(apple_dtc_driver);

MODULE_DESCRIPTION("Apple A8, A9 and A10 die temperature controller");
MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_LICENSE("GPL");

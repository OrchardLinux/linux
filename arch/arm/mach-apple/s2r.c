// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L8945X (A5X, iPad 3) Suspend-to-RAM (S2R) via D1974 PMU + signed LLB.
 *
 * Protocol (verified against iOS 8.4.1 12H321 kernelcache/iBoot and 10A403 LLB):
 *   - iBoot computes the per-device 16-byte SleepToken using the hardware UID
 *     AES key and places it at physical DRAM 0x80000090.  Linux reserves
 *     0x80000000..0x801fffff (no-map), so the token remains intact across boots.
 *   - On suspend, Linux places the reset trampoline at 0x80000000 pointing to
 *     apple_s5l_s2r_resume, writes "XSOMPSUS" at 0x80000080, flushes L1/PL310
 *     L2 caches, requests D1974 hibernate (0x1f |= 0x02, 0xb6 |= 0x80), and
 *     drives KEEPACT (SoC GPIO 58) low.
 *   - On wake, BootROM -> LLB sees PMU 0xb6 bit 7 and HIB_WAKE, brings LPDDR2
 *     out of self-refresh, verifies and clears "XSOMPSUS" at 0x80000080,
 *     validates the SleepToken at 0x80000090 (leaving it intact for future
 *     cycles), remaps 0x0 -> 0x80000000, and jumps to physical 0x0.
 */

#define pr_fmt(fmt) "apple-s2r: " fmt

#include <linux/apple-pmu-i2c.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/suspend.h>

#include <asm/barrier.h>
#include <asm/cacheflush.h>
#include <asm/memory.h>
#include <asm/outercache.h>
#include <asm/suspend.h>

#define S2R_TRAMP_INSN		0x00
#define S2R_TRAMP_TARGET	0x04
#define S2R_MAGIC_LO		0x80
#define S2R_MAGIC_HI		0x84
#define S2R_TOKEN_OFF		0x90
#define S2R_MARK_ENTER		0xc0
#define S2R_MARK_WAKE		0xc4

#define ARM_LDR_PC_PC_M4	0xe51ff004	/* ldr pc, [pc, #-4] */
#define S2R_MAGIC_XSOM		0x4d4f5358U	/* "XSOM" */
#define S2R_MAGIC_PSUS		0x53555350U	/* "PSUS" */

#define S5L8945X_GPIO_PHYS	0x3fa00000UL
#define S5L8945X_KEEPACT_PIN	58		/* port 7 pin 2 (ADT 0x702) */
#define S5L8945X_GPIO_OUT_LO	0x00000202U	/* CFG_DONE | IRQ_OUT | DATA=0 */
#define S5L8945X_GPIO_OUT_HI	0x00000203U	/* CFG_DONE | IRQ_OUT | DATA=1 */

#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "apple_s2r."

static unsigned int s2r_resumes;
module_param_named(resumes, s2r_resumes, uint, 0444);

static unsigned int s2r_aborts;
module_param_named(aborts, s2r_aborts, uint, 0444);

void apple_s5l_cpu_resume(void);
void apple_s5l_s2r_resume(void);
void apple_s5l_cif_l2_restore(void);

static void __iomem *s2r_page;
static void __iomem *s2r_gpio;

static bool apple_s5l_s2r_has_token(void)
{
	u32 acc = 0;
	int i;

	for (i = 0; i < 4; i++)
		acc |= readl_relaxed(s2r_page + S2R_TOKEN_OFF + i * 4);
	return acc != 0;
}

static void apple_s5l_keepact_set(bool high)
{
	u32 reg = S5L8945X_KEEPACT_PIN * 4;
	u32 val = high ? S5L8945X_GPIO_OUT_HI : S5L8945X_GPIO_OUT_LO;

	writel_relaxed(val & ~BIT(9), s2r_gpio + reg);
	writel(val, s2r_gpio + reg);
}

static int apple_s5l_s2r_finish(unsigned long arg)
{
	int ret, tries;

	/* Program reset trampoline -> apple_s5l_s2r_resume and write "XSOMPSUS". */
	writel_relaxed(ARM_LDR_PC_PC_M4, s2r_page + S2R_TRAMP_INSN);
	writel_relaxed(__pa_symbol(apple_s5l_s2r_resume), s2r_page + S2R_TRAMP_TARGET);
	writel_relaxed(0x53325231U, s2r_page + S2R_MARK_ENTER);
	writel_relaxed(0, s2r_page + S2R_MARK_WAKE);
	writel_relaxed(S2R_MAGIC_XSOM, s2r_page + S2R_MAGIC_LO);
	writel_relaxed(S2R_MAGIC_PSUS, s2r_page + S2R_MAGIC_HI);
	dsb(sy);

	/* Flush all L1 and PL310 L2 dirty lines to LPDDR2 before power drop. */
	flush_cache_all();
	outer_flush_all();
	outer_disable();
	dsb(sy);

	/* Request D1974 hibernate (0x1f |= 0x02, 0xb6 |= 0x80) over polled I2C0. */
	ret = apple_pmu_i2c_go_hib_atomic();
	if (ret) {
		pr_err("D1974 go hib failed: %d\n", ret);
		goto abort;
	}

	/* Flush any L1 lines dirtied by the I2C transfer before power drops. */
	flush_cache_all();
	dsb(sy);

	/* Drop KEEPACT: D1974 puts LPDDR2 into self-refresh and cuts VDD_CPU/SOC. */
	apple_s5l_keepact_set(false);
	dsb(sy);

	/* Wait for PMU to cut power; if still alive after ~2 s, safely abort. */
	for (tries = 0; tries < 200; tries++) {
		wfi();
		mdelay(10);
	}

	pr_warn("PMU did not cut power within 2 s (VBUS attached?), aborting S2R\n");
	apple_s5l_keepact_set(true);
	apple_pmu_i2c_abort_hib_atomic();

abort:
	writel_relaxed(0, s2r_page + S2R_MAGIC_LO);
	writel_relaxed(0, s2r_page + S2R_MAGIC_HI);
	writel_relaxed(__pa_symbol(apple_s5l_cpu_resume), s2r_page + S2R_TRAMP_TARGET);
	dsb(sy);
	apple_s5l_cif_l2_restore();
	outer_resume();
	s2r_aborts++;
	return 1;
}

static int apple_s5l_s2r_enter(suspend_state_t state)
{
	int ret;

	if (state != PM_SUSPEND_MEM)
		return -EINVAL;
	if (!s2r_page || !s2r_gpio)
		return -ENODEV;
	if (!apple_s5l_s2r_has_token()) {
		pr_err("no SleepToken at 0x80000090; refusing S2R\n");
		return -ENODEV;
	}

	ret = cpu_suspend(0, apple_s5l_s2r_finish);
	if (ret)
		return -EBUSY;

	/* Returned from cpu_resume via LLB! Restore CIF + PL310 L2 cache. */
	apple_s5l_cif_l2_restore();
	outer_resume();

	/* Restore D1974 IRQ masks / reg 0x3f / bank1 0x1b3 / boot flags and drain events. */
	apple_pmu_i2c_resume_hib_atomic();

	/* Restore SMP idle trampoline target for CPU1. */
	writel_relaxed(__pa_symbol(apple_s5l_cpu_resume), s2r_page + S2R_TRAMP_TARGET);
	dsb(sy);

	s2r_resumes++;
	pr_info("resumed via LLB! count=%u enter=%#x wake=%#x\n",
		s2r_resumes,
		readl_relaxed(s2r_page + S2R_MARK_ENTER),
		readl_relaxed(s2r_page + S2R_MARK_WAKE));
	return 0;
}

static const struct platform_suspend_ops apple_s5l_s2r_ops = {
	.valid = suspend_valid_only_mem,
	.enter = apple_s5l_s2r_enter,
};

static int __init apple_s5l_s2r_init(void)
{
	struct device_node *cpus, *page;
	struct resource res;

	if (!of_machine_is_compatible("apple,s5l8945x"))
		return 0;

	cpus = of_find_node_by_path("/cpus");
	page = cpus ? of_parse_phandle(cpus, "apple,cpu-reset-page", 0) : NULL;
	of_node_put(cpus);
	if (!page || of_address_to_resource(page, 0, &res)) {
		of_node_put(page);
		pr_warn("no apple,cpu-reset-page; S2R disabled\n");
		return 0;
	}
	of_node_put(page);

	s2r_page = ioremap(res.start, 0x100);
	s2r_gpio = ioremap(S5L8945X_GPIO_PHYS, 0x1000);
	if (!s2r_page || !s2r_gpio) {
		pr_err("failed to map reset page or GPIO for S2R\n");
		return -ENOMEM;
	}

	if (!apple_s5l_s2r_has_token()) {
		pr_warn("0x80000090 SleepToken is empty; S2R not registered\n");
		return 0;
	}

	/* Keep s2idle as the default until VBUS-aware policy is wired in;
	 * users/udev opt in via: echo deep > /sys/power/mem_sleep */
	if (mem_sleep_default == PM_SUSPEND_MAX)
		mem_sleep_default = PM_SUSPEND_TO_IDLE;

	suspend_set_ops(&apple_s5l_s2r_ops);
	pr_info("S5L8945X S2R registered (SleepToken present, default=s2idle, opt-in=deep)\n");
	return 0;
}
late_initcall(apple_s5l_s2r_init);

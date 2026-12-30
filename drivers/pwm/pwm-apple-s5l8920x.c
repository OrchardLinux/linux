// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * Driver for the three channel PWM/timer block of older Apple SoCs
 *
 * This is the "pwm,s5l8920x" block of Apple's device trees. It is a different
 * block from the single channel FPWM that pwm-apple.c drives.
 *
 * Limitations:
 * - Only the continuous output mode is implemented. The hardware can also emit
 *   single pulses and measure an input signal.
 * - It is not known whether a running period is completed when the counters or
 *   the control register are written.
 * - A disabled channel drives its output low.
 * - 100% duty cycle is not possible: with a low count of zero the output stays
 *   low. The low time is at least one clock cycle.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/time64.h>

#define S5L_PWM_NUM_CHANNELS	3

#define S5L_PWM_HIGH(ch)	(0x00 + (ch) * 8)
#define S5L_PWM_LOW(ch)		(0x04 + (ch) * 8)
#define S5L_PWM_CTRL(ch)	(0x18 + (ch) * 4)

#define S5L_PWM_CTRL_ENABLE		BIT(0)
/* Set together with ENABLE to start a channel, clears itself */
#define S5L_PWM_CTRL_UPDATE		BIT(1)
#define S5L_PWM_CTRL_OUTPUT_ENABLE	BIT(14)

struct s5l_pwm {
	void __iomem *base;
	unsigned long clkrate;
};

static inline struct s5l_pwm *to_s5l_pwm(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static int s5l_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			 const struct pwm_state *state)
{
	struct s5l_pwm *s5l = to_s5l_pwm(chip);
	u64 period, high;

	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;

	if (!state->enabled) {
		writel(S5L_PWM_CTRL_OUTPUT_ENABLE,
		       s5l->base + S5L_PWM_CTRL(pwm->hwpwm));
		return 0;
	}

	period = mul_u64_u64_div_u64(s5l->clkrate, state->period, NSEC_PER_SEC);
	if (!period)
		return -EINVAL;
	period = min_t(u64, period, U32_MAX);

	high = mul_u64_u64_div_u64(s5l->clkrate, state->duty_cycle,
				   NSEC_PER_SEC);
	high = min(high, period - 1);

	/* A zero high count is not known to be valid: hold the output instead */
	if (!high) {
		writel(S5L_PWM_CTRL_OUTPUT_ENABLE,
		       s5l->base + S5L_PWM_CTRL(pwm->hwpwm));
		return 0;
	}

	writel(high, s5l->base + S5L_PWM_HIGH(pwm->hwpwm));
	writel(period - high, s5l->base + S5L_PWM_LOW(pwm->hwpwm));
	writel(S5L_PWM_CTRL_ENABLE | S5L_PWM_CTRL_UPDATE |
	       S5L_PWM_CTRL_OUTPUT_ENABLE,
	       s5l->base + S5L_PWM_CTRL(pwm->hwpwm));

	return 0;
}

static int s5l_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			     struct pwm_state *state)
{
	struct s5l_pwm *s5l = to_s5l_pwm(chip);
	u32 high, low, ctrl;

	high = readl(s5l->base + S5L_PWM_HIGH(pwm->hwpwm));
	low = readl(s5l->base + S5L_PWM_LOW(pwm->hwpwm));
	ctrl = readl(s5l->base + S5L_PWM_CTRL(pwm->hwpwm));

	state->enabled = (ctrl & S5L_PWM_CTRL_ENABLE) &&
			 (ctrl & S5L_PWM_CTRL_OUTPUT_ENABLE);
	state->polarity = PWM_POLARITY_NORMAL;
	/* 33 bits times 30 bits: no overflow */
	state->duty_cycle = DIV64_U64_ROUND_UP((u64)high * NSEC_PER_SEC,
					       s5l->clkrate);
	state->period = DIV64_U64_ROUND_UP(((u64)high + low) * NSEC_PER_SEC,
					   s5l->clkrate);

	return 0;
}

static const struct pwm_ops s5l_pwm_ops = {
	.apply = s5l_pwm_apply,
	.get_state = s5l_pwm_get_state,
};

static int s5l_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwm_chip *chip;
	struct s5l_pwm *s5l;
	struct clk *clk;
	int ret;

	chip = devm_pwmchip_alloc(dev, S5L_PWM_NUM_CHANNELS, sizeof(*s5l));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	s5l = to_s5l_pwm(chip);

	s5l->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(s5l->base))
		return PTR_ERR(s5l->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "unable to get the clock\n");

	s5l->clkrate = clk_get_rate(clk);
	if (!s5l->clkrate || s5l->clkrate > NSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate %lu\n",
				     s5l->clkrate);

	chip->ops = &s5l_pwm_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "unable to add the pwm chip\n");

	return 0;
}

static const struct of_device_id s5l_pwm_of_match[] = {
	{ .compatible = "apple,s5l8920x-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5l_pwm_of_match);

static struct platform_driver s5l_pwm_driver = {
	.probe = s5l_pwm_probe,
	.driver = {
		.name = "apple-s5l8920x-pwm",
		.of_match_table = s5l_pwm_of_match,
	},
};
module_platform_driver(s5l_pwm_driver);

MODULE_DESCRIPTION("Apple S5L8920X PWM driver");
MODULE_LICENSE("Dual MIT/GPL");

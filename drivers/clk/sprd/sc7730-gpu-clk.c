// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spreadtrum SC7730 GPU clock driver
 *
 * The mux and divider of the GPU's core clock sit in the GPU's own power
 * domain and fall back to 256 MHz with every power-down. The driver keeps
 * the setting and writes it whenever the clock is enabled: by then the clock
 * framework has resumed this device, and with it the power domain, and the
 * selected source runs.
 *
 * The registers run from the selected source, and the bus hangs on an access
 * without it. A disabled clock therefore goes back to the reset source, which
 * this driver keeps running. Consumers have to disable the clock before
 * system suspend, because the power domain goes off then.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

#define GPU_CLK_CTRL		0x04
#define GPU_CLK_SEL		GENMASK(2, 0)
#define GPU_CLK_SEL_RESET	2
#define GPU_CLK_DIV		GENMASK(5, 4)
#define GPU_CLK_DIV_MAX		4

struct sc7730_gpu_clk {
	struct clk_hw hw;
	void __iomem *base;
	spinlock_t lock;	/* protects ctrl and enabled */
	u32 ctrl;
	bool enabled;
};

/* In the order of GPU_CLK_SEL */
static const struct clk_parent_data sc7730_gpu_clk_parents[] = {
	{ .fw_name = "153m6" },
	{ .fw_name = "208m" },
	{ .fw_name = "256m" },
	{ .fw_name = "512m" },
	{ .fw_name = "312m" },
	{ .fw_name = "384m" },
	{ .fw_name = "460m8" },
};

static struct sc7730_gpu_clk *to_sc7730_gpu_clk(struct clk_hw *hw)
{
	return container_of(hw, struct sc7730_gpu_clk, hw);
}

static void sc7730_gpu_clk_update(struct sc7730_gpu_clk *gpu, u32 mask, u32 val)
{
	guard(spinlock_irqsave)(&gpu->lock);

	gpu->ctrl = (gpu->ctrl & ~mask) | val;
	if (gpu->enabled)
		writel(gpu->ctrl, gpu->base + GPU_CLK_CTRL);
}

static int sc7730_gpu_clk_enable(struct clk_hw *hw)
{
	struct sc7730_gpu_clk *gpu = to_sc7730_gpu_clk(hw);

	guard(spinlock_irqsave)(&gpu->lock);

	writel(gpu->ctrl, gpu->base + GPU_CLK_CTRL);
	gpu->enabled = true;

	return 0;
}

static void sc7730_gpu_clk_disable(struct clk_hw *hw)
{
	struct sc7730_gpu_clk *gpu = to_sc7730_gpu_clk(hw);

	guard(spinlock_irqsave)(&gpu->lock);

	gpu->enabled = false;
	writel(FIELD_PREP(GPU_CLK_SEL, GPU_CLK_SEL_RESET),
	       gpu->base + GPU_CLK_CTRL);
}

static u8 sc7730_gpu_clk_get_parent(struct clk_hw *hw)
{
	return FIELD_GET(GPU_CLK_SEL, to_sc7730_gpu_clk(hw)->ctrl);
}

static int sc7730_gpu_clk_set_parent(struct clk_hw *hw, u8 index)
{
	sc7730_gpu_clk_update(to_sc7730_gpu_clk(hw), GPU_CLK_SEL,
			      FIELD_PREP(GPU_CLK_SEL, index));

	return 0;
}

static unsigned long sc7730_gpu_clk_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	u32 ctrl = to_sc7730_gpu_clk(hw)->ctrl;

	return DIV_ROUND_UP(parent_rate, FIELD_GET(GPU_CLK_DIV, ctrl) + 1);
}

static int sc7730_gpu_clk_determine_rate(struct clk_hw *hw,
					 struct clk_rate_request *req)
{
	unsigned long best = 0;
	unsigned int i, div;

	for (i = 0; i < clk_hw_get_num_parents(hw); i++) {
		struct clk_hw *parent = clk_hw_get_parent_by_index(hw, i);
		unsigned long parent_rate, rate;

		if (!parent)
			continue;
		parent_rate = clk_hw_get_rate(parent);

		for (div = 1; div <= GPU_CLK_DIV_MAX; div++) {
			rate = DIV_ROUND_UP(parent_rate, div);
			if (rate > req->rate || rate <= best)
				continue;
			best = rate;
			req->best_parent_hw = parent;
			req->best_parent_rate = parent_rate;
		}
	}
	if (!best)
		return -EINVAL;

	req->rate = best;

	return 0;
}

static int sc7730_gpu_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	unsigned int div = clamp(DIV_ROUND_UP(parent_rate, rate), 1,
				 GPU_CLK_DIV_MAX);

	sc7730_gpu_clk_update(to_sc7730_gpu_clk(hw), GPU_CLK_DIV,
			      FIELD_PREP(GPU_CLK_DIV, div - 1));

	return 0;
}

static const struct clk_ops sc7730_gpu_clk_ops = {
	.enable		= sc7730_gpu_clk_enable,
	.disable	= sc7730_gpu_clk_disable,
	.get_parent	= sc7730_gpu_clk_get_parent,
	.set_parent	= sc7730_gpu_clk_set_parent,
	.recalc_rate	= sc7730_gpu_clk_recalc_rate,
	.determine_rate	= sc7730_gpu_clk_determine_rate,
	.set_rate	= sc7730_gpu_clk_set_rate,
};

static int sc7730_gpu_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc7730_gpu_clk *gpu;
	struct clk *clk;
	int ret;

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;

	gpu->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gpu->base))
		return PTR_ERR(gpu->base);

	/* The source that the reset value selects */
	clk = devm_clk_get_enabled(dev, "256m");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no 256 MHz source\n");

	/* The clock framework takes the runtime PM state at registration */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	spin_lock_init(&gpu->lock);
	gpu->ctrl = FIELD_PREP(GPU_CLK_SEL, GPU_CLK_SEL_RESET);
	gpu->hw.init = CLK_HW_INIT_PARENTS_DATA("gpu", sc7730_gpu_clk_parents,
						&sc7730_gpu_clk_ops, 0);
	ret = devm_clk_hw_register(dev, &gpu->hw);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &gpu->hw);
}

static const struct of_device_id sc7730_gpu_clk_of_match[] = {
	{ .compatible = "sprd,sc7730-gpu-clk" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc7730_gpu_clk_of_match);

static struct platform_driver sc7730_gpu_clk_driver = {
	.probe	= sc7730_gpu_clk_probe,
	.driver	= {
		.name		= "sc7730-gpu-clk",
		.of_match_table	= sc7730_gpu_clk_of_match,
	},
};
module_platform_driver(sc7730_gpu_clk_driver);

MODULE_DESCRIPTION("Spreadtrum SC7730 GPU clock driver");
MODULE_LICENSE("GPL");

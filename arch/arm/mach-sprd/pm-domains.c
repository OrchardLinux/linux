// SPDX-License-Identifier: GPL-2.0
/*
 * Power domains of the SC7730 PMU as generic PM domains, so that drivers
 * get them through "power-domains" and runtime PM: GPU_TOP (Mali-400 MP2)
 * and MM_TOP (camera, video).
 *
 * Each domain has a PD_*_CFG register in the PMU (0x402b0000): bit 25
 * forces it off, bit 24 would let the PMU switch it off on its own in
 * deep sleep (left off), bits 23:0 are power-up delays. Its state is a
 * nibble in PWR_STATUS0_DBG, 0 = on, 7 = off. Behind the domain sits an
 * AXI/AHB enable bit in AON_APB EB0, a gate clock here because the register
 * is shared with the keypad and others. Sequence as in the vendor
 * Mali glue (drivers/gpu/mali400/r4p1/platform/sc8830/mali_platform.c):
 * delays 1/1/1, clear FORCE_SHUTDOWN, wait for state 0, 100 us, enable.
 *
 * The GPU's core clock mux lives inside the domain (GPU_APB CLK_CTRL, SEL
 * bits 2:0, DIV bits 5:4) and loses its setting with it,
 * so it is programmed here on every power-up: 384 MHz, TDPLL / 2, one of
 * the vendor's own operating points (the reset value is 256 MHz, TDPLL / 3).
 * The vendor's other fast sources hang off the modem PLLs (312 MHz =
 * CPLL / 2, 460.8 MHz = WPLL / 2) that do not run for the AP here:
 * selecting 312 MHz hung the GPU bus. A clock driver would read the mux
 * while the domain is off. Each source has its own gate towards the GPU in
 * the PMU (vendor scx30g3-clocks.dtsi, clk_*_gpu_gate). The SM-T280's
 * bootloader only opens the one of the reset source, and the bus hangs on a
 * GPU access without a clock, so the gates are opened before the mux is
 * switched.
 *
 * Bring-up glue until there is a power domain driver for this SoC.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>

#define PD_FORCE_SHUTDOWN	BIT(25)
#define PD_AUTO_SHUTDOWN	BIT(24)
#define PD_DELAYS_MASK		GENMASK(23, 0)
#define PD_DELAYS		0x010101
#define PWR_STATUS0_DBG		0xbc
#define GPU_CLK_GATE		0x11c
#define GPU_CLK_GATE_256M	BIT(3)
#define GPU_CLK_GATE_384M	BIT(5)

#define GPU_APB_CLK_CTRL	0x04
#define GPU_CLK_SEL		GENMASK(2, 0)
#define GPU_CLK_DIV		GENMASK(5, 4)
#define GPU_CLK_SEL_384M	5

enum { SC7730_PD_GPU, SC7730_PD_MM, SC7730_NR_PDS };

struct sc7730_pd_data {
	const char *name;	/* also of its bus enable clock */
	u32 cfg;		/* PD_*_CFG offset in the PMU */
	u32 state_shift;	/* nibble in PWR_STATUS0_DBG */
};

static const struct sc7730_pd_data sc7730_pd_data[SC7730_NR_PDS] = {
	[SC7730_PD_GPU] = { "gpu", 0x20, 24 },
	[SC7730_PD_MM]  = { "mm",  0x1c, 28 },
};

struct sc7730_pd {
	struct generic_pm_domain genpd;
	const struct sc7730_pd_data *data;
	struct sc7730_pds *pds;
	struct clk *bus;
};

struct sc7730_pds {
	void __iomem *pmu, *gpu_apb;
	struct device *dev;
	struct sc7730_pd pd[SC7730_NR_PDS];
	struct generic_pm_domain *domains[SC7730_NR_PDS];
	struct genpd_onecell_data onecell;
};

/* No PMU register is shared between domains, and genpd locks each domain */
static void sc7730_pd_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

static int sc7730_pd_power_on(struct generic_pm_domain *genpd)
{
	struct sc7730_pd *pd = container_of(genpd, struct sc7730_pd, genpd);
	struct sc7730_pds *pds = pd->pds;
	const struct sc7730_pd_data *d = pd->data;
	u32 v;
	int ret;

	sc7730_pd_rmw(pds->pmu + d->cfg,
		      PD_FORCE_SHUTDOWN | PD_AUTO_SHUTDOWN | PD_DELAYS_MASK,
		      PD_DELAYS);
	ret = readl_poll_timeout(pds->pmu + PWR_STATUS0_DBG, v,
				 !((v >> d->state_shift) & 0xf), 50, 100000);
	if (ret) {
		dev_err(pds->dev, "%s domain does not power up (status %08x)\n",
			d->name, v);
		return ret;
	}
	usleep_range(100, 200);
	if (d == &sc7730_pd_data[SC7730_PD_GPU])
		sc7730_pd_rmw(pds->pmu + GPU_CLK_GATE, 0,
			      GPU_CLK_GATE_256M | GPU_CLK_GATE_384M);
	ret = clk_prepare_enable(pd->bus);
	if (ret) {
		sc7730_pd_rmw(pds->pmu + d->cfg, 0, PD_FORCE_SHUTDOWN);
		return ret;
	}

	if (d == &sc7730_pd_data[SC7730_PD_GPU])
		writel(FIELD_PREP(GPU_CLK_SEL, GPU_CLK_SEL_384M) |
		       FIELD_PREP(GPU_CLK_DIV, 0),
		       pds->gpu_apb + GPU_APB_CLK_CTRL);
	return 0;
}

static int sc7730_pd_power_off(struct generic_pm_domain *genpd)
{
	struct sc7730_pd *pd = container_of(genpd, struct sc7730_pd, genpd);
	struct sc7730_pds *pds = pd->pds;
	const struct sc7730_pd_data *d = pd->data;

	clk_disable_unprepare(pd->bus);
	sc7730_pd_rmw(pds->pmu + d->cfg, 0, PD_FORCE_SHUTDOWN);
	return 0;
}

static int sc7730_pds_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc7730_pds *pds;
	struct resource *res;
	int i, ret;

	pds = devm_kzalloc(dev, sizeof(*pds), GFP_KERNEL);
	if (!pds)
		return -ENOMEM;
	pds->dev = dev;

	/* the CPU bring-up uses the PMU too: no request */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pmu");
	if (!res)
		return -EINVAL;
	pds->pmu = devm_ioremap(dev, res->start, resource_size(res));
	if (!pds->pmu)
		return -ENOMEM;
	/* only touched while the GPU domain is on */
	pds->gpu_apb = devm_platform_ioremap_resource_byname(pdev, "gpu-apb");
	if (IS_ERR(pds->gpu_apb))
		return PTR_ERR(pds->gpu_apb);

	for (i = 0; i < SC7730_NR_PDS; i++) {
		pds->pd[i].bus = devm_clk_get(dev, sc7730_pd_data[i].name);
		if (IS_ERR(pds->pd[i].bus))
			return dev_err_probe(dev, PTR_ERR(pds->pd[i].bus),
					     "no %s bus clock\n",
					     sc7730_pd_data[i].name);
	}

	for (i = 0; i < SC7730_NR_PDS; i++) {
		struct sc7730_pd *pd = &pds->pd[i];
		u32 st = readl(pds->pmu + PWR_STATUS0_DBG);
		bool off;

		pd->data = &sc7730_pd_data[i];
		pd->pds = pds;
		pd->genpd.name = pd->data->name;
		pd->genpd.power_on = sc7730_pd_power_on;
		pd->genpd.power_off = sc7730_pd_power_off;
		/*
		 * Off unless the bootloader left it on. Then its gates and
		 * clocks may still differ from what power_on() sets up. genpd
		 * switches unused domains off later.
		 */
		off = (st >> pd->data->state_shift) & 0xf;
		if (!off) {
			ret = sc7730_pd_power_on(&pd->genpd);
			if (ret)
				goto err_remove;
		}
		ret = pm_genpd_init(&pd->genpd, NULL, off);
		if (ret)
			goto err_remove;
		pds->domains[i] = &pd->genpd;
		dev_info(dev, "%s domain %s at boot\n", pd->data->name,
			 off ? "off" : "on");
	}

	pds->onecell.domains = pds->domains;
	pds->onecell.num_domains = SC7730_NR_PDS;
	ret = of_genpd_add_provider_onecell(dev->of_node, &pds->onecell);
	if (ret)
		goto err_remove;
	return 0;

err_remove:
	while (i--)
		pm_genpd_remove(&pds->pd[i].genpd);
	return ret;
}

static const struct of_device_id sc7730_pds_of_match[] = {
	{ .compatible = "sprd,sc7730-pmu-domains" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc7730_pds_of_match);

static struct platform_driver sc7730_pds_driver = {
	.probe = sc7730_pds_probe,
	.driver = {
		.name = "sc7730-pmu-domains",
		.of_match_table = sc7730_pds_of_match,
		.suppress_bind_attrs = true,
	},
};
/* no exit: the domains stay in use */
builtin_platform_driver(sc7730_pds_driver);

MODULE_DESCRIPTION("Spreadtrum SC7730 PMU power domains");
MODULE_LICENSE("GPL");

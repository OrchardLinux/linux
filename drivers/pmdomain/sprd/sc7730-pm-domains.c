// SPDX-License-Identifier: GPL-2.0
/*
 * Power domains of the SC7730 PMU as generic PM domains, so that drivers
 * get them through "power-domains" and runtime PM: GPU_TOP (Mali-400 MP2)
 * and MM_TOP (camera, video).
 *
 * Each domain has a PD_*_CFG register in the PMU: bit 25 forces it off,
 * bit 24 would let the PMU switch it off on its own in deep sleep (left
 * off), bits 23:0 are power-up delays. Its state is a nibble in
 * PWR_STATUS0_DBG, 0 = on, 7 = off. Behind the domain sits an AXI/AHB
 * enable bit, a clock here. Sequence as in the vendor Mali glue
 * (drivers/gpu/mali400/r4p1/platform/sc8830/mali_platform.c):
 * delays 1/1/1, clear FORCE_SHUTDOWN, wait for state 0, 100 us, enable.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#include <dt-bindings/power/sprd,sc7730-power.h>

#define PD_FORCE_SHUTDOWN	BIT(25)
#define PD_AUTO_SHUTDOWN	BIT(24)
#define PD_DELAYS_MASK		GENMASK(23, 0)
#define PD_CFG_MASK		(PD_FORCE_SHUTDOWN | PD_AUTO_SHUTDOWN | \
				 PD_DELAYS_MASK)
#define PD_DELAYS		0x010101
#define PWR_STATUS0_DBG		0xbc
#define PWR_STATE_MASK		0xfU

struct sc7730_pd_data {
	const char *name;	/* also of its bus enable clock */
	u32 cfg;		/* PD_*_CFG offset in the PMU */
	u32 state_shift;	/* nibble in PWR_STATUS0_DBG */
};

static const struct sc7730_pd_data sc7730_pd_data[] = {
	[SC7730_PD_GPU] = { "gpu", 0x20, 24 },
	[SC7730_PD_MM]  = { "mm",  0x1c, 28 },
};

#define SC7730_NR_PDS		ARRAY_SIZE(sc7730_pd_data)

struct sc7730_pd {
	struct generic_pm_domain genpd;
	const struct sc7730_pd_data *data;
	struct sc7730_pds *pds;
	struct clk *bus;
};

struct sc7730_pds {
	struct regmap *pmu;
	struct device *dev;
	struct sc7730_pd pd[SC7730_NR_PDS];
	struct generic_pm_domain *domains[SC7730_NR_PDS];
	struct genpd_onecell_data onecell;
};

static int sc7730_pd_power_on(struct generic_pm_domain *genpd)
{
	struct sc7730_pd *pd = container_of(genpd, struct sc7730_pd, genpd);
	struct sc7730_pds *pds = pd->pds;
	const struct sc7730_pd_data *d = pd->data;
	u32 v;
	int ret;

	ret = regmap_update_bits(pds->pmu, d->cfg, PD_CFG_MASK, PD_DELAYS);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(pds->pmu, PWR_STATUS0_DBG, v,
				       !(v & (PWR_STATE_MASK << d->state_shift)),
				       50, 100000);
	if (ret) {
		dev_err(pds->dev, "%s domain does not power up (status %08x)\n",
			d->name, v);
		goto err_off;
	}
	usleep_range(100, 200);

	ret = clk_enable(pd->bus);
	if (ret)
		goto err_off;

	return 0;

err_off:
	regmap_set_bits(pds->pmu, d->cfg, PD_FORCE_SHUTDOWN);
	return ret;
}

static int sc7730_pd_power_off(struct generic_pm_domain *genpd)
{
	struct sc7730_pd *pd = container_of(genpd, struct sc7730_pd, genpd);

	clk_disable(pd->bus);

	return regmap_set_bits(pd->pds->pmu, pd->data->cfg, PD_FORCE_SHUTDOWN);
}

static int sc7730_pds_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc7730_pds *pds;
	int i, ret;
	u32 st;

	pds = devm_kzalloc(dev, sizeof(*pds), GFP_KERNEL);
	if (!pds)
		return -ENOMEM;
	pds->dev = dev;

	pds->pmu = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(pds->pmu))
		return dev_err_probe(dev, PTR_ERR(pds->pmu),
				     "no PMU registers\n");

	/*
	 * Prepared once: the GPU's clock controller sits in the GPU domain, so
	 * the clock framework switches the domain with its prepare lock held.
	 * Taking that lock under the domain's own lock could deadlock.
	 */
	for (i = 0; i < SC7730_NR_PDS; i++) {
		pds->pd[i].bus = devm_clk_get_prepared(dev,
						       sc7730_pd_data[i].name);
		if (IS_ERR(pds->pd[i].bus))
			return dev_err_probe(dev, PTR_ERR(pds->pd[i].bus),
					     "no %s bus clock\n",
					     sc7730_pd_data[i].name);
	}

	ret = regmap_read(pds->pmu, PWR_STATUS0_DBG, &st);
	if (ret)
		return ret;

	for (i = 0; i < SC7730_NR_PDS; i++) {
		struct sc7730_pd *pd = &pds->pd[i];
		bool off;

		pd->data = &sc7730_pd_data[i];
		pd->pds = pds;
		pd->genpd.name = pd->data->name;
		pd->genpd.power_on = sc7730_pd_power_on;
		pd->genpd.power_off = sc7730_pd_power_off;
		/*
		 * Off unless the bootloader left it on. Then its clocks may
		 * still differ from what power_on() sets up. genpd switches
		 * unused domains off later.
		 */
		off = (st >> pd->data->state_shift) & PWR_STATE_MASK;
		if (!off) {
			ret = sc7730_pd_power_on(&pd->genpd);
			if (ret)
				goto err_remove;
		}
		ret = pm_genpd_init(&pd->genpd, NULL, off);
		if (ret) {
			if (!off)
				sc7730_pd_power_off(&pd->genpd);
			goto err_remove;
		}
		pds->domains[i] = &pd->genpd;
	}

	pds->onecell.domains = pds->domains;
	pds->onecell.num_domains = SC7730_NR_PDS;
	ret = of_genpd_add_provider_onecell(dev->of_node, &pds->onecell);
	if (ret)
		goto err_remove;

	return 0;

err_remove:
	while (i--) {
		struct generic_pm_domain *genpd = &pds->pd[i].genpd;

		pm_genpd_remove(genpd);
		if (genpd->status == GENPD_STATE_ON)
			sc7730_pd_power_off(genpd);
	}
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

/* No module_exit(): the domains stay in use */
static int __init sc7730_pds_init(void)
{
	return platform_driver_register(&sc7730_pds_driver);
}
module_init(sc7730_pds_init);

MODULE_DESCRIPTION("Spreadtrum SC7730 PMU power domains");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2018 Spreadtrum Communications Inc.
 * Copyright (C) 2018 Linaro Ltd.
 */

#include <linux/cpu.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/syscore_ops.h>

#define SC2723_LDO_DCDC_PD	0x810
#define SC2723_LDO_DCDC_PD_ALL	GENMASK(14, 0)
#define SC2723_LDO_PD_CTRL	0x814
#define SC2723_LDO_PD_ALL	GENMASK(11, 0)
#define SC2723_PWR_WR_PROT	0x950
#define SC2723_PWR_WR_UNLOCK	0x6e7f
#define SC2723_PWR_WR_UNLOCKED	BIT(15)

#define SC27XX_PWR_PD_HW	0xc2c
#define SC27XX_PWR_OFF_EN	BIT(0)
#define SC27XX_SLP_CTRL		0xdf0
#define SC27XX_LDO_XTL_EN	BIT(3)

static struct regmap *regmap;

/*
 * On Spreadtrum platform, we need power off system through external SC27xx
 * series PMICs, and it is one similar SPI bus mapped by regmap to access PMIC,
 * which is not fast io access.
 *
 * So before stopping other cores, we need release other cores' resource by
 * taking cpus down to avoid racing regmap or spi mutex lock when poweroff
 * system through PMIC.
 */
static void sc27xx_poweroff_shutdown(void *data)
{
#ifdef CONFIG_HOTPLUG_CPU
	int cpu;

	for_each_online_cpu(cpu) {
		if (cpu != smp_processor_id())
			remove_cpu(cpu);
	}
#endif
}

static const struct syscore_ops poweroff_syscore_ops = {
	.shutdown = sc27xx_poweroff_shutdown,
};

static struct syscore poweroff_syscore = {
	.ops = &poweroff_syscore_ops,
};

static void sc2723_poweroff_do_poweroff(void)
{
	unsigned int val;

	/* The vendor kernel sets the undocumented bit 12 in the first write */
	regmap_write(regmap, SC2723_LDO_PD_CTRL, SC2723_LDO_PD_ALL | BIT(12));

	regmap_write(regmap, SC2723_PWR_WR_PROT, SC2723_PWR_WR_UNLOCK);
	if (regmap_read_poll_timeout_atomic(regmap, SC2723_PWR_WR_PROT, val,
					    val & SC2723_PWR_WR_UNLOCKED,
					    1, 100000))
		pr_emerg("sc27xx-poweroff: the power-down register stays locked\n");

	regmap_write(regmap, SC2723_LDO_PD_CTRL, SC2723_LDO_PD_ALL);
	regmap_write(regmap, SC2723_LDO_DCDC_PD, SC2723_LDO_DCDC_PD_ALL);
}

static void sc27xx_poweroff_do_poweroff(void)
{
	/* Disable the external subsys connection's power firstly */
	regmap_write(regmap, SC27XX_SLP_CTRL, SC27XX_LDO_XTL_EN);

	regmap_write(regmap, SC27XX_PWR_PD_HW, SC27XX_PWR_OFF_EN);
}

static int sc27xx_poweroff_probe(struct platform_device *pdev)
{
	const struct platform_device_id *id = platform_get_device_id(pdev);

	if (!id)
		return -ENODEV;

	if (regmap)
		return -EINVAL;

	regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!regmap)
		return -ENODEV;

	pm_power_off = (void (*)(void))id->driver_data;
	register_syscore(&poweroff_syscore);
	return 0;
}

static const struct platform_device_id sc27xx_poweroff_id_table[] = {
	{ "sc2723-poweroff", (kernel_ulong_t)sc2723_poweroff_do_poweroff },
	{ "sc2731-poweroff", (kernel_ulong_t)sc27xx_poweroff_do_poweroff },
	{ }
};
MODULE_DEVICE_TABLE(platform, sc27xx_poweroff_id_table);

static struct platform_driver sc27xx_poweroff_driver = {
	.probe = sc27xx_poweroff_probe,
	.driver = {
		.name = "sc27xx-poweroff",
	},
	.id_table = sc27xx_poweroff_id_table,
};
module_platform_driver(sc27xx_poweroff_driver);

MODULE_DESCRIPTION("Power off driver for SC27XX PMIC Device");
MODULE_AUTHOR("Baolin Wang <baolin.wang@unisoc.com>");
MODULE_LICENSE("GPL v2");

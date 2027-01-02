// SPDX-License-Identifier: GPL-2.0
/*
 * LDO regulators of the Spreadtrum SC2723 PMIC
 */

#include <linux/bits.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define SC2723_LDO_PD_CTRL		0x814
#define SC2723_LDO_V_CTRL0		0x818
#define SC2723_LDO_V_CTRL1		0x81c
#define SC2723_LDO_V_CTRL4		0x828
#define SC2723_LDO_V_CTRL5		0x82c
#define SC2723_LDO_V_CTRL6		0x830
#define SC2723_LDO_V_CTRL7		0x834
#define SC2723_LDO_V_CTRL9		0x83c
#define SC2723_KPLED_CTRL		0x8f4
#define SC2723_VIBR_CTRL0		0x8f8

enum sc2723_regulator_id {
	SC2723_LDO_VDDSDIO,
	SC2723_LDO_VDDSIM0,
	SC2723_LDO_VDDSIM1,
	SC2723_LDO_VDDSIM2,
	SC2723_LDO_VDDCAMA,
	SC2723_LDO_VDDCAMD,
	SC2723_LDO_VDDCAMIO,
	SC2723_LDO_VDDCAMMOT,
	SC2723_LDO_VDDUSB,
	SC2723_LDO_VDDSDCORE,
	SC2723_LDO_VDDWIFIPA,
	SC2723_LDO_VDDKPLED,
	SC2723_LDO_VDDVIBR,
};

static const struct regulator_ops sc2723_regu_linear_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define SC2723_REGU_LINEAR(_id, of_name, en_reg, en_mask, vreg, vmask,	\
			   vstep, vmin, vmax) {				\
	.name			= #_id,					\
	.of_match		= of_name,				\
	.regulators_node	= "regulators",				\
	.ops			= &sc2723_regu_linear_ops,		\
	.type			= REGULATOR_VOLTAGE,			\
	.id			= SC2723_##_id,				\
	.owner			= THIS_MODULE,				\
	.min_uV			= vmin,					\
	.uV_step		= vstep,				\
	.n_voltages		= ((vmax) - (vmin)) / (vstep) + 1,	\
	.enable_is_inverted	= true,					\
	.enable_reg		= en_reg,				\
	.enable_mask		= en_mask,				\
	.enable_time		= 1000,					\
	.vsel_reg		= vreg,					\
	.vsel_mask		= vmask,				\
}

#define SC2723_LDO_10MV(_id, of_name, en_reg, en_mask, vreg, vmask)	\
	SC2723_REGU_LINEAR(_id, of_name, en_reg, en_mask, vreg, vmask,	\
			   10000, 1200000, 3750000)

#define SC2723_LDO_6MV25(_id, of_name, en_reg, en_mask, vreg, vmask)	\
	SC2723_REGU_LINEAR(_id, of_name, en_reg, en_mask, vreg, vmask,	\
			   6250, 1150000, 1943750)

/*
 * The DC-DC converters and the LDOs behind the write-protected power-down
 * register at 0x810 are left out: they supply the SoC, its memory and the
 * eMMC.
 */
static const struct regulator_desc sc2723_regulators[] = {
	SC2723_LDO_10MV(LDO_VDDSDIO, "ldo-vddsdio", SC2723_LDO_PD_CTRL, BIT(0),
			SC2723_LDO_V_CTRL4, GENMASK(7, 0)),
	SC2723_LDO_10MV(LDO_VDDSIM0, "ldo-vddsim0", SC2723_LDO_PD_CTRL, BIT(1),
			SC2723_LDO_V_CTRL4, GENMASK(15, 8)),
	SC2723_LDO_10MV(LDO_VDDSIM1, "ldo-vddsim1", SC2723_LDO_PD_CTRL, BIT(2),
			SC2723_LDO_V_CTRL5, GENMASK(7, 0)),
	SC2723_LDO_10MV(LDO_VDDSIM2, "ldo-vddsim2", SC2723_LDO_PD_CTRL, BIT(3),
			SC2723_LDO_V_CTRL5, GENMASK(15, 8)),
	SC2723_LDO_10MV(LDO_VDDCAMA, "ldo-vddcama", SC2723_LDO_PD_CTRL, BIT(4),
			SC2723_LDO_V_CTRL6, GENMASK(7, 0)),
	SC2723_LDO_6MV25(LDO_VDDCAMD, "ldo-vddcamd", SC2723_LDO_PD_CTRL, BIT(5),
			 SC2723_LDO_V_CTRL1, GENMASK(6, 0)),
	SC2723_LDO_6MV25(LDO_VDDCAMIO, "ldo-vddcamio", SC2723_LDO_PD_CTRL, BIT(6),
			 SC2723_LDO_V_CTRL1, GENMASK(14, 8)),
	SC2723_LDO_10MV(LDO_VDDCAMMOT, "ldo-vddcammot", SC2723_LDO_PD_CTRL, BIT(7),
			SC2723_LDO_V_CTRL7, GENMASK(7, 0)),
	SC2723_LDO_10MV(LDO_VDDUSB, "ldo-vddusb", SC2723_LDO_PD_CTRL, BIT(8),
			SC2723_LDO_V_CTRL9, GENMASK(7, 0)),
	SC2723_LDO_10MV(LDO_VDDSDCORE, "ldo-vddsdcore", SC2723_LDO_PD_CTRL, BIT(10),
			SC2723_LDO_V_CTRL6, GENMASK(15, 8)),
	SC2723_LDO_10MV(LDO_VDDWIFIPA, "ldo-vddwifipa", SC2723_LDO_PD_CTRL, BIT(11),
			SC2723_LDO_V_CTRL0, GENMASK(7, 0)),
	SC2723_LDO_10MV(LDO_VDDKPLED, "ldo-vddkpled", SC2723_KPLED_CTRL, BIT(8),
			SC2723_KPLED_CTRL, GENMASK(7, 0)),
	SC2723_LDO_10MV(LDO_VDDVIBR, "ldo-vddvibr", SC2723_VIBR_CTRL0, BIT(8),
			SC2723_VIBR_CTRL0, GENMASK(7, 0)),
};

static int sc2723_regulator_probe(struct platform_device *pdev)
{
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	int i;

	config.dev = pdev->dev.parent;
	config.regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!config.regmap)
		return dev_err_probe(&pdev->dev, -ENODEV, "failed to get regmap\n");

	for (i = 0; i < ARRAY_SIZE(sc2723_regulators); i++) {
		rdev = devm_regulator_register(&pdev->dev, &sc2723_regulators[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "failed to register regulator %s\n",
					     sc2723_regulators[i].name);
	}

	return 0;
}

static const struct platform_device_id sc2723_regulator_id_table[] = {
	{ .name = "sc2723-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(platform, sc2723_regulator_id_table);

static struct platform_driver sc2723_regulator_driver = {
	.driver = {
		.name = "sc2723-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = sc2723_regulator_probe,
	.id_table = sc2723_regulator_id_table,
};
module_platform_driver(sc2723_regulator_driver);

MODULE_DESCRIPTION("Spreadtrum SC2723 regulator driver");
MODULE_LICENSE("GPL");

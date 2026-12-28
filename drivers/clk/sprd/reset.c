// SPDX-License-Identifier: GPL-2.0
//
// Spreadtrum reset controller
//
// The soft reset bits sit next to the clock gates in the same global
// register blocks, so the clock drivers register them.
//

#include <linux/device.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>

#include "common.h"
#include "reset.h"

struct sprd_reset {
	struct reset_controller_dev rcdev;
	struct regmap *regmap;
	const struct sprd_reset_map *map;
};

static inline struct sprd_reset *
rcdev_to_sprd_reset(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct sprd_reset, rcdev);
}

static int sprd_reset_assert(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	struct sprd_reset *reset = rcdev_to_sprd_reset(rcdev);
	const struct sprd_reset_map *map = &reset->map[id];

	return regmap_set_bits(reset->regmap, map->reg, map->mask);
}

static int sprd_reset_deassert(struct reset_controller_dev *rcdev,
			       unsigned long id)
{
	struct sprd_reset *reset = rcdev_to_sprd_reset(rcdev);
	const struct sprd_reset_map *map = &reset->map[id];

	return regmap_clear_bits(reset->regmap, map->reg, map->mask);
}

static int sprd_reset_status(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	struct sprd_reset *reset = rcdev_to_sprd_reset(rcdev);
	const struct sprd_reset_map *map = &reset->map[id];

	return regmap_test_bits(reset->regmap, map->reg, map->mask);
}

static const struct reset_control_ops sprd_reset_ops = {
	.assert		= sprd_reset_assert,
	.deassert	= sprd_reset_deassert,
	.status		= sprd_reset_status,
};

int sprd_reset_register(struct device *dev, struct regmap *regmap,
			const struct sprd_clk_desc *desc)
{
	struct sprd_reset *reset;

	reset = devm_kzalloc(dev, sizeof(*reset), GFP_KERNEL);
	if (!reset)
		return -ENOMEM;

	reset->regmap = regmap;
	reset->map = desc->resets;
	reset->rcdev.owner = dev->driver->owner;
	reset->rcdev.ops = &sprd_reset_ops;
	reset->rcdev.of_node = dev->of_node;
	reset->rcdev.nr_resets = desc->num_resets;

	return devm_reset_controller_register(dev, &reset->rcdev);
}

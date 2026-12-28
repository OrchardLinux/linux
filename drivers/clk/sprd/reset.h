/* SPDX-License-Identifier: GPL-2.0 */
//
// Spreadtrum reset controller
//

#ifndef _SPRD_RESET_H_
#define _SPRD_RESET_H_

#include <linux/types.h>

struct device;
struct regmap;
struct sprd_clk_desc;

/**
 * struct sprd_reset_map - one reset line
 * @reg: offset of the reset register
 * @mask: bits that hold the block in reset while they are set
 */
struct sprd_reset_map {
	u32 reg;
	u32 mask;
};

int sprd_reset_register(struct device *dev, struct regmap *regmap,
			const struct sprd_clk_desc *desc);

#endif /* _SPRD_RESET_H_ */

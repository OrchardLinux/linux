/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __APPLE_TRISTAR_HDQ_H__
#define __APPLE_TRISTAR_HDQ_H__

struct device;
struct power_supply;

struct apple_tristar_hdq_ops {
	int (*attach)(struct device *dev, struct power_supply *psy);
	void (*detach)(struct device *dev);
};

#endif /* __APPLE_TRISTAR_HDQ_H__ */

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_USB_APPLE_USBCOMPLEX_H
#define _LINUX_USB_APPLE_USBCOMPLEX_H

#include <linux/types.h>

struct device;
struct phy;

int apple_usbcomplex_set_host(struct device *dev, struct phy *phy, bool enable);

#endif

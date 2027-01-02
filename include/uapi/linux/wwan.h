/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Copyright (C) 2021 Intel Corporation.
 */
#ifndef _UAPI_WWAN_H_
#define _UAPI_WWAN_H_

#include <linux/ioctl.h>

enum {
	IFLA_WWAN_UNSPEC,
	IFLA_WWAN_LINK_ID, /* u32 */

	__IFLA_WWAN_MAX
};
#define IFLA_WWAN_MAX (__IFLA_WWAN_MAX - 1)

/**
 * struct wwan_userport_create - Add a port answered by the caller
 * @wwan: name of an existing WWAN device, e.g. "wwan0"
 * @type: port type, as the port's sysfs "type" attribute shows it: "AT" or
 *	"MBIM"
 *
 * Argument of WWAN_USERPORT_CREATE on /dev/wwan_userport.
 */
struct wwan_userport_create {
	char wwan[16];
	char type[16];
};

#define WWAN_USERPORT_CREATE	_IOW('W', 0x70, struct wwan_userport_create)

#endif /* _UAPI_WWAN_H_ */

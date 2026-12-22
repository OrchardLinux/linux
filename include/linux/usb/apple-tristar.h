/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_USB_APPLE_TRISTAR_H
#define _LINUX_USB_APPLE_TRISTAR_H

#include <linux/types.h>

struct i2c_client;

/* Response includes the opcode and trailing CRC byte. */
int apple_cbtl1612_command(struct i2c_client *client, const u8 *tx, size_t tx_len,
			   u8 *response, size_t size);

#endif

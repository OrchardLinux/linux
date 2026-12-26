/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The ID-bus sessions of the Lightning USB 3 camera adapter and of the
 * Apple Pencil (1st generation): bulk data and a minimal iAP2 link. The
 * adapter's ends with it asking for a USB host; the Pencil's tells it to
 * advertise over Bluetooth, and carries a new pairing's passkey to it.
 * See apple_tristar_iap2.c.
 *
 * Copyright The Orchard Linux contributors
 */
#ifndef _APPLE_TRISTAR_IAP2_H
#define _APPLE_TRISTAR_IAP2_H

#include <linux/types.h>

struct auxiliary_device;
struct device;
struct tristar_iap2;
struct tristar_idbus;

/*
 * The session is a module of its own, apple_tristar_iap2, which only boards
 * that meet these accessories load. When the accessory policy first
 * identifies one, it adds an auxiliary device by this name under the
 * charger; the module binds to it and hands the policy its operations.
 */
#define TRISTAR_IAP2_DEV_NAME		"iap2"

/**
 * struct tristar_iap2_ops - the session, as the policy calls it
 * @create: a new session on @ib for the module bound to @adev, or NULL
 * @destroy: end a session from @create, forgetting what the accessory sent
 * @start: steps 1 to 4 of the USB 3 camera adapter's session; see
 *	   apple_tristar_iap2.c
 * @start_pencil: the Apple Pencil's bulk-data set-up; its iAP2 link follows
 *		  in @poll
 * @poll: read and answer the accessory's iAP2 link for up to @budget_ms;
 *	  @source_ma is the charger on the adapter's power port, in mA, 0
 *	  without one; @host_requested is set once the adapter asked for a USB
 *	  host and was told it has one
 *
 * The policy calls every operation with the charger's lock held, which
 * serializes them with the other users of the Tristar and with
 * tristar_accessory_set_iap2().
 */
struct tristar_iap2_ops {
	struct tristar_iap2 *(*create)(struct auxiliary_device *adev, struct device *dev,
				       struct tristar_idbus *ib);
	void (*destroy)(struct tristar_iap2 *s);
	int (*start)(struct tristar_iap2 *s, const u8 *model, unsigned int model_len,
		     const u8 *osversion, unsigned int osversion_len);
	int (*start_pencil)(struct tristar_iap2 *s);
	int (*poll)(struct tristar_iap2 *s, unsigned int budget_ms, u16 source_ma,
		    bool *host_requested);
};

/*
 * Called by the session module on bind with its operations, and on unbind
 * with NULL; a session in progress is then destroyed.
 */
void tristar_accessory_set_iap2(struct auxiliary_device *adev,
				const struct tristar_iap2_ops *ops);

#endif /* _APPLE_TRISTAR_IAP2_H */

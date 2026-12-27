/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Shared pen sink interface between apple_z2 and hid-apple-pencil2.
 *
 * Keeps apple_z2's pen_dev as the single libinput tablet device while
 * allowing Bluetooth HID drivers to push tip force and barrel button events
 * without creating circular module dependencies.
 */
#ifndef _LINUX_INPUT_APPLE_Z2_PEN_H
#define _LINUX_INPUT_APPLE_Z2_PEN_H

#include <linux/kconfig.h>
#include <linux/ktime.h>
#include <linux/types.h>

/*
 * Nominal 12-bit pressure ceiling; live paired Apple Pencil 2 0x86 capture is
 * required to confirm the exact full-scale u16 force range.
 */
#define APPLE_Z2_PEN_MAX_PRESSURE	4095
#define APPLE_Z2_PEN_FALLBACK_PRESSURE	(APPLE_Z2_PEN_MAX_PRESSURE / 2)
#define APPLE_Z2_PEN_FORCE_TIMEOUT_MS	50

#if IS_REACHABLE(CONFIG_TOUCHSCREEN_APPLE_Z2)
void apple_z2_pen_report_force(u16 force, ktime_t ts);
void apple_z2_pen_clear_force(void);
void apple_z2_pen_report_stylus(bool down);
#else
static inline void apple_z2_pen_report_force(u16 force, ktime_t ts)
{
}

static inline void apple_z2_pen_clear_force(void)
{
}

static inline void apple_z2_pen_report_stylus(bool down)
{
}
#endif

#endif /* _LINUX_INPUT_APPLE_Z2_PEN_H */

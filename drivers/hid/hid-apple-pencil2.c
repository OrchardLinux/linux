// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple Pencil 2 (A2051 / B332, BT 004C:014C) and Apple Pencil (USB-C)
 * (A3085, BT 004C:01E2) Bluetooth HID Merge Driver
 *
 * Connects with HID_CONNECT_HIDRAW only (no competing hid-input tablet) so
 * all stylus axes and buttons surface through apple_z2's single pen_dev while
 * /dev/hidraw* remains open for GATT/descriptor inspection and FireflyMessage
 * V2 userspace tooling. Apple Pencil (USB-C) shares the same Firefly V2
 * protocol and omits 0x86 tip force and barrel double-tap reports.
 *
 * Report 0x86 (0xFF00:0x11 packed tip force, >= 20 bytes):
 *   0x00       : report_id = 0x86
 *   0x01       : flags / sequence (u8)
 *   0x02       : sample_count (u8, 1..4)
 *   0x03..0x05 : ts0 (u24 LE base timestamp)
 *   0x06..0x07 : force[0] (u16 LE tip force sample 0)
 *   0x08..0x10 : up to 3 extra samples of (s8 dt_i, u16 LE force_i)
 *
 * Unverified live-capture items (require paired hardware + 0x2A4B dump):
 *   - Raw 0x86 force full-scale maximum (nominal default 4095 via force_max).
 *   - 0xFF00:0x0B barrel double-tap report ID and bitmask (iPadOS handles
 *     0xFF00:0x0B in userspace via IOHIDEventDummyService; disabled by default
 *     until confirmed via double_tap_report_id/offset/mask).
 *
 * Copyright (C) 2026 Orchard Contributors
 */

#include <linux/device.h>
#include <linux/hid.h>
#include <linux/input/apple_z2_pen.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/unaligned.h>

#include "hid-ids.h"

#define APPLE_PENCIL2_REPORT_ID_FORCE		0x86
#define APPLE_PENCIL2_FORCE_MIN_LEN		20
#define APPLE_PENCIL2_FORCE_MAX_SAMPLES		4
#define APPLE_PENCIL2_FORCE_OFF_COUNT		2
#define APPLE_PENCIL2_FORCE_OFF_SAMPLE0		6
#define APPLE_PENCIL2_FORCE_OFF_EXTRA		8
#define APPLE_PENCIL2_FORCE_EXTRA_STRIDE	3

static unsigned int force_max = APPLE_Z2_PEN_MAX_PRESSURE;
module_param(force_max, uint, 0644);
MODULE_PARM_DESC(force_max,
		 "Uncalibrated raw 0x86 force full-scale value (default 4095)");

static unsigned int double_tap_report_id;
module_param(double_tap_report_id, uint, 0644);
MODULE_PARM_DESC(double_tap_report_id,
		 "0xFF00:0x0B barrel double-tap HID report ID (0 = disabled)");

static unsigned int double_tap_offset = 1;
module_param(double_tap_offset, uint, 0644);
MODULE_PARM_DESC(double_tap_offset,
		 "Byte offset in double-tap HID report (default 1)");

static unsigned int double_tap_mask = 0x01;
module_param(double_tap_mask, uint, 0644);
MODULE_PARM_DESC(double_tap_mask,
		 "Bitmask in double-tap HID report byte (0 = any report)");

struct apple_pencil2_data {
	bool seen_force;
};

static u16 apple_pencil2_scale_force(u16 raw)
{
	unsigned int max_raw = READ_ONCE(force_max);

	if (!max_raw || max_raw == APPLE_Z2_PEN_MAX_PRESSURE)
		return min_t(u16, raw, APPLE_Z2_PEN_MAX_PRESSURE);

	if (raw >= max_raw)
		return APPLE_Z2_PEN_MAX_PRESSURE;

	return DIV_ROUND_CLOSEST((u32)raw * APPLE_Z2_PEN_MAX_PRESSURE, max_raw);
}

static void apple_pencil2_parse_force(struct hid_device *hdev,
				      const u8 *data, int size)
{
	struct apple_pencil2_data *drvdata = hid_get_drvdata(hdev);
	unsigned int count, offset;
	u16 raw_force;

	if (size < APPLE_PENCIL2_FORCE_MIN_LEN) {
		hid_warn_ratelimited(hdev, "short 0x86 force report: %d bytes\n",
				     size);
		return;
	}

	count = data[APPLE_PENCIL2_FORCE_OFF_COUNT];
	if (drvdata && !READ_ONCE(drvdata->seen_force)) {
		WRITE_ONCE(drvdata->seen_force, true);
		hid_info(hdev, "first 0x86 force report: size=%d count=%u\n",
			 size, count);
	}
	if (!count)
		return;
	if (count > APPLE_PENCIL2_FORCE_MAX_SAMPLES) {
		hid_warn_ratelimited(hdev, "invalid 0x86 sample count: %u\n",
				     count);
		return;
	}

	if (count == 1)
		offset = APPLE_PENCIL2_FORCE_OFF_SAMPLE0;
	else
		offset = APPLE_PENCIL2_FORCE_OFF_EXTRA +
			 (count - 2) * APPLE_PENCIL2_FORCE_EXTRA_STRIDE + 1;

	raw_force = get_unaligned_le16(&data[offset]);
	apple_z2_pen_report_force(apple_pencil2_scale_force(raw_force),
				  ktime_get());
}

static void apple_pencil2_parse_double_tap(const u8 *data, int size)
{
	unsigned int report_id = READ_ONCE(double_tap_report_id);
	unsigned int offset = READ_ONCE(double_tap_offset);
	unsigned int mask = READ_ONCE(double_tap_mask);

	if (!report_id || report_id == APPLE_PENCIL2_REPORT_ID_FORCE)
		return;
	if (data[0] != report_id || offset >= (unsigned int)size)
		return;
	if (mask && !(data[offset] & mask))
		return;

	apple_z2_pen_report_stylus(true);
	apple_z2_pen_report_stylus(false);
}

static int apple_pencil2_raw_event(struct hid_device *hdev,
				   struct hid_report *report,
				   u8 *data, int size)
{
	if (size < 1)
		return 0;

	if (data[0] == APPLE_PENCIL2_REPORT_ID_FORCE) {
		apple_pencil2_parse_force(hdev, data, size);
	} else {
		hid_info_ratelimited(hdev,
				     "non-0x86 input report: id=0x%02x size=%d\n",
				     data[0], size);
		apple_pencil2_parse_double_tap(data, size);
	}

	/* Allow hidraw readers to inspect every raw report as well. */
	return 0;
}

static void apple_pencil2_log_input_reports(struct hid_device *hdev)
{
	struct hid_report_enum *re = &hdev->report_enum[HID_INPUT_REPORT];
	struct hid_report *report;
	char summary[192];
	size_t pos = 0;
	unsigned int count = 0;

	summary[0] = '\0';
	list_for_each_entry(report, &re->report_list, list) {
		int written;

		count++;
		if (pos < sizeof(summary) - 1) {
			written = scnprintf(summary + pos, sizeof(summary) - pos,
					    "%s0x%02x:%uB",
					    pos ? " " : "",
					    report->id, hid_report_len(report));
			pos += written;
		}
	}

	hid_info(hdev, "rsize=%u numbered=%u input_reports=%u [%s]\n",
		 hdev->rsize, re->numbered, count, count ? summary : "none");
}

static int apple_pencil2_probe(struct hid_device *hdev,
			       const struct hid_device_id *id)
{
	struct apple_pencil2_data *drvdata;
	int ret;

	drvdata = devm_kzalloc(&hdev->dev, sizeof(*drvdata), GFP_KERNEL);
	if (!drvdata)
		return -ENOMEM;
	hid_set_drvdata(hdev, drvdata);

	ret = hid_parse(hdev);
	if (ret) {
		hid_err(hdev, "parse failed: %d\n", ret);
		return ret;
	}

	apple_pencil2_log_input_reports(hdev);

	if (hdev->report_enum[HID_INPUT_REPORT].numbered &&
	    !hid_register_report(hdev, HID_INPUT_REPORT,
				 APPLE_PENCIL2_REPORT_ID_FORCE, 0))
		return -ENOMEM;

	ret = hid_hw_start(hdev, HID_CONNECT_HIDRAW);
	if (ret) {
		hid_err(hdev, "hw start failed: %d\n", ret);
		return ret;
	}

	ret = hid_hw_open(hdev);
	if (ret) {
		hid_err(hdev, "hw open failed: %d\n", ret);
		hid_hw_stop(hdev);
		return ret;
	}

	return 0;
}

static void apple_pencil2_remove(struct hid_device *hdev)
{
	hid_hw_close(hdev);
	hid_hw_stop(hdev);
	apple_z2_pen_clear_force();
}

static const struct hid_device_id apple_pencil2_devices[] = {
	{ HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE, BT_DEVICE_ID_APPLE_PENCIL2) },
	{ HID_BLUETOOTH_DEVICE(BT_VENDOR_ID_APPLE, BT_DEVICE_ID_APPLE_PENCIL_USBC) },
	{ }
};
MODULE_DEVICE_TABLE(hid, apple_pencil2_devices);

static struct hid_driver apple_pencil2_driver = {
	.name = "apple-pencil2",
	.id_table = apple_pencil2_devices,
	.probe = apple_pencil2_probe,
	.remove = apple_pencil2_remove,
	.raw_event = apple_pencil2_raw_event,
};
module_hid_driver(apple_pencil2_driver);

MODULE_AUTHOR("N0mad <39080654+n0mahd@users.noreply.github.com>");
MODULE_DESCRIPTION("Apple Pencil 2 / USB-C Bluetooth HID force/stylus merge driver");
MODULE_LICENSE("GPL");

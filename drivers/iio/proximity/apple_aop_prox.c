// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Proximity sensor served by the Apple Always-On Processor (AOP)
 *
 * The AOP firmware drives the time-of-flight sensor beside the earpiece
 * (an ST VL62L0 on the iPhone 8) and decides itself whether something is near.
 * Its service speaks HID reports over EPIC. A set-report call (subtype 7)
 * takes the report ID and the report:
 *
 *   0x50  detection mode: 0 is off, 3 watches for the user's head at the
 *         earpiece, about 60 times a second
 *   0xc0  the unit's factory calibration, 144 bytes
 *
 * When the answer changes, the firmware sends one event (subtype 0xc4):
 *
 *   0x00  u8 report ID 0xa0
 *   0x10  le16 flags, bit 0: near, as mode 3 judges it
 *   0x12  le16 distance in mm, 300 at most
 *   0x2c  u8 detection mode
 */

#include <linux/completion.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/soc/apple/aop.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define AOP_SET_REPORT			7
#define AOP_REPORT_FAKEHID		0xc4

#define AOP_PROX_REPORT_MODE		0x50
#define AOP_PROX_MODE_OFF		0
#define AOP_PROX_MODE_EARPIECE		3
#define AOP_PROX_REPORT_CALIBRATION	0xc0
#define AOP_PROX_CALIBRATION_LEN	144

#define AOP_PROX_EVENT			0xa0
#define AOP_PROX_EVENT_LEN		0x30
#define AOP_PROX_EVENT_FLAGS		0x10
#define AOP_PROX_EVENT_NEAR		BIT(0)

/* The firmware only tells near from far: two values around the near level */
#define AOP_PROX_VALUE_NEAR		100
#define AOP_PROX_NEAR_LEVEL		50

/* Something that is near already shows within the first measurements */
#define AOP_PROX_FIRST_MS		100
/* Readers poll about once a second; the sensor goes off when they stop */
#define AOP_PROX_IDLE_MS		3000

struct apple_aop_prox {
	struct device *dev;
	struct iio_dev *indio_dev;
	const struct apple_aop_service *service;

	struct mutex lock; /* running and the detection mode */
	bool running;
	unsigned long idle_deadline;
	struct delayed_work idle_work;

	bool near;
	bool events; /* someone waits for events: the sensor stays on */
	struct completion event;
};

static void apple_aop_prox_set_near(struct apple_aop_prox *prox, bool near)
{
	enum iio_event_direction dir = near ? IIO_EV_DIR_RISING : IIO_EV_DIR_FALLING;
	struct iio_dev *indio_dev = prox->indio_dev;

	if (near == READ_ONCE(prox->near))
		return;
	WRITE_ONCE(prox->near, near);
	if (READ_ONCE(prox->events))
		iio_push_event(indio_dev,
			       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0, IIO_EV_TYPE_THRESH, dir),
			       iio_get_time_ns(indio_dev));
}

static void apple_aop_prox_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct apple_aop_prox *prox = cookie;
	const u8 *event = data;

	if (subtype != AOP_REPORT_FAKEHID || len < AOP_PROX_EVENT_LEN ||
	    event[0] != AOP_PROX_EVENT)
		return;

	apple_aop_prox_set_near(prox, get_unaligned_le16(event + AOP_PROX_EVENT_FLAGS) &
				      AOP_PROX_EVENT_NEAR);
	complete(&prox->event);
}

static int apple_aop_prox_set_report(struct apple_aop_prox *prox, u8 id, const void *data,
				     size_t len)
{
	/* The firmware takes the first four bytes off every call */
	u8 buf[4 + 1 + AOP_PROX_CALIBRATION_LEN] = { };
	int ret;

	if (len > AOP_PROX_CALIBRATION_LEN)
		return -EINVAL;
	buf[4] = id;
	memcpy(buf + 5, data, len);

	ret = apple_aop_call(prox->service, AOP_SET_REPORT, buf, 5 + len, NULL, 0);
	return ret > 0 ? -EIO : ret;
}

static int apple_aop_prox_set_mode(struct apple_aop_prox *prox, u8 mode)
{
	return apple_aop_prox_set_report(prox, AOP_PROX_REPORT_MODE, &mode, sizeof(mode));
}

static int apple_aop_prox_on(struct apple_aop_prox *prox)
{
	int ret;

	if (prox->running)
		return 0;
	/* The firmware is silent as long as nothing is near. What was near before is stale. */
	apple_aop_prox_set_near(prox, false);
	reinit_completion(&prox->event);
	ret = apple_aop_prox_set_mode(prox, AOP_PROX_MODE_EARPIECE);
	if (!ret)
		prox->running = true;
	return ret;
}

static void apple_aop_prox_off(struct apple_aop_prox *prox)
{
	int ret;

	if (!prox->running)
		return;
	ret = apple_aop_prox_set_mode(prox, AOP_PROX_MODE_OFF);
	if (ret)
		dev_dbg(prox->dev, "failed to switch the sensor off: %d\n", ret);
	prox->running = false;
}

static void apple_aop_prox_arm_idle(struct apple_aop_prox *prox)
{
	unsigned long delay = msecs_to_jiffies(AOP_PROX_IDLE_MS);

	prox->idle_deadline = jiffies + delay;
	mod_delayed_work(system_dfl_wq, &prox->idle_work, delay);
}

static void apple_aop_prox_idle_work(struct work_struct *work)
{
	struct apple_aop_prox *prox = container_of(to_delayed_work(work),
						   struct apple_aop_prox, idle_work);

	guard(mutex)(&prox->lock);
	if (!prox->events && time_after_eq(jiffies, prox->idle_deadline))
		apple_aop_prox_off(prox);
}

static int apple_aop_prox_read(struct apple_aop_prox *prox, int *val)
{
	unsigned long first = msecs_to_jiffies(AOP_PROX_FIRST_MS);
	long ret;

	ACQUIRE(mutex_intr, lock)(&prox->lock);
	ret = ACQUIRE_ERR(mutex_intr, &lock);
	if (ret)
		return ret;

	if (!prox->running) {
		ret = apple_aop_prox_on(prox);
		if (ret)
			return ret;
		ret = wait_for_completion_interruptible_timeout(&prox->event, first);
	}
	apple_aop_prox_arm_idle(prox);
	if (ret < 0)
		return ret;

	*val = READ_ONCE(prox->near) ? AOP_PROX_VALUE_NEAR : 0;
	return IIO_VAL_INT;
}

static int apple_aop_prox_read_raw(struct iio_dev *indio_dev,
				   struct iio_chan_spec const *chan,
				   int *val, int *val2, long mask)
{
	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;
	return apple_aop_prox_read(iio_priv(indio_dev), val);
}

static ssize_t apple_aop_prox_read_near_level(struct iio_dev *indio_dev, uintptr_t priv,
					      const struct iio_chan_spec *chan, char *buf)
{
	return sysfs_emit(buf, "%u\n", AOP_PROX_NEAR_LEVEL);
}

static const struct iio_chan_spec_ext_info apple_aop_prox_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = apple_aop_prox_read_near_level,
	},
	{ }
};

static int apple_aop_prox_read_event_config(struct iio_dev *indio_dev,
					    const struct iio_chan_spec *chan,
					    enum iio_event_type type, enum iio_event_direction dir)
{
	struct apple_aop_prox *prox = iio_priv(indio_dev);

	return READ_ONCE(prox->events);
}

static int apple_aop_prox_write_event_config(struct iio_dev *indio_dev,
					     const struct iio_chan_spec *chan,
					     enum iio_event_type type,
					     enum iio_event_direction dir, bool state)
{
	struct apple_aop_prox *prox = iio_priv(indio_dev);
	int ret;

	guard(mutex)(&prox->lock);
	WRITE_ONCE(prox->events, state);
	if (state) {
		ret = apple_aop_prox_on(prox);
		if (ret)
			WRITE_ONCE(prox->events, false);
		return ret;
	}
	/* Without readers either, the idle work switches the sensor off */
	apple_aop_prox_arm_idle(prox);
	return 0;
}

static const struct iio_event_spec apple_aop_prox_event = {
	.type = IIO_EV_TYPE_THRESH,
	.dir = IIO_EV_DIR_EITHER,
	.mask_separate = BIT(IIO_EV_INFO_ENABLE),
};

static const struct iio_chan_spec apple_aop_prox_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.ext_info = apple_aop_prox_ext_info,
		.event_spec = &apple_aop_prox_event,
		.num_event_specs = 1,
	},
};

static const struct iio_info apple_aop_prox_info = {
	.read_raw = apple_aop_prox_read_raw,
	.read_event_config = apple_aop_prox_read_event_config,
	.write_event_config = apple_aop_prox_write_event_config,
};

static void apple_aop_prox_calibrate(struct apple_aop_prox *prox)
{
	u8 cal[AOP_PROX_CALIBRATION_LEN];
	int ret;

	if (!device_property_present(prox->dev, "apple,prox-calibration")) {
		dev_dbg(prox->dev, "no factory calibration\n");
		return;
	}
	ret = device_property_read_u8_array(prox->dev, "apple,prox-calibration", cal, sizeof(cal));
	if (!ret)
		ret = apple_aop_prox_set_report(prox, AOP_PROX_REPORT_CALIBRATION,
						cal, sizeof(cal));
	if (ret)
		dev_warn(prox->dev, "factory calibration not applied: %d\n", ret);
}

static void apple_aop_prox_stop(void *data)
{
	struct apple_aop_prox *prox = data;

	cancel_delayed_work_sync(&prox->idle_work);
	scoped_guard(mutex, &prox->lock)
		apple_aop_prox_off(prox);
	apple_aop_unlisten(prox->service);
}

static int apple_aop_prox_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_aop_service *service = dev_get_platdata(dev);
	struct apple_aop_prox *prox;
	struct iio_dev *indio_dev;
	int ret;

	if (!service)
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*prox));
	if (!indio_dev)
		return -ENOMEM;
	prox = iio_priv(indio_dev);
	prox->dev = dev;
	prox->indio_dev = indio_dev;
	prox->service = service;
	init_completion(&prox->event);
	INIT_DELAYED_WORK(&prox->idle_work, apple_aop_prox_idle_work);
	ret = devm_mutex_init(dev, &prox->lock);
	if (ret)
		return ret;

	/* The sensor may still run for whoever used it before */
	ret = apple_aop_prox_set_mode(prox, AOP_PROX_MODE_OFF);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reach the sensor\n");
	apple_aop_prox_calibrate(prox);

	ret = apple_aop_listen(service, apple_aop_prox_report, prox);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_aop_prox_stop, prox);
	if (ret)
		return ret;

	indio_dev->name = "apple-aop-prox";
	indio_dev->info = &apple_aop_prox_info;
	indio_dev->channels = apple_aop_prox_channels;
	indio_dev->num_channels = ARRAY_SIZE(apple_aop_prox_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	platform_set_drvdata(pdev, prox);
	return devm_iio_device_register(dev, indio_dev);
}

/* After the sleep the next read, or a waiting reader, switches the sensor on again. */
static int apple_aop_prox_suspend(struct device *dev)
{
	struct apple_aop_prox *prox = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&prox->idle_work);
	guard(mutex)(&prox->lock);
	apple_aop_prox_off(prox);
	return 0;
}

static int apple_aop_prox_resume(struct device *dev)
{
	struct apple_aop_prox *prox = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&prox->lock);
	if (!prox->events)
		return 0;
	ret = apple_aop_prox_on(prox);
	if (ret)
		dev_warn(dev, "failed to switch the sensor on again: %d\n", ret);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_aop_prox_pm_ops, apple_aop_prox_suspend,
				apple_aop_prox_resume);

static const struct of_device_id apple_aop_prox_of_match[] = {
	{ .compatible = "apple,t8015-aop-prox" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_aop_prox_of_match);

static struct platform_driver apple_aop_prox_driver = {
	.driver = {
		.name = "apple-aop-prox",
		.of_match_table = apple_aop_prox_of_match,
		.pm = pm_sleep_ptr(&apple_aop_prox_pm_ops),
	},
	.probe = apple_aop_prox_probe,
};
module_platform_driver(apple_aop_prox_driver);

MODULE_DESCRIPTION("Apple AOP proximity sensor driver");
MODULE_LICENSE("Dual MIT/GPL");

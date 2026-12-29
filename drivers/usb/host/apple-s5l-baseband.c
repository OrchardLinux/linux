// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power and handshake lines of the Qualcomm modem in the iPhone 5 (MDM9615M,
 * Apple's "Mav5"), a USB device on an HSIC port of the SoC's EHCI controller.
 *
 * The controller also carries the Wi-Fi chip, so it stays with ehci-platform;
 * this driver only switches the modem and has the port looked at again.
 * Order and delays are those of iOS 8.4.1 (12H321): AppleBasebandN41 and its
 * parents, and the "config" property of the device tree's baseband node. The
 * HSIC part follows the iPhone SE's driver by Yojx21 (OrchardLinux/linux#376),
 * which owns its EHCI controller; this phone's is shared.
 *
 * See Documentation/ABI/testing/sysfs-platform-apple-s5l-baseband. The modem is
 * held in reset, and its supply left alone, until userspace, which has to send
 * it its firmware anyway, asks:
 *
 *   echo 1 > /sys/bus/platform/devices/baseband/modem_power  on, or off and on
 *   echo 0 > /sys/bus/platform/devices/baseband/modem_power  off
 *   echo 1 > /sys/bus/platform/devices/baseband/reenumerate  look at it anew
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/usb.h>
#include <linux/usb/hcd.h>
#include <linux/workqueue.h>

/* Milliseconds; the numbered ones are the device tree's "config" */
#define BB_RADIO_ON_MS		500	/* [1] the power key */
#define BB_SUPPLY_OFF_MS	1000	/* [3] HSIC, longer than [0], the battery supply's 131 */
#define BB_PMU_RESET_MS		131	/* [6] */
#define BB_PMU_RELEASE_MS	37	/* [7] */
#define BB_BEFORE_RADIO_ON_MS	100
#define BB_HSIC_READY_MS	20

struct s5l_baseband {
	struct device *dev;
	struct usb_device *root_hub;	/* the EHCI controller's */
	u32 port;

	struct regulator *hsic_supply;
	struct gpio_desc *bb_on;	/* battery supply */
	struct gpio_desc *pmu_reset;	/* the modem's own PMU */
	struct gpio_desc *reset;
	struct gpio_desc *radio_on;	/* the power key */
	struct gpio_desc *reset_det;	/* the modem is in reset */
	struct gpio_desc *hsic_ready;
	struct gpio_desc *host_ready;
	struct gpio_desc *device_ready;
	struct gpio_desc *uart_rts;	/* would feed the modem while it is off */

	struct mutex lock;		/* the lines and the two below */
	bool on;
	bool hsic_on;
	struct work_struct reset_work;
};

/* The PMU now and then ignores a write to a pin's register (apple-pmu-pwrsw.c) */
static int s5l_baseband_supply(struct s5l_baseband *bb, int on)
{
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = gpiod_direction_output(bb->bb_on, on);
		if (ret)
			return ret;
		if (gpiod_get_value_cansleep(bb->bb_on) == on)
			return 0;
		msleep(1);
	}
	return -EIO;
}

/* With a reference, or NULL */
static struct usb_device *s5l_baseband_usb(struct s5l_baseband *bb)
{
	struct usb_device *udev;

	usb_lock_device(bb->root_hub);
	udev = usb_get_dev(usb_hub_find_child(bb->root_hub, bb->port));
	usb_unlock_device(bb->root_hub);
	return udev;
}

static bool s5l_baseband_wait_usb(struct s5l_baseband *bb, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);
	struct usb_device *udev;

	do {
		usb_hcd_poll_rh_status(bus_to_hcd(bb->root_hub->bus));
		msleep(50);
		udev = s5l_baseband_usb(bb);
		if (udev) {
			dev_dbg(bb->dev, "on USB as %04x:%04x\n",
				le16_to_cpu(udev->descriptor.idVendor),
				le16_to_cpu(udev->descriptor.idProduct));
			usb_put_dev(udev);
			return true;
		}
	} while (time_before(jiffies, end));
	return false;
}

static bool s5l_baseband_wait_line(struct gpio_desc *line, int want, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms);

	while (gpiod_get_value_cansleep(line) != want) {
		if (time_after(jiffies, end))
			return false;
		msleep(5);
	}
	return true;
}

static void s5l_baseband_report(struct s5l_baseband *bb, const char *when)
{
	dev_dbg(bb->dev, "%s: in reset %d, device ready %d\n", when,
		gpiod_get_value_cansleep(bb->reset_det),
		gpiod_get_value_cansleep(bb->device_ready));
}

/* AppleBasebandN94's power-off, after the HSIC lines and supply */
static void s5l_baseband_off(struct s5l_baseband *bb)
{
	bb->on = false;
	gpiod_set_value_cansleep(bb->host_ready, 0);
	gpiod_set_value_cansleep(bb->hsic_ready, 0);
	if (bb->hsic_on) {
		regulator_disable(bb->hsic_supply);
		bb->hsic_on = false;
	}
	gpiod_set_value_cansleep(bb->uart_rts, 0);
	gpiod_set_value_cansleep(bb->pmu_reset, 1);
	msleep(BB_PMU_RESET_MS);
	gpiod_set_value_cansleep(bb->reset, 1);
	gpiod_set_value_cansleep(bb->radio_on, 0);
	if (s5l_baseband_supply(bb, 0))
		dev_err(bb->dev, "the supply cannot be switched off\n");
}

static int s5l_baseband_on(struct s5l_baseband *bb)
{
	int ret;

	/*
	 * Whatever the boot loader left: all off. The PMU's switch does not
	 * tell its state before its first use, hence on and off.
	 */
	if (!bb->hsic_on) {
		ret = regulator_enable(bb->hsic_supply);
		if (ret)
			return ret;
		bb->hsic_on = true;
	}
	s5l_baseband_off(bb);
	msleep(BB_SUPPLY_OFF_MS);

	/* powerCycleModemGated */
	ret = s5l_baseband_supply(bb, 1);
	if (ret) {
		dev_err(bb->dev, "the supply cannot be switched on: %d\n", ret);
		return ret;
	}
	msleep(BB_PMU_RELEASE_MS);
	gpiod_set_value_cansleep(bb->pmu_reset, 0);
	gpiod_set_value_cansleep(bb->reset, 0);
	bb->on = true;

	/* setRadioOnGated */
	msleep(BB_BEFORE_RADIO_ON_MS);
	gpiod_set_value_cansleep(bb->radio_on, 1);
	msleep(BB_RADIO_ON_MS);
	gpiod_set_value_cansleep(bb->radio_on, 0);
	if (!s5l_baseband_wait_line(bb->reset_det, 0, 1500))
		dev_warn(bb->dev, "still in reset\n");
	s5l_baseband_report(bb, "powered");

	/* The HSIC link */
	ret = regulator_enable(bb->hsic_supply);
	if (ret)
		goto fail;
	bb->hsic_on = true;
	msleep(30);
	gpiod_set_value_cansleep(bb->hsic_ready, 1);
	msleep(BB_HSIC_READY_MS);
	gpiod_set_value_cansleep(bb->host_ready, 1);
	if (!s5l_baseband_wait_line(bb->device_ready, 1, 500))
		dev_warn(bb->dev, "no DEVICE_READY\n");
	if (s5l_baseband_wait_usb(bb, 2000))
		return 0;

	/* The SE's modem now and then wants to see the host wake once more */
	s5l_baseband_report(bb, "not on USB, again");
	gpiod_set_value_cansleep(bb->host_ready, 0);
	msleep(25);
	gpiod_set_value_cansleep(bb->host_ready, 1);
	if (s5l_baseband_wait_usb(bb, 2500))
		return 0;
	ret = -ETIMEDOUT;
fail:
	s5l_baseband_report(bb, "failed");
	dev_err(bb->dev, "cannot be switched on: %d\n", ret);
	s5l_baseband_off(bb);
	return ret;
}

/*
 * A program that has just started keeps DEVICE_READY low until the host
 * shows that it is there again: its port off, and HOST_READY low and high.
 */
static void s5l_baseband_reconnect(struct s5l_baseband *bb)
{
	int ret;

	s5l_baseband_report(bb, "reconnect");
	ret = usb_control_msg_send(bb->root_hub, 0, USB_REQ_CLEAR_FEATURE, USB_RT_PORT,
				   USB_PORT_FEAT_ENABLE, bb->port, NULL, 0,
				   USB_CTRL_SET_TIMEOUT, GFP_KERNEL);
	if (ret)
		dev_warn(bb->dev, "the port cannot be disabled: %d\n", ret);
	gpiod_set_value_cansleep(bb->host_ready, 0);
	msleep(50);
	gpiod_set_value_cansleep(bb->host_ready, 1);
	if (!s5l_baseband_wait_line(bb->device_ready, 1, 1500))
		dev_warn(bb->dev, "no DEVICE_READY\n");
	usb_hcd_poll_rh_status(bus_to_hcd(bb->root_hub->bus));
	msleep(250);
}

/*
 * Nothing on an HSIC link shows that the device left, and the modem becomes
 * another one when its next program starts. Resetting the device notices
 * that and has the hub enumerate the new one, as for the Wi-Fi chip.
 */
static int s5l_baseband_reenumerate(struct s5l_baseband *bb)
{
	struct usb_device *udev;
	int ret;

	if (!bb->on)
		return -ENODEV;
	if (!gpiod_get_value_cansleep(bb->device_ready))
		s5l_baseband_reconnect(bb);
	udev = s5l_baseband_usb(bb);
	if (udev) {
		ret = usb_lock_device_for_reset(udev, NULL);
		if (!ret) {
			ret = usb_reset_device(udev);
			usb_unlock_device(udev);
		}
		usb_put_dev(udev);
		dev_dbg(bb->dev, "reset on USB: %d\n", ret);
	}
	return s5l_baseband_wait_usb(bb, 8000) ? 0 : -ETIMEDOUT;
}

static void s5l_baseband_reset_work(struct work_struct *work)
{
	struct s5l_baseband *bb = container_of(work, struct s5l_baseband, reset_work);
	struct usb_device *udev;
	bool loader;

	mutex_lock(&bb->lock);
	udev = bb->on ? s5l_baseband_usb(bb) : NULL;
	if (udev) {
		s5l_baseband_report(bb, "restarted");
		/* Out of the boot ROM's download mode: the loader took over */
		loader = le16_to_cpu(udev->descriptor.idVendor) == 0x05c6 &&
			 le16_to_cpu(udev->descriptor.idProduct) == 0x9008;
		usb_put_dev(udev);
		if (loader && !gpiod_get_value_cansleep(bb->reset_det)) {
			msleep(250);
			s5l_baseband_reenumerate(bb);
		}
	}
	mutex_unlock(&bb->lock);
}

static irqreturn_t s5l_baseband_reset_irq(int irq, void *data)
{
	struct s5l_baseband *bb = data;

	schedule_work(&bb->reset_work);
	return IRQ_HANDLED;
}

static ssize_t power_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct s5l_baseband *bb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(bb->on));
}

static ssize_t power_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct s5l_baseband *bb = dev_get_drvdata(dev);
	bool on;
	int ret = kstrtobool(buf, &on);

	if (ret)
		return ret;
	mutex_lock(&bb->lock);
	if (on)
		ret = s5l_baseband_on(bb);
	else
		s5l_baseband_off(bb);
	mutex_unlock(&bb->lock);
	return ret ?: count;
}

static ssize_t reenumerate_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct s5l_baseband *bb = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&bb->lock);
	ret = s5l_baseband_reenumerate(bb);
	mutex_unlock(&bb->lock);
	return ret ?: count;
}

/* "power" is taken by the driver core's own directory */
static struct device_attribute dev_attr_modem_power = __ATTR(modem_power, 0644, power_show, power_store);
static DEVICE_ATTR_WO(reenumerate);

static struct attribute *s5l_baseband_attrs[] = {
	&dev_attr_modem_power.attr,
	&dev_attr_reenumerate.attr,
	NULL
};
ATTRIBUTE_GROUPS(s5l_baseband);

struct s5l_baseband_hub_search {
	struct device *host;
	struct usb_device *root_hub;
};

static int s5l_baseband_match_hub(struct usb_device *udev, void *data)
{
	struct s5l_baseband_hub_search *search = data;

	if (udev->parent || udev->dev.parent != search->host)
		return 0;
	search->root_hub = usb_get_dev(udev);
	return 1;
}

static void s5l_baseband_put_hub(void *data)
{
	usb_put_dev(data);
}

static int s5l_baseband_host(struct s5l_baseband *bb)
{
	struct s5l_baseband_hub_search search = {};
	struct device_node *np = of_parse_phandle(bb->dev->of_node, "apple,usb-host", 0);
	struct platform_device *host;
	int ret = -EPROBE_DEFER;

	if (!np)
		return dev_err_probe(bb->dev, -EINVAL, "no apple,usb-host\n");
	host = of_find_device_by_node(np);
	of_node_put(np);
	if (!host)
		return -EPROBE_DEFER;
	device_lock(&host->dev);
	if (device_is_bound(&host->dev)) {
		search.host = &host->dev;
		ret = usb_for_each_dev(&search, s5l_baseband_match_hub) ? 0 : -ENODEV;
	}
	device_unlock(&host->dev);
	if (!ret) {
		bb->root_hub = search.root_hub;
		ret = devm_add_action_or_reset(bb->dev, s5l_baseband_put_hub, bb->root_hub);
	}
	/* Unbinds this driver before the host's */
	if (!ret && !device_link_add(bb->dev, &host->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		ret = -EINVAL;
	put_device(&host->dev);
	return ret;
}

static int s5l_baseband_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s5l_baseband *bb;
	int ret, irq, i;

	bb = devm_kzalloc(dev, sizeof(*bb), GFP_KERNEL);
	if (!bb)
		return -ENOMEM;
	bb->dev = dev;
	platform_set_drvdata(pdev, bb);
	INIT_WORK(&bb->reset_work, s5l_baseband_reset_work);
	ret = devm_mutex_init(dev, &bb->lock);
	if (ret)
		return ret;
	ret = of_property_read_u32(dev->of_node, "apple,usb-port", &bb->port);
	if (ret)
		return dev_err_probe(dev, ret, "no apple,usb-port\n");
	ret = s5l_baseband_host(bb);
	if (ret)
		return ret;

	bb->hsic_supply = devm_regulator_get(dev, "hsic");
	if (IS_ERR(bb->hsic_supply))
		return dev_err_probe(dev, PTR_ERR(bb->hsic_supply), "hsic-supply\n");

	{
		const struct {
			struct gpio_desc **line;
			const char *name;
			enum gpiod_flags flags;
		} lines[] = {
			{ &bb->bb_on, "bb-on", GPIOD_ASIS },
			{ &bb->pmu_reset, "pmu-reset", GPIOD_ASIS },
			{ &bb->reset, "reset", GPIOD_ASIS },
			{ &bb->radio_on, "radio-on", GPIOD_OUT_LOW },
			{ &bb->reset_det, "reset-detect", GPIOD_IN },
			{ &bb->hsic_ready, "hsic-ready", GPIOD_OUT_LOW },
			{ &bb->host_ready, "host-ready", GPIOD_OUT_LOW },
			{ &bb->device_ready, "device-ready", GPIOD_IN },
			{ &bb->uart_rts, "uart-rts", GPIOD_OUT_LOW },
		};

		for (i = 0; i < ARRAY_SIZE(lines); i++) {
			*lines[i].line = devm_gpiod_get(dev, lines[i].name, lines[i].flags);
			if (IS_ERR(*lines[i].line))
				return dev_err_probe(dev, PTR_ERR(*lines[i].line),
						     "%s line\n", lines[i].name);
		}
	}
	/* Not GPIOD_OUT_LOW above: a modem that is on would be let out of reset */
	ret = gpiod_direction_output(bb->reset, 1);
	if (!ret)
		ret = gpiod_direction_output(bb->pmu_reset, 1);
	if (ret)
		return dev_err_probe(dev, ret, "reset lines\n");

	irq = gpiod_to_irq(bb->reset_det);
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL, s5l_baseband_reset_irq,
						IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT, "baseband-reset", bb);
		if (ret)
			dev_warn(dev, "no reset interrupt: %d\n", ret);
	}
	usb_disable_autosuspend(bb->root_hub);
	s5l_baseband_report(bb, "ready, off");
	return 0;
}

static void s5l_baseband_stop(struct platform_device *pdev)
{
	struct s5l_baseband *bb = platform_get_drvdata(pdev);

	mutex_lock(&bb->lock);
	if (bb->on)
		s5l_baseband_off(bb);
	mutex_unlock(&bb->lock);
	cancel_work_sync(&bb->reset_work);
}

static const struct of_device_id s5l_baseband_of_match[] = {
	{ .compatible = "apple,n41-baseband" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5l_baseband_of_match);

static struct platform_driver s5l_baseband_driver = {
	.probe = s5l_baseband_probe,
	.remove = s5l_baseband_stop,
	.shutdown = s5l_baseband_stop,
	.driver = {
		.name = "apple-s5l-baseband",
		.of_match_table = s5l_baseband_of_match,
		.dev_groups = s5l_baseband_groups,
	},
};
module_platform_driver(s5l_baseband_driver);

MODULE_DESCRIPTION("Apple iPhone 5 modem power and HSIC handshake");
MODULE_LICENSE("GPL");

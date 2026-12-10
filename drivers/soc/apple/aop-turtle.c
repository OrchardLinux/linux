// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Factory-calibration handoff for the AOP's Turtle force-sensor service. */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>

#define AOP_TURTLE_CALIBRATION_STATE	0x3d
#define AOP_TURTLE_CALIBRATION_OK		1
#define AOP_TURTLE_CALIBRATION_FAILED	2

static bool trace_reports;
module_param(trace_reports, bool, 0644);
MODULE_PARM_DESC(trace_reports, "Log raw Turtle reports during force-sensor bring-up");

static void apple_aop_turtle_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct device *dev = cookie;

	dev_info_ratelimited(dev, "Turtle report 0x%x, %zu bytes: %*ph\n", subtype, len,
			     (int)min_t(size_t, len, 40), data);
}

static void apple_aop_turtle_unlisten(void *data)
{
	apple_aop_unlisten(data);
}

static int apple_aop_turtle_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	static const struct {
		const char *property;
		u32 key;
	} calibration[] = {
		{ "apple,module-revision", 0xd7 },
		{ "apple,bt-pico-cal", 0xb },
		{ "apple,orb-offset-cal", 0xd0 },
		{ "apple,bt-inverse-filter-cal", 0xd1 },
		{ "apple,turtle-temperature-cal", 0xd5 },
		{ "apple,turtle-hot-probe-cal", 0xd6 },
	};
	struct device *dev = &pdev->dev;
	u32 state = AOP_TURTLE_CALIBRATION_OK;
	unsigned int applied = 0, i;
	__le32 handoff;
	const void *blob;
	int ret, len;

	if (!service)
		return -ENODEV;
	if (trace_reports) {
		ret = apple_aop_listen(service, apple_aop_turtle_report, dev);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, apple_aop_turtle_unlisten, (void *)service);
		if (ret)
			return ret;
	}

	/* iOS treats absent properties in this table as optional. */
	for (i = 0; i < ARRAY_SIZE(calibration); i++) {
		blob = of_get_property(dev->of_node, calibration[i].property, &len);
		if (!blob || !len)
			continue;
		ret = apple_aop_set_property(service, calibration[i].key, blob, len);
		if (ret) {
			dev_warn(dev, "%s not applied: %d\n", calibration[i].property, ret);
			state = AOP_TURTLE_CALIBRATION_FAILED;
		} else {
			applied++;
		}
	}
	if (!applied)
		return dev_err_probe(dev, -ENODATA, "no Turtle calibration applied\n");

	/* Match iOS: 1 on the no-error path, 2 after a calibration error. */
	handoff = cpu_to_le32(state);
	ret = apple_aop_set_property(service, AOP_TURTLE_CALIBRATION_STATE,
				     &handoff, sizeof(handoff));
	if (ret)
		return dev_err_probe(dev, ret, "Turtle calibration handoff failed\n");
	dev_info(dev, "calibration handoff state %u (%u properties applied)\n", state, applied);
	return state == AOP_TURTLE_CALIBRATION_OK ? 0 : -EIO;
}

static const struct of_device_id apple_aop_turtle_of_match[] = {
	{ .compatible = "apple,t8010-aop-turtle" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_aop_turtle_of_match);

static struct platform_driver apple_aop_turtle_driver = {
	.probe = apple_aop_turtle_probe,
	.driver = {
		.name = "apple-aop-turtle",
		.of_match_table = apple_aop_turtle_of_match,
	},
};
module_platform_driver(apple_aop_turtle_driver);

MODULE_DESCRIPTION("Apple AOP Turtle force-sensor calibration");
MODULE_LICENSE("Dual MIT/GPL");

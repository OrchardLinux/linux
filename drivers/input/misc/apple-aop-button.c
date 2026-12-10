// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Home button reports from the Apple AOP's aop-button service.
 *
 * The T8010 firmware's HID descriptor defines report 0x80: the first
 * data byte is Consumer/Menu (0x0c/0x40), followed by sensor fields.
 * This is independent of the Mesa SPI finger-present status bit.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop.h>

#define AOP_BUTTON_REPORT		0xc4
#define AOP_BUTTON_MIN_REPORT_LEN		2
#define AOP_BUTTON_REPORT_ID		0x80
#define AOP_BUTTON_INTERVAL_US		10000
#define AOP_BUTTON_GET_PROPERTY		0xa
#define AOP_BUTTON_MAGGIE_READY		0x26
#define AOP_BUTTON_ENABLE			0x24
#define AOP_BUTTON_VERBOSE_PROPERTY	0x28

static bool trace_reports;
module_param(trace_reports, bool, 0644);
MODULE_PARM_DESC(trace_reports, "Log raw AOP button reports during bring-up");

/* Diagnostic only: the caller must first verify Maggie FPGA configuration. */
static bool probe_maggie_ready;
module_param(probe_maggie_ready, bool, 0444);
MODULE_PARM_DESC(probe_maggie_ready, "Test the Maggie-ready notification after FPGA loading");

/* Keep separate from normal probe until the sensor initialization is verified. */
static bool probe_enable;
module_param(probe_enable, bool, 0444);
MODULE_PARM_DESC(probe_enable, "Test the button sensor enable notification");

/* Diagnostic Linux-chosen settings; no haptic asset is selected. */
static unsigned int probe_click_config;
module_param(probe_click_config, uint, 0444);
MODULE_PARM_DESC(probe_click_config, "Report gates: 0=off, 1=twelve entries, 2=all 51; haptic slot -1 and zero gain");

struct apple_aop_button {
	struct device *dev;
	const struct apple_aop_service *service;
	struct input_dev *input;
	bool seen_report;
	bool enabled;
	struct dentry *debug_dir;
	struct mutex debug_lock; /* diagnostic state, clock references and snapshots */
	bool verbose_changed;
	u8 original_verbose;
	struct clk *mclk, *maggie;
	bool power_held;
	u64 click_gates;
	bool sim_mode;
	bool sim_finger;
	bool scan_msg_mode;
};

static int apple_aop_button_click_config(struct apple_aop_button *button, bool enable)
{
	/* Firmware states 0/1 and terminal states 14/15, at all three speeds. */
	static const u32 states[] = { 0, 1, 14, 15 };
	const __le32 global[] = { cpu_to_le32(1), 0 }; /* stages, force feel */
	struct {
		__le32 state;
		__le32 speed;
		u8 enable;
		__le32 gain;
		__le64 min_time;
		__le64 max_time;
		__le32 slot;
		__le32 reserved;
	} __packed config = { .slot = cpu_to_le32(U32_MAX) };
	unsigned int i, speed, state, bit;
	unsigned int count = probe_click_config == 2 ? 17 : ARRAY_SIZE(states);
	int ret, first_error = 0;

	static_assert(sizeof(config) == 37);
	static_assert(offsetof(typeof(config), slot) == 29);
	if (enable) {
		ret = apple_aop_set_property(button->service, 0xda, global, sizeof(global));
		if (ret)
			return dev_err_probe(button->dev, ret,
					     "click global configuration failed\n");
	}
	for (speed = 0; speed < 3; speed++) {
		config.speed = cpu_to_le32(speed);
		for (i = 0; i < count; i++) {
			state = probe_click_config == 2 ? i : states[i];
			bit = speed * 17 + state;
			if (!enable && !(button->click_gates & BIT_ULL(bit)))
				continue;
			config.state = cpu_to_le32(state);
			config.enable = enable;
			ret = apple_aop_set_property(button->service, 0xd8, &config,
						     sizeof(config));
			if (ret) {
				dev_warn(button->dev, "click gate %u/%u enable %u failed: %d\n",
					 state, speed, enable, ret);
				if (enable)
					return ret;
				if (!first_error)
					first_error = ret;
				continue;
			}
			if (enable)
				button->click_gates |= BIT_ULL(bit);
			else
				button->click_gates &= ~BIT_ULL(bit);
		}
	}
	dev_info(button->dev, "diagnostic click gates %s: mask 0x%013llx, slot -1, gain 0\n",
		 enable ? "enabled" : "disabled", button->click_gates);
	/* The global force-feel choice is volatile and remains until AOP reset. */
	return first_error;
}

/* Caller holds debug_lock; each held clock reference is released exactly once. */
static int apple_aop_button_hold_power(struct apple_aop_button *button, bool hold)
{
	struct of_phandle_args spec = { .args_count = 1 };
	struct clk *mclk, *maggie;
	int ret;

	if (hold == button->power_held)
		return 0;
	if (!hold) {
		clk_disable_unprepare(button->maggie);
		clk_disable_unprepare(button->mclk);
		clk_put(button->maggie);
		clk_put(button->mclk);
		button->power_held = false;
		return 0;
	}

	/* Temporary diagnostic lookup until button clock dependencies are described. */
	spec.np = of_get_child_by_name(button->dev->parent->of_node, "spuapp");
	if (!spec.np)
		return -ENODEV;
	spec.args[0] = 0;
	mclk = of_clk_get_from_provider(&spec);
	spec.args[0] = 1;
	maggie = of_clk_get_from_provider(&spec);
	of_node_put(spec.np);
	if (IS_ERR(mclk)) {
		ret = PTR_ERR(mclk);
		goto put_maggie;
	}
	if (IS_ERR(maggie)) {
		ret = PTR_ERR(maggie);
		goto put_mclk;
	}
	ret = clk_prepare_enable(mclk);
	if (ret)
		goto put_mclk;
	ret = clk_prepare_enable(maggie);
	if (ret) {
		clk_disable_unprepare(mclk);
		goto put_mclk;
	}
	button->mclk = mclk;
	button->maggie = maggie;
	button->power_held = true;
	return 0;

put_mclk:
	clk_put(mclk);
put_maggie:
	if (!IS_ERR(maggie))
		clk_put(maggie);
	return ret;
}

static int apple_aop_button_power_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;

	mutex_lock(&button->debug_lock);
	*value = button->power_held;
	mutex_unlock(&button->debug_lock);
	return 0;
}

static int apple_aop_button_power_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	int ret;

	if (value > 1)
		return -EINVAL;
	mutex_lock(&button->debug_lock);
	ret = apple_aop_button_hold_power(button, value);
	mutex_unlock(&button->debug_lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_power_fops, apple_aop_button_power_get,
			 apple_aop_button_power_set, "%llu\n");

static int apple_aop_button_get_property(struct apple_aop_button *button, u32 key,
					 void *reply, size_t len, u32 *status)
{
	const __le32 request[2] = { 0, cpu_to_le32(key) };

	return apple_aop_call_status(button->service, AOP_BUTTON_GET_PROPERTY,
				     request, sizeof(request), reply, len, status);
}

static int apple_aop_button_state_show(struct seq_file *seq, void *unused)
{
	static const struct {
		u32 key;
		u8 len;
	} properties[] = {
		/* property 5 is a known no-op; kept as a negative control */
		{ 0, 4 }, { 5, 4 }, { 0x28, 1 }, { 0xd0, 9 }, { 0xd1, 9 },
		{ 0xd4, 1 }, { 0xd5, 1 }, { 0xd9, 4 }, { 0xdc, 4 }, { 0xdd, 4 },
	};
	struct apple_aop_button *button = seq->private;
	u8 reply[9];
	u32 status;
	int ret, i;

	mutex_lock(&button->debug_lock);
	for (i = 0; i < ARRAY_SIZE(properties); i++) {
		memset(reply, 0, sizeof(reply));
		ret = apple_aop_button_get_property(button, properties[i].key, reply,
						    properties[i].len, &status);
		if (ret)
			seq_printf(seq, "property 0x%x: transport %d\n", properties[i].key, ret);
		else
			seq_printf(seq, "property 0x%x: status 0x%08x, data %*ph\n",
				   properties[i].key, status, properties[i].len, reply);
	}
	mutex_unlock(&button->debug_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_aop_button_state);

static int apple_aop_button_verbose_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;
	u8 verbose = 0;
	u32 status;
	int ret;

	ret = apple_aop_button_get_property(button, AOP_BUTTON_VERBOSE_PROPERTY,
					    &verbose, sizeof(verbose), &status);
	if (ret)
		return ret;
	if (status)
		return -EIO;
	*value = verbose;
	return 0;
}

static int apple_aop_button_verbose_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	u8 verbose = value;
	u64 original;
	int ret;

	if (value > 1)
		return -EINVAL;
	mutex_lock(&button->debug_lock);
	if (!button->verbose_changed) {
		ret = apple_aop_button_verbose_get(button, &original);
		if (ret)
			goto out;
		button->original_verbose = original;
	}
	ret = apple_aop_set_property(button->service, AOP_BUTTON_VERBOSE_PROPERTY,
				     &verbose, sizeof(verbose));
	if (!ret)
		button->verbose_changed = true;
out:
	mutex_unlock(&button->debug_lock);
	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_verbose_fops, apple_aop_button_verbose_get,
			 apple_aop_button_verbose_set, "%llu\n");

static void apple_aop_button_debug_remove(void *data)
{
	struct apple_aop_button *button = data;
	int ret;

	debugfs_remove_recursive(button->debug_dir);
	mutex_lock(&button->debug_lock);
	apple_aop_button_hold_power(button, false);
	mutex_unlock(&button->debug_lock);
	if (button->verbose_changed) {
		ret = apple_aop_set_property(button->service, AOP_BUTTON_VERBOSE_PROPERTY,
					     &button->original_verbose,
					     sizeof(button->original_verbose));
		if (ret)
			dev_warn(button->dev, "cannot restore firmware logging: %d\n", ret);
	}
}

static int apple_aop_button_enable(struct apple_aop_button *button, bool enable)
{
	struct {
		__le32 retcode;
		u8 enable;
	} __packed request = { .enable = enable };
	u32 status;
	int ret;

	ret = apple_aop_call_status(button->service, AOP_BUTTON_ENABLE,
				    &request, sizeof(request), NULL, 0, &status);
	if (ret)
		return ret;
	dev_info(button->dev, "button sensor enable %u: status 0x%08x\n", enable, status);
	return status ? -EIO : 0;
}

static void apple_aop_button_report(void *cookie, u16 subtype, const void *data, size_t len)
{
	struct apple_aop_button *button = cookie;
	const u8 *report = data;

	if (trace_reports)
		dev_info_ratelimited(button->dev, "button report 0x%x, %zu bytes: %*ph\n",
				     subtype, len, (int)min_t(size_t, len, 40), data);

	/* The AOP core supplies the HID report without the iOS buffer header. */
	if (subtype != AOP_BUTTON_REPORT || len < AOP_BUTTON_MIN_REPORT_LEN ||
	    report[0] != AOP_BUTTON_REPORT_ID || report[1] > 1) {
		dev_warn_ratelimited(button->dev,
				     "unexpected button report 0x%x, %zu bytes: %*ph\n",
				     subtype, len, (int)min_t(size_t, len, 40), data);
		return;
	}

	if (!button->seen_report) {
		dev_info(button->dev, "Home button report stream active (%zu bytes)\n", len);
		button->seen_report = true;
	}
	input_report_key(button->input, KEY_HOMEPAGE, report[1]);
	input_sync(button->input);
}

static int apple_aop_button_set_property_status(struct apple_aop_button *button,
						u32 key, const void *value,
						size_t len, u32 *status)
{
	u8 buf[8 + 64];
	__le32 zero = 0;
	__le32 k = cpu_to_le32(key);

	if (len > 64)
		return -EINVAL;
	memcpy(buf, &zero, sizeof(zero));
	memcpy(buf + 4, &k, sizeof(k));
	memcpy(buf + 8, value, len);
	return apple_aop_call_status(button->service, APPLE_AOP_SET_PROPERTY,
				     buf, 8 + len, NULL, 0, status);
}

static int apple_aop_button_sim_finger_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	__le32 gate = cpu_to_le32(1);
	u8 payload[22] = {0}; /* 4-byte transport return code + 18-byte event */
	u32 pstatus = 0;
	u32 status = 0;
	int ret;

	if (value > 1)
		return -EINVAL;
	mutex_lock(&button->debug_lock);
	ret = apple_aop_button_set_property_status(button, 0xd9, &gate,
						   sizeof(gate), &pstatus);
	dev_info(button->dev, "sim gate 0xd9: ret=%d status=0x%08x\n", ret, pstatus);
	if (!ret && pstatus)
		ret = -EIO;
	if (ret)
		goto out;
	button->sim_mode = true;
	payload[4] = 0; /* kSSHBSimulatedEventFingerDetect */
	payload[13] = value ? 1 : 0;
	ret = apple_aop_call_status(button->service, 0x2b, payload, sizeof(payload),
				    NULL, 0, &status);
	dev_info(button->dev, "sim 0x2b: ret=%d status=0x%08x\n", ret, status);
	if (!ret && status)
		ret = -EIO;
	if (!ret)
		button->sim_finger = value;
out:
	mutex_unlock(&button->debug_lock);
	return ret;
}

static int apple_aop_button_sim_finger_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;

	mutex_lock(&button->debug_lock);
	*value = button->sim_finger;
	mutex_unlock(&button->debug_lock);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_sim_finger_fops,
			 apple_aop_button_sim_finger_get,
			 apple_aop_button_sim_finger_set, "%llu\n");

static int apple_aop_button_scan_msg_set(void *data, u64 value);

/*
 * The periodic Turtle scan gate is notification key 6, not property 5.
 * `scan_enable` and `scan_msg` both send the key-6 message through subtype
 * 0x105; key 5 is a no-op.  Whether the AP can deliver a scalar key through
 * 0x105 is still unresolved, so a negative result is an ABI question, not
 * proof that the scan cannot be enabled.
 */
static int apple_aop_button_scan_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	int ret;

	if (value > 1)
		return -EINVAL;
	if (value) {
		ret = apple_aop_button_verbose_set(button, 1);
		if (ret)
			return ret;
	}
	return apple_aop_button_scan_msg_set(data, value);
}

static int apple_aop_button_scan_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;

	mutex_lock(&button->debug_lock);
	*value = button->scan_msg_mode;
	mutex_unlock(&button->debug_lock);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_scan_fops,
			 apple_aop_button_scan_get,
			 apple_aop_button_scan_set, "%llu\n");

/*
 * The scan handler is reached through subtype 0x105, not through the generic
 * property-set subtype.  Its payload is {return code, key, value}; the
 * verified scan key is 6 (key 5 is a no-op).  The AP-side 0x105 argument ABI
 * is still under investigation, so a timeout here does not close the route.
 */
static int apple_aop_button_scan_msg_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	struct {
		__le32 retcode;
		__le32 key;
		__le32 value;
	} __packed msg = {
		.key = cpu_to_le32(6),
		.value = cpu_to_le32(value),
	};
	u8 reply[8] = {0};
	u32 status = 0;
	int ret;

	if (value > 1)
		return -EINVAL;
	mutex_lock(&button->debug_lock);
	/*
	 * The reply length becomes the EPIC inline length, which appears to be
	 * how the firmware distinguishes inline key/value arguments.
	 */
	ret = apple_aop_call_status(button->service, 0x105, &msg, sizeof(msg),
				    reply, sizeof(reply), &status);
	dev_info(button->dev,
		 "scan msg 0x105 key 6=%llu: ret=%d status=0x%08x reply=%*ph\n",
		 value, ret, status, (int)sizeof(reply), reply);
	if (!ret && status)
		ret = -EIO;
	if (!ret || ret == -ETIMEDOUT)
		button->scan_msg_mode = value;
	mutex_unlock(&button->debug_lock);
	return ret;
}

static int apple_aop_button_scan_msg_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;

	mutex_lock(&button->debug_lock);
	*value = button->scan_msg_mode;
	mutex_unlock(&button->debug_lock);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_scan_msg_fops,
			 apple_aop_button_scan_msg_get,
			 apple_aop_button_scan_msg_set, "%llu\n");

/*
 * Opcode 0x2b type 1 injects the 120-byte click-state message that the real
 * classifier would send, so it tests the click table and report producer
 * without the Turtle force input.  It bypasses the classifier: the report bit
 * is the event's btn field, while terminal/long only select the click state.
 * Keep the click-table slot at -1 until haptic playback is tested deliberately.
 */
static int apple_aop_button_sim_click_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	__le32 gate = cpu_to_le32(1);
	u8 payload[22] = {0}; /* 4-byte transport return code + 18-byte event */
	u32 pstatus = 0;
	u32 status = 0;
	int ret;

	if (value > 1)
		return -EINVAL;
	mutex_lock(&button->debug_lock);
	ret = apple_aop_button_set_property_status(button, 0xd9, &gate,
						   sizeof(gate), &pstatus);
	dev_info(button->dev, "sim-click gate 0xd9: ret=%d status=0x%08x\n",
		 ret, pstatus);
	if (!ret && pstatus)
		ret = -EIO;
	if (ret)
		goto out;
	if (value)
		button->sim_mode = true;
	payload[4] = 1; /* kSSHBSimulatedEventClick */
	payload[13] = value ? 1 : 0; /* btn */
	payload[18] = 1; /* click count; zero is forced to one by firmware */
	payload[19] = 0; /* terminal */
	payload[20] = 0; /* long */
	payload[21] = 0; /* speed, 0..2 */
	ret = apple_aop_call_status(button->service, 0x2b, payload, sizeof(payload),
				    NULL, 0, &status);
	dev_info(button->dev, "sim-click 0x2b: ret=%d status=0x%08x\n", ret, status);
	if (!ret && status)
		ret = -EIO;
	if (!value) {
		__le32 off = 0;
		u32 off_status = 0;
		int off_ret;

		/* Release the report bit, then restore the real force sensor. */
		off_ret = apple_aop_button_set_property_status(button, 0xd9, &off,
							       sizeof(off), &off_status);
		dev_info(button->dev, "sim-click gate off: ret=%d status=0x%08x\n",
			 off_ret, off_status);
		if (!off_ret && !off_status) {
			button->sim_finger = false;
			button->sim_mode = false;
		}
		if (!ret)
			ret = off_ret;
	}
out:
	mutex_unlock(&button->debug_lock);
	return ret;
}

static int apple_aop_button_sim_click_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;

	mutex_lock(&button->debug_lock);
	*value = button->sim_mode;
	mutex_unlock(&button->debug_lock);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_sim_click_fops,
			 apple_aop_button_sim_click_get,
			 apple_aop_button_sim_click_set, "%llu\n");

static int apple_aop_button_sensor_set(void *data, u64 value)
{
	struct apple_aop_button *button = data;
	int ret;

	if (value > 1)
		return -EINVAL;
	mutex_lock(&button->debug_lock);
	ret = apple_aop_button_enable(button, value);
	if (!ret)
		button->enabled = value;
	mutex_unlock(&button->debug_lock);
	return ret;
}

static int apple_aop_button_sensor_get(void *data, u64 *value)
{
	struct apple_aop_button *button = data;

	mutex_lock(&button->debug_lock);
	*value = button->enabled;
	mutex_unlock(&button->debug_lock);
	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(apple_aop_button_sensor_fops,
			 apple_aop_button_sensor_get,
			 apple_aop_button_sensor_set, "%llu\n");

static void apple_aop_button_stop(void *data)
{
	struct apple_aop_button *button = data;
	__le32 interval = 0;
	__le32 gate = 0;
	int ret;

	if (button->scan_msg_mode)
		apple_aop_button_scan_msg_set(button, 0);
	if (button->sim_mode) {
		if (button->sim_finger)
			apple_aop_button_sim_finger_set(button, 0);
		apple_aop_set_property(button->service, 0xd9, &gate, sizeof(gate));
		button->sim_finger = false;
		button->sim_mode = false;
	}
	if (button->enabled) {
		ret = apple_aop_button_enable(button, false);
		if (ret)
			dev_warn(button->dev, "cannot disable button sensor: %d\n", ret);
	}
	if (button->click_gates)
		apple_aop_button_click_config(button, false);
	ret = apple_aop_set_property(button->service, 0, &interval, sizeof(interval));
	if (ret)
		dev_warn(button->dev, "cannot stop button reports: %d\n", ret);
	apple_aop_unlisten(button->service);
	input_report_key(button->input, KEY_HOMEPAGE, 0);
	input_sync(button->input);
}

static void apple_aop_button_probe_state(struct apple_aop_button *button)
{
	struct {
		__le32 retcode;
		u8 ready;
	} __packed ready = { .ready = 1 };
	__le32 interval = cpu_to_le32(U32_MAX);
	u32 status;
	int ret;

	ret = apple_aop_button_get_property(button, 0, &interval, sizeof(interval), &status);
	if (ret)
		dev_warn(button->dev, "report interval readback failed: %d\n", ret);
	else
		dev_info(button->dev, "report interval readback: status 0x%08x, value %u\n",
			 status, le32_to_cpu(interval));

	if (!probe_maggie_ready)
		return;
	/* Match iOS opcode 0x26, including the EPIC leading return-code word. */
	ret = apple_aop_call_status(button->service, AOP_BUTTON_MAGGIE_READY,
				    &ready, sizeof(ready), NULL, 0, &status);
	if (ret)
		dev_warn(button->dev, "Maggie-ready probe failed: %d\n", ret);
	else
		dev_info(button->dev, "Maggie-ready probe: status 0x%08x\n", status);
}

static int apple_aop_button_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	__le32 interval = cpu_to_le32(AOP_BUTTON_INTERVAL_US);
	__le32 zero = 0;
	struct device *dev = &pdev->dev;
	struct apple_aop_button *button;
	int ret;

	if (!service)
		return -ENODEV;
	if (probe_click_config > 2)
		return dev_err_probe(dev, -EINVAL, "probe_click_config must be 0, 1 or 2\n");
	button = devm_kzalloc(dev, sizeof(*button), GFP_KERNEL);
	if (!button)
		return -ENOMEM;
	button->dev = dev;
	button->service = service;
	mutex_init(&button->debug_lock);
	button->input = devm_input_allocate_device(dev);
	if (!button->input)
		return -ENOMEM;
	button->input->name = "Apple AOP Home Button";
	button->input->id.bustype = BUS_HOST;
	input_set_capability(button->input, EV_KEY, KEY_HOMEPAGE);
	ret = input_register_device(button->input);
	if (ret)
		return ret;

	ret = apple_aop_listen(service, apple_aop_button_report, button);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_aop_button_stop, button);
	if (ret)
		return ret;

	/*
	 * A previous diagnostic instance may have left the simulation gate set;
	 * it disables the real force sensor, so start from a clean state.
	 */
	if (trace_reports) {
		ret = apple_aop_set_property(service, 0xd9, &zero, sizeof(zero));
		if (ret)
			dev_warn(dev, "cannot clear stale simulation gate: %d\n", ret);
	}

	/* Firmware property 0 starts/stops the button service's report timer. */
	ret = apple_aop_set_property(service, 0, &interval, sizeof(interval));
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable button reports\n");
	dev_info(dev, "button reports requested at %u us\n", AOP_BUTTON_INTERVAL_US);
	if (probe_click_config) {
		ret = apple_aop_button_click_config(button, true);
		if (ret)
			return dev_err_probe(dev, ret, "cannot configure diagnostic click gates\n");
	}
	if (trace_reports || probe_maggie_ready)
		apple_aop_button_probe_state(button);
	if (probe_enable) {
		ret = apple_aop_button_enable(button, true);
		if (ret)
			return dev_err_probe(dev, ret, "cannot enable button sensor\n");
		button->enabled = true;
	}
	if (trace_reports) {
		button->debug_dir = debugfs_create_dir(dev_name(dev), NULL);
		if (!IS_ERR(button->debug_dir)) {
			ret = devm_add_action_or_reset(dev, apple_aop_button_debug_remove, button);
			if (ret)
				return ret;
			debugfs_create_file("state", 0400, button->debug_dir, button,
					    &apple_aop_button_state_fops);
			debugfs_create_file("firmware_verbose", 0600, button->debug_dir, button,
					    &apple_aop_button_verbose_fops);
			debugfs_create_file("power_hold", 0600, button->debug_dir, button,
					    &apple_aop_button_power_fops);
			debugfs_create_file("sim_finger", 0600, button->debug_dir, button,
					    &apple_aop_button_sim_finger_fops);
			debugfs_create_file("sim_click", 0600, button->debug_dir, button,
					    &apple_aop_button_sim_click_fops);
			debugfs_create_file("scan_enable", 0600, button->debug_dir, button,
					    &apple_aop_button_scan_fops);
			debugfs_create_file("scan_msg", 0600, button->debug_dir, button,
					    &apple_aop_button_scan_msg_fops);
			debugfs_create_file("sensor_enable", 0600, button->debug_dir, button,
					    &apple_aop_button_sensor_fops);
		}
	}
	return 0;
}

static const struct of_device_id apple_aop_button_of_match[] = {
	{ .compatible = "apple,t8010-aop-button" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_aop_button_of_match);

static struct platform_driver apple_aop_button_driver = {
	.probe = apple_aop_button_probe,
	.driver = {
		.name = "apple-aop-button",
		.of_match_table = apple_aop_button_of_match,
	},
};
module_platform_driver(apple_aop_button_driver);

MODULE_DESCRIPTION("Apple AOP Home button input driver");
MODULE_LICENSE("Dual MIT/GPL");

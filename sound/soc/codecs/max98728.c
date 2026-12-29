// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX98728 speaker amplifier, as found in the iPad Pro 2018
 *
 * There is no public datasheet. The register map, the setup and the enable
 * and disable sequences are those of iOS's AppleMAX98728Amp on the J320. What
 * differs between the amplifiers of a board comes from the device tree, as
 * the ADT has it: "apple,speaker-config" (one record of the ADT's
 * speaker-config) and "apple,bde-config" (one record of its bde-config).
 *
 * Several amplifiers share the bus, the reset line and the fault interrupt.
 * An amplifier without a stream sits in reset: the line goes low once none of
 * them asks for it, and each sets itself up again when it comes back.
 *
 * No volume control: on a J317 no register write was heard to change the
 * level (0x003a, which iOS's driver sets, among them).
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define MAX98728_IRQ_STORM_LIMIT	32
#define MAX98728_AUTOSUSPEND_MS		2000

#define MAX98728_REG_IRQ_STATUS0	0x0007
#define MAX98728_REG_IRQ_CLEAR0		0x000d
#define MAX98728_REG_PATH_CFG0		0x0011
#define MAX98728_REG_TX_SLOT_EN		0x0018
#define MAX98728_REG_TX_SENSE_MASK0	0x001a
#define MAX98728_REG_TX_SENSE_MASK1	0x001b
#define MAX98728_REG_TX_HIZ_MASK0	0x001c
#define MAX98728_REG_TX_HIZ_MASK1	0x001d
#define MAX98728_REG_TX_SLOT_POS	0x001e
#define MAX98728_REG_TDM_MODE0		0x0023
#define MAX98728_REG_TDM_MODE1		0x0024
#define MAX98728_REG_TDM_CLK		0x0025
#define MAX98728_REG_SR_CFG0		0x0026
#define MAX98728_REG_SR_CFG1		0x0027
#define MAX98728_REG_TX_SLOT_SEL	0x0028
#define MAX98728_REG_RX_CFG0		0x002a
#define MAX98728_REG_RX_SLOT_MASK0	0x002c
#define MAX98728_REG_RX_SLOT_MASK1	0x002d
#define MAX98728_REG_RX_SLOT_MASK2	0x002e
#define MAX98728_REG_RX_HIZ_MASK0	0x002f
#define MAX98728_REG_RX_HIZ_MASK1	0x0030
#define MAX98728_REG_RX_CFG1		0x0031
#define MAX98728_REG_SPK_CFG0		0x0037
#define MAX98728_REG_SPK_EN		0x0039
#define MAX98728_REG_SPK_GAIN		0x003b
#define MAX98728_REG_IV_ADC_EN		0x003d
#define MAX98728_REG_BOOST_CFG0		0x003e
#define MAX98728_REG_BOOST_CFG1		0x003f
#define MAX98728_REG_BOOST_CFG2		0x0040
#define MAX98728_REG_BOOST_CFG3		0x0041
#define MAX98728_REG_BOOST_CFG4		0x0042
#define MAX98728_REG_BOOST_CFG5		0x0043
#define MAX98728_REG_BOOST_CFG6		0x0044
#define MAX98728_REG_BOOST_CFG7		0x0047
#define MAX98728_REG_BOOST_CFG8		0x0048
#define MAX98728_REG_BDE_CTRL		0x0052
#define MAX98728_REG_BDE_BLOCK1		0x0055
#define MAX98728_REG_BDE_BLOCK2		0x006f
#define MAX98728_REG_FILTER_CFG0	0x0073
#define MAX98728_REG_FILTER_CFG1	0x0074
#define MAX98728_REG_FILTER_CFG2	0x0075
#define MAX98728_REG_FILTER_CFG3	0x0076
#define MAX98728_REG_FILTER_CFG4	0x0077
#define MAX98728_REG_FILTER_CFG5	0x0079
#define MAX98728_REG_FILTER_CFG6	0x007a
#define MAX98728_REG_FILTER_CFG7	0x007b
#define MAX98728_REG_GLOBAL_EN		0x0500
#define MAX98728_REG_SW_RESET		0x0501

/* the ADT's records and the fields of speaker-config used here */
#define MAX98728_SC_LEN			20
#define MAX98728_SC_HIZ_MASK		0x0b
#define MAX98728_SC_RX_MASK		0x0e
#define MAX98728_SC_TX_SLOT		0x12
#define MAX98728_SC_SENSE_MASK		0x13
#define MAX98728_BDE_LEN		30

struct max98728 {
	struct device *dev;
	struct regmap *regmap;
	struct reset_control *reset;
	struct mutex lock;	/* the registers and the mute state */
	u8 sc[MAX98728_SC_LEN];
	u8 bde[MAX98728_BDE_LEN];
	int irq;
	bool irq_off;
	bool asleep;
	unsigned int irq_count;
	unsigned long irq_window;
};

static int max98728_clear_irqs(struct max98728 *amp, unsigned int status[3])
{
	unsigned int val;
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = regmap_read(amp->regmap, MAX98728_REG_IRQ_STATUS0 + i, &val);
		if (ret)
			return ret;
		if (status)
			status[i] = val;
		if (val) {
			ret = regmap_write(amp->regmap, MAX98728_REG_IRQ_CLEAR0 + i, val);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int max98728_setup(struct max98728 *amp)
{
	u8 tx_slot = amp->sc[MAX98728_SC_TX_SLOT];
	u8 rx_mask = amp->sc[MAX98728_SC_RX_MASK];
	const struct reg_sequence init[] = {
		/* 48 kHz, eight slots of 16 bits, clocked by BCLK */
		{ MAX98728_REG_TDM_MODE0,	0x64 },
		{ MAX98728_REG_TDM_MODE1,	0x00 },
		{ MAX98728_REG_TDM_CLK,		0x66 },
		{ MAX98728_REG_SR_CFG0,		0x08 },
		{ MAX98728_REG_SR_CFG1,		0x88 },
		{ MAX98728_REG_TX_SLOT_EN,	BIT(tx_slot) },
		{ MAX98728_REG_TX_SENSE_MASK0,	amp->sc[MAX98728_SC_SENSE_MASK] },
		{ MAX98728_REG_TX_SENSE_MASK1,	0x00 },
		{ MAX98728_REG_TX_HIZ_MASK0,	amp->sc[MAX98728_SC_HIZ_MASK] },
		{ MAX98728_REG_TX_HIZ_MASK1,	0xff },
		{ MAX98728_REG_TX_SLOT_POS,	(tx_slot - 1) * 2 },
		{ MAX98728_REG_RX_CFG0,		0x0f },
		{ MAX98728_REG_RX_SLOT_MASK0,	rx_mask },
		{ MAX98728_REG_RX_SLOT_MASK1,	0x00 },
		{ MAX98728_REG_RX_SLOT_MASK2,	0x00 },
		{ MAX98728_REG_RX_HIZ_MASK0,	(u8)~rx_mask },
		{ MAX98728_REG_RX_HIZ_MASK1,	0xff },
		{ MAX98728_REG_RX_CFG1,		0x02 },
		/* playback only: the sense ADCs stay off */
		{ MAX98728_REG_IV_ADC_EN,	0x00 },
		{ MAX98728_REG_PATH_CFG0,	0x03 },
		{ MAX98728_REG_SPK_CFG0,	0x33 },
		{ MAX98728_REG_BOOST_CFG0,	0xf7 },
		{ MAX98728_REG_BOOST_CFG3,	0x40 },
		{ MAX98728_REG_BOOST_CFG4,	0x05 },
		{ MAX98728_REG_BOOST_CFG5,	0x00 },
		{ MAX98728_REG_BOOST_CFG6,	0x17 },
		{ MAX98728_REG_BOOST_CFG7,	0x09 },
		{ MAX98728_REG_BOOST_CFG8,	0x0b },
		{ MAX98728_REG_FILTER_CFG0,	0x1c },
		{ MAX98728_REG_FILTER_CFG1,	0xa0 },
		{ MAX98728_REG_FILTER_CFG2,	0x07 },
		{ MAX98728_REG_FILTER_CFG3,	0x07 },
		{ MAX98728_REG_FILTER_CFG4,	0x01 },
		{ MAX98728_REG_FILTER_CFG5,	0x08 },
		{ MAX98728_REG_FILTER_CFG6,	0x03 },
		{ MAX98728_REG_FILTER_CFG7,	0x08 },
		/* silent and off until a stream asks for sound */
		{ MAX98728_REG_SPK_EN,		0x00 },
		{ MAX98728_REG_GLOBAL_EN,	0x00 },
	};
	struct regmap *map = amp->regmap;
	int ret;

	ret = regmap_write(map, MAX98728_REG_SW_RESET, 0x01);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = regmap_multi_reg_write(map, init, ARRAY_SIZE(init));
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MAX98728_REG_TX_SLOT_SEL, 0xcf, tx_slot);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MAX98728_REG_BOOST_CFG1, 0x1f, 0x1c);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MAX98728_REG_BOOST_CFG2, 0x21, 0x21);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MAX98728_REG_SPK_GAIN, 0x07, 0x01);
	if (ret)
		return ret;

	/* the brownout protection's tables */
	ret = regmap_write(map, MAX98728_REG_BDE_CTRL, amp->bde[0]);
	if (ret)
		return ret;
	ret = regmap_bulk_write(map, MAX98728_REG_BDE_BLOCK1, &amp->bde[1], 25);
	if (ret)
		return ret;
	ret = regmap_bulk_write(map, MAX98728_REG_BDE_BLOCK2, &amp->bde[26], 4);
	if (ret)
		return ret;

	return max98728_clear_irqs(amp, NULL);
}

static int max98728_off(struct max98728 *amp)
{
	int ret, err;

	ret = regmap_write(amp->regmap, MAX98728_REG_GLOBAL_EN, 0x00);
	err = regmap_write(amp->regmap, MAX98728_REG_SPK_EN, 0x00);
	return ret ?: err;
}

static void max98728_power_off(struct max98728 *amp)
{
	max98728_off(amp);
	amp->asleep = true;
	reset_control_assert(amp->reset);
}

static int max98728_power_on(struct max98728 *amp)
{
	int ret;

	ret = reset_control_deassert(amp->reset);
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = max98728_setup(amp);
	if (ret) {
		reset_control_assert(amp->reset);
		return ret;
	}
	amp->asleep = false;
	return 0;
}

static int max98728_mute(struct snd_soc_dai *dai, int mute, int direction)
{
	struct max98728 *amp = snd_soc_component_get_drvdata(dai->component);
	int ret;

	guard(mutex)(&amp->lock);
	if (mute)
		return max98728_off(amp);

	ret = max98728_clear_irqs(amp, NULL);
	if (ret)
		return ret;
	if (amp->irq_off) {
		amp->irq_count = 0;
		amp->irq_window = jiffies;
		amp->irq_off = false;
		enable_irq(amp->irq);
	}
	ret = regmap_write(amp->regmap, MAX98728_REG_SPK_EN, 0x81);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = regmap_write(amp->regmap, MAX98728_REG_GLOBAL_EN, 0x01);
	if (ret)
		max98728_off(amp);
	return ret;
}

static const struct snd_soc_dapm_widget max98728_widgets[] = {
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route max98728_routes[] = {
	{ "SPK", NULL, "Playback" },
};

static const struct snd_soc_dai_ops max98728_dai_ops = {
	.mute_stream = max98728_mute,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver max98728_dai = {
	.name = "max98728",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 8,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &max98728_dai_ops,
};

static const struct snd_soc_component_driver max98728_component = {
	.dapm_widgets = max98728_widgets,
	.num_dapm_widgets = ARRAY_SIZE(max98728_widgets),
	.dapm_routes = max98728_routes,
	.num_dapm_routes = ARRAY_SIZE(max98728_routes),
	.endianness = 1,
};

/*
 * The fault line is one for all the amplifiers: each looks at its own
 * status. An amplifier that keeps raising it is switched off and stops
 * listening until the next stream.
 */
static irqreturn_t max98728_irq(int irq, void *data)
{
	struct max98728 *amp = data;
	unsigned int st[3] = { };

	guard(mutex)(&amp->lock);
	if (amp->asleep || max98728_clear_irqs(amp, st) || !(st[0] | st[1] | st[2]))
		return IRQ_NONE;

	dev_warn_ratelimited(amp->dev, "fault status %02x %02x %02x\n",
			     st[0], st[1], st[2]);
	if (time_after(jiffies, amp->irq_window + HZ)) {
		amp->irq_window = jiffies;
		amp->irq_count = 0;
	}
	if (++amp->irq_count >= MAX98728_IRQ_STORM_LIMIT) {
		dev_err(amp->dev, "fault storm: amplifier off\n");
		max98728_off(amp);
		disable_irq_nosync(irq);
		amp->irq_off = true;
	}
	return IRQ_HANDLED;
}

static const struct regmap_config max98728_regmap = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0x06ff,
};

static int max98728_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct max98728 *amp;
	int ret;

	amp = devm_kzalloc(dev, sizeof(*amp), GFP_KERNEL);
	if (!amp)
		return -ENOMEM;
	amp->dev = dev;
	amp->irq_window = jiffies;
	ret = devm_mutex_init(dev, &amp->lock);
	if (ret)
		return ret;
	i2c_set_clientdata(client, amp);

	ret = device_property_read_u8_array(dev, "apple,speaker-config", amp->sc,
					    sizeof(amp->sc));
	if (!ret)
		ret = device_property_read_u8_array(dev, "apple,bde-config",
						    amp->bde, sizeof(amp->bde));
	if (ret)
		return dev_err_probe(dev, ret, "no speaker or brownout record\n");
	if (!amp->sc[MAX98728_SC_TX_SLOT] || amp->sc[MAX98728_SC_TX_SLOT] > 7)
		return dev_err_probe(dev, -EINVAL, "slot out of range\n");

	amp->regmap = devm_regmap_init_i2c(client, &max98728_regmap);
	if (IS_ERR(amp->regmap))
		return PTR_ERR(amp->regmap);

	/*
	 * One reset line for all the amplifiers on the board, as a shared
	 * reset control (reset-gpios), which counts: in reset is its resting
	 * state, and it is left only while one of them asks.
	 */
	amp->reset = devm_reset_control_get_optional_shared(dev, NULL);
	if (IS_ERR(amp->reset))
		return dev_err_probe(dev, PTR_ERR(amp->reset), "reset line\n");

	ret = max98728_power_on(amp);
	if (ret)
		return dev_err_probe(dev, ret, "no answer\n");

	if (client->irq > 0) {
		amp->irq = client->irq;
		ret = devm_request_threaded_irq(dev, client->irq, NULL, max98728_irq,
						IRQF_ONESHOT | IRQF_SHARED,
						dev_name(dev), amp);
		if (ret)
			return dev_err_probe(dev, ret, "fault interrupt\n");
	}

	pm_runtime_set_autosuspend_delay(dev, MAX98728_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_active(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret) {
		max98728_power_off(amp);
		return ret;
	}

	return devm_snd_soc_register_component(dev, &max98728_component,
					       &max98728_dai, 1);
}

static void max98728_i2c_shutdown(struct i2c_client *client)
{
	struct max98728 *amp = i2c_get_clientdata(client);

	guard(mutex)(&amp->lock);
	if (!amp->asleep)
		max98728_power_off(amp);
}

static int max98728_runtime_suspend(struct device *dev)
{
	struct max98728 *amp = dev_get_drvdata(dev);

	guard(mutex)(&amp->lock);
	max98728_power_off(amp);
	return 0;
}

static int max98728_runtime_resume(struct device *dev)
{
	struct max98728 *amp = dev_get_drvdata(dev);

	guard(mutex)(&amp->lock);
	return max98728_power_on(amp);
}

static DEFINE_RUNTIME_DEV_PM_OPS(max98728_pm_ops, max98728_runtime_suspend,
				 max98728_runtime_resume, NULL);

static const struct of_device_id max98728_of_match[] = {
	{ .compatible = "maxim,max98728" },
	{ }
};
MODULE_DEVICE_TABLE(of, max98728_of_match);

static const struct i2c_device_id max98728_i2c_id[] = {
	{ "max98728" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max98728_i2c_id);

static struct i2c_driver max98728_i2c_driver = {
	.driver = {
		.name = "max98728",
		.of_match_table = max98728_of_match,
		.pm = pm_ptr(&max98728_pm_ops),
	},
	.probe = max98728_i2c_probe,
	.shutdown = max98728_i2c_shutdown,
	.remove = max98728_i2c_shutdown,
	.id_table = max98728_i2c_id,
};
module_i2c_driver(max98728_i2c_driver);

MODULE_DESCRIPTION("Maxim MAX98728 speaker amplifier");
MODULE_LICENSE("GPL");

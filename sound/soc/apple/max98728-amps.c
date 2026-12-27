// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple MAX98728 4-speaker amplifier array driver (iPad Pro 3 / J320)
 *
 * Coordinates four MAX98728 amplifiers across two I2C buses sharing a single
 * hardware reset GPIO and fault IRQ line. The register map, TDM slot routing,
 * filter/boost/brownout configuration, and enable/disable sequences match
 * AppleMAX98728Amp on J320 (iPad8,5).
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <sound/control.h>
#include <sound/pcm.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define MAX98728_NUM_AMPS		4
#define MAX98728_IRQ_STORM_LIMIT	32
#define MAX98728_AUTOSUSPEND_DELAY_MS	2000

/* Interrupt status (read) and clear (write-1-to-clear) registers */
#define MAX98728_REG_IRQ_STATUS0	0x0007
#define MAX98728_REG_IRQ_STATUS1	0x0008
#define MAX98728_REG_IRQ_STATUS2	0x0009
#define MAX98728_REG_IRQ_CLEAR0		0x000d
#define MAX98728_REG_IRQ_CLEAR1		0x000e
#define MAX98728_REG_IRQ_CLEAR2		0x000f

/* Path, TDM, and slot configuration registers */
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

/* Speaker, volume, gain, boost, and IV-sense registers */
#define MAX98728_REG_SPK_CFG0		0x0037
#define MAX98728_REG_SPK_EN		0x0039
#define MAX98728_REG_DIGITAL_VOL	0x003a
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

/* Brownout (BDE) registers */
#define MAX98728_REG_BDE_CTRL		0x0052
#define MAX98728_REG_BDE_BLOCK1_START	0x0055
#define MAX98728_REG_BDE_BLOCK2_START	0x006f
#define MAX98728_BDE_LEN		30

/* Path filter registers */
#define MAX98728_REG_FILTER_CFG0	0x0073
#define MAX98728_REG_FILTER_CFG1	0x0074
#define MAX98728_REG_FILTER_CFG2	0x0075
#define MAX98728_REG_FILTER_CFG3	0x0076
#define MAX98728_REG_FILTER_CFG4	0x0077
#define MAX98728_REG_FILTER_CFG5	0x0079
#define MAX98728_REG_FILTER_CFG6	0x007a
#define MAX98728_REG_FILTER_CFG7	0x007b

/* Global enable and software reset registers */
#define MAX98728_REG_GLOBAL_EN		0x0500
#define MAX98728_REG_SW_RESET		0x0501

/*
 * Digital volume register 0x003a is 0.5 dB attenuation per step:
 * 0x00 = 0.0 dB, 0x7f = -63.5 dB (mute). Expose inverted ALSA scale
 * 0..127 (-63.5 dB..0.0 dB) and start conservatively at -18.0 dB (0x24).
 */
#define MAX98728_VOL_MAX		0x7f
#define MAX98728_VOL_DEFAULT_ATTEN	0x24
#define MAX98728_VOL_DEFAULT		(MAX98728_VOL_MAX - MAX98728_VOL_DEFAULT_ATTEN)

enum max98728_role {
	MAX98728_PRIMARY = 0,
	MAX98728_SECONDARY = 1,
};

struct max98728_amp_cfg {
	u8 rx_mask;	/* sc[0x0e]: playback slot bitmask */
	u8 tx_slot;	/* sc[0x12]: TX slot select */
	u8 sense_mask;	/* sc[0x13]: sense slot mask */
	u8 hiz_mask;	/* sc[0x0b]: TX Hi-Z sibling mask */
	u8 tx_pos;	/* 4 * amp_idx */
	u8 bde[MAX98728_BDE_LEN];
};

static const struct max98728_amp_cfg max98728_j320_cfg[MAX98728_NUM_AMPS] = {
	[0] = { /* CN-L (i2c2@3a, slot 0) */
		.rx_mask = 0x01,
		.tx_slot = 1,
		.sense_mask = 0x03,
		.hiz_mask = 0x0c,
		.tx_pos = 0,
		.bde = {
			0x03, 0x00, 0x27, 0x00, 0x00, 0x1f, 0x00, 0x00,
			0x1c, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03,
			0x00, 0x0c, 0x00, 0x00, 0x00, 0x00,
		},
	},
	[1] = { /* CN-R (i2c2@3c, slot 1) */
		.rx_mask = 0x02,
		.tx_slot = 3,
		.sense_mask = 0x0c,
		.hiz_mask = 0x03,
		.tx_pos = 4,
		.bde = {
			0x03, 0x00, 0x28, 0x00, 0x00, 0x20, 0x00, 0x00,
			0x1c, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03,
			0x00, 0x0c, 0x00, 0x00, 0x00, 0x00,
		},
	},
	[2] = { /* FH-L (i2c1@3a, slot 2) */
		.rx_mask = 0x04,
		.tx_slot = 5,
		.sense_mask = 0x30,
		.hiz_mask = 0xc0,
		.tx_pos = 8,
		.bde = {
			0x03, 0x00, 0x26, 0x00, 0x00, 0x1e, 0x00, 0x00,
			0x1c, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03,
			0x00, 0x0c, 0x00, 0x00, 0x00, 0x00,
		},
	},
	[3] = { /* FH-R (i2c1@3c, slot 3) */
		.rx_mask = 0x08,
		.tx_slot = 7,
		.sense_mask = 0xc0,
		.hiz_mask = 0x30,
		.tx_pos = 12,
		.bde = {
			0x03, 0x00, 0x26, 0x00, 0x00, 0x1e, 0x00, 0x00,
			0x1c, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00,
			0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03,
			0x00, 0x0c, 0x00, 0x00, 0x00, 0x00,
		},
	},
};

struct max98728_bank {
	struct device *dev;
	struct gpio_desc *reset;
	struct regmap *amps[MAX98728_NUM_AMPS];
	struct mutex lock; /* serializes amp register access and mute state */
	unsigned int volume;
	unsigned long enabled_mask;
	bool powered_down;
	int irq;
	bool irq_disabled;
	bool pm_irq_disabled;
	unsigned int irq_storm_count;
	unsigned long irq_window_jiffies;
};

struct max98728_client_data {
	enum max98728_role role;
	struct regmap *regmap;
	struct max98728_bank *bank;
};

static const struct regmap_config max98728_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0x06ff,
};

static struct i2c_driver max98728_i2c_driver;

static int max98728_clear_irqs_amp(struct regmap *amp, unsigned int status[3])
{
	unsigned int val;
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = regmap_read(amp, MAX98728_REG_IRQ_STATUS0 + i, &val);
		if (ret)
			return ret;
		if (status)
			status[i] = val;
		if (val) {
			ret = regmap_write(amp, MAX98728_REG_IRQ_CLEAR0 + i, val);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int max98728_init_amp(struct max98728_bank *bank, unsigned int idx)
{
	const struct max98728_amp_cfg *cfg = &max98728_j320_cfg[idx];
	struct regmap *amp = bank->amps[idx];
	const struct reg_sequence init_regs[] = {
		/* TDM mode / clock (48 kHz, 8x16-bit slots, BCLK clocked) */
		{ MAX98728_REG_TDM_MODE0,	0x64 },
		{ MAX98728_REG_TDM_MODE1,	0x00 },
		{ MAX98728_REG_TDM_CLK,		0x66 },
		{ MAX98728_REG_SR_CFG0,		0x08 },
		{ MAX98728_REG_SR_CFG1,		0x88 },
		/* Per-amp TX/RX slot routing */
		{ MAX98728_REG_TX_SLOT_EN,	BIT(cfg->tx_slot) },
		{ MAX98728_REG_TX_SENSE_MASK0,	cfg->sense_mask },
		{ MAX98728_REG_TX_SENSE_MASK1,	0x00 },
		{ MAX98728_REG_TX_HIZ_MASK0,	cfg->hiz_mask },
		{ MAX98728_REG_TX_HIZ_MASK1,	0xff },
		{ MAX98728_REG_TX_SLOT_POS,	cfg->tx_pos },
		{ MAX98728_REG_RX_CFG0,		0x0f },
		{ MAX98728_REG_RX_SLOT_MASK0,	cfg->rx_mask },
		{ MAX98728_REG_RX_SLOT_MASK1,	0x00 },
		{ MAX98728_REG_RX_SLOT_MASK2,	0x00 },
		{ MAX98728_REG_RX_HIZ_MASK0,	(u8)~cfg->rx_mask },
		{ MAX98728_REG_RX_HIZ_MASK1,	0xff },
		{ MAX98728_REG_RX_CFG1,		0x02 },
		/* Playback-only: keep IV-sense ADCs disabled / SDOUT Hi-Z */
		{ MAX98728_REG_IV_ADC_EN,	0x00 },
		/* Speaker, boost, and path configuration */
		{ MAX98728_REG_PATH_CFG0,	0x03 },
		{ MAX98728_REG_SPK_CFG0,	0x33 },
		{ MAX98728_REG_BOOST_CFG0,	0xf7 },
		{ MAX98728_REG_BOOST_CFG3,	0x40 },
		{ MAX98728_REG_BOOST_CFG4,	0x05 },
		{ MAX98728_REG_BOOST_CFG5,	0x00 },
		{ MAX98728_REG_BOOST_CFG6,	0x17 },
		{ MAX98728_REG_BOOST_CFG7,	0x09 },
		{ MAX98728_REG_BOOST_CFG8,	0x0b },
		/* Path filter configuration (path-config[1..8]) */
		{ MAX98728_REG_FILTER_CFG0,	0x1c },
		{ MAX98728_REG_FILTER_CFG1,	0xa0 },
		{ MAX98728_REG_FILTER_CFG2,	0x07 },
		{ MAX98728_REG_FILTER_CFG3,	0x07 },
		{ MAX98728_REG_FILTER_CFG4,	0x01 },
		{ MAX98728_REG_FILTER_CFG5,	0x08 },
		{ MAX98728_REG_FILTER_CFG6,	0x03 },
		{ MAX98728_REG_FILTER_CFG7,	0x08 },
		/* Keep output and global enable off until stream unmute */
		{ MAX98728_REG_SPK_EN,		0x00 },
		{ MAX98728_REG_GLOBAL_EN,	0x00 },
		{ MAX98728_REG_DIGITAL_VOL,	MAX98728_VOL_MAX - bank->volume },
	};
	unsigned int i;
	int ret;

	ret = regmap_write(amp, MAX98728_REG_SW_RESET, 0x01);
	if (ret)
		return ret;
	usleep_range(1000, 2000);

	ret = regmap_multi_reg_write(amp, init_regs, ARRAY_SIZE(init_regs));
	if (ret)
		return ret;

	ret = regmap_update_bits(amp, MAX98728_REG_TX_SLOT_SEL, 0xcf, cfg->tx_slot);
	if (ret)
		return ret;
	ret = regmap_update_bits(amp, MAX98728_REG_BOOST_CFG1, 0x1f, 0x1c);
	if (ret)
		return ret;
	ret = regmap_update_bits(amp, MAX98728_REG_BOOST_CFG2, 0x21, 0x21);
	if (ret)
		return ret;
	ret = regmap_update_bits(amp, MAX98728_REG_SPK_GAIN, 0x07, 0x01);
	if (ret)
		return ret;

	/* Brownout (BDE) protection tables from J320 ADT */
	ret = regmap_write(amp, MAX98728_REG_BDE_CTRL, cfg->bde[0]);
	if (ret)
		return ret;
	for (i = 0; i < 25; i++) {
		ret = regmap_write(amp, MAX98728_REG_BDE_BLOCK1_START + i, cfg->bde[1 + i]);
		if (ret)
			return ret;
	}
	for (i = 0; i < 4; i++) {
		ret = regmap_write(amp, MAX98728_REG_BDE_BLOCK2_START + i, cfg->bde[26 + i]);
		if (ret)
			return ret;
	}

	return max98728_clear_irqs_amp(amp, NULL);
}

static int max98728_mute_all_locked(struct max98728_bank *bank)
{
	unsigned int i;
	int ret = 0, err;

	for (i = 0; i < MAX98728_NUM_AMPS; i++) {
		err = regmap_write(bank->amps[i], MAX98728_REG_GLOBAL_EN, 0x00);
		if (err && !ret)
			ret = err;
		err = regmap_write(bank->amps[i], MAX98728_REG_SPK_EN, 0x00);
		if (err && !ret)
			ret = err;
		usleep_range(1000, 1500);
		__clear_bit(i, &bank->enabled_mask);
	}
	return ret;
}

static int max98728_mute_stream(struct snd_soc_dai *dai, int mute, int direction)
{
	struct max98728_client_data *cdata = dev_get_drvdata(dai->dev);
	struct max98728_bank *bank = cdata->bank;
	unsigned int i;
	int ret;

	if (direction != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	guard(mutex)(&bank->lock);
	if (bank->powered_down)
		return mute ? 0 : -ENODEV;

	if (mute)
		return max98728_mute_all_locked(bank);

	for (i = 0; i < MAX98728_NUM_AMPS; i++) {
		ret = max98728_clear_irqs_amp(bank->amps[i], NULL);
		if (ret)
			return ret;
	}

	if (bank->irq_disabled && bank->irq > 0) {
		bank->irq_storm_count = 0;
		bank->irq_window_jiffies = jiffies;
		bank->irq_disabled = false;
		enable_irq(bank->irq);
	}

	for (i = 0; i < MAX98728_NUM_AMPS; i++) {
		ret = regmap_write(bank->amps[i], MAX98728_REG_SPK_EN, 0x81);
		if (ret)
			goto err_mute;
		usleep_range(1000, 1500);
		ret = regmap_write(bank->amps[i], MAX98728_REG_GLOBAL_EN, 0x01);
		if (ret)
			goto err_mute;
		__set_bit(i, &bank->enabled_mask);
	}
	return 0;

err_mute:
	dev_err(bank->dev, "amp %u: unmute failed: %d\n", i, ret);
	max98728_mute_all_locked(bank);
	return ret;
}

static const DECLARE_TLV_DB_SCALE(max98728_vol_tlv, -6350, 50, 1);

static int max98728_vol_info(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = MAX98728_VOL_MAX;
	return 0;
}

static int max98728_vol_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct max98728_client_data *cdata = snd_soc_component_get_drvdata(comp);
	struct max98728_bank *bank = cdata->bank;

	guard(mutex)(&bank->lock);
	ucontrol->value.integer.value[0] = bank->volume;
	return 0;
}

static int max98728_vol_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct max98728_client_data *cdata = snd_soc_component_get_drvdata(comp);
	struct max98728_bank *bank = cdata->bank;
	long val = ucontrol->value.integer.value[0];
	unsigned int i, atten;
	int ret;

	if (val < 0 || val > MAX98728_VOL_MAX)
		return -EINVAL;

	guard(mutex)(&bank->lock);
	if (bank->volume == (unsigned int)val)
		return 0;
	if (bank->powered_down) {
		bank->volume = (unsigned int)val;
		return 1;
	}

	atten = MAX98728_VOL_MAX - (unsigned int)val;
	for (i = 0; i < MAX98728_NUM_AMPS; i++) {
		ret = regmap_write(bank->amps[i], MAX98728_REG_DIGITAL_VOL, atten);
		if (ret)
			return ret;
	}
	bank->volume = (unsigned int)val;
	return 1;
}

static const struct snd_kcontrol_new max98728_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Master Playback Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_TLV_READ |
			  SNDRV_CTL_ELEM_ACCESS_READWRITE,
		.tlv.p = max98728_vol_tlv,
		.info = max98728_vol_info,
		.get = max98728_vol_get,
		.put = max98728_vol_put,
	},
};

static const struct snd_soc_dai_ops max98728_dai_ops = {
	.mute_stream = max98728_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver max98728_dai = {
	.name = "max98728-hifi",
	.playback = {
		.stream_name = "Speakers",
		.channels_min = 1,
		.channels_max = 4,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &max98728_dai_ops,
};

static const struct snd_soc_component_driver max98728_component = {
	.name = "apple-max98728",
	.controls = max98728_controls,
	.num_controls = ARRAY_SIZE(max98728_controls),
};

static irqreturn_t max98728_irq_thread(int irq, void *data)
{
	struct max98728_bank *bank = data;
	bool handled = false;
	unsigned int i;

	guard(mutex)(&bank->lock);
	if (bank->powered_down || bank->irq_disabled)
		return IRQ_NONE;

	if (time_after(jiffies, bank->irq_window_jiffies + HZ)) {
		bank->irq_window_jiffies = jiffies;
		bank->irq_storm_count = 0;
	}

	if (++bank->irq_storm_count >= MAX98728_IRQ_STORM_LIMIT) {
		dev_err(bank->dev,
			"fault IRQ storm (%u/s), muting amps and masking IRQ\n",
			bank->irq_storm_count);
		max98728_mute_all_locked(bank);
		disable_irq_nosync(irq);
		bank->irq_disabled = true;
		return IRQ_HANDLED;
	}

	for (i = 0; i < MAX98728_NUM_AMPS; i++) {
		unsigned int st[3] = { };
		int ret;

		ret = max98728_clear_irqs_amp(bank->amps[i], st);
		if (ret) {
			dev_err_ratelimited(bank->dev, "amp %u: IRQ read/clear failed: %d\n",
					    i, ret);
			continue;
		}
		if (st[0] || st[1] || st[2]) {
			handled = true;
			dev_warn_ratelimited(bank->dev,
					     "amp %u: fault IRQ status=%02x %02x %02x\n",
					     i, st[0], st[1], st[2]);
		}
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static void max98728_power_down(struct max98728_bank *bank)
{
	guard(mutex)(&bank->lock);
	if (bank->powered_down)
		return;
	max98728_mute_all_locked(bank);
	gpiod_set_value_cansleep(bank->reset, 1);
	bank->powered_down = true;
}

static void max98728_power_down_action(void *data)
{
	max98728_power_down(data);
}

static void max98728_put_i2c_dev(void *data)
{
	struct i2c_client *client = data;

	put_device(&client->dev);
}

static int max98728_probe_primary(struct i2c_client *client,
				  struct max98728_client_data *cdata)
{
	struct device *dev = &client->dev;
	struct max98728_bank *bank;
	int count, ret;
	unsigned int i;

	count = of_count_phandle_with_args(dev->of_node, "apple,secondary-amps", NULL);
	if (count != MAX98728_NUM_AMPS - 1)
		return dev_err_probe(dev, -EINVAL, "expected %u secondary amps, got %d\n",
				     MAX98728_NUM_AMPS - 1, count);

	bank = devm_kzalloc(dev, sizeof(*bank), GFP_KERNEL);
	if (!bank)
		return -ENOMEM;

	bank->dev = dev;
	bank->volume = MAX98728_VOL_DEFAULT;
	bank->amps[0] = cdata->regmap;
	mutex_init(&bank->lock);

	for (i = 0; i < MAX98728_NUM_AMPS - 1; i++) {
		struct device_node *np;
		struct i2c_client *sec;
		struct max98728_client_data *sec_data;

		np = of_parse_phandle(dev->of_node, "apple,secondary-amps", i);
		if (!np)
			return -EINVAL;
		sec = of_find_i2c_device_by_node(np);
		of_node_put(np);
		if (!sec)
			return -EPROBE_DEFER;

		ret = devm_add_action_or_reset(dev, max98728_put_i2c_dev, sec);
		if (ret)
			return ret;

		if (!device_is_bound(&sec->dev) ||
		    sec->dev.driver != &max98728_i2c_driver.driver)
			return -EPROBE_DEFER;

		sec_data = i2c_get_clientdata(sec);
		if (!sec_data || sec_data->role != MAX98728_SECONDARY || !sec_data->regmap)
			return -EPROBE_DEFER;

		if (!device_link_add(dev, &sec->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
			return -EINVAL;

		bank->amps[i + 1] = sec_data->regmap;
	}

	bank->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(bank->reset))
		return dev_err_probe(dev, PTR_ERR(bank->reset),
				     "failed to get shared reset GPIO\n");

	/* Shared hardware reset pulse across all four amplifiers */
	gpiod_set_value_cansleep(bank->reset, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(bank->reset, 0);
	usleep_range(5000, 6000);

	for (i = 0; i < MAX98728_NUM_AMPS; i++) {
		ret = max98728_init_amp(bank, i);
		if (ret) {
			gpiod_set_value_cansleep(bank->reset, 1);
			return dev_err_probe(dev, ret, "amp %u init failed\n", i);
		}
	}

	cdata->bank = bank;

	ret = devm_add_action_or_reset(dev, max98728_power_down_action, bank);
	if (ret)
		return ret;

	if (client->irq > 0) {
		bank->irq = client->irq;
		bank->irq_window_jiffies = jiffies;
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						max98728_irq_thread,
						IRQF_ONESHOT,
						dev_name(dev), bank);
		if (ret) {
			bank->irq = 0;
			return dev_err_probe(dev, ret,
					     "failed to request shared fault IRQ\n");
		}
	}

	pm_runtime_set_active(dev);
	pm_runtime_set_autosuspend_delay(dev, MAX98728_AUTOSUSPEND_DELAY_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = devm_snd_soc_register_component(dev, &max98728_component,
					      &max98728_dai, 1);
	if (ret) {
		pm_runtime_disable(dev);
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_put_noidle(dev);
		pm_runtime_set_suspended(dev);
		return ret;
	}

	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return 0;
}

static int max98728_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct max98728_client_data *cdata;
	enum max98728_role role;

	role = (enum max98728_role)(uintptr_t)i2c_get_match_data(client);

	cdata = devm_kzalloc(dev, sizeof(*cdata), GFP_KERNEL);
	if (!cdata)
		return -ENOMEM;

	cdata->role = role;
	cdata->regmap = devm_regmap_init_i2c(client, &max98728_regmap_config);
	if (IS_ERR(cdata->regmap))
		return dev_err_probe(dev, PTR_ERR(cdata->regmap),
				     "failed to allocate regmap\n");

	i2c_set_clientdata(client, cdata);

	if (role == MAX98728_SECONDARY)
		return 0;

	return max98728_probe_primary(client, cdata);
}

static void max98728_remove(struct i2c_client *client)
{
	struct max98728_client_data *cdata = i2c_get_clientdata(client);

	if (!cdata || cdata->role != MAX98728_PRIMARY || !cdata->bank)
		return;

	pm_runtime_disable(&client->dev);
	pm_runtime_dont_use_autosuspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static void max98728_shutdown(struct i2c_client *client)
{
	struct max98728_client_data *cdata = i2c_get_clientdata(client);

	if (cdata && cdata->role == MAX98728_PRIMARY && cdata->bank) {
		pm_runtime_disable(&client->dev);
		pm_runtime_dont_use_autosuspend(&client->dev);
		if (client->irq > 0 && !cdata->bank->pm_irq_disabled) {
			disable_irq(client->irq);
			cdata->bank->pm_irq_disabled = true;
		}
		max98728_power_down(cdata->bank);
		pm_runtime_set_suspended(&client->dev);
	}
}

static int max98728_runtime_suspend(struct device *dev)
{
	struct max98728_client_data *cdata = dev_get_drvdata(dev);
	struct max98728_bank *bank;

	if (!cdata || cdata->role != MAX98728_PRIMARY || !cdata->bank)
		return 0;

	bank = cdata->bank;
	if (bank->irq > 0 && !bank->pm_irq_disabled) {
		disable_irq(bank->irq);
		bank->pm_irq_disabled = true;
	}
	max98728_power_down(bank);
	return 0;
}

static int max98728_runtime_resume(struct device *dev)
{
	struct max98728_client_data *cdata = dev_get_drvdata(dev);
	struct max98728_bank *bank;
	unsigned int i;
	int ret = 0;

	if (!cdata || cdata->role != MAX98728_PRIMARY || !cdata->bank)
		return 0;

	bank = cdata->bank;

	scoped_guard(mutex, &bank->lock) {
		if (bank->powered_down) {
			gpiod_set_value_cansleep(bank->reset, 1);
			usleep_range(2000, 3000);
			gpiod_set_value_cansleep(bank->reset, 0);
			usleep_range(5000, 6000);

			for (i = 0; i < MAX98728_NUM_AMPS; i++) {
				ret = max98728_init_amp(bank, i);
				if (ret) {
					dev_err(dev, "amp %u resume init failed: %d\n",
						i, ret);
					gpiod_set_value_cansleep(bank->reset, 1);
					return ret;
				}
			}
			bank->powered_down = false;
		}
	}

	if (bank->irq > 0 && bank->pm_irq_disabled) {
		bank->pm_irq_disabled = false;
		enable_irq(bank->irq);
	}

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(max98728_pm_ops,
				 max98728_runtime_suspend,
				 max98728_runtime_resume, NULL);

static const struct of_device_id max98728_of_match[] = {
	{ .compatible = "maxim,max98728", .data = (const void *)(uintptr_t)MAX98728_PRIMARY },
	{ .compatible = "maxim,max98728-secondary", .data = (const void *)(uintptr_t)MAX98728_SECONDARY },
	{ }
};
MODULE_DEVICE_TABLE(of, max98728_of_match);

static const struct i2c_device_id max98728_i2c_id[] = {
	{ "max98728", MAX98728_PRIMARY },
	{ "max98728-secondary", MAX98728_SECONDARY },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max98728_i2c_id);

static struct i2c_driver max98728_i2c_driver = {
	.driver = {
		.name = "apple-max98728",
		.of_match_table = max98728_of_match,
		.pm = pm_ptr(&max98728_pm_ops),
	},
	.probe = max98728_probe,
	.remove = max98728_remove,
	.shutdown = max98728_shutdown,
	.id_table = max98728_i2c_id,
};
module_i2c_driver(max98728_i2c_driver);

MODULE_DESCRIPTION("Apple MAX98728 4-speaker amplifier array");
MODULE_LICENSE("GPL");

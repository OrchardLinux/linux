// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Cirrus Logic CS42L81 codec driver
 *
 * Copyright (C) 2026 Berkay Kösebay
 *
 * The CS42L81 is an Apple-specific Cirrus Logic codec with integrated
 * speaker drivers, used in the A9 iPad 5. There is no public datasheet; the
 * register sequences below were reconstructed from iOS 16.7.10's
 * AppleCS42L81Audio driver, and the register names are descriptive.
 *
 * Control port: SPI, 16-bit register address (page << 8 | reg), 8-bit
 * data, framed as   write: 6C page reg 00 val
 *                   read:  6D page reg 00 xx  (value in the 5th byte)
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/input-event-codes.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <sound/control.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define CS42L81_SPI_WRITE	0x6c
#define CS42L81_SPI_READ	0x6d
#define CS42L81_SPI_LEN		5

#define CS42L81_DEVID_AB	0x0001	/* reads 0x42 */
#define CS42L81_DEVID_CD	0x0002	/* reads 0xa8 */
#define CS42L81_DEVID_E		0x0003	/* reads 0x1x */
#define CS42L81_REVID		0x0005
#define CS42L81_PWR_CTL1	0x0006
#define CS42L81_PWR_CTL1_PDN		BIT(0)
#define CS42L81_PWR_CTL1_BIT2		BIT(2)
#define CS42L81_PWR_CTL1_FREEZE		BIT(6)	/* set after PDN_DONE */
#define CS42L81_PWR_CTL1_REVA0		BIT(7)
#define CS42L81_PWR_CTL2	0x0007
/*
 * Headset Type Detect (HTD) and internal ground/mic switch matrix,
 * 0x0008-0x000c (iOS AppleCS42L81Mikey HTD base 0x0008).
 */
#define CS42L81_HTD_CTL0	0x0008
#define CS42L81_HTD_CTL1	0x0009
#define CS42L81_HTD_CTL2	0x000a
#define CS42L81_HTD_STAT	0x000b
#define CS42L81_HTD_CTL4	0x000c
/*
 * Bits 1/3/5 power the bias of the analog mics mic1/mic3/mic4. iOS sets
 * them only for mics with a "<mic>-bias" or "<mic>-intmic" ADT property,
 * so on J71t (DMICs only) it never touches them. External MIC2 bias is
 * controlled by the HSDET/Mikey block (0x0070-0x0076) instead.
 */
#define CS42L81_ADC_PWR		0x000d
/* iOS updateRouting: 7 cleared for output, 6 for input, 5 for either */
#define CS42L81_PATH_PWR	0x000e
#define CS42L81_PATH_PWR_DAC_PDN	BIT(7)
#define CS42L81_PATH_PWR_ADC_PDN	BIT(6)
#define CS42L81_PATH_PWR_COMMON_PDN	BIT(5)
#define CS42L81_CLK_CTL		0x000f	/* [3:0] rate code, [7:6] see below */
/*
 * iOS enableAudio writes CLK_CTL[7:6,3:0] = 0x80 when the codec provides
 * BCLK/LRCK from MCLK (the IIS link's isMaster() is false, as on J71t) and
 * 0x0c when the SoC is the clock provider (AppleCS42L81Audio flag +0x1ec
 * bit 0 = !AppleARMIISDevice::isMaster()). Only the former is supported.
 */
#define CS42L81_CLK_CTL_PROVIDER	0x80
#define CS42L81_ASP_PWR		0x0011
#define CS42L81_ASP_PWR_RX_PDN		BIT(7)
#define CS42L81_ASP_PWR_TX_PDN		BIT(6)
#define CS42L81_ASP_CLK		0x0012	/* bit 7 ASP clock provider, [3:0] rate */
#define CS42L81_ASP_CLK_PROVIDER	BIT(7)
/* ASP TX slot n: byte offset in the frame, bit 7 = slot unused (no width) */
#define CS42L81_ASP_TX_SLOT(n)	(0x0014 + (n))	/* n = 0..9 */
#define CS42L81_ASP_TX_SLOT_EMPTY	BIT(7)
/* ASP TX byte-lane enable mask, frame byte 0 = bit 0 of 0x0021 */
#define CS42L81_ASP_TX_EN(n)	(0x001e + (n))	/* n = 0..3, MSB first */
#define CS42L81_ASP_RX_SLOT(n)	(0x0022 + (n))	/* n = 0..9 */
#define CS42L81_ASP_SLOTS	10
#define CS42L81_INT_STATUS1	0x002e
#define CS42L81_INT_STATUS2	0x002f
#define CS42L81_INT_STATUS2_HTD_DONE	BIT(6)
#define CS42L81_INT_STATUS2_PDN_DONE	BIT(7)
#define CS42L81_INT_STATUS3	0x0033
/*
 * Headphone detect block, 0x0070-0x007c (iOS AppleCSHTDCodecMikey, which
 * AppleCS42L81Mikey points at register 0x0070). 0x007b and 0x007c latch its
 * events and drive the interrupt line; 0x0079 and 0x007a mask them.
 */
#define CS42L81_HSDET_CTL0	0x0070
#define CS42L81_HSDET_CTL1	0x0071
#define CS42L81_HSDET_CTL3	0x0073
#define CS42L81_HSDET_CTL4	0x0074
#define CS42L81_HSDET_CTL5	0x0075
/* Mikey block MicOpen/idle bias for cirrus,mic2-extmic boards without HTD */
#define CS42L81_HSDET_MODE_MIC	0x1e
#define CS42L81_HSDET_MODE_IDLE_VAL 0x03
#define CS42L81_HSDET_REF_MIC	0x3c
#define CS42L81_HSDET_REF_IDLE	0x36
#define CS42L81_HSDET_CTL6	0x0076
#define CS42L81_HSDET_STATUS	0x0077
#define CS42L81_HSDET_STATUS_PLUG	BIT(7)
#define CS42L81_HSDET_CLASS	0x0078
#define CS42L81_HSDET_CLASS_3POLE	BIT(0)
#define CS42L81_HSDET_CLASS_MIC		BIT(1)
#define CS42L81_JACK_DEBOUNCE_MS	200
#define CS42L81_JACK_RECHECK_MS		1000	/* second look for a headset mic */
#define CS42L81_JACK_SETTLE_MS		3000	/* after a core power-up */
#define CS42L81_BTN_UNPLUG_MS		200	/* a press this soon after _PULL is not one */
#define CS42L81_HSDET_MASK4	0x0079	/* bits 7:5 mask INT_STATUS4 7:5 */
#define CS42L81_HSDET_MASK5	0x007a
#define CS42L81_INT_STATUS4	0x007b
#define CS42L81_INT_STATUS4_PLUG	GENMASK(6, 5)
#define CS42L81_INT_STATUS4_PULL	BIT(7)	/* the plug starts to come out */
#define CS42L81_INT_STATUS5	0x007c
#define CS42L81_INT_STATUS5_S0_PRESS	BIT(0)
#define CS42L81_INT_STATUS5_S0_RELEASE	BIT(1)
#define CS42L81_INT_STATUS5_S0_MASK	(CS42L81_INT_STATUS5_S0_PRESS | \
					 CS42L81_INT_STATUS5_S0_RELEASE)
#define CS42L81_INT_STATUS5_CLASS_DONE	GENMASK(4, 3)
#define CS42L81_INT_STATUS6	0x0106
/* Playback mixer bus n source: 0x19 + slot selects ASP RX slot. */
#define CS42L81_MIX_SRC(n)	(0x010b + (n))
#define CS42L81_MIX_SRC_ASP(n)	(0x19 + (n))
/* ASP TX slot n source: 0x18 = ADC A, 0x1c = ADC B (0x20/0x24 = DMIC2A/B) */
#define CS42L81_ASP_TX_SRC(n)	(0x0115 + (n))	/* n = 0..9 */
/* ADC channel n source, same codes as ASP_TX_SRC */
#define CS42L81_ADC_SRC(n)	(0x011f + (n))	/* n = 0..1 */
#define CS42L81_SRC_RATE_A	0x0123
#define CS42L81_ASP_TX_PAIR_RATE(p)	(0x0124 + (p))	/* slot pair p = 0..4 */
#define CS42L81_ASP_PAIR_RATE(p)	(0x0129 + (p))	/* channel pair p = 0..4 */
#define CS42L81_ASP_TX_RATE	0x012e
#define CS42L81_ASP_RX_RATE	0x012f
#define CS42L81_ASP_CTL		0x0131
#define CS42L81_OUT_CTL		0x0201
/*
 * ADC input select. iOS starts at 0x04 and, per DMIC route, clears bit 2
 * and toggles 0x40 (dmic1a) / 0x80 (dmic1b); 0xc4 is its no-input value.
 */
#define CS42L81_ADC_ROUTE	0x0203
#define CS42L81_ADC_ROUTE_ANALOG	0x04	/* bit 2 set for analog ADC (MIC2) */
#define CS42L81_ADC_ROUTE_NONE		0xc4
#define CS42L81_ADC_ROUTE_DMIC1		0xc0
#define CS42L81_ADC_ROUTE_DMIC1A	0x40	/* DMIC1A only */
#define CS42L81_ADC_CTL_A	0x0204	/* [1:0] boost, [5:4] OMTP invert */
#define CS42L81_ADC_CTL_A_OMTP		(BIT(5) | BIT(4))
#define CS42L81_ADC_RATE_A	0x0205	/* [3:0] rate, [7:4] analog inputs */
#define CS42L81_ADC_RATE_A_MIC2		0x50	/* [5:4]=01 ADC A, [7:6]=01 ADC B */
#define CS42L81_ADC_PGA_A	0x0206	/* analog PGA, 0 for DMICs */
#define CS42L81_ADC_PGA_B	0x0207
#define CS42L81_ADC_VOL_A	0x0208	/* signed, 1 dB (inferred), 0x80 mute */
#define CS42L81_ADC_CTL_B	0x020f
/* iOS clears it only while a DMIC2 microphone is routed (DMIC2 power-down?) */
#define CS42L81_ADC_CTL_B_DMIC2_PDN	BIT(2)
#define CS42L81_ADC_CTL_C	0x0210	/* [1:0] ADC B boost (inferred) */
#define CS42L81_ADC_RATE_B	0x0211
#define CS42L81_ADC_VOL_B	0x0212
#define CS42L81_ADC_BOOST		GENMASK(1, 0)
#define CS42L81_ADC_VOL_MUTE		0x80
/* DMIC1 (1A + 1B) control: bit 7 = iOS control 0x188, [6:4] by rate */
#define CS42L81_DMIC1_CTL	0x0215
#define CS42L81_DMIC1_CTL_EN		BIT(7)
/* DMIC2 (2A + 2B) control: iOS writes it as 0x0215 when a DMIC2 is in use */
#define CS42L81_DMIC2_CTL	0x0216
#define CS42L81_HPCP_CTL	0x0219
#define CS42L81_DRV_PDN		0x0220	/* bit 6 HTD gate, bit 5 HP, bit 3 line */
#define CS42L81_DRV_PDN_HTD_GATE	BIT(6)
#define CS42L81_DRV_PDN_HP		BIT(5)
#define CS42L81_DRV_PDN_LINE		BIT(3)
#define CS42L81_DRV_CTL1	0x0221
#define CS42L81_DAC_RATE	0x0222
#define CS42L81_DRV_CTL2	0x0223
#define CS42L81_DRV_CTL3	0x0224
#define CS42L81_SPK_VOL_A	0x0225
#define CS42L81_SPK_VOL_B	0x0226
#define CS42L81_HP_VOL_A	0x0227
#define CS42L81_HP_VOL_B	0x0228
#define CS42L81_LINE_VOL_A	0x0229
#define CS42L81_LINE_VOL_B	0x022a
#define CS42L81_SPK_PDN		0x022e	/* bit 4 speaker B, bit 3 speaker A */
#define CS42L81_SPK_PDN_A		BIT(3)
#define CS42L81_SPK_PDN_B		BIT(4)
#define CS42L81_SPK_PDN_ALL		(CS42L81_SPK_PDN_A | CS42L81_SPK_PDN_B)
#define CS42L81_SPK_RATE	0x022f
#define CS42L81_DRV_CTL4	0x0230
#define CS42L81_SPK_MODE	0x0231
#define CS42L81_SPK_MODE_MASK		GENMASK(5, 4)	/* 0: stereo, 0x10: mono */
#define CS42L81_MAIN_VOL	0x0232
#define CS42L81_INT_STATUS7	0x0528
#define CS42L81_UNLOCK		0x9901
#define CS42L81_UNLOCK_KEY		0xa5
#define CS42L81_HTD_GATE	0x9906	/* 0x80 during HTD sense, 0x00 normal */
#define CS42L81_TRIM1		0xc81f
#define CS42L81_TRIM2		0xc85f
#define CS42L81_TRIM3		0xc96f

/*
 * Speaker volume: the CS35L33 encoding (0.5 dB steps, 0x00 = 0 dB), written
 * as control value + 0x34, so control 0 = -102 dB and 204 = 0 dB. 0x19
 * mutes.
 */
#define CS42L81_VOL_MUTE	0x19
#define CS42L81_VOL_OFFSET	0x34
#define CS42L81_SPK_VOL_0DB	204
#define CS42L81_SPK_VOL_MAX	228	/* +12 dB */
#define CS42L81_SPK_VOL_DEFAULT	(CS42L81_SPK_VOL_0DB - 48)	/* -24 dB */
#define CS42L81_HP_MUTE		0x40

/* Headphone control: 0.5 dB steps, 0 = -50 dB, 100 = 0 dB, 124 = +12 dB */
#define CS42L81_HP_VOL_0DB	100
#define CS42L81_HP_VOL_MAX	124
#define CS42L81_HP_VOL_DEFAULT	40	/* -30 dB */
/* iOS keeps the HP charge pump off at or below -9 dB and while settling */
#define CS42L81_HP_CP_MIN_DB	(-9)

/* Capture control: 1 dB steps (inferred), 0 = -96 dB, 96 = 0 dB, +32 dB max */
#define CS42L81_ADC_VOL_0DB	96
#define CS42L81_ADC_VOL_MAX	128

/* Headset mic analog preamp+PGA: 1 dB steps, 0 = -12 dB, 12 = 0 dB, 71 = +59 dB */
#define CS42L81_MIC2_VOL_0DB		12
#define CS42L81_MIC2_VOL_MAX		71
#define CS42L81_MIC2_VOL_DEFAULT	32	/* +20 dB */

/* External/internal switch matrix modes (iOS AppleCSHTDCodecMikey::setSwitchConfig) */
#define CS42L81_SW_OFF			0
#define CS42L81_SW_CTIA			1
#define CS42L81_SW_OMTP			2
#define CS42L81_SW_3POLE		3
#define CS42L81_SW_BIT8			BIT(8)
#define CS42L81_SW_FORCE_INTERNAL	BIT(9)

/* Mikey / HSDET operating modes (iOS AppleCSCodecMikey::setMode) */
#define CS42L81_HSDET_MODE_OFF		0
#define CS42L81_HSDET_MODE_NO_BIAS	1
#define CS42L81_HSDET_MODE_MIC_BIAS	2
#define CS42L81_HSDET_MODE_IDLE		3
#define CS42L81_HSDET_MODE_HTD		4
#define CS42L81_HSDET_MODE_SINGLE_BTN	7
#define CS42L81_HSDET_MODE_CLASSIFY	10

/* Capture source selector */
#define CS42L81_MIC_AUTO		0
#define CS42L81_MIC_INTERNAL		1
#define CS42L81_MIC_HEADSET		2

#define CS42L81_PDN_POLL_US	10000
#define CS42L81_PDN_TIMEOUT_US	1000000	/* iOS: 100 x 10 ms */

/* ASP TX slot 0/1 and ADC channel 0/1 sources: ADC A (DMIC1A), ADC B (DMIC1B) */
static const u8 cs42l81_adc_src[2] = { 0x18, 0x1c };
#define CS42L81_SRC_DMIC2A	0x20
#define CS42L81_SRC_DMIC2B	0x24

struct cs42l81 {
	struct device *dev;
	struct spi_device *spi;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *mute_gpio;
	struct gpio_desc *ext_sw1;
	struct gpio_desc *ext_sw2;
	bool hs_switch_workaround;
	bool has_htd;
	bool has_extmic;		/* analog MIC2 headset mic (cirrus,mic2-extmic) */
	bool mic_bias_on;
	bool ext_sw1_state;
	bool ext_sw2_state;
	u8 *xfer_buf;		/* 2 x 5 bytes, DMA-safe */
	u8 dmic2_src;		/* channel 1's DMIC2A/2B source, 0: DMIC1B */

	struct mutex lock;	/* protects regmap sequences and codec state */

	unsigned int rate_code;
	unsigned int slot_bytes;
	bool core_on;

	/* speakers */
	unsigned int spk_vol;	/* control value, 0..spk_vol_max */
	unsigned int spk_vol_max;
	bool spk_switch;
	bool spk_on;

	/* headphones */
	unsigned int hp_vol;	/* control value, 0..CS42L81_HP_VOL_MAX */
	unsigned int hp_switch;
	bool hp_on;
	bool hp_settled;	/* 60 ms after the HP driver came up */
	bool hp_cp_on;		/* charge pump */

	/* capture */
	unsigned int adc_vol;	/* control value, 0..CS42L81_ADC_VOL_MAX */
	unsigned int mic2_vol;	/* control value, 0..CS42L81_MIC2_VOL_MAX */
	unsigned int adc_switch;
	unsigned int mic_src;	/* CS42L81_MIC_* */
	bool adc_on;
	bool cap_headset;

	/* headphone jack */
	struct snd_soc_component *component;
	struct snd_soc_jack *jack;
	struct mutex jack_lock;	/* protects jack pointer and reporting */
	struct delayed_work jack_work;
	bool has_jack;
	int jack_state;		/* -1: unknown, 0: unplugged, 1: plugged */
	int jack_type;
	bool jack_omtp;
	bool jack_rechecked;
	bool btn_reported;
	unsigned long btn_ignore;	/* no button presses before this (jiffies) */
	bool btn_ignoring;
	unsigned int switch_mode;
	bool mode_force_internal;
	unsigned int hsdet_mode;
};

static int cs42l81_bus_write(void *context, unsigned int reg, unsigned int val)
{
	struct cs42l81 *cs = context;
	u8 *tx = cs->xfer_buf;

	tx[0] = CS42L81_SPI_WRITE;
	tx[1] = reg >> 8;
	tx[2] = reg & 0x7f;
	tx[3] = 0;
	tx[4] = val;

	return spi_write(cs->spi, tx, CS42L81_SPI_LEN);
}

static int cs42l81_bus_read(void *context, unsigned int reg, unsigned int *val)
{
	struct cs42l81 *cs = context;
	u8 *tx = cs->xfer_buf, *rx = cs->xfer_buf + CS42L81_SPI_LEN;
	struct spi_transfer t = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = CS42L81_SPI_LEN,
	};
	int ret;

	tx[0] = CS42L81_SPI_READ;
	tx[1] = reg >> 8;
	tx[2] = reg & 0x7f;
	tx[3] = 0;
	tx[4] = 0;
	memset(rx, 0, CS42L81_SPI_LEN);

	ret = spi_sync_transfer(cs->spi, &t, 1);
	if (ret)
		return ret;

	*val = rx[4];
	return 0;
}

/*
 * A full-duplex transfer with the value in the 5th byte, as iOS's
 * AppleCSSPIv2Audio does it, so a custom bus rather than regmap-spi.
 */
static const struct regmap_bus cs42l81_bus = {
	.reg_write = cs42l81_bus_write,
	.reg_read = cs42l81_bus_read,
};

static bool cs42l81_valid_reg(struct device *dev, unsigned int reg)
{
	/* The register byte is 7 bits wide on the wire. */
	return !(reg & 0x80);
}

static const struct regmap_config cs42l81_regmap = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
	.readable_reg = cs42l81_valid_reg,
	.writeable_reg = cs42l81_valid_reg,
	.cache_type = REGCACHE_NONE,
};

static int cs42l81_rate_code(unsigned int rate)
{
	/* iOS setSampleRate code table */
	switch (rate) {
	case 8000:
		return 0x1;
	case 11025:
		return 0x2;
	case 12000:
		return 0x4;
	case 16000:
		return 0x5;
	case 22050:
		return 0x6;
	case 24000:
		return 0x8;
	case 32000:
		return 0x9;
	case 44100:
		return 0xa;
	case 48000:
		return 0xc;
	default:
		return -EINVAL;
	}
}

static void cs42l81_set_rate(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int c = cs->rate_code;

	/* iOS setSampleRate (vtable +0x650) */
	regmap_update_bits(map, CS42L81_CLK_CTL, 0x0f, c);
	regmap_write(map, CS42L81_ASP_TX_RATE, c | c << 4);
	regmap_write(map, CS42L81_ASP_RX_RATE, c | c << 4);
	regmap_write(map, CS42L81_SRC_RATE_A, c);
	regmap_write(map, CS42L81_DAC_RATE, c);
	regmap_update_bits(map, CS42L81_ADC_RATE_A, 0x0f, c);
	regmap_update_bits(map, CS42L81_ADC_RATE_B, 0x0f, c);
	regmap_write(map, CS42L81_SPK_RATE, c);
}

static void cs42l81_set_asp(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int c = cs->rate_code, b = cs->slot_bytes, n;

	/* The codec drives BCLK/LRCK (the MCA is the clock consumer). */
	regmap_write(map, CS42L81_ASP_CLK, CS42L81_ASP_CLK_PROVIDER | c);

	/*
	 * iOS updateRouting maps mixer buses mb00/mb01 to ASP RX slots
	 * 0/1. Program the sources as well as the slot geometry: reset or
	 * a previous user of the codec need not leave a stereo route.
	 */
	regmap_write(map, CS42L81_MIX_SRC(0), CS42L81_MIX_SRC_ASP(0));
	regmap_write(map, CS42L81_MIX_SRC(1), CS42L81_MIX_SRC_ASP(1));

	/* ASP RX slot n: byte offset n * b, width b bytes */
	for (n = 0; n < CS42L81_ASP_SLOTS; n++)
		regmap_write(map, CS42L81_ASP_RX_SLOT(n),
			     ((n * b) | ((b - 1) << 5)) & 0xff);
	for (n = 0; n < CS42L81_ASP_SLOTS / 2; n++)
		regmap_write(map, CS42L81_ASP_PAIR_RATE(n), c | c << 4);
}

/* --- Switch matrix & HSDET / Mikey helpers (caller holds cs->lock) -------- */

static void cs42l81_set_htd_gate(struct cs42l81 *cs, bool active)
{
	regmap_update_bits(cs->regmap, CS42L81_DRV_PDN,
			   CS42L81_DRV_PDN_HTD_GATE,
			   active ? CS42L81_DRV_PDN_HTD_GATE : 0);
	regmap_write(cs->regmap, CS42L81_HTD_GATE, active ? 0x80 : 0x00);
}

/*
 * Break-before-make switch matrix (based on AppleCSHTDCodecMikey::setSwitchConfig,
 * opening any outgoing external FET before closing an incoming one so CTIA and
 * OMTP ground paths are never closed simultaneously):
 *   1. Clear any unneeded external switch GPIO (+50 ms settle)
 *   2. Write 0x000a (clearing internal ground bit where external FET will close),
 *      0x0009, and 0x000c[3:2]
 *   3. Assert any newly-needed external switch GPIO (+50 ms settle)
 *
 * When cirrus,hs-switch-workaround is set and the HP driver is not settled,
 * force_internal keeps external switches open and internal ground active to
 * suppress switching clicks until HP settles.
 */
static void cs42l81_set_switch_config(struct cs42l81 *cs, unsigned int mode)
{
	struct regmap *map = cs->regmap;
	unsigned int reg09, reg0a, reg0a_eff;
	bool force_internal, want_sw1, want_sw2, changed;

	switch (mode & 3) {
	case CS42L81_SW_CTIA:
		reg09 = 0x00;
		reg0a = 0xa6;
		break;
	case CS42L81_SW_OMTP:
		reg09 = 0x10;
		reg0a = 0x59;
		break;
	case CS42L81_SW_3POLE:
		reg09 = 0x20;
		reg0a = 0xf3;
		break;
	default:
		reg09 = 0x20;
		reg0a = 0x00;
		break;
	}

	force_internal = !!(mode & CS42L81_SW_FORCE_INTERNAL) ||
			 (cs->hs_switch_workaround && !cs->hp_settled);

	want_sw1 = !force_internal && !!(reg0a & BIT(1)) && cs->ext_sw1;
	want_sw2 = !force_internal && !!(reg0a & BIT(0)) && cs->ext_sw2;

	changed = false;
	if (!want_sw1 && cs->ext_sw1 && cs->ext_sw1_state) {
		gpiod_set_value_cansleep(cs->ext_sw1, 0);
		cs->ext_sw1_state = false;
		changed = true;
	}
	if (!want_sw2 && cs->ext_sw2 && cs->ext_sw2_state) {
		gpiod_set_value_cansleep(cs->ext_sw2, 0);
		cs->ext_sw2_state = false;
		changed = true;
	}
	if (changed)
		msleep(50);

	reg0a_eff = reg0a;
	if (want_sw1)
		reg0a_eff &= ~BIT(1);
	if (want_sw2)
		reg0a_eff &= ~BIT(0);

	regmap_write(map, CS42L81_HTD_CTL2, reg0a_eff);
	regmap_write(map, CS42L81_HTD_CTL1,
		     reg09 | ((mode & CS42L81_SW_BIT8) ? 0x40 : 0));
	regmap_update_bits(map, CS42L81_HTD_CTL4, 0x0c,
			   (mode & CS42L81_SW_BIT8) ? 0x0c : 0);

	changed = false;
	if (want_sw1 && !cs->ext_sw1_state) {
		gpiod_set_value_cansleep(cs->ext_sw1, 1);
		cs->ext_sw1_state = true;
		changed = true;
	}
	if (want_sw2 && !cs->ext_sw2_state) {
		gpiod_set_value_cansleep(cs->ext_sw2, 1);
		cs->ext_sw2_state = true;
		changed = true;
	}
	if (changed)
		msleep(50);
}

static void cs42l81_reapply_switch_config(struct cs42l81 *cs)
{
	unsigned int mode;

	if (!cs->hs_switch_workaround || cs->jack_state < 0 ||
	    cs->switch_mode == CS42L81_SW_OFF)
		return;

	mode = cs->switch_mode;
	if (cs->mode_force_internal)
		mode |= CS42L81_SW_FORCE_INTERNAL;

	cs42l81_set_switch_config(cs, mode);
}

/* iOS AppleCSHTDCodecMikey::setMode / AppleCSCodecMikey::setMode */
static void cs42l81_hsdet_set_mode(struct cs42l81 *cs, unsigned int mode,
				   bool unmask)
{
	struct regmap *map = cs->regmap;
	unsigned int ctl0, ctl1_hi, ctl4, unmask4, unmask5;
	unsigned int val;

	if (mode == CS42L81_HSDET_MODE_NO_BIAS ||
	    mode == CS42L81_HSDET_MODE_MIC_BIAS) {
		cs->mode_force_internal = true;
		if (cs->switch_mode != CS42L81_SW_OFF)
			cs42l81_set_switch_config(cs, cs->switch_mode |
						  CS42L81_SW_FORCE_INTERNAL);
	} else if (cs->mode_force_internal) {
		cs->mode_force_internal = false;
		if (cs->switch_mode != CS42L81_SW_OFF)
			cs42l81_set_switch_config(cs, cs->switch_mode);
	}

	switch (mode) {
	case CS42L81_HSDET_MODE_OFF:
	case CS42L81_HSDET_MODE_IDLE:
		ctl0 = 0x01;
		ctl1_hi = 0xc0;
		ctl4 = 0x03;
		unmask4 = CS42L81_INT_STATUS4_PLUG;
		unmask5 = 0x00;
		break;
	case CS42L81_HSDET_MODE_NO_BIAS:
		ctl0 = 0x01;
		ctl1_hi = 0x80;
		ctl4 = 0x03;
		unmask4 = CS42L81_INT_STATUS4_PLUG;
		unmask5 = 0x00;
		break;
	case CS42L81_HSDET_MODE_MIC_BIAS:
		ctl0 = 0x01;
		ctl1_hi = 0x00;
		/*
		 * With 0x0d a passive headset mic (Apple's, on J82) records a
		 * loud 800-900 Hz hum. The button is not reported during a
		 * capture with either value.
		 */
		ctl4 = 0x07;
		unmask4 = CS42L81_INT_STATUS4_PLUG;
		unmask5 = CS42L81_INT_STATUS5_S0_MASK;
		break;
	case CS42L81_HSDET_MODE_HTD:
		ctl0 = 0x01;
		ctl1_hi = 0xc0;
		ctl4 = 0x06;
		unmask4 = CS42L81_INT_STATUS4_PLUG;
		unmask5 = 0x00;
		break;
	case CS42L81_HSDET_MODE_SINGLE_BTN:
		ctl0 = 0xc1;
		ctl1_hi = 0xc0;
		ctl4 = 0x1f;
		unmask4 = CS42L81_INT_STATUS4_PLUG | CS42L81_INT_STATUS4_PULL;
		unmask5 = CS42L81_INT_STATUS5_S0_MASK;
		break;
	case CS42L81_HSDET_MODE_CLASSIFY:
		ctl0 = 0x01;
		ctl1_hi = 0xc0;
		ctl4 = 0x9e;
		unmask4 = CS42L81_INT_STATUS4_PLUG;
		unmask5 = CS42L81_INT_STATUS5_CLASS_DONE;
		break;
	default:
		return;
	}

	regmap_write(map, CS42L81_HSDET_CTL0, 0x01);
	regmap_update_bits(map, CS42L81_HSDET_CTL1, 0xc0, ctl1_hi);
	regmap_write(map, CS42L81_HSDET_CTL4, ctl4);
	if (ctl4 & 0x04)
		msleep(35);
	else if (ctl4 & 0x01)
		fsleep(10000);
	else
		fsleep(15000);

	if (ctl0 != 0x01)
		regmap_write(map, CS42L81_HSDET_CTL0, ctl0);

	cs->hsdet_mode = mode;

	if (unmask && cs->spi->irq > 0) {
		regmap_read(map, CS42L81_INT_STATUS4, &val);
		regmap_read(map, CS42L81_INT_STATUS5, &val);
		regmap_update_bits(map, CS42L81_HSDET_MASK4, 0xe0,
				   0xe0 & ~unmask4);
		regmap_update_bits(map, CS42L81_HSDET_MASK5, 0xfb,
				   0xfb & ~unmask5);
	} else {
		regmap_update_bits(map, CS42L81_HSDET_MASK4, 0xe0,
				   0xe0 & ~CS42L81_INT_STATUS4_PLUG);
		regmap_update_bits(map, CS42L81_HSDET_MASK5, 0xfb, 0xfb);
	}
}

static void cs42l81_update_mic_bias(struct cs42l81 *cs)
{
	if (!cs->has_extmic)
		return;

	if (!cs->has_htd) {
		/*
		 * Boards with cirrus,mic2-extmic and no external switches/HTD
		 * (e.g. iPad 4) bias MIC2 directly via the Mikey block's
		 * MicOpen mode (0x75[5:0]=0x3c, 0x74=0x1e) while capturing.
		 */
		if (cs->adc_on && cs->cap_headset) {
			if (!cs->mic_bias_on) {
				regmap_update_bits(cs->regmap,
						   CS42L81_HSDET_CTL5, 0x3f,
						   CS42L81_HSDET_REF_MIC);
				regmap_write(cs->regmap, CS42L81_HSDET_CTL4,
					     CS42L81_HSDET_MODE_MIC);
				msleep(35);
				cs->mic_bias_on = true;
			}
		} else if (cs->mic_bias_on) {
			regmap_write(cs->regmap, CS42L81_HSDET_CTL4,
				     CS42L81_HSDET_MODE_IDLE_VAL);
			regmap_update_bits(cs->regmap, CS42L81_HSDET_CTL5,
					   0x3f, CS42L81_HSDET_REF_IDLE);
			fsleep(15000);
			cs->mic_bias_on = false;
		}
		return;
	}

	if (!cs->has_jack)
		return;

	/*
	 * Never energize headset mic bias into an empty jack or 3-pole TRS
	 * plug (whose sleeve shorts MIC2 to ground), even if userspace forces
	 * Capture Source to Headset.
	 */
	if (cs->adc_on && cs->cap_headset &&
	    cs->jack_type == SND_JACK_HEADSET) {
		if (cs->hsdet_mode != CS42L81_HSDET_MODE_MIC_BIAS)
			cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_MIC_BIAS,
					       true);
	} else if (cs->hsdet_mode == CS42L81_HSDET_MODE_MIC_BIAS) {
		if (cs->jack_type == SND_JACK_HEADSET) {
			regmap_update_bits(cs->regmap, CS42L81_HSDET_CTL5,
					   0x3f, CS42L81_HSDET_REF_IDLE);
			cs42l81_hsdet_set_mode(cs,
					       CS42L81_HSDET_MODE_SINGLE_BTN,
					       true);
		} else if (cs->jack_state == 1) {
			cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_IDLE,
					       true);
		} else {
			cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_OFF,
					       true);
		}
	}
}

static void cs42l81_apply_spk_volume(struct cs42l81 *cs)
{
	unsigned int v = CS42L81_VOL_MUTE;

	if (cs->spk_switch)
		v = (cs->spk_vol + CS42L81_VOL_OFFSET) & 0xff;

	/* Speaker-only state, as iOS: per-speaker volume, main volume muted */
	regmap_write(cs->regmap, CS42L81_SPK_VOL_A, v);
	regmap_write(cs->regmap, CS42L81_SPK_VOL_B, v);
	regmap_write(cs->regmap, CS42L81_MAIN_VOL, CS42L81_VOL_MUTE);
}

/* iOS updateRouting: 0x0215 = control 0x188 << 7 | divider from the rate */
static unsigned int cs42l81_dmic_ctl(struct cs42l81 *cs)
{
	unsigned int div;

	switch (cs->rate_code) {
	case 0x1 ... 0x8:
		div = 0x70;	/* 8..24 kHz */
		break;
	case 0x9:
		div = 0x40;	/* 32 kHz */
		break;
	case 0xa:
	case 0xb:
		div = 0x10;	/* 44.1 kHz */
		break;
	default:
		div = 0;	/* 48 kHz: iOS writes no divider */
		break;
	}

	/* iOS reads control 0x188 with default 1; J71t publishes no value */
	return CS42L81_DMIC1_CTL_EN | div;
}

static bool cs42l81_use_headset_mic(struct cs42l81 *cs)
{
	if (!cs->has_extmic)
		return false;

	return cs->mic_src == CS42L81_MIC_HEADSET ||
	       (cs->mic_src == CS42L81_MIC_AUTO &&
		cs->jack_type == SND_JACK_HEADSET);
}

/*
 * iOS analog MIC2 3-stage preamp + PGA gain (control 0x170, 1 dB steps,
 * ctrl = dB + 12 in [0..71] for -12..+59 dB):
 *   0..31  (-12..+19 dB): 0x00 (+0 dB preamp)  | ((ctrl + 0x34) & 0x3f)
 *   32..51 (+20..+39 dB): 0x40 (+20 dB preamp) | ((ctrl - 20 + 0x34) & 0x3f)
 *   52..71 (+40..+59 dB): 0x80 (+40 dB preamp) | ((ctrl - 40 + 0x34) & 0x3f)
 */
static u8 cs42l81_mic2_pga(unsigned int ctrl)
{
	unsigned int stage, pga;

	if (ctrl < 32) {
		stage = 0x00;
		pga = (ctrl + 0x34) & 0x3f;
	} else if (ctrl < 52) {
		stage = 0x40;
		pga = (ctrl - 20 + 0x34) & 0x3f;
	} else {
		stage = 0x80;
		pga = (ctrl - 40 + 0x34) & 0x3f;
	}

	return stage | pga;
}

/*
 * iOS capture gain:
 * - Internal DMICs: +20 dB ADC boost from +12 dB on, digital volume carries
 *   the rest; analog PGA is 0.
 * - Analog MIC2 (mic2-extmic): 3-stage analog preamp+PGA in 0x0206/0x0207,
 *   0 dB digital volume (0x80 when muted), boost 0, and OMTP polarity invert
 *   in 0x0204[5:4] when an OMTP headset is connected.
 */
static void cs42l81_apply_adc_volume(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;

	if (cs->cap_headset) {
		unsigned int omtp = cs->jack_omtp ? CS42L81_ADC_CTL_A_OMTP : 0;
		unsigned int pga = 0, vol = CS42L81_ADC_VOL_MUTE;

		if (cs->adc_switch) {
			pga = cs42l81_mic2_pga(cs->mic2_vol);
			vol = 0x00;
		}

		regmap_update_bits(map, CS42L81_ADC_CTL_A, 0x73, omtp);
		regmap_write(map, CS42L81_ADC_PGA_A, pga);
		regmap_write(map, CS42L81_ADC_PGA_B, pga);
		regmap_write(map, CS42L81_ADC_VOL_A, vol);
		regmap_update_bits(map, CS42L81_ADC_CTL_C, 0x43, 0);
		regmap_write(map, CS42L81_ADC_VOL_B, vol);
		return;
	}

	{
		int db = (int)cs->adc_vol - CS42L81_ADC_VOL_0DB;
		unsigned int boost = 0, vol = CS42L81_ADC_VOL_MUTE;

		if (cs->adc_switch) {
			if (db >= 12) {
				boost = CS42L81_ADC_BOOST;
				db -= 20;
			}
			vol = db & 0xff;
		}

		regmap_update_bits(map, CS42L81_ADC_CTL_A, 0x73, boost);
		regmap_write(map, CS42L81_ADC_PGA_A, 0);
		regmap_write(map, CS42L81_ADC_PGA_B, 0);
		regmap_write(map, CS42L81_ADC_VOL_A, vol);
		regmap_update_bits(map, CS42L81_ADC_CTL_C, 0x43, boost);
		regmap_write(map, CS42L81_ADC_VOL_B, vol);
	}
}

/*
 * Channel n's source. iOS updateRouting takes it from the mic's index in
 * its table: analog MIC2 and DMIC1A/1B go through ADC A/B (0x18/0x1c),
 * DMIC2A/2B are sources of their own (0x20/0x24).
 */
static unsigned int cs42l81_src(struct cs42l81 *cs, unsigned int n)
{
	if (cs->cap_headset)
		return cs42l81_adc_src[n];

	return n == 1 && cs->dmic2_src ? cs->dmic2_src : cs42l81_adc_src[n];
}

/* iOS updateRouting with an input stream: 0x0215 is also written for MIC2 */
static void cs42l81_set_dmic_ctl(struct cs42l81 *cs)
{
	regmap_write(cs->regmap, CS42L81_DMIC1_CTL, cs42l81_dmic_ctl(cs));
	if (!cs->cap_headset && cs->dmic2_src)
		regmap_write(cs->regmap, CS42L81_DMIC2_CTL, cs42l81_dmic_ctl(cs));
}

/* iOS updateRouting, input slots: ADC A/B in slots 0/1, slots 2..9 unused */
static void cs42l81_set_asp_tx(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int c = cs->rate_code, b = cs->slot_bytes, n;
	u32 lanes = GENMASK(2 * b - 1, 0);	/* frame bytes of slots 0/1 */

	for (n = 0; n < CS42L81_ASP_SLOTS; n++) {
		regmap_write(map, CS42L81_ASP_TX_SLOT(n),
			     n * b | (n < 2 ? 0 : CS42L81_ASP_TX_SLOT_EMPTY));
		regmap_write(map, CS42L81_ASP_TX_PAIR_RATE(n / 2), c | c << 4);
		if (n < 2)
			regmap_write(map, CS42L81_ASP_TX_SRC(n),
				     cs42l81_src(cs, n));
	}
	/* iOS writes these as one 4-byte burst of the byte-swapped mask */
	for (n = 0; n < 4; n++)
		regmap_write(map, CS42L81_ASP_TX_EN(n),
			     (lanes >> (24 - 8 * n)) & 0xff);
}

static void cs42l81_capture_apply(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	bool headset = cs42l81_use_headset_mic(cs);
	unsigned int ch;

	cs->cap_headset = headset;

	if (cs->adc_on)
		regmap_set_bits(map, CS42L81_ASP_PWR, CS42L81_ASP_PWR_TX_PDN);

	cs42l81_set_asp_tx(cs);
	regmap_update_bits(map, CS42L81_ADC_RATE_A, 0xf0,
			   headset ? CS42L81_ADC_RATE_A_MIC2 : 0);
	for (ch = 0; ch < 2; ch++)
		regmap_write(map, CS42L81_ADC_SRC(ch), cs42l81_src(cs, ch));

	cs42l81_apply_adc_volume(cs);

	/*
	 * CS42L81_ADC_PWR (internal mic1/3/4 bias) stays untouched: MIC2 bias
	 * comes from the HSDET block (Mode 2).
	 */
	if (headset) {
		regmap_write(map, CS42L81_ADC_ROUTE, CS42L81_ADC_ROUTE_ANALOG);
		regmap_write(map, CS42L81_ADC_CTL_B, CS42L81_ADC_CTL_B_DMIC2_PDN);
	} else {
		/* iOS toggles 0x80 for DMIC1B only */
		regmap_write(map, CS42L81_ADC_ROUTE,
			     cs->dmic2_src ? CS42L81_ADC_ROUTE_DMIC1A :
					     CS42L81_ADC_ROUTE_DMIC1);
		regmap_write(map, CS42L81_ADC_CTL_B,
			     cs->dmic2_src ? 0 : CS42L81_ADC_CTL_B_DMIC2_PDN);
	}

	regmap_clear_bits(map, CS42L81_ASP_PWR, CS42L81_ASP_PWR_TX_PDN);
	regmap_set_bits(map, CS42L81_ASP_CTL, 0x01);
	cs42l81_set_dmic_ctl(cs);
	regmap_clear_bits(map, CS42L81_PATH_PWR, CS42L81_PATH_PWR_ADC_PDN |
			  CS42L81_PATH_PWR_COMMON_PDN);
	cs->adc_on = true;
	cs42l81_update_mic_bias(cs);
}

/* iOS updateRouting with the input stream active */
static void cs42l81_capture_power_up(struct cs42l81 *cs)
{
	cs42l81_capture_apply(cs);
}

/* iOS updateRouting once the input stream is gone; 0x0215 is left as is */
static void cs42l81_capture_power_down(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;

	cs->adc_on = false;
	cs->cap_headset = false;
	regmap_write(map, CS42L81_ADC_ROUTE, CS42L81_ADC_ROUTE_NONE);
	regmap_write(map, CS42L81_ADC_CTL_B, CS42L81_ADC_CTL_B_DMIC2_PDN);
	regmap_set_bits(map, CS42L81_ASP_PWR, CS42L81_ASP_PWR_TX_PDN);
	regmap_set_bits(map, CS42L81_PATH_PWR, CS42L81_PATH_PWR_ADC_PDN);
	cs42l81_update_mic_bias(cs);
}

static void cs42l81_hp_cp_on(struct cs42l81 *cs)
{
	/* iOS setHeadphoneVolume */
	regmap_write(cs->regmap, CS42L81_TRIM3, 0x0e);
	regmap_write(cs->regmap, CS42L81_HPCP_CTL, 0x01);
	usleep_range(155, 200);		/* iOS IODelay(155) */
	regmap_write(cs->regmap, CS42L81_TRIM3, 0x1e);
	cs->hp_cp_on = true;
}

static void cs42l81_hp_cp_off(struct cs42l81 *cs)
{
	/* iOS updateRouting with the headphone route gone */
	regmap_write(cs->regmap, CS42L81_TRIM3, 0x0e);
	usleep_range(1000, 2000);
	regmap_write(cs->regmap, CS42L81_HPCP_CTL, 0x00);
	cs->hp_cp_on = false;
}

/*
 * iOS setHeadphoneVolume without a line out (J71t): the HP driver gain in
 * 1 dB steps (0x0227, 7-bit signed, 0x40 = mute) plus a 0.5 dB trim in the
 * digital volume (0x0225). Until the driver has settled, and at or below
 * -9 dB, the charge pump stays off and the gain is at most -9 dB.
 */
static void cs42l81_apply_hp_volume(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	int g = (int)cs->hp_vol - CS42L81_HP_VOL_0DB;	/* 0.5 dB */
	int gain = g / 2, trim = g - 2 * gain;

	if (!cs->hp_on)
		return;

	if (!cs->hp_switch) {
		regmap_write(map, CS42L81_HP_VOL_A, CS42L81_HP_MUTE);
		return;
	}

	regmap_write(map, CS42L81_SPK_VOL_A, trim & 0xff);
	/* iOS leaves 0x0226 alone here; keep both channels equal (inferred) */
	regmap_write(map, CS42L81_SPK_VOL_B, trim & 0xff);
	if (gain > CS42L81_HP_CP_MIN_DB) {
		if (!cs->hp_settled)
			gain = CS42L81_HP_CP_MIN_DB;
		else if (!cs->hp_cp_on)
			cs42l81_hp_cp_on(cs);
	}
	regmap_write(map, CS42L81_HP_VOL_A, gain & 0x7f);
}

static void cs42l81_clear_status(struct cs42l81 *cs)
{
	static const unsigned int regs[] = {
		CS42L81_INT_STATUS1, CS42L81_INT_STATUS2, CS42L81_INT_STATUS3,
		CS42L81_INT_STATUS4, CS42L81_INT_STATUS5, CS42L81_INT_STATUS6,
		CS42L81_INT_STATUS7,
	};
	unsigned int i, val;

	/* latched, read to clear */
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		regmap_read(cs->regmap, regs[i], &val);
}

/*
 * iOS AppleCSHTDCodecMikey's detection enable, then its interrupt masks
 * with only the plug events unmasked. hp-detect-invert, the boot-arg that
 * would flip the plug bit, is not set by any device tree.
 */
static void cs42l81_jack_init(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int val;

	regmap_update_bits(map, CS42L81_HSDET_CTL4, 0x18, 0x08);
	regmap_update_bits(map, CS42L81_HSDET_CTL5, 0x40, 0x40);
	regmap_read(map, CS42L81_INT_STATUS4, &val);
	regmap_read(map, CS42L81_INT_STATUS5, &val);
	regmap_update_bits(map, CS42L81_HSDET_CTL1, 0x21, 0x21);
	regmap_update_bits(map, CS42L81_HSDET_CTL5, 0xc0, 0x80);
	regmap_write(map, CS42L81_HSDET_CTL3, 0xc0);
	regmap_update_bits(map, CS42L81_HSDET_CTL1, 0x21, 0x20);
	regmap_write(map, CS42L81_HSDET_CTL6, 0x8f);

	/* iOS setMode(3): nothing plugged in, or plain headphones */
	regmap_write(map, CS42L81_HSDET_CTL0, 0x01);
	regmap_update_bits(map, CS42L81_HSDET_CTL1, 0xc0, 0xc0);
	regmap_write(map, CS42L81_HSDET_CTL4, 0x03);
	regmap_update_bits(map, CS42L81_HSDET_CTL5, 0x3f, 0x36);
	fsleep(10000);

	cs->hsdet_mode = CS42L81_HSDET_MODE_IDLE;
	cs->mode_force_internal = false;

	regmap_update_bits(map, CS42L81_HSDET_MASK4, 0xe0,
			   0xe0 & ~CS42L81_INT_STATUS4_PLUG);
	regmap_update_bits(map, CS42L81_HSDET_MASK5, 0xfb, 0xfb);
}

static int cs42l81_core_power_up(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int rev;
	int ret;

	ret = clk_prepare_enable(cs->mclk);
	if (ret) {
		dev_err(cs->dev, "failed to enable MCLK: %d\n", ret);
		return ret;
	}

	/* iOS enableAudio (vtable +0x600), cold path */
	regmap_write(map, CS42L81_UNLOCK, CS42L81_UNLOCK_KEY);
	fsleep(10000);
	regmap_write(map, CS42L81_UNLOCK, 0x00);

	cs42l81_clear_status(cs);

	/*
	 * The output drivers stay powered down until a playback route asks
	 * for them: the speaker and headphone events clear these bits. iOS
	 * disableAudio leaves the same bits set (0x0220 = 0x28, 0x022e =
	 * 0x18). Set them here too, so that a capture-only card (iPad mini 2
	 * and 3, whose speakers are separate amplifiers) never depends on the
	 * reset state of the drivers.
	 */
	regmap_set_bits(map, CS42L81_DRV_PDN,
			CS42L81_DRV_PDN_HP | CS42L81_DRV_PDN_LINE);
	regmap_set_bits(map, CS42L81_SPK_PDN, CS42L81_SPK_PDN_ALL);

	ret = regmap_read(map, CS42L81_REVID, &rev);
	if (ret) {
		dev_err(cs->dev, "failed to read the revision: %d\n", ret);
		clk_disable_unprepare(cs->mclk);
		return ret;
	}
	if (rev == 0xa0)
		regmap_set_bits(map, CS42L81_PWR_CTL1, CS42L81_PWR_CTL1_REVA0);

	regmap_clear_bits(map, CS42L81_PWR_CTL2, 0x80);
	regmap_update_bits(map, CS42L81_CLK_CTL, 0xcf, CS42L81_CLK_CTL_PROVIDER);
	regmap_clear_bits(map, CS42L81_ASP_CLK, 0xc0);
	regmap_clear_bits(map, CS42L81_ASP_PWR, 0x10);

	/* iOS enables jack detection here, before taking the core out of PDN */
	if (cs->spi->irq > 0)
		cs42l81_jack_init(cs);

	regmap_update_bits(map, CS42L81_PWR_CTL1,
			   CS42L81_PWR_CTL1_PDN | CS42L81_PWR_CTL1_BIT2,
			   CS42L81_PWR_CTL1_BIT2);

	regmap_write(map, CS42L81_OUT_CTL, 0xe0);
	regmap_write(map, CS42L81_HPCP_CTL, 0x00);
	regmap_write(map, CS42L81_TRIM1, 0xff);
	regmap_write(map, CS42L81_TRIM2, 0x0f);
	regmap_write(map, CS42L81_TRIM3, 0x0e);
	cs->hp_cp_on = false;
	regmap_set_bits(map, CS42L81_DRV_CTL1, 0x20);
	regmap_write(map, CS42L81_DRV_CTL2, 0x08);
	regmap_write(map, CS42L81_DRV_CTL3, 0x09);
	regmap_set_bits(map, CS42L81_ADC_CTL_A, 0x04);
	regmap_set_bits(map, CS42L81_ADC_CTL_C, 0x04);
	regmap_write(map, CS42L81_DRV_CTL4, 0x0c);

	cs42l81_set_rate(cs);

	/* updateRouting: playback-only state */
	cs42l81_set_asp(cs);
	regmap_update_bits(map, CS42L81_ADC_PWR, 0x3f, 0);
	if (!cs->adc_on) {
		regmap_write(map, CS42L81_ADC_ROUTE, CS42L81_ADC_ROUTE_NONE);
		regmap_write(map, CS42L81_ADC_CTL_B,
			     CS42L81_ADC_CTL_B_DMIC2_PDN);
	}
	regmap_write(map, CS42L81_DRV_CTL2, 0x08);
	regmap_write(map, CS42L81_DRV_CTL3, 0x09);
	regmap_set_bits(map, CS42L81_PWR_CTL1, CS42L81_PWR_CTL1_BIT2);
	regmap_update_bits(map, CS42L81_ASP_PWR,
			   CS42L81_ASP_PWR_RX_PDN | CS42L81_ASP_PWR_TX_PDN,
			   CS42L81_ASP_PWR_TX_PDN);
	regmap_set_bits(map, CS42L81_ASP_CTL, 0x01);
	regmap_clear_bits(map, CS42L81_PATH_PWR, CS42L81_PATH_PWR_DAC_PDN |
			  CS42L81_PATH_PWR_COMMON_PDN);
	regmap_set_bits(map, CS42L81_PATH_PWR, CS42L81_PATH_PWR_ADC_PDN);

	cs->mic_bias_on = false;
	cs->core_on = true;
	if (cs->adc_on)
		cs42l81_capture_apply(cs);
	return 0;
}

static void cs42l81_core_power_down(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int val;
	int ret;

	/* iOS disableAudio (vtable +0x608) */
	cs->core_on = false;
	if (cs->ext_sw1) {
		gpiod_set_value_cansleep(cs->ext_sw1, 0);
		cs->ext_sw1_state = false;
	}
	if (cs->ext_sw2) {
		gpiod_set_value_cansleep(cs->ext_sw2, 0);
		cs->ext_sw2_state = false;
	}
	cs->jack_state = -1;
	cs->jack_type = 0;
	cs->jack_omtp = false;
	cs->jack_rechecked = false;
	cs->btn_reported = false;
	cs->btn_ignoring = false;
	cs->mic_bias_on = false;
	cs->switch_mode = CS42L81_SW_OFF;
	cs->mode_force_internal = false;
	regmap_write(map, CS42L81_HP_VOL_A, CS42L81_HP_MUTE);
	regmap_write(map, CS42L81_HP_VOL_B, CS42L81_HP_MUTE);
	regmap_write(map, CS42L81_LINE_VOL_A, CS42L81_HP_MUTE);
	regmap_write(map, CS42L81_LINE_VOL_B, CS42L81_HP_MUTE);
	regmap_write(map, CS42L81_SPK_VOL_A, CS42L81_VOL_MUTE);
	regmap_write(map, CS42L81_SPK_VOL_B, CS42L81_VOL_MUTE);
	regmap_write(map, CS42L81_MAIN_VOL, CS42L81_VOL_MUTE);
	regmap_write(map, CS42L81_DRV_PDN, 0x28);
	regmap_write(map, CS42L81_SPK_PDN, 0x18);

	/* clear a stale PDN_DONE (read to clear) before waiting for it */
	regmap_read(map, CS42L81_INT_STATUS2, &val);

	regmap_set_bits(map, CS42L81_PWR_CTL1,
			CS42L81_PWR_CTL1_PDN | CS42L81_PWR_CTL1_BIT2);

	ret = regmap_read_poll_timeout(map, CS42L81_INT_STATUS2, val,
				       val & CS42L81_INT_STATUS2_PDN_DONE,
				       CS42L81_PDN_POLL_US,
				       CS42L81_PDN_TIMEOUT_US);
	if (ret)
		dev_warn(cs->dev, "timed out waiting for power down\n");

	regmap_set_bits(map, CS42L81_PWR_CTL1, CS42L81_PWR_CTL1_FREEZE);
	fsleep(10000);
	regmap_write(map, CS42L81_UNLOCK, CS42L81_UNLOCK_KEY);

	clk_disable_unprepare(cs->mclk);
}

static int cs42l81_core_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);

	guard(mutex)(&cs->lock);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return cs42l81_core_power_up(cs);
	case SND_SOC_DAPM_POST_PMD:
		cs42l81_core_power_down(cs);
		break;
	}

	return 0;
}

static int cs42l81_spk_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	struct regmap *map = cs->regmap;

	guard(mutex)(&cs->lock);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* iOS updateRouting: speaker route, stereo speakers */
		gpiod_set_value_cansleep(cs->mute_gpio, 1);
		regmap_update_bits(map, CS42L81_SPK_MODE, CS42L81_SPK_MODE_MASK,
				   0);
		regmap_write(map, CS42L81_OUT_CTL, 0xe0);
		regmap_set_bits(map, CS42L81_DRV_PDN,
				CS42L81_DRV_PDN_HP | CS42L81_DRV_PDN_LINE);
		regmap_clear_bits(map, CS42L81_SPK_PDN, CS42L81_SPK_PDN_ALL);
		msleep(50);
		cs->spk_on = true;
		cs42l81_apply_spk_volume(cs);
		/* iOS waits for the volume ramp: (v + 27) / 2 ms */
		msleep((cs->spk_vol + 27) / 2);
		break;
	case SND_SOC_DAPM_POST_PMU:
		gpiod_set_value_cansleep(cs->mute_gpio, 0);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		gpiod_set_value_cansleep(cs->mute_gpio, 1);
		cs->spk_on = false;
		regmap_write(map, CS42L81_SPK_VOL_A, CS42L81_VOL_MUTE);
		regmap_write(map, CS42L81_SPK_VOL_B, CS42L81_VOL_MUTE);
		regmap_set_bits(map, CS42L81_SPK_PDN, CS42L81_SPK_PDN_ALL);
		msleep(20);
		break;
	}

	return 0;
}

/* iOS updateRouting: speaker route -> headphone route, and back */
static int cs42l81_hp_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	struct regmap *map = cs->regmap;
	unsigned int spk_pdn;

	guard(mutex)(&cs->lock);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		gpiod_set_value_cansleep(cs->mute_gpio, 1);
		regmap_write(map, CS42L81_OUT_CTL, 0xe0);
		/* HP driver on, line driver off */
		regmap_update_bits(map, CS42L81_DRV_PDN,
				   CS42L81_DRV_PDN_HP | CS42L81_DRV_PDN_LINE,
				   CS42L81_DRV_PDN_LINE);
		/* speakers off; iOS drops OUT_CTL bit 5 around the change */
		if (!regmap_read(map, CS42L81_SPK_PDN, &spk_pdn) &&
		    (~spk_pdn & CS42L81_SPK_PDN_ALL)) {
			regmap_write(map, CS42L81_OUT_CTL, 0xc0);
			regmap_set_bits(map, CS42L81_SPK_PDN,
					CS42L81_SPK_PDN_ALL);
			regmap_write(map, CS42L81_OUT_CTL, 0xe0);
			msleep(20);
		}
		cs->hp_on = true;
		cs->hp_settled = false;
		cs42l81_apply_hp_volume(cs);	/* at most -9 dB, pump off */
		msleep(60);
		cs->hp_settled = true;
		cs42l81_apply_hp_volume(cs);
		/*
		 * iOS updateRouting calls mikey->reapplySwitchConfig() after
		 * the 60 ms HP settle so hs-switch-workaround hands ground to
		 * the external FET cleanly without a pop/click.
		 */
		cs42l81_reapply_switch_config(cs);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		cs->hp_on = false;
		cs->hp_settled = false;
		regmap_write(map, CS42L81_LINE_VOL_A, CS42L81_HP_MUTE);
		regmap_write(map, CS42L81_HP_VOL_A, CS42L81_HP_MUTE);
		regmap_write(map, CS42L81_SPK_VOL_A, CS42L81_VOL_MUTE);
		regmap_write(map, CS42L81_SPK_VOL_B, CS42L81_VOL_MUTE);
		regmap_set_bits(map, CS42L81_DRV_PDN,
				CS42L81_DRV_PDN_HP | CS42L81_DRV_PDN_LINE);
		msleep(20);
		if (cs->hp_cp_on)
			cs42l81_hp_cp_off(cs);
		cs42l81_reapply_switch_config(cs);
		break;
	}

	return 0;
}

static int cs42l81_adc_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);

	guard(mutex)(&cs->lock);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		cs42l81_capture_power_up(cs);
		break;
	case SND_SOC_DAPM_POST_PMD:
		cs42l81_capture_power_down(cs);
		break;
	}

	return 0;
}

/* 0.5 dB steps; control 0 = -102 dB. The maximum is set per board. */
static const DECLARE_TLV_DB_SCALE(cs42l81_spk_tlv, -10200, 50, 0);
/* HP: 0.5 dB steps from -50 dB. Capture: 1 dB steps from -96 dB (inferred) */
static const DECLARE_TLV_DB_SCALE(cs42l81_hp_tlv, -5000, 50, 0);
static const DECLARE_TLV_DB_SCALE(cs42l81_adc_tlv, -9600, 100, 0);
/* Headset mic analog preamp+PGA: 1 dB steps from -12 dB to +59 dB */
static const DECLARE_TLV_DB_SCALE(cs42l81_mic2_tlv, -1200, 100, 0);

/*
 * The volumes are computed values spread over several registers (and the
 * headphone gain shares the digital volume with the speakers), so the
 * controls keep their value in the driver and apply it while the path is
 * powered. The soc_mixer_control reg field selects the value.
 */
enum {
	CS42L81_CTL_SPK_VOL,
	CS42L81_CTL_SPK_SW,
	CS42L81_CTL_HP_VOL,
	CS42L81_CTL_HP_SW,
	CS42L81_CTL_ADC_VOL,
	CS42L81_CTL_MIC2_VOL,
	CS42L81_CTL_ADC_SW,
};

static unsigned int *cs42l81_ctl_field(struct cs42l81 *cs, unsigned int id)
{
	switch (id) {
	case CS42L81_CTL_HP_VOL:
		return &cs->hp_vol;
	case CS42L81_CTL_HP_SW:
		return &cs->hp_switch;
	case CS42L81_CTL_ADC_VOL:
		return &cs->adc_vol;
	case CS42L81_CTL_MIC2_VOL:
		return &cs->mic2_vol;
	case CS42L81_CTL_ADC_SW:
		return &cs->adc_switch;
	default:
		return &cs->spk_vol;
	}
}

static unsigned int cs42l81_ctl_max(struct cs42l81 *cs,
				    struct soc_mixer_control *mc)
{
	return mc->reg == CS42L81_CTL_SPK_VOL ? cs->spk_vol_max : mc->max;
}

static int cs42l81_ctl_info(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_info *uinfo)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	uinfo->type = mc->max == 1 ? SNDRV_CTL_ELEM_TYPE_BOOLEAN :
				     SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = cs42l81_ctl_max(cs, mc);
	return 0;
}

static int cs42l81_ctl_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	guard(mutex)(&cs->lock);

	if (mc->reg == CS42L81_CTL_SPK_SW)
		ucontrol->value.integer.value[0] = cs->spk_switch;
	else
		ucontrol->value.integer.value[0] =
			*cs42l81_ctl_field(cs, mc->reg);
	return 0;
}

static int cs42l81_ctl_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	long v = ucontrol->value.integer.value[0];
	unsigned int *field;

	if (v < 0 || v > cs42l81_ctl_max(cs, mc))
		return -EINVAL;

	guard(mutex)(&cs->lock);

	if (mc->reg == CS42L81_CTL_SPK_SW) {
		if (v == cs->spk_switch)
			return 0;
		cs->spk_switch = v;
	} else {
		field = cs42l81_ctl_field(cs, mc->reg);
		if (v == *field)
			return 0;
		*field = v;
	}

	switch (mc->reg) {
	case CS42L81_CTL_SPK_VOL:
	case CS42L81_CTL_SPK_SW:
		if (cs->spk_on)
			cs42l81_apply_spk_volume(cs);
		break;
	case CS42L81_CTL_HP_VOL:
	case CS42L81_CTL_HP_SW:
		cs42l81_apply_hp_volume(cs);
		break;
	default:
		if (cs->adc_on)
			cs42l81_apply_adc_volume(cs);
		break;
	}
	return 1;
}

static const char * const cs42l81_mic_texts[] = {
	"Auto", "Internal", "Headset",
};

static SOC_ENUM_SINGLE_EXT_DECL(cs42l81_mic_enum, cs42l81_mic_texts);

static int cs42l81_mic_src_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);

	guard(mutex)(&cs->lock);
	ucontrol->value.enumerated.item[0] = cs->mic_src;
	return 0;
}

static int cs42l81_mic_src_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val >= ARRAY_SIZE(cs42l81_mic_texts))
		return -EINVAL;

	guard(mutex)(&cs->lock);
	if (val == cs->mic_src)
		return 0;

	cs->mic_src = val;
	if (cs->adc_on && cs42l81_use_headset_mic(cs) != cs->cap_headset)
		cs42l81_capture_apply(cs);
	return 1;
}

#define CS42L81_CTL(xname, id, max)					\
{									\
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname,		\
	.info = cs42l81_ctl_info,					\
	.get = cs42l81_ctl_get,						\
	.put = cs42l81_ctl_put,						\
	.private_value = SOC_SINGLE_VALUE(id, 0, 0, max, 0, 0),		\
}

#define CS42L81_CTL_TLV(xname, id, max, tlv_array)			\
{									\
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname,		\
	.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |			\
		  SNDRV_CTL_ELEM_ACCESS_TLV_READ,			\
	.tlv.p = tlv_array,						\
	.info = cs42l81_ctl_info,					\
	.get = cs42l81_ctl_get,						\
	.put = cs42l81_ctl_put,						\
	.private_value = SOC_SINGLE_VALUE(id, 0, 0, max, 0, 0),		\
}

static const struct snd_kcontrol_new cs42l81_controls[] = {
	CS42L81_CTL_TLV("Speaker Playback Volume", CS42L81_CTL_SPK_VOL,
			CS42L81_SPK_VOL_MAX, cs42l81_spk_tlv),
	CS42L81_CTL("Speaker Playback Switch", CS42L81_CTL_SPK_SW, 1),
	CS42L81_CTL_TLV("Headphone Playback Volume", CS42L81_CTL_HP_VOL,
			CS42L81_HP_VOL_MAX, cs42l81_hp_tlv),
	CS42L81_CTL("Headphone Playback Switch", CS42L81_CTL_HP_SW, 1),
	CS42L81_CTL_TLV("Capture Volume", CS42L81_CTL_ADC_VOL,
			CS42L81_ADC_VOL_MAX, cs42l81_adc_tlv),
	CS42L81_CTL("Capture Switch", CS42L81_CTL_ADC_SW, 1),
};

static const struct snd_kcontrol_new cs42l81_extmic_controls[] = {
	CS42L81_CTL_TLV("Headset Mic Capture Volume", CS42L81_CTL_MIC2_VOL,
			CS42L81_MIC2_VOL_MAX, cs42l81_mic2_tlv),
	SOC_ENUM_EXT("Capture Source", cs42l81_mic_enum,
		     cs42l81_mic_src_get, cs42l81_mic_src_put),
};

/*
 * iOS never drives the speakers and the headphones together. Until the
 * codec's plug-detect status bit is known, userspace picks the output.
 */
static const char * const cs42l81_output_texts[] = {
	"Speakers", "Headphones",
};

static SOC_ENUM_SINGLE_VIRT_DECL(cs42l81_output_enum, cs42l81_output_texts);

static const struct snd_kcontrol_new cs42l81_output_demux =
	SOC_DAPM_ENUM("Route", cs42l81_output_enum);

static const struct snd_soc_dapm_widget cs42l81_widgets[] = {
	SND_SOC_DAPM_SUPPLY("Core", SND_SOC_NOPM, 0, 0, cs42l81_core_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_AIF_IN("ASPRX", "ASP Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_DEMUX("Output Select", SND_SOC_NOPM, 0, 0,
			   &cs42l81_output_demux),
	SND_SOC_DAPM_OUT_DRV_E("Speaker Amp", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs42l81_spk_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
			       SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("HP Amp", SND_SOC_NOPM, 0, 0, NULL, 0,
			       cs42l81_hp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPKOUT"),
	SND_SOC_DAPM_OUTPUT("HPOUT"),

	/* the built-in DMICs (ADT dmic1a-intmic, dmic1b-, dmic2a- or dmic2b-intmic) */
	SND_SOC_DAPM_INPUT("DMIC1A"),
	SND_SOC_DAPM_INPUT("DMIC1B"),
	SND_SOC_DAPM_INPUT("DMIC2A"),
	SND_SOC_DAPM_INPUT("DMIC2B"),
	/* analog headset microphone (ADT mic2-extmic) */
	SND_SOC_DAPM_INPUT("MIC2"),
	SND_SOC_DAPM_ADC_E("ADC", NULL, SND_SOC_NOPM, 0, 0, cs42l81_adc_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_AIF_OUT("ASPTX", "ASP Capture", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route cs42l81_routes[] = {
	{ "ASPRX", NULL, "Core" },
	{ "Output Select", NULL, "ASPRX" },
	{ "Speaker Amp", "Speakers", "Output Select" },
	{ "HP Amp", "Headphones", "Output Select" },
	{ "SPKOUT", NULL, "Speaker Amp" },
	{ "HPOUT", NULL, "HP Amp" },

	{ "ADC", NULL, "Core" },
	{ "ADC", NULL, "DMIC1A" },
	{ "ADC", NULL, "DMIC1B" },
	{ "ADC", NULL, "DMIC2A" },
	{ "ADC", NULL, "DMIC2B" },
	{ "ADC", NULL, "MIC2" },
	{ "ASPTX", NULL, "ADC" },
};

static int cs42l81_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	/* The codec provides BCLK and LRCK; the MCA is the consumer (iOS). */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;
	return 0;
}

static int cs42l81_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct cs42l81 *cs = snd_soc_component_get_drvdata(dai->component);
	int code = cs42l81_rate_code(params_rate(params));
	unsigned int width = params_physical_width(params);

	if (code < 0)
		return code;
	if (width != 16 && width != 32)
		return -EINVAL;

	guard(mutex)(&cs->lock);

	if (code == cs->rate_code && width / 8 == cs->slot_bytes)
		return 0;

	cs->rate_code = code;
	cs->slot_bytes = width / 8;

	/* DAPM keeps the core up for pmdown_time after a stream: reapply. */
	if (cs->core_on) {
		cs42l81_set_rate(cs);
		cs42l81_set_asp(cs);
	}
	if (cs->adc_on) {
		cs42l81_set_asp_tx(cs);
		cs42l81_set_dmic_ctl(cs);
	}
	return 0;
}

static const struct snd_soc_dai_ops cs42l81_dai_ops = {
	.set_fmt = cs42l81_set_fmt,
	.hw_params = cs42l81_hw_params,
};

#define CS42L81_RATES	(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 | \
			 SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_22050 | \
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
			 SNDRV_PCM_RATE_48000)
#define CS42L81_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver cs42l81_dai = {
	.name = "cs42l81-asp",
	.playback = {
		.stream_name = "ASP Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = CS42L81_RATES,
		.formats = CS42L81_FORMATS,
	},
	.capture = {
		.stream_name = "ASP Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = CS42L81_RATES,
		.formats = CS42L81_FORMATS,
	},
	.ops = &cs42l81_dai_ops,
	/* one ASP clock and one slot width for both directions */
	.symmetric_rate = 1,
	.symmetric_sample_bits = 1,
};

/* --- Jack detection, HTD polarity probe & S0 button ----------------------- */

/*
 * Hardware HTD CTIA/OMTP polarity detection (iOS AppleCSHTDCodecMikey
 * detectHeadsetType, caller holds cs->lock with MCLK enabled).
 */
static void cs42l81_detect_polarity(struct cs42l81 *cs)
{
	struct regmap *map = cs->regmap;
	unsigned int done = 0, stat = 0, res = 0;
	unsigned int sw = CS42L81_SW_CTIA;
	bool omtp = false;

	regmap_write(map, CS42L81_HTD_CTL0, 0xd7);

	if (!cs->hp_settled) {
		bool gate_on = true;
		unsigned int attempt;

		cs42l81_set_switch_config(cs, CS42L81_SW_3POLE |
					  CS42L81_SW_FORCE_INTERNAL);
		cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_HTD, false);
		regmap_read(map, CS42L81_INT_STATUS2, &done);

		cs42l81_set_htd_gate(cs, true);
		usleep_range(100, 150);

		for (attempt = 0; attempt < 2; attempt++) {
			regmap_write(map, CS42L81_HTD_CTL1, 0xe0);
			usleep_range(1000, 1500);
			regmap_read(map, CS42L81_INT_STATUS2, &done);
			regmap_read(map, CS42L81_HTD_STAT, &stat);
			dev_dbg(cs->dev, "HTD attempt %u: st2=%#x stat=%#x\n",
				attempt, done, stat);

			if (done & CS42L81_INT_STATUS2_HTD_DONE) {
				res = stat & 0x03;
			} else {
				dev_warn(cs->dev, "HTD polarity detect timeout\n");
				res = 0;
			}

			if (attempt == 0 && res == 3) {
				cs42l81_set_switch_config(cs, CS42L81_SW_3POLE);
				cs42l81_set_htd_gate(cs, false);
				gate_on = false;
				usleep_range(100, 150);
				continue;
			}
			break;
		}

		if (gate_on) {
			cs42l81_set_htd_gate(cs, false);
			usleep_range(100, 150);
		}

		if (res == 1) {
			sw = CS42L81_SW_OMTP;
			omtp = true;
		}
	} else {
		/* Fallback when HP is already active: probe CTIA then OMTP */
		unsigned int probe[2];
		unsigned int i;

		cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_IDLE, false);
		for (i = 0; i < 2; i++) {
			cs42l81_set_switch_config(cs, i ? CS42L81_SW_OMTP :
						      CS42L81_SW_CTIA);
			regmap_update_bits(map, CS42L81_HSDET_CTL5, 0x3f, 0x17);
			cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_HTD,
					       false);
			regmap_read(map, CS42L81_HTD_STAT, &stat);
			probe[i] = (stat & 0x40) ? (((stat >> 7) & 1) ^ 1) : 2;
			cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_IDLE,
					       false);
		}
		if (probe[0] >= 2 && probe[1] < 2) {
			sw = CS42L81_SW_OMTP;
			omtp = true;
		}
	}

	cs->jack_omtp = omtp;
	cs->switch_mode = sw;
	cs42l81_set_switch_config(cs, sw);
}

/*
 * Mode 10 (0x0074 = 0x9e) 3-pole vs 4-pole classification (caller holds
 * cs->lock with MCLK enabled). Returns SND_JACK_HEADPHONE, SND_JACK_HEADSET,
 * or 0 if unplugged mid-detection.
 */
static int cs42l81_classify_jack(struct cs42l81 *cs, bool *is_3pole)
{
	struct regmap *map = cs->regmap;
	unsigned int cls = 0, st5 = 0, status = 0, tone;
	unsigned int t;

	*is_3pole = false;

	cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_IDLE, false);
	regmap_update_bits(map, CS42L81_HSDET_CTL5, 0x3f, 0x36);
	regmap_read(map, CS42L81_INT_STATUS4, &status);
	regmap_read(map, CS42L81_INT_STATUS5, &st5);

	cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_CLASSIFY, false);

	for (t = 0; t < 50; t++) {
		if (regmap_read(map, CS42L81_HSDET_STATUS, &status) ||
		    !(status & CS42L81_HSDET_STATUS_PLUG))
			return 0;

		regmap_read(map, CS42L81_INT_STATUS5, &st5);
		if (regmap_read(map, CS42L81_HSDET_CLASS, &cls))
			break;
		if (st5 & CS42L81_INT_STATUS5_CLASS_DONE)
			break;
		msleep(20);
	}

	dev_dbg(cs->dev, "jack classify (%s): class=%#x st5=%#x (%u ms)\n",
		cs->jack_omtp ? "OMTP" : "CTIA", cls, st5, 35 + 20 * t);

	if (cls & CS42L81_HSDET_CLASS_3POLE) {
		*is_3pole = true;
		return SND_JACK_HEADPHONE;
	}

	tone = (cls >> 4) & 0x7;
	if ((cls & CS42L81_HSDET_CLASS_MIC) || (tone >= 1 && tone <= 4))
		return SND_JACK_HEADSET;

	/* Re-check open/ambiguous mic once (iOS MicOpen check) */
	regmap_update_bits(map, CS42L81_HSDET_CTL5, 0x3f, 0x3c);
	regmap_clear_bits(map, CS42L81_HSDET_CTL4, BIT(0));
	fsleep(12000);
	if (!regmap_read(map, CS42L81_HSDET_CLASS, &cls) &&
	    (cls & CS42L81_HSDET_CLASS_MIC))
		return SND_JACK_HEADSET;

	return SND_JACK_HEADPHONE;
}

/* iOS AppleCSCodecMikey: headphones are in while 0x0077 bit 7 is set */
static void cs42l81_jack_update(struct cs42l81 *cs)
{
	unsigned int val, delay_ms = 0;
	int present, type = 0;

	scoped_guard(mutex, &cs->lock) {
		if (!cs->core_on) {
			cs->jack_state = -1;
			return;
		}

		if (regmap_read(cs->regmap, CS42L81_HSDET_STATUS, &val))
			return;

		present = !!(val & CS42L81_HSDET_STATUS_PLUG);
		dev_dbg(cs->dev, "plug status %#x (present=%d prev=%d)\n",
			val, present, cs->jack_state);

		if (present == cs->jack_state)
			return;

		cs->jack_state = present;
		cs->btn_reported = false;
		cs->btn_ignoring = false;

		if (!present) {
			cs->jack_omtp = false;
			cs->jack_type = 0;
			cs->jack_rechecked = false;
			cs->switch_mode = CS42L81_SW_OFF;
			cs->mode_force_internal = false;
			cs42l81_hsdet_set_mode(cs, CS42L81_HSDET_MODE_OFF, true);
			cs42l81_set_switch_config(cs, CS42L81_SW_OFF);
			type = 0;
		} else {
			bool is_3pole = false;

			cs42l81_detect_polarity(cs);
			type = cs42l81_classify_jack(cs, &is_3pole);
			if (!type) {
				/* Unplugged during classification */
				cs->jack_state = 0;
				cs->jack_omtp = false;
				cs->jack_type = 0;
				cs->jack_rechecked = false;
				cs->switch_mode = CS42L81_SW_OFF;
				cs->mode_force_internal = false;
				cs42l81_hsdet_set_mode(cs,
						       CS42L81_HSDET_MODE_OFF,
						       true);
				cs42l81_set_switch_config(cs, CS42L81_SW_OFF);
			} else {
				if (is_3pole) {
					cs->switch_mode = CS42L81_SW_3POLE;
					cs42l81_set_switch_config(cs,
								  CS42L81_SW_3POLE);
				}
				cs->jack_type = type;
				if (type == SND_JACK_HEADSET) {
					unsigned int mode;

					regmap_update_bits(cs->regmap,
							   CS42L81_HSDET_CTL5,
							   0x3f, 0x36);
					mode = (cs->adc_on &&
						cs42l81_use_headset_mic(cs)) ?
					       CS42L81_HSDET_MODE_MIC_BIAS :
					       CS42L81_HSDET_MODE_SINGLE_BTN;
					cs42l81_hsdet_set_mode(cs, mode, true);
				} else {
					cs42l81_hsdet_set_mode(cs,
							       CS42L81_HSDET_MODE_IDLE,
							       true);
				}
			}
		}

		if (cs->adc_on) {
			if (cs42l81_use_headset_mic(cs) != cs->cap_headset)
				cs42l81_capture_apply(cs);
			else if (cs->cap_headset)
				cs42l81_apply_adc_volume(cs);
		}

		/*
		 * Re-read plug status before dropping cs->lock: hsdet_set_mode()
		 * clears latched plug interrupts, so an unplug/re-plug during
		 * the 0.2-1.5 s classification window could otherwise be missed.
		 */
		if (!regmap_read(cs->regmap, CS42L81_HSDET_STATUS, &val) &&
		    !!(val & CS42L81_HSDET_STATUS_PLUG) != cs->jack_state) {
			delay_ms = CS42L81_JACK_DEBOUNCE_MS;
		} else if ((type == SND_JACK_HEADPHONE || cs->jack_omtp) &&
			   !cs->jack_rechecked) {
			/*
			 * A slowly inserted TRRS plug can trigger detection
			 * while still moving and misread as a 3-pole headphone
			 * or OMTP; take one second look once the plug settles.
			 */
			cs->jack_rechecked = true;
			cs->jack_state = -1;
			delay_ms = CS42L81_JACK_RECHECK_MS;
		}
	}

	/*
	 * Report outside cs->lock: snd_soc_jack_report() takes dapm_mutex,
	 * while DAPM events take cs->lock under dapm_mutex.
	 */
	scoped_guard(mutex, &cs->jack_lock) {
		if (cs->jack)
			snd_soc_jack_report(cs->jack, type,
					    SND_JACK_HEADSET | SND_JACK_BTN_0);
	}

	if (delay_ms)
		mod_delayed_work(system_freezable_wq, &cs->jack_work,
				 msecs_to_jiffies(delay_ms));
}

/* Plain plug detection for boards without DT headset switch/HTD opt-in. */
static void cs42l81_jack_report_simple(struct cs42l81 *cs)
{
	unsigned int val;

	if (regmap_read(cs->regmap, CS42L81_HSDET_STATUS, &val))
		return;

	dev_dbg(cs->dev, "plug status %#x\n", val);

	guard(mutex)(&cs->jack_lock);
	if (cs->jack)
		snd_soc_jack_report(cs->jack,
				    val & CS42L81_HSDET_STATUS_PLUG ?
				    SND_JACK_HEADPHONE : 0,
				    SND_JACK_HEADPHONE);
}

/* The control port is only known to work with MCLK running (probe). */
static irqreturn_t cs42l81_irq(int irq, void *data)
{
	struct cs42l81 *cs = data;
	unsigned int st4 = 0, st5 = 0;
	bool report_press = false, report_release = false;

	if (clk_prepare_enable(cs->mclk))
		return IRQ_NONE;

	if (!cs->has_htd) {
		regmap_read(cs->regmap, CS42L81_INT_STATUS4, &st4);
		regmap_read(cs->regmap, CS42L81_INT_STATUS5, &st5);
		dev_dbg(cs->dev, "interrupt status %#x %#x\n", st4, st5);
		if (st4 | st5)
			mod_delayed_work(system_freezable_wq, &cs->jack_work,
					 msecs_to_jiffies(CS42L81_JACK_DEBOUNCE_MS));
		clk_disable_unprepare(cs->mclk);
		return IRQ_HANDLED;
	}

	scoped_guard(mutex, &cs->lock) {
		regmap_read(cs->regmap, CS42L81_INT_STATUS4, &st4);
		regmap_read(cs->regmap, CS42L81_INT_STATUS5, &st5);
		dev_dbg(cs->dev, "interrupt status %#x %#x\n", st4, st5);

		/*
		 * Pulling the plug of a headset looks like a button press, about
		 * 50 ms after this and up to a second before the unplug.
		 */
		if (st4 & CS42L81_INT_STATUS4_PULL) {
			cs->btn_ignore = jiffies +
					 msecs_to_jiffies(CS42L81_BTN_UNPLUG_MS);
			cs->btn_ignoring = true;
		}
		if (cs->btn_ignoring && time_after(jiffies, cs->btn_ignore))
			cs->btn_ignoring = false;

		if (cs->jack_state == 1 && cs->jack_type == SND_JACK_HEADSET) {
			if ((st5 & CS42L81_INT_STATUS5_S0_PRESS) &&
			    !cs->btn_ignoring) {
				report_press = true;
				cs->btn_reported = true;
			}
			if ((st5 & CS42L81_INT_STATUS5_S0_RELEASE) &&
			    cs->btn_reported) {
				report_release = true;
				cs->btn_reported = false;
			}
		}
	}

	clk_disable_unprepare(cs->mclk);

	if (st4 & CS42L81_INT_STATUS4_PLUG)
		mod_delayed_work(system_freezable_wq, &cs->jack_work,
				 msecs_to_jiffies(CS42L81_JACK_DEBOUNCE_MS));

	if (report_press || report_release) {
		guard(mutex)(&cs->jack_lock);
		if (cs->jack && report_press)
			snd_soc_jack_report(cs->jack, SND_JACK_BTN_0,
					    SND_JACK_BTN_0);
		if (cs->jack && report_release)
			snd_soc_jack_report(cs->jack, 0, SND_JACK_BTN_0);
	}

	return IRQ_HANDLED;
}

static void cs42l81_jack_work(struct work_struct *work)
{
	struct cs42l81 *cs = container_of(work, struct cs42l81, jack_work.work);

	if (!clk_prepare_enable(cs->mclk)) {
		if (cs->has_htd)
			cs42l81_jack_update(cs);
		else
			cs42l81_jack_report_simple(cs);
		clk_disable_unprepare(cs->mclk);
	}
}

/*
 * simple-audio-card creates one "<component>-jack Jack" control that asserts
 * for both plain headphones and a headset. Add a second "Headset Mic Jack"
 * control keyed on SND_JACK_MICROPHONE so UCM2 can distinguish 4-pole headsets
 * from 3-pole headphones.
 */
static void cs42l81_add_mic_jack_control(struct snd_soc_component *component,
					 struct snd_soc_jack *jk)
{
	static const char name[] = "Headset Mic";
	struct snd_ctl_elem_id id = { .iface = SNDRV_CTL_ELEM_IFACE_CARD };
	int ret;

	if (!jk->jack)
		return;

	snprintf(id.name, sizeof(id.name), "%s Jack", name);
	if (snd_ctl_find_id(jk->jack->card, &id))
		return;

	ret = snd_jack_add_new_kctl(jk->jack, name, SND_JACK_MICROPHONE);
	if (ret)
		dev_warn(component->dev, "no headset mic jack control: %d\n",
			 ret);
}

static int cs42l81_set_jack(struct snd_soc_component *component,
			    struct snd_soc_jack *jack, void *data)
{
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	int state, type;

	if (!cs->has_htd) {
		scoped_guard(mutex, &cs->jack_lock)
			cs->jack = jack;
		if (jack && !clk_prepare_enable(cs->mclk)) {
			cs42l81_jack_report_simple(cs);
			clk_disable_unprepare(cs->mclk);
		}
		return 0;
	}

	scoped_guard(mutex, &cs->jack_lock) {
		cs->jack = jack;
		if (jack) {
			cs42l81_add_mic_jack_control(component, jack);
			if (jack->jack)
				snd_jack_set_key(jack->jack, SND_JACK_BTN_0,
						 KEY_PLAYPAUSE);
		}
	}

	if (!jack || !cs->has_jack)
		return 0;

	scoped_guard(mutex, &cs->lock) {
		state = cs->jack_state;
		type = cs->jack_type;
	}

	if (state >= 0) {
		guard(mutex)(&cs->jack_lock);
		if (cs->jack)
			snd_soc_jack_report(cs->jack, type,
					    SND_JACK_HEADSET | SND_JACK_BTN_0);
	} else {
		mod_delayed_work(system_freezable_wq, &cs->jack_work,
				 msecs_to_jiffies(CS42L81_JACK_DEBOUNCE_MS));
	}

	return 0;
}

/* lets a generic card that lists the codec in its aux-devs create the jack */
static int cs42l81_get_jack_type(struct snd_soc_component *component)
{
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);

	if (cs->spi->irq <= 0)
		return 0;
	if (cs->has_htd)
		return SND_JACK_HEADSET | SND_JACK_BTN_0;
	return cs->has_extmic ? SND_JACK_HEADSET : SND_JACK_HEADPHONE;
}

/*
 * Detection only runs with the core powered. iOS keeps the core up while
 * the system is awake, so do the same when there is a jack interrupt.
 */
static int cs42l81_component_probe(struct snd_soc_component *component)
{
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);
	int ret;

	if (cs->has_extmic) {
		ret = snd_soc_add_component_controls(component,
						     cs42l81_extmic_controls,
						     ARRAY_SIZE(cs42l81_extmic_controls));
		if (ret)
			return ret;
	}

	if (cs->spi->irq <= 0)
		return 0;

	cs->component = component;
	return snd_soc_dapm_force_enable_pin(snd_soc_component_to_dapm(component),
					     "Core");
}

static void cs42l81_component_remove(struct snd_soc_component *component)
{
	struct cs42l81 *cs = snd_soc_component_get_drvdata(component);

	scoped_guard(mutex, &cs->jack_lock) {
		cs->jack = NULL;
		cs->component = NULL;
	}

}

/* let the core power down over system sleep, and look again on wake */
static int cs42l81_suspend(struct device *dev)
{
	struct cs42l81 *cs = dev_get_drvdata(dev);
	struct snd_soc_dapm_context *dapm;

	if (!cs->component)
		return 0;

	disable_irq(cs->spi->irq);
	cancel_delayed_work_sync(&cs->jack_work);
	dapm = snd_soc_component_to_dapm(cs->component);
	snd_soc_dapm_disable_pin(dapm, "Core");
	snd_soc_dapm_sync(dapm);
	return 0;
}

static int cs42l81_resume(struct device *dev)
{
	struct cs42l81 *cs = dev_get_drvdata(dev);
	struct snd_soc_dapm_context *dapm;

	if (!cs->component)
		return 0;

	dapm = snd_soc_component_to_dapm(cs->component);
	snd_soc_dapm_force_enable_pin(dapm, "Core");
	snd_soc_dapm_sync(dapm);

	if (cs->has_htd) {
		scoped_guard(mutex, &cs->lock) {
			cs->jack_state = -1;
			cs->jack_type = 0;
			cs->jack_omtp = false;
			cs->jack_rechecked = false;
			cs->btn_reported = false;
			cs->btn_ignoring = false;
			if (cs->switch_mode != CS42L81_SW_OFF) {
				cs->switch_mode = CS42L81_SW_OFF;
				cs->mode_force_internal = false;
				cs42l81_set_switch_config(cs, CS42L81_SW_OFF);
			}
		}
	}

	enable_irq(cs->spi->irq);

	/*
	 * After the core comes back, an unplug made during sleep reaches
	 * 0x0077 about 2 s later and raises no interrupt: look again then.
	 */
	queue_delayed_work(system_freezable_wq, &cs->jack_work,
			   msecs_to_jiffies(CS42L81_JACK_SETTLE_MS));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cs42l81_pm, cs42l81_suspend, cs42l81_resume);

static const struct snd_soc_component_driver cs42l81_component = {
	.probe = cs42l81_component_probe,
	.remove = cs42l81_component_remove,
	.set_jack = cs42l81_set_jack,
	.get_jack_type = cs42l81_get_jack_type,
	.controls = cs42l81_controls,
	.num_controls = ARRAY_SIZE(cs42l81_controls),
	.dapm_widgets = cs42l81_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs42l81_widgets),
	.dapm_routes = cs42l81_routes,
	.num_dapm_routes = ARRAY_SIZE(cs42l81_routes),
	.endianness = 1,
};

static int cs42l81_check_id(struct cs42l81 *cs)
{
	unsigned int id[3] = {}, i;
	int ret = 0;

	/* MCLK is not known to be needed for the control port; keep it on */
	ret = clk_prepare_enable(cs->mclk);
	if (ret)
		return dev_err_probe(cs->dev, ret, "failed to enable MCLK\n");

	for (i = 0; i < ARRAY_SIZE(id); i++) {
		ret = regmap_read(cs->regmap, CS42L81_DEVID_AB + i, &id[i]);
		if (ret)
			break;
	}
	clk_disable_unprepare(cs->mclk);

	if (ret)
		return dev_err_probe(cs->dev, ret, "failed to read the ID\n");

	if (id[0] != 0x42 || id[1] != 0xa8 || (id[2] & 0xf0) != 0x10)
		return dev_err_probe(cs->dev, -ENODEV,
				     "unexpected ID %02x %02x %02x\n",
				     id[0], id[1], id[2]);
	return 0;
}

static int cs42l81_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct cs42l81 *cs;
	s32 max_gain;
	int ret;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;

	cs->dev = dev;
	cs->spi = spi;
	cs->xfer_buf = devm_kzalloc(dev, 2 * CS42L81_SPI_LEN, GFP_KERNEL);
	if (!cs->xfer_buf)
		return -ENOMEM;
	spi_set_drvdata(spi, cs);

	cs->regmap = devm_regmap_init(dev, &cs42l81_bus, cs, &cs42l81_regmap);
	if (IS_ERR(cs->regmap))
		return dev_err_probe(dev, PTR_ERR(cs->regmap),
				     "failed to init regmap\n");

	cs->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(cs->mclk))
		return dev_err_probe(dev, PTR_ERR(cs->mclk),
				     "failed to get MCLK\n");

	/* logical 1 = muted */
	cs->mute_gpio = devm_gpiod_get_optional(dev, "mute", GPIOD_OUT_HIGH);
	if (IS_ERR(cs->mute_gpio))
		return dev_err_probe(dev, PTR_ERR(cs->mute_gpio),
				     "failed to get mute GPIO\n");

	/* optional external CTIA/OMTP ground switches (open by default) */
	cs->ext_sw1 = devm_gpiod_get_optional(dev, "ext-sw1", GPIOD_OUT_LOW);
	if (IS_ERR(cs->ext_sw1))
		return dev_err_probe(dev, PTR_ERR(cs->ext_sw1),
				     "failed to get ext-sw1 GPIO\n");

	cs->ext_sw2 = devm_gpiod_get_optional(dev, "ext-sw2", GPIOD_OUT_LOW);
	if (IS_ERR(cs->ext_sw2))
		return dev_err_probe(dev, PTR_ERR(cs->ext_sw2),
				     "failed to get ext-sw2 GPIO\n");

	cs->hs_switch_workaround =
		device_property_read_bool(dev, "cirrus,hs-switch-workaround");
	/*
	 * Enable HTD polarity/type classification and external switch-matrix
	 * handling on boards with wired external CTIA/OMTP ground switch
	 * GPIOs. Analog MIC2 headset capture is gated independently on
	 * cirrus,mic2-extmic so boards without external switches (e.g. iPad 4)
	 * share the same MIC2 path.
	 */
	cs->has_htd = cs->ext_sw1 || cs->ext_sw2;
	cs->has_extmic = device_property_read_bool(dev, "cirrus,mic2-extmic");

	/*
	 * Maximum speaker gain in 0.01 dB (the ADT's spkr-gain-db, -3.0 dB
	 * on the iPad 5): the volume control stops there.
	 */
	cs->spk_vol_max = CS42L81_SPK_VOL_MAX;
	/* the second built-in microphone, if it is not on DMIC1B */
	if (device_property_read_bool(dev, "cirrus,dmic2a-mic"))
		cs->dmic2_src = CS42L81_SRC_DMIC2A;
	if (device_property_read_bool(dev, "cirrus,dmic2b-mic")) {
		if (cs->dmic2_src)
			return dev_err_probe(dev, -EINVAL,
					     "cirrus,dmic2a-mic and cirrus,dmic2b-mic\n");
		cs->dmic2_src = CS42L81_SRC_DMIC2B;
	}
	if (!device_property_read_u32(dev, "cirrus,speaker-max-gain",
				      (u32 *)&max_gain))
		cs->spk_vol_max = clamp(CS42L81_SPK_VOL_0DB + max_gain / 50, 0,
					CS42L81_SPK_VOL_MAX);
	cs->spk_vol = min_t(unsigned int, CS42L81_SPK_VOL_DEFAULT,
			    cs->spk_vol_max);
	cs->spk_switch = true;
	cs->rate_code = 0xc;	/* 48 kHz */
	cs->slot_bytes = 2;
	cs->hp_vol = CS42L81_HP_VOL_DEFAULT;
	cs->hp_switch = 1;
	cs->adc_vol = CS42L81_ADC_VOL_0DB;
	cs->mic2_vol = CS42L81_MIC2_VOL_DEFAULT;
	cs->adc_switch = 1;
	cs->mic_src = CS42L81_MIC_AUTO;
	cs->jack_state = -1;
	cs->has_jack = spi->irq > 0;

	ret = cs42l81_check_id(cs);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &cs->lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &cs->jack_lock);
	if (ret)
		return ret;

	if (spi->irq > 0) {
		ret = clk_prepare_enable(cs->mclk);
		if (ret)
			return dev_err_probe(dev, ret, "failed to enable MCLK\n");
		cs42l81_jack_init(cs);
		clk_disable_unprepare(cs->mclk);

		ret = devm_delayed_work_autocancel(dev, &cs->jack_work,
						   cs42l81_jack_work);
		if (ret)
			return ret;

		ret = devm_request_threaded_irq(dev, spi->irq, NULL, cs42l81_irq,
						IRQF_ONESHOT, dev_name(dev), cs);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request IRQ\n");
	}

	return devm_snd_soc_register_component(dev, &cs42l81_component,
					       &cs42l81_dai, 1);
}

static const struct of_device_id cs42l81_of_match[] = {
	{ .compatible = "cirrus,cs42l81" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs42l81_of_match);

static const struct spi_device_id cs42l81_spi_ids[] = {
	{ "cs42l81" },
	{ }
};
MODULE_DEVICE_TABLE(spi, cs42l81_spi_ids);

static struct spi_driver cs42l81_spi_driver = {
	.driver = {
		.name = "cs42l81",
		.of_match_table = cs42l81_of_match,
		.pm = pm_sleep_ptr(&cs42l81_pm),
	},
	.probe = cs42l81_spi_probe,
	.id_table = cs42l81_spi_ids,
};
module_spi_driver(cs42l81_spi_driver);

MODULE_AUTHOR("Berkay Kösebay <brkosebay@users.noreply.github.com>");
MODULE_DESCRIPTION("Cirrus Logic CS42L81 codec driver");
MODULE_LICENSE("Dual MIT/GPL");

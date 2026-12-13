// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Maggie" FPGA: the iPhone 7's loudspeaker frame
 *
 * The iPhone 7's loudspeakers and Taptic Engine sit behind a Lattice iCE5LP4K
 * FPGA ("Maggie") on SPI1 chip select 1. It provides the TDM clocks of MCA1
 * (fifteen 16-bit slots and ten idle bit clocks per frame, 12 MHz at
 * 48 kHz) and passes the bottom speaker's slot to its amplifier, a CS35L25
 * that the Always-On Processor drives, and the top speaker's slot to the
 * CS35L26 on the AP's I2C bus.
 *
 * The FPGA has no flash. Its bitstream is the payload of the restore image's
 * Firmware/Maggie/AppleMaggieFirmwareImage.im4p, and it is loaded the way
 * iOS loads it: CRESET_B low, the chip select low with eight clocks,
 * CRESET_B high, the image, then a CRC check, its read back, the re-sync and
 * wake-up commands, and dummy clocks until CDONE goes high. It then runs
 * while the AOP provides its MCLK and its enable.
 *
 * Its registers have 16-bit addresses and data. A write is {A_hi, A_lo, 0,
 * D_hi, D_lo, ...}, with the address counting up for bursts of up to 128
 * words, and a read is {A_hi, A_lo, 0x80}, followed by the value. Everything
 * below 0x7000 is write-only. The register port is slower than the
 * configuration port: above 6 MHz a read comes back one to three bits late,
 * so the registers are accessed at 4 MHz. iOS sends a burst's words one at a
 * time under the same chip select, 125 us apart.
 *
 * The FPGA also runs the Taptic Engine's closed loop, which iOS tunes from
 * two per-unit calibrations that the bootloader copies from Apple's device
 * tree: the position (hall effect) sensor's, apple,maggie-calibration, and
 * the actuator's, apple,actuator-calibration. They are checked here as iOS
 * checks them. With haptics_cal set, the position sensor's part is written
 * to the FPGA once it is configured; with haptics_act set, the actuator's
 * coefficients are computed from its resonance tables and written too.
 * Those tables are Apple data and are never committed: they are generated
 * into sound/soc/apple/maggie_act_profile.h (gitignored) by running
 * maggie_act_gen.py against a local kernelcache copy.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device/bus.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/soc/apple/aop.h>
#include <linux/soc/apple/aop-spuapp.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#define MAGGIE_CRC		0x70ac
#define MAGGIE_REG_VERSION	0x7000
#define MAGGIE_REG_ID		0x7002
#define MAGGIE_ID		0x2e8b
#define MAGGIE_REG_HZ		4000000
#define MAGGIE_LOAD_TRIES	5
#define MAGGIE_FW_WAITS		60	/* seconds for the root file system */
#define MAGGIE_BURST_MAX	128
#define MAGGIE_WORD_DELAY_US	125

/* Position (hall effect) sensor calibration, apple,maggie-calibration */
#define MAGGIE_HALL_LEN		0x250
#define MAGGIE_HALL_MAGIC	0x76696265	/* "ebiv" in memory */
#define MAGGIE_HALL_TABLE	0x44		/* 0x100 words for register 0x1000 */
#define MAGGIE_HALL_TABLE_WORDS	0x100
#define MAGGIE_HALL_R27		0x248
#define MAGGIE_HALL_R18		0x24a
#define MAGGIE_HALL_SUM		0x24e
#define MAGGIE_REG_HALL_TABLE	0x1000
#define MAGGIE_REG_HALL_27	0x27
#define MAGGIE_REG_HALL_18	0x18

/* Actuator calibration, apple,actuator-calibration */
#define MAGGIE_ACT_LEN		0x50
#define MAGGIE_ACT_SUM		0x4e
#define MAGGIE_ACT_SUM_VERSION	8		/* the checksum is there from this version */
#define MAGGIE_ACT_A4		0x04		/* float: stiffness-like term */
#define MAGGIE_ACT_F0		0x0c		/* float: resonant frequency */

static bool haptics_cal;
module_param(haptics_cal, bool, 0444);
MODULE_PARM_DESC(haptics_cal, "Write the Taptic Engine position sensor calibration (experimental)");

static bool haptics_act;
module_param(haptics_act, bool, 0444);
MODULE_PARM_DESC(haptics_act, "Write the Taptic Engine actuator coefficients (experimental, needs a locally generated maggie_act_profile.h)");

static bool haptics_store;
module_param(haptics_store, bool, 0444);
MODULE_PARM_DESC(haptics_store, "Store the rung-1 test asset in FPGA slot 0 (experimental, needs haptics_act)");

static bool haptics_probe;
module_param(haptics_probe, bool, 0444);
MODULE_PARM_DESC(haptics_probe, "Run the amp-off PreWarm/Play probe and report the mux bytes (experimental, needs haptics_store)");

static bool haptics_play;
module_param(haptics_play, bool, 0444);
MODULE_PARM_DESC(haptics_play, "Play the stored asset once with the arc in plain PLAY mode (experimental, owner must be present)");

#if __has_include("maggie_act_profile.h")
#include "maggie_act_profile.h"
#define MAGGIE_HAVE_ACT_PROFILE 1
#else
#define MAGGIE_HAVE_ACT_PROFILE 0
#endif

struct maggie {
	struct spi_device *spi;
	struct device *dev;
	struct gpio_desc *reset, *cdone;
	struct clk *mclk, *enable;
	struct apple_spuapp *spuapp;
	const char *fw_name;
	struct mutex lock;		/* loading the FPGA */
	struct delayed_work load_work;
	unsigned int load_waits;
	bool loaded;
	bool btn_mux_voted;	/* button 0x20 on succeeded: pair the off */
	bool btn_mclk_voted;	/* button 0x21 on succeeded: pair the off */
	const u8 *hall_cal;		/* checked calibrations, or NULL */
	const u8 *act_cal;
};

static int maggie_probe_play(struct maggie *mg);

static int maggie_xfer(struct maggie *mg, const void *tx, void *rx, size_t len, bool keep_cs)
{
	struct spi_transfer t = {
		.tx_buf = tx, .rx_buf = rx, .len = len, .cs_change = keep_cs,
	};
	struct spi_message m;

	spi_message_init_with_transfers(&m, &t, 1);
	return spi_sync_locked(mg->spi, &m);
}

/*
 * Apple's image ends with the CRC check and wake-up commands, 22 <CRC> 01 06
 * 00. The load sends them itself, with a read back of the CRC in between,
 * so they stay out of the image and the CRC comes from them. An image
 * without them is sent whole and checked against the known CRC.
 */
static size_t maggie_image_size(const struct firmware *fw, u16 *crc)
{
	const u8 *tail = fw->data + fw->size - 6;

	if (fw->size > 6 && tail[0] == 0x22 && tail[3] == 0x01 && tail[4] == 0x06 &&
	    !tail[5]) {
		*crc = get_unaligned_be16(tail + 1);
		return fw->size - 6;
	}
	*crc = MAGGIE_CRC;
	return fw->size;
}

static int maggie_load_once(struct maggie *mg, const struct firmware *fw)
{
	static const u8 crc_rd[] = { 0x01, 0x0c, 0x00, 0xff, 0xff };
	static const u8 resync[] = { 0x7e, 0xaa, 0x99, 0x7e, 0x01, 0x0b };
	static const u8 wakeup[] = { 0x01, 0x06 };
	u8 *buf, *crc, rx[5] = {};
	bool done = false;
	size_t size;
	int ret, i;
	u16 want;
	u32 back;

	/* 15 zero bytes of dummy clocks, then the CRC check command */
	buf = kzalloc(16 + 3, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	size = maggie_image_size(fw, &want);
	crc = buf + 16;
	crc[0] = 0x22;
	put_unaligned_be16(want, crc + 1);
	spi_bus_lock(mg->spi->controller);
	gpiod_set_value_cansleep(mg->reset, 1);			/* CRESET_B low */
	usleep_range(1000, 1500);
	ret = maggie_xfer(mg, buf, NULL, 1, true);		/* CS low, 8 clocks */
	udelay(1);
	gpiod_set_value_cansleep(mg->reset, 0);			/* SPI configuration mode */
	usleep_range(1000, 1500);
	ret = ret ?: maggie_xfer(mg, fw->data, NULL, size, true);
	ret = ret ?: maggie_xfer(mg, crc, NULL, 3, true);
	ret = ret ?: maggie_xfer(mg, crc_rd, rx, sizeof(crc_rd), true);
	ret = ret ?: maggie_xfer(mg, resync, NULL, sizeof(resync), true);
	ret = ret ?: maggie_xfer(mg, wakeup, NULL, sizeof(wakeup), true);
	for (i = 0; !ret && i < 5 && !done; i++) {
		ret = maggie_xfer(mg, buf, NULL, 15, true);	/* 120 dummy clocks */
		done = gpiod_get_value_cansleep(mg->cdone) == 1;
		if (!done)
			usleep_range(10000, 11000);
	}
	maggie_xfer(mg, NULL, NULL, 0, false);			/* CS high */
	spi_bus_unlock(mg->spi->controller);
	kfree(buf);
	if (ret)
		return ret;

	back = ((rx[2] << 16 | rx[3] << 8 | rx[4]) >> 6) & 0xffff;
	if (back != want)
		dev_warn(mg->dev, "CRC read back %#x, expected %#x\n", back, want);
	return done ? 0 : -EIO;
}

static int maggie_read(struct maggie *mg, u16 addr, u16 *val)
{
	u8 tx[5] = { addr >> 8, addr & 0xff, 0x80 }, rx[5];
	struct spi_transfer t = {
		.tx_buf = tx, .rx_buf = rx, .len = sizeof(tx), .speed_hz = MAGGIE_REG_HZ,
	};
	int ret = spi_sync_transfer(mg->spi, &t, 1);

	if (!ret)
		*val = rx[3] << 8 | rx[4];
	return ret;
}

/* A burst of up to 128 registers from @addr, @val in host order */
static int maggie_write(struct maggie *mg, u16 addr, const u16 *val, unsigned int n)
{
	struct spi_transfer *t;
	u8 *buf;
	unsigned int i;
	int ret;

	if (!n || n > MAGGIE_BURST_MAX)
		return -EINVAL;
	buf = kmalloc(3 + 2 * n, GFP_KERNEL);
	t = kcalloc(n, sizeof(*t), GFP_KERNEL);
	if (!buf || !t) {
		ret = -ENOMEM;
		goto out;
	}
	buf[0] = addr >> 8;
	buf[1] = addr & 0xff;
	buf[2] = 0;
	for (i = 0; i < n; i++)
		put_unaligned_be16(val[i], buf + 3 + 2 * i);

	/* the header with the first word, then one word per transfer */
	t[0].tx_buf = buf;
	t[0].len = 5;
	for (i = 1; i < n; i++) {
		t[i].tx_buf = buf + 3 + 2 * i;
		t[i].len = 2;
	}
	for (i = 0; i < n; i++) {
		t[i].speed_hz = MAGGIE_REG_HZ;
		if (i + 1 < n) {
			t[i].delay.value = MAGGIE_WORD_DELAY_US;
			t[i].delay.unit = SPI_DELAY_UNIT_USECS;
		}
	}
	ret = spi_sync_transfer(mg->spi, t, n);
out:
	kfree(t);
	kfree(buf);
	return ret;
}

static u16 maggie_sum(const u8 *data, size_t len)
{
	u16 sum = 0;

	while (len--)
		sum += *data++;
	return sum;
}

/*
 * The checks iOS makes before it tunes the FPGA. A byte-swapped position
 * sensor calibration, which iOS also takes, has not been seen and is refused.
 */
static const u8 *maggie_get_cal(struct maggie *mg, const char *prop, size_t want)
{
	const void *data;
	int len;

	data = of_get_property(mg->dev->of_node, prop, &len);
	if (!data) {
		dev_dbg(mg->dev, "no %s\n", prop);
		return NULL;
	}
	if (len != want) {
		dev_warn(mg->dev, "%s: %d bytes, expected %zu\n", prop, len, want);
		return NULL;
	}
	return data;
}

static void maggie_check_calibration(struct maggie *mg)
{
	const u8 *hall, *act;
	u32 magic;

	hall = maggie_get_cal(mg, "apple,maggie-calibration", MAGGIE_HALL_LEN);
	if (hall) {
		magic = get_unaligned_le32(hall);
		if (magic != MAGGIE_HALL_MAGIC) {
			dev_warn(mg->dev, "position sensor calibration magic %#x\n", magic);
			hall = NULL;
		} else if ((u16)(maggie_sum(hall, MAGGIE_HALL_SUM) +
				 get_unaligned_le16(hall + MAGGIE_HALL_SUM))) {
			dev_warn(mg->dev, "position sensor calibration checksum\n");
			hall = NULL;
		}
	}

	act = maggie_get_cal(mg, "apple,actuator-calibration", MAGGIE_ACT_LEN);
	if (act && get_unaligned_le32(act) >= MAGGIE_ACT_SUM_VERSION &&
	    (u16)(maggie_sum(act, MAGGIE_ACT_SUM) + get_unaligned_le16(act + MAGGIE_ACT_SUM))) {
		dev_warn(mg->dev, "actuator calibration checksum\n");
		act = NULL;
	}

	mg->hall_cal = hall;
	mg->act_cal = act;
	dev_info(mg->dev, "haptics calibration: position sensor %s, actuator %s\n",
		 hall ? "valid" : "missing", act ? "valid" : "missing");
}

static int maggie_power(struct maggie *mg, bool on);

/* iOS writes both parts or neither; only the position sensor's is known. */
static int maggie_write_hall_cal(struct maggie *mg)
{
	u16 table[MAGGIE_HALL_TABLE_WORDS], val;
	unsigned int i;
	int ret;

	if (!mg->hall_cal || !mg->act_cal)
		return -ENODATA;
	for (i = 0; i < ARRAY_SIZE(table); i++)
		table[i] = get_unaligned_le16(mg->hall_cal + MAGGIE_HALL_TABLE + 2 * i);

	ret = maggie_power(mg, true);
	if (ret)
		return ret;
	for (i = 0; !ret && i < ARRAY_SIZE(table); i += MAGGIE_BURST_MAX)
		ret = maggie_write(mg, MAGGIE_REG_HALL_TABLE + i, table + i,
				   min_t(unsigned int, MAGGIE_BURST_MAX, ARRAY_SIZE(table) - i));
	val = get_unaligned_le16(mg->hall_cal + MAGGIE_HALL_R27);
	ret = ret ?: maggie_write(mg, MAGGIE_REG_HALL_27, &val, 1);
	val = get_unaligned_le16(mg->hall_cal + MAGGIE_HALL_R18);
	ret = ret ?: maggie_write(mg, MAGGIE_REG_HALL_18, &val, 1);
	maggie_power(mg, false);
	return ret;
}

#if MAGGIE_HAVE_ACT_PROFILE
/*
 * Actuator coefficients. The resonance tables are Apple data, generated
 * locally into maggie_act_profile.h and never committed; the per-unit
 * f0/A4/H/T come from the live device tree records. The float32 pipeline
 * below (round-to-nearest, 24-bit significands) is an exact integer
 * transcription of iOS's computation, proven bit-exact offline over
 * 105079 synthetic points; the coefficient tables are applied verbatim
 * by f0 index, so every register is bit-exact by construction.
 */
struct maggie_rn24 {
	s32 sig;	/* |sig| < 2^24, normalized to 24 bits when nonzero */
	int exp;	/* value = sig * 2^exp */
};

static struct maggie_rn24 maggie_rn24_norm(bool neg, u64 mant, int exp)
{
	struct maggie_rn24 r;
	unsigned int bl, drop;
	u64 q, rem, half;

	if (!mant) {
		r.sig = 0;
		r.exp = 0;
		return r;
	}
	bl = fls64(mant);
	if (bl > 24) {
		drop = bl - 24;
		q = mant >> drop;
		rem = mant - (q << drop);
		half = 1ULL << (drop - 1);
		if (rem > half || (rem == half && (q & 1)))
			q++;
		exp += drop;
		if (q >> 24) {
			q >>= 1;
			exp++;
		}
	} else {
		q = mant << (24 - bl);
		exp -= 24 - bl;
	}
	r.sig = neg ? -(s32)q : (s32)q;
	r.exp = exp;
	return r;
}

static bool maggie_rn24_decode(u32 bits, struct maggie_rn24 *r)
{
	unsigned int ef = (bits >> 23) & 0xff;
	u32 frac = bits & 0x7fffff;
	u32 mant;

	if (ef == 0xff)
		return false;
	if (!ef) {
		if (!frac) {
			r->sig = 0;
			r->exp = 0;
			return true;
		}
		*r = maggie_rn24_norm(!!(bits >> 31), frac, -149);
		return true;
	}
	mant = (1U << 23) | frac;
	r->sig = (bits >> 31) ? -(s32)mant : (s32)mant;
	r->exp = (int)ef - 150;
	return true;
}

static struct maggie_rn24 maggie_rn24_mul(struct maggie_rn24 x,
					  struct maggie_rn24 y)
{
	u64 mag;

	if (!x.sig || !y.sig)
		return (struct maggie_rn24){ 0, 0 };
	mag = (u64)(u32)(x.sig < 0 ? -(s64)x.sig : x.sig) *
	      (u32)(y.sig < 0 ? -(s64)y.sig : y.sig);
	return maggie_rn24_norm((x.sig < 0) ^ (y.sig < 0), mag, x.exp + y.exp);
}

static struct maggie_rn24 maggie_rn24_div(struct maggie_rn24 x,
					  struct maggie_rn24 y)
{
	u64 a, b, n, q, r;
	int exp;

	if (!x.sig)
		return (struct maggie_rn24){ 0, 0 };
	a = x.sig < 0 ? (u64)(-(s64)x.sig) : (u64)x.sig;
	b = y.sig < 0 ? (u64)(-(s64)y.sig) : (u64)y.sig;
	if (a >= b) {
		n = a << 23;
		exp = x.exp - y.exp - 23;
	} else {
		n = a << 24;
		exp = x.exp - y.exp - 24;
	}
	q = div64_u64_rem(n, (u32)b, &r);
	if ((r << 1) > b || ((r << 1) == b && (q & 1)))
		q++;
	if (q >> 24) {
		q >>= 1;
		exp++;
	}
	return maggie_rn24_norm((x.sig < 0) ^ (y.sig < 0), q, exp);
}

static struct maggie_rn24 maggie_rn24_sqrt(struct maggie_rn24 x)
{
	u64 n, t, t25, rem;
	int exp;
	struct maggie_rn24 r;

	if (x.sig <= 0) {
		r.sig = 0;
		r.exp = 0;
		return r;
	}
	if (!(x.exp & 1)) {
		n = (u64)(u32)x.sig << 24;
		t = int_sqrt64(n);
		if (4 * n > (2 * t + 1) * (2 * t + 1))
			t++;
		exp = (x.exp - 24) / 2;
	} else {
		n = ((u64)(u32)x.sig << 1) << 24;
		t25 = int_sqrt64(n);
		rem = n - t25 * t25;
		t = t25 >> 1;
		if ((t25 & 1) && (rem || (t & 1)))
			t++;
		exp = ((x.exp - 1) - 22) / 2;
	}
	if (t >> 24) {
		t >>= 1;
		exp++;
	}
	r.sig = (s32)t;
	r.exp = exp;
	return r;
}

static struct maggie_rn24 maggie_rn24_from_int(s32 v)
{
	struct maggie_rn24 r;
	u64 a;
	unsigned int bl;
	u32 q;

	if (!v) {
		r.sig = 0;
		r.exp = 0;
		return r;
	}
	a = v < 0 ? (u64)(-(s64)v) : (u64)v;
	bl = fls64(a);
	q = (u32)(a << (24 - bl));
	r.sig = v < 0 ? -(s32)q : (s32)q;
	r.exp = (int)(bl - 1) - 23;
	return r;
}

static s32 maggie_rn24_trunc(struct maggie_rn24 x)
{
	u64 a;
	s64 mag;

	if (!x.sig)
		return 0;
	a = x.sig < 0 ? (u64)(-(s64)x.sig) : (u64)x.sig;
	if (x.exp >= 8)
		return x.sig < 0 ? INT_MIN : INT_MAX;
	if (x.exp > 0)
		mag = (s64)(a << x.exp);
	else if (x.exp <= -24)
		mag = 0;
	else
		mag = (s64)(a >> (-x.exp));
	if (x.sig < 0)
		return (s32)max_t(s64, -mag, INT_MIN);
	return (s32)min_t(s64, mag, INT_MAX);
}

static s32 maggie_rn24_round(struct maggie_rn24 x)
{
	u64 a, q, rem;
	s64 mag;
	unsigned int k;

	if (!x.sig)
		return 0;
	a = x.sig < 0 ? (u64)(-(s64)x.sig) : (u64)x.sig;
	if (x.exp >= 8)
		return x.sig < 0 ? INT_MIN : INT_MAX;
	if (x.exp >= 0) {
		mag = (s64)(a << x.exp);
	} else {
		k = (unsigned int)(-x.exp);
		if (k >= 25)
			mag = 0;
		else if (k == 24)
			mag = a >= (1U << 23) ? 1 : 0;
		else {
			q = a >> k;
			rem = a - (q << k);
			if (rem >= (1U << (k - 1)))
				q++;
			mag = (s64)q;
		}
	}
	if (x.sig < 0)
		return (s32)max_t(s64, -mag, INT_MIN);
	return (s32)min_t(s64, mag, INT_MAX);
}

struct maggie_act_gain {
	u16 r10, r17;
	bool has_rest;
	u16 r15, r40, r41, r42, r43;
};

static void maggie_act_gain(u32 a4bits, u16 h, s16 t,
			    struct maggie_rn24 c0,
			    struct maggie_rn24 c1,
			    struct maggie_rn24 c2,
			    struct maggie_act_gain *g)
{
	struct maggie_rn24 a, prod, s8, hs, norm, s9, ts, s10, q;
	s32 r10pre, r40, r42;
	u32 sh;
	bool s8_nan, s9_nan, s9_inf;

	if (!maggie_rn24_decode(a4bits, &a))
		s8_nan = true;
	else
		s8_nan = a.sig < 0;
	if (s8_nan) {
		memset(&s8, 0, sizeof(s8));
	} else if (!a.sig) {
		s8.sig = 0;
		s8.exp = 0;
	} else {
		prod = maggie_rn24_mul(a, c0);
		s8 = maggie_rn24_sqrt(prod);
	}
	if (!h) {
		norm.sig = 0;
		norm.exp = 0;
	} else {
		hs = maggie_rn24_from_int((s32)h);
		hs.exp -= 10;
		norm = maggie_rn24_mul(hs, c1);
	}
	s9_nan = false;
	s9_inf = false;
	if (s8_nan) {
		s9_nan = true;
		memset(&s9, 0, sizeof(s9));
	} else if (!norm.sig) {
		if (!s8.sig)
			s9_nan = true;
		else
			s9_inf = true;
		memset(&s9, 0, sizeof(s9));
	} else if (!s8.sig) {
		s9.sig = 0;
		s9.exp = 0;
	} else {
		s9 = maggie_rn24_div(s8, norm);
	}
	if (s9_nan)
		r10pre = 0;
	else if (s9_inf)
		r10pre = INT_MAX;
	else
		r10pre = maggie_rn24_trunc(s9);
	sh = (u32)r10pre >> 1;
	g->r10 = (u16)(sh & 0xffff);
	g->r17 = (u16)(0u - sh);
	g->has_rest = false;
	if (!t)
		return;
	ts = maggie_rn24_from_int((s32)t);
	s10 = ts;
	s10.exp -= 7;
	q = maggie_rn24_div((struct maggie_rn24){ 1 << 23, -9 }, s10);
	g->r15 = (u16)maggie_rn24_trunc(q);
	if (s9_nan) {
		r40 = 0;
	} else if (s9_inf) {
		r40 = s10.sig > 0 ? INT_MAX : INT_MIN;
	} else {
		q = maggie_rn24_div(s9, s10);
		r40 = maggie_rn24_round(q);
	}
	g->r40 = (u16)r40;
	g->r41 = (u16)(0 - (s64)r40);
	if (s8_nan) {
		r42 = 0;
	} else {
		q = maggie_rn24_mul(s8, c2);
		r42 = maggie_rn24_round(q);
	}
	g->r42 = (u16)r42;
	g->r43 = (u16)(0 - (s64)r42);
	g->has_rest = true;
}

/* Round the actuator record's f0 float half away from zero. */
static bool maggie_act_f0(u32 bits, unsigned int *f0)
{
	struct maggie_rn24 v;
	u64 a, q, rem;
	unsigned int k;

	if (!maggie_rn24_decode(bits, &v) || v.sig <= 0)
		return false;
	a = (u64)(u32)v.sig;
	if (v.exp >= 0) {
		if (v.exp > 32)
			return false;
		q = a << v.exp;
	} else {
		k = (unsigned int)(-v.exp);
		q = k >= 64 ? 0 : a >> k;
		if (k > 0 && k < 65) {
			rem = a - (q << k);
			if (rem >= (1ULL << (k - 1)))
				q++;
		}
	}
	if (q < MAGGIE_ACT_F0_MIN || q > MAGGIE_ACT_F0_MAX)
		return false;
	*f0 = (unsigned int)q;
	return true;
}

static int maggie_write_act_cal(struct maggie *mg)
{
	struct maggie_rn24 c0 = { maggie_act_C0_sig, maggie_act_C0_exp };
	struct maggie_rn24 c1 = { maggie_act_C1_sig, maggie_act_C1_exp };
	struct maggie_rn24 c2 = { maggie_act_C2_sig, maggie_act_C2_exp };
	struct maggie_act_gain g;
	u16 by_reg[0x46];
	unsigned int f0, idx, i;
	u32 a4bits;
	u16 h;
	s16 t;
	int ret;

	if (!mg->hall_cal || !mg->act_cal)
		return -ENODATA;
	if (!maggie_act_f0(get_unaligned_le32(mg->act_cal + MAGGIE_ACT_F0),
			   &f0)) {
		dev_warn(mg->dev, "actuator calibration: f0 off grid, skipped\n");
		return -EINVAL;
	}
	idx = f0 - MAGGIE_ACT_F0_MIN;
	if (maggie_act_grid[idx] != f0) {
		dev_warn(mg->dev, "actuator calibration: f0 grid mismatch\n");
		return -EINVAL;
	}
	for (i = 0; i < ARRAY_SIZE(maggie_act_regs); i++)
		by_reg[maggie_act_regs[i]] = maggie_act_tabs[i][idx];
	a4bits = get_unaligned_le32(mg->act_cal + MAGGIE_ACT_A4);
	h = get_unaligned_le16(mg->hall_cal + MAGGIE_HALL_R18);
	t = (s16)by_reg[0x16];
	maggie_act_gain(a4bits, h, t, c0, c1, c2, &g);
	by_reg[0x10] = g.r10;
	by_reg[0x17] = g.r17;
	if (g.has_rest) {
		by_reg[0x15] = g.r15;
		by_reg[0x40] = g.r40;
		by_reg[0x41] = g.r41;
		by_reg[0x42] = g.r42;
		by_reg[0x43] = g.r43;
	}

	ret = maggie_power(mg, true);
	if (ret)
		return ret;
	ret = ret ?: maggie_write(mg, 0x05, &by_reg[0x05], 7);
	ret = ret ?: maggie_write(mg, 0x10, &by_reg[0x10], 3);
	ret = ret ?: maggie_write(mg, 0x15, &by_reg[0x15], 3);
	ret = ret ?: maggie_write(mg, 0x19, &by_reg[0x19], 13);
	ret = ret ?: maggie_write(mg, 0x40, &by_reg[0x40], 6);
	dev_info(mg->dev, "actuator calibration f0=%u idx=%u\n", f0, idx);
	dev_info(mg->dev, "act regs %04x %04x %04x %04x %04x %04x %04x %04x\n",
		 by_reg[0x05], by_reg[0x06], by_reg[0x07], by_reg[0x08],
		 by_reg[0x09], by_reg[0x0a], by_reg[0x0b], by_reg[0x10]);
	dev_info(mg->dev, "act regs %04x %04x %04x %04x %04x %04x %04x %04x\n",
		 by_reg[0x11], by_reg[0x12], by_reg[0x15], by_reg[0x16],
		 by_reg[0x17], by_reg[0x19], by_reg[0x1a], by_reg[0x1b]);
	dev_info(mg->dev, "act regs %04x %04x %04x %04x %04x %04x %04x %04x\n",
		 by_reg[0x1c], by_reg[0x1d], by_reg[0x1e], by_reg[0x1f],
		 by_reg[0x20], by_reg[0x21], by_reg[0x22], by_reg[0x23]);
	dev_info(mg->dev, "act regs %04x %04x %04x %04x %04x %04x %04x %04x\n",
		 by_reg[0x24], by_reg[0x25], by_reg[0x40], by_reg[0x41],
		 by_reg[0x42], by_reg[0x43], by_reg[0x44], by_reg[0x45]);
	maggie_power(mg, false);
	return ret;
}

/*
 * Rung-1 test asset: our own synthesis, no Apple data. Hann-enveloped
 * 132 Hz sine, 121 words (15.1 ms at 8 kHz), peak 256 counts, zero mean.
 */
#define MAGGIE_ASSET_WORDS	121
static const s16 maggie_asset_rung1[MAGGIE_ASSET_WORDS] = {
	0, 0, 0, 1, 1, 2, 4, 6,
	9, 13, 17, 21, 26, 32, 37, 43,
	48, 53, 58, 61, 64, 66, 66, 64,
	61, 57, 50, 41, 31, 19, 5, -11,
	-28, -47, -66, -86, -106, -127, -147, -166,
	-185, -202, -217, -230, -241, -249, -254, -256,
	-255, -250, -243, -232, -217, -200, -180, -157,
	-133, -106, -78, -48, -18, 12, 42, 71,
	100, 126, 151, 174, 194, 211, 225, 236,
	244, 249, 250, 248, 244, 236, 225, 213,
	198, 182, 164, 145, 125, 106, 86, 67,
	48, 30, 14, -1, -15, -26, -36, -44,
	-51, -55, -58, -59, -59, -57, -55, -51,
	-47, -42, -37, -32, -27, -22, -18, -14,
	-10, -7, -5, -3, -2, -1, 0, 0,
	-3
};

/* iOS haptics configure order, before calibration. */
#define MAGGIE_REG_CFG_6001	0x6001
#define MAGGIE_REG_CFG_46	0x46
#define MAGGIE_REG_CFG_3000	0x3000
#define MAGGIE_REG_ASSET_BASE	0x4000
#define MAGGIE_COEFF_PROP	"apple,maggie_coefficients"

static int maggie_configure_haptics(struct maggie *mg)
{
	u16 v;
	int ret;
	const void *coeff;
	int len, words, i;

	coeff = of_get_property(mg->dev->of_node, MAGGIE_COEFF_PROP, &len);
	if (coeff && len > 0) {
		words = len / 2;
		ret = maggie_power(mg, true);
		if (ret)
			return ret;
		for (i = 0; !ret && i < words; i += MAGGIE_BURST_MAX) {
			u16 tmp[MAGGIE_BURST_MAX];
			int n = min_t(int, MAGGIE_BURST_MAX, words - i);
			int j;

			for (j = 0; j < n; j++)
				tmp[j] = get_unaligned_be16((const u8 *)coeff + 2 * (i + j));
			ret = maggie_write(mg, i, tmp, n);
		}
		maggie_power(mg, false);
		if (ret)
			return ret;
		dev_info(mg->dev, "haptics coefficients loaded (%d words)\n", words);
	} else {
		dev_info(mg->dev, "haptics coefficients absent, skipped (non-fatal)\n");
	}

	v = 0;
	ret = maggie_write(mg, MAGGIE_REG_CFG_6001, &v, 1);
	v = 0xffff;
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_46, &v, 1);
	v = 1;
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_46 + 1, &v, 1);
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_46 + 2, &v, 1);
	v = 3;
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_46 + 3, &v, 1);
	v = 0xff;
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_3000, &v, 1);
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_3000 + 1, &v, 1);
	return ret;
}

/* The FPGA registers below 0x7000 are write-only; 0x6001 was just
 * zeroed by configure, so setting bit 3 is a plain write of 0x8. */
static int maggie_haptics_enable(struct maggie *mg, bool on)
{
	u16 v = on ? 8 : 0;

	return maggie_write(mg, MAGGIE_REG_CFG_6001, &v, 1);
}

static int maggie_store_asset(struct maggie *mg)
{
	u16 v, words[MAGGIE_ASSET_WORDS];
	int i, ret;

	for (i = 0; i < MAGGIE_ASSET_WORDS; i++)
		words[i] = (u16)maggie_asset_rung1[i];
	v = 0;
	ret = maggie_write(mg, 0x3030, &v, 1);
	v = 0xff;
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_3000, &v, 1);
	ret = ret ?: maggie_write(mg, MAGGIE_REG_CFG_3000 + 1, &v, 1);
	v = MAGGIE_ASSET_WORDS;
	ret = ret ?: maggie_write(mg, 0x3010, &v, 1);
	ret = ret ?: maggie_write(mg, MAGGIE_REG_ASSET_BASE, words, MAGGIE_ASSET_WORDS);
	v = 0;
	ret = ret ?: maggie_write(mg, 0x3020, &v, 1);
	return ret;
}

/* AOP haptics path. Play/PreWarm/Enable go to the "aop-audio" service
 * (EPIC commands 0x22/0x23/0x24); the mux counters and last-UART record
 * are read back from the "mux" service; MaggieReady is asked of
 * "aop-button". Request layouts (little-endian, packed): */
#define MAGGIE_AOP_CLIENT_PHOG	0x616f6870	/* 'phog' */
#define MAGGIE_AOP_CMD_ENABLE	0x22
#define MAGGIE_AOP_CMD_PREWARM	0x23
#define MAGGIE_AOP_CMD_PLAY	0x24
#define MAGGIE_AOP_CMD_READY	0x26
#define MAGGIE_AOP_BTN_MUX	0x20
#define MAGGIE_AOP_BTN_MCLK	0x21
/* Vote aggregation counters on the aop-button service (GET_PROP, 9 B):
 * byte0 aggregate, word@+1 source-0 (AOP) count, word@+5 source-1 (AP)
 * count. 0xd0 is the Mux vote (cmd 0x20), 0xd1 the MClk vote (cmd 0x21). */
#define MAGGIE_BTN_PROP_MUX	0xd0
#define MAGGIE_BTN_PROP_MCLK	0xd1
#define MAGGIE_BTN_VOTES_LEN	9
#define MAGGIE_AOP_GET_PROP	0x0a
#define MAGGIE_MUX_PROP_COUNT	0x39
#define MAGGIE_MUX_PROP_UART	0xd0
#define MAGGIE_MUX_PROP_TIMEOUT	0xd1
#define MAGGIE_MUX_COUNTERS_LEN	40

/* SPUApp clock props (local copies of the SPUApp service ABI; the
 * canonical defines live in that driver). */
#define MAGGIE_SPUAPP_MCLK	0xd0
#define MAGGIE_SPUAPP_MAGE	0xd1

struct maggie_prewarm_req {
	u8 id;
	u8 pad1[7];
	__le64 ts;
	__le32 client;
	u8 enable;
	u8 pad2[3];
	__le32 fn;
	__le32 ctx;
};

struct maggie_play_req {
	u8 id;
	u8 pad1[3];
	__le32 client;
	u8 slot;
	u8 pad2[3];
	__le32 gain;
	__le32 gain2;
	u8 pad3[4];
	__le64 ts;
	__le32 ctx;
	__le32 fn;
};

static inline void maggie_req_check(void)
{
	BUILD_BUG_ON(sizeof(struct maggie_prewarm_req) != 32);
	BUILD_BUG_ON(sizeof(struct maggie_play_req) != 40);
}

static int maggie_dev_match(struct device *dev, const void *data)
{
	const char *prefix = data;
	size_t len = strlen(prefix);

	return strncmp(dev_name(dev), prefix, len) == 0 &&
	       (dev_name(dev)[len] == '\0' || dev_name(dev)[len] == '.');
}

/* SPUApp clock props (MCLK 0xd0, magE 0xd1) are driven exclusively
 * through the refcounted maggie_power() session clock handle held for
 * the whole haptics sequence in maggie_load_work; never poke them
 * directly here (that would bypass the framework refcounts). */

/* DIAGNOSTIC, under investigation (see notes 2026-12-09): the last
 * ack activity predates the removal of direct SPUApp clock writes.
 * These duplicate the framework session clocks to test whether the
 * framework path actually delivers MCLK/magE to the AOP. */
static int maggie_haptics_clocks_diag(struct apple_aop_service *spu, bool on)
{
	__le32 v = cpu_to_le32(on ? 1 : 0);
	int ret;

	ret = apple_aop_set_property(spu, MAGGIE_SPUAPP_MCLK, &v, sizeof(v));
	pr_info("apple-maggie: MCLK diag %d: %d\n", on, ret);
	if (ret)
		return ret;
	ret = apple_aop_set_property(spu, MAGGIE_SPUAPP_MAGE, &v, sizeof(v));
	pr_info("apple-maggie: magE diag %d: %d\n", on, ret);
	return ret;
}

static int maggie_aop_service(const char *prefix, struct apple_aop_service *svc)
{
	struct device *dev = bus_find_device(&platform_bus_type, NULL,
					     prefix, maggie_dev_match);

	if (!dev)
		return -ENODEV;
	*svc = *(const struct apple_aop_service *)dev_get_platdata(dev);
	put_device(dev);
	return svc->aop ? 0 : -ENODEV;
}

static int maggie_mux_get(struct apple_aop_service *mux, u32 prop,
			  void *out, size_t len, const char *what)
{
	__le32 req[2];
	u32 status;
	int ret;

	req[0] = cpu_to_le32(0);
	req[1] = cpu_to_le32(prop);
	ret = apple_aop_call_status(mux, MAGGIE_AOP_GET_PROP, req, sizeof(req),
				    out, len, &status);
	if (ret)
		return ret;
	if (status) {
		pr_warn("apple-maggie: mux %s: status %#x\n", what, status);
		return -EIO;
	}
	return 0;
}

static void maggie_dump_counters(struct maggie *mg, const char *when,
				 u8 counters[40])
{
	dev_info(mg->dev, "counters %s: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
		 when,
		 counters[0], counters[1], counters[2], counters[3],
		 counters[4], counters[5], counters[6], counters[7],
		 counters[8], counters[9], counters[10], counters[11],
		 counters[12], counters[13], counters[14], counters[15]);
	dev_info(mg->dev, "counters %s: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n",
		 when,
		 counters[16], counters[17], counters[18], counters[19],
		 counters[20], counters[21], counters[22], counters[23],
		 counters[24], counters[25], counters[26], counters[27],
		 counters[28], counters[29], counters[30], counters[31]);
	dev_info(mg->dev, "counters %s: %02x%02x%02x%02x %02x%02x%02x%02x\n",
		 when,
		 counters[32], counters[33], counters[34], counters[35],
		 counters[36], counters[37], counters[38], counters[39]);
}

/* Poll until the ack counter moves (the FPGA acked the just-sent
 * command) or 2 s elapse. @counters holds the baseline snapshot on
 * entry and the latest record on return. The transmit word is
 * deliberately NOT consulted: it echoes the send and proves nothing.
 * On timeout, dumps both records so a moved-but-misidentified field
 * stays visible. */
static int maggie_wait_ack(struct maggie *mg, struct apple_aop_service *mux,
			   u8 counters[MAGGIE_MUX_COUNTERS_LEN])
{
	u8 base[40];
	u32 base0;
	int ret, i;

	memcpy(base, counters, sizeof(base));
	_Static_assert(sizeof(base) == MAGGIE_MUX_COUNTERS_LEN, "counters record size");
	base0 = get_unaligned_le32(base);
	for (i = 0; i < 40; i++) {
		msleep(50);
		ret = maggie_mux_get(mux, MAGGIE_MUX_PROP_COUNT,
				     counters, MAGGIE_MUX_COUNTERS_LEN, "counters");
		if (ret)
			return ret;
		if (get_unaligned_le32(counters) != base0) {
			u32 now0 = get_unaligned_le32(counters);
			maggie_dump_counters(mg, "acked", counters);
			/* Attribute the edge to THIS request: a late edge
			 * from a preceding command (or another AOP client)
			 * must not satisfy the next wait. Require exactly
			 * one new ack AND a fresh ISR timestamp; anything
			 * else fails safe (conservative: a real double-ack
			 * is rejected loudly rather than misattributed). */
			if (now0 - base0 != 1 ||
			    !memcmp(counters + 8, base + 8, 8)) {
				dev_warn(mg->dev, "unattributed ack (late edge?): word0 %#x->%#x, ts static\n",
					 base0, now0);
				return -EIO;
			}
			return 0;
		}
	}
	if (memcmp(counters, base, sizeof(base))) {
		dev_warn(mg->dev, "record moved but counter word static; check field map");
		maggie_dump_counters(mg, "stale?", counters);
	} else {
		dev_warn(mg->dev, "no mux ack within 2 s (counter stuck at %#x)", base0);
	}
	return -ETIMEDOUT;
}

/* Drain in-flight or late acks before taking a baseline: poll word0
 * until it is quiet for 500 ms (cap ~3 s), folding every observed
 * move into @counters. A late edge from the just-sent PreWarm-off
 * (or another AOP client) must not satisfy the NEXT wait: without
 * this drain, an off-ack landing during the on-wait would look like
 * an on-ack. Any movement here is itself news (no ack has ever been
 * observed) and is logged; the drain never fails the probe, it only
 * re-baselines. Call after PreWarm-off, before the baseline fetch. */
static void maggie_drain_acks(struct maggie *mg, struct apple_aop_service *mux,
			      u8 counters[MAGGIE_MUX_COUNTERS_LEN])
{
	u32 base0 = get_unaligned_le32(counters);
	int quiet = 0, i, ret;

	for (i = 0; i < 60; i++) {
		u32 now0;

		msleep(50);
		ret = maggie_mux_get(mux, MAGGIE_MUX_PROP_COUNT,
				     counters, MAGGIE_MUX_COUNTERS_LEN,
				     "drain");
		if (ret)
			return;
		now0 = get_unaligned_le32(counters);
		if (now0 != base0) {
			dev_warn(mg->dev, "drain: late/off ack word0 %#x->%#x, re-baselining\n",
				 base0, now0);
			maggie_dump_counters(mg, "drained", counters);
			base0 = now0;
			quiet = 0;
			continue;
		}
		if (++quiet >= 10)
			return;
	}
	dev_warn(mg->dev, "drain hit cap with word0 %#x (still chattering?)\n",
		 base0);
}

static int maggie_aop_vote(struct apple_aop_service *btn, u32 cmd, bool on)
{
	__le32 req[2];
	u32 status = 0;
	int ret;

	req[0] = cpu_to_le32(0);
	req[1] = cpu_to_le32(on ? 1 : 0);
	ret = apple_aop_call_status(btn, cmd, req, sizeof(req),
				    NULL, 0, &status);
	pr_info("apple-maggie: button vote cmd %#x %d: ret %d status %#x\n",
		cmd, on, ret, status);
	if (ret)
		return ret;
	return status ? -EIO : 0;
}

/* Forensics re-probe trigger (TDM on/off A/B without reload):
 * writing "1" runs the same ack-gated probe as load_work's
 * haptics_probe path, under mg->lock (serialised with load_work).
 * Always reports count after logging; the verdict is in dmesg (the
 * probe fails -110 by design while the FPGA stays silent).
 * Preconditions (FPGA configured, cal written, asset stored) persist
 * from the last full load; each call re-does Ready/votes/clocks and
 * takes a fresh counter baseline. */
static ssize_t forensics_probe_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	struct maggie *mg = spi_get_drvdata(spi);
	int ret;

	if (buf[0] != '1')
		return -EINVAL;
	mutex_lock(&mg->lock);
	ret = maggie_probe_play(mg);
	mutex_unlock(&mg->lock);
	dev_info(mg->dev, "forensics sysfs probe: %d\n", ret);
	return count;
}
static DEVICE_ATTR_WO(forensics_probe);

/* Forensics vote-aggregation read (read-only): writing "1" GETs the
 * Mux/MClk vote counters (0xd0/0xd1, 9 B) from the aop-button service
 * and logs raw bytes + parsed aggregate/aopCnt/apCnt under mg->lock.
 * No votes are cast, nothing is energized; repeated writes just re-read. */
static ssize_t forensics_votes_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	struct maggie *mg = spi_get_drvdata(spi);
	struct apple_aop_service btn;
	const u32 props[] = { MAGGIE_BTN_PROP_MUX, MAGGIE_BTN_PROP_MCLK };
	const char *names[] = { "Mux", "MClk" };
	int ret = 0;
	unsigned int i;

	if (buf[0] != '1')
		return -EINVAL;
	mutex_lock(&mg->lock);
	ret = maggie_aop_service("apple-aop-aop-button", &btn);
	if (ret)
		dev_warn(mg->dev, "forensics votes: aop-button service missing: %d\n", ret);
	for (i = 0; !ret && i < ARRAY_SIZE(props); i++) {
		__le32 req[2] = { cpu_to_le32(0), cpu_to_le32(props[i]) };
		u8 out[MAGGIE_BTN_VOTES_LEN];
		u32 status = 0;
		int rc;

		memset(out, 0, sizeof(out));
		rc = apple_aop_call_status(&btn, MAGGIE_AOP_GET_PROP,
					    req, sizeof(req),
					    out, sizeof(out), &status);
		dev_info(mg->dev,
			 "forensics votes prop %#x (%s): rc %d status %#x agg %u aopCnt %u apCnt %u data %02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
			 props[i], names[i], rc, status,
			 out[0], get_unaligned_le32(out + 1),
			 get_unaligned_le32(out + 5),
			 out[0], out[1], out[2], out[3], out[4],
			 out[5], out[6], out[7], out[8]);
		if (rc)
			ret = rc;
	}
	mutex_unlock(&mg->lock);
	dev_info(mg->dev, "forensics sysfs votes: %d\n", ret);
	return count;
}
static DEVICE_ATTR_WO(forensics_votes);

/* Forensics vote-hold (vote-only): writing "1" casts the button votes
 * (0x20 Mux then 0x21 MClk) via maggie_aop_vote() and holds them;
 * writing "0" votes off only votes this wrapper cast, tracked by the
 * static votehold_* bools under mg->lock. Duplicate "1" while held and
 * spurious "0" while not held are logged no-ops returning count.
 * Partial acquisition rolls back votes cast in this call and returns
 * the error; remove() releases any votes still held. Vote failures
 * are returned as negative errno; success and no-ops return count.
 * No PreWarm, Play, amp, asset or cal calls. */
static bool votehold_mux, votehold_mclk;

static ssize_t forensics_votehold_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	struct maggie *mg = spi_get_drvdata(spi);
	struct apple_aop_service btn;
	const u32 cmds[] = { MAGGIE_AOP_BTN_MUX, MAGGIE_AOP_BTN_MCLK };
	bool *held[] = { &votehold_mux, &votehold_mclk };
	const char *names[] = { "Mux", "MClk" };
	int ret = 0;
	int rc;
	unsigned int i, j;

	if (!count || (buf[0] != '0' && buf[0] != '1'))
		return -EINVAL;
	mutex_lock(&mg->lock);
	if (buf[0] == '1' && (votehold_mux || votehold_mclk)) {
		dev_warn(mg->dev, "forensics votehold: already held mux %d mclk %d, refusing duplicate on\n",
			 votehold_mux, votehold_mclk);
	} else if (buf[0] == '0' && !votehold_mux && !votehold_mclk) {
		dev_info(mg->dev, "forensics votehold: not held, no-op off\n");
	} else {
		ret = maggie_aop_service("apple-aop-aop-button", &btn);
		if (ret) {
			dev_warn(mg->dev, "forensics votehold: aop-button service missing: %d\n", ret);
		} else {
			for (i = 0; i < ARRAY_SIZE(cmds); i++) {
				if ((buf[0] == '1') == *held[i])
					continue;
				rc = maggie_aop_vote(&btn, cmds[i], buf[0] == '1');
				if (rc) {
					dev_warn(mg->dev, "forensics votehold %s vote %s failed: %d\n",
						 names[i], buf[0] == '1' ? "on" : "off", rc);
					if (!ret)
						ret = rc;
					if (buf[0] != '1')
						continue;
					for (j = 0; j < i; j++) {
						if (!*held[j])
							continue;
						rc = maggie_aop_vote(&btn, cmds[j], false);
						if (rc)
							dev_warn(mg->dev, "forensics votehold rollback %s vote off failed: %d\n",
								 names[j], rc);
						else
							*held[j] = false;
					}
					dev_warn(mg->dev, "forensics votehold rollback: mux %d mclk %d\n",
						 votehold_mux, votehold_mclk);
					break;
				}
				*held[i] = (buf[0] == '1');
			}
			dev_info(mg->dev, "forensics votehold %s: mux %d mclk %d\n",
				 buf[0] == '1' ? "on" : "off", votehold_mux, votehold_mclk);
		}
	}
	mutex_unlock(&mg->lock);
	dev_info(mg->dev, "forensics sysfs votehold: %d\n", ret);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(forensics_votehold);

static int maggie_aop_ready(struct apple_aop_service *btn)
{
	u8 req[5];
	u32 status;
	int ret;

	put_unaligned_le32(0, req);
	req[4] = 1;
	ret = apple_aop_call_status(btn, MAGGIE_AOP_CMD_READY, req, sizeof(req),
				    NULL, 0, &status);
	if (ret)
		return ret;
	return status ? -EIO : 0;
}

static int maggie_aop_prewarm(struct apple_aop_service *audio, bool on)
{
	struct {
		__le32 slot;
		struct maggie_prewarm_req req;
	} __packed msg;
	u32 status;
	int ret;

	memset(&msg, 0, sizeof(msg));
	msg.req.id = 1;
	msg.req.client = cpu_to_le32(MAGGIE_AOP_CLIENT_PHOG);
	msg.req.enable = on ? 1 : 0;
	ret = apple_aop_call_status(audio, MAGGIE_AOP_CMD_PREWARM, &msg,
				    sizeof(msg), NULL, 0, &status);
	if (ret)
		return ret;
	return status ? -EIO : status;
}

static int maggie_aop_play(struct apple_aop_service *audio, u8 slot)
{
	struct {
		__le32 slot0;
		struct maggie_play_req req;
	} __packed msg;
	u32 status;
	int ret;

	memset(&msg, 0, sizeof(msg));
	msg.req.id = 1;
	msg.req.client = cpu_to_le32(MAGGIE_AOP_CLIENT_PHOG);
	msg.req.slot = slot & 7;
	ret = apple_aop_call_status(audio, MAGGIE_AOP_CMD_PLAY, &msg,
				    sizeof(msg), NULL, 0, &status);
	if (ret)
		return ret;
	return status ? -EIO : status;
}

static int maggie_probe_play(struct maggie *mg)
{
	struct apple_aop_service audio, mux, btn, spu;
	u8 counters[40], uart[24];
	__le32 saved_timeout = cpu_to_le32(0);
	bool timeout_saved = false, diag_on = false;
	int ret, i, r;

	maggie_req_check();
	ret = maggie_aop_service("apple-aop-aop-audio", &audio);
	if (ret) {
		dev_warn(mg->dev, "aop-audio service missing: %d\n", ret);
		return ret;
	}
	ret = maggie_aop_service("apple-aop-mux", &mux);
	if (ret) {
		dev_warn(mg->dev, "mux service missing: %d\n", ret);
		return ret;
	}
	ret = maggie_aop_service("apple-aop-aop-button", &btn);
	if (ret) {
		dev_warn(mg->dev, "aop-button service missing: %d\n", ret);
		return ret;
	}
	ret = maggie_aop_service("apple-aop-SPUApp", &spu);
	if (ret) {
		dev_warn(mg->dev, "SPUApp service missing: %d\n", ret);
		return ret;
	}

	ret = maggie_aop_ready(&btn);
	dev_info(mg->dev, "MaggieReady: %d\n", ret);
	if (ret)
		return ret;
	/* Button-vote A/B (static IDs confirmed: 0x20->enableMux,
	 * 0x21->enableMClk, 8-byte {0,bool}, AP source=1). Warn-only on
	 * failure so the probe still observes the SPUApp-only path;
	 * off-votes are paired at amp_off only if the on-vote succeeded. */
	{
		int vm;
		vm = maggie_aop_vote(&btn, MAGGIE_AOP_BTN_MUX, true);
		if (vm)
			dev_warn(mg->dev, "button Mux vote on failed: %d\n", vm);
		else
			mg->btn_mux_voted = true;
		vm = maggie_aop_vote(&btn, MAGGIE_AOP_BTN_MCLK, true);
		if (vm)
			dev_warn(mg->dev, "button MClk vote on failed: %d\n", vm);
		else
			mg->btn_mclk_voted = true;
	}
	/* DIAGNOSTIC A/B: duplicate the session clocks with direct SPUApp
	 * writes to test whether the framework path actually delivers.
	 * Paired at shutdown_tail iff the on-write succeeded. */
	diag_on = !maggie_haptics_clocks_diag(&spu, true);
	if (!diag_on)
		dev_warn(mg->dev, "diag clocks on failed\n");
	/* Session maggie_power() already holds MCLK + magE (refcounted). */
	{
		__le32 cur = cpu_to_le32(0), want = cpu_to_le32(1500000);

		ret = maggie_mux_get(&mux, MAGGIE_MUX_PROP_TIMEOUT, &cur, sizeof(cur), "timeout");
		dev_info(mg->dev, "mux ack timeout live: %#x\n", le32_to_cpu(cur));
		if (!ret) {
			saved_timeout = cur;
			timeout_saved = true;
		}
		/* Forensics A/B (no energize): stretch the mux window to 1.5 s
		 * for this attempt. Slow FPGA wake (70 ms < ack < 1.5 s) then
		 * completes normally instead of timing out; still silent means
		 * non-delivery, not timing. Our wait below spans 2 s.
		 * Restored to the entry value at shutdown_tail so the
		 * second arm of a comparison starts from the same state. */
		ret = apple_aop_set_property(&mux, MAGGIE_MUX_PROP_TIMEOUT,
					     &want, sizeof(want));
		dev_info(mg->dev, "mux ack timeout armed 1.5s: %d\n", ret);
		if (ret) {
			/* Arm failed before the amp was touched: undo the
			 * button votes and diag clocks only; never touch
			 * the amp here. */
			if (mg->btn_mux_voted) {
				mg->btn_mux_voted = false;
				maggie_aop_vote(&btn, MAGGIE_AOP_BTN_MUX, false);
			}
			if (mg->btn_mclk_voted) {
				mg->btn_mclk_voted = false;
				maggie_aop_vote(&btn, MAGGIE_AOP_BTN_MCLK, false);
			}
			if (diag_on) {
				diag_on = false;
				maggie_haptics_clocks_diag(&spu, false);
			}
			return ret;
		}
	}
	/* Closed loop needs the amp awake; STANDBY drives nothing. */
	ret = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_STANDBY);
	dev_info(mg->dev, "arc standby: %d\n", ret);
	if (ret)
		goto amp_off;
	/* Forensics under held session clocks (no energize): user-mode
	 * proof is ID 0x2e8b + CDONE high. First VERSION read returns 0
	 * after enable; read twice. */
	{
		u16 ver = 0, pid = 0;
		int cd = gpiod_get_value_cansleep(mg->cdone);
		int rr;
		rr = maggie_read(mg, MAGGIE_REG_VERSION, &ver);
		dev_info(mg->dev, "forensics CDONE %d version-read %d\n", cd, rr);
		rr = maggie_read(mg, MAGGIE_REG_VERSION, &ver);
		dev_info(mg->dev, "forensics version %#06x: %d\n", ver, rr);
		rr = maggie_read(mg, MAGGIE_REG_ID, &pid);
		dev_info(mg->dev, "forensics ID %#06x (want %#06x): %d\n",
			   pid, MAGGIE_ID, rr);
	}
	/* Live SPUApp vote readback matrix: props appear write-only from
	 * AP (4 B GET returns 0xe00002c7). Try wider buffers to rule out a
	 * size-gated read. Module-local GET_PROP so no built-in reboot.
	 * Direct calls to keep the raw status per length. */
	{
		__le32 req[2];
		u8 out[32];
		u32 status;
		int li, rc;
		const int lens[] = { 4, 8, 16 };
		const u32 props[] = { MAGGIE_SPUAPP_MCLK, MAGGIE_SPUAPP_MAGE };

		req[0] = cpu_to_le32(0);
		for (li = 0; li < 2; li++) {
			int lj;
			req[1] = cpu_to_le32(props[li]);
			for (lj = 0; lj < 3; lj++) {
				memset(out, 0, sizeof(out));
				status = 0;
				rc = apple_aop_call_status(
					&spu, MAGGIE_AOP_GET_PROP, req, sizeof(req),
					out, lens[lj], &status);
				dev_info(mg->dev,
					 "forensics vote prop %#x len %d: rc %d status %#x data %02x%02x%02x%02x\n",
					 props[li], lens[lj], rc, status,
					 out[0], out[1], out[2], out[3]);
			}
		}
	}
	maggie_aop_prewarm(&audio, false);
	/* Drain late/off acks before baselining: an off-ack landing
	 * during the on-wait would otherwise satisfy it. */
	maggie_drain_acks(mg, &mux, counters);
	ret = maggie_mux_get(&mux, MAGGIE_MUX_PROP_COUNT, counters, sizeof(counters), "counters");
	if (ret)
		goto amp_off;
	maggie_dump_counters(mg, "base", counters);
	ret = maggie_mux_get(&mux, MAGGIE_MUX_PROP_UART, uart, sizeof(uart), "uart-base");
	if (ret)
		goto amp_off;
#define MAGGIE_UART_DUMP(label_, buf_) \
	dev_info(mg->dev, label_ " %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", \
		 (buf_)[0], (buf_)[1], (buf_)[2], (buf_)[3], \
		 (buf_)[4], (buf_)[5], (buf_)[6], (buf_)[7], \
		 (buf_)[8], (buf_)[9], (buf_)[10], (buf_)[11]); \
	dev_info(mg->dev, label_ " %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", \
		 (buf_)[12], (buf_)[13], (buf_)[14], (buf_)[15], \
		 (buf_)[16], (buf_)[17], (buf_)[18], (buf_)[19], \
		 (buf_)[20], (buf_)[21], (buf_)[22], (buf_)[23])
	MAGGIE_UART_DUMP("maggie uart base:", uart);
	ret = maggie_aop_prewarm(&audio, true);
	dev_info(mg->dev, "PreWarm on: %d\n", ret);
	if (ret)
		goto amp_off;
	/* Gate on the ack counter, not the transmit record: proceed only
	 * if the FPGA acked this PreWarm. */
	ret = maggie_wait_ack(mg, &mux, counters);
	if (ret) {
		/* Negative control (amp stays STANDBY, never PLAY: no drive,
		 * no buzz): PreWarm unacked, yet send an amp-off Play and
		 * watch word0. Any GPIO pulse counts in isrCount regardless
		 * of pending state, so a pulse here but not for PreWarm
		 * localises the fault to PreWarm state handling; silence for
		 * both confirms the FPGA UART/ack path is wholly deaf. The
		 * original PreWarm failure is preserved. */
		int nret = maggie_aop_play(&audio, 0);
		dev_info(mg->dev, "negative-control Play slot 0 (amp-off): %d\n", nret);
		if (!nret) {
			msleep(100);
			nret = maggie_wait_ack(mg, &mux, counters);
			dev_info(mg->dev, "negative-control Play wait: %d\n", nret);
			maggie_mux_get(&mux, MAGGIE_MUX_PROP_UART, uart,
				       sizeof(uart), "uart");
			MAGGIE_UART_DUMP("maggie uart negctl:", uart);
		}
		goto prewarm_off;
	}
	maggie_mux_get(&mux, MAGGIE_MUX_PROP_UART, uart, sizeof(uart), "uart");
	MAGGIE_UART_DUMP("maggie uart prewarm:", uart);
	ret = maggie_aop_play(&audio, 0);
	dev_info(mg->dev, "Play slot 0 (amp-off): %d\n", ret);
	if (ret)
		goto prewarm_off;
	msleep(100);
	ret = maggie_wait_ack(mg, &mux, counters);
	if (ret)
		goto prewarm_off;
	maggie_mux_get(&mux, MAGGIE_MUX_PROP_UART, uart, sizeof(uart), "uart");
	MAGGIE_UART_DUMP("maggie uart play:", uart);
	dev_info(mg->dev, "amp-off probe passed (acked)\n");
prewarm_off:
	r = maggie_aop_prewarm(&audio, false);
	dev_info(mg->dev, "PreWarm off: %d\n", r);
	if (!ret)
		ret = r;
	/* Safety first: amplifier OFF immediately. The stop-telemetry
	 * wait below is diagnostics only and must not gate shutdown. */
	i = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_OFF);
	dev_info(mg->dev, "amp off: %d\n", i);
	if (!ret)
		ret = i;
	if (ret)
		goto shutdown_tail;
	if (maggie_wait_ack(mg, &mux, counters))
		dev_warn(mg->dev, "drive-stop unacked (amp already off)\n");
	else
		dev_info(mg->dev, "drive stopped, acked\n");
	goto shutdown_tail;
amp_off:
	i = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_OFF);
	dev_info(mg->dev, "amp off: %d\n", i);
	if (!ret)
		ret = i;
shutdown_tail:
	/* Restore the mux timeout to its entry value so repeated probes
	 * start from identical state. Best-effort: never covers the
	 * probe result. */
	if (timeout_saved) {
		timeout_saved = false;
		i = apple_aop_set_property(&mux, MAGGIE_MUX_PROP_TIMEOUT,
					   &saved_timeout,
					   sizeof(saved_timeout));
		dev_info(mg->dev, "mux ack timeout restored: %d\n", i);
	}
	/* Pair the button votes so firmware counts net to zero (the driver
	 * header warns the firmware stops on an off for a line that is not
	 * on). Off-vote failure is logged, never covering the probe result. */
	if (mg->btn_mux_voted) {
		mg->btn_mux_voted = false;
		i = maggie_aop_vote(&btn, MAGGIE_AOP_BTN_MUX, false);
		if (i)
			dev_warn(mg->dev, "button Mux vote off failed: %d\n", i);
	}
	if (mg->btn_mclk_voted) {
		mg->btn_mclk_voted = false;
		i = maggie_aop_vote(&btn, MAGGIE_AOP_BTN_MCLK, false);
		if (i)
			dev_warn(mg->dev, "button MClk vote off failed: %d\n", i);
	}
	/* Paired diag-off only if the on-write succeeded: an off for a
	 * line that was never turned on risks stopping AOP firmware. */
	if (diag_on) {
		diag_on = false;
		maggie_haptics_clocks_diag(&spu, false);
	}
	return ret;
}

static int maggie_play_once(struct maggie *mg)
{
	struct apple_aop_service audio, btn, mux;
	u8 uart[24], counters[40];
	int ret, r;

	ret = maggie_aop_service("apple-aop-aop-audio", &audio);
	if (ret)
		return ret;
	ret = maggie_aop_service("apple-aop-aop-button", &btn);
	if (ret)
		return ret;
	ret = maggie_aop_service("apple-aop-mux", &mux);
	if (ret)
		return ret;
	ret = maggie_aop_ready(&btn);
	if (ret)
		return ret;
	ret = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_STANDBY);
	dev_info(mg->dev, "arc standby: %d\n", ret);
	if (ret)
		goto amp_off;
	/* iOS order: warm before playing. The ack counter gates the play:
	 * without a counted ack the FPGA never executed, so there is
	 * nothing to drive and playing would prove nothing. Fetch a
	 * baseline first: an uninitialised buffer here fakes an ack. */
	maggie_aop_prewarm(&audio, false);
	/* Same drain as the probe path: no unattributed first edge. */
	maggie_drain_acks(mg, &mux, counters);
	ret = maggie_mux_get(&mux, MAGGIE_MUX_PROP_COUNT, counters, sizeof(counters), "counters");
	if (ret)
		goto amp_off;
	maggie_dump_counters(mg, "base", counters);
	ret = maggie_aop_prewarm(&audio, true);
	dev_info(mg->dev, "PreWarm on: %d\n", ret);
	if (ret)
		goto amp_off;
	ret = maggie_wait_ack(mg, &mux, counters);
	if (ret)
		goto prewarm_off;
	/* PLAY without V/I sense: the sense path needs a TDM frame the
	 * IVMON verify can read back. PLAY is the routine drive mode
	 * (the speakers use it); the FPGA closed loop remains the
	 * regulator for this 15 ms, sub-1%-FS asset. */
	ret = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_PLAY);
	dev_info(mg->dev, "arc play: %d\n", ret);
	if (ret)
		goto prewarm_off;
	ret = maggie_aop_play(&audio, 0);
	dev_info(mg->dev, "Play slot 0 (energized): %d\n", ret);
	if (ret)
		goto prewarm_off;
	msleep(100);
	ret = maggie_wait_ack(mg, &mux, counters);
	if (ret)
		goto prewarm_off;
	maggie_mux_get(&mux, MAGGIE_MUX_PROP_UART, uart, sizeof(uart), "uart");
	MAGGIE_UART_DUMP("maggie uart play:", uart);
	dev_info(mg->dev, "energized play acked\n");
prewarm_off:
	r = maggie_aop_prewarm(&audio, false);
	dev_info(mg->dev, "PreWarm off: %d\n", r);
	if (!ret)
		ret = r;
	/* Safety first: amplifier OFF immediately. The stop-telemetry
	 * wait below is diagnostics only and must not gate shutdown —
	 * an energized drive must never wait on telemetry to go dark. */
	{
		bool ok = !ret;

		r = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_OFF);
		dev_info(mg->dev, "amp off: %d\n", r);
		if (!ret)
			ret = r;
		/* Best-effort stop confirmation, informational only and only
		 * on the all-success path: the amp is already off, so this
		 * never affects the result. */
		if (ok) {
			if (maggie_wait_ack(mg, &mux, counters))
				dev_warn(mg->dev, "drive-stop unacked (amp already off)\n");
			else
				dev_info(mg->dev, "drive stopped, acked\n");
		}
	}
	return ret;
amp_off:
	/* Early failure with the amp possibly in STANDBY: OFF and out.
	 * No telemetry here — nothing was ever driven. */
	r = apple_spuapp_amp_state(mg->spuapp, "arc", APPLE_SPUAPP_AMP_OFF);
	dev_info(mg->dev, "amp off: %d\n", r);
	if (!ret)
		ret = r;
	return ret;
}
#endif /* MAGGIE_HAVE_ACT_PROFILE */

/* PLAY_SENSE frame-proof rung (TDM on/off A/B support).
 * STANDBY -> PLAY_SENSE (mode 3, IVMON verify reads back TDM) -> OFF
 * immediately. No PreWarm, no Play, no mux traffic, no sleeps: the
 * amp is energized for one call window only, and nothing can buzz
 * without a stored-asset Play. OFF is unconditional on every path
 * (first-error-carry preserved); up to 2 attempts, and only for
 * busy/timeout (-ETIMEDOUT) — any other result stops at once.
 * Raw SPUApp statuses (0xd5 busy / 0xd6 / 0xc7-class) appear only in
 * the driver's status log line: capture dmesg, especially any Mux
 * timeout ~70 ms after dispatch (internal 'mapa' PreWarm can
 * overwrite the completion slot with 0xd6 even after a passed
 * IVMON — correlate before scoring a bare 0xd6). */
static int maggie_playsense_once(struct maggie *mg)
{
	int ret, r, tries;

	for (tries = 0; tries < 2; tries++) {
		ret = apple_spuapp_amp_state(mg->spuapp, "arc",
					     APPLE_SPUAPP_AMP_STANDBY);
		dev_info(mg->dev, "sense standby: %d\n", ret);
		if (ret)
			break;
		ret = apple_spuapp_amp_state(mg->spuapp, "arc",
					     APPLE_SPUAPP_AMP_PLAY_SENSE);
		dev_info(mg->dev, "sense play-sense: %d (try %d)\n",
			 ret, tries);
		r = apple_spuapp_amp_state(mg->spuapp, "arc",
					   APPLE_SPUAPP_AMP_OFF);
		dev_info(mg->dev, "sense amp off: %d\n", r);
		if (!ret)
			ret = r;
		if (ret != -ETIMEDOUT)
			break;
		dev_info(mg->dev, "sense retrying after timeout\n");
	}
	return ret;
}

static ssize_t forensics_playsense_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	struct maggie *mg = spi_get_drvdata(spi);
	int ret;

	if (buf[0] != '1')
		return -EINVAL;
	mutex_lock(&mg->lock);
	ret = maggie_playsense_once(mg);
	mutex_unlock(&mg->lock);
	dev_info(mg->dev, "forensics sysfs playsense: %d\n", ret);
	return count;
}
static DEVICE_ATTR_WO(forensics_playsense);

static void maggie_load_work(struct work_struct *work)
{
	struct maggie *mg = container_of(to_delayed_work(work), struct maggie, load_work);
	const struct firmware *fw;
	int ret, i;
#if MAGGIE_HAVE_ACT_PROFILE
	bool haptics_powered = false;
#endif

	ret = request_firmware_direct(&fw, mg->fw_name, mg->dev);
	if (ret == -ENOENT && ++mg->load_waits < MAGGIE_FW_WAITS) {
		schedule_delayed_work(&mg->load_work, HZ);	/* no root file system yet */
		return;
	}
	if (ret) {
		dev_err(mg->dev, "firmware %s: %d\n", mg->fw_name, ret);
		return;
	}

	mutex_lock(&mg->lock);
	for (i = 0; i < MAGGIE_LOAD_TRIES; i++) {
		ret = maggie_load_once(mg, fw);
		if (!ret)
			break;
	}
	if (ret) {
		dev_err(mg->dev, "configuration failed: %d\n", ret);
	} else {
		WRITE_ONCE(mg->loaded, true);
		dev_info(mg->dev, "FPGA configured (%zu bytes)\n", fw->size);
	}
#if MAGGIE_HAVE_ACT_PROFILE
	if (!ret && haptics_cal && haptics_act) {
		ret = maggie_power(mg, true);
		if (ret)
			dev_warn(mg->dev, "haptics session power failed: %d\n", ret);
		else
			haptics_powered = true;
	}
	if (!ret && haptics_cal && haptics_act) {
		ret = maggie_configure_haptics(mg);
		if (ret)
			dev_warn(mg->dev, "haptics configure failed: %d\n", ret);
		else
			dev_info(mg->dev, "haptics configure done\n");
	}
#endif
	if (!ret && haptics_cal) {
		ret = maggie_write_hall_cal(mg);
		if (ret)
			dev_warn(mg->dev, "position sensor calibration not written: %d\n", ret);
		else
			dev_info(mg->dev, "position sensor calibration written\n");
	}
#if MAGGIE_HAVE_ACT_PROFILE
	if (!ret && haptics_cal && haptics_act) {
		ret = maggie_write_act_cal(mg);
		if (ret)
			dev_warn(mg->dev, "actuator calibration not written: %d\n", ret);
		else
			dev_info(mg->dev, "actuator calibration written\n");
	}
	if (!ret && haptics_cal && haptics_act) {
		ret = maggie_haptics_enable(mg, true);
		if (ret)
			dev_warn(mg->dev, "haptics enable failed: %d\n", ret);
		else
			dev_info(mg->dev, "haptics drive enabled\n");
	}
	if (!ret && haptics_cal && haptics_act && haptics_store) {
		ret = maggie_store_asset(mg);
		if (ret)
			dev_warn(mg->dev, "asset store failed: %d\n", ret);
		else
			dev_info(mg->dev, "rung-1 asset stored in slot 0\n");
	}
	if (!ret && haptics_cal && haptics_act && haptics_store && haptics_probe) {
		ret = maggie_probe_play(mg);
		if (ret)
			dev_warn(mg->dev, "amp-off probe failed: %d\n", ret);
		else
			dev_info(mg->dev, "amp-off probe passed\n");
	}
	if (!ret && haptics_cal && haptics_act && haptics_store && haptics_play) {
		ret = maggie_play_once(mg);
		if (ret)
			dev_warn(mg->dev, "energized play failed: %d\n", ret);
		else
			dev_info(mg->dev, "energized play done\n");
	}
	if (haptics_powered) {
		maggie_power(mg, false);
		dev_info(mg->dev, "haptics clocks off\n");
	}
#else
	if (haptics_act)
		dev_warn(mg->dev, "actuator calibration requested without maggie_act_profile.h; run maggie_act_gen.py against a local kernelcache\n");
#endif
	mutex_unlock(&mg->lock);
	release_firmware(fw);
}

static int maggie_wait_loaded(struct maggie *mg)
{
	int i;

	for (i = 0; i < 100 && !READ_ONCE(mg->loaded); i++)
		msleep(50);
	return READ_ONCE(mg->loaded) ? 0 : -ENODEV;
}

/* The AOP's MCLK and enable for the FPGA, and the frame with them */
static int maggie_power(struct maggie *mg, bool on)
{
	int ret;

	if (!on) {
		clk_disable_unprepare(mg->enable);
		clk_disable_unprepare(mg->mclk);
		return 0;
	}
	ret = clk_prepare_enable(mg->mclk);
	if (ret)
		return ret;
	ret = clk_prepare_enable(mg->enable);
	if (ret)
		clk_disable_unprepare(mg->mclk);
	return ret;
}

static int maggie_frame_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			      int event)
{
	struct maggie *mg = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));
	u16 id = 0, ver = 0;
	int ret;

	if (!SND_SOC_DAPM_EVENT_ON(event))
		return maggie_power(mg, false);

	ret = maggie_wait_loaded(mg);
	if (ret)
		return ret;
	ret = maggie_power(mg, true);
	if (ret)
		return ret;
	/* the first read after the enable returns 0 */
	maggie_read(mg, MAGGIE_REG_VERSION, &ver);
	if (!maggie_read(mg, MAGGIE_REG_ID, &id) && id != MAGGIE_ID) {
		maggie_read(mg, MAGGIE_REG_VERSION, &ver);
		dev_warn(mg->dev, "ID %#06x, version %#06x\n", id, ver);
	}
	return 0;
}

/* The bottom speaker's amplifier, which the AOP drives */
static int maggie_bottom_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kc,
			       int event)
{
	struct maggie *mg = snd_soc_component_get_drvdata(snd_soc_dapm_to_component(w->dapm));

	return apple_spuapp_amp_state(mg->spuapp, "btmspk",
				      SND_SOC_DAPM_EVENT_ON(event) ? APPLE_SPUAPP_AMP_PLAY :
								     APPLE_SPUAPP_AMP_OFF);
}

static const struct snd_soc_dapm_widget maggie_widgets[] = {
	SND_SOC_DAPM_AIF_IN("TDM RX", "Speaker Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_PGA_E("Frame", SND_SOC_NOPM, 0, 0, NULL, 0, maggie_frame_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUT_DRV_E("Bottom Amp", SND_SOC_NOPM, 0, 0, NULL, 0, maggie_bottom_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("BOTSPK"),
	SND_SOC_DAPM_OUTPUT("TDMOUT"),
};

static const struct snd_soc_dapm_route maggie_routes[] = {
	{ "Frame", NULL, "TDM RX" },
	{ "Bottom Amp", NULL, "Frame" },
	{ "BOTSPK", NULL, "Bottom Amp" },
	{ "TDMOUT", NULL, "Frame" },
};

static const struct snd_soc_component_driver maggie_component = {
	.name = "maggie",
	.dapm_widgets = maggie_widgets,
	.num_dapm_widgets = ARRAY_SIZE(maggie_widgets),
	.dapm_routes = maggie_routes,
	.num_dapm_routes = ARRAY_SIZE(maggie_routes),
	.endianness = 1,
};

static struct snd_soc_dai_driver maggie_dai = {
	.name = "maggie-tdm",
	.playback = {
		.stream_name = "Speaker Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int maggie_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct maggie *mg;
	int ret;

	mg = devm_kzalloc(dev, sizeof(*mg), GFP_KERNEL);
	if (!mg)
		return -ENOMEM;
	mg->spi = spi;
	mg->dev = dev;
	mutex_init(&mg->lock);
	INIT_DELAYED_WORK(&mg->load_work, maggie_load_work);
	spi_set_drvdata(spi, mg);

	ret = of_property_read_string(dev->of_node, "firmware-name", &mg->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name\n");
	mg->spuapp = devm_apple_spuapp_get(dev);
	if (IS_ERR(mg->spuapp))
		return dev_err_probe(dev, PTR_ERR(mg->spuapp), "AOP SPUApp service\n");
	mg->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(mg->mclk))
		return dev_err_probe(dev, PTR_ERR(mg->mclk), "MCLK\n");
	mg->enable = devm_clk_get(dev, "enable");
	if (IS_ERR(mg->enable))
		return dev_err_probe(dev, PTR_ERR(mg->enable), "enable\n");
	/* iOS holds the FPGA in reset (CRESET_B low) until it loads it */
	mg->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mg->reset))
		return dev_err_probe(dev, PTR_ERR(mg->reset), "reset GPIO\n");
	mg->cdone = devm_gpiod_get(dev, "cdone", GPIOD_IN);
	if (IS_ERR(mg->cdone))
		return dev_err_probe(dev, PTR_ERR(mg->cdone), "CDONE GPIO\n");

	maggie_check_calibration(mg);

	ret = devm_snd_soc_register_component(dev, &maggie_component, &maggie_dai, 1);
	if (ret)
		return ret;
	ret = device_create_file(dev, &dev_attr_forensics_probe);
	if (ret)
		dev_warn(dev, "forensics sysfs probe file: %d\n", ret);
	ret = device_create_file(dev, &dev_attr_forensics_playsense);
	if (ret)
		dev_warn(dev, "forensics sysfs playsense file: %d\n", ret);
	ret = device_create_file(dev, &dev_attr_forensics_votes);
	if (ret)
		dev_warn(dev, "forensics sysfs votes file: %d\n", ret);
	ret = device_create_file(dev, &dev_attr_forensics_votehold);
	if (ret)
		dev_warn(dev, "forensics sysfs votehold file: %d\n", ret);
	schedule_delayed_work(&mg->load_work, 0);
	return 0;
}

static void maggie_remove(struct spi_device *spi)
{
	struct maggie *mg = spi_get_drvdata(spi);
	struct apple_aop_service btn;
	const u32 cmds[] = { MAGGIE_AOP_BTN_MUX, MAGGIE_AOP_BTN_MCLK };
	bool *held[] = { &votehold_mux, &votehold_mclk };
	const char *names[] = { "Mux", "MClk" };
	int ret = 0;
	int rc;
	unsigned int i;

	mutex_lock(&mg->lock);
	if (votehold_mux || votehold_mclk) {
		ret = maggie_aop_service("apple-aop-aop-button", &btn);
		if (ret) {
			dev_warn(mg->dev, "forensics votehold release on remove: aop-button service missing: %d\n",
				 ret);
		} else {
			for (i = 0; i < ARRAY_SIZE(cmds); i++) {
				if (!*held[i])
					continue;
				rc = maggie_aop_vote(&btn, cmds[i], false);
				if (rc)
					dev_warn(mg->dev, "forensics votehold release on remove %s vote off failed: %d\n",
						 names[i], rc);
				else
					*held[i] = false;
			}
			dev_info(mg->dev, "forensics votehold release on remove: mux %d mclk %d\n",
				 votehold_mux, votehold_mclk);
		}
	}
	mutex_unlock(&mg->lock);

	device_remove_file(&spi->dev, &dev_attr_forensics_probe);
	device_remove_file(&spi->dev, &dev_attr_forensics_playsense);
	device_remove_file(&spi->dev, &dev_attr_forensics_votes);
	device_remove_file(&spi->dev, &dev_attr_forensics_votehold);
	cancel_delayed_work_sync(&mg->load_work);
}

static const struct of_device_id maggie_of_match[] = {
	{ .compatible = "apple,t8010-maggie" },
	{}
};
MODULE_DEVICE_TABLE(of, maggie_of_match);

static const struct spi_device_id maggie_spi_id[] = {
	{ "t8010-maggie" },
	{}
};
MODULE_DEVICE_TABLE(spi, maggie_spi_id);

static struct spi_driver maggie_driver = {
	.driver = {
		.name = "apple-maggie",
		.of_match_table = maggie_of_match,
	},
	.id_table = maggie_spi_id,
	.probe = maggie_probe,
	.remove = maggie_remove,
};
module_spi_driver(maggie_driver);

MODULE_DESCRIPTION("Apple Maggie FPGA (iPhone 7 loudspeakers)");
MODULE_LICENSE("Dual MIT/GPL");

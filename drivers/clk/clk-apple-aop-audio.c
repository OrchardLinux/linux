// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple AOP audio service: the PDM microphone clock
 *
 * On the A10 the built-in microphones are recorded by the application
 * processor's PDM controller, but their clock comes from the Always-On
 * Processor. iPadOS's PDM driver asks for it through a platform function
 * of the AOP audio driver, which sets property 201 of the audio service's
 * "pdm0" device: a start word and the clock rate to run the clock, a stop
 * word to halt it. The calls are wrapped audio calls, as on the M1's AOP.
 *
 * The firmware talks to its devices only after they were attached, so the
 * driver attaches "pdm0" when it binds on A10. A10X firmware instead
 * accepts a direct clock command with a source index and a rate in Hz.
 *
 * On the A12 the service clocks the iPhone XR's audio codec instead: its
 * second, 24 MHz master clock (the ADT's function-external_24mhz_mclk,
 * "mckE"), switched by property 201 of the "mca0" device. iOS's calls carry
 * the XOR of their payload words, which the A12 firmware gets too.
 *
 * The A12's AOP also runs the iPhone XR's bottom speaker amplifier with a
 * driver of its own: it brings the amplifier up when it starts (with the
 * amplifier's MCLK already running) and switches it on and off when its
 * "AmpM" device's property 201 says so. That switch is an ASoC component
 * here, so the speaker card turns the amplifier on with the stream.
 *
 * The same AmpManager runs the Taptic Engine's amplifier ('arc '), whose
 * requests go to property 200 in the same form. It listens on the codec's
 * amplifier bus like the loudspeaker, so the component offers it as a second
 * output behind a "Haptics" switch: while that is on, a playing stream turns
 * the actuator's amplifier on too.
 *
 * On the A13 the service is a set of nodes behind client managers. A manager
 * takes a state request (property 202: a 48-byte request with a
 * four-character state such as 'pwrd' or 'idle' at offset 0x14, as iOS
 * sends it; the firmware reads all 48 bytes whatever the size given) and
 * steps the nodes on its list through their states. The iPhone 11 Pro's
 * speakers hang on one TDM bus that neither the SoC nor the AOP clocks: the
 * audio codec does, from its second serial port (48 kHz frames of 250 bit
 * clocks), and only when the AOP tells it to. The manager 'apac' (the ADT's
 * aop-audio/audio-speaker, "capa", which the top amplifier's
 * function-secSpeaker_control points at) owns that: its list is the codec's
 * MCLK, the codec's clock source, the codec's port clock, the amplifiers'
 * MCLK and the bottom speaker's amplifier, which the AOP runs itself. So the
 * component here asks 'apac' for 'pwrd' with the stream, and for 'idle'
 * after it. The AOP reaches the codec over I2C and expects it out of reset
 * with its control I2C port on, which the codec's driver sees to. The
 * codec's own MCLK is the manager 'acmm', which this driver offers as a
 * clock to the codec's driver, and the bottom amplifier's level is a mixer
 * control here.
 *
 * Other parts of the service, such as the A12Z's and the iPad 8's
 * microphones, are child nodes of the service's node, with drivers of their
 * own; this driver creates their devices. The A12Z's service has no clock to
 * offer here, nor has the iPad 8's, which has no codec: its node has no
 * #clock-cells.
 */

#include <linux/clk-provider.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/apple/aop.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define AOP_AUDIO_COMMAND		0x20
#define AOP_AUDIO_CALL_ATTACH		0xc3000002
#define AOP_AUDIO_CALL_SET_PROP		0xc3000005

#define AOP_AUDIO_DEV_PDM0		0x70646d30	/* 'pdm0' */
#define AOP_AUDIO_DEV_MCA0		0x6d636130	/* 'mca0' */
#define AOP_AUDIO_PROP_MCLK		201
#define AOP_T8020_MCLK_RATE		24000000
#define AOP_AUDIO_DEV_AMPM		0x416d704d	/* 'AmpM' */
#define AOP_AUDIO_PROP_AMP_ARC		200		/* the Taptic Engine amplifier's requests */
#define AOP_AUDIO_PROP_AMP_BTM		201		/* the bottom amplifier's requests */
#define AOP_AUDIO_AMP_REQUEST		0x10000		/* requester 1 */
#define AOP_AUDIO_AMP_ON		3		/* "pwrd", fully on */
#define AOP_AUDIO_DEV_APAC		0x61706163	/* 'apac', the A13's speaker manager */
#define AOP_AUDIO_PROP_POWER_REQUEST	202		/* a client manager's requested state */
#define AOP_AUDIO_STATE_IDLE		0x69646c65	/* 'idle' */
#define AOP_AUDIO_STATE_PWRD		0x70777264	/* 'pwrd', fully on */
#define AOP_AUDIO_DEV_ACMM		0x61636d6d	/* 'acmm', the A13's codec MCLK manager */
#define AOP_T8030_MCLK_RATE		12000000
#define AOP_AUDIO_DEV_BTM		0x62746d20	/* 'btm ', the A13's bottom amplifier */
#define AOP_AMP_PROP_GAIN_PCM		0xd4		/* kAmpGainPcm: AMP_GAIN 0x5800 [12:8] */
#define AOP_AMP_PROP_VOL_PCM		0xd5		/* kAmpVolPcm: AMP_PCM_CONTROL [10:0] */
#define AOP_BTM_GAIN_IOS		0x10		/* the ADT's aop-audio-config value */
#define AOP_AUDIO_PROP_PDM_CLOCK	201
#define AOP_AUDIO_PDM_CLOCK_START	0x78693020	/* 'xi0 ' */
#define AOP_AUDIO_PDM_CLOCK_STOP	0x6f666620	/* 'off ' */

#define AOP_T8011_CLOCK_DISABLE		0
#define AOP_T8011_CLOCK_XIO		1

struct aop_t8011_clock_config {
	__le32 reserved;	/* EPIC prefix before the clock payload */
	__le32 source;
	__le32 rate;
};

struct aop_audio_call_hdr {
	__le32 zero0;
	__le32 target;		/* 0xffffffff */
	__le32 type;
	u8 zero1[16];
	__le32 checksum;	/* A12: XOR of the payload's 32-bit words */
	__le64 len;		/* size of the call minus 4 */
} __packed;

struct aop_audio_attach {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 zero;
} __packed;

struct aop_audio_mclk {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 prop;
	__le32 size;
	__le32 on;
} __packed;

/* An A13 client manager's state request (iOS's ClientPowerRequest) */
struct aop_audio_power_request {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 prop;
	__le32 size;
	__le32 client;		/* the manager's node again */
	__le32 seq;		/* counts the requests */
	__le64 time;
	__le32 zero0;
	__le32 state;
	u8 zero1[24];
} __packed;

struct aop_audio_pdm_clock {
	struct aop_audio_call_hdr hdr;
	__le32 dev;
	__le32 prop;
	__le32 size;
	__le32 mode;
	__le32 rate;
} __packed;

struct aop_audio {
	struct device *dev;
	struct apple_aop_service service;
	struct clk_hw hw;
	unsigned long rate;
	bool direct_clock;
	bool t8020;
	bool t8030;
	u32 request_seq;

	/* A13: the bottom amplifier's volume, in the control's steps */
	struct mutex btm_lock;
	unsigned int btm_vol;
};

static void aop_audio_hdr(struct aop_audio_call_hdr *hdr, u32 type, size_t size)
{
	*hdr = (struct aop_audio_call_hdr) {
		.target = cpu_to_le32(0xffffffff),
		.type = cpu_to_le32(type),
		.len = cpu_to_le64(size - 4),
	};
}

/* A12 and A13: the header carries the XOR of the payload's 32-bit words */
static void aop_audio_checksum(struct aop_audio *audio, void *call, size_t size)
{
	struct aop_audio_call_hdr *hdr = call;
	const __le32 *word = (const __le32 *)(hdr + 1);
	size_t i, n;
	u32 sum = 0;

	if ((!audio->t8020 && !audio->t8030) || size <= sizeof(*hdr))
		return;
	n = (size - sizeof(*hdr)) / sizeof(*word);
	for (i = 0; i < n; i++)
		sum ^= le32_to_cpu(word[i]);
	hdr->checksum = cpu_to_le32(sum);
}

static int aop_audio_call(struct aop_audio *audio, void *call, size_t size,
			  const char *what)
{
	int ret;

	aop_audio_checksum(audio, call, size);
	ret = apple_aop_call(&audio->service, AOP_AUDIO_COMMAND, call, size,
			     NULL, 0);
	if (ret > 0) {
		dev_err(audio->dev, "%s: firmware returned %#x\n", what, ret);
		return -EIO;
	}
	if (ret < 0)
		dev_err(audio->dev, "%s: %d\n", what, ret);
	return ret;
}

static int aop_audio_pdm_clock(struct aop_audio *audio, u32 mode, u32 rate)
{
	struct aop_audio_pdm_clock call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_PDM0),
		.prop = cpu_to_le32(AOP_AUDIO_PROP_PDM_CLOCK),
		.size = cpu_to_le32(2 * sizeof(__le32)),
		.mode = cpu_to_le32(mode),
		.rate = cpu_to_le32(rate),
	};
	const char *what = mode == AOP_AUDIO_PDM_CLOCK_STOP ?
			   "stop PDM clock" : "start PDM clock";

	if (audio->direct_clock) {
		struct aop_t8011_clock_config config = {
			.source = cpu_to_le32(rate ? AOP_T8011_CLOCK_XIO :
					      AOP_T8011_CLOCK_DISABLE),
			.rate = cpu_to_le32(rate),
		};

		return aop_audio_call(audio, &config, sizeof(config), what);
	}

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call), what);
}

static struct aop_audio *to_aop_audio(struct clk_hw *hw)
{
	return container_of(hw, struct aop_audio, hw);
}

static int aop_audio_mclk(struct aop_audio *audio, bool on)
{
	struct aop_audio_mclk call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_MCA0),
		.prop = cpu_to_le32(AOP_AUDIO_PROP_MCLK),
		.size = cpu_to_le32(sizeof(__le32)),
		.on = cpu_to_le32(on),
	};

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call),
			      on ? "start codec MCLK" : "stop codec MCLK");
}

static int aop_audio_attach_dev(struct aop_audio *audio, u32 dev, const char *what)
{
	struct aop_audio_attach attach = { .dev = cpu_to_le32(dev) };

	aop_audio_hdr(&attach.hdr, AOP_AUDIO_CALL_ATTACH, sizeof(attach));
	return aop_audio_call(audio, &attach, sizeof(attach), what);
}

/* An AmpManager amplifier on (state 3) or off (0), as iOS's AmpS */
static int aop_audio_amp_request(struct aop_audio *audio, u32 prop, bool on,
				 const char *what)
{
	struct aop_audio_mclk call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_AMPM),
		.prop = cpu_to_le32(prop),
		.size = cpu_to_le32(sizeof(__le32)),
		.on = cpu_to_le32(AOP_AUDIO_AMP_REQUEST | (on ? AOP_AUDIO_AMP_ON : 0)),
	};

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call), what);
}

static int aop_audio_amp(struct aop_audio *audio, bool on)
{
	return aop_audio_amp_request(audio, AOP_AUDIO_PROP_AMP_BTM, on,
				     on ? "bottom amplifier on" : "bottom amplifier off");
}

static int aop_audio_amp_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return aop_audio_amp(audio, true);
	case SND_SOC_DAPM_POST_PMD:
		aop_audio_amp(audio, false);
		return 0;
	}
	return 0;
}

static int aop_audio_haptic_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		return aop_audio_amp_request(audio, AOP_AUDIO_PROP_AMP_ARC, true,
					     "haptic amplifier on");
	case SND_SOC_DAPM_POST_PMD:
		aop_audio_amp_request(audio, AOP_AUDIO_PROP_AMP_ARC, false,
				      "haptic amplifier off");
		return 0;
	}
	return 0;
}

/* An A13 client manager's state, as iOS's setDevicePowerState() asks for it */
static int aop_audio_client_request(struct aop_audio *audio, u32 client, u32 state,
				    const char *what)
{
	struct aop_audio_power_request call = {
		.dev = cpu_to_le32(client),
		.prop = cpu_to_le32(AOP_AUDIO_PROP_POWER_REQUEST),
		.size = cpu_to_le32(sizeof(call) - offsetof(typeof(call), client)),
		.client = cpu_to_le32(client),
		.seq = cpu_to_le32(++audio->request_seq),
		.time = cpu_to_le64(ktime_get_ns()),
		.state = cpu_to_le32(state),
	};

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	return aop_audio_call(audio, &call, sizeof(call), what);
}

static int aop_btm_apply(struct aop_audio *audio);

static int aop_audio_speaker_event(struct snd_soc_dapm_widget *w,
				   struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);
	int ret;

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		/* the bottom amplifier's level first: it starts with 'apac' */
		ret = aop_btm_apply(audio);
		if (ret)
			return ret;
		ret = aop_audio_client_request(audio, AOP_AUDIO_DEV_APAC,
					       AOP_AUDIO_STATE_PWRD, "speaker bus on");
		dev_dbg(audio->dev, "apac pwrd: %d\n", ret);
		return ret;
	case SND_SOC_DAPM_POST_PMD:
		ret = aop_audio_client_request(audio, AOP_AUDIO_DEV_APAC,
					       AOP_AUDIO_STATE_IDLE, "speaker bus off");
		dev_dbg(audio->dev, "apac idle: %d\n", ret);
		return 0;
	}
	return 0;
}

/*
 * The A13's bottom speaker amplifier (CS35L27, node 'btm ') takes its level
 * from two of its node's properties, which iOS sends from the ADT's
 * aop-audio-config "device-ui32-property-list" once the node is up:
 * kAmpVolPcm (0xd5, AMP_VOL_PCM: 11-bit two's complement in 1/8 dB, iOS 0,
 * 0 dB) and kAmpGainPcm (0xd4, the amplifier gain, iOS 0x10). The firmware
 * (CS35L27Amp::_configurePcmAndPdmControls) writes both to the amplifier
 * when it configures it, and again on every set of either once it has. Linux
 * sent neither, and the amplifier played at its own full level, much louder
 * than the earpiece. So the driver sends iOS's gain and its own volume,
 * before every 'pwrd' and on every change of the control.
 *
 * The control: -102.25 dB up in 1/4 dB steps like the top amplifier's, but
 * starting at -30 dB, and capped at -12 dB, 12 dB under iOS's level, as
 * Linux caps the other iPhones' speakers. iOS's 0 dB comes with speaker
 * protection: a thermal and excursion model in iOS's user space that runs
 * on both amplifiers' voltage and current sense and the speakers'
 * calibration (syscfg SpTS). The AOP itself only loads the amplifier's
 * brownout firmware (PAC) and calibrates its current sense; it does not
 * protect the speaker. Linux has none of that, so the cap is the only
 * protection, and it holds for any signal: AMP_GAIN stays at iOS's value and
 * nothing else sets the level.
 */
#define AOP_BTM_VOL_0DB		409		/* control steps from -102.25 dB to 0 dB */
#define AOP_BTM_VOL_MAX		(AOP_BTM_VOL_0DB - 12 * 4)	/* -12 dB */
#define AOP_BTM_VOL_DEFAULT	(AOP_BTM_VOL_0DB - 30 * 4)	/* -30 dB */

static const DECLARE_TLV_DB_SCALE(aop_btm_vol_tlv, -10225, 25, 0);

/*
 * One of the bottom amplifier's properties. The firmware stores it even when
 * the node is not up yet, and returns a status other than 0 then; the node
 * takes it once it configures the amplifier.
 */
static int aop_btm_set(struct aop_audio *audio, u32 prop, u32 val, const char *what)
{
	struct aop_audio_mclk call = {
		.dev = cpu_to_le32(AOP_AUDIO_DEV_BTM),
		.prop = cpu_to_le32(prop),
		.size = cpu_to_le32(sizeof(__le32)),
		.on = cpu_to_le32(val),
	};
	u32 status = 0;
	int ret;

	aop_audio_hdr(&call.hdr, AOP_AUDIO_CALL_SET_PROP, sizeof(call));
	aop_audio_checksum(audio, &call.hdr, sizeof(call));
	ret = apple_aop_call_status(&audio->service, AOP_AUDIO_COMMAND, &call, sizeof(call),
				    NULL, 0, &status);
	if (ret)
		dev_err(audio->dev, "bottom amplifier %s: %d\n", what, ret);
	else if (status)
		/* stored, but the amplifier did not take it (yet) */
		dev_dbg(audio->dev, "bottom amplifier %s: status %#x\n", what, status);
	return ret;
}

/* AMP_VOL_PCM for a control value: 1/8 dB, two's complement in 11 bits */
static u32 aop_btm_vol_raw(unsigned int vol)
{
	return ((int)min_t(unsigned int, vol, AOP_BTM_VOL_MAX) - AOP_BTM_VOL_0DB) * 2 & 0x7ff;
}

static int aop_btm_apply(struct aop_audio *audio)
{
	guard(mutex)(&audio->btm_lock);
	return aop_btm_set(audio, AOP_AMP_PROP_VOL_PCM, aop_btm_vol_raw(audio->btm_vol),
			   "volume") ?:
	       aop_btm_set(audio, AOP_AMP_PROP_GAIN_PCM, AOP_BTM_GAIN_IOS, "gain");
}

static int aop_btm_vol_info(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = AOP_BTM_VOL_MAX;
	return 0;
}

static int aop_btm_vol_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *uc)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);

	guard(mutex)(&audio->btm_lock);
	uc->value.integer.value[0] = audio->btm_vol;
	return 0;
}

static int aop_btm_vol_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *uc)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct aop_audio *audio = snd_soc_component_get_drvdata(component);
	long v = uc->value.integer.value[0];
	int ret;

	if (v < 0 || v > AOP_BTM_VOL_MAX)
		return -EINVAL;
	guard(mutex)(&audio->btm_lock);
	if (v == audio->btm_vol)
		return 0;
	ret = aop_btm_set(audio, AOP_AMP_PROP_VOL_PCM, aop_btm_vol_raw(v), "volume");
	if (ret)
		return ret;
	audio->btm_vol = v;
	return 1;
}

static const struct snd_kcontrol_new aop_audio_speaker_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE | SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.tlv.p = aop_btm_vol_tlv,
		.info = aop_btm_vol_info,
		.get = aop_btm_vol_get,
		.put = aop_btm_vol_put,
	},
};

static const struct snd_soc_dapm_widget aop_audio_speaker_widgets[] = {
	SND_SOC_DAPM_AIF_IN("RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0, aop_audio_speaker_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route aop_audio_speaker_routes[] = {
	{ "AMP", NULL, "RX" },
	{ "SPK", NULL, "AMP" },
};

static const struct snd_soc_component_driver aop_audio_speaker_component = {
	.controls = aop_audio_speaker_controls,
	.num_controls = ARRAY_SIZE(aop_audio_speaker_controls),
	.dapm_widgets = aop_audio_speaker_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aop_audio_speaker_widgets),
	.dapm_routes = aop_audio_speaker_routes,
	.num_dapm_routes = ARRAY_SIZE(aop_audio_speaker_routes),
};

/* Off by default: the actuator plays only what is meant for it */
static const struct snd_kcontrol_new aop_audio_haptic_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const struct snd_soc_dapm_widget aop_audio_amp_widgets[] = {
	SND_SOC_DAPM_AIF_IN("RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUT_DRV_E("AMP", SND_SOC_NOPM, 0, 0, NULL, 0, aop_audio_amp_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_SWITCH("Haptics", SND_SOC_NOPM, 0, 0, &aop_audio_haptic_switch),
	SND_SOC_DAPM_OUT_DRV_E("HAPTIC AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			       aop_audio_haptic_event,
			       SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("HAPTIC"),
};

static const struct snd_soc_dapm_route aop_audio_amp_routes[] = {
	{ "AMP", NULL, "RX" },
	{ "SPK", NULL, "AMP" },
	{ "Haptics", "Switch", "RX" },
	{ "HAPTIC AMP", NULL, "Haptics" },
	{ "HAPTIC", NULL, "HAPTIC AMP" },
};

static const struct snd_soc_component_driver aop_audio_amp_component = {
	.dapm_widgets = aop_audio_amp_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aop_audio_amp_widgets),
	.dapm_routes = aop_audio_amp_routes,
	.num_dapm_routes = ARRAY_SIZE(aop_audio_amp_routes),
};

/* The amplifier listens on the codec's bus as the AOP set it up itself */
static struct snd_soc_dai_driver aop_audio_amp_dai = {
	.name = "aop-bottom-amp",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 16,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int aop_audio_mclk_prepare(struct clk_hw *hw)
{
	return aop_audio_mclk(to_aop_audio(hw), true);
}

static void aop_audio_mclk_unprepare(struct clk_hw *hw)
{
	aop_audio_mclk(to_aop_audio(hw), false);
}

static unsigned long aop_audio_mclk_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	return AOP_T8020_MCLK_RATE;
}

static const struct clk_ops aop_audio_mclk_ops = {
	.prepare = aop_audio_mclk_prepare,
	.unprepare = aop_audio_mclk_unprepare,
	.recalc_rate = aop_audio_mclk_recalc_rate,
};

static int aop_audio_clk_prepare(struct clk_hw *hw)
{
	struct aop_audio *audio = to_aop_audio(hw);

	if (!audio->rate)
		return -EINVAL;
	return aop_audio_pdm_clock(audio, AOP_AUDIO_PDM_CLOCK_START, audio->rate);
}

static void aop_audio_clk_unprepare(struct clk_hw *hw)
{
	aop_audio_pdm_clock(to_aop_audio(hw), AOP_AUDIO_PDM_CLOCK_STOP, 0);
}

static unsigned long aop_audio_clk_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	return to_aop_audio(hw)->rate;
}

static int aop_audio_clk_determine_rate(struct clk_hw *hw,
					struct clk_rate_request *req)
{
	req->rate = clamp_t(unsigned long, req->rate, 1, U32_MAX);
	return 0;
}

static int aop_audio_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long parent_rate)
{
	to_aop_audio(hw)->rate = rate;
	return 0;
}

static const struct clk_ops aop_audio_clk_ops = {
	.prepare = aop_audio_clk_prepare,
	.unprepare = aop_audio_clk_unprepare,
	.recalc_rate = aop_audio_clk_recalc_rate,
	.determine_rate = aop_audio_clk_determine_rate,
	.set_rate = aop_audio_clk_set_rate,
};

/*
 * The A13's codec MCLK is a client manager of its own, 'acmm': 'pwrd' starts
 * it, 'idle' stops it, as iOS's codec driver asks before it touches the
 * codec. The codec runs its speaker bus port from it, 250 bit clocks a
 * 48 kHz frame at one bit clock an MCLK cycle: 12 MHz.
 */
static int aop_audio_acmm_prepare(struct clk_hw *hw)
{
	return aop_audio_client_request(to_aop_audio(hw), AOP_AUDIO_DEV_ACMM,
					AOP_AUDIO_STATE_PWRD, "codec MCLK on");
}

static void aop_audio_acmm_unprepare(struct clk_hw *hw)
{
	aop_audio_client_request(to_aop_audio(hw), AOP_AUDIO_DEV_ACMM,
				 AOP_AUDIO_STATE_IDLE, "codec MCLK off");
}

static unsigned long aop_audio_acmm_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	return AOP_T8030_MCLK_RATE;
}

static const struct clk_ops aop_audio_acmm_ops = {
	.prepare = aop_audio_acmm_prepare,
	.unprepare = aop_audio_acmm_unprepare,
	.recalc_rate = aop_audio_acmm_recalc_rate,
};

/*
 * The A13: the codec's MCLK as a clock, the speaker bus and the bottom
 * amplifier behind 'apac'.
 */
static int aop_audio_t8030_probe(struct platform_device *pdev, struct aop_audio *audio)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = { .ops = &aop_audio_acmm_ops };
	int ret;

	ret = aop_audio_attach_dev(audio, AOP_AUDIO_DEV_APAC, "attach apac");
	/* as mca0 on the A12: attached by an earlier bind, it stays so */
	if (ret == -EIO)
		dev_dbg(dev, "apac was attached before\n");
	else if (ret)
		return ret;

	ret = aop_audio_attach_dev(audio, AOP_AUDIO_DEV_ACMM, "attach acmm");
	if (ret == -EIO)
		dev_dbg(dev, "acmm was attached before\n");
	else if (ret)
		return ret;

	mutex_init(&audio->btm_lock);
	audio->btm_vol = AOP_BTM_VOL_DEFAULT;
	platform_set_drvdata(pdev, audio);

	if (of_property_present(dev->of_node, "#clock-cells")) {
		init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-acmm", dev_name(dev));
		if (!init.name)
			return -ENOMEM;
		audio->hw.init = &init;
		ret = devm_clk_hw_register(dev, &audio->hw);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register the codec MCLK\n");
		ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &audio->hw);
		if (ret)
			return ret;
	}

	if (of_property_present(dev->of_node, "#sound-dai-cells")) {
		/* the bottom amplifier low before anything can start it */
		aop_btm_apply(audio);
		ret = devm_snd_soc_register_component(dev, &aop_audio_speaker_component,
						      &aop_audio_amp_dai, 1);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register the speaker bus\n");
	}

	return devm_of_platform_populate(dev);
}

static int aop_audio_probe(struct platform_device *pdev)
{
	const struct apple_aop_service *service = dev_get_platdata(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.ops = &aop_audio_clk_ops,
		/* the rate goes to the firmware with the start word */
		.flags = CLK_SET_RATE_GATE,
	};
	struct aop_audio_attach attach = {};
	bool amp;
	struct aop_audio *audio;
	int ret;

	if (!service)
		return -ENODEV;

	/* No clock (the A12Z, the iPad 8): only the children */
	if (!of_property_present(dev->of_node, "#clock-cells"))
		return devm_of_platform_populate(dev);

	audio = devm_kzalloc(dev, sizeof(*audio), GFP_KERNEL);
	if (!audio)
		return -ENOMEM;
	audio->dev = dev;
	audio->service = *service;
	/* The A10X firmware takes the clock as a direct command. */
	audio->direct_clock = of_device_is_compatible(dev->of_node,
						       "apple,t8011-aop-audio");
	/* The A11's firmware clocks the iPhone 8's codec the same way. */
	audio->t8020 = of_device_is_compatible(dev->of_node, "apple,t8020-aop-audio") ||
		       of_device_is_compatible(dev->of_node, "apple,t8015-aop-audio");
	audio->t8030 = of_device_is_compatible(dev->of_node, "apple,t8030-aop-audio");
	if (audio->t8030)
		return aop_audio_t8030_probe(pdev, audio);

	if (!audio->direct_clock) {
		u32 target = audio->t8020 ? AOP_AUDIO_DEV_MCA0 : AOP_AUDIO_DEV_PDM0;

		attach.dev = cpu_to_le32(target);
		aop_audio_hdr(&attach.hdr, AOP_AUDIO_CALL_ATTACH, sizeof(attach));
		ret = aop_audio_call(audio, &attach, sizeof(attach),
				     audio->t8020 ? "attach mca0" : "attach pdm0");
		/*
		 * The firmware refuses a second attach and knows no detach: a
		 * device attached by an earlier bind of this driver stays so.
		 */
		if (ret == -EIO && audio->t8020)
			dev_dbg(dev, "mca0 was attached before\n");
		else if (ret)
			return ret;
	}
	if (audio->t8020) {
		init.ops = &aop_audio_mclk_ops;
		init.flags = 0;
	}
	platform_set_drvdata(pdev, audio);

	/* A board whose AOP runs a speaker amplifier says so with #sound-dai-cells */
	amp = audio->t8020 && of_property_present(dev->of_node, "#sound-dai-cells");
	if (amp) {
		ret = aop_audio_attach_dev(audio, AOP_AUDIO_DEV_AMPM, "attach AmpM");
		/* as mca0: attached by an earlier bind, it stays so */
		if (ret == -EIO)
			dev_dbg(dev, "AmpM was attached before\n");
		else if (ret)
			return ret;
		ret = devm_snd_soc_register_component(dev, &aop_audio_amp_component,
						      &aop_audio_amp_dai, 1);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register the amplifier\n");
	}

	init.name = devm_kasprintf(dev, GFP_KERNEL, audio->t8020 ? "%s-mclk" : "%s-pdm",
				   dev_name(dev));
	if (!init.name)
		return -ENOMEM;
	audio->hw.init = &init;
	ret = devm_clk_hw_register(dev, &audio->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the clock\n");

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &audio->hw);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static const struct of_device_id aop_audio_of_match[] = {
	{ .compatible = "apple,t8010-aop-audio" },
	{ .compatible = "apple,t8015-aop-audio" },
	{ .compatible = "apple,t8020-aop-audio" },
	{ .compatible = "apple,t8027-aop-audio" },
	{ .compatible = "apple,t8030-aop-audio" },
	{}
};
MODULE_DEVICE_TABLE(of, aop_audio_of_match);

static struct platform_driver aop_audio_driver = {
	.driver = {
		.name = "apple-aop-audio",
		.of_match_table = aop_audio_of_match,
	},
	.probe = aop_audio_probe,
};
module_platform_driver(aop_audio_driver);

MODULE_DESCRIPTION("Apple AOP audio service clocks");
MODULE_LICENSE("Dual MIT/GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple Taptic forensics: silent in-kernel PCM source (TDM on/off A/B).
 *
 * Opens card 0's first playback PCM from the kernel, streams zeros, and
 * thereby proves the MCA1/TDM frame path alive without any userspace
 * audio stack (the hardware-check initramfs has none). No audio
 * content: the buffer is all silence. The stream runs until this
 * module is removed.
 *
 * Sustain comes from ALSA-core auto-silence in free-running mode
 * (silence_size >= boundary, silence_threshold = 0) plus
 * stop_threshold >= boundary so the core never auto-XRUNs: each
 * period completion refills the just-played span with zeros, no
 * writer needed. No thread, no workqueue, no timer — teardown is
 * the same DROP + release as the one-shot design.
 *
 * TEST-BRANCH ONLY. Never merge: a debug instrument, not a driver.
 */

#include <linux/module.h>
#include <linux/delay.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define SILENCE_FRAMES	1024	/* 2ch S16LE: 4 KiB per write, ~21 ms */

static struct snd_pcm_substream *pss;
static struct file fake_file;
static u8 silence[SILENCE_FRAMES * 2 * 2];
static int init_count;

static const char *state_name(snd_pcm_state_t st)
{
	switch (st) {
	case SNDRV_PCM_STATE_OPEN: return "OPEN";
	case SNDRV_PCM_STATE_SETUP: return "SETUP";
	case SNDRV_PCM_STATE_PREPARED: return "PREPARED";
	case SNDRV_PCM_STATE_RUNNING: return "RUNNING";
	case SNDRV_PCM_STATE_XRUN: return "XRUN";
	case SNDRV_PCM_STATE_DRAINING: return "DRAINING";
	case SNDRV_PCM_STATE_PAUSED: return "PAUSED";
	case SNDRV_PCM_STATE_SUSPENDED: return "SUSPENDED";
	case SNDRV_PCM_STATE_DISCONNECTED: return "DISCONNECTED";
	default: return "?";
	}
}

#define LOGSTATE(tag) \
	pr_info("apple-pcmsilence: [%s] state=%s refcount=%u\n", tag, \
		state_name(snd_pcm_get_state(pss)), \
		(unsigned)pss->ref_count)

static void single_mask(struct snd_mask *m, unsigned int bit)
{
	memset(m, 0, sizeof(*m));
	m->bits[bit / 32] = 1U << (bit % 32);
}

static void single_interval(struct snd_interval *i, unsigned int v)
{
	i->min = v;
	i->max = v;
	i->openmin = 0;
	i->openmax = 0;
	i->integer = 1;
	i->empty = 0;
}

/* No feeder thread by design: ALSA-core free-running auto-silence
 * (sw_params: silence_size >= boundary, stop_threshold >= boundary)
 * refills each played period with zeros on every pointer advance, so
 * RUNNING sustains with no writer. A feeder kthread is unnecessary —
 * and its kthread_stop teardown oopsed on unload (stale/non-kthread
 * task), so no thread of any kind lives here. */

static int __init pcmsilence_init(void)
{
	struct snd_card *card;
	struct snd_device *dev;
	struct snd_pcm *pcm = NULL;
	struct snd_pcm_hw_params *params;
	snd_pcm_sframes_t got;
	int ret, i;

	memset(&fake_file, 0, sizeof(fake_file));

	pr_info("apple-pcmsilence: init #%d\n", ++init_count);

	card = snd_card_ref(0);
	if (!card) {
		pr_err("apple-pcmsilence: no card 0\n");
		return -ENODEV;
	}
	list_for_each_entry(dev, &card->devices, list) {
		struct snd_pcm *p;

		if (dev->type != SNDRV_DEV_PCM)
			continue;
		p = dev->device_data;
		if (p->streams[SNDRV_PCM_STREAM_PLAYBACK].substream_count)
			pcm = p;
		if (pcm)
			break;
	}
	if (!pcm) {
		pr_err("apple-pcmsilence: no playback PCM on card 0\n");
		ret = -ENODEV;
		goto out_card;
	}
	ret = snd_pcm_open_substream(pcm, SNDRV_PCM_STREAM_PLAYBACK,
				     &fake_file, &pss);
	if (ret) {
		pr_err("apple-pcmsilence: open %d\n", ret);
		goto out_card;
	}
	if (pss->ref_count > 1) {
		/* A previous instance already owns the stream (e.g. a
		 * retried insmod): do nothing, keep it running. */
		pr_info("apple-pcmsilence: stream already owned, ignoring duplicate init\n");
		snd_pcm_release_substream(pss);
		pss = NULL;
		snd_card_unref(card);
		return 0;
	}
	LOGSTATE("opened");
	params = kzalloc(sizeof(*params), GFP_KERNEL);
	if (!params) {
		ret = -ENOMEM;
		goto out_sub;
	}
	_snd_pcm_hw_params_any(params);
	single_mask(hw_param_mask(params, SNDRV_PCM_HW_PARAM_ACCESS),
		    SNDRV_PCM_ACCESS_RW_INTERLEAVED);
	single_mask(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
		    SNDRV_PCM_FORMAT_S16_LE);
	single_mask(hw_param_mask(params, SNDRV_PCM_HW_PARAM_SUBFORMAT),
		    SNDRV_PCM_SUBFORMAT_STD);
	single_interval(hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS),
			2);
	single_interval(hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE),
			48000);
	single_interval(hw_param_interval(params,
					  SNDRV_PCM_HW_PARAM_PERIOD_SIZE),
			SILENCE_FRAMES);
	single_interval(hw_param_interval(params,
					  SNDRV_PCM_HW_PARAM_BUFFER_SIZE),
			SILENCE_FRAMES * 4);
	ret = snd_pcm_kernel_ioctl(pss, SNDRV_PCM_IOCTL_HW_PARAMS, params);
	kfree(params);
	if (ret) {
		pr_err("apple-pcmsilence: hw_params %d\n", ret);
		goto out_sub;
	}
	LOGSTATE("hw_params");
	ret = snd_pcm_kernel_ioctl(pss, SNDRV_PCM_IOCTL_PREPARE, NULL);
	if (ret) {
		pr_err("apple-pcmsilence: prepare %d\n", ret);
		goto out_sub;
	}
	LOGSTATE("prepared");
	/* Free-running auto-silence: the core refills each just-played
	 * period with zeros on every pointer advance (free-running mode:
	 * silence_size >= boundary, silence_threshold must be 0), and a
	 * stop_threshold >= boundary makes the auto-XRUN branch
	 * unreachable (avail is always < boundary). Placed after PREPARE:
	 * prepare/reset only clears silence counters, not thresholds. */
	{
		struct snd_pcm_sw_params sw;

		memset(&sw, 0, sizeof(sw));
		sw.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
		sw.period_step = 1;
		sw.avail_min = SILENCE_FRAMES;
		sw.start_threshold = 1;
		sw.stop_threshold = pss->runtime->boundary;
		sw.silence_threshold = 0;
		sw.silence_size = pss->runtime->boundary;
		ret = snd_pcm_kernel_ioctl(pss, SNDRV_PCM_IOCTL_SW_PARAMS, &sw);
		if (ret) {
			pr_err("apple-pcmsilence: sw_params %d\n", ret);
			goto out_sub;
		}
		pr_info("apple-pcmsilence: sw_params ok boundary=%lu stop=%lu sil_size=%lu\n",
			(unsigned long)sw.boundary,
			(unsigned long)sw.stop_threshold,
			(unsigned long)sw.silence_size);
	}
	/* A playback stream cannot START empty (pre_start returns -EPIPE
	 * with zero frames queued). Pre-fill two periods of silence first;
	 * the write just fills the DMA buffer while PREPARED. */
	for (i = 0; i < 2; i++) {
		got = snd_pcm_kernel_write(pss, silence, SILENCE_FRAMES);
		if (got != SILENCE_FRAMES) {
			pr_err("apple-pcmsilence: prefill %ld\n", (long)got);
			ret = got < 0 ? (int)got : -EIO;
			goto out_sub;
		}
	}
	LOGSTATE("prefilled");
	/* The prefill writes may already have kicked the stream into
	 * RUNNING (write path auto-starts at start_threshold). Only
	 * START explicitly from PREPARED; an -EBADFD from START with a
	 * RUNNING stream is success, not failure. */
	if (snd_pcm_get_state(pss) != SNDRV_PCM_STATE_RUNNING) {
		ret = snd_pcm_kernel_ioctl(pss, SNDRV_PCM_IOCTL_START, NULL);
		if (ret) {
			if (ret == -EBADFD &&
			    snd_pcm_get_state(pss) == SNDRV_PCM_STATE_RUNNING) {
				pr_info("apple-pcmsilence: auto-started, continuing\n");
				ret = 0;
			} else {
				pr_err("apple-pcmsilence: start %d\n", ret);
				goto out_sub;
			}
		}
	} else {
		pr_info("apple-pcmsilence: auto-started, continuing\n");
	}
	LOGSTATE("started");
	pr_info("apple-pcmsilence: silent 48k stereo stream RUNNING (free-running auto-silence sustains it)\n");
	snd_card_unref(card);
	return 0;

out_sub:
	snd_pcm_release_substream(pss);
	pss = NULL;
out_card:
	snd_card_unref(card);
	return ret;
}

static void __exit pcmsilence_exit(void)
{
	/* No thread to stop (design: prefill latches RUNNING, no feeder).
	 * DROP the stream, then release it. Order matters: DROP first so
	 * the DMA/substream is quiesced before release. */
	if (pss) {
		snd_pcm_kernel_ioctl(pss, SNDRV_PCM_IOCTL_DROP, NULL);
		snd_pcm_release_substream(pss);
		pss = NULL;
	}
	pr_info("apple-pcmsilence: stream stopped\n");
}

module_init(pcmsilence_init);
module_exit(pcmsilence_exit);

MODULE_DESCRIPTION("Silent in-kernel PCM source for Taptic TDM forensics");
MODULE_LICENSE("GPL");

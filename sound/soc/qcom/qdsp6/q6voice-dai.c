// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6voice.h>
#include "q6voice.h"

#define DRV_NAME	"q6voice-dai"

/* The PCM of the calls of the AP, between ALSA and the DSP */
struct q6voice_voip {
	/* Protect substream */
	spinlock_t lock;
	struct snd_pcm_substream *substream[2];
	bool running[2];
	/* Bytes the DSP took or gave, in the buffer */
	size_t pos[2];
};

struct q6voice_dai {
	struct q6voice *v;
	struct q6voice_voip voip;
};

static struct q6voice_dai *q6voice_dai_data(struct device *dev)
{
	return dev_get_drvdata(dev);
}

static enum q6voice_path_type q6voice_get_path(unsigned int dai_id)
{
	switch (dai_id) {
	case CS_VOICE:
		return Q6VOICE_PATH_VOICE;
	case VOICEMMODE1:
		return Q6VOICE_PATH_VOICEMMODE1;
	case VOLTE:
		return Q6VOICE_PATH_VOLTE;
	case VOIP_PCM:
		return Q6VOICE_PATH_VOIP;
	}

	return Q6VOICE_PATH_COUNT;
}

static int q6voice_dai_startup(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct q6voice *v = q6voice_dai_data(dai->dev)->v;
	enum q6voice_path_type path = q6voice_get_path(dai->driver->id);

	if (path == Q6VOICE_PATH_COUNT) {
		dev_err(dai->dev, "Invalid DAI ID %u\n", dai->driver->id);
		return -EINVAL;
	}

	/* The calls of the AP wait on the ports, see q6voice_dai_path_prepare() */
	if (path == Q6VOICE_PATH_VOIP)
		return 0;

	return q6voice_start(v, path, substream->stream);
}

/*
 * The DSP times the packets of the calls of the AP by the ports of the
 * devices: start these calls once the backends started the ports. Start
 * the others again too, after a hw_free.
 */
static int q6voice_dai_path_prepare(struct snd_pcm_substream *substream,
				    struct snd_soc_dai *dai)
{
	struct q6voice *v = q6voice_dai_data(dai->dev)->v;
	enum q6voice_path_type path = q6voice_get_path(dai->driver->id);
	int ret;

	if (path == Q6VOICE_PATH_COUNT)
		return -EINVAL;

	if (path == Q6VOICE_PATH_VOIP) {
		ret = q6voice_set_voip_rate(v, substream->runtime->rate);
		if (ret) {
			dev_err(dai->dev, "VoIP: rate %u does not suit the call: %d\n",
				substream->runtime->rate, ret);
			return ret;
		}
	}

	ret = q6voice_start(v, path, substream->stream);
	return ret == -EALREADY ? 0 : ret;
}

/*
 * The backends stop their ports before the frontend closes, and the DSP
 * keeps a port it stops under a running vocproc: its next start fails as
 * already started, and the call stays mute. Stop the call before, on the
 * hw_free of the frontend, which comes before the one of the backends.
 */
static int q6voice_dai_hw_free(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct q6voice *v = q6voice_dai_data(dai->dev)->v;
	enum q6voice_path_type path = q6voice_get_path(dai->driver->id);

	if (path != Q6VOICE_PATH_COUNT)
		q6voice_stop(v, path, substream->stream);
	return 0;
}

static void q6voice_dai_shutdown(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct q6voice *v = q6voice_dai_data(dai->dev)->v;
	enum q6voice_path_type path = q6voice_get_path(dai->driver->id);

	if (path == Q6VOICE_PATH_COUNT) {
		dev_err(dai->dev, "Invalid DAI ID %u\n", dai->driver->id);
		return;
	}

	q6voice_stop(v, path, substream->stream);
}

static struct snd_soc_dai_ops q6voice_dai_ops = {
	.startup = q6voice_dai_startup,
	.prepare = q6voice_dai_path_prepare,
	.hw_free = q6voice_dai_hw_free,
	.shutdown = q6voice_dai_shutdown,
};

static struct snd_soc_dai_driver q6voice_dais[] = {
	{
		.id = CS_VOICE,
		.name = "CS-VOICE",
		/* The constraints here are not really meaningful... */
		.playback = {
			.stream_name =	"CS-VOICE Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000,
			.rate_min =	8000,
			.rate_max =	8000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.capture = {
			.stream_name =	"CS-VOICE Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000,
			.rate_min =	8000,
			.rate_max =	8000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.ops = &q6voice_dai_ops,
	},
	{
		.id = VOICEMMODE1,
		.name = "VOICEMMODE1",
		/* The constraints here are not really meaningful... */
		.playback = {
			.stream_name =	"VOICEMMODE1 Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000,
			.rate_min =	8000,
			.rate_max =	8000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.capture = {
			.stream_name =	"VOICEMMODE1 Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000,
			.rate_min =	8000,
			.rate_max =	8000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.ops = &q6voice_dai_ops,
	},
	{
		.id = VOLTE,
		.name = "VOLTE",
		/* The constraints here are not really meaningful... */
		.playback = {
			.stream_name =	"VOLTE Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000,
			.rate_min =	8000,
			.rate_max =	8000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.capture = {
			.stream_name =	"VOLTE Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000,
			.rate_min =	8000,
			.rate_max =	8000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.ops = &q6voice_dai_ops,
	},
	{
		.id = VOIP_PCM,
		.name = "VOIP",
		/* PCM of narrow or wide band, one packet each 20ms */
		.playback = {
			.stream_name =	"VOIP Playback",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.rate_min =	8000,
			.rate_max =	16000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.capture = {
			.stream_name =	"VOIP Capture",
			.formats =	SNDRV_PCM_FMTBIT_S16_LE,
			.rates =	SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.rate_min =	8000,
			.rate_max =	16000,
			.channels_min =	1,
			.channels_max =	1,
		},
		.ops = &q6voice_dai_ops,
	},
};

/* FIXME: Use codec2codec instead */
static struct snd_pcm_hardware q6voice_dai_hardware = {
	.info =			SNDRV_PCM_INFO_INTERLEAVED,
	.buffer_bytes_max =	4096 * 2,
	.period_bytes_min =	2048,
	.period_bytes_max =	4096,
	.periods_min =		2,
	.periods_max =		4,
	.fifo_size =		0,
};

/* The DSP hands over and asks for 20ms of PCM at once */
#define Q6VOICE_VOIP_PACKET(runtime)	frames_to_bytes(runtime, (runtime)->rate / 50)
#define Q6VOICE_VOIP_PACKET_MAX		640

static const struct snd_pcm_hardware q6voice_voip_hardware = {
	.info =			SNDRV_PCM_INFO_INTERLEAVED |
				SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats =		SNDRV_PCM_FMTBIT_S16_LE,
	.rates =		SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
	.rate_min =		8000,
	.rate_max =		16000,
	.channels_min =		1,
	.channels_max =		1,
	.buffer_bytes_max =	Q6VOICE_VOIP_PACKET_MAX * 32,
	.period_bytes_min =	Q6VOICE_VOIP_PACKET_MAX / 2,
	.period_bytes_max =	Q6VOICE_VOIP_PACKET_MAX * 8,
	.periods_min =		2,
	.periods_max =		32,
	.fifo_size =		0,
};

static bool q6voice_is_voip(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	return snd_soc_rtd_to_cpu(rtd, 0)->driver->id == VOIP_PCM;
}

static void q6voice_voip_capture(void *priv, const void *data, size_t size)
{
	struct q6voice_voip *voip = priv;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	size_t pos, bytes, n;

	spin_lock_irqsave(&voip->lock, flags);
	substream = voip->substream[SNDRV_PCM_STREAM_CAPTURE];
	if (!substream || !READ_ONCE(voip->running[SNDRV_PCM_STREAM_CAPTURE])) {
		spin_unlock_irqrestore(&voip->lock, flags);
		return;
	}

	runtime = substream->runtime;
	bytes = snd_pcm_lib_buffer_bytes(substream);
	pos = voip->pos[SNDRV_PCM_STREAM_CAPTURE];
	size = min(size, bytes);
	n = min(size, bytes - pos);
	memcpy(runtime->dma_area + pos, data, n);
	memcpy(runtime->dma_area, data + n, size - n);
	WRITE_ONCE(voip->pos[SNDRV_PCM_STREAM_CAPTURE], (pos + size) % bytes);
	spin_unlock_irqrestore(&voip->lock, flags);

	snd_pcm_period_elapsed(substream);
}

static size_t q6voice_voip_playback(void *priv, void *data, size_t max)
{
	struct q6voice_voip *voip = priv;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned long flags;
	size_t pos, bytes, size, n;

	spin_lock_irqsave(&voip->lock, flags);
	substream = voip->substream[SNDRV_PCM_STREAM_PLAYBACK];
	if (!substream || !READ_ONCE(voip->running[SNDRV_PCM_STREAM_PLAYBACK]) ||
	    Q6VOICE_VOIP_PACKET(substream->runtime) > max) {
		spin_unlock_irqrestore(&voip->lock, flags);
		return 0;
	}

	runtime = substream->runtime;
	size = Q6VOICE_VOIP_PACKET(runtime);
	/* Without a packet of the app, the DSP plays its own silence */
	if (frames_to_bytes(runtime, snd_pcm_playback_hw_avail(runtime)) < size) {
		spin_unlock_irqrestore(&voip->lock, flags);
		return 0;
	}

	bytes = snd_pcm_lib_buffer_bytes(substream);
	pos = voip->pos[SNDRV_PCM_STREAM_PLAYBACK];
	n = min(size, bytes - pos);
	memcpy(data, runtime->dma_area + pos, n);
	memcpy(data + n, runtime->dma_area, size - n);
	WRITE_ONCE(voip->pos[SNDRV_PCM_STREAM_PLAYBACK], (pos + size) % bytes);
	spin_unlock_irqrestore(&voip->lock, flags);

	snd_pcm_period_elapsed(substream);
	return size;
}

static const struct q6voice_voip_ops q6voice_voip_ops = {
	.capture = q6voice_voip_capture,
	.playback = q6voice_voip_playback,
};

static struct q6voice_voip *q6voice_component_voip(struct snd_soc_component *c)
{
	return &q6voice_dai_data(c->dev)->voip;
}

static int q6voice_dai_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct q6voice_voip *voip = q6voice_component_voip(component);
	unsigned long flags;

	if (!q6voice_is_voip(substream)) {
		substream->runtime->hw = q6voice_dai_hardware;
		return 0;
	}

	substream->runtime->hw = q6voice_voip_hardware;
	/* The first packet of the DSP comes some 100 ms after the start */
	substream->wait_time = 1000;

	spin_lock_irqsave(&voip->lock, flags);
	voip->running[substream->stream] = false;
	voip->pos[substream->stream] = 0;
	voip->substream[substream->stream] = substream;
	spin_unlock_irqrestore(&voip->lock, flags);
	return 0;
}

static int q6voice_dai_close(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct q6voice_voip *voip = q6voice_component_voip(component);
	unsigned long flags;

	if (!q6voice_is_voip(substream))
		return 0;

	spin_lock_irqsave(&voip->lock, flags);
	voip->running[substream->stream] = false;
	voip->substream[substream->stream] = NULL;
	spin_unlock_irqrestore(&voip->lock, flags);
	return 0;
}

static int q6voice_dai_prepare(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct q6voice_voip *voip = q6voice_component_voip(component);
	unsigned long flags;

	if (!q6voice_is_voip(substream))
		return 0;

	spin_lock_irqsave(&voip->lock, flags);
	voip->pos[substream->stream] = 0;
	spin_unlock_irqrestore(&voip->lock, flags);
	return 0;
}

static int q6voice_dai_trigger(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream, int cmd)
{
	struct q6voice_voip *voip = q6voice_component_voip(component);

	if (!q6voice_is_voip(substream))
		return 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		WRITE_ONCE(voip->running[substream->stream], true);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		WRITE_ONCE(voip->running[substream->stream], false);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static snd_pcm_uframes_t q6voice_dai_pointer(struct snd_soc_component *component,
					     struct snd_pcm_substream *substream)
{
	struct q6voice_voip *voip = q6voice_component_voip(component);

	if (!q6voice_is_voip(substream))
		return 0;

	return bytes_to_frames(substream->runtime,
			       READ_ONCE(voip->pos[substream->stream]));
}

static int q6voice_dai_pcm_new(struct snd_soc_component *component,
			       struct snd_soc_pcm_runtime *rtd)
{
	if (snd_soc_rtd_to_cpu(rtd, 0)->driver->id != VOIP_PCM)
		return 0;

	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_VMALLOC, NULL,
				       0, 0);
	return 0;
}

static int q6voice_get_mixer(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol, bool capture)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	struct snd_soc_component *c = snd_soc_dapm_to_component(dapm);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice *v = q6voice_dai_data(c->dev)->v;
	enum q6voice_path_type path = q6voice_get_path(mc->shift);

	if (path == Q6VOICE_PATH_COUNT) {
		dev_err(c->dev, "Invalid DAI ID %u\n", mc->shift);
		return -EINVAL;
	}

	ucontrol->value.integer.value[0] =
		q6voice_get_port(v, path, capture) == mc->reg;
	return 0;
}

static int q6voice_put_mixer(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol, bool capture)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	struct snd_soc_component *c = snd_soc_dapm_to_component(dapm);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice *v = q6voice_dai_data(c->dev)->v;
	bool val = !!ucontrol->value.integer.value[0];
	enum q6voice_path_type path = q6voice_get_path(mc->shift);

	if (path == Q6VOICE_PATH_COUNT) {
		dev_err(c->dev, "Invalid DAI ID %u\n", mc->shift);
		return -EINVAL;
	}

	if (val)
		q6voice_set_port(v, path, capture, mc->reg);
	else if (q6voice_get_port(v, path, capture) == mc->reg)
		q6voice_set_port(v, path, capture, 0);

	snd_soc_dapm_mixer_update_power(dapm, kcontrol, val, NULL);
	return 1;
}

static int q6voice_get_mixer_capture(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_get_mixer(kcontrol, ucontrol, true);
}

static int q6voice_get_mixer_playback(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_get_mixer(kcontrol, ucontrol, false);
}

static int q6voice_put_mixer_capture(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_put_mixer(kcontrol, ucontrol, true);
}

static int q6voice_put_mixer_playback(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_put_mixer(kcontrol, ucontrol, false);
}

static int q6voice_dai_get_tx_mute(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = q6voice_dai_data(c->dev)->v;

	ucontrol->value.integer.value[0] = q6voice_get_tx_mute(v);
	return 0;
}

static int q6voice_dai_put_tx_mute(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = q6voice_dai_data(c->dev)->v;
	bool mute = !!ucontrol->value.integer.value[0];
	int ret;

	if (mute == q6voice_get_tx_mute(v))
		return 0;

	ret = q6voice_set_tx_mute(v, mute);
	return ret < 0 ? ret : 1;
}

/* The shift of the control tells capture (1) from playback (0) */
static int q6voice_dai_get_acdb_id(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct soc_mixer_control *mc = (void *)kcontrol->private_value;
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = q6voice_dai_data(c->dev)->v;

	ucontrol->value.integer.value[0] = q6voice_get_acdb_id(v, mc->shift);
	return 0;
}

static int q6voice_dai_put_acdb_id(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct soc_mixer_control *mc = (void *)kcontrol->private_value;
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = q6voice_dai_data(c->dev)->v;
	unsigned int id = ucontrol->value.integer.value[0];
	int ret;

	if (id > mc->max)
		return -EINVAL;
	if (id == q6voice_get_acdb_id(v, mc->shift))
		return 0;

	ret = q6voice_set_acdb_id(v, mc->shift, id);
	return ret < 0 ? ret : 1;
}

static int q6voice_dai_get_record(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = q6voice_dai_data(c->dev)->v;

	ucontrol->value.integer.value[0] = q6voice_get_record(v);
	return 0;
}

static int q6voice_dai_put_record(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *c = snd_kcontrol_chip(kcontrol);
	struct q6voice *v = q6voice_dai_data(c->dev)->v;
	bool record = !!ucontrol->value.integer.value[0];
	int ret;

	if (record == q6voice_get_record(v))
		return 0;

	ret = q6voice_set_record(v, record);
	return ret < 0 ? ret : 1;
}

static const struct snd_kcontrol_new q6voice_controls[] = {
	/* The calls go to the INCALL_RECORD_RX pseudo port while on */
	SOC_SINGLE_BOOL_EXT("Voice Record", 0,
			    q6voice_dai_get_record, q6voice_dai_put_record),
	SOC_SINGLE_BOOL_EXT("Voice Tx Mute", 0,
			    q6voice_dai_get_tx_mute, q6voice_dai_put_tx_mute),
	SOC_SINGLE_EXT("Voice Rx ACDB ID", SND_SOC_NOPM, 0, 255, 0,
		       q6voice_dai_get_acdb_id, q6voice_dai_put_acdb_id),
	SOC_SINGLE_EXT("Voice Tx ACDB ID", SND_SOC_NOPM, 1, 255, 0,
		       q6voice_dai_get_acdb_id, q6voice_dai_put_acdb_id),
};

static const struct snd_kcontrol_new cs_voice_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("PRI_MI2S_TX", PRIMARY_MI2S_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SEC_MI2S_TX", SECONDARY_MI2S_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("TERT_MI2S_TX", TERTIARY_MI2S_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUAT_MI2S_TX", QUATERNARY_MI2S_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUIN_MI2S_TX", QUINARY_MI2S_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SLIMBUS_0_TX", SLIMBUS_0_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("INT_BT_SCO_TX", INT_BT_SCO_TX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

static const struct snd_kcontrol_new voicemmode1_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("PRI_MI2S_TX", PRIMARY_MI2S_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SEC_MI2S_TX", SECONDARY_MI2S_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("TERT_MI2S_TX", TERTIARY_MI2S_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUAT_MI2S_TX", QUATERNARY_MI2S_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUIN_MI2S_TX", QUINARY_MI2S_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SLIMBUS_0_TX", SLIMBUS_0_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("INT_BT_SCO_TX", INT_BT_SCO_TX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

static const struct snd_kcontrol_new volte_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("PRI_MI2S_TX", PRIMARY_MI2S_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SEC_MI2S_TX", SECONDARY_MI2S_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("TERT_MI2S_TX", TERTIARY_MI2S_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUAT_MI2S_TX", QUATERNARY_MI2S_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUIN_MI2S_TX", QUINARY_MI2S_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SLIMBUS_0_TX", SLIMBUS_0_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("INT_BT_SCO_TX", INT_BT_SCO_TX, VOLTE, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

static const struct snd_kcontrol_new voip_tx_mixer_controls[] = {
	SOC_SINGLE_EXT("PRI_MI2S_TX", PRIMARY_MI2S_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SEC_MI2S_TX", SECONDARY_MI2S_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("TERT_MI2S_TX", TERTIARY_MI2S_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUAT_MI2S_TX", QUATERNARY_MI2S_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("QUIN_MI2S_TX", QUINARY_MI2S_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("SLIMBUS_0_TX", SLIMBUS_0_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
	SOC_SINGLE_EXT("INT_BT_SCO_TX", INT_BT_SCO_TX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_capture, q6voice_put_mixer_capture),
};

static const struct snd_kcontrol_new primary_mi2s_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", PRIMARY_MI2S_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", PRIMARY_MI2S_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", PRIMARY_MI2S_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", PRIMARY_MI2S_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new secondary_mi2s_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", SECONDARY_MI2S_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", SECONDARY_MI2S_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", SECONDARY_MI2S_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", SECONDARY_MI2S_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new tertiary_mi2s_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", TERTIARY_MI2S_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", TERTIARY_MI2S_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", TERTIARY_MI2S_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", TERTIARY_MI2S_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new quaternary_mi2s_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", QUATERNARY_MI2S_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", QUATERNARY_MI2S_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", QUATERNARY_MI2S_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", QUATERNARY_MI2S_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new quinary_mi2s_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", QUINARY_MI2S_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", QUINARY_MI2S_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", QUINARY_MI2S_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", QUINARY_MI2S_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new slimbus_0_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", SLIMBUS_0_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", SLIMBUS_0_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", SLIMBUS_0_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", SLIMBUS_0_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_kcontrol_new int_bt_sco_rx_mixer_controls[] = {
	SOC_SINGLE_EXT("CS-Voice", INT_BT_SCO_RX, CS_VOICE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoiceMMode1", INT_BT_SCO_RX, VOICEMMODE1, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoLTE", INT_BT_SCO_RX, VOLTE, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
	SOC_SINGLE_EXT("VoIP", INT_BT_SCO_RX, VOIP_PCM, 1, 0,
		       q6voice_get_mixer_playback, q6voice_put_mixer_playback),
};

static const struct snd_soc_dapm_widget q6voice_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("CS-VOICE_DL1", "CS-VOICE Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("CS-VOICE_UL1", "CS-VOICE Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("CS-Voice Capture Mixer", SND_SOC_NOPM, 0, 0,
			   cs_voice_tx_mixer_controls,
			   ARRAY_SIZE(cs_voice_tx_mixer_controls)),
	SND_SOC_DAPM_AIF_IN("VOICEMMODE1_DL1", "VOICEMMODE1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOICEMMODE1_UL1", "VOICEMMODE1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("VoiceMMode1 Capture Mixer", SND_SOC_NOPM, 0, 0,
			   voicemmode1_tx_mixer_controls,
			   ARRAY_SIZE(voicemmode1_tx_mixer_controls)),
	SND_SOC_DAPM_AIF_IN("VOLTE_DL1", "VOLTE Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOLTE_UL1", "VOLTE Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("VoLTE Capture Mixer", SND_SOC_NOPM, 0, 0,
			   volte_tx_mixer_controls,
			   ARRAY_SIZE(volte_tx_mixer_controls)),
	SND_SOC_DAPM_AIF_IN("VOIP_DL1", "VOIP Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOIP_UL1", "VOIP Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("VoIP Capture Mixer", SND_SOC_NOPM, 0, 0,
			   voip_tx_mixer_controls,
			   ARRAY_SIZE(voip_tx_mixer_controls)),
	SND_SOC_DAPM_MIXER("PRI_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   primary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(primary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SEC_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   secondary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(secondary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("TERT_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   tertiary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(tertiary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUAT_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   quaternary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(quaternary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("QUIN_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   quinary_mi2s_rx_mixer_controls,
			   ARRAY_SIZE(quinary_mi2s_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("SLIMBUS_0_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   slimbus_0_rx_mixer_controls,
			   ARRAY_SIZE(slimbus_0_rx_mixer_controls)),
	SND_SOC_DAPM_MIXER("INT_BT_SCO_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   int_bt_sco_rx_mixer_controls,
			   ARRAY_SIZE(int_bt_sco_rx_mixer_controls)),
};

static const struct snd_soc_dapm_route q6voice_dapm_routes[] = {
	{ "CS-Voice Capture Mixer",	"PRI_MI2S_TX",	"PRI_MI2S_TX" },
	{ "CS-Voice Capture Mixer",	"SEC_MI2S_TX",	"SEC_MI2S_TX" },
	{ "CS-Voice Capture Mixer",	"TERT_MI2S_TX",	"TERT_MI2S_TX" },
	{ "CS-Voice Capture Mixer",	"QUAT_MI2S_TX",	"QUAT_MI2S_TX" },
	{ "CS-Voice Capture Mixer",	"QUIN_MI2S_TX",	"QUIN_MI2S_TX" },
	{ "CS-Voice Capture Mixer",	"SLIMBUS_0_TX",	"SLIMBUS_0_TX" },
	{ "CS-Voice Capture Mixer",	"INT_BT_SCO_TX", "INT_BT_SCO_TX" },
	{ "CS-VOICE_UL1",		NULL,		"CS-Voice Capture Mixer" },
	{ "VoiceMMode1 Capture Mixer",	"PRI_MI2S_TX",	"PRI_MI2S_TX" },
	{ "VoiceMMode1 Capture Mixer",	"SEC_MI2S_TX",	"SEC_MI2S_TX" },
	{ "VoiceMMode1 Capture Mixer",	"TERT_MI2S_TX",	"TERT_MI2S_TX" },
	{ "VoiceMMode1 Capture Mixer",	"QUAT_MI2S_TX",	"QUAT_MI2S_TX" },
	{ "VoiceMMode1 Capture Mixer",	"QUIN_MI2S_TX",	"QUIN_MI2S_TX" },
	{ "VoiceMMode1 Capture Mixer",	"SLIMBUS_0_TX",	"SLIMBUS_0_TX" },
	{ "VoiceMMode1 Capture Mixer",	"INT_BT_SCO_TX", "INT_BT_SCO_TX" },
	{ "VOICEMMODE1_UL1",		NULL,		"VoiceMMode1 Capture Mixer" },

	{ "VoLTE Capture Mixer",	"PRI_MI2S_TX",	"PRI_MI2S_TX" },
	{ "VoLTE Capture Mixer",	"SEC_MI2S_TX",	"SEC_MI2S_TX" },
	{ "VoLTE Capture Mixer",	"TERT_MI2S_TX",	"TERT_MI2S_TX" },
	{ "VoLTE Capture Mixer",	"QUAT_MI2S_TX",	"QUAT_MI2S_TX" },
	{ "VoLTE Capture Mixer",	"QUIN_MI2S_TX",	"QUIN_MI2S_TX" },
	{ "VoLTE Capture Mixer",	"SLIMBUS_0_TX",	"SLIMBUS_0_TX" },
	{ "VoLTE Capture Mixer",	"INT_BT_SCO_TX", "INT_BT_SCO_TX" },
	{ "VOLTE_UL1",		NULL,		"VoLTE Capture Mixer" },

	{ "VoIP Capture Mixer",	"PRI_MI2S_TX",	"PRI_MI2S_TX" },
	{ "VoIP Capture Mixer",	"SEC_MI2S_TX",	"SEC_MI2S_TX" },
	{ "VoIP Capture Mixer",	"TERT_MI2S_TX",	"TERT_MI2S_TX" },
	{ "VoIP Capture Mixer",	"QUAT_MI2S_TX",	"QUAT_MI2S_TX" },
	{ "VoIP Capture Mixer",	"QUIN_MI2S_TX",	"QUIN_MI2S_TX" },
	{ "VoIP Capture Mixer",	"SLIMBUS_0_TX",	"SLIMBUS_0_TX" },
	{ "VoIP Capture Mixer",	"INT_BT_SCO_TX", "INT_BT_SCO_TX" },
	{ "VOIP_UL1",		NULL,		"VoIP Capture Mixer" },

	{ "PRI_MI2S_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "SEC_MI2S_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "TERT_MI2S_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "QUAT_MI2S_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "QUIN_MI2S_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "SLIMBUS_0_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "INT_BT_SCO_RX Voice Mixer",	"CS-Voice",	"CS-VOICE_DL1" },
	{ "PRI_MI2S_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "SEC_MI2S_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "TERT_MI2S_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "QUAT_MI2S_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "QUIN_MI2S_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "SLIMBUS_0_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "INT_BT_SCO_RX Voice Mixer",	"VoiceMMode1",	"VOICEMMODE1_DL1" },
	{ "PRI_MI2S_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "SEC_MI2S_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "TERT_MI2S_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "QUAT_MI2S_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "QUIN_MI2S_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "SLIMBUS_0_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "INT_BT_SCO_RX Voice Mixer",	"VoLTE",	"VOLTE_DL1" },
	{ "PRI_MI2S_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },
	{ "SEC_MI2S_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },
	{ "TERT_MI2S_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },
	{ "QUAT_MI2S_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },
	{ "QUIN_MI2S_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },
	{ "SLIMBUS_0_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },
	{ "INT_BT_SCO_RX Voice Mixer",	"VoIP",	"VOIP_DL1" },

	{ "PRI_MI2S_RX",		NULL,		"PRI_MI2S_RX Voice Mixer" },
	{ "SEC_MI2S_RX",		NULL,		"SEC_MI2S_RX Voice Mixer" },
	{ "TERT_MI2S_RX",		NULL,		"TERT_MI2S_RX Voice Mixer" },
	{ "QUAT_MI2S_RX",		NULL,		"QUAT_MI2S_RX Voice Mixer" },
	{ "QUIN_MI2S_RX",		NULL,		"QUIN_MI2S_RX Voice Mixer" },
	{ "SLIMBUS_0_RX",		NULL,		"SLIMBUS_0_RX Voice Mixer" },
	{ "INT_BT_SCO_RX",		NULL,		"INT_BT_SCO_RX Voice Mixer" },
};

static unsigned int q6voice_reg_read(struct snd_soc_component *component,
				     unsigned int reg)
{
	/* default value */
	return 0;
}

static int q6voice_reg_write(struct snd_soc_component *component,
			     unsigned int reg, unsigned int val)
{
	/* dummy */
	return 0;
}

/* The DAI IDs of the bindings leave gaps, look the DAI up by its ID */
static int q6voice_dai_of_xlate_dai_name(struct snd_soc_component *component,
					 const struct of_phandle_args *args,
					 const char **dai_name)
{
	unsigned int id = args->args[0];
	int i;

	for (i = 0; i < ARRAY_SIZE(q6voice_dais); i++) {
		if (q6voice_dais[i].id == id) {
			*dai_name = q6voice_dais[i].name;
			return 0;
		}
	}

	return -EINVAL;
}

static const struct snd_soc_component_driver q6voice_dai_component = {
	.name = DRV_NAME,
	.open = q6voice_dai_open,
	.close = q6voice_dai_close,
	.prepare = q6voice_dai_prepare,
	.trigger = q6voice_dai_trigger,
	.pointer = q6voice_dai_pointer,
	.pcm_new = q6voice_dai_pcm_new,
	.of_xlate_dai_name = q6voice_dai_of_xlate_dai_name,

	.controls = q6voice_controls,
	.num_controls = ARRAY_SIZE(q6voice_controls),

	.dapm_widgets = q6voice_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6voice_dapm_widgets),
	.dapm_routes = q6voice_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6voice_dapm_routes),
	.read = q6voice_reg_read,
	.write = q6voice_reg_write,

	/* Needs to probe after q6afe */
	.probe_order = SND_SOC_COMP_ORDER_LATE,
};

static int q6voice_dai_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct q6voice_dai *d;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	spin_lock_init(&d->voip.lock);

	d->v = q6voice_create(dev);
	if (IS_ERR(d->v))
		return PTR_ERR(d->v);

	dev_set_drvdata(dev, d);
	q6voice_set_voip_ops(d->v, &q6voice_voip_ops, &d->voip);

	return devm_snd_soc_register_component(dev, &q6voice_dai_component,
					       q6voice_dais,
					       ARRAY_SIZE(q6voice_dais));
}

static const struct of_device_id q6voice_dai_device_id[] = {
	{ .compatible = "qcom,q6voice-dais" },
	{},
};
MODULE_DEVICE_TABLE(of, q6voice_dai_device_id);

static struct platform_driver q6voice_dai_platform_driver = {
	.driver = {
		.name = "q6voice-dai",
		.of_match_table = of_match_ptr(q6voice_dai_device_id),
	},
	.probe = q6voice_dai_probe,
};
module_platform_driver(q6voice_dai_platform_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice DAI driver");
MODULE_LICENSE("GPL v2");

// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2018, Linaro Limited

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include "common.h"

#define SLIM_MAX_TX_PORTS 16
#define SLIM_MAX_RX_PORTS 16
#define WCD9335_DEFAULT_MCLK_RATE	9600000

struct apq8096_card_data {
	/* MSM8x74 internal BT voice link: 8 kHz (CVSD) or 16 kHz (mSBC) */
	unsigned int bt_sco_rate;
	/* Case with a piezo speaker: whether it is on, and may play */
	struct snd_soc_card *card;
	struct snd_soc_jack case_jack;
	struct snd_soc_jack_gpio case_gpio;
	struct notifier_block case_nb;
	bool case_present;
	bool case_enabled;
};

static const char *const bt_sco_rate_text[] = {
	"BTSCO_RATE_8KHZ", "BTSCO_RATE_16KHZ",
};

static SOC_ENUM_SINGLE_EXT_DECL(bt_sco_rate_enum, bt_sco_rate_text);

static int bt_sco_rate_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct apq8096_card_data *data = snd_soc_card_get_drvdata(card);

	ucontrol->value.enumerated.item[0] = data->bt_sco_rate == 16000;
	return 0;
}

static int bt_sco_rate_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct apq8096_card_data *data = snd_soc_card_get_drvdata(card);
	unsigned int rate;

	if (ucontrol->value.enumerated.item[0] > 1)
		return -EINVAL;

	rate = ucontrol->value.enumerated.item[0] ? 16000 : 8000;
	if (rate == data->bt_sco_rate)
		return 0;

	data->bt_sco_rate = rate;
	return 1;
}

static const struct snd_kcontrol_new apq8096_controls[] = {
	/* same name as the vendor msm8974 machine driver */
	SOC_ENUM_EXT("Internal BTSCO SampleRate", bt_sco_rate_enum,
		     bt_sco_rate_get, bt_sco_rate_put),
};

static int apq8096_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				      struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	switch (cpu_dai->id) {
	case INT_BT_SCO_RX:
	case INT_BT_SCO_TX: {
		struct apq8096_card_data *data =
			snd_soc_card_get_drvdata(rtd->card);

		rate->min = rate->max = data->bt_sco_rate;
		channels->min = channels->max = 1;
		return 0;
	}
	default:
		break;
	}

	rate->min = rate->max = 48000;
	channels->min = channels->max = 2;

	return 0;
}

static int msm_snd_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	u32 rx_ch[SLIM_MAX_RX_PORTS], tx_ch[SLIM_MAX_TX_PORTS];
	u32 rx_ch_cnt = 0, tx_ch_cnt = 0;
	int ret = 0;

	ret = snd_soc_dai_get_channel_map(codec_dai,
				&tx_ch_cnt, tx_ch, &rx_ch_cnt, rx_ch);
	if (ret != 0 && ret != -ENOTSUPP) {
		pr_err("failed to get codec chan map, err:%d\n", ret);
		goto end;
	} else if (ret == -ENOTSUPP) {
		return 0;
	}

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL,
						  rx_ch_cnt, rx_ch);
	else
		ret = snd_soc_dai_set_channel_map(cpu_dai, tx_ch_cnt, tx_ch,
						  0, NULL);
	if (ret != 0 && ret != -ENOTSUPP)
		pr_err("Failed to set cpu chan map, err:%d\n", ret);
	else if (ret == -ENOTSUPP)
		ret = 0;
end:
	return ret;
}

static const struct snd_soc_ops apq8096_ops = {
	.hw_params = msm_snd_hw_params,
};

static int apq8096_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);

	/*
	 * Codec SLIMBUS configuration
	 * RX1, RX2, RX3, RX4, RX5, RX6, RX7, RX8, RX9, RX10, RX11, RX12, RX13
	 * TX1, TX2, TX3, TX4, TX5, TX6, TX7, TX8, TX9, TX10, TX11, TX12, TX13
	 * TX14, TX15, TX16
	 */
	unsigned int rx_ch[SLIM_MAX_RX_PORTS] = {144, 145, 146, 147, 148, 149,
					150, 151, 152, 153, 154, 155, 156};
	unsigned int tx_ch[SLIM_MAX_TX_PORTS] = {128, 129, 130, 131, 132, 133,
					    134, 135, 136, 137, 138, 139,
					    140, 141, 142, 143};

	snd_soc_dai_set_channel_map(codec_dai, ARRAY_SIZE(tx_ch),
					tx_ch, ARRAY_SIZE(rx_ch), rx_ch);

	snd_soc_dai_set_sysclk(codec_dai, 0, WCD9335_DEFAULT_MCLK_RATE,
				SNDRV_PCM_STREAM_PLAYBACK);

	return 0;
}

static void apq8096_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->be_hw_params_fixup = apq8096_be_hw_params_fixup;
			link->init = apq8096_init;
			link->ops = &apq8096_ops;
		}
	}
}

/*
 * With the pin off, DAPM keeps the line outputs and the amplifier of the
 * piezo speaker off too. Called with the mutex of the jack held.
 */
static void apq8096_update_case(struct apq8096_card_data *data)
{
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(data->card);

	if (data->case_present && data->case_enabled)
		snd_soc_dapm_enable_pin(dapm, "Piezo Speaker");
	else
		snd_soc_dapm_disable_pin(dapm, "Piezo Speaker");

	snd_soc_dapm_sync(dapm);
}

static int apq8096_case_notify(struct notifier_block *nb, unsigned long status,
			       void *jack)
{
	struct apq8096_card_data *data =
		container_of(nb, struct apq8096_card_data, case_nb);
	char *envp[] = { status ? "SOUND_CASE=1" : "SOUND_CASE=0", NULL };

	/* The jack also reports on resume */
	if (data->case_present == !!status)
		return NOTIFY_OK;

	data->case_present = status;
	apq8096_update_case(data);
	kobject_uevent_env(&data->card->dev->kobj, KOBJ_CHANGE, envp);

	return NOTIFY_OK;
}

static int apq8096_late_probe(struct snd_soc_card *card)
{
	struct apq8096_card_data *data = snd_soc_card_get_drvdata(card);
	int ret;

	if (!device_property_present(card->dev, "pantech,sound-case-gpios"))
		return 0;

	/* Not a line out, which would take the sound off the loudspeaker */
	ret = snd_soc_card_jack_new(card, "Sound Case Jack",
				    SND_JACK_MECHANICAL, &data->case_jack);
	if (ret)
		return ret;

	data->case_present = false;
	apq8096_update_case(data);

	data->case_nb.notifier_call = apq8096_case_notify;
	snd_soc_jack_notifier_register(&data->case_jack, &data->case_nb);

	/* The GPIO outlives the card, bound again after a restart of the ADSP */
	if (data->case_gpio.jack) {
		schedule_delayed_work(&data->case_gpio.work, 0);
		return 0;
	}

	data->case_gpio.gpiod_dev = card->dev;
	data->case_gpio.name = "pantech,sound-case";
	data->case_gpio.report = SND_JACK_MECHANICAL;
	data->case_gpio.debounce_time = 100;

	return snd_soc_jack_add_gpios(&data->case_jack, 1, &data->case_gpio);
}

static ssize_t sound_case_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct apq8096_card_data *data = snd_soc_card_get_drvdata(card);

	return sysfs_emit(buf, "%d\n", data->case_present);
}
static DEVICE_ATTR_RO(sound_case);

static ssize_t sound_case_enable_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct apq8096_card_data *data = snd_soc_card_get_drvdata(card);

	return sysfs_emit(buf, "%d\n", data->case_enabled);
}

static ssize_t sound_case_enable_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct apq8096_card_data *data = snd_soc_card_get_drvdata(card);
	bool enabled;
	int ret;

	ret = kstrtobool(buf, &enabled);
	if (ret)
		return ret;

	/* Without the card, its next bind takes the setting */
	if (!snd_soc_card_is_instantiated(card)) {
		data->case_enabled = enabled;
		return count;
	}

	mutex_lock(&data->case_jack.mutex);
	data->case_enabled = enabled;
	apq8096_update_case(data);
	mutex_unlock(&data->case_jack.mutex);

	return count;
}
static DEVICE_ATTR_RW(sound_case_enable);

static struct attribute *apq8096_attrs[] = {
	&dev_attr_sound_case.attr,
	&dev_attr_sound_case_enable.attr,
	NULL
};

static umode_t apq8096_attr_is_visible(struct kobject *kobj,
				       struct attribute *attr, int n)
{
	if (!device_property_present(kobj_to_dev(kobj), "pantech,sound-case-gpios"))
		return 0;

	return attr->mode;
}

static const struct attribute_group apq8096_group = {
	.attrs = apq8096_attrs,
	.is_visible = apq8096_attr_is_visible,
};
__ATTRIBUTE_GROUPS(apq8096);

static int apq8096_platform_probe(struct platform_device *pdev)
{
	struct apq8096_card_data *data;
	struct snd_soc_card *card;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc_obj(dev, *card);
	if (!card)
		return -ENOMEM;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->bt_sco_rate = 8000;
	data->case_enabled = true;
	data->card = card;
	snd_soc_card_set_drvdata(card, data);
	card->controls = apq8096_controls;
	card->num_controls = ARRAY_SIZE(apq8096_controls);

	card->driver_name = "apq8096";
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->late_probe = apq8096_late_probe;
	dev_set_drvdata(dev, card);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	apq8096_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id msm_snd_apq8096_dt_match[] = {
	{.compatible = "qcom,apq8096-sndcard"},
	{}
};

MODULE_DEVICE_TABLE(of, msm_snd_apq8096_dt_match);

static struct platform_driver msm_snd_apq8096_driver = {
	.probe  = apq8096_platform_probe,
	.driver = {
		.name = "msm-snd-apq8096",
		.of_match_table = msm_snd_apq8096_dt_match,
		.dev_groups = apq8096_groups,
	},
};
module_platform_driver(msm_snd_apq8096_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("APQ8096 ASoC Machine Driver");
MODULE_LICENSE("GPL");

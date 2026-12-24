// SPDX-License-Identifier: GPL-2.0-only
// MediaTek MT6763 with MT6356 PMIC audio

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "../../codecs/mt6356.h"
#include "mt6763-afe.h"

static const struct snd_soc_dapm_widget mt6763_widgets[] = {
	SND_SOC_DAPM_LINE("MD1 RX", NULL),
	SND_SOC_DAPM_LINE("MD1 TX", NULL),
	SND_SOC_DAPM_HP("Headphones", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_MIC("Internal Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
};

static const struct snd_soc_dapm_route mt6763_routes[] = {
	{ "PCM2 Playback", NULL, "MD1 RX" },
	{ "MD1 TX", NULL, "PCM2 Capture" },
	{ "Speaker", NULL, "DL1 Mono Mix" },
};

static const char * const mt6763_pcm_names[] = { "DL1", "VUL", "AWB", "PCM2" };

struct mt6763_card {
	struct snd_soc_card card;
	struct snd_soc_jack jack;
	struct notifier_block jack_nb;
	struct snd_soc_component *afe;
	struct snd_soc_component *codec_component;
	unsigned int route;
	unsigned int level;
	bool capture;
	bool playback_muted;
	struct snd_soc_jack_gpio hp_det;
	struct snd_soc_dai_link links[ARRAY_SIZE(mt6763_pcm_names)];
	struct snd_soc_dai_link_component cpus[ARRAY_SIZE(mt6763_pcm_names)];
	struct snd_soc_dai_link_component codec;
};

#include "mt6763-call.h"

static int mt6763_speech_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(rtd->card);
	struct mt6763_card *priv = container_of(rtd->card, struct mt6763_card, card);
	int ret;

	ret = snd_soc_dapm_disable_pin(dapm, "MD1 RX");
	if (ret)
		return ret;

	ret = snd_soc_dapm_disable_pin(dapm, "MD1 TX");
	if (ret)
		return ret;
	priv->afe = snd_soc_rtd_to_cpu(rtd, 0)->component;
	priv->codec_component = snd_soc_rtd_to_codec(rtd, 0)->component;
	priv->level = 1;
	return 0;
}

static void mt6763_speech_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct mt6763_card *priv = container_of(rtd->card, struct mt6763_card, card);

	guard(mutex)(&mt6763_call_lock);
	mt6763_call_close(priv);
	priv->afe = NULL;
	priv->codec_component = NULL;
}

static int mt6763_jack_status(void *data)
{
	struct snd_soc_pcm_runtime *rtd = data;
	struct mt6763_card *priv = container_of(rtd->card, struct mt6763_card, card);
	struct gpio_desc *detect = priv->hp_det.desc;
	unsigned int retry;
	int mic;

	if (gpiod_get_value_cansleep(detect) <= 0)
		return 0;

	/* Allow 500 ms for the contacts to settle, including GPIO debounce. */
	msleep(350);
	for (retry = 0; ; retry++) {
		if (gpiod_get_value_cansleep(detect) <= 0)
			return 0;
		if (snd_power_get_state(rtd->card->snd_card) != SNDRV_CTL_POWER_D0)
			return READ_ONCE(priv->jack.status);

		mic = mt6356_detect_headset_mic(snd_soc_rtd_to_codec(rtd, 0)->component);
		if (gpiod_get_value_cansleep(detect) <= 0)
			return 0;
		if (mic != -EBUSY)
			break;
		if (READ_ONCE(priv->jack.status) & SND_JACK_MICROPHONE)
			return SND_JACK_HEADSET;

		/*
		 * ACCDET shares the microphone bias with capture. Report the
		 * plug first so PCM2 or userspace can release the ADC. Retry
		 * for up to two seconds in the same GPIO worker, without
		 * holding DAPM or changing either capture path ourselves.
		 */
		if (!retry)
			snd_soc_jack_report(&priv->jack, SND_JACK_HEADPHONE, SND_JACK_HEADSET);
		if (retry == 10)
			return SND_JACK_HEADPHONE;
		msleep(200);
	}
	if (mic < 0)
		dev_warn_ratelimited(rtd->dev, "Microphone detection failed (%d)\n", mic);

	return mic > 0 ? SND_JACK_HEADSET : SND_JACK_HEADPHONE;
}

static int mt6763_jack_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct mt6763_card *priv = container_of(card, struct mt6763_card, card);
	int ret;

	ret = snd_soc_card_jack_new(card, "Headphone", SND_JACK_HEADSET, &priv->jack);
	if (ret)
		return ret;

	priv->hp_det = (struct snd_soc_jack_gpio) {
		.name = "hp-det",
		.report = SND_JACK_HEADPHONE,
		.debounce_time = 150,
	};
	ret = snd_jack_add_new_kctl(priv->jack.jack, "Headset Mic", SND_JACK_MICROPHONE);
	if (!ret) {
		priv->hp_det.report = SND_JACK_HEADSET;
		priv->hp_det.data = rtd;
		priv->hp_det.jack_status_check = mt6763_jack_status;
	} else {
		dev_warn(card->dev, "No microphone jack control (%d)\n", ret);
	}

	ret = snd_soc_jack_add_gpiods(card->dev, &priv->jack, 1, &priv->hp_det);
	if (ret)
		return ret;
	priv->jack_nb.notifier_call = mt6763_call_jack;
	snd_soc_jack_notifier_register(&priv->jack, &priv->jack_nb);
	return 0;
}

static void mt6763_jack_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct mt6763_card *priv = container_of(rtd->card, struct mt6763_card, card);

	snd_soc_jack_notifier_unregister(&priv->jack, &priv->jack_nb);
	snd_soc_jack_free_gpios(&priv->jack, 1, &priv->hp_det);
}

static int mt6763_mt6356_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *platform __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,platform", 0);
	struct device_node *codec __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,audio-codec", 0);
	struct mt6763_card *priv;
	struct snd_soc_card *card;
	int i, ret;

	if (!platform || !codec)
		return dev_err_probe(dev, -EINVAL, "missing platform or codec\n");

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	card = &priv->card;
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->controls = mt6763_call_controls;
	card->num_controls = ARRAY_SIZE(mt6763_call_controls);
	card->dai_link = priv->links;
	card->num_links = ARRAY_SIZE(priv->links);
	card->dapm_routes = mt6763_routes;
	card->num_dapm_routes = ARRAY_SIZE(mt6763_routes);
	card->dapm_widgets = mt6763_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(mt6763_widgets);
	if (of_property_present(dev->of_node, "hp-det-gpios")) {
		priv->links[0].init = mt6763_jack_init;
		priv->links[0].exit = mt6763_jack_exit;
	}

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	if (of_property_present(dev->of_node, "audio-routing")) {
		ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
		if (ret)
			return ret;
		card->fully_routed = true;
	}

	ret = snd_soc_card_of_parse_aux_devs(card, "aux-devs");
	if (ret)
		return ret;

	priv->codec.of_node = codec;
	priv->codec.dai_name = "mt6356-snd-codec-aif1";
	for (i = 0; i < card->num_links; i++) {
		struct snd_soc_dai_link *link = &priv->links[i];

		link->name = mt6763_pcm_names[i];
		link->stream_name = link->name;
		link->cpus = &priv->cpus[i];
		link->num_cpus = 1;
		link->cpus->of_node = platform;
		link->cpus->dai_name = link->name;
		link->playback_only = i == 0;
		link->capture_only = i == 1 || i == 2;
		if (i == 3) {
			link->no_pcm = 1;
			link->init = mt6763_speech_init;
			link->exit = mt6763_speech_exit;
		}

		/* Audio writeback taps DL1 inside the AFE, before the codec. */
		link->codecs = i == 2 ? &snd_soc_dummy_dlc : &priv->codec;
		link->num_codecs = 1;
	}

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id mt6763_mt6356_match[] = {
	{ .compatible = "mediatek,mt6763-mt6356-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_mt6356_match);

static struct platform_driver mt6763_mt6356_driver = {
	.probe = mt6763_mt6356_probe,
	.driver = {
		.name = "mt6763-mt6356",
		.of_match_table = mt6763_mt6356_match,
		.pm = &snd_soc_pm_ops,
	},
};
module_platform_driver(mt6763_mt6356_driver);

MODULE_DESCRIPTION("MediaTek MT6763 sound card with MT6356 codec");
MODULE_LICENSE("GPL");

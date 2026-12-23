// SPDX-License-Identifier: GPL-2.0-only
// MediaTek MT6763 with MT6356 PMIC audio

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

static int mt6763_jack_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct mt6763_card *priv = container_of(card, struct mt6763_card, card);
	int ret;

	/* The mechanical switch only indicates plug presence. */
	ret = snd_soc_card_jack_new(card, "Headphone", SND_JACK_HEADPHONE, &priv->jack);
	if (ret)
		return ret;

	priv->hp_det = (struct snd_soc_jack_gpio) {
		.name = "hp-det",
		.report = SND_JACK_HEADPHONE,
		.debounce_time = 150,
	};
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

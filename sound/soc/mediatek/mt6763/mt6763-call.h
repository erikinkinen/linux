/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CALL_H
#define __MT6763_CALL_H

/*
 * MT6763 has one MD1 and one hostless PCM2 path. Own both ends during
 * every operation so neither a WWAN restart nor card removal can leave a
 * stale callback or an open TX slot. Never hold the modem ring lock here.
 */
static DEFINE_MUTEX(mt6763_call_lock);
static const struct mt6763_speech_ops *mt6763_modem;
static void *mt6763_modem_data;
static struct mt6763_card *mt6763_owner;

static int mt6763_call_close(struct mt6763_card *priv)
{
	int ret, err;

	lockdep_assert_held(&mt6763_call_lock);
	if (priv != mt6763_owner)
		return 0;

	/* Local capture and playback shutdown must survive loss of MD1. */
	ret = mt6763_pcm2_capture(priv->afe, false);
	err = mt6763_pcm2_rate(priv->afe, 0);
	ret = ret ?: err;
	mt6356_speech_release(priv->codec_component);
	if (mt6763_modem) {
		err = mt6763_modem->stop(mt6763_modem_data);
		ret = ret ?: err;
	}
	mt6763_pcm2_release(priv->afe);
	mt6763_owner = NULL;
	priv->route = 0;
	priv->capture = false;
	return ret;
}

void mt6763_speech_attach(const struct mt6763_speech_ops *ops, void *data)
{
	guard(mutex)(&mt6763_call_lock);
	mt6763_modem = ops;
	mt6763_modem_data = data;
}
EXPORT_SYMBOL_GPL(mt6763_speech_attach);

void mt6763_speech_detach(void *data)
{
	guard(mutex)(&mt6763_call_lock);
	if (mt6763_modem_data != data)
		return;
	mt6763_modem = NULL;
	mt6763_modem_data = NULL;
	if (mt6763_owner)
		mt6763_call_close(mt6763_owner);
}
EXPORT_SYMBOL_GPL(mt6763_speech_detach);

static bool mt6763_jack_matches(struct mt6763_card *priv, unsigned int route)
{
	bool present = READ_ONCE(priv->jack.status) & SND_JACK_HEADPHONE;

	return present == (route == MT6763_HEADSET + 1);
}

static int mt6763_call_jack(struct notifier_block *nb, unsigned long status, void *data)
{
	struct mt6763_card *priv = container_of(nb, struct mt6763_card, jack_nb);

	guard(mutex)(&mt6763_call_lock);
	if (priv->route && !mt6763_jack_matches(priv, priv->route))
		mt6763_call_close(priv);
	return NOTIFY_OK;
}

static int mt6763_call_capture(struct mt6763_card *priv, bool enable)
{
	int ret, err;

	lockdep_assert_held(&mt6763_call_lock);
	if (enable) {
		if (!mt6763_jack_matches(priv, priv->route))
			return -ENODEV;
		ret = mt6763_modem->mute(mt6763_modem_data, true, false);
		if (!ret)
			ret = mt6763_pcm2_capture(priv->afe, true);
	} else {
		ret = mt6763_pcm2_capture(priv->afe, false);
		err = mt6763_modem->mute(mt6763_modem_data, true, true);
		ret = ret ?: err;
	}
	if (!ret)
		priv->capture = enable;
	return ret;
}

static int mt6763_call_configure(struct mt6763_card *priv, unsigned int route,
				 unsigned int level)
{
	struct mt6763_speech_gain gain;
	bool capture = priv->capture;
	int ret;

	lockdep_assert_held(&mt6763_call_lock);
	if (!mt6763_modem || !priv->afe)
		return -EHOSTDOWN;
	if (!mt6763_jack_matches(priv, route))
		return -ENODEV;
	if (!mt6763_owner) {
		ret = mt6763_pcm2_claim(priv->afe);
		if (ret)
			return ret;
		mt6763_owner = priv;
	} else if (priv != mt6763_owner) {
		return -EBUSY;
	}

	/* Hold both PCM slots silent while changing calibration or gain. */
	ret = mt6763_pcm2_rate(priv->afe, 0);
	if (!ret)
		ret = mt6763_modem->prepare(mt6763_modem_data, route - 1, level, &gain);
	if (!ret)
		ret = mt6356_speech_gain(priv->codec_component, route - 1, &gain);
	if (!ret && !mt6763_jack_matches(priv, route))
		ret = -ENODEV;
	if (!ret)
		ret = mt6763_pcm2_rate(priv->afe, gain.rate);
	if (!ret && !priv->playback_muted)
		ret = mt6763_modem->mute(mt6763_modem_data, false, false);
	if (!ret) {
		priv->route = route;
		if (capture)
			ret = mt6763_call_capture(priv, true);
	}
	if (ret)
		mt6763_call_close(priv);
	else
		priv->level = level;
	return ret;
}

static const char * const mt6763_routes_text[] = { "Off", "Earpiece", "Headset", "Speaker" };
static SOC_ENUM_SINGLE_EXT_DECL(mt6763_route_enum, mt6763_routes_text);

static struct mt6763_card *mt6763_control_card(struct snd_kcontrol *kcontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);

	return container_of(card, struct mt6763_card, card);
}

static int mt6763_route_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	guard(mutex)(&mt6763_call_lock);
	value->value.enumerated.item[0] = mt6763_control_card(kcontrol)->route;
	return 0;
}

static int mt6763_route_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct mt6763_card *priv = mt6763_control_card(kcontrol);
	unsigned int route = value->value.enumerated.item[0];

	if (route >= ARRAY_SIZE(mt6763_routes_text))
		return -EINVAL;
	guard(mutex)(&mt6763_call_lock);
	if (priv->route == route)
		return 0;
	if (!route)
		return mt6763_call_close(priv) ?: 1;
	if (priv->route)
		return -EBUSY;
	return mt6763_call_configure(priv, route, priv->level) ?: 1;
}

static int mt6763_capture_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	guard(mutex)(&mt6763_call_lock);
	value->value.integer.value[0] = mt6763_control_card(kcontrol)->capture;
	return 0;
}

static int mt6763_capture_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct mt6763_card *priv = mt6763_control_card(kcontrol);
	bool enable = value->value.integer.value[0];
	int ret;

	guard(mutex)(&mt6763_call_lock);
	if (enable == priv->capture)
		return 0;
	if (mt6763_owner != priv)
		return -ENOTCONN;
	ret = mt6763_call_capture(priv, enable);
	if (ret)
		mt6763_call_close(priv);
	return ret ?: 1;
}

/* The lowest factory step is audible. Keep receive mute independent of
 * the speech level and of the two transmit gates across reconfiguration.
 */
static int mt6763_playback_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	guard(mutex)(&mt6763_call_lock);
	value->value.integer.value[0] = !mt6763_control_card(kcontrol)->playback_muted;
	return 0;
}

static int mt6763_playback_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct mt6763_card *priv = mt6763_control_card(kcontrol);
	bool mute = !value->value.integer.value[0];
	int ret;

	guard(mutex)(&mt6763_call_lock);
	if (mute == priv->playback_muted)
		return 0;
	if (priv->route) {
		ret = mt6763_modem->mute(mt6763_modem_data, false, mute);
		if (ret) {
			mt6763_call_close(priv);
			return ret;
		}
	}
	priv->playback_muted = mute;
	return 1;
}

static int mt6763_level_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	guard(mutex)(&mt6763_call_lock);
	value->value.integer.value[0] = mt6763_control_card(kcontrol)->level;
	return 0;
}

static int mt6763_level_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct mt6763_card *priv = mt6763_control_card(kcontrol);
	long level = value->value.integer.value[0];

	if (level < 0 || level > 6)
		return -EINVAL;
	guard(mutex)(&mt6763_call_lock);
	if (priv->level == level)
		return 0;
	if (priv->route)
		return mt6763_call_configure(priv, priv->route, level) ?: 1;
	priv->level = level;
	return 1;
}

static const struct snd_kcontrol_new mt6763_call_controls[] = {
	SOC_ENUM_EXT("MD1 Speech Route", mt6763_route_enum, mt6763_route_get, mt6763_route_put),
	SOC_SINGLE_BOOL_EXT("MD1 Voice Capture Switch", 0, mt6763_capture_get, mt6763_capture_put),
	SOC_SINGLE_BOOL_EXT("MD1 Voice Playback Switch", 0,
			    mt6763_playback_get, mt6763_playback_put),
	SOC_SINGLE_EXT("MD1 Voice Playback Volume", SND_SOC_NOPM, 0, 6, 0,
		       mt6763_level_get, mt6763_level_put),
};

#endif

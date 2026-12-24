/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SND_SOC_MT6356_H
#define __SND_SOC_MT6356_H

#include <sound/mt6763-speech.h>

struct snd_soc_component;

int mt6356_detect_headset_mic(struct snd_soc_component *component);
int mt6356_speech_gain(struct snd_soc_component *component, enum mt6763_speech_route route,
		       const struct mt6763_speech_gain *gain);
void mt6356_speech_release(struct snd_soc_component *component);

#endif

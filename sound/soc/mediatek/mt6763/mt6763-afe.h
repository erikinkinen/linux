/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_AFE_H
#define __MT6763_AFE_H

struct snd_soc_component;

int mt6763_pcm2_claim(struct snd_soc_component *component);
int mt6763_pcm2_rate(struct snd_soc_component *component, unsigned int rate);
int mt6763_pcm2_capture(struct snd_soc_component *component, bool enable);
void mt6763_pcm2_release(struct snd_soc_component *component);

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOUND_MT6763_SPEECH_H
#define __SOUND_MT6763_SPEECH_H

#include <linux/kconfig.h>
#include <linux/types.h>

enum mt6763_speech_route {
	MT6763_HANDSET,
	MT6763_HEADSET,
	MT6763_SPEAKER,
	MT6763_ROUTES,
};

struct mt6763_speech_gain {
	unsigned int rate;
	u8 mic;
	s8 output_db;
};

/* The MT6293 rings are available only between HS2 and transport shutdown. */
struct mt6763_speech_ops {
	int (*prepare)(void *data, enum mt6763_speech_route route, unsigned int level,
		       struct mt6763_speech_gain *gain);
	int (*mute)(void *data, bool uplink, bool mute);
	int (*stop)(void *data);
};

#if IS_REACHABLE(CONFIG_SND_SOC_MT6763_MT6356)
void mt6763_speech_attach(const struct mt6763_speech_ops *ops, void *data);
void mt6763_speech_detach(void *data);
#else
static inline void mt6763_speech_attach(const struct mt6763_speech_ops *ops, void *data) {}
static inline void mt6763_speech_detach(void *data) {}
#endif

#endif

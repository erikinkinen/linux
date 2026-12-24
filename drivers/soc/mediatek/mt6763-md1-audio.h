/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_AUDIO_H
#define __MT6763_MD1_AUDIO_H

#define MD1_SPH_FILE "mediatek/mt6763/mt6293-speech.bin"
#define MD1_SPH_FILE_V3 "mediatek/mt6763/mt6293-speech-v3.bin"
#define MD1_SPH_LEVELS 7

/* SPH3 replaces the SPH2 selector with signed PGA gain in whole dB.
 * The following Gen93 speech parameter block is identical in both.
 */
struct md1_speech_preset {
	u8 mic;
	u8 agc;
	s8 output;
	u8 attenuation;
	struct md1_speech_config cfg;
};

struct md1_speech_bank {
	u8 signature[4];
	struct md1_speech_preset preset[MT6763_ROUTES][2][MD1_SPH_LEVELS];
};

/* Reject out-of-range PGA settings even if combined with a large digital
 * attenuation. Gain commands do not have a separate modem acknowledgment.
 */
static bool md1_speech_gain_valid(const struct md1_speech_preset *p,
				  enum mt6763_speech_route route, bool wide)
{
	int total = p->output - p->attenuation;

	if (p->output < -10 || p->attenuation > 40)
		return false;
	switch (route) {
	case MT6763_HANDSET:
		return p->output <= (wide ? 6 : 4);
	case MT6763_HEADSET:
		return p->output <= 2 && total <= -6;
	case MT6763_SPEAKER:
		return p->output <= -1 && total <= (wide ? -5 : -3);
	default:
		return false;
	}
}

static bool md1_speech_bank_valid(const struct firmware *fw, bool calibrated)
{
	const struct md1_speech_bank *bank = (const void *)fw->data;

	static_assert(sizeof(*bank) == 117772);
	if (fw->size != sizeof(*bank) ||
	    memcmp(bank->signature, calibrated ? "SPH3" : "SPH2", 4))
		return false;

	for (int route = 0; route < MT6763_ROUTES; route++) {
		for (int wide = 0; wide < 2; wide++) {
			int previous = INT_MIN;

			for (int level = 0; level < MD1_SPH_LEVELS; level++) {
				const struct md1_speech_preset *p;
				int total;

				p = &bank->preset[route][wide][level];

				if (p->mic > 5 || p->agc > 16 ||
				    get_unaligned_le16(p->cfg.data + 16) != (level << 4 | route) ||
				    le32_to_cpu(p->cfg.rate) != (wide ? 16000 : 8000) ||
				    !md1_speech_profile_valid(&p->cfg))
					return false;
				if (!calibrated) {
					int selector = level >= 3;

					if (p->output != selector || p->attenuation > 22 ||
					    (p->output && p->attenuation < 10))
						return false;
					continue;
				}

				total = p->output - p->attenuation;
				if (total < previous || !md1_speech_gain_valid(p, route, wide))
					return false;
				previous = total;
			}
		}
	}
	return true;
}

static int md1_audio_mute(void *data, bool uplink, bool mute)
{
	return md1_speech_submit(data, uplink ? MD1_SPH_UL_MUTE : MD1_SPH_DL_MUTE,
				 mute, NULL);
}

static int md1_audio_stop(void *data)
{
	int ret, err;

	ret = md1_audio_mute(data, true, true);
	err = md1_audio_mute(data, false, true);
	ret = ret ?: err;
	err = md1_speech_submit(data, MD1_SPH_OFF, 0, NULL);
	return ret ?: err;
}

static int md1_audio_prepare(void *data, enum mt6763_speech_route route, unsigned int level,
			     struct mt6763_speech_gain *gain)
{
	struct md1_speech *sp = data;
	struct mt6763_md1 *md = container_of(sp, struct mt6763_md1, speech);
	const struct firmware *fw __free(firmware) = NULL;
	const struct md1_speech_bank *bank;
	const struct md1_speech_preset *p;
	bool calibrated = true;
	unsigned int rate;
	int ret;

	if ((unsigned int)route >= MT6763_ROUTES || level >= MD1_SPH_LEVELS)
		return -EINVAL;
	ret = request_firmware_direct(&fw, MD1_SPH_FILE_V3, md->dev);
	if (ret == -ENOENT) {
		calibrated = false;
		ret = request_firmware_direct(&fw, MD1_SPH_FILE, md->dev);
	}
	if (ret)
		return ret;
	if (!md1_speech_bank_valid(fw, calibrated))
		return -EINVAL;

	scoped_guard(mutex, &sp->lock)
		rate = sp->codec_rate ?: 8000;
	if (rate != 8000 && rate != 16000)
		return -EINVAL;
	bank = (const void *)fw->data;
	p = &bank->preset[route][rate == 16000][level];
	ret = md1_audio_mute(sp, true, true);
	if (!ret)
		ret = md1_audio_mute(sp, false, true);
	if (!ret)
		ret = md1_speech_submit(sp, 0, 0, &p->cfg);
	if (ret)
		return ret;
	scoped_guard(mutex, &sp->lock) {
		if (!sp->active || sp->published != sp->consumed ||
		    (sp->codec_rate && sp->codec_rate != rate))
			return -EPROTO;
	}
	ret = md1_speech_submit(sp, MD1_SPH_DL_GAIN, -4 * p->attenuation, NULL);
	if (!ret)
		ret = md1_speech_submit(sp, MD1_SPH_UL_GAIN, 4 * p->agc, NULL);
	if (ret)
		return ret;
	gain->rate = rate;
	gain->mic = p->mic;
	gain->output_db = calibrated ? p->output : (p->output ? -10 : -40);
	return 0;
}

static const struct mt6763_speech_ops md1_audio_ops = {
	.prepare = md1_audio_prepare,
	.mute = md1_audio_mute,
	.stop = md1_audio_stop,
};

MODULE_FIRMWARE(MD1_SPH_FILE);
MODULE_FIRMWARE(MD1_SPH_FILE_V3);
#endif

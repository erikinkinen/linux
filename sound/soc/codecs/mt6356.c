// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6356 PMIC audio codec
 *
 * Register programming based on the MediaTek MT6356 codec driver.
 * Copyright (C) 2015 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "mt6356.h"

#define MT6356_DRV_CON3			0x003a
#define MT6356_GPIO_DIR0		0x004c
#define MT6356_GPIO_MODE2		0x007a
#define MT6356_GPIO_MODE3		0x0080
#define MT6356_TOP_CLKSQ		0x0132
#define MT6356_DCXO_CW14		0x09ea
#define MT6356_AUD_TOP_CKPDN_CON0	0x154a
#define MT6356_AUD_TOP_RST_CON0		0x1550
#define MT6356_AUD_TOP_INT_CON0		0x1554
#define MT6356_AUDNCP_CLKDIV_CON0	0x1566
#define MT6356_AUDNCP_CLKDIV_CON1	0x1568
#define MT6356_AUDNCP_CLKDIV_CON2	0x156a
#define MT6356_AUDNCP_CLKDIV_CON3	0x156c
#define MT6356_AUDNCP_CLKDIV_CON4	0x156e
#define MT6356_AFE_UL_DL_CON0		0x1586
#define MT6356_AFE_DL_SRC2_CON0_L	0x1588
#define MT6356_AFE_UL_SRC_CON0_H	0x158a
#define MT6356_AFE_UL_SRC_CON0_L	0x158c
#define MT6356_AFE_TOP_CON0		0x158e
#define MT6356_AUDIO_TOP_CON0		0x1590
#define MT6356_AFUNC_AUD_CON0		0x1594
#define MT6356_AFUNC_AUD_CON2		0x1598
#define MT6356_AFE_ADDA_MTKAIF_CFG0	0x15ae
#define MT6356_AFE_AUD_PAD_TOP		0x15c6
#define MT6356_AUDENC_ANA_CON0		0x1606
#define MT6356_AUDENC_ANA_CON3		0x160c
#define MT6356_AUDENC_ANA_CON9		0x1618
#define MT6356_AUDENC_ANA_CON10		0x161a
#define MT6356_AUDENC_ANA_CON11		0x161c
#define MT6356_AUDDEC_ANA_CON0		0x1646
#define MT6356_AUDDEC_ANA_CON1		0x1648
#define MT6356_AUDDEC_ANA_CON2		0x164a
#define MT6356_AUDDEC_ANA_CON6		0x1652
#define MT6356_AUDDEC_ANA_CON7		0x1654
#define MT6356_AUDDEC_ANA_CON9		0x1658
#define MT6356_AUDDEC_ANA_CON10		0x165a
#define MT6356_AUDDEC_ANA_CON11		0x165c
#define MT6356_AUDDEC_ANA_CON12		0x165e
#define MT6356_AUDDEC_ANA_CON13		0x1660
#define MT6356_AUDDEC_ANA_CON14		0x1662
#define MT6356_AUDDEC_ANA_CON15		0x1664
#define MT6356_ZCD_CON0			0x1686
#define MT6356_ZCD_CON1			0x1688
#define MT6356_ZCD_CON2			0x168a
#define MT6356_ZCD_CON3			0x168c
#define MT6356_ACCDET_CON1		0x16c8
#define MT6356_ACCDET_CON2		0x16ca
#define MT6356_ACCDET_CON3		0x16cc
#define MT6356_ACCDET_CON4		0x16ce
#define MT6356_ACCDET_CON5		0x16d0
#define MT6356_ACCDET_CON6		0x16d2
#define MT6356_ACCDET_CON7		0x16d4
#define MT6356_ACCDET_CON9		0x16d8
#define MT6356_ACCDET_CON10		0x16da
#define MT6356_ACCDET_CON12		0x16de
#define MT6356_ACCDET_CON14		0x16e2

#define MT6356_ACCDET_PWM_IDLE		GENMASK(10, 8)
#define MT6356_ACCDET_PWM_EN		GENMASK(2, 0)
#define MT6356_ACCDET_IRQ		BIT(0)
#define MT6356_ACCDET_IRQ_CLR		BIT(8)
#define MT6356_ACCDET_AB		GENMASK(7, 6)
#define MT6356_ACCDET_MODE		0x0887
#define MT6356_MICBIAS1_VOLTAGE		GENMASK(6, 4)

#define MT6356_AUD_CKPDN		0x0066
#define MT6356_MTKAIF_GPIO		0x0249
#define MT6356_MIC_GAIN			GENMASK(10, 8)
#define MT6356_HP_GAIN_MASK		(GENMASK(11, 7) | GENMASK(4, 0))
#define MT6356_GAIN_N40DB		0x1f
#define MT6356_GAIN_N10DB		0x12
#define MT6356_HP_GAIN_MIN		((MT6356_GAIN_N40DB << 7) | MT6356_GAIN_N40DB)
#define MT6356_HP_MAIN_L		GENMASK(10, 8)
#define MT6356_HP_MAIN_R		GENMASK(13, 11)
#define MT6356_HP_AUX_GAIN		GENMASK(15, 12)
#define MT6356_HP_LDO			0x1055
#define MT6356_MIC_LDO			0x2500
#define MT6356_HP_PULLDOWN		BIT(3)
#define MT6356_EAR_PULLDOWN		BIT(5)
#define MT6356_LO_PULLDOWN		BIT(7)
#define MT6356_PULLDOWN_ALL		(MT6356_HP_PULLDOWN | MT6356_EAR_PULLDOWN | \
					 MT6356_LO_PULLDOWN)

struct mt6356_priv {
	struct regmap *regmap;
	bool powered;
	unsigned int hp_steps;
	unsigned int hp_gain;
	unsigned int ear_gain;
	unsigned int lineout_gain;
	u16 mono_driver;
	/* PCM2 owns the converters while this route-specific gain is armed. */
	u16 speech_reg;
	u16 speech_code;
};

struct mt6356_step {
	u16 reg;
	u16 mask;
	u16 val;
	u16 delay_us;
};

/* Stop at the first power-up error, but always try to power everything down. */
static int mt6356_apply(struct mt6356_priv *priv, const struct mt6356_step *steps,
			size_t count, bool power_up)
{
	int err = 0, ret;
	size_t i;

	for (i = 0; i < count; i++) {
		const struct mt6356_step *s = &steps[i];

		if (s->mask == 0xffff)
			ret = regmap_write(priv->regmap, s->reg, s->val);
		else
			ret = regmap_update_bits(priv->regmap, s->reg, s->mask, s->val);
		if (ret && power_up)
			return ret;
		if (ret && !err)
			err = ret;
		if (s->delay_us)
			usleep_range(s->delay_us, s->delay_us + 100);
	}

	return err;
}

/* One measurement with AC coupling, 2.6 V MICBIAS1 and 2048 / 32768 s debounce. */
static const struct mt6356_step mt6356_accdet_start[] = {
	{ MT6356_AUD_TOP_CKPDN_CON0, BIT(0), 0 },
	{ MT6356_AUD_TOP_RST_CON0, BIT(1), BIT(1) },
	{ MT6356_AUD_TOP_RST_CON0, BIT(1), 0 },
	{ MT6356_ACCDET_CON4, 0xffff, 0x04ff },
	{ MT6356_ACCDET_CON3, 0xffff, 0x04ff },
	{ MT6356_ACCDET_CON5, 0xffff, 0x81f0 },
	{ MT6356_AUDENC_ANA_CON11, MT6356_ACCDET_MODE, 0x0807 },
	{ MT6356_ACCDET_CON1, BIT(1), BIT(1), 2000 },
	{ MT6356_ACCDET_CON1, BIT(1), 0, 1000 },
	{ MT6356_ACCDET_CON6, 0xffff, 0x0800 },
	{ MT6356_ACCDET_CON7, 0xffff, 0x0800 },
	{ MT6356_ACCDET_CON9, 0xffff, 0x0020 },
	{ MT6356_ACCDET_CON10, 0xffff, 0x0044 },
	{ MT6356_AUDENC_ANA_CON10, MT6356_MICBIAS1_VOLTAGE, 0x0060 },
	{ MT6356_ACCDET_CON2, MT6356_ACCDET_PWM_IDLE, MT6356_ACCDET_PWM_IDLE },
	{ MT6356_ACCDET_CON2, MT6356_ACCDET_PWM_EN, MT6356_ACCDET_PWM_EN },
	{ MT6356_ACCDET_CON1, BIT(0), BIT(0) },
};

/* Acknowledge the local latch while the detector is still clocked. */
static int mt6356_accdet_stop(struct mt6356_priv *priv)
{
	static const struct mt6356_step ack[] = {
		{ MT6356_AUD_TOP_RST_CON0, BIT(1), 0 },
		{ MT6356_ACCDET_CON2, MT6356_ACCDET_PWM_IDLE, 0 },
		{ MT6356_ACCDET_CON12, MT6356_ACCDET_IRQ_CLR, MT6356_ACCDET_IRQ_CLR, 200 },
	};
	static const struct mt6356_step stop[] = {
		{ MT6356_ACCDET_CON12, MT6356_ACCDET_IRQ_CLR, 0 },
		{ MT6356_ACCDET_CON1, BIT(1) | BIT(0), 0 },
		{ MT6356_ACCDET_CON2, MT6356_ACCDET_PWM_EN, 0 },
	};
	unsigned int val;
	int ret, err;

	ret = mt6356_apply(priv, ack, ARRAY_SIZE(ack), false);
	if (!ret)
		ret = regmap_read_poll_timeout(priv->regmap, MT6356_ACCDET_CON12, val,
					       !(val & MT6356_ACCDET_IRQ), 200, 5000);
	err = mt6356_apply(priv, stop, ARRAY_SIZE(stop), false);
	return ret ?: err;
}

static int mt6356_accdet_measure(struct mt6356_priv *priv)
{
	static const struct {
		u16 reg;
		u16 mask;
	} busy[] = {
		{ MT6356_AUDENC_ANA_CON0, GENMASK(15, 12) | BIT(0) },
		{ MT6356_AUDENC_ANA_CON9, BIT(0) },
		{ MT6356_AUDENC_ANA_CON10, BIT(0) },
		{ MT6356_AUD_TOP_RST_CON0, BIT(1) },
		{ MT6356_AUD_TOP_INT_CON0, GENMASK(7, 5) },
		{ MT6356_ACCDET_CON1, GENMASK(5, 0) },
		{ MT6356_ACCDET_CON2, GENMASK(12, 8) | GENMASK(4, 0) },
	};
	struct mt6356_step restore[] = {
		{ MT6356_AUDENC_ANA_CON10, MT6356_MICBIAS1_VOLTAGE },
		{ MT6356_AUDENC_ANA_CON11, MT6356_ACCDET_MODE },
		{ MT6356_AUD_TOP_CKPDN_CON0, BIT(0) },
	};
	struct regmap *map = priv->regmap;
	unsigned int val, state = 0;
	int ret, err;
	size_t i;

	/* Never reset an active detector or disturb either capture input. */
	for (i = 0; i < ARRAY_SIZE(busy); i++) {
		ret = regmap_read(map, busy[i].reg, &val);
		if (ret)
			return ret;
		if (val & busy[i].mask)
			return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(restore); i++) {
		ret = regmap_read(map, restore[i].reg, &val);
		if (ret)
			return ret;
		restore[i].val = val;
	}

	ret = mt6356_apply(priv, mt6356_accdet_start, ARRAY_SIZE(mt6356_accdet_start), true);
	if (!ret)
		ret = regmap_read_poll_timeout(map, MT6356_ACCDET_CON12, val,
					       val & MT6356_ACCDET_IRQ, 2000, 250000);
	if (!ret)
		ret = regmap_read(map, MT6356_ACCDET_CON14, &state);

	err = mt6356_accdet_stop(priv);
	if (err)
		mt6356_accdet_stop(priv);
	ret = ret ?: err;
	err = mt6356_apply(priv, restore, ARRAY_SIZE(restore), false);
	if (err)
		mt6356_apply(priv, restore, ARRAY_SIZE(restore), false);
	if (ret || err)
		return ret ?: err;

	/* AB = 00 indicates headphones. Only 01 confirms a microphone. */
	return FIELD_GET(MT6356_ACCDET_AB, state) == 1;
}

int mt6356_detect_headset_mic(struct snd_soc_component *component)
{
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	int ret;

	snd_soc_dapm_mutex_lock(component->card);
	ret = mt6356_accdet_measure(priv);
	snd_soc_dapm_mutex_unlock(component->card);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6356_detect_headset_mic);

static const struct mt6356_step mt6356_power_on[] = {
	{ MT6356_DCXO_CW14, BIT(13), BIT(13) },
	{ MT6356_AUDDEC_ANA_CON13, BIT(4), 0 },
	{ MT6356_TOP_CLKSQ, BIT(0), BIT(0) },
	{ MT6356_AUD_TOP_CKPDN_CON0, MT6356_AUD_CKPDN, 0, 250 },
};

static const struct mt6356_step mt6356_power_off[] = {
	{ MT6356_AFE_UL_DL_CON0, BIT(0), 0 },
	{ MT6356_AUDIO_TOP_CON0, 0x00ff, 0x00ff },
	{ MT6356_AUD_TOP_CKPDN_CON0, MT6356_AUD_CKPDN, MT6356_AUD_CKPDN },
	{ MT6356_TOP_CLKSQ, BIT(0), 0 },
	{ MT6356_AUDDEC_ANA_CON13, BIT(4), BIT(4) },
	{ MT6356_DCXO_CW14, BIT(13), 0 },
};

static int mt6356_power_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	int ret;

	if (event == SND_SOC_DAPM_PRE_PMU) {
		ret = mt6356_apply(priv, mt6356_power_on, ARRAY_SIZE(mt6356_power_on), true);
		if (ret)
			mt6356_apply(priv, mt6356_power_off, ARRAY_SIZE(mt6356_power_off), false);
		else
			priv->powered = true;
		return ret;
	}

	priv->powered = false;
	return mt6356_apply(priv, mt6356_power_off, ARRAY_SIZE(mt6356_power_off), false);
}

static int mt6356_mic_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	bool headset = w->shift;
	u16 bias = headset ? MT6356_AUDENC_ANA_CON10 : MT6356_AUDENC_ANA_CON9;
	const struct mt6356_step adc_on[] = {
		{ MT6356_GPIO_MODE3, 0x0fff, MT6356_MTKAIF_GPIO },
		/* Start the 13 MHz ADC clock and enable the LDO before remote sense. */
		{ MT6356_AUDDEC_ANA_CON13, BIT(5), BIT(5) },
		{ MT6356_AUDENC_ANA_CON3, 0xffff, 0 },
		{ MT6356_AUDDEC_ANA_CON14, MT6356_MIC_LDO, 0x0100 },
		{ MT6356_AUDDEC_ANA_CON14, MT6356_MIC_LDO, MT6356_MIC_LDO },
		/* AIN0 uses MICBIAS0 at 1.9 V, AIN1 uses MICBIAS1 at 2.6 V. */
		{ bias, 0xffff, headset ? 0x0061 : 0x0021 },
		{ MT6356_AUDENC_ANA_CON0, 0xf0ff, headset ? 0x0081 : 0x0041 },
		{ MT6356_AUDENC_ANA_CON0, 0xf000, 0x5000 },
		/* MTKAIF protocol 1. Leave the downlink clock and FIFO as they are. */
		{ MT6356_AUDIO_TOP_CON0, 0xdfbf, 0x8000 },
		{ MT6356_AFE_TOP_CON0, 0xffff, 0 },
		{ MT6356_AFE_UL_DL_CON0, BIT(0), BIT(0) },
		{ MT6356_AFE_ADDA_MTKAIF_CFG0, 0xffff, 0 },
		{ MT6356_AFE_AUD_PAD_TOP, 0xff00, 0x3100 },
		{ MT6356_AFE_UL_SRC_CON0_H, 0xffff, 0 },
		{ MT6356_AFE_UL_SRC_CON0_L, 0xffff, 1 },
	};
	const struct mt6356_step adc_off[] = {
		{ MT6356_AFE_UL_SRC_CON0_L, BIT(0), 0 },
		{ MT6356_AFE_AUD_PAD_TOP, 0xff00, 0x3000 },
		{ MT6356_AUDIO_TOP_CON0, BIT(5), BIT(5) },
		{ MT6356_AUDENC_ANA_CON0, 0xf000, 0 },
		{ MT6356_AUDENC_ANA_CON0, 0x00ff, 0 },
		{ bias, 0xffff, 0 },
		{ MT6356_AUDDEC_ANA_CON14, MT6356_MIC_LDO, 0x0100 },
		{ MT6356_AUDDEC_ANA_CON14, MT6356_MIC_LDO, 0 },
		{ MT6356_AUDDEC_ANA_CON13, BIT(5), 0 },
		/* The audio data pins double as boot straps. Return them to inputs. */
		{ MT6356_GPIO_DIR0, 0xf000, 0 },
		{ MT6356_GPIO_MODE3, 0x0fff, 0 },
	};
	int ret;

	if (event == SND_SOC_DAPM_POST_PMD)
		return mt6356_apply(priv, adc_off, ARRAY_SIZE(adc_off), false);
	if (!priv->powered)
		return -EIO;

	ret = mt6356_apply(priv, adc_on, ARRAY_SIZE(adc_on), true);
	if (ret)
		mt6356_apply(priv, adc_off, ARRAY_SIZE(adc_off), false);

	return ret;
}

static const struct mt6356_step mt6356_dl_prepare[] = {
	{ MT6356_GPIO_MODE2, 0x0fff, MT6356_MTKAIF_GPIO },
	/* Close the headphone feedback switch and discharge all outputs. */
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0200 },
	{ MT6356_AUDDEC_ANA_CON10, 0xffff, MT6356_PULLDOWN_ALL },
};

static const struct mt6356_step mt6356_dl_on[] = {
	{ MT6356_AUDIO_TOP_CON0, 0x00c4, 0, 250 },
	{ MT6356_AFE_AUD_PAD_TOP, 0x00ff, 0x0031 },
	/* Reset, clock and release the downlink sigma-delta modulator. */
	{ MT6356_AFUNC_AUD_CON2, 0xffff, 0x0006 },
	{ MT6356_AFUNC_AUD_CON0, 0xffff, 0xcba1 },
	{ MT6356_AFUNC_AUD_CON2, 0xffff, 0x0003 },
	{ MT6356_AFUNC_AUD_CON2, 0xffff, 0x000b },
	{ MT6356_AFE_UL_DL_CON0, BIT(0), BIT(0) },
	{ MT6356_AFE_DL_SRC2_CON0_L, 0xffff, 1 },
	{ MT6356_AFE_TOP_CON0, 0xffff, 0 },
};

static int mt6356_dl_start(struct mt6356_priv *priv, u16 release)
{
	int ret;

	ret = mt6356_apply(priv, mt6356_dl_prepare, ARRAY_SIZE(mt6356_dl_prepare), true);
	if (ret)
		return ret;

	/* Keep the headphone feedback switch closed for both mono outputs. */
	if (release == MT6356_HP_PULLDOWN) {
		ret = regmap_write(priv->regmap, MT6356_AUDDEC_ANA_CON9, 0);
		if (ret)
			return ret;
	}

	ret = regmap_write(priv->regmap, MT6356_AUDDEC_ANA_CON10,
			   MT6356_PULLDOWN_ALL & ~release);
	if (ret)
		return ret;

	return mt6356_apply(priv, mt6356_dl_on, ARRAY_SIZE(mt6356_dl_on), true);
}

static const struct mt6356_step mt6356_dac_on[] = {
	/* Hold both outputs low at -40 dB with short-circuit protection on. */
	{ MT6356_AUDDEC_ANA_CON2, 0xffff, 0x8000 },
	{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0 },
	{ MT6356_AUDDEC_ANA_CON2, 0xffff, 0xc000 },
	{ MT6356_ZCD_CON2, 0xffff, MT6356_HP_GAIN_MIN },
	/* Start the negative charge pump before the capless regulators. */
	{ MT6356_AUDNCP_CLKDIV_CON1, 0xffff, 1 },
	{ MT6356_AUDNCP_CLKDIV_CON2, 0xffff, 0x002c },
	{ MT6356_AUDNCP_CLKDIV_CON0, 0xffff, 1 },
	{ MT6356_AUDNCP_CLKDIV_CON4, 0xffff, 3 },
	{ MT6356_AUDNCP_CLKDIV_CON3, 0xffff, 0, 250 },
	{ MT6356_AUDDEC_ANA_CON14, MT6356_HP_LDO, MT6356_HP_LDO },
	{ MT6356_AUDDEC_ANA_CON15, BIT(0), BIT(0), 100 },
	{ MT6356_ZCD_CON0, 0xffff, 0 },
	{ MT6356_AUDDEC_ANA_CON12, 0xffff, 0x0055 },
	{ MT6356_AUDDEC_ANA_CON11, 0xffff, 0x4900 },
	/* Bias the auxiliary loop, then transfer feedback to the main driver. */
	{ MT6356_AUDDEC_ANA_CON2, 0xffff, 0xc033 },
	{ MT6356_AUDDEC_ANA_CON1, 0xffff, 0x000c },
	{ MT6356_AUDDEC_ANA_CON1, 0xffff, 0x003c },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0c00 },
	{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0x00c0 },
	{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0x00f0 },
	{ MT6356_AUDDEC_ANA_CON1, 0xffff, 0x00fc },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0e00 },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0200 },
	{ MT6356_AUDDEC_ANA_CON1, 0xffff, 0x00ff },
};

static const struct mt6356_step mt6356_hp_connect[] = {
	/* Remove the auxiliary stage before switching the output to the DAC. */
	{ MT6356_AUDDEC_ANA_CON1, 0xffff, 0x3fc3 },
	{ MT6356_AUDDEC_ANA_CON1, 0xffff, 0x3f03, 100 },
	{ MT6356_AUDDEC_ANA_CON13, BIT(0), BIT(0) },
	{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0x00ff },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0xf201, 100 },
	{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0x02ff },
	{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0x0aff },
	{ MT6356_AUDDEC_ANA_CON2, 0xffff, 0x4033 },
};

static const struct mt6356_step mt6356_hp_disconnect[] = {
	{ MT6356_AUDDEC_ANA_CON2, BIT(15), BIT(15) },
	{ MT6356_AUDDEC_ANA_CON0, 0x0f00, 0 },
	{ MT6356_AUDDEC_ANA_CON9, BIT(0), 0 },
	{ MT6356_AUDDEC_ANA_CON0, 0x000f, 0 },
	{ MT6356_AUDDEC_ANA_CON13, BIT(0), 0 },
	{ MT6356_AUDDEC_ANA_CON1, 0x00c0, 0x00c0 },
	{ MT6356_AUDDEC_ANA_CON1, 0x000c, 0x000c },
};

static const struct mt6356_step mt6356_dac_off[] = {
	{ MT6356_AUDDEC_ANA_CON1, 0x0003, 0 },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0e00 },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0c00 },
	{ MT6356_AUDDEC_ANA_CON1, 0x00c0, 0 },
	{ MT6356_AUDDEC_ANA_CON0, 0x0030, 0 },
	{ MT6356_AUDDEC_ANA_CON0, 0x00c0, 0 },
	{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0200 },
	{ MT6356_AUDDEC_ANA_CON1, 0x0030, 0 },
	{ MT6356_AUDDEC_ANA_CON1, 0x000c, 0 },
	{ MT6356_AUDDEC_ANA_CON10, 0x00ff, MT6356_PULLDOWN_ALL },
	{ MT6356_AUDDEC_ANA_CON12, BIT(8), BIT(8) },
	{ MT6356_AUDDEC_ANA_CON15, BIT(0), 0 },
	{ MT6356_AUDDEC_ANA_CON14, MT6356_HP_LDO, 0 },
	{ MT6356_AUDNCP_CLKDIV_CON3, BIT(0), BIT(0) },
	{ MT6356_AUDDEC_ANA_CON2, BIT(15), 0 },
};

static const struct mt6356_step mt6356_dl_off[] = {
	{ MT6356_AFE_DL_SRC2_CON0_L, 0xffff, 0 },
	{ MT6356_AFUNC_AUD_CON2, 0xffff, 0 },
	{ MT6356_AFUNC_AUD_CON0, 0xffff, 0xcba0 },
	{ MT6356_AUDIO_TOP_CON0, BIT(6), BIT(6) },
	{ MT6356_AFE_AUD_PAD_TOP, 0x00ff, 0, 250 },
	{ MT6356_GPIO_DIR0, 0x0f00, 0 },
	{ MT6356_GPIO_MODE2, 0x0fff, 0 },
};

static u16 mt6356_gain_code(struct mt6356_priv *priv, u16 reg, unsigned int step)
{
	if (priv->speech_reg == reg)
		return priv->speech_code;

	/* Beyond the -40 dB park setting the PGA counts down from -10 dB. */
	return step ? MT6356_GAIN_N10DB - (step - 1) : MT6356_GAIN_N40DB;
}

static u16 mt6356_stereo_gain(u16 code)
{
	return (code << 7) | code;
}

/*
 * Bring up both output stages in eight steps before reducing the auxiliary
 * feedback gain in sixteen steps. Then open the auxiliary feedback loop
 * and set the output gain. Only unwind steps we actually attempted.
 */
static int mt6356_hp_ramp(struct mt6356_priv *priv, bool up)
{
	unsigned int gain = mt6356_gain_code(priv, MT6356_ZCD_CON2, priv->hp_gain);
	unsigned int i, val, delay, steps = 25;
	int ret, err = 0;

	/* Start at -40 dB, skip the reserved codes and step from -10 dB. */
	if (gain != MT6356_GAIN_N40DB)
		steps += MT6356_GAIN_N10DB - gain + 1;

	while (up ? priv->hp_steps < steps : priv->hp_steps > 0) {
		delay = 600;
		i = up ? priv->hp_steps++ : --priv->hp_steps;
		if (i < 8) {
			val = FIELD_PREP(MT6356_HP_MAIN_L, i) |
			      FIELD_PREP(MT6356_HP_MAIN_R, i);
			ret = regmap_update_bits(priv->regmap, MT6356_AUDDEC_ANA_CON1,
						 MT6356_HP_MAIN_L | MT6356_HP_MAIN_R, val);
		} else if (i < 24) {
			val = FIELD_PREP(MT6356_HP_AUX_GAIN, i - 8);
			ret = regmap_update_bits(priv->regmap, MT6356_AUDDEC_ANA_CON9,
						 MT6356_HP_AUX_GAIN, val);
		} else if (i == 24) {
			ret = regmap_update_bits(priv->regmap, MT6356_AUDDEC_ANA_CON1,
						 0x0030, up ? 0 : 0x0030);
		} else {
			/* On shutdown undo only the steps already attempted. */
			val = MT6356_GAIN_N10DB - (i - 25);
			if (!up)
				val = i == 25 ? MT6356_GAIN_N40DB : val + 1;
			delay = 200;
			ret = regmap_update_bits(priv->regmap, MT6356_ZCD_CON2,
						 MT6356_HP_GAIN_MASK, mt6356_stereo_gain(val));
		}
		if (ret && up)
			return ret;
		if (ret && !err)
			err = ret;
		usleep_range(delay, delay + 100);
	}

	return err;
}

static int mt6356_dac_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	int ret = 0, err;

	if (event == SND_SOC_DAPM_PRE_PMU) {
		if (!priv->powered)
			return -EIO;
		if (priv->mono_driver)
			return -EBUSY;
		ret = mt6356_dl_start(priv, MT6356_HP_PULLDOWN);
		if (!ret)
			ret = mt6356_apply(priv, mt6356_dac_on, ARRAY_SIZE(mt6356_dac_on), true);
		if (!ret)
			ret = mt6356_hp_ramp(priv, true);
		if (!ret)
			ret = mt6356_apply(priv, mt6356_hp_connect,
					   ARRAY_SIZE(mt6356_hp_connect), true);
		if (!ret)
			return 0;
	}

	if (priv->hp_steps) {
		err = mt6356_apply(priv, mt6356_hp_disconnect,
				   ARRAY_SIZE(mt6356_hp_disconnect), false);
		ret = ret ?: err;
		err = mt6356_hp_ramp(priv, false);
		ret = ret ?: err;
	}

	err = mt6356_apply(priv, mt6356_dac_off, ARRAY_SIZE(mt6356_dac_off), false);
	ret = ret ?: err;
	err = mt6356_apply(priv, mt6356_dl_off, ARRAY_SIZE(mt6356_dl_off), false);
	return ret ?: err;
}

/*
 * The receiver and line output share the left DAC and negative charge
 * pump with the headphones. The output demux powers the old path down first. Keep
 * short-circuit protection enabled and connect the mux only after bias.
 */
static int mt6356_mono_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	bool lineout = w->shift;
	u16 release = lineout ? MT6356_LO_PULLDOWN : MT6356_EAR_PULLDOWN;
	u16 reg = lineout ? MT6356_AUDDEC_ANA_CON7 : MT6356_AUDDEC_ANA_CON6;
	u16 bias = lineout ? BIT(8) : BIT(7);
	u16 level = lineout ? MT6356_ZCD_CON1 : MT6356_ZCD_CON3;
	u16 mask = lineout ? MT6356_HP_GAIN_MASK : 0x001f;
	u16 gain = mt6356_gain_code(priv, level, lineout ? priv->lineout_gain : priv->ear_gain);
	const struct mt6356_step mono_on[] = {
		{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0 },
		{ reg, 0xffff, 0 },
		{ MT6356_AUDDEC_ANA_CON2, 0xffff, 0xc000 },
		{ level, mask, mask },
		{ MT6356_AUDNCP_CLKDIV_CON1, 0xffff, 1 },
		{ MT6356_AUDNCP_CLKDIV_CON2, 0xffff, 0x002c },
		{ MT6356_AUDNCP_CLKDIV_CON0, 0xffff, 1 },
		{ MT6356_AUDNCP_CLKDIV_CON4, 0xffff, 3 },
		{ MT6356_AUDNCP_CLKDIV_CON3, 0xffff, 0, 250 },
		{ MT6356_AUDDEC_ANA_CON14, MT6356_HP_LDO, MT6356_HP_LDO },
		{ MT6356_AUDDEC_ANA_CON15, BIT(0), BIT(0), 100 },
		{ MT6356_AUDDEC_ANA_CON12, 0xffff, 0x0055 },
		{ MT6356_AUDDEC_ANA_CON11, 0xffff, 0x4900 },
		{ reg, 0xffff, bias },
		{ reg, 0xffff, bias | BIT(1) },
		{ reg, 0xffff, bias | 0x3 },
		{ level, mask, lineout ? mt6356_stereo_gain(gain) : gain, 200 },
		{ MT6356_AUDDEC_ANA_CON13, BIT(0), BIT(0) },
		{ MT6356_AUDDEC_ANA_CON0, 0xffff, 0x0009 },
		{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0201, 100 },
		{ reg, 0xffff, bias | 0xb },
	};
	const struct mt6356_step mono_off[] = {
		{ reg, 0x000c, 0 },
		{ MT6356_AUDDEC_ANA_CON0, 0x000f, 0 },
		{ MT6356_AUDDEC_ANA_CON13, BIT(0), 0 },
		{ level, mask, mask },
		{ reg, BIT(0), 0 },
		{ reg, BIT(1), 0 },
		{ MT6356_AUDDEC_ANA_CON9, 0xffff, 0x0200 },
		{ MT6356_AUDDEC_ANA_CON10, 0x00ff, MT6356_PULLDOWN_ALL },
		{ MT6356_AUDDEC_ANA_CON12, BIT(8), BIT(8) },
		{ MT6356_AUDDEC_ANA_CON15, BIT(0), 0 },
		{ MT6356_AUDDEC_ANA_CON14, MT6356_HP_LDO, 0 },
		{ MT6356_AUDNCP_CLKDIV_CON3, BIT(0), BIT(0) },
		{ MT6356_AUDDEC_ANA_CON2, BIT(15), 0 },
	};
	int ret = 0, err;

	if (event == SND_SOC_DAPM_PRE_PMU) {
		if (!priv->powered || priv->hp_steps || priv->mono_driver)
			return -EBUSY;
		ret = mt6356_dl_start(priv, release);
		if (!ret)
			ret = mt6356_apply(priv, mono_on, ARRAY_SIZE(mono_on), true);
		if (!ret) {
			priv->mono_driver = reg;
			return 0;
		}
	} else if (priv->mono_driver != reg) {
		return 0;
	}

	err = mt6356_apply(priv, mono_off, ARRAY_SIZE(mono_off), false);
	ret = ret ?: err;
	err = mt6356_apply(priv, mt6356_dl_off, ARRAY_SIZE(mt6356_dl_off), false);
	priv->mono_driver = 0;

	return ret ?: err;
}

static const DECLARE_TLV_DB_SCALE(mt6356_mic_gain, 0, 600, 0);

static const char * const mt6356_gain_text[] = {
	"-40 dB", "-10 dB", "-9 dB", "-8 dB", "-7 dB",
};

static const char * const mt6356_ear_gain_text[] = {
	"-40 dB", "-10 dB", "-9 dB", "-8 dB", "-7 dB", "-6 dB",
	"-5 dB", "-4 dB", "-3 dB", "-2 dB", "-1 dB", "0 dB",
	"+1 dB", "+2 dB", "+3 dB", "+4 dB", "+5 dB", "+6 dB",
};

static const char * const mt6356_lineout_gain_text[] = {
	"-40 dB", "-10 dB", "-9 dB", "-8 dB", "-7 dB", "-6 dB", "-5 dB",
};

static SOC_ENUM_SINGLE_EXT_DECL(mt6356_hp_gain, mt6356_gain_text);
static SOC_ENUM_SINGLE_EXT_DECL(mt6356_ear_gain, mt6356_ear_gain_text);
static SOC_ENUM_SINGLE_EXT_DECL(mt6356_lineout_gain, mt6356_lineout_gain_text);

static unsigned int *mt6356_gain_setting(struct mt6356_priv *priv,
					 struct snd_kcontrol *kcontrol)
{
	if (kcontrol->private_value == (unsigned long)&mt6356_lineout_gain)
		return &priv->lineout_gain;
	if (kcontrol->private_value == (unsigned long)&mt6356_ear_gain)
		return &priv->ear_gain;
	return &priv->hp_gain;
}

static int mt6356_gain_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	unsigned int *setting = mt6356_gain_setting(priv, kcontrol);

	snd_soc_dapm_mutex_lock(component->card);
	ucontrol->value.enumerated.item[0] = *setting;
	snd_soc_dapm_mutex_unlock(component->card);

	return 0;
}

static int mt6356_gain_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	unsigned int *setting = mt6356_gain_setting(priv, kcontrol);
	const struct soc_enum *e = (const struct soc_enum *)kcontrol->private_value;
	unsigned int gain = ucontrol->value.enumerated.item[0];
	int ret = 0;

	if (gain >= e->items)
		return -EINVAL;

	/* Only change gain with the outputs pulled down. */
	snd_soc_dapm_mutex_lock(component->card);
	if (gain != *setting) {
		if (priv->mono_driver || priv->hp_steps) {
			ret = -EBUSY;
		} else {
			*setting = gain;
			ret = 1;
		}
	}
	snd_soc_dapm_mutex_unlock(component->card);

	return ret;
}

/* Keep the calibrated call gain separate from playback controls. */
int mt6356_speech_gain(struct snd_soc_component *component, enum mt6763_speech_route route,
		       const struct mt6763_speech_gain *gain)
{
	static const u16 outputs[] = {
		[MT6763_HANDSET] = MT6356_ZCD_CON3,
		[MT6763_HEADSET] = MT6356_ZCD_CON2,
		[MT6763_SPEAKER] = MT6356_ZCD_CON1,
	};
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	int db = gain->output_db;
	int ret;

	if ((unsigned int)route >= ARRAY_SIZE(outputs) || gain->mic > 5 ||
	    (db != -40 && (db < -10 || db > 8)))
		return -EINVAL;
	snd_soc_dapm_mutex_lock(component->card);
	if (priv->mono_driver || priv->hp_steps) {
		ret = -EBUSY;
	} else {
		ret = regmap_update_bits(priv->regmap, MT6356_AUDENC_ANA_CON0,
					 MT6356_MIC_GAIN, FIELD_PREP(MT6356_MIC_GAIN, gain->mic));
		if (!ret) {
			priv->speech_reg = outputs[route];
			priv->speech_code = db == -40 ? MT6356_GAIN_N40DB : 8 - db;
		}
	}
	snd_soc_dapm_mutex_unlock(component->card);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6356_speech_gain);

void mt6356_speech_release(struct snd_soc_component *component)
{
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);

	snd_soc_dapm_mutex_lock(component->card);
	priv->speech_reg = 0;
	snd_soc_dapm_mutex_unlock(component->card);
}
EXPORT_SYMBOL_GPL(mt6356_speech_release);

static const struct snd_kcontrol_new mt6356_controls[] = {
	SOC_ENUM_EXT("Headphone Playback Gain", mt6356_hp_gain,
		     mt6356_gain_get, mt6356_gain_put),
	SOC_ENUM_EXT("Earpiece Playback Gain", mt6356_ear_gain,
		     mt6356_gain_get, mt6356_gain_put),
	SOC_ENUM_EXT("Lineout Playback Gain", mt6356_lineout_gain,
		     mt6356_gain_get, mt6356_gain_put),
	SOC_SINGLE_TLV("Mic Capture Volume", MT6356_AUDENC_ANA_CON0,
		       8, 5, 0, mt6356_mic_gain),
};

static const struct snd_kcontrol_new mt6356_hp_switch =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

static const char * const mt6356_outputs[] = { "Headphones", "Earpiece", "Lineout" };
static SOC_ENUM_SINGLE_VIRT_DECL(mt6356_output_mux, mt6356_outputs);
static const struct snd_kcontrol_new mt6356_output =
	SOC_DAPM_ENUM("Playback Output", mt6356_output_mux);

static const char * const mt6356_mic_inputs[] = { "AIN0", "AIN1" };
static SOC_ENUM_SINGLE_VIRT_DECL(mt6356_mic_mux, mt6356_mic_inputs);
static const struct snd_kcontrol_new mt6356_mic_source =
	SOC_DAPM_ENUM("Capture Source", mt6356_mic_mux);

static const struct snd_soc_dapm_widget mt6356_widgets[] = {
	SND_SOC_DAPM_SUPPLY("MT6356 Bias", SND_SOC_NOPM, 0, 0, mt6356_power_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_DAC("MT6356 DAC", "MT6356 Playback", SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_DEMUX("Playback Output", SND_SOC_NOPM, 0, 0, &mt6356_output),
	SND_SOC_DAPM_PGA_E("Earpiece Driver", SND_SOC_NOPM, 0, 0, NULL, 0, mt6356_mono_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("EAR"),
	SND_SOC_DAPM_PGA_E("Lineout Driver", SND_SOC_NOPM, 1, 0, NULL, 0, mt6356_mono_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("LOL"),
	SND_SOC_DAPM_PGA_E("Headphone Driver", SND_SOC_NOPM, 0, 0, NULL, 0, mt6356_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_SWITCH("Headphone Playback", SND_SOC_NOPM, 0, 0, &mt6356_hp_switch),
	SND_SOC_DAPM_OUTPUT("HPL"),
	SND_SOC_DAPM_OUTPUT("HPR"),
	SND_SOC_DAPM_INPUT("AIN0"),
	SND_SOC_DAPM_INPUT("AIN1"),
	/* Only the selected leg may power the shared left PGA and ADC. */
	SND_SOC_DAPM_PGA_E("AIN0 PGA", SND_SOC_NOPM, 0, 0, NULL, 0, mt6356_mic_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_PGA_E("AIN1 PGA", SND_SOC_NOPM, 1, 0, NULL, 0, mt6356_mic_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_MUX("Capture Source", SND_SOC_NOPM, 0, 0, &mt6356_mic_source),
	SND_SOC_DAPM_ADC("Mic ADC", "MT6356 Capture", SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route mt6356_routes[] = {
	{ "MT6356 DAC", NULL, "MT6356 Bias" },
	{ "Playback Output", NULL, "MT6356 DAC" },
	{ "Earpiece Driver", "Earpiece", "Playback Output" },
	{ "EAR", NULL, "Earpiece Driver" },
	{ "Lineout Driver", "Lineout", "Playback Output" },
	{ "LOL", NULL, "Lineout Driver" },
	{ "Headphone Driver", "Headphones", "Playback Output" },
	{ "Headphone Playback", "Switch", "Headphone Driver" },
	{ "HPL", NULL, "Headphone Playback" },
	{ "HPR", NULL, "Headphone Playback" },
	{ "AIN0 PGA", NULL, "MT6356 Bias" },
	{ "AIN1 PGA", NULL, "MT6356 Bias" },
	{ "AIN0 PGA", NULL, "AIN0" },
	{ "AIN1 PGA", NULL, "AIN1" },
	{ "Capture Source", "AIN0", "AIN0 PGA" },
	{ "Capture Source", "AIN1", "AIN1 PGA" },
	{ "Mic ADC", NULL, "Capture Source" },
};

static const struct mt6356_step mt6356_init[] = {
	{ MT6356_DCXO_CW14, BIT(13), BIT(13) },
	{ MT6356_AUDIO_TOP_CON0, 0x20ff, 0x20ff },
	/* Set the MISO pads to 6 mA and park both sets of pads as inputs. */
	{ MT6356_DRV_CON3, 0xffff, 0xcccc },
	{ MT6356_GPIO_DIR0, 0xff00, 0 },
	{ MT6356_GPIO_MODE2, 0x0fff, 0 },
	{ MT6356_GPIO_MODE3, 0x0fff, 0 },
	{ MT6356_AUDENC_ANA_CON0, MT6356_MIC_GAIN, FIELD_PREP_CONST(MT6356_MIC_GAIN, 3) },
};

static int mt6356_component_probe(struct snd_soc_component *component)
{
	struct mt6356_priv *priv = snd_soc_component_get_drvdata(component);
	int ret, err;

	snd_soc_component_init_regmap(component, priv->regmap);
	ret = mt6356_apply(priv, mt6356_init, ARRAY_SIZE(mt6356_init), true);
	err = mt6356_apply(priv, mt6356_power_off, ARRAY_SIZE(mt6356_power_off), false);
	return ret ?: err;
}

static const struct snd_soc_component_driver mt6356_component = {
	.probe = mt6356_component_probe,
	.controls = mt6356_controls,
	.num_controls = ARRAY_SIZE(mt6356_controls),
	.dapm_widgets = mt6356_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6356_widgets),
	.dapm_routes = mt6356_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6356_routes),
};

static struct snd_soc_dai_driver mt6356_dai = {
	.name = "mt6356-snd-codec-aif1",
	.playback = {
		.stream_name = "MT6356 Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name = "MT6356 Capture",
		.channels_min = 1,
		.channels_max = 1,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

static int mt6356_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6356_priv *priv;

	priv = devm_kzalloc_obj(&pdev->dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->regmap = chip->regmap;
	platform_set_drvdata(pdev, priv);

	return devm_snd_soc_register_component(&pdev->dev, &mt6356_component,
					       &mt6356_dai, 1);
}

static const struct of_device_id mt6356_of_match[] = {
	{ .compatible = "mediatek,mt6356-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6356_of_match);

static struct platform_driver mt6356_driver = {
	.driver = {
		.name = "mt6356-sound",
		.of_match_table = mt6356_of_match,
	},
	.probe = mt6356_probe,
};
module_platform_driver(mt6356_driver);

MODULE_DESCRIPTION("MediaTek MT6356 audio codec");
MODULE_LICENSE("GPL");

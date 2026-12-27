// SPDX-License-Identifier: GPL-2.0-only
// MediaTek MT6763 audio front end

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <sound/soc.h>

#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"
#include "../common/mtk-base-afe.h"
#include "../common/mtk-dai-adda-common.h"
#include "mt6763-afe.h"

#define AUDIO_TOP_CON0			0x000
#define  AUDIO_DCM_EN			BIT(29)
#define AFE_DAC_CON0			0x010
#define  AFE_ON				BIT(0)
#define AFE_DAC_CON1			0x014
#define  VUL_R_MONO			BIT(28)
#define AFE_CONN3			0x02c
#define AFE_CONN4			0x030
#define AFE_DL1_BASE			0x040
#define AFE_DL1_CUR			0x044
#define AFE_DL1_END			0x048
#define AFE_CONN5			0x05c
#define AFE_CONN_24BIT			0x06c
#define AFE_AWB_BASE			0x070
#define AFE_AWB_END			0x078
#define AFE_AWB_CUR			0x07c
#define AFE_VUL_BASE			0x080
#define AFE_VUL_END			0x088
#define AFE_VUL_CUR			0x08c
#define AFE_CONN6			0x0bc
#define AFE_MEMIF_MSB			0x0cc
#define  CPU_COMPACT_MODE		BIT(29)
#define AFE_ADDA_DL_SRC2_CON0		0x108
#define  DL_RATE			GENMASK(31, 28)
#define  DL_UPSAMPLE_X8			GENMASK(25, 24)
#define  DL_UNMUTE			GENMASK(12, 11)
#define  DL_VOICE			BIT(5)
#define  DL_GAIN_EN			BIT(1)
#define AFE_ADDA_DL_SRC2_CON1		0x10c
#define  DL_GAIN_MINUS_0_3_DB		0xf74f0000
#define AFE_ADDA_UL_SRC_CON0		0x114
#define  UL_RATE			GENMASK(19, 17)
#define AFE_ADDA_TOP_CON0		0x120
#define  ADDA_EXTERNAL_ADC		BIT(0)
#define AFE_ADDA_UL_DL_CON0		0x124
#define  ADDA_ON			BIT(0)
#define AFE_ADDA_PREDIS_CON0		0x260
#define AFE_ADDA_PREDIS_CON1		0x264
#define AFE_IRQ_MCU_CON1		0x2e4
#define AFE_DAC_MON			0x2ec
#define AFE_IRQ_MCU_CON0		0x3a0
#define AFE_IRQ_MCU_STATUS		0x3a4
#define AFE_IRQ_MCU_CLR			0x3a8
#define AFE_IRQ_MCU_CNT1		0x3ac
#define AFE_IRQ_MCU_CNT2		0x3b0
#define AFE_IRQ_MCU_EN			0x3b4
#define AFE_IRQ_MCU_CNT3		0x3e4
#define AFE_MEMIF_HD_MODE		0x3f8
#define AFE_MEMIF_HDALIGN		0x3fc
#define  DL1_NORMAL_MODE		BIT(16)
#define  AWB_NORMAL_MODE		BIT(20)
#define  VUL_NORMAL_MODE		BIT(21)
#define AFE_CONN9			0x440
#define AFE_CONN10			0x444
#define AFE_CONN17			0x460
#define AFE_CONN18			0x464
#define AFE_CONN_RS			0x494
#define PCM2_INTF_CON			0x53c
#define  PCM2_ASYNC_FIFO		BIT(6)
#define  PCM2_WB			BIT(3)
#define  PCM2_MODE_B			GENMASK(2, 1)
#define  PCM2_EN			BIT(0)
#define AFE_CONN3_1			0x90c
#define AFE_CONN4_1			0x910
#define AFE_CONN5_1			0x914
#define AFE_CONN6_1			0x918
#define AFE_CONN9_1			0x924
#define AFE_CONN10_1			0x928
#define AFE_CONN17_1			0x944
#define AFE_CONN18_1			0x948
#define  CONN_I34			BIT(34 - 32)
#define  CONN_I35			BIT(35 - 32)
#define AFE_DL1_BASE_MSB		0xb00
#define AFE_DL1_CUR_MSB			0xb04
#define AFE_DL1_END_MSB			0xb08
#define AFE_AWB_BASE_MSB		0xb20
#define AFE_AWB_END_MSB			0xb28
#define AFE_AWB_CUR_MSB			0xb2c
#define AFE_VUL_BASE_MSB		0xb30
#define AFE_VUL_END_MSB			0xb38
#define AFE_VUL_CUR_MSB			0xb3c
#define AFE_ADDA_DL_SDM_DCCOMP_CON	0xc50
#define  SDM_LEVEL			GENMASK(5, 0)
#define  SDM_LEVEL_NORMAL		0x1d
#define AFE_CONNSYS_I2S_CON		0xc78
#define  CONNSYS_I2S_RATE		GENMASK(11, 8)
#define  CONNSYS_I2S_BYPASS		BIT(6)
#define  CONNSYS_I2S_FMT		BIT(3)
#define  CONNSYS_I2S_SLAVE		BIT(2)
#define  CONNSYS_I2S_EN			BIT(0)
#define AFE_ASRC_CONNSYS_CON0		0xc80
#define  CONNSYS_ASRC_EN		(BIT(6) | BIT(0))
#define AFE_ASRC_CONNSYS_CON13		0xc88
#define  CONNSYS_ASRC_MONO		BIT(16)
#define AFE_ASRC_CONNSYS_CON14		0xc8c
#define AFE_ASRC_CONNSYS_CON15		0xc90
#define AFE_ASRC_CONNSYS_CON16		0xc94
#define AFE_ASRC_CONNSYS_CON17		0xc98
#define AFE_ASRC_CONNSYS_CON20		0xca4
#define AFE_ASRC_CONNSYS_CON21		0xca8
#define AFE_ADDA_MTKAIF_CFG0		0xe00
#define AFE_ADDA_MTKAIF_RX_CFG0		0xe20
#define  MTKAIF_DMIC			BIT(0)
#define AFE_AUD_PAD_TOP_CFG		0xe40
#define  PAD_FIFO_EN			0x31

#define AFE_IRQ_MASK			GENMASK(3, 1)
#define AFE_RATE_48K			10
#define SRC_ON				BIT(0)

enum mt6763_memif {
	MT6763_DL1,
	MT6763_VUL,
	MT6763_AWB,
	MT6763_MEMIF_NUM,
};

static const char * const mt6763_afe_clks[] = {
	"infra", "aud", "aud-intbus", "afe", "dac", "dac-predis", "adc", "mtkaif",
};

struct mt6763_afe {
	struct mtk_base_afe base;
	struct mtk_base_afe_memif memif[MT6763_MEMIF_NUM];
	struct mtk_base_afe_irq irqs[MT6763_MEMIF_NUM];
	struct clk_bulk_data clks[ARRAY_SIZE(mt6763_afe_clks)];
	struct clk *i2s;
	/* The ADDA converters are shared by media and hostless voice. */
	struct mutex path_lock;
	unsigned int media_users;
	unsigned int speech;
	bool tx_enabled;
	bool claimed;
	bool awb_open;
	bool fm_source;
	bool fm_running;
	int irq;
};

static const struct mtk_base_memif_data mt6763_memifs[] = {
	[MT6763_DL1] = {
		.id = MT6763_DL1,
		.name = "DL1",
		.reg_ofs_base = AFE_DL1_BASE,
		.reg_ofs_cur = AFE_DL1_CUR,
		.reg_ofs_end = AFE_DL1_END,
		.reg_ofs_base_msb = AFE_DL1_BASE_MSB,
		.reg_ofs_cur_msb = AFE_DL1_CUR_MSB,
		.reg_ofs_end_msb = AFE_DL1_END_MSB,
		.fs_reg = AFE_DAC_CON1,
		.fs_shift = 0,
		.fs_maskbit = 0xf,
		.mono_reg = AFE_DAC_CON1,
		.mono_shift = 21,
		.enable_reg = AFE_DAC_CON0,
		.enable_shift = 1,
		.hd_reg = AFE_MEMIF_HD_MODE,
		.hd_shift = 0,
		.hd_align_reg = AFE_MEMIF_HDALIGN,
		.hd_align_mshift = 0,
		.agent_disable_reg = -1,
	},
	[MT6763_VUL] = {
		.id = MT6763_VUL,
		.name = "VUL",
		.reg_ofs_base = AFE_VUL_BASE,
		.reg_ofs_cur = AFE_VUL_CUR,
		.reg_ofs_end = AFE_VUL_END,
		.reg_ofs_base_msb = AFE_VUL_BASE_MSB,
		.reg_ofs_cur_msb = AFE_VUL_CUR_MSB,
		.reg_ofs_end_msb = AFE_VUL_END_MSB,
		.fs_reg = AFE_DAC_CON1,
		.fs_shift = 16,
		.fs_maskbit = 0xf,
		.mono_reg = AFE_DAC_CON1,
		.mono_shift = 27,
		.enable_reg = AFE_DAC_CON0,
		.enable_shift = 3,
		.hd_reg = AFE_MEMIF_HD_MODE,
		.hd_shift = 10,
		.hd_align_reg = AFE_MEMIF_HDALIGN,
		.hd_align_mshift = 5,
		.agent_disable_reg = -1,
	},
	[MT6763_AWB] = {
		.id = MT6763_AWB,
		.name = "AWB",
		.reg_ofs_base = AFE_AWB_BASE,
		.reg_ofs_cur = AFE_AWB_CUR,
		.reg_ofs_end = AFE_AWB_END,
		.reg_ofs_base_msb = AFE_AWB_BASE_MSB,
		.reg_ofs_cur_msb = AFE_AWB_CUR_MSB,
		.reg_ofs_end_msb = AFE_AWB_END_MSB,
		.fs_reg = AFE_DAC_CON1,
		.fs_shift = 12,
		.fs_maskbit = 0xf,
		.mono_reg = AFE_DAC_CON1,
		.mono_shift = 24,
		.enable_reg = AFE_DAC_CON0,
		.enable_shift = 6,
		.hd_reg = AFE_MEMIF_HD_MODE,
		.hd_shift = 8,
		.hd_align_reg = AFE_MEMIF_HDALIGN,
		.hd_align_mshift = 4,
		.agent_disable_reg = -1,
	},
};

/* Independent counters allow VUL and AWB to use different periods. */
#define MT6763_IRQ(n) {						\
	.id = (n),						\
	.irq_cnt_reg = AFE_IRQ_MCU_CNT##n,			\
	.irq_cnt_maskbit = GENMASK(17, 0),			\
	.irq_fs_reg = AFE_IRQ_MCU_CON1,				\
	.irq_fs_shift = 4 * (n),					\
	.irq_fs_maskbit = 0xf,					\
	.irq_en_reg = AFE_IRQ_MCU_CON0,				\
	.irq_en_shift = (n),					\
	.irq_clr_reg = AFE_IRQ_MCU_CLR,				\
	.irq_clr_shift = (n),					\
	.irq_status_shift = (n),					\
}

static const struct mtk_base_irq_data mt6763_irqs[] = {
	[MT6763_DL1] = MT6763_IRQ(1),
	[MT6763_VUL] = MT6763_IRQ(2),
	[MT6763_AWB] = MT6763_IRQ(3),
};

static const struct snd_pcm_hardware mt6763_pcm_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.period_bytes_min = 256,
	.period_bytes_max = SZ_64K,
	.periods_min = 2,
	.periods_max = 256,
	.buffer_bytes_max = SZ_256K,
};

static int mt6763_afe_fs(struct snd_pcm_substream *substream, unsigned int rate)
{
	return rate == 48000 ? AFE_RATE_48K : -EINVAL;
}

static irqreturn_t mt6763_afe_irq(int irq, void *data)
{
	struct mtk_base_afe *afe = data;
	unsigned int status;
	int i;

	if (regmap_read(afe->regmap, AFE_IRQ_MCU_STATUS, &status))
		return IRQ_NONE;

	status &= AFE_IRQ_MASK;
	if (!status)
		return IRQ_NONE;

	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, status);
	for (i = 0; i < MT6763_MEMIF_NUM; i++) {
		struct snd_pcm_substream *substream;

		if (!(status & BIT(mt6763_irqs[i].irq_status_shift)))
			continue;

		substream = READ_ONCE(afe->memif[i].substream);
		if (substream)
			snd_pcm_period_elapsed(substream);
	}

	return IRQ_HANDLED;
}

/*
 * MD1 is the clock master on PCM2. The modem and AFE share a crystal, so
 * the slave side uses the asynchronous FIFO, 16-bit samples and PCM mode B.
 * No AP DMA ring or recording interface participates in this path.
 */
static int mt6763_speech_config(struct regmap *map, bool wide)
{
	unsigned int ul = wide ? MTK_AFE_ADDA_UL_RATE_16K : MTK_AFE_ADDA_UL_RATE_8K;
	unsigned int dl = wide ? MTK_AFE_ADDA_DL_RATE_16K : MTK_AFE_ADDA_DL_RATE_8K;
	const struct reg_sequence config[] = {
		{ PCM2_INTF_CON, PCM2_ASYNC_FIFO | PCM2_MODE_B | (wide ? PCM2_WB : 0) },
		/* Route I14 to both DAC inputs. Leave both TX slots muted. */
		{ AFE_CONN3, BIT(14) },
		{ AFE_CONN4, BIT(14) },
		{ AFE_CONN17, 0 },
		{ AFE_CONN18, 0 },
		{ AFE_AUD_PAD_TOP_CFG, PAD_FIFO_EN },
		{ AFE_ADDA_UL_SRC_CON0, FIELD_PREP(UL_RATE, ul) | SRC_ON },
		{ AFE_ADDA_DL_SRC2_CON0, FIELD_PREP(DL_RATE, dl) | DL_UPSAMPLE_X8 |
		  DL_UNMUTE | DL_VOICE | DL_GAIN_EN | SRC_ON },
		{ AFE_ADDA_UL_DL_CON0, ADDA_ON },
	};
	int ret;

	ret = regmap_clear_bits(map, AFE_CONN_24BIT, BIT(17) | BIT(18));
	if (ret)
		return ret;

	return regmap_multi_reg_write(map, config, ARRAY_SIZE(config));
}

static int mt6763_speech_restore(struct regmap *map)
{
	int err, ret;

	ret = regmap_clear_bits(map, PCM2_INTF_CON, PCM2_EN);
	err = regmap_write(map, AFE_CONN17, 0);
	ret = ret ?: err;
	err = regmap_write(map, AFE_CONN18, 0);
	ret = ret ?: err;
	err = regmap_write(map, AFE_ADDA_UL_SRC_CON0,
			   FIELD_PREP(UL_RATE, MTK_AFE_ADDA_UL_RATE_48K));
	ret = ret ?: err;
	err = regmap_write(map, AFE_ADDA_DL_SRC2_CON0,
			   FIELD_PREP(DL_RATE, MTK_AFE_ADDA_DL_RATE_48K) |
			   DL_UPSAMPLE_X8 | DL_UNMUTE | DL_GAIN_EN);
	ret = ret ?: err;
	err = regmap_clear_bits(map, AFE_ADDA_UL_DL_CON0, ADDA_ON);
	ret = ret ?: err;
	usleep_range(125, 150);
	err = regmap_write(map, AFE_CONN3, BIT(5));
	ret = ret ?: err;
	err = regmap_write(map, AFE_CONN4, BIT(6));
	return ret ?: err;
}

static int mt6763_speech_pins(struct snd_soc_component *component, bool enable)
{
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	int ret, err;

	snd_soc_dapm_mutex_lock(component->card);
	if (enable) {
		ret = snd_soc_dapm_enable_pin_unlocked(dapm, "MD1 RX");
		err = snd_soc_dapm_enable_pin_unlocked(dapm, "MD1 TX");
	} else {
		ret = snd_soc_dapm_disable_pin_unlocked(dapm, "MD1 TX");
		err = snd_soc_dapm_disable_pin_unlocked(dapm, "MD1 RX");
	}
	ret = ret ?: err;
	err = snd_soc_dapm_sync_unlocked(dapm);
	snd_soc_dapm_mutex_unlock(component->card);

	return ret ?: err;
}

static const char * const mt6763_speech_rates[] = { "Off", "8000", "16000" };
static SOC_ENUM_SINGLE_EXT_DECL(mt6763_speech_enum, mt6763_speech_rates);

static int mt6763_speech_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;

	guard(mutex)(&priv->path_lock);
	value->value.enumerated.item[0] = priv->speech;
	return 0;
}

static int mt6763_set_rate(struct snd_soc_component *component, unsigned int mode, bool managed)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;
	int ret, err;

	if (mode >= ARRAY_SIZE(mt6763_speech_rates))
		return -EINVAL;

	guard(mutex)(&priv->path_lock);
	if (managed != priv->claimed)
		return -EBUSY;
	if (mode == priv->speech)
		return 0;

	if (mode) {
		if (priv->media_users || priv->speech)
			return -EBUSY;
		ret = pm_runtime_resume_and_get(afe->dev);
		if (ret < 0)
			return ret;
		ret = mt6763_speech_config(afe->regmap, mode == 2);
		if (!ret)
			ret = mt6763_speech_pins(component, true);
		if (!ret)
			ret = regmap_set_bits(afe->regmap, PCM2_INTF_CON, PCM2_EN);
		if (!ret) {
			priv->speech = mode;
			return 1;
		}
	} else {
		ret = 0;
	}

	err = mt6763_speech_restore(afe->regmap);
	ret = ret ?: err;
	err = mt6763_speech_pins(component, false);
	priv->speech = 0;
	priv->tx_enabled = false;
	pm_runtime_put_sync(afe->dev);

	return ret ?: err ?: 1;
}

static int mt6763_speech_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *value)
{
	return mt6763_set_rate(snd_kcontrol_chip(kcontrol), value->value.enumerated.item[0], false);
}

static int mt6763_tx_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;

	guard(mutex)(&priv->path_lock);
	value->value.integer.value[0] = priv->tx_enabled;
	return 0;
}

static int mt6763_set_tx(struct snd_soc_component *component, bool enable, bool managed)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;
	int ret, err;

	guard(mutex)(&priv->path_lock);
	if (managed != priv->claimed)
		return -EBUSY;
	if (priv->tx_enabled == enable)
		return 0;
	if (!priv->speech)
		return -ENODEV;

	/* I3 is the selected microphone. Keep the unused second slot silent. */
	ret = regmap_write(afe->regmap, AFE_CONN17, enable ? BIT(3) : 0);
	err = regmap_write(afe->regmap, AFE_CONN18, 0);
	if (ret || err) {
		regmap_write(afe->regmap, AFE_CONN17, 0);
		priv->tx_enabled = false;
		return ret ?: err;
	}
	priv->tx_enabled = enable;
	return 1;
}

static int mt6763_tx_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	return mt6763_set_tx(snd_kcontrol_chip(kcontrol), value->value.integer.value[0], false);
}

/* Reserve both converters even while PCM2 is off for a gain change. */
int mt6763_pcm2_claim(struct snd_soc_component *component)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;

	guard(mutex)(&priv->path_lock);
	if (priv->claimed || priv->speech || priv->media_users)
		return -EBUSY;
	priv->claimed = true;
	return 0;
}
EXPORT_SYMBOL_GPL(mt6763_pcm2_claim);

int mt6763_pcm2_rate(struct snd_soc_component *component, unsigned int rate)
{
	if (rate && rate != 8000 && rate != 16000)
		return -EINVAL;
	return min(mt6763_set_rate(component, rate / 8000, true), 0);
}
EXPORT_SYMBOL_GPL(mt6763_pcm2_rate);

int mt6763_pcm2_capture(struct snd_soc_component *component, bool enable)
{
	return min(mt6763_set_tx(component, enable, true), 0);
}
EXPORT_SYMBOL_GPL(mt6763_pcm2_capture);

void mt6763_pcm2_release(struct snd_soc_component *component)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;

	guard(mutex)(&priv->path_lock);
	priv->claimed = false;
}
EXPORT_SYMBOL_GPL(mt6763_pcm2_release);

static const struct snd_kcontrol_new mt6763_controls[] = {
	SOC_ENUM_EXT("MD1 Speech Rate", mt6763_speech_enum, mt6763_speech_get, mt6763_speech_put),
	SOC_SINGLE_BOOL_EXT("MD1 Capture Switch", 0, mt6763_tx_get, mt6763_tx_put),
};

static const char * const mt6763_awb_sources[] = { "DL1", "FM" };
static SOC_ENUM_SINGLE_EXT_DECL(mt6763_awb_enum, mt6763_awb_sources);

static int mt6763_awb_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;

	guard(mutex)(&priv->path_lock);
	value->value.enumerated.item[0] = priv->fm_source;
	return 0;
}

static int mt6763_awb_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;
	unsigned int source = value->value.enumerated.item[0];

	if (source >= ARRAY_SIZE(mt6763_awb_sources))
		return -EINVAL;

	guard(mutex)(&priv->path_lock);
	if (priv->fm_source == source)
		return 0;
	if (priv->awb_open)
		return -EBUSY;
	priv->fm_source = source;
	return 1;
}

static const struct snd_kcontrol_new mt6763_awb_control =
	SOC_ENUM_EXT("AWB Source", mt6763_awb_enum, mt6763_awb_get, mt6763_awb_put);

static int mt6763_component_probe(struct snd_soc_component *component)
{
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct mt6763_afe *priv = afe->platform_priv;

	if (!priv->i2s)
		return 0;

	return snd_soc_add_component_controls(component, &mt6763_awb_control, 1);
}

static int mt6763_fm_stop(struct mt6763_afe *priv)
{
	struct regmap *map = priv->base.regmap;
	int ret, err;

	if (!priv->fm_running)
		return 0;

	/* Leave writeback disconnected until the next successful prepare. */
	ret = regmap_write(map, AFE_CONN5_1, 0);
	err = regmap_write(map, AFE_CONN6_1, 0);
	ret = ret ?: err;
	err = regmap_clear_bits(map, AFE_ASRC_CONNSYS_CON0, CONNSYS_ASRC_EN);
	ret = ret ?: err;
	err = regmap_write(map, AFE_CONNSYS_I2S_CON, CONNSYS_I2S_BYPASS);
	priv->fm_running = false;
	clk_disable_unprepare(priv->i2s);
	return ret ?: err;
}

/* Internal CONNSYS input, 32 kHz stereo I2S to the 48 kHz AWB ring. */
static int mt6763_fm_start(struct mt6763_afe *priv)
{
	static const unsigned int outputs[] = {
		AFE_CONN3_1, AFE_CONN4_1, AFE_CONN9_1, AFE_CONN10_1,
		AFE_CONN17_1, AFE_CONN18_1,
	};
	static const struct reg_sequence config[] = {
		{ AFE_CONN5, 0 },
		{ AFE_CONN6, 0 },
		{ AFE_CONNSYS_I2S_CON, FIELD_PREP_CONST(CONNSYS_I2S_RATE, AFE_RATE_48K) |
		  CONNSYS_I2S_FMT | CONNSYS_I2S_SLAVE },
		{ AFE_ASRC_CONNSYS_CON14, 0x001e0000 },
		{ AFE_ASRC_CONNSYS_CON15, 0x00140000 },
		{ AFE_ASRC_CONNSYS_CON16, 0x00ff5987 },
		{ AFE_ASRC_CONNSYS_CON17, 0x00007ef4 },
		{ AFE_ASRC_CONNSYS_CON16, 0x00ff5986 },
		{ AFE_ASRC_CONNSYS_CON16, 0x00ff5987 },
		{ AFE_ASRC_CONNSYS_CON20, 0x00036000 },
		{ AFE_ASRC_CONNSYS_CON21, 0x0002fc00 },
		{ AFE_CONN5_1, CONN_I34 },
		{ AFE_CONN6_1, CONN_I35 },
	};
	struct regmap *map = priv->base.regmap;
	unsigned int inputs, i;
	int ret;

	if (priv->fm_running)
		return 0;

	/* Never feed FM into a pre-existing DAC, VUL or modem TX route. */
	for (i = 0; i < ARRAY_SIZE(outputs); i++) {
		ret = regmap_read(map, outputs[i], &inputs);
		if (ret)
			return ret;
		if (inputs & (CONN_I34 | CONN_I35))
			return -EBUSY;
	}

	ret = clk_prepare_enable(priv->i2s);
	if (ret)
		return ret;

	priv->fm_running = true;
	ret = regmap_multi_reg_write(map, config, ARRAY_SIZE(config));
	if (!ret)
		ret = regmap_clear_bits(map, AFE_ASRC_CONNSYS_CON13, CONNSYS_ASRC_MONO);
	if (!ret)
		ret = regmap_set_bits(map, AFE_ASRC_CONNSYS_CON0, CONNSYS_ASRC_EN);
	if (!ret)
		ret = regmap_set_bits(map, AFE_CONNSYS_I2S_CON, CONNSYS_I2S_EN);
	if (ret)
		mt6763_fm_stop(priv);
	return ret;
}

static int mt6763_awb_prepare(struct mt6763_afe *priv)
{
	static const struct reg_sequence dl1[] = {
		{ AFE_CONN5_1, 0 },
		{ AFE_CONN6_1, 0 },
		{ AFE_CONN5, BIT(5) },
		{ AFE_CONN6, BIT(6) },
	};

	if (priv->fm_source)
		return mt6763_fm_start(priv);

	/* A failed hw_free may have left an FM input connected to O5/O6. */
	return regmap_multi_reg_write(priv->base.regmap, dl1, ARRAY_SIZE(dl1));
}

static int mt6763_mono_mix_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(component);
	struct regmap *map = afe->regmap;
	unsigned int inputs;
	int ret;

	/* PCM2 already feeds both DACs with the same mono speech signal. */
	ret = regmap_read(map, AFE_CONN3, &inputs);
	if (ret || !(inputs & BIT(5)))
		return ret;

	/*
	 * Only O3 reaches the line output. Shift the sum right by one
	 * before connecting I6 so even two full-scale inputs fit.
	 */
	if (event == SND_SOC_DAPM_PRE_PMU) {
		ret = regmap_set_bits(map, AFE_CONN_RS, BIT(3));
		if (ret)
			return ret;
		ret = regmap_set_bits(map, AFE_CONN3, BIT(6));
		if (ret)
			regmap_clear_bits(map, AFE_CONN_RS, BIT(3));
		return ret;
	}

	ret = regmap_clear_bits(map, AFE_CONN3, BIT(6));
	if (ret)
		return ret;
	return regmap_clear_bits(map, AFE_CONN_RS, BIT(3));
}

static const struct snd_soc_dapm_widget mt6763_afe_widgets[] = {
	SND_SOC_DAPM_SUPPLY("DL1 Mono Mix", SND_SOC_NOPM, 0, 0, mt6763_mono_mix_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
};

static int mt6763_startup(struct snd_pcm_substream *substream,
			  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6763_afe *priv = afe->platform_priv;
	int ret;

	guard(mutex)(&priv->path_lock);
	if (priv->speech || priv->claimed)
		return -EBUSY;

	ret = snd_pcm_hw_constraint_step(substream->runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 16);
	if (ret < 0)
		return ret;

	ret = mtk_afe_fe_startup(substream, dai);
	if (ret < 0) {
		afe->memif[dai->id].substream = NULL;
	} else {
		priv->media_users++;
		if (dai->id == MT6763_AWB)
			priv->awb_open = true;
	}

	return ret;
}

static void mt6763_shutdown(struct snd_pcm_substream *substream,
			    struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6763_afe *priv = afe->platform_priv;

	/* The common shutdown keeps the substream for statically assigned IRQs. */
	mtk_afe_fe_shutdown(substream, dai);
	WRITE_ONCE(afe->memif[dai->id].substream, NULL);
	synchronize_irq(priv->irq);

	guard(mutex)(&priv->path_lock);
	if (dai->id == MT6763_AWB)
		priv->awb_open = false;
	priv->media_users--;
}

static int mt6763_prepare(struct snd_pcm_substream *substream,
			  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6763_afe *priv = afe->platform_priv;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct regmap *map = afe->regmap;
	int id = dai->id;
	int ret;

	dev_dbg(afe->dev, "%s DMA buffer %pad, %zu bytes\n",
		dai->name, &runtime->dma_addr, runtime->dma_bytes);

	/* Reprogram the ring here as the AUDIO domain loses state in suspend. */
	ret = mtk_memif_set_addr(afe, id, runtime->dma_area, runtime->dma_addr,
				 runtime->dma_bytes);
	if (ret)
		return ret;
	ret = mtk_memif_set_channel(afe, id, runtime->channels);
	if (ret)
		return ret;
	ret = mtk_memif_set_rate_substream(substream, id, runtime->rate);
	if (ret)
		return ret;
	ret = mtk_memif_set_format(afe, id, runtime->format);
	if (ret)
		return ret;

	if (id == MT6763_AWB)
		return mt6763_awb_prepare(priv);

	if (id == MT6763_VUL)
		regmap_write(map, AFE_AUD_PAD_TOP_CFG, PAD_FIFO_EN);

	regmap_set_bits(map, AFE_ADDA_UL_DL_CON0, ADDA_ON);
	if (id == MT6763_VUL)
		return regmap_set_bits(map, AFE_ADDA_UL_SRC_CON0, SRC_ON);

	return regmap_set_bits(map, AFE_ADDA_DL_SRC2_CON0, SRC_ON);
}

static int mt6763_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct regmap *map = afe->regmap;
	unsigned int other, value;

	if (dai->id == MT6763_AWB)
		return mt6763_fm_stop(afe->platform_priv);

	if (dai->id == MT6763_VUL) {
		regmap_clear_bits(map, AFE_ADDA_UL_SRC_CON0, SRC_ON);
		other = AFE_ADDA_DL_SRC2_CON0;
	} else {
		regmap_clear_bits(map, AFE_ADDA_DL_SRC2_CON0, SRC_ON);
		other = AFE_ADDA_UL_SRC_CON0;
	}

	/* Both directions share the ADDA enable. ASoC serializes PCM setup. */
	if (regmap_read(map, other, &value))
		return -EIO;
	if (!(value & SRC_ON))
		regmap_clear_bits(map, AFE_ADDA_UL_DL_CON0, ADDA_ON);

	/* Let the converter retire the final sample before gating its clock. */
	usleep_range(125, 150);
	return 0;
}

static int mt6763_trigger(struct snd_pcm_substream *substream, int cmd, struct snd_soc_dai *dai)
{
	const struct mtk_base_irq_data *irq = &mt6763_irqs[MT6763_AWB];
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6763_afe *priv = afe->platform_priv;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct regmap *map = afe->regmap;
	int ret, fs;

	if (dai->id != MT6763_AWB)
		return mtk_afe_fe_trigger(substream, cmd, dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (priv->fm_source && !priv->fm_running)
			return -EPIPE;
		fs = mt6763_afe_fs(substream, runtime->rate);
		if (fs < 0)
			return fs;

		/* Do not start writeback if its period interrupt cannot be set up. */
		ret = regmap_update_bits(map, irq->irq_cnt_reg, irq->irq_cnt_maskbit,
					 runtime->period_size);
		if (!ret)
			ret = regmap_update_bits(map, irq->irq_fs_reg,
						 irq->irq_fs_maskbit << irq->irq_fs_shift,
						 fs << irq->irq_fs_shift);
		if (!ret)
			ret = mtk_memif_set_enable(afe, MT6763_AWB);
		if (!ret)
			ret = regmap_set_bits(map, irq->irq_en_reg, BIT(irq->irq_en_shift));
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		ret = mtk_memif_set_disable(afe, MT6763_AWB);
		if (!ret)
			ret = regmap_clear_bits(map, irq->irq_en_reg, BIT(irq->irq_en_shift));
		if (!ret)
			ret = regmap_write(map, irq->irq_clr_reg, BIT(irq->irq_clr_shift));
		break;
	default:
		return -EINVAL;
	}

	/* ALSA may ignore stop errors. Quiesce both DMA and IRQ on any failure. */
	if (ret)
		mtk_afe_fe_trigger(substream, SNDRV_PCM_TRIGGER_STOP, dai);
	return ret;
}

static const struct snd_soc_dai_ops mt6763_ops = {
	.startup = mt6763_startup,
	.shutdown = mt6763_shutdown,
	.prepare = mt6763_prepare,
	.hw_free = mt6763_hw_free,
	.trigger = mt6763_trigger,
};

#define MT6763_STREAM(stream, min_channels) {		\
	.stream_name = (stream),			\
	.channels_min = (min_channels),			\
	.channels_max = 2,				\
	.rates = SNDRV_PCM_RATE_48000,			\
	.formats = SNDRV_PCM_FMTBIT_S16_LE,		\
}

#define MT6763_SPEECH(stream, channels) {		\
	.stream_name = (stream),			\
	.channels_min = (channels),			\
	.channels_max = (channels),			\
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000, \
	.formats = SNDRV_PCM_FMTBIT_S16_LE,		\
}

static struct snd_soc_dai_driver mt6763_dais[] = {
	{
		.id = MT6763_DL1,
		.name = "DL1",
		.playback = MT6763_STREAM("DL1 Playback", 2),
		.ops = &mt6763_ops,
	},
	{
		.id = MT6763_VUL,
		.name = "VUL",
		.capture = MT6763_STREAM("VUL Capture", 1),
		.ops = &mt6763_ops,
	},
	{
		.id = MT6763_AWB,
		.name = "AWB",
		.capture = MT6763_STREAM("AWB Capture", 2),
		.ops = &mt6763_ops,
	},
	{
		.id = MT6763_MEMIF_NUM,
		.name = "PCM2",
		.playback = MT6763_SPEECH("PCM2 Playback", 2),
		.capture = MT6763_SPEECH("PCM2 Capture", 1),
	},
};

static int mt6763_runtime_resume(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6763_afe *priv = afe->platform_priv;
	struct regmap *map = afe->regmap;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return ret;

	regmap_set_bits(map, AUDIO_TOP_CON0, AUDIO_DCM_EN);
	regmap_clear_bits(map, AFE_IRQ_MCU_CON0, AFE_IRQ_MASK);
	regmap_write(map, AFE_IRQ_MCU_CLR, AFE_IRQ_MASK);
	regmap_set_bits(map, AFE_IRQ_MCU_EN, AFE_IRQ_MASK);

	/* S16_LE uses the same normal SRAM layout for CPU and DMA accesses. */
	regmap_set_bits(map, AFE_MEMIF_HDALIGN, DL1_NORMAL_MODE | AWB_NORMAL_MODE |
			VUL_NORMAL_MODE);
	regmap_clear_bits(map, AFE_MEMIF_MSB, CPU_COMPACT_MODE);

	/*
	 * Route DL1 (I5/I6) to the DAC (O3/O4) and the ADC (I3/I4) to the
	 * voice uplink (O9/O10). Writeback (O5/O6) selects its source in prepare.
	 */
	regmap_write(map, AFE_CONN3, BIT(5));
	regmap_clear_bits(map, AFE_CONN_RS, BIT(3));
	regmap_write(map, AFE_CONN4, BIT(6));
	regmap_write(map, AFE_CONN9, BIT(3));
	regmap_write(map, AFE_CONN10, BIT(4));
	/* In mono mode VUL records the left ADC (I3 to O9). */
	regmap_clear_bits(map, AFE_DAC_CON1, VUL_R_MONO);
	regmap_clear_bits(map, AFE_CONN_24BIT, GENMASK(6, 3) | GENMASK(10, 9));

	/* MT6356 uses MTKAIF protocol 1 and the internal analog ADC. */
	regmap_write(map, AFE_ADDA_MTKAIF_CFG0, 0);
	regmap_clear_bits(map, AFE_ADDA_MTKAIF_RX_CFG0, MTKAIF_DMIC);
	regmap_clear_bits(map, AFE_ADDA_TOP_CON0, ADDA_EXTERNAL_ADC);
	regmap_write(map, AFE_ADDA_UL_SRC_CON0, FIELD_PREP(UL_RATE, MTK_AFE_ADDA_UL_RATE_48K));

	regmap_write(map, AFE_ADDA_PREDIS_CON0, 0);
	regmap_write(map, AFE_ADDA_PREDIS_CON1, 0);
	regmap_write(map, AFE_ADDA_DL_SRC2_CON0, FIELD_PREP(DL_RATE, MTK_AFE_ADDA_DL_RATE_48K) |
		     DL_UPSAMPLE_X8 | DL_UNMUTE | DL_GAIN_EN);
	regmap_write(map, AFE_ADDA_DL_SRC2_CON1, DL_GAIN_MINUS_0_3_DB);
	regmap_update_bits(map, AFE_ADDA_DL_SDM_DCCOMP_CON, SDM_LEVEL, SDM_LEVEL_NORMAL);

	regmap_set_bits(map, AFE_DAC_CON0, AFE_ON);
	enable_irq(priv->irq);
	return 0;
}

static int mt6763_runtime_suspend(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6763_afe *priv = afe->platform_priv;
	struct regmap *map = afe->regmap;
	unsigned int value;
	int ret;

	/* Do not lose an active modem route during forced system suspend. */
	if (READ_ONCE(priv->speech))
		return -EBUSY;

	ret = mt6763_fm_stop(priv);
	if (ret)
		return ret;

	disable_irq(priv->irq);
	regmap_clear_bits(map, AFE_IRQ_MCU_EN, AFE_IRQ_MASK);
	regmap_clear_bits(map, AFE_ADDA_DL_SRC2_CON0, SRC_ON);
	regmap_clear_bits(map, AFE_ADDA_UL_SRC_CON0, SRC_ON);
	regmap_clear_bits(map, AFE_ADDA_UL_DL_CON0, ADDA_ON);
	regmap_clear_bits(map, AFE_DAC_CON0, AFE_ON);
	ret = regmap_read_poll_timeout(map, AFE_DAC_MON, value, !(value & AFE_ON),
				       10, 100000);
	if (ret)
		dev_warn(dev, "AFE idle timeout\n");

	regmap_write(map, AFE_IRQ_MCU_CLR, AFE_IRQ_MASK);
	clk_bulk_disable_unprepare(ARRAY_SIZE(priv->clks), priv->clks);
	return 0;
}

static const struct dev_pm_ops mt6763_afe_pm_ops = {
	RUNTIME_PM_OPS(mt6763_runtime_suspend, mt6763_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static int mt6763_pcm_new(struct snd_soc_component *component,
			  struct snd_soc_pcm_runtime *rtd)
{
	/*
	 * Allocate only while the AFE is powered. The ALSA IRAM allocator
	 * falls back to system memory if the shared SRAM pool is exhausted.
	 */
	return snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV_IRAM,
					      component->dev, 0, 0);
}

static const struct snd_soc_component_driver mt6763_component = {
	.name = AFE_PCM_NAME,
	.probe = mt6763_component_probe,
	.dapm_widgets = mt6763_afe_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6763_afe_widgets),
	.controls = mt6763_controls,
	.num_controls = ARRAY_SIZE(mt6763_controls),
	.pcm_new = mt6763_pcm_new,
	.pointer = mtk_afe_pcm_pointer,
};

static int mt6763_afe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_afe *priv;
	struct mtk_base_afe *afe;
	int ret, i;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	mutex_init(&priv->path_lock);
	afe = &priv->base;
	afe->dev = dev;
	afe->platform_priv = priv;
	afe->regmap = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(afe->regmap))
		return dev_err_probe(dev, PTR_ERR(afe->regmap), "missing audsys regmap\n");

	for (i = 0; i < ARRAY_SIZE(priv->clks); i++)
		priv->clks[i].id = mt6763_afe_clks[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(priv->clks), priv->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get AFE clocks\n");

	priv->i2s = devm_clk_get_optional(dev, "i2s");
	if (IS_ERR(priv->i2s))
		return dev_err_probe(dev, PTR_ERR(priv->i2s), "failed to get I2S clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "cannot set DMA mask\n");

	afe->memif = priv->memif;
	afe->irqs = priv->irqs;
	afe->memif_size = MT6763_MEMIF_NUM;
	afe->irqs_size = MT6763_MEMIF_NUM;
	for (i = 0; i < MT6763_MEMIF_NUM; i++) {
		afe->memif[i].data = &mt6763_memifs[i];
		afe->memif[i].const_irq = 1;
		afe->memif[i].irq_usage = i;
		afe->irqs[i].irq_data = &mt6763_irqs[i];
	}

	afe->memif_fs = mt6763_afe_fs;
	afe->irq_fs = mt6763_afe_fs;
	afe->mtk_afe_hardware = &mt6763_pcm_hw;
	platform_set_drvdata(pdev, afe);

	priv->irq = platform_get_irq(pdev, 0);
	if (priv->irq < 0)
		return priv->irq;

	ret = devm_request_irq(dev, priv->irq, mt6763_afe_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), afe);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request AFE IRQ\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &mt6763_component,
					       mt6763_dais, ARRAY_SIZE(mt6763_dais));
}

static const struct of_device_id mt6763_afe_match[] = {
	{ .compatible = "mediatek,mt6763-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_afe_match);

static struct platform_driver mt6763_afe_driver = {
	.probe = mt6763_afe_probe,
	.driver = {
		.name = "mt6763-afe",
		.of_match_table = mt6763_afe_match,
		.pm = pm_ptr(&mt6763_afe_pm_ops),
	},
};
module_platform_driver(mt6763_afe_driver);

MODULE_DESCRIPTION("MediaTek MT6763 audio front end");
MODULE_LICENSE("GPL");

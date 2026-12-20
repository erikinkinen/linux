// SPDX-License-Identifier: GPL-2.0-only
// MediaTek MT6763 audio front end

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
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

static int mt6763_startup(struct snd_pcm_substream *substream,
			  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	int ret;

	ret = snd_pcm_hw_constraint_step(substream->runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 16);
	if (ret < 0)
		return ret;

	ret = mtk_afe_fe_startup(substream, dai);
	if (ret < 0)
		afe->memif[dai->id].substream = NULL;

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
}

static int mt6763_prepare(struct snd_pcm_substream *substream,
			  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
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
		return 0;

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
		return 0;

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

static const struct snd_soc_dai_ops mt6763_ops = {
	.startup = mt6763_startup,
	.shutdown = mt6763_shutdown,
	.prepare = mt6763_prepare,
	.hw_free = mt6763_hw_free,
	.trigger = mtk_afe_fe_trigger,
};

#define MT6763_STREAM(stream, min_channels) {		\
	.stream_name = (stream),			\
	.channels_min = (min_channels),			\
	.channels_max = 2,				\
	.rates = SNDRV_PCM_RATE_48000,			\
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
	 * Route DL1 (I5/I6) to both the DAC (O3/O4) and audio writeback
	 * (O5/O6). The ADC (I3/I4) feeds the voice uplink (O9/O10).
	 */
	regmap_write(map, AFE_CONN3, BIT(5));
	regmap_write(map, AFE_CONN4, BIT(6));
	regmap_write(map, AFE_CONN5, BIT(5));
	regmap_write(map, AFE_CONN6, BIT(6));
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

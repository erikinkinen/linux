// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 graphics and multimedia clock gates */

#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mux/driver.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/mediatek,mt6763-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs media_cg_regs = {
	.sta_ofs = 0x0,
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
};

#define GATE_MEDIA(id, name, parent, shift) \
	GATE_MTK(id, name, parent, &media_cg_regs, shift, &mtk_clk_gate_ops_setclr)

#define GATE_VENC(id, name, shift) \
	GATE_MTK(id, name, "mm_sel", &media_cg_regs, shift, &mtk_clk_gate_ops_setclr_inv)

static const struct mtk_gate_regs audio_regs[] = {
	{ .set_ofs = 0, .clr_ofs = 0, .sta_ofs = 0 },
	{ .set_ofs = 4, .clr_ofs = 4, .sta_ofs = 4 },
};

#define GATE_AUDIO(id, name, parent, reg, shift)		\
	GATE_MTK(id, name, parent, &audio_regs[reg], shift,	\
		 &mtk_clk_gate_ops_no_setclr)

static const struct mtk_gate audio_clks[] = {
	GATE_DUMMY(CLK_DUMMY, "mt6763_audio_dummy"),
	GATE_AUDIO(CLK_AUDIO_AFE, "aud_afe", "audio_sel", 0, 2),
	GATE_AUDIO(CLK_AUDIO_I2S, "aud_i2s", "audio_sel", 0, 6),
	GATE_AUDIO(CLK_AUDIO_22M, "aud_22m", "aud_eng1_sel", 0, 8),
	GATE_AUDIO(CLK_AUDIO_24M, "aud_24m", "aud_eng2_sel", 0, 9),
	GATE_AUDIO(CLK_AUDIO_APLL2_TUNER, "aud_apll2_tuner", "aud_eng2_sel", 0, 18),
	GATE_AUDIO(CLK_AUDIO_APLL_TUNER, "aud_apll_tuner", "aud_eng1_sel", 0, 19),
	GATE_AUDIO(CLK_AUDIO_ADC, "aud_adc", "audio_sel", 0, 24),
	GATE_AUDIO(CLK_AUDIO_DAC, "aud_dac", "audio_sel", 0, 25),
	GATE_AUDIO(CLK_AUDIO_DAC_PREDIS, "aud_dac_predis", "audio_sel", 0, 26),
	GATE_AUDIO(CLK_AUDIO_TML, "aud_tml", "audio_sel", 0, 27),
	GATE_AUDIO(CLK_AUDIO_I2S1_BCLK_SW, "aud_i2s1_bclk", "audio_sel", 1, 4),
	GATE_AUDIO(CLK_AUDIO_I2S2_BCLK_SW, "aud_i2s2_bclk", "audio_sel", 1, 5),
	GATE_AUDIO(CLK_AUDIO_I2S3_BCLK_SW, "aud_i2s3_bclk", "audio_sel", 1, 6),
	GATE_AUDIO(CLK_AUDIO_I2S4_BCLK_SW, "aud_i2s4_bclk", "audio_sel", 1, 7),
};

static const struct mtk_clk_desc audio_desc = {
	.clks = audio_clks,
	.num_clks = ARRAY_SIZE(audio_clks),
	.need_runtime_pm = true,
};

static const struct mtk_gate cam_clks[] = {
	GATE_DUMMY(CLK_DUMMY, "mt6763_cam_dummy"),
	GATE_MEDIA(CLK_CAMSYS_LARB2_CGPDN, "cam_larb2", "cam_sel", 0),
	GATE_MEDIA(CLK_CAMSYS_DFP_VAD_CGPDN, "cam_dfp_vad", "cam_sel", 1),
	GATE_MEDIA(CLK_CAMSYS_CAM_CGPDN, "cam_cam", "cam_sel", 6),
	GATE_MEDIA(CLK_CAMSYS_CAMTG_CGPDN, "cam_camtg", "cam_sel", 7),
	GATE_MEDIA(CLK_CAMSYS_SENINF_CGPDN, "cam_seninf", "cam_sel", 8),
	GATE_MEDIA(CLK_CAMSYS_CAMSV0_CGPDN, "cam_camsv0", "cam_sel", 9),
	GATE_MEDIA(CLK_CAMSYS_CAMSV1_CGPDN, "cam_camsv1", "cam_sel", 10),
	GATE_MEDIA(CLK_CAMSYS_CAMSV2_CGPDN, "cam_camsv2", "cam_sel", 11),
	GATE_MEDIA(CLK_CAMSYS_CCU_CGPDN, "cam_ccu", "cam_sel", 12),
};

static const struct mtk_gate img_clks[] = {
	GATE_DUMMY(CLK_DUMMY, "mt6763_img_dummy"),
	GATE_MEDIA(CLK_IMG_LARB5, "img_larb5", "mm_sel", 0),
	GATE_MEDIA(CLK_IMG_DFP_VAD, "img_dfp_vad", "mm_sel", 1),
	GATE_MEDIA(CLK_IMG_DIP, "img_dip", "mm_sel", 6),
	GATE_MEDIA(CLK_IMG_DPE, "img_dpe", "mm_sel", 10),
	GATE_MEDIA(CLK_IMG_FDVT, "img_fdvt", "mm_sel", 11),
	GATE_MEDIA(CLK_IMG_GEPF, "img_gepf", "mm_sel", 12),
	GATE_MEDIA(CLK_IMG_RSC, "img_rsc", "mm_sel", 13),
};

static const struct mtk_gate mfg_clks[] = {
	GATE_DUMMY(CLK_DUMMY, "mt6763_mfg_dummy"),
	GATE_MEDIA(CLK_MFGCFG_BG3D, "mfg_bg3d", "mfg_sel", 0),
};

static const struct mtk_gate venc_clks[] = {
	GATE_DUMMY(CLK_DUMMY, "mt6763_venc_dummy"),
	GATE_VENC(CLK_VENC_GCON_LARB, "venc_larb", 0),
	GATE_VENC(CLK_VENC_GCON_VENC, "venc_venc", 4),
	GATE_VENC(CLK_VENC_GCON_JPGENC, "venc_jpgenc", 8),
	GATE_VENC(CLK_VENC_GCON_VDEC, "venc_vdec", 12),
};

static const struct mtk_clk_desc cam_desc = {
	.clks = cam_clks,
	.num_clks = ARRAY_SIZE(cam_clks),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc img_desc = {
	.clks = img_clks,
	.num_clks = ARRAY_SIZE(img_clks),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc mfg_desc = {
	.clks = mfg_clks,
	.num_clks = ARRAY_SIZE(mfg_clks),
	.need_runtime_pm = true,
};

static const struct mtk_clk_desc venc_desc = {
	.clks = venc_clks,
	.num_clks = ARRAY_SIZE(venc_clks),
	.need_runtime_pm = true,
};

#define MT6763_VCODEC_DEC_MODE	0x10
#define MT6763_VCODEC_SEL	0x20
#define MT6763_VCODEC_DEBLOCK	0x24

/*
 * H.264 encode, video decode and JPEG share the same memory interface.
 * The JPEG engine completes transfers with zero data unless routed to
 * its port. Disconnect the previous port before changing users.
 */
struct mt6763_vcodec_mux {
	struct regmap *map;
};

static int mt6763_vcodec_set(struct mux_control *mux, int state)
{
	struct mt6763_vcodec_mux *priv = mux_chip_priv(mux->chip);
	u32 sel = state == MUX_IDLE_DISCONNECT ? 0 : BIT(state);
	u32 val;
	int ret;

	/* Enable the deblocking path before granting the encoder its ports. */
	if (!state) {
		ret = regmap_read(priv->map, MT6763_VCODEC_DEBLOCK, &val);
		if (ret)
			return ret;
		if (!val) {
			ret = regmap_write(priv->map, MT6763_VCODEC_DEBLOCK, 1);
			if (ret)
				return ret;
			ret = regmap_read_poll_timeout(priv->map, MT6763_VCODEC_DEBLOCK,
						       val, val == 1, 1, 1000);
			if (ret)
				return ret;
		}
	}

	ret = regmap_write(priv->map, MT6763_VCODEC_SEL, sel);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(priv->map, MT6763_VCODEC_SEL, val,
				       val == sel, 1, 1000);
	if (ret || !sel)
		return ret;

	return regmap_write(priv->map, MT6763_VCODEC_DEC_MODE, state == 1);
}

static const struct mux_control_ops mt6763_vcodec_ops = {
	.set = mt6763_vcodec_set,
};

static int mt6763_vcodec_mux_register(struct device *dev)
{
	struct mux_chip *chip;
	struct mt6763_vcodec_mux *priv;
	int ret;

	chip = devm_mux_chip_alloc(dev, 1, sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	priv = mux_chip_priv(chip);
	priv->map = syscon_node_to_regmap(dev->of_node);
	if (IS_ERR(priv->map))
		return PTR_ERR(priv->map);

	chip->ops = &mt6763_vcodec_ops;
	chip->mux[0].states = 3;
	chip->mux[0].idle_state = MUX_IDLE_DISCONNECT;

	/* Registration sets the initial idle state in the VEN domain. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = devm_mux_chip_register(dev, chip);
	pm_runtime_put(dev);

	return ret;
}

static int clk_mt6763_media_probe(struct platform_device *pdev)
{
	int ret;

	ret = mtk_clk_simple_probe(pdev);
	if (ret)
		return ret;

	if (device_get_match_data(&pdev->dev) == &audio_desc)
		ret = of_platform_populate(pdev->dev.of_node, NULL, NULL, &pdev->dev);
	else if (device_get_match_data(&pdev->dev) == &venc_desc)
		ret = mt6763_vcodec_mux_register(&pdev->dev);

	if (ret)
		mtk_clk_simple_remove(pdev);

	return ret;
}

static void clk_mt6763_media_remove(struct platform_device *pdev)
{
	if (device_get_match_data(&pdev->dev) == &audio_desc)
		of_platform_depopulate(&pdev->dev);
	mtk_clk_simple_remove(pdev);
}

static const struct of_device_id clk_mt6763_media_match[] = {
	{ .compatible = "mediatek,mt6763-audiosys", .data = &audio_desc },
	{ .compatible = "mediatek,mt6763-camsys", .data = &cam_desc },
	{ .compatible = "mediatek,mt6763-imgsys", .data = &img_desc },
	{ .compatible = "mediatek,mt6763-mfgcfg", .data = &mfg_desc },
	{ .compatible = "mediatek,mt6763-vencsys", .data = &venc_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, clk_mt6763_media_match);

static struct platform_driver clk_mt6763_media_driver = {
	.probe = clk_mt6763_media_probe,
	.remove = clk_mt6763_media_remove,
	.driver = {
		.name = "clk-mt6763-media",
		.of_match_table = clk_mt6763_media_match,
	},
};
module_platform_driver(clk_mt6763_media_driver);

MODULE_DESCRIPTION("MediaTek MT6763 graphics and media clocks");
MODULE_LICENSE("GPL");

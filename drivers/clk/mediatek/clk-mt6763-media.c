// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 graphics and multimedia clock gates */

#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mux/driver.h>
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
	if (ret || device_get_match_data(&pdev->dev) != &venc_desc)
		return ret;

	ret = mt6763_vcodec_mux_register(&pdev->dev);
	if (ret)
		mtk_clk_simple_remove(pdev);

	return ret;
}

static const struct of_device_id clk_mt6763_media_match[] = {
	{ .compatible = "mediatek,mt6763-camsys", .data = &cam_desc },
	{ .compatible = "mediatek,mt6763-imgsys", .data = &img_desc },
	{ .compatible = "mediatek,mt6763-mfgcfg", .data = &mfg_desc },
	{ .compatible = "mediatek,mt6763-vencsys", .data = &venc_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, clk_mt6763_media_match);

static struct platform_driver clk_mt6763_media_driver = {
	.probe = clk_mt6763_media_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6763-media",
		.of_match_table = clk_mt6763_media_match,
	},
};
module_platform_driver(clk_mt6763_media_driver);

MODULE_DESCRIPTION("MediaTek MT6763 graphics and media clocks");
MODULE_LICENSE("GPL");

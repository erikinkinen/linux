// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 graphics and multimedia clock gates */

#include <linux/module.h>
#include <linux/platform_device.h>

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

static const struct of_device_id clk_mt6763_media_match[] = {
	{ .compatible = "mediatek,mt6763-camsys", .data = &cam_desc },
	{ .compatible = "mediatek,mt6763-imgsys", .data = &img_desc },
	{ .compatible = "mediatek,mt6763-mfgcfg", .data = &mfg_desc },
	{ .compatible = "mediatek,mt6763-vencsys", .data = &venc_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, clk_mt6763_media_match);

static struct platform_driver clk_mt6763_media_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6763-media",
		.of_match_table = clk_mt6763_media_match,
	},
};
module_platform_driver(clk_mt6763_media_driver);

MODULE_DESCRIPTION("MediaTek MT6763 graphics and media clocks");
MODULE_LICENSE("GPL");

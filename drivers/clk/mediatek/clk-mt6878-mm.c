// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 multimedia clock gates
 *
 * Register layout and gate assignments from the MT6878 Android clock driver.
 * Copyright (c) 2023 MediaTek Inc.
 */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mm0_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

static const struct mtk_gate_regs mm1_cg_regs = {
	.set_ofs = 0x114,
	.clr_ofs = 0x118,
	.sta_ofs = 0x110,
};

#define GATE_MM0(_id, _name, _shift) \
	GATE_MTK_FLAGS(_id, _name, "disp0_ck", &mm0_cg_regs, _shift, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)
#define GATE_MM1(_id, _name, _shift) \
	GATE_MTK_FLAGS(_id, _name, "disp0_ck", &mm1_cg_regs, _shift, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)

static const struct mtk_gate mt6878_mm_clks[] = {
	GATE_MM0(CLK_MM_DISP_OVL0_2L, "mm_disp_ovl0_2l", 0),
	GATE_MM0(CLK_MM_DISP_OVL1_2L, "mm_disp_ovl1_2l", 1),
	GATE_MM0(CLK_MM_DISP_OVL2_2L, "mm_disp_ovl2_2l", 2),
	GATE_MM0(CLK_MM_DISP_OVL3_2L, "mm_disp_ovl3_2l", 3),
	GATE_MM0(CLK_MM_DISP_UFBC_WDMA0, "mm_disp_ufbc_wdma0", 4),
	GATE_MM0(CLK_MM_DISP_RSZ1, "mm_disp_rsz1", 5),
	GATE_MM0(CLK_MM_DISP_RSZ0, "mm_disp_rsz0", 6),
	GATE_MM0(CLK_MM_DISP_TDSHP0, "mm_disp_tdshp0", 7),
	GATE_MM0(CLK_MM_DISP_C3D0, "mm_disp_c3d0", 8),
	GATE_MM0(CLK_MM_DISP_COLOR0, "mm_disp_color0", 9),
	GATE_MM0(CLK_MM_DISP_CCORR0, "mm_disp_ccorr0", 10),
	GATE_MM0(CLK_MM_DISP_CCORR1, "mm_disp_ccorr1", 11),
	GATE_MM0(CLK_MM_DISP_AAL0, "mm_disp_aal0", 12),
	GATE_MM0(CLK_MM_DISP_GAMMA0, "mm_disp_gamma0", 13),
	GATE_MM0(CLK_MM_DISP_POSTMASK0, "mm_disp_postmask0", 14),
	GATE_MM0(CLK_MM_DISP_DITHER0, "mm_disp_dither0", 15),
	GATE_MM0(CLK_MM_DISP_TDSHP1, "mm_disp_tdshp1", 16),
	GATE_MM0(CLK_MM_DISP_C3D1, "mm_disp_c3d1", 17),
	GATE_MM0(CLK_MM_DISP_CCORR2, "mm_disp_ccorr2", 18),
	GATE_MM0(CLK_MM_DISP_CCORR3, "mm_disp_ccorr3", 19),
	GATE_MM0(CLK_MM_DISP_GAMMA1, "mm_disp_gamma1", 20),
	GATE_MM0(CLK_MM_DISP_DITHER1, "mm_disp_dither1", 21),
	GATE_MM0(CLK_MM_DISP_SPLITTER0, "mm_disp_splitter0", 22),
	GATE_MM0(CLK_MM_DISP_DSC_WRAP0, "mm_disp_dsc_wrap0", 23),
	GATE_MM0(CLK_MM_DISP_DSI0, "mm_disp_dsi0", 24),
	GATE_MM0(CLK_MM_DISP_DSI1, "mm_disp_dsi1", 25),
	GATE_MM0(CLK_MM_DISP_WDMA1, "mm_disp_wdma1", 26),
	GATE_MM0(CLK_MM_DISP_APB_BUS, "mm_disp_apb_bus", 27),
	GATE_MM0(CLK_MM_DISP_FAKE_ENG0, "mm_disp_fake_eng0", 28),
	GATE_MM0(CLK_MM_DISP_FAKE_ENG1, "mm_disp_fake_eng1", 29),
	GATE_MM0(CLK_MM_DISP_MUTEX0, "mm_disp_mutex0", 30),
	GATE_MM0(CLK_MM_SMI_COMMON, "mm_smi_common", 31),
	GATE_MM1(CLK_MM_DSI0, "mm_dsi0_ck", 0),
	GATE_MM1(CLK_MM_DSI1, "mm_dsi1_ck", 1),
	GATE_MM1(CLK_MM_26M, "mm_26m_ck", 11),
};

static const struct mtk_clk_desc mt6878_mm_desc = {
	.clks = mt6878_mm_clks,
	.num_clks = CLK_MM_NR_CLK,
};

static const struct platform_device_id mt6878_mm_id_table[] = {
	{ .name = "clk-mt6878-mm", .driver_data = (kernel_ulong_t)&mt6878_mm_desc },
	{ }
};
MODULE_DEVICE_TABLE(platform, mt6878_mm_id_table);

static struct platform_driver mt6878_mm_driver = {
	.probe = mtk_clk_pdev_probe,
	.remove = mtk_clk_pdev_remove,
	.driver = {
		.name = "clk-mt6878-mm",
	},
	.id_table = mt6878_mm_id_table,
};
module_platform_driver(mt6878_mm_driver);

MODULE_DESCRIPTION("MediaTek MT6878 multimedia clocks");
MODULE_LICENSE("GPL");

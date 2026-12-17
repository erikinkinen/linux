// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6877 multimedia clock gates, derived from MediaTek's Android clock driver.
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <dt-bindings/clock/mediatek,mt6877-clk.h>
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
	.set_ofs = 0x1a4,
	.clr_ofs = 0x1a8,
	.sta_ofs = 0x1a0,
};

#define GATE_MM0(_id, _name, _shift) \
	GATE_MTK_FLAGS(_id, _name, "disp0_ck", &mm0_cg_regs, _shift, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)
#define GATE_MM1(_id, _name, _shift) \
	GATE_MTK_FLAGS(_id, _name, "disp0_ck", &mm1_cg_regs, _shift, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)

static const struct mtk_gate mt6877_mm_clks[] = {
	GATE_MM0(CLK_MM_DISP_MUTEX0, "mm_disp_mutex0", 0),
	GATE_MM0(CLK_MM_APB_BUS, "mm_apb_bus", 1),
	GATE_MM0(CLK_MM_DISP_OVL0, "mm_disp_ovl0", 2),
	GATE_MM0(CLK_MM_DISP_RDMA0, "mm_disp_rdma0", 3),
	GATE_MM0(CLK_MM_DISP_OVL0_2L, "mm_disp_ovl0_2l", 4),
	GATE_MM0(CLK_MM_DISP_WDMA0, "mm_disp_wdma0", 5),
	GATE_MM0(CLK_MM_DISP_CCORR1, "mm_disp_ccorr1", 6),
	GATE_MM0(CLK_MM_DISP_RSZ0, "mm_disp_rsz0", 7),
	GATE_MM0(CLK_MM_DISP_AAL0, "mm_disp_aal0", 8),
	GATE_MM0(CLK_MM_DISP_CCORR0, "mm_disp_ccorr0", 9),
	GATE_MM0(CLK_MM_DISP_COLOR0, "mm_disp_color0", 10),
	GATE_MM0(CLK_MM_SMI_INFRA, "mm_smi_infra", 11),
	GATE_MM0(CLK_MM_DISP_GAMMA0, "mm_disp_gamma0", 13),
	GATE_MM0(CLK_MM_DISP_POSTMASK0, "mm_disp_postmask0", 14),
	GATE_MM0(CLK_MM_DISP_SPR0, "mm_disp_spr0", 15),
	GATE_MM0(CLK_MM_DISP_DITHER0, "mm_disp_dither0", 16),
	GATE_MM0(CLK_MM_SMI_COMMON, "mm_smi_common", 17),
	GATE_MM0(CLK_MM_DISP_CM0, "mm_disp_cm0", 18),
	GATE_MM0(CLK_MM_DSI0, "mm_dsi0", 19),
	GATE_MM0(CLK_MM_SMI_GALS, "mm_smi_gals", 22),
	GATE_MM0(CLK_MM_DISP_DSC_WRAP, "mm_disp_dsc_wrap", 23),
	GATE_MM0(CLK_MM_SMI_IOMMU, "mm_smi_iommu", 24),
	GATE_MM0(CLK_MM_DISP_OVL1_2L, "mm_disp_ovl1_2l", 25),
	GATE_MM0(CLK_MM_DISP_UFBC_WDMA0, "mm_disp_ufbc_wdma0", 26),
	GATE_MM1(CLK_MM_DSI0_DSI_CK_DOMAIN, "mm_dsi0_dsi_domain", 0),
	GATE_MM1(CLK_MM_DISP_26M, "mm_disp_26m_ck", 10),
};

static const struct mtk_clk_desc mt6877_mm_desc = {
	.clks = mt6877_mm_clks,
	.num_clks = ARRAY_SIZE(mt6877_mm_clks),
};

static const struct platform_device_id mt6877_mm_id_table[] = {
	{ .name = "clk-mt6877-mm", .driver_data = (kernel_ulong_t)&mt6877_mm_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(platform, mt6877_mm_id_table);

static struct platform_driver mt6877_mm_driver = {
	.probe = mtk_clk_pdev_probe,
	.remove = mtk_clk_pdev_remove,
	.driver = {
		.name = "clk-mt6877-mm",
	},
	.id_table = mt6877_mm_id_table,
};
module_platform_driver(mt6877_mm_driver);

MODULE_DESCRIPTION("MediaTek MT6877 multimedia clocks");
MODULE_LICENSE("GPL");

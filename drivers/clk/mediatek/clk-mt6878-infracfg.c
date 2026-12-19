// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs ifrao0_regs = {
	.set_ofs = 0x80,
	.clr_ofs = 0x84,
	.sta_ofs = 0x90,
};

static const struct mtk_gate_regs ifrao1_regs = {
	.set_ofs = 0x88,
	.clr_ofs = 0x8c,
	.sta_ofs = 0x94,
};

static const struct mtk_gate_regs ifrao2_regs = {
	.set_ofs = 0xa4,
	.clr_ofs = 0xa8,
	.sta_ofs = 0xac,
};

static const struct mtk_gate_regs ifrao3_regs = {
	.set_ofs = 0xc0,
	.clr_ofs = 0xc4,
	.sta_ofs = 0xc8,
};

static const struct mtk_gate_regs ifrao4_regs = {
	.set_ofs = 0xe0,
	.clr_ofs = 0xe4,
	.sta_ofs = 0xe8,
};

#define GATE_IFRAO(_id, _name, _parent, _regs, _shift) \
	GATE_MTK(_id, _name, _parent, _regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6878_infracfg_clks[] = {
	GATE_IFRAO(CLK_IFRAO_CQ_DMA_FPC, "ifrao_dma_fpc", "f26m_ck", &ifrao0_regs, 28),
	GATE_IFRAO(CLK_IFRAO_CCIF1_AP, "ifrao_ccif1_ap", "axi_ck", &ifrao1_regs, 12),
	GATE_IFRAO(CLK_IFRAO_CCIF1_MD, "ifrao_ccif1_md", "axi_ck", &ifrao1_regs, 13),
	GATE_IFRAO(CLK_IFRAO_CCIF_AP, "ifrao_ccif_ap", "axi_ck", &ifrao1_regs, 23),
	GATE_IFRAO(CLK_IFRAO_CCIF_MD, "ifrao_ccif_md", "axi_ck", &ifrao1_regs, 26),
	GATE_IFRAO(CLK_IFRAO_CLDMA_BCLK, "ifrao_cldmabclk", "axi_ck", &ifrao2_regs, 3),
	GATE_IFRAO(CLK_IFRAO_CQ_DMA, "ifrao_cq_dma", "axi_ck", &ifrao2_regs, 27),
	GATE_IFRAO(CLK_IFRAO_CCIF5_MD, "ifrao_ccif5_md", "axi_ck", &ifrao3_regs, 10),
	GATE_IFRAO(CLK_IFRAO_CCIF2_AP, "ifrao_ccif2_ap", "axi_ck", &ifrao3_regs, 16),
	GATE_IFRAO(CLK_IFRAO_CCIF2_MD, "ifrao_ccif2_md", "axi_ck", &ifrao3_regs, 17),
	GATE_IFRAO(CLK_IFRAO_DPMAIF_MAIN, "ifrao_dpmaif_main", "dpmaif_main_ck",
		   &ifrao3_regs, 26),
	GATE_IFRAO(CLK_IFRAO_CCIF4_MD, "ifrao_ccif4_md", "axi_ck", &ifrao3_regs, 29),
	GATE_IFRAO(CLK_IFRAO_RG_MMW_DPMAIF26M, "ifrao_dpmaif_26m", "f26m_ck",
		   &ifrao4_regs, 17),
};

static const struct mtk_clk_desc mt6878_infracfg_desc = {
	.clks = mt6878_infracfg_clks,
	.num_clks = CLK_IFRAO_NR_CLK,
};

static const struct of_device_id mt6878_infracfg_match[] = {
	{ .compatible = "mediatek,mt6878-infracfg-ao", .data = &mt6878_infracfg_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_infracfg_match);

static struct platform_driver mt6878_infracfg_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-infracfg",
		.of_match_table = mt6878_infracfg_match,
	},
};
module_platform_driver(mt6878_infracfg_driver);

MODULE_DESCRIPTION("MediaTek MT6878 infrastructure clocks");
MODULE_LICENSE("GPL");

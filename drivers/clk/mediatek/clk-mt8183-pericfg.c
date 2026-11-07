// SPDX-License-Identifier: GPL-2.0
//
// Copyright (c) 2018 MediaTek Inc.
// Author: Weiyi Lu <weiyi.lu@mediatek.com>

#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

#include <dt-bindings/clock/mt8183-clk.h>

static const struct mtk_gate_regs peri_cg_regs = {
	.set_ofs = 0x20c,
	.clr_ofs = 0x20c,
	.sta_ofs = 0x20c,
};

#define GATE_PERI(_id, _name, _parent, _shift) \
	GATE_MTK(_id, _name, _parent, &peri_cg_regs, _shift, \
		 &mtk_clk_gate_ops_no_setclr_inv)

static const struct mtk_gate mt8183_peri_clks[] = {
	GATE_PERI(CLK_PERI_AXI, "peri_axi", "axi_sel", 31),
};

static const struct mtk_clk_desc mt8183_peri_desc = {
	.clks = mt8183_peri_clks,
	.num_clks = ARRAY_SIZE(mt8183_peri_clks),
};

static const struct of_device_id of_match_clk_mt8183_pericfg[] = {
	{ .compatible = "mediatek,mt8183-pericfg", .data = &mt8183_peri_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt8183_pericfg);

static struct platform_driver clk_mt8183_pericfg_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt8183-pericfg",
		.of_match_table = of_match_clk_mt8183_pericfg,
	},
};
module_platform_driver(clk_mt8183_pericfg_drv);

MODULE_DESCRIPTION("MediaTek MT8183 peripheral clock driver");
MODULE_LICENSE("GPL");

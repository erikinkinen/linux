// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mminfra0_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

static const struct mtk_gate_regs mminfra1_regs = {
	.set_ofs = 0x114,
	.clr_ofs = 0x118,
	.sta_ofs = 0x110,
};

static const struct mtk_gate_regs mminfra0_hwv_regs = {
	.set_ofs = 0x0000,
	.clr_ofs = 0x0004,
	.sta_ofs = 0x1c00,
};

static const struct mtk_gate_regs mminfra1_hwv_regs = {
	.set_ofs = 0x0008,
	.clr_ofs = 0x000c,
	.sta_ofs = 0x1c04,
};

#define GATE_MMINFRA(_id, _name, _regs, _hwv_regs, _shift, _flags) { \
	.id = _id, \
	.name = _name, \
	.parent_name = "mminfra_ck", \
	.regs = _regs, \
	.hwv_regs = _hwv_regs, \
	.shift = _shift, \
	.ops = &mtk_clk_gate_hwv_ops_setclr, \
	.flags = CLK_OPS_PARENT_ENABLE | (_flags), \
}

static const struct mtk_gate mt6878_mminfra_clks[] = {
	GATE_MMINFRA(CLK_MMINFRA_GCE_D, "mminfra_gce_d",
		     &mminfra0_regs, &mminfra0_hwv_regs, 0, 0),
	GATE_MMINFRA(CLK_MMINFRA_GCE_M, "mminfra_gce_m",
		     &mminfra0_regs, &mminfra0_hwv_regs, 1, 0),
	GATE_MMINFRA(CLK_MMINFRA_GCE_26M, "mminfra_gce_26m",
		     &mminfra1_regs, &mminfra1_hwv_regs, 17, 0),
};

static const struct mtk_clk_desc mt6878_mminfra_desc = {
	.clks = mt6878_mminfra_clks,
	.num_clks = CLK_MMINFRA_CONFIG_NR_CLK,
};

static const struct of_device_id mt6878_mminfra_match[] = {
	{ .compatible = "mediatek,mt6878-mminfra-config", .data = &mt6878_mminfra_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_mminfra_match);

static struct platform_driver mt6878_mminfra_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-mminfra",
		.of_match_table = mt6878_mminfra_match,
	},
};
module_platform_driver(mt6878_mminfra_driver);

MODULE_DESCRIPTION("MediaTek MT6878 multimedia infrastructure clocks");
MODULE_LICENSE("GPL");

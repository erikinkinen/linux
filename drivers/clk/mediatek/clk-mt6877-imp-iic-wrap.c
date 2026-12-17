// SPDX-License-Identifier: GPL-2.0-only
/* MT6877 I2C wrapper clocks. */

#include <dt-bindings/clock/mediatek,mt6877-clk.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs imp_iic_regs = {
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
	.sta_ofs = 0xe00,
};

#define GATE_IMP(_id, _name) \
	GATE_MTK_FLAGS(_id, _name, "i2c_ck", &imp_iic_regs, 0, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)

static const struct mtk_gate imp_w_clks[] = {
	GATE_IMP(CLK_IMPW_AP_CLOCK_I2C0, "impw_i2c0"),
};

static const struct mtk_gate imp_s_clks[] = {
	GATE_IMP(CLK_IMPS_AP_CLOCK_I2C5, "imps_i2c5"),
};

static const struct mtk_clk_desc imp_w_desc = {
	.clks = imp_w_clks,
	.num_clks = ARRAY_SIZE(imp_w_clks),
};

static const struct mtk_clk_desc imp_s_desc = {
	.clks = imp_s_clks,
	.num_clks = ARRAY_SIZE(imp_s_clks),
};

static const struct of_device_id mt6877_imp_iic_match[] = {
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-w", .data = &imp_w_desc },
	{ .compatible = "mediatek,mt6877-imp-iic-wrap-s", .data = &imp_s_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6877_imp_iic_match);

static struct platform_driver mt6877_imp_iic_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6877-imp-iic-wrap",
		.of_match_table = mt6877_imp_iic_match,
	},
};
module_platform_driver(mt6877_imp_iic_driver);

MODULE_DESCRIPTION("MediaTek MT6877 I2C wrapper clocks");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-mux.h"

static const char * const mt6878_spmi_parents[] = {
	"tck_26m_mx9_ck", "f26m_d2", "osc_d8", "osc_d10",
	"osc_d16", "osc_d7", "clkrtc", "mainpll_d7_d8",
	"mainpll_d6_d8", "mainpll_d5_d8",
};

static const struct mtk_mux mt6878_vlp_muxes[] = {
	MUX_CLR_SET_UPD(CLK_VLP_SPMI_P_MST_SEL, "vlp_spmi_p_sel",
			mt6878_spmi_parents, 0x8, 0xc, 0x10, 16, 4, 0x4, 2),
	MUX_CLR_SET_UPD(CLK_VLP_SPMI_M_MST_SEL, "vlp_spmi_m_sel",
			mt6878_spmi_parents, 0x8, 0xc, 0x10, 24, 4, 0x4, 3),
};

static const struct mtk_fixed_factor mt6878_vlp_factors[] = {
	FACTOR(CLK_VLP_SPMI_P_MST, "vlp_spmi_p", "vlp_spmi_p_sel", 1, 1),
	FACTOR(CLK_VLP_SPMI_M_MST, "vlp_spmi_m", "vlp_spmi_m_sel", 1, 1),
};

struct mt6878_vlp {
	struct clk_hw_onecell_data *clocks;
	bool factors_registered;
	bool muxes_registered;
};

static void mt6878_vlp_release(void *data)
{
	struct mt6878_vlp *vlp = data;

	if (vlp->muxes_registered)
		mtk_clk_unregister_muxes(mt6878_vlp_muxes,
					 ARRAY_SIZE(mt6878_vlp_muxes), vlp->clocks);
	if (vlp->factors_registered)
		mtk_clk_unregister_factors(mt6878_vlp_factors,
					   ARRAY_SIZE(mt6878_vlp_factors), vlp->clocks);
}

static int mt6878_vlp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6878_vlp *vlp;
	int ret;

	vlp = devm_kzalloc(dev, sizeof(*vlp), GFP_KERNEL);
	if (!vlp)
		return -ENOMEM;

	vlp->clocks = mtk_devm_alloc_clk_data(dev, CLK_VLP_NR_CLK);
	if (!vlp->clocks)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, mt6878_vlp_release, vlp);
	if (ret)
		return ret;

	ret = mtk_clk_register_factors(mt6878_vlp_factors,
				       ARRAY_SIZE(mt6878_vlp_factors), vlp->clocks);
	if (ret)
		return ret;
	vlp->factors_registered = true;

	ret = mtk_clk_register_muxes(dev, mt6878_vlp_muxes,
				     ARRAY_SIZE(mt6878_vlp_muxes), dev->of_node,
				     NULL, vlp->clocks);
	if (ret)
		return ret;
	vlp->muxes_registered = true;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					   vlp->clocks);
}

static const struct of_device_id mt6878_vlp_match[] = {
	{ .compatible = "mediatek,mt6878-vlpck" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_vlp_match);

static struct platform_driver mt6878_vlp_driver = {
	.probe = mt6878_vlp_probe,
	.driver = {
		.name = "clk-mt6878-vlp",
		.of_match_table = mt6878_vlp_match,
	},
};
module_platform_driver(mt6878_vlp_driver);

MODULE_DESCRIPTION("MediaTek MT6878 VLP clocks");
MODULE_LICENSE("GPL");

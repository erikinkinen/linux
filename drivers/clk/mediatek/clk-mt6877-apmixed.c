// SPDX-License-Identifier: GPL-2.0-only
/* MT6877 PLLs used as display top-clock parents. */

#include <dt-bindings/clock/mediatek,mt6877-clk.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-pll.h"

#define MT6877_PLL(_id, _name, _reg, _flags, _mask) { \
	.id = _id, .name = _name, .reg = _reg, .en_reg = _reg, \
	.en_mask = _mask, .pwr_reg = (_reg) + 0xc, .flags = _flags, \
	.rst_bar_mask = BIT(23), .fmax = 3800UL * MHZ, \
	.fmin = 1500UL * MHZ, .pd_reg = (_reg) + 4, .pd_shift = 24, \
	.pcw_reg = (_reg) + 4, .pcwbits = 22, .pcwibits = 8, \
}

static const struct mtk_pll_data mt6877_plls[] = {
	MT6877_PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x350,
		   HAVE_RST_BAR | PLL_AO, BIT(0)),
	MT6877_PLL(CLK_APMIXED_UNIVPLL, "univpll", 0x308,
		   HAVE_RST_BAR, BIT(0)),
	MT6877_PLL(CLK_APMIXED_MSDCPLL, "msdcpll", 0x360, 0, BIT(0)),
	MT6877_PLL(CLK_APMIXED_MMPLL, "mmpll", 0x3a0,
		   HAVE_RST_BAR, BIT(0)),
	MT6877_PLL(CLK_APMIXED_TVDPLL, "tvdpll", 0x248, 0, BIT(0)),
	MT6877_PLL(CLK_APMIXED_USBPLL, "usbpll", 0x318, 0, BIT(0)),
};

static int mt6877_apmixed_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data;
	int ret;

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_plls(&pdev->dev, mt6877_plls,
				    ARRAY_SIZE(mt6877_plls), clk_data);
	if (ret)
		goto free_data;

	ret = of_clk_add_hw_provider(pdev->dev.of_node, of_clk_hw_onecell_get,
				     clk_data);
	if (ret)
		goto unregister_plls;

	platform_set_drvdata(pdev, clk_data);
	return 0;

unregister_plls:
	mtk_clk_unregister_plls(mt6877_plls, ARRAY_SIZE(mt6877_plls), clk_data);
free_data:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void mt6877_apmixed_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	mtk_clk_unregister_plls(mt6877_plls, ARRAY_SIZE(mt6877_plls), clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id mt6877_apmixed_of_match[] = {
	{ .compatible = "mediatek,mt6877-apmixedsys" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6877_apmixed_of_match);

static struct platform_driver mt6877_apmixed_driver = {
	.probe = mt6877_apmixed_probe,
	.remove = mt6877_apmixed_remove,
	.driver = {
		.name = "clk-mt6877-apmixed",
		.of_match_table = mt6877_apmixed_of_match,
	},
};
module_platform_driver(mt6877_apmixed_driver);

MODULE_DESCRIPTION("MediaTek MT6877 display PLLs");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/* MT6877 top clock sources required by the display controller. */

#include <dt-bindings/clock/mediatek,mt6877-clk.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-mux.h"

static DEFINE_SPINLOCK(mt6877_topckgen_lock);

static const struct mtk_fixed_factor mt6877_top_factors[] = {
	FACTOR(CLK_TOP_MAINPLL_D4, "mainpll_d4", "mainpll", 1, 4),
	FACTOR(CLK_TOP_MAINPLL_D4_D2, "mainpll_d4_d2", "mainpll", 1, 8),
	FACTOR(CLK_TOP_MAINPLL_D4_D4, "mainpll_d4_d4", "mainpll", 1, 16),
	FACTOR(CLK_TOP_MAINPLL_D4_D8, "mainpll_d4_d8", "mainpll", 1, 32),
	FACTOR(CLK_TOP_MAINPLL_D5_D2, "mainpll_d5_d2", "mainpll", 1, 10),
	FACTOR(CLK_TOP_MAINPLL_D6, "mainpll_d6", "mainpll", 1, 6),
	FACTOR(CLK_TOP_MAINPLL_D6_D2, "mainpll_d6_d2", "mainpll", 1, 12),
	FACTOR(CLK_TOP_MAINPLL_D7_D2, "mainpll_d7_d2", "mainpll", 1, 14),
	FACTOR(CLK_TOP_UNIVPLL_D4, "univpll_d4", "univpll", 1, 4),
	FACTOR(CLK_TOP_UNIVPLL_D4_D2, "univpll_d4_d2", "univpll", 1, 8),
	FACTOR(CLK_TOP_UNIVPLL_D4_D4, "univpll_d4_d4", "univpll", 1, 16),
	FACTOR(CLK_TOP_UNIVPLL_D5_D2, "univpll_d5_d2", "univpll", 1, 10),
	FACTOR(CLK_TOP_UNIVPLL_D5_D4, "univpll_d5_d4", "univpll", 1, 20),
	FACTOR(CLK_TOP_UNIVPLL_D6, "univpll_d6", "univpll", 1, 6),
	FACTOR(CLK_TOP_UNIVPLL_D6_D2, "univpll_d6_d2", "univpll", 1, 12),
	FACTOR(CLK_TOP_UNIVPLL_D6_D4, "univpll_d6_d4", "univpll", 1, 24),
	FACTOR(CLK_TOP_MMPLL_D5_D2, "mmpll_d5_d2", "mmpll", 1, 10),
	FACTOR(CLK_TOP_MMPLL_D6_D2, "mmpll_d6_d2", "mmpll", 1, 12),
	FACTOR(CLK_TOP_MMPLL_D7, "mmpll_d7", "mmpll", 1, 7),
	FACTOR(CLK_TOP_TVDPLL, "tvdpll_ck", "tvdpll", 1, 1),
	FACTOR(CLK_TOP_TCK_26M_MX9, "tck_26m_mx9_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_MSDCPLL_D2, "msdcpll_d2", "msdcpll", 1, 2),
	FACTOR(CLK_TOP_AXI, "axi_ck", "axi_sel", 1, 1),
	FACTOR(CLK_TOP_DISP0, "disp0_ck", "disp0_sel", 1, 1),
	FACTOR(CLK_TOP_AES_UFSFDE, "aes_ufsfde_ck", "aes_ufsfde_sel", 1, 1),
	FACTOR(CLK_TOP_UFS, "ufs_ck", "ufs_sel", 1, 1),
	FACTOR(CLK_TOP_I2C, "i2c_ck", "i2c_sel", 1, 1),
	FACTOR(CLK_TOP_FUSB_TOP, "fusb_ck", "usb_sel", 1, 1),
	FACTOR(CLK_TOP_FSSUSB_XHCI, "fssusb_xhci_ck", "ssusb_xhci_sel", 1, 1),
};

static const char * const mt6877_disp0_parents[] = {
	"tck_26m_mx9_ck", "univpll_d6_d2", "mainpll_d5_d2",
	"mmpll_d6_d2", "univpll_d5_d2", "univpll_d4_d2",
	"mmpll_d7", "univpll_d6", "mainpll_d4", "tvdpll_ck",
	"mmpll_d5_d2", "univpll_d4",
};

static const char * const mt6877_usb_parents[] = {
	"tck_26m_mx9_ck", "univpll_d5_d4", "univpll_d6_d4",
	"univpll_d5_d2",
};

static const char * const mt6877_axi_parents[] = {
	"tck_26m_mx9_ck", "mainpll_d4_d4", "mainpll_d7_d2",
	"mainpll_d4_d2", "mainpll_d5_d2", "mainpll_d6_d2", "osc_d4",
};

static const char * const mt6877_aes_ufsfde_parents[] = {
	"tck_26m_mx9_ck", "mainpll_d4", "mainpll_d4_d2",
	"mainpll_d6", "mainpll_d4_d4", "univpll_d4_d2", "univpll_d6",
};

static const char * const mt6877_ufs_parents[] = {
	"tck_26m_mx9_ck", "mainpll_d4_d4", "mainpll_d4_d8",
	"univpll_d4_d4", "mainpll_d6_d2", "mainpll_d5_d2", "msdcpll_d2",
};

static const char * const mt6877_i2c_parents[] = {
	"tck_26m_mx9_ck", "mainpll_d4_d8", "univpll_d5_d4",
};

static const struct mtk_mux mt6877_top_muxes[] = {
	MUX_GATE_CLR_SET_UPD_FLAGS(CLK_TOP_AXI_SEL, "axi_sel",
				   mt6877_axi_parents, 0x10, 0x14, 0x18,
				   0, 3, 7, 0x04, 0, CLK_IS_CRITICAL),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_DISP0_SEL, "disp0_sel",
			     mt6877_disp0_parents, 0x20, 0x24, 0x28,
			     0, 4, 7, 0x04, 4),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_USB_TOP_SEL, "usb_sel",
			     mt6877_usb_parents, 0xa0, 0xa4, 0xa8,
			     0, 2, 7, 0x08, 5),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SSUSB_XHCI_SEL, "ssusb_xhci_sel",
			     mt6877_usb_parents, 0xa0, 0xa4, 0xa8,
			     8, 2, 15, 0x08, 6),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AES_UFSFDE_SEL, "aes_ufsfde_sel",
			     mt6877_aes_ufsfde_parents, 0xd0, 0xd4, 0xd8,
			     0, 3, 7, 0x08, 17),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_UFS_SEL, "ufs_sel",
			     mt6877_ufs_parents, 0xd0, 0xd4, 0xd8,
			     8, 3, 15, 0x08, 18),
	MUX_CLR_SET_UPD(CLK_TOP_I2C_SEL, "i2c_sel",
			mt6877_i2c_parents, 0xb0, 0xb4, 0xb8,
			0, 2, 0x08, 9),
};

static int mt6877_topckgen_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data;
	int ret;

	clk_data = mtk_alloc_clk_data(CLK_TOP_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_factors(mt6877_top_factors,
				       ARRAY_SIZE(mt6877_top_factors), clk_data);
	if (ret)
		goto free_data;

	ret = mtk_clk_register_muxes(&pdev->dev, mt6877_top_muxes,
				     ARRAY_SIZE(mt6877_top_muxes), pdev->dev.of_node,
				     &mt6877_topckgen_lock, clk_data);
	if (ret)
		goto unregister_factors;

	ret = of_clk_add_hw_provider(pdev->dev.of_node, of_clk_hw_onecell_get,
				     clk_data);
	if (ret)
		goto unregister_muxes;

	platform_set_drvdata(pdev, clk_data);
	return 0;

unregister_muxes:
	mtk_clk_unregister_muxes(mt6877_top_muxes,
				 ARRAY_SIZE(mt6877_top_muxes), clk_data);
unregister_factors:
	mtk_clk_unregister_factors(mt6877_top_factors,
				   ARRAY_SIZE(mt6877_top_factors), clk_data);
free_data:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void mt6877_topckgen_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	mtk_clk_unregister_muxes(mt6877_top_muxes,
				 ARRAY_SIZE(mt6877_top_muxes), clk_data);
	mtk_clk_unregister_factors(mt6877_top_factors,
				   ARRAY_SIZE(mt6877_top_factors), clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id mt6877_topckgen_of_match[] = {
	{ .compatible = "mediatek,mt6877-topckgen" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6877_topckgen_of_match);

static struct platform_driver mt6877_topckgen_driver = {
	.probe = mt6877_topckgen_probe,
	.remove = mt6877_topckgen_remove,
	.driver = {
		.name = "clk-mt6877-topckgen",
		.of_match_table = mt6877_topckgen_of_match,
	},
};
module_platform_driver(mt6877_topckgen_driver);

MODULE_DESCRIPTION("MediaTek MT6877 display top clocks");
MODULE_LICENSE("GPL");

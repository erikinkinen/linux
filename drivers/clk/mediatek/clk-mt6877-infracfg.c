// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6877 infrastructure clocks used by PMIC wrapper and UFS.
 *
 * Copyright (C) 2026 Erik Inkinen
 */

#include <dt-bindings/clock/mediatek,mt6877-clk.h>
#include <linux/clk-provider.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs ifrao0_regs = {
	.set_ofs = 0x80,
	.clr_ofs = 0x84,
	.sta_ofs = 0x90,
};

static const struct mtk_gate_regs ifrao2_regs = {
	.set_ofs = 0xa4,
	.clr_ofs = 0xa8,
	.sta_ofs = 0xac,
};

#define GATE_IFRAO0(_id, _name, _shift) \
	GATE_MTK(_id, _name, "clk26m", &ifrao0_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)
#define GATE_IFRAO2(_id, _name, _shift) \
	GATE_MTK(_id, _name, "clk26m", &ifrao2_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)
#define GATE_IFRAO2_PARENT(_id, _name, _parent, _shift) \
	GATE_MTK(_id, _name, _parent, &ifrao2_regs, _shift, \
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mt6877_infracfg_clks[] = {
	GATE_IFRAO0(CLK_IFRAO_PMIC_TMR, "ifrao_pmic_tmr", 0),
	GATE_IFRAO0(CLK_IFRAO_PMIC_AP, "ifrao_pmic_ap", 1),
	GATE_IFRAO2_PARENT(CLK_IFRAO_SSUSB, "ifrao_ssusb", "fusb_ck", 1),
	GATE_IFRAO2_PARENT(CLK_IFRAO_UNIPRO_SYSCLK, "ifrao_unipro_sysclk",
			   "ufs_ck", 11),
	GATE_IFRAO2(CLK_IFRAO_UFS_MP_SAP_BCLK, "ifrao_ufs_bclk", 13),
	GATE_IFRAO2_PARENT(CLK_IFRAO_APDMA, "ifrao_apdma", "axi_ck", 18),
	GATE_IFRAO2_PARENT(CLK_IFRAO_UFS, "ifrao_ufs", "ufs_ck", 28),
	GATE_IFRAO2_PARENT(CLK_IFRAO_AES_UFSFDE, "ifrao_aes_ufsfde",
			   "aes_ufsfde_ck", 29),
	GATE_IFRAO2_PARENT(CLK_IFRAO_SSUSB_XHCI, "ifrao_ssusb_xhci",
			   "fssusb_xhci_ck", 31),
};

static int mt6877_infracfg_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data;
	struct device_node *node = pdev->dev.of_node;
	int ret;

	clk_data = mtk_alloc_clk_data(CLK_IFRAO_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_gates(&pdev->dev, node, mt6877_infracfg_clks,
				     ARRAY_SIZE(mt6877_infracfg_clks), clk_data);
	if (ret)
		goto free_clk_data;

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto unregister_gates;

	platform_set_drvdata(pdev, clk_data);
	return 0;

unregister_gates:
	mtk_clk_unregister_gates(mt6877_infracfg_clks,
				 ARRAY_SIZE(mt6877_infracfg_clks), clk_data);
free_clk_data:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void mt6877_infracfg_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	mtk_clk_unregister_gates(mt6877_infracfg_clks,
				 ARRAY_SIZE(mt6877_infracfg_clks), clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id mt6877_infracfg_of_match[] = {
	{ .compatible = "mediatek,mt6877-infracfg-ao" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6877_infracfg_of_match);

static struct platform_driver mt6877_infracfg_driver = {
	.probe = mt6877_infracfg_probe,
	.remove = mt6877_infracfg_remove,
	.driver = {
		.name = "clk-mt6877-infracfg",
		.of_match_table = mt6877_infracfg_of_match,
	},
};
module_platform_driver(mt6877_infracfg_driver);

MODULE_DESCRIPTION("MediaTek MT6877 infrastructure clocks");
MODULE_LICENSE("GPL");

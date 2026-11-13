// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

/* A set bit stops the clock; enable requests use the clear alias. */
static const struct mtk_gate_regs mt6878_i2c_regs = {
	.sta_ofs = 0xe00,
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
};

static const struct mtk_gate_regs mt6878_peri_regs[] = {
	{ .sta_ofs = 0x10, .set_ofs = 0x24, .clr_ofs = 0x28 },
	{ .sta_ofs = 0x14, .set_ofs = 0x2c, .clr_ofs = 0x30 },
	{ .sta_ofs = 0x18, .set_ofs = 0x34, .clr_ofs = 0x38 },
};

static const struct mtk_gate_regs mt6878_ufs_regs = {
	.sta_ofs = 0x04,
	.set_ofs = 0x08,
	.clr_ofs = 0x0c,
};

/* Firmware also uses these I3C gates, outside Linux's clock tree. */
#define MT6878_I2C(_id, _name, _bit) \
	GATE_MTK_FLAGS(_id, _name, "i2c_ck", &mt6878_i2c_regs, _bit, \
		       &mtk_clk_gate_ops_setclr, CLK_IGNORE_UNUSED)

#define MT6878_PERI(_id, _name, _parent, _bank, _bit) \
	GATE_MTK_FLAGS(_id, _name, _parent, &mt6878_peri_regs[_bank], _bit, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)

#define MT6878_UFS(_id, _name, _parent, _bit) \
	GATE_MTK_FLAGS(_id, _name, _parent, &mt6878_ufs_regs, _bit, \
		       &mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)

static const struct mtk_gate mt6878_i2c_cs[] = {
	MT6878_I2C(CLK_IM_C_S_I3C5_W1S, "im_c_s_i3c5_w1s", 0),
	MT6878_I2C(CLK_IM_C_S_SEC_EN_W1S, "im_c_s_sec_w1s", 1),
};

static const struct mtk_gate mt6878_i2c_es[] = {
	MT6878_I2C(CLK_IMP_E_S_I3C0_W1S, "imp_e_s_i3c0_w1s", 0),
	MT6878_I2C(CLK_IMP_E_S_I3C1_W1S, "imp_e_s_i3c1_w1s", 1),
	MT6878_I2C(CLK_IMP_E_S_I3C2_W1S, "imp_e_s_i3c2_w1s", 2),
	MT6878_I2C(CLK_IMP_E_S_I3C4_W1S, "imp_e_s_i3c4_w1s", 3),
	MT6878_I2C(CLK_IMP_E_S_I3C9_W1S, "imp_e_s_i3c9_w1s", 4),
	MT6878_I2C(CLK_IMP_E_S_SEC_EN_W1S, "imp_e_s_sec_w1s", 5),
};

static const struct mtk_gate mt6878_i2c_ess[] = {
	MT6878_I2C(CLK_IMP_ES_S_I3C10_W1S, "imp_es_s_i3c10_w1s", 0),
	MT6878_I2C(CLK_IMP_ES_S_I3C11_W1S, "imp_es_s_i3c11_w1s", 1),
	MT6878_I2C(CLK_IMP_ES_S_I3C12_W1S, "imp_es_s_i3c12_w1s", 2),
	MT6878_I2C(CLK_IMP_ES_S_SEC_EN_W1S, "imp_es_s_sec_w1s", 3),
};

static const struct mtk_gate mt6878_i2c_ws[] = {
	MT6878_I2C(CLK_IMP_W_S_I3C3_W1S, "imp_w_s_i3c3_w1s", 0),
	MT6878_I2C(CLK_IMP_W_S_I3C6_W1S, "imp_w_s_i3c6_w1s", 1),
	MT6878_I2C(CLK_IMP_W_S_I3C7_W1S, "imp_w_s_i3c7_w1s", 2),
	MT6878_I2C(CLK_IMP_W_S_I3C8_W1S, "imp_w_s_i3c8_w1s", 3),
	MT6878_I2C(CLK_IMP_W_S_SEC_EN_W1S, "imp_w_s_sec_w1s", 4),
};

static const struct mtk_gate mt6878_peri_clks[] = {
	MT6878_PERI(CLK_PERAOP_UART0, "peraop_uart0", "uart_ck", 0, 0),
	MT6878_PERI(CLK_PERAOP_UART1, "peraop_uart1", "uart_ck", 0, 1),
	MT6878_PERI(CLK_PERAOP_UART2, "peraop_uart2", "uart_ck", 0, 2),
	MT6878_PERI(CLK_PERAOP_PWM_H, "peraop_pwm_h", "axip_ck", 0, 4),
	MT6878_PERI(CLK_PERAOP_PWM_B, "peraop_pwm_b", "pwm_ck", 0, 5),
	MT6878_PERI(CLK_PERAOP_PWM_FB1, "peraop_pwm_fb1", "pwm_ck", 0, 6),
	MT6878_PERI(CLK_PERAOP_PWM_FB2, "peraop_pwm_fb2", "pwm_ck", 0, 7),
	MT6878_PERI(CLK_PERAOP_PWM_FB3, "peraop_pwm_fb3", "pwm_ck", 0, 8),
	MT6878_PERI(CLK_PERAOP_PWM_FB4, "peraop_pwm_fb4", "pwm_ck", 0, 9),
	MT6878_PERI(CLK_PERAOP_SPI0_B, "peraop_spi0_b", "spi0_ck", 0, 12),
	MT6878_PERI(CLK_PERAOP_SPI1_B, "peraop_spi1_b", "spi1_ck", 0, 13),
	MT6878_PERI(CLK_PERAOP_SPI2_B, "peraop_spi2_b", "spi2_ck", 0, 14),
	MT6878_PERI(CLK_PERAOP_SPI3_B, "peraop_spi3_b", "spi3_ck", 0, 15),
	MT6878_PERI(CLK_PERAOP_SPI4_B, "peraop_spi4_b", "spi4_ck", 0, 16),
	MT6878_PERI(CLK_PERAOP_SPI5_B, "peraop_spi5_b", "spi5_ck", 0, 17),
	MT6878_PERI(CLK_PERAOP_SPI6_B, "peraop_spi6_b", "spi6_ck", 0, 18),
	MT6878_PERI(CLK_PERAOP_SPI7_B, "peraop_spi7_b", "spi7_ck", 0, 19),
	MT6878_PERI(CLK_PERAOP_DMA_B, "peraop_dma_b", "axip_ck", 0, 29),
	MT6878_PERI(CLK_PERAOP_SSUSB0_FRMCNT, "peraop_ssusb0_frmcnt",
		    "usb20_pll_d4", 1, 1),
	MT6878_PERI(CLK_PERAOP_MSDC0, "peraop_msdc0", "msdc50_0_ck", 1, 7),
	MT6878_PERI(CLK_PERAOP_MSDC0_H, "peraop_msdc0_h", "msdc5hclk_ck", 1, 8),
	MT6878_PERI(CLK_PERAOP_MSDC0_FAES, "peraop_msdc0_faes", "aes_msdcfde_ck", 1, 9),
	MT6878_PERI(CLK_PERAOP_MSDC0_MST_F, "peraop_msdc0_mst_f", "axip_ck", 1, 10),
	MT6878_PERI(CLK_PERAOP_MSDC0_SLV_H, "peraop_msdc0_slv_h", "axip_ck", 1, 11),
	MT6878_PERI(CLK_PERAOP_MSDC1, "peraop_msdc1", "msdc30_1_ck", 1, 12),
	MT6878_PERI(CLK_PERAOP_MSDC1_H, "peraop_msdc1_h", "msdc30_1_h_ck", 1, 13),
	MT6878_PERI(CLK_PERAOP_MSDC1_MST_F, "peraop_msdc1_mst_f", "axip_ck", 1, 14),
	MT6878_PERI(CLK_PERAOP_MSDC1_SLV_H, "peraop_msdc1_slv_h", "axip_ck", 1, 15),
	MT6878_PERI(CLK_PERAOP_AUDIO0, "peraop_audio0", "axip_ck", 2, 0),
	MT6878_PERI(CLK_PERAOP_AUDIO1, "peraop_audio1", "axip_ck", 2, 1),
	MT6878_PERI(CLK_PERAOP_AUDIO2, "peraop_audio2", "aud_intbus_ck", 2, 2),
};

static const struct mtk_gate mt6878_ufs_ao_clks[] = {
	MT6878_UFS(CLK_UFSAO_UNIPRO_TX_SYM, "ufsao_unipro_tx_sym", "f26m_ck", 0),
	MT6878_UFS(CLK_UFSAO_UNIPRO_RX_SYM0, "ufsao_unipro_rx_sym0", "f26m_ck", 1),
	MT6878_UFS(CLK_UFSAO_UNIPRO_RX_SYM1, "ufsao_unipro_rx_sym1", "f26m_ck", 2),
	MT6878_UFS(CLK_UFSAO_UNIPRO_SYS, "ufsao_unipro_sys", "ufs_ck", 3),
	MT6878_UFS(CLK_UFSAO_UNIPRO_SAP_CFG, "ufsao_unipro_sap_cfg", "f26m_ck", 8),
	MT6878_UFS(CLK_UFSAO_PHY_TOP_AHB_S_BUS, "ufsao_phy_ahb_s_bus", "hf_fufs_faxi_ck", 9),
};

static const struct mtk_gate mt6878_ufs_pdn_clks[] = {
	MT6878_UFS(CLK_UFSPDN_UFSHCI, "ufspdn_ufshci", "ufs_ck", 0),
	MT6878_UFS(CLK_UFSPDN_UFSHCI_AES, "ufspdn_ufshci_aes", "aes_ufsfde_ck", 1),
	MT6878_UFS(CLK_UFSPDN_UFSHCI_AHB, "ufspdn_UFSHCI_ahb", "hf_fufs_faxi_ck", 3),
	MT6878_UFS(CLK_UFSPDN_UFSHCI_AXI, "ufspdn_UFSHCI_axi", "hf_fufs_fmem_sub_ck", 5),
};

static const struct mtk_clk_desc mt6878_i2c_cs_desc = {
	.clks = mt6878_i2c_cs,
	.num_clks = ARRAY_SIZE(mt6878_i2c_cs),
};

static const struct mtk_clk_desc mt6878_i2c_es_desc = {
	.clks = mt6878_i2c_es,
	.num_clks = ARRAY_SIZE(mt6878_i2c_es),
};

static const struct mtk_clk_desc mt6878_i2c_ess_desc = {
	.clks = mt6878_i2c_ess,
	.num_clks = ARRAY_SIZE(mt6878_i2c_ess),
};

static const struct mtk_clk_desc mt6878_i2c_ws_desc = {
	.clks = mt6878_i2c_ws,
	.num_clks = ARRAY_SIZE(mt6878_i2c_ws),
};

static const struct mtk_clk_desc mt6878_peri_clks_desc = {
	.clks = mt6878_peri_clks,
	.num_clks = ARRAY_SIZE(mt6878_peri_clks),
};

static const struct mtk_clk_desc mt6878_ufs_ao_clks_desc = {
	.clks = mt6878_ufs_ao_clks,
	.num_clks = ARRAY_SIZE(mt6878_ufs_ao_clks),
};

static const struct mtk_clk_desc mt6878_ufs_pdn_clks_desc = {
	.clks = mt6878_ufs_pdn_clks,
	.num_clks = ARRAY_SIZE(mt6878_ufs_pdn_clks),
};

static const struct of_device_id mt6878_pericfg_match[] = {
	{ .compatible = "mediatek,mt6878-imp_iic_wrap-cs", .data = &mt6878_i2c_cs_desc },
	{ .compatible = "mediatek,mt6878-imp_iic_wrap-es", .data = &mt6878_i2c_es_desc },
	{ .compatible = "mediatek,mt6878-imp_iic_wrap-ess", .data = &mt6878_i2c_ess_desc },
	{ .compatible = "mediatek,mt6878-imp_iic_wrap-ws", .data = &mt6878_i2c_ws_desc },
	{ .compatible = "mediatek,mt6878-pericfg-ao", .data = &mt6878_peri_clks_desc },
	{ .compatible = "mediatek,mt6878-ufscfg-ao", .data = &mt6878_ufs_ao_clks_desc },
	{ .compatible = "mediatek,mt6878-ufscfg-pdn", .data = &mt6878_ufs_pdn_clks_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_pericfg_match);

static struct platform_driver mt6878_pericfg_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-pericfg",
		.of_match_table = mt6878_pericfg_match,
	},
};
module_platform_driver(mt6878_pericfg_driver);

MODULE_DESCRIPTION("MediaTek MT6878 peripheral, I2C and UFS clock gates");
MODULE_LICENSE("GPL");

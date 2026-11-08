// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (C) 2026 Erik Inkinen */

#include <dt-bindings/clock/mediatek,mt6878-clock.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-mux.h"

static const char * const mt6878_parents_axi_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d4",
	"mainpll_d7_d2",
	"mainpll_d4_d2",
	"mainpll_d5_d2",
	"mainpll_d6_d2",
	"osc_d4",
};

static const char * const mt6878_parents_axip_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d4",
	"mainpll_d7_d2",
	"osc_d4",
};

static const char * const mt6878_parents_axi_ufs_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d8",
	"mainpll_d7_d4",
	"osc_d8",
};

static const char * const mt6878_parents_bus_aximem_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d7_d2",
	"mainpll_d5_d2",
	"mainpll_d4_d2",
	"mainpll_d6",
};

static const char * const mt6878_parents_disp0_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d5_d2",
	"mainpll_d4_d2",
	"mainpll_d6",
	"univpll_d6",
	"mmpll_d6",
	"univpll_d4",
};

static const char * const mt6878_parents_mminfra_sel[] = {
	"tck_26m_mx9_ck",
	"osc_d2",
	"mainpll_d5_d2",
	"mmpll_d6_d2",
	"mainpll_d4_d2",
	"mmpll_d4_d2",
	"mainpll_d6",
	"mmpll_d7",
	"univpll_d6",
	"mainpll_d5",
	"mmpll_d6",
	"univpll_d5",
	"mainpll_d4",
	"univpll_d4",
	"mmpll_d4",
	"mmpll_d5_d2",
};

static const char * const mt6878_parents_mmup_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d5_d2",
	"mmpll_d4_d2",
	"mainpll_d4",
	"univpll_d4",
	"mmpll_d4",
	"mainpll_d3",
};

static const char * const mt6878_parents_camtg_sel[] = {
	"tck_26m_mx9_ck",
	"uvpll192m_d8",
	"univpll_d6_d8",
	"uvpll192m_d4",
	"osc_d16",
	"osc_d20",
	"osc_d10",
	"univpll_d6_d16",
	"ufspll_d16",
	"f26m_d2",
	"uvpll192m_d10",
	"uvpll192m_d16",
	"uvpll192m_d32",
};

static const char * const mt6878_parents_uart_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d8",
};

static const char * const mt6878_parents_spi0_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d2",
	"uvpll192m_ck",
	"mainpll_d6_d2",
	"univpll_d4_d4",
	"mainpll_d4_d4",
	"univpll_d5_d4",
	"univpll_d6_d4",
};

static const char * const mt6878_parents_msdc_0p_sel[] = {
	"tck_26m_mx9_ck",
	"msdcpll_ck",
	"univpll_d4_d2",
};

static const char * const mt6878_parents_msdc5hclk_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d2",
	"mainpll_d6_d2",
};

static const char * const mt6878_parents_msdc50_0_sel[] = {
	"tck_26m_mx9_ck",
	"msdcpll_ck",
	"msdcpll_d2",
	"mainpll_d6_d2",
	"mainpll_d6",
	"univpll_d4_d4",
};

static const char * const mt6878_parents_aes_msdcfde_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d2",
	"mainpll_d6",
	"mainpll_d4_d4",
	"msdcpll_ck",
};

static const char * const mt6878_parents_msdc30_1_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d2",
	"mainpll_d6_d2",
	"mainpll_d7_d2",
	"msdcpll_d2",
};

static const char * const mt6878_parents_msdc30_1_h_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d4",
	"mainpll_d6_d4",
};

static const char * const mt6878_parents_aud_intbus_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d4",
	"mainpll_d7_d4",
};

static const char * const mt6878_parents_atb_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d2",
	"mainpll_d5_d2",
};

static const char * const mt6878_parents_usb_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d5_d4",
	"univpll_d6_d4",
};

static const char * const mt6878_parents_i2c_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d8",
	"univpll_d5_d4",
	"mainpll_d4_d4",
};

static const char * const mt6878_parents_seninf_sel[] = {
	"tck_26m_mx9_ck",
	"osc_d2",
	"osc_ck",
	"univpll_d4_d2",
	"mmpll_d4_d2",
	"mmpll_d7",
	"univpll_d6",
	"univpll_d5",
};

static const char * const mt6878_parents_aud_engen1_sel[] = {
	"tck_26m_mx9_ck",
	"apll1_d2",
	"apll1_d4",
	"apll1_d8",
};

static const char * const mt6878_parents_aud_engen2_sel[] = {
	"tck_26m_mx9_ck",
	"apll2_d2",
	"apll2_d4",
	"apll2_d8",
};

static const char * const mt6878_parents_aes_ufsfde_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4",
	"mainpll_d4_d2",
	"mainpll_d6",
	"mainpll_d4_d4",
	"univpll_d4_d2",
	"univpll_d6",
};

static const char * const mt6878_parents_ufs_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d8",
	"mainpll_d4_d4",
	"mainpll_d5_d2",
	"mainpll_d6_d2",
	"univpll_d6_d2",
	"msdcpll_d2",
};

static const char * const mt6878_parents_ufs_mbist_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4_d2",
	"univpll_d4_d2",
	"ufspll_d2",
};

static const char * const mt6878_parents_aud_1_sel[] = {
	"tck_26m_mx9_ck",
	"apll1_ck",
};

static const char * const mt6878_parents_aud_2_sel[] = {
	"tck_26m_mx9_ck",
	"apll2_ck",
};

static const char * const mt6878_parents_dpmaif_main_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6",
	"mainpll_d5",
	"mainpll_d6",
	"mainpll_d4_d2",
	"univpll_d4_d2",
};

static const char * const mt6878_parents_venc_sel[] = {
	"tck_26m_mx9_ck",
	"mmpll_d4_d2",
	"mainpll_d6",
	"univpll_d4_d2",
	"mainpll_d4_d2",
	"univpll_d6",
	"mmpll_d6",
	"mainpll_d5_d2",
	"mainpll_d6_d2",
	"mmpll_d9",
	"mmpll_d4",
	"mainpll_d4",
	"univpll_d4",
	"univpll_d5",
	"univpll_d5_d2",
	"mainpll_d5",
};

static const char * const mt6878_parents_vdec_sel[] = {
	"tck_26m_mx9_ck",
	"uvpll192m_d2",
	"univpll_d5_d4",
	"mainpll_d5",
	"mainpll_d5_d2",
	"mmpll_d6_d2",
	"univpll_d5_d2",
	"mainpll_d4_d2",
	"univpll_d4_d2",
	"univpll_d7",
	"mmpll_d7",
	"mmpll_d6",
	"univpll_d6",
	"mainpll_d4",
	"mmpll_d4_d2",
	"mmpll_d5_d2",
};

static const char * const mt6878_parents_pwm_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d4_d8",
};

static const char * const mt6878_parents_audio_h_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d7_d2",
	"apll1_ck",
	"apll2_ck",
};

static const char * const mt6878_parents_mcupm_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d2",
	"mainpll_d5_d2",
	"mainpll_d6_d2",
};

static const char * const mt6878_parents_mem_sub_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d4_d4",
	"mainpll_d6_d2",
	"mainpll_d5_d2",
	"mainpll_d4_d2",
	"mainpll_d6",
	"mmpll_d7",
	"mainpll_d5",
	"univpll_d5",
	"mainpll_d4",
	"univpll_d4",
};

static const char * const mt6878_parents_mem_subp_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d4_d4",
	"mainpll_d5_d2",
	"mainpll_d4_d2",
	"mainpll_d6",
	"mainpll_d5",
	"univpll_d5",
	"mainpll_d4",
};

static const char * const mt6878_parents_emi_n_sel[] = {
	"tck_26m_mx9_ck",
	"osc_ck",
	"univpll_d5",
	"mainpll_d3",
};

static const char * const mt6878_parents_dsi_occ_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d2",
	"univpll_d5_d2",
	"univpll_d4_d2",
};

static const char * const mt6878_parents_ap2conn_host_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d7_d4",
};

static const char * const mt6878_parents_img1_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d4",
	"mmpll_d5",
	"mmpll_d6",
	"univpll_d6",
	"mmpll_d7",
	"mmpll_d4_d2",
	"univpll_d4_d2",
	"mainpll_d4_d2",
	"mmpll_d6_d2",
	"mmpll_d5_d2",
};

static const char * const mt6878_parents_ipe_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d4",
	"mmpll_d5",
	"mmpll_d6",
	"univpll_d6",
	"mainpll_d6",
	"mmpll_d4_d2",
	"univpll_d4_d2",
	"mainpll_d4_d2",
	"mmpll_d6_d2",
	"mmpll_d5_d2",
};

static const char * const mt6878_parents_cam_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4",
	"mmpll_d4",
	"univpll_d4",
	"univpll_d5",
	"mmpll_d7",
	"mmpll_d6",
	"univpll_d6",
	"univpll_d4_d2",
	"mmpll_d9",
	"mmpll_d5_d2",
	"osc_d2",
};

static const char * const mt6878_parents_ccusys_sel[] = {
	"tck_26m_mx9_ck",
	"osc_d2",
	"univpll_d7_d2",
	"mmpll_d5_d2",
	"univpll_d4_d2",
	"univpll_d6",
	"mmpll_d6",
	"mainpll_d4",
	"univpll_d4",
	"mmpll_d4",
	"mainpll_d3",
	"univpll_d3",
};

static const char * const mt6878_parents_camtm_sel[] = {
	"tck_26m_mx9_ck",
	"osc_d2",
	"univpll_d6_d2",
	"univpll_d6_d4",
};

static const char * const mt6878_parents_ccu_ahb_sel[] = {
	"tck_26m_mx9_ck",
	"osc_d2",
	"mmpll_d5_d2",
};

static const char * const mt6878_parents_ccutm_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6_d4",
	"osc_d2",
	"univpll_d7_d2",
	"univpll_d6_d2",
};

static const char * const mt6878_parents_dsp_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d7_d2",
	"univpll_d6_d2",
	"univpll_d5_d2",
	"mainpll_d4_d2",
	"mainpll_d7",
	"mainpll_d6",
	"univpll_d5",
};

static const char * const mt6878_parents_md_emi_sel[] = {
	"tck_26m_mx9_ck",
	"mainpll_d4",
};

static const char * const mt6878_parents_mfg_ref_sel[] = {
	"tck_26m_mx9_ck",
	"univpll_d6",
	"mainpll_d5_d2",
};

static const char * const mt6878_parents_mfg_int0_sel[] = {
	"mfg_ref_ck",
	"mfgpll_ck",
};

static const char * const mt6878_parents_mfg1_int1_sel[] = {
	"mfgsc_ref_ck",
	"mfgscpll_ck",
};

static const char * const mt6878_parents_apll_si0_m_sel[] = {
	"aud_1_sel",
	"aud_2_sel",
};

static const struct mtk_fixed_factor mt6878_top_factors[] = {
	FACTOR(CLK_TOP_ARMPLL_BL_CK_VRPOC, "armpll_bl_vrpoc", "armpll-bl", 1, 1),
	FACTOR(CLK_TOP_ARMPLL_LL_CK_VRPOC, "armpll_ll_vrpoc", "armpll-ll", 1, 1),
	FACTOR(CLK_TOP_CCIPLL, "ccipll_ck", "ccipll", 1, 1),
	FACTOR(CLK_TOP_MFGPLL, "mfgpll_ck", "mfg-ao-mfgpll", 1, 1),
	FACTOR(CLK_TOP_MFGSCPLL, "mfgscpll_ck", "mfgsc-ao-mfgscpll", 1, 1),
	FACTOR(CLK_TOP_MAINPLL, "mainpll_ck", "mainpll", 1, 1),
	FACTOR(CLK_TOP_MAINPLL_D3, "mainpll_d3", "mainpll", 1, 3),
	FACTOR(CLK_TOP_MAINPLL_D4, "mainpll_d4", "mainpll", 1, 4),
	FACTOR(CLK_TOP_MAINPLL_D4_D2, "mainpll_d4_d2", "mainpll", 1, 8),
	FACTOR(CLK_TOP_MAINPLL_D4_D4, "mainpll_d4_d4", "mainpll", 1, 16),
	FACTOR(CLK_TOP_MAINPLL_D4_D8, "mainpll_d4_d8", "mainpll", 43, 1375),
	FACTOR(CLK_TOP_MAINPLL_D4_D16, "mainpll_d4_d16", "mainpll", 64, 4099),
	FACTOR(CLK_TOP_MAINPLL_D5, "mainpll_d5", "mainpll", 1, 5),
	FACTOR(CLK_TOP_MAINPLL_D5_D2, "mainpll_d5_d2", "mainpll", 1, 10),
	FACTOR(CLK_TOP_MAINPLL_D5_D4, "mainpll_d5_d4", "mainpll", 1, 20),
	FACTOR(CLK_TOP_MAINPLL_D5_D8, "mainpll_d5_d8", "mainpll", 1, 40),
	FACTOR(CLK_TOP_MAINPLL_D6, "mainpll_d6", "mainpll", 1, 6),
	FACTOR(CLK_TOP_MAINPLL_D6_D2, "mainpll_d6_d2", "mainpll", 1, 12),
	FACTOR(CLK_TOP_MAINPLL_D6_D4, "mainpll_d6_d4", "mainpll", 1, 24),
	FACTOR(CLK_TOP_MAINPLL_D6_D8, "mainpll_d6_d8", "mainpll", 1, 48),
	FACTOR(CLK_TOP_MAINPLL_D7, "mainpll_d7", "mainpll", 1, 7),
	FACTOR(CLK_TOP_MAINPLL_D7_D2, "mainpll_d7_d2", "mainpll", 1, 14),
	FACTOR(CLK_TOP_MAINPLL_D7_D4, "mainpll_d7_d4", "mainpll", 1, 28),
	FACTOR(CLK_TOP_MAINPLL_D7_D8, "mainpll_d7_d8", "mainpll", 1, 56),
	FACTOR(CLK_TOP_MAINPLL_D9, "mainpll_d9", "mainpll", 1, 9),
	FACTOR(CLK_TOP_UNIVPLL, "univpll_ck", "univpll", 1, 1),
	FACTOR(CLK_TOP_UNIVPLL_D2, "univpll_d2", "univpll", 1, 2),
	FACTOR(CLK_TOP_UNIVPLL_D3, "univpll_d3", "univpll", 1, 3),
	FACTOR(CLK_TOP_UNIVPLL_D4, "univpll_d4", "univpll", 1, 4),
	FACTOR(CLK_TOP_UNIVPLL_D4_D2, "univpll_d4_d2", "univpll", 1, 8),
	FACTOR(CLK_TOP_UNIVPLL_D4_D4, "univpll_d4_d4", "univpll", 1, 16),
	FACTOR(CLK_TOP_UNIVPLL_D4_D8, "univpll_d4_d8", "univpll", 1, 32),
	FACTOR(CLK_TOP_UNIVPLL_D5, "univpll_d5", "univpll", 1, 5),
	FACTOR(CLK_TOP_UNIVPLL_D5_D2, "univpll_d5_d2", "univpll", 1, 10),
	FACTOR(CLK_TOP_UNIVPLL_D5_D4, "univpll_d5_d4", "univpll", 1, 20),
	FACTOR(CLK_TOP_UNIVPLL_D5_D8, "univpll_d5_d8", "univpll", 1, 40),
	FACTOR(CLK_TOP_UNIVPLL_D5_D16, "univpll_d5_d16", "univpll", 1, 80),
	FACTOR(CLK_TOP_UNIVPLL_D6, "univpll_d6", "univpll", 1, 6),
	FACTOR(CLK_TOP_UNIVPLL_D6_D2, "univpll_d6_d2", "univpll", 1, 12),
	FACTOR(CLK_TOP_UNIVPLL_D6_D4, "univpll_d6_d4", "univpll", 1, 24),
	FACTOR(CLK_TOP_UNIVPLL_D6_D8, "univpll_d6_d8", "univpll", 1, 48),
	FACTOR(CLK_TOP_UNIVPLL_D6_D16, "univpll_d6_d16", "univpll", 1, 96),
	FACTOR(CLK_TOP_UNIVPLL_D7, "univpll_d7", "univpll", 1, 7),
	FACTOR(CLK_TOP_UNIVPLL_D7_D2, "univpll_d7_d2", "univpll", 1, 14),
	FACTOR(CLK_TOP_UNIVPLL_192M, "uvpll192m_ck", "univpll", 1, 13),
	FACTOR(CLK_TOP_UVPLL192M_D2, "uvpll192m_d2", "univpll", 1, 26),
	FACTOR(CLK_TOP_UVPLL192M_D4, "uvpll192m_d4", "univpll", 1, 52),
	FACTOR(CLK_TOP_UVPLL192M_D8, "uvpll192m_d8", "univpll", 1, 104),
	FACTOR(CLK_TOP_UVPLL192M_D10, "uvpll192m_d10", "univpll", 1, 130),
	FACTOR(CLK_TOP_UVPLL192M_D16, "uvpll192m_d16", "univpll", 1, 208),
	FACTOR(CLK_TOP_UVPLL192M_D32, "uvpll192m_d32", "univpll", 1, 416),
	FACTOR(CLK_TOP_USB20_192M, "usb20_192m_ck", "univpll", 1, 13),
	FACTOR(CLK_TOP_USB20_PLL_D2, "usb20_pll_d2", "univpll", 1, 26),
	FACTOR(CLK_TOP_USB20_PLL_D4, "usb20_pll_d4", "univpll", 1, 52),
	FACTOR(CLK_TOP_APLL1, "apll1_ck", "apll1", 1, 1),
	FACTOR(CLK_TOP_APLL1_D2, "apll1_d2", "apll1", 1, 2),
	FACTOR(CLK_TOP_APLL1_D4, "apll1_d4", "apll1", 1, 4),
	FACTOR(CLK_TOP_APLL1_D8, "apll1_d8", "apll1", 1, 8),
	FACTOR(CLK_TOP_APLL2, "apll2_ck", "apll2", 1, 1),
	FACTOR(CLK_TOP_APLL2_D2, "apll2_d2", "apll2", 1, 2),
	FACTOR(CLK_TOP_APLL2_D4, "apll2_d4", "apll2", 1, 4),
	FACTOR(CLK_TOP_APLL2_D8, "apll2_d8", "apll2", 1, 8),
	FACTOR(CLK_TOP_CLK26M_BYP, "clk26m_byp", "apll2", 57, 431),
	FACTOR(CLK_TOP_MMPLL, "mmpll_ck", "mmpll", 1, 1),
	FACTOR(CLK_TOP_MMPLL_D3, "mmpll_d3", "mmpll", 1, 3),
	FACTOR(CLK_TOP_MMPLL_D4, "mmpll_d4", "mmpll", 1, 4),
	FACTOR(CLK_TOP_MMPLL_D4_D2, "mmpll_d4_d2", "mmpll", 1, 8),
	FACTOR(CLK_TOP_MMPLL_D4_D4, "mmpll_d4_d4", "mmpll", 1, 16),
	FACTOR(CLK_TOP_MMPLL_D5, "mmpll_d5", "mmpll", 1, 5),
	FACTOR(CLK_TOP_MMPLL_D5_D2, "mmpll_d5_d2", "mmpll", 1, 10),
	FACTOR(CLK_TOP_MMPLL_D5_D4, "mmpll_d5_d4", "mmpll", 1, 20),
	FACTOR(CLK_TOP_MMPLL_D6, "mmpll_d6", "mmpll", 1, 6),
	FACTOR(CLK_TOP_MMPLL_D6_D2, "mmpll_d6_d2", "mmpll", 1, 12),
	FACTOR(CLK_TOP_MMPLL_D7, "mmpll_d7", "mmpll", 1, 7),
	FACTOR(CLK_TOP_MMPLL_D9, "mmpll_d9", "mmpll", 1, 9),
	FACTOR(CLK_TOP_UFSPLL, "ufspll_ck", "ufspll", 1, 1),
	FACTOR(CLK_TOP_UFSPLL_D2, "ufspll_d2", "ufspll", 1, 2),
	FACTOR(CLK_TOP_UFSPLL_D4, "ufspll_d4", "ufspll", 1, 4),
	FACTOR(CLK_TOP_UFSPLL_D8, "ufspll_d8", "ufspll", 1, 8),
	FACTOR(CLK_TOP_UFSPLL_D16, "ufspll_d16", "ufspll", 92, 1473),
	FACTOR(CLK_TOP_MSDCPLL, "msdcpll_ck", "msdcpll", 1, 1),
	FACTOR(CLK_TOP_MSDCPLL_D2, "msdcpll_d2", "msdcpll", 1, 2),
	FACTOR(CLK_TOP_MSDCPLL_D4, "msdcpll_d4", "msdcpll", 1, 4),
	FACTOR(CLK_TOP_MSDCPLL_D8, "msdcpll_d8", "msdcpll", 1, 8),
	FACTOR(CLK_TOP_MSDCPLL_D16, "msdcpll_d16", "msdcpll", 1, 16),
	FACTOR(CLK_TOP_CLKRTC, "clkrtc", "clk32k", 1, 1),
	FACTOR(CLK_TOP_TCK_26M_MX8, "tck_26m_mx8_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_TCK_26M_MX9, "tck_26m_mx9_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_TCK_26M_MX10, "tck_26m_mx10_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_TCK_26M_MX11, "tck_26m_mx11_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_TCK_26M_MX12, "tck_26m_mx12_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_CSW_FAXI, "csw_faxi_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_F26M_CK_D52, "f26m_d52", "clk26m", 1, 1),
	FACTOR(CLK_TOP_F26M_CK_D2, "f26m_d2", "clk26m", 1, 1),
	FACTOR(CLK_TOP_OSC, "osc_ck", "ulposc", 1, 1),
	FACTOR(CLK_TOP_OSC_D2, "osc_d2", "ulposc", 1, 2),
	FACTOR(CLK_TOP_OSC_D3, "osc_d3", "ulposc", 1, 3),
	FACTOR(CLK_TOP_OSC_D4, "osc_d4", "ulposc", 1, 4),
	FACTOR(CLK_TOP_OSC_D7, "osc_d7", "ulposc", 1, 7),
	FACTOR(CLK_TOP_OSC_D8, "osc_d8", "ulposc", 1, 8),
	FACTOR(CLK_TOP_OSC_D16, "osc_d16", "ulposc", 61, 973),
	FACTOR(CLK_TOP_OSC_D10, "osc_d10", "ulposc", 1, 10),
	FACTOR(CLK_TOP_OSC_D20, "osc_d20", "ulposc", 1, 20),
	FACTOR(CLK_TOP_OSC_CK_2, "osc_2", "ulposc", 1, 1),
	FACTOR(CLK_TOP_OSC2_D2, "osc2_d2", "ulposc", 1, 2),
	FACTOR(CLK_TOP_OSC2_D3, "osc2_d3", "ulposc", 1, 3),
	FACTOR(CLK_TOP_OSC2_D5, "osc2_d5", "ulposc", 8, 13),
	FACTOR(CLK_TOP_F26M, "f26m_ck", "clk26m", 1, 1),
	FACTOR(CLK_TOP_RTC, "rtc_ck", "clk32k", 1, 1),
	FACTOR(CLK_TOP_AXI, "axi_ck", "axi_sel", 1, 1),
	FACTOR(CLK_TOP_AXI_P, "axip_ck", "axip_sel", 1, 1),
	FACTOR(CLK_TOP_AXI_UFS, "axi_ufs_ck", "axi_ufs_sel", 1, 1),
	FACTOR(CLK_TOP_BUS, "b", "bus_aximem_sel", 1, 1),
	FACTOR(CLK_TOP_DISP0, "disp0_ck", "disp0_sel", 1, 1),
	FACTOR(CLK_TOP_MMINFRA, "mminfra_ck", "mminfra_sel", 1, 1),
	FACTOR(CLK_TOP_MMUP, "mmup_ck", "mmup_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG, "camtg_ck", "camtg_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG2, "camtg2_ck", "camtg2_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG3, "camtg3_ck", "camtg3_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG4, "camtg4_ck", "camtg4_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG5, "camtg5_ck", "camtg5_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTG6, "camtg6_ck", "camtg6_sel", 1, 1),
	FACTOR(CLK_TOP_UART, "uart_ck", "uart_sel", 1, 1),
	FACTOR(CLK_TOP_SPI0, "spi0_ck", "spi0_sel", 1, 1),
	FACTOR(CLK_TOP_SPI1, "spi1_ck", "spi1_sel", 1, 1),
	FACTOR(CLK_TOP_SPI2, "spi2_ck", "spi2_sel", 1, 1),
	FACTOR(CLK_TOP_SPI3, "spi3_ck", "spi3_sel", 1, 1),
	FACTOR(CLK_TOP_SPI4, "spi4_ck", "spi4_sel", 1, 1),
	FACTOR(CLK_TOP_SPI5, "spi5_ck", "spi5_sel", 1, 1),
	FACTOR(CLK_TOP_SPI6, "spi6_ck", "spi6_sel", 1, 1),
	FACTOR(CLK_TOP_SPI7, "spi7_ck", "spi7_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC_0P, "msdc_0p_ck", "msdc_0p_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC50_0_HCLK, "msdc5hclk_ck", "msdc5hclk_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC50_0, "msdc50_0_ck", "msdc50_0_sel", 1, 1),
	FACTOR(CLK_TOP_AES_MSDCFDE, "aes_msdcfde_ck", "aes_msdcfde_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC_1P, "msdc_1p_ck", "msdc_1p_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC30_1, "msdc30_1_ck", "msdc30_1_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC30_1_HCLK, "msdc30_1_h_ck", "msdc30_1_h_sel", 1, 1),
	FACTOR(CLK_TOP_AUD_INTBUS, "aud_intbus_ck", "aud_intbus_sel", 1, 1),
	FACTOR(CLK_TOP_ATB, "atb_ck", "atb_sel", 1, 1),
	FACTOR(CLK_TOP_DISP_PWM, "disp_pwm_ck", "disp_pwm_sel", 1, 1),
	FACTOR(CLK_TOP_USB_TOP, "usb_ck", "usb_sel", 1, 1),
	FACTOR(CLK_TOP_USB_XHCI, "usb_xhci_ck", "usb_xhci_sel", 1, 1),
	FACTOR(CLK_TOP_I2C, "i2c_ck", "i2c_sel", 1, 1),
	FACTOR(CLK_TOP_SENINF, "seninf_ck", "seninf_sel", 1, 1),
	FACTOR(CLK_TOP_SENINF1, "seninf1_ck", "seninf1_sel", 1, 1),
	FACTOR(CLK_TOP_SENINF2, "seninf2_ck", "seninf2_sel", 1, 1),
	FACTOR(CLK_TOP_SENINF3, "seninf3_ck", "seninf3_sel", 1, 1),
	FACTOR(CLK_TOP_AUD_ENGEN1, "aud_engen1_ck", "aud_engen1_sel", 1, 1),
	FACTOR(CLK_TOP_AUD_ENGEN2, "aud_engen2_ck", "aud_engen2_sel", 1, 1),
	FACTOR(CLK_TOP_AES_UFSFDE, "aes_ufsfde_ck", "aes_ufsfde_sel", 1, 1),
	FACTOR(CLK_TOP_UFS, "ufs_ck", "ufs_sel", 1, 1),
	FACTOR(CLK_TOP_UFS_MBIST, "ufs_mbist_ck", "ufs_mbist_sel", 1, 1),
	FACTOR(CLK_TOP_AUD_1, "aud_1_ck", "aud_1_sel", 1, 1),
	FACTOR(CLK_TOP_AUD_2, "aud_2_ck", "aud_2_sel", 1, 1),
	FACTOR(CLK_TOP_DPMAIF_MAIN, "dpmaif_main_ck", "dpmaif_main_sel", 1, 1),
	FACTOR(CLK_TOP_VENC, "venc_ck", "venc_sel", 1, 1),
	FACTOR(CLK_TOP_VDEC, "vdec_ck", "vdec_sel", 1, 1),
	FACTOR(CLK_TOP_PWM, "pwm_ck", "pwm_sel", 1, 1),
	FACTOR(CLK_TOP_AUDIO_H, "audio_h_ck", "audio_h_sel", 1, 1),
	FACTOR(CLK_TOP_MCUPM, "mcupm_ck", "mcupm_sel", 1, 1),
	FACTOR(CLK_TOP_MEM_SUB, "mem_sub_ck", "mem_sub_sel", 1, 1),
	FACTOR(CLK_TOP_MEM_SUB_P, "mem_subp_ck", "mem_subp_sel", 1, 1),
	FACTOR(CLK_TOP_MEM_SUB_UFS, "mem_sub_ufs_ck", "mem_sub_ufs_sel", 1, 1),
	FACTOR(CLK_TOP_EMI_N, "emi_n_ck", "emi_n_sel", 1, 1),
	FACTOR(CLK_TOP_DSI_OCC, "dsi_occ_ck", "dsi_occ_sel", 1, 1),
	FACTOR(CLK_TOP_AP2CONN_HOST, "ap2conn_host_ck", "ap2conn_host_sel", 1, 1),
	FACTOR(CLK_TOP_IMG1, "img1_ck", "img1_sel", 1, 1),
	FACTOR(CLK_TOP_IPE, "ipe_ck", "ipe_sel", 1, 1),
	FACTOR(CLK_TOP_CAM, "cam_ck", "cam_sel", 1, 1),
	FACTOR(CLK_TOP_CCUSYS, "ccusys_ck", "ccusys_sel", 1, 1),
	FACTOR(CLK_TOP_CAMTM, "camtm_ck", "camtm_sel", 1, 1),
	FACTOR(CLK_TOP_CCU_AHB, "ccu_ahb_ck", "ccu_ahb_sel", 1, 1),
	FACTOR(CLK_TOP_CCUTM, "ccutm_ck", "ccutm_sel", 1, 1),
	FACTOR(CLK_TOP_MSDC_1P_RX, "msdc_1p_rx_ck", "msdc_1p_rx_sel", 1, 1),
	FACTOR(CLK_TOP_DSP, "dsp_ck", "dsp_sel", 1, 1),
	FACTOR(CLK_TOP_EMI_INF_546, "emi_inf_546_ck", "md_emi_sel", 1, 1),
	FACTOR(CLK_TOP_SR_PKA, "sr_pka_ck", "sr_pka_sel", 1, 1),
	FACTOR(CLK_TOP_SR_DMA, "sr_dma_ck", "sr_dma_sel", 1, 1),
	FACTOR(CLK_TOP_SR_KDF, "sr_kdf_ck", "sr_kdf_sel", 1, 1),
	FACTOR(CLK_TOP_SR_RNG, "sr_rng_ck", "sr_rng_sel", 1, 1),
	FACTOR(CLK_TOP_DXCC, "dxcc_ck", "dxcc_sel", 1, 1),
	FACTOR(CLK_TOP_MFG_REF, "mfg_ref_ck", "mfg_ref_sel", 1, 1),
	FACTOR(CLK_TOP_MFG_INT0, "mfg_int0_ck", "mfg_int0_sel", 1, 1),
	FACTOR(CLK_TOP_MFG1_INT1, "mfg1_int1_ck", "mfg1_int1_sel", 1, 1),
	FACTOR(CLK_TOP_MFGSC_REF, "mfgsc_ref_ck", "mfgsc_ref_sel", 1, 1),
	FACTOR(CLK_TOP_ULPOSC, "ulposc_ck", "osc_ck", 1, 1),
	FACTOR(CLK_TOP_ULPOSC_CORE, "ulposc_core_ck", "osc_2", 1, 1),
};

static const struct mtk_mux mt6878_top_muxes[] = {
	MUX_CLR_SET_UPD(CLK_TOP_AXI_SEL, "axi_sel", mt6878_parents_axi_sel, 0x10, 0x14, 0x18, 0,
			3, 0x4, 0),
	MUX_CLR_SET_UPD(CLK_TOP_AXIP_SEL, "axip_sel", mt6878_parents_axip_sel, 0x10, 0x14, 0x18,
			8, 2, 0x4, 1),
	MUX_CLR_SET_UPD(CLK_TOP_AXI_UFS_SEL, "axi_ufs_sel", mt6878_parents_axi_ufs_sel, 0x10,
			0x14, 0x18, 16, 2, 0x4, 2),
	MUX_CLR_SET_UPD(CLK_TOP_BUS_AXIMEM_SEL, "bus_aximem_sel", mt6878_parents_bus_aximem_sel,
			0x10, 0x14, 0x18, 24, 3, 0x4, 3),
	MUX_GATE_HWV_PREPARE_CLR_SET_UPD(CLK_TOP_DISP0_SEL, "disp0_sel",
					 mt6878_parents_disp0_sel, 0x20, 0x24, 0x28, 0x1c08,
					 0x10, 0x14, 0, 3, 7, 0x4, 4),
	MUX_GATE_HWV_PREPARE_CLR_SET_UPD(CLK_TOP_MMINFRA_SEL, "mminfra_sel",
					 mt6878_parents_mminfra_sel, 0x20, 0x24, 0x28, 0x1c08,
					 0x10, 0x14, 8, 4, 15, 0x4, 5),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MMUP_SEL, "mmup_sel", mt6878_parents_mmup_sel, 0x20, 0x24,
			     0x28, 16, 3, 23, 0x4, 6),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG_SEL, "camtg_sel", mt6878_parents_camtg_sel, 0x20,
			     0x24, 0x28, 24, 4, 31, 0x4, 7),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG2_SEL, "camtg2_sel", mt6878_parents_camtg_sel, 0x30,
			     0x34, 0x38, 0, 4, 7, 0x4, 8),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG3_SEL, "camtg3_sel", mt6878_parents_camtg_sel, 0x30,
			     0x34, 0x38, 8, 4, 15, 0x4, 9),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG4_SEL, "camtg4_sel", mt6878_parents_camtg_sel, 0x30,
			     0x34, 0x38, 16, 4, 23, 0x4, 10),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG5_SEL, "camtg5_sel", mt6878_parents_camtg_sel, 0x30,
			     0x34, 0x38, 24, 4, 31, 0x4, 11),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTG6_SEL, "camtg6_sel", mt6878_parents_camtg_sel, 0x40,
			     0x44, 0x48, 0, 4, 7, 0x4, 12),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_UART_SEL, "uart_sel", mt6878_parents_uart_sel, 0x40, 0x44,
			     0x48, 8, 1, 15, 0x4, 13),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI0_SEL, "spi0_sel", mt6878_parents_spi0_sel, 0x40, 0x44,
			     0x48, 16, 3, 23, 0x4, 14),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI1_SEL, "spi1_sel", mt6878_parents_spi0_sel, 0x40, 0x44,
			     0x48, 24, 3, 31, 0x4, 15),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI2_SEL, "spi2_sel", mt6878_parents_spi0_sel, 0x50, 0x54,
			     0x58, 0, 3, 7, 0x4, 16),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI3_SEL, "spi3_sel", mt6878_parents_spi0_sel, 0x50, 0x54,
			     0x58, 8, 3, 15, 0x4, 17),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI4_SEL, "spi4_sel", mt6878_parents_spi0_sel, 0x50, 0x54,
			     0x58, 16, 3, 23, 0x4, 18),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI5_SEL, "spi5_sel", mt6878_parents_spi0_sel, 0x50, 0x54,
			     0x58, 24, 3, 31, 0x4, 19),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI6_SEL, "spi6_sel", mt6878_parents_spi0_sel, 0x60, 0x64,
			     0x68, 0, 3, 7, 0x4, 20),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SPI7_SEL, "spi7_sel", mt6878_parents_spi0_sel, 0x60, 0x64,
			     0x68, 8, 3, 15, 0x4, 21),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC_0P_SEL, "msdc_0p_sel", mt6878_parents_msdc_0p_sel,
			     0x60, 0x64, 0x68, 16, 2, 23, 0x4, 22),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC50_0_HCLK_SEL, "msdc5hclk_sel",
			     mt6878_parents_msdc5hclk_sel, 0x60, 0x64, 0x68, 24, 2, 31, 0x4,
			     23),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC50_0_SEL, "msdc50_0_sel", mt6878_parents_msdc50_0_sel,
			     0x70, 0x74, 0x78, 0, 3, 7, 0x4, 24),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AES_MSDCFDE_SEL, "aes_msdcfde_sel",
			     mt6878_parents_aes_msdcfde_sel, 0x70, 0x74, 0x78, 8, 3, 15, 0x4,
			     25),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC_1P_SEL, "msdc_1p_sel", mt6878_parents_msdc_0p_sel,
			     0x70, 0x74, 0x78, 16, 2, 23, 0x4, 26),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC30_1_SEL, "msdc30_1_sel", mt6878_parents_msdc30_1_sel,
			     0x70, 0x74, 0x78, 24, 3, 31, 0x4, 27),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC30_1_HCLK_SEL, "msdc30_1_h_sel",
			     mt6878_parents_msdc30_1_h_sel, 0x80, 0x84, 0x88, 0, 2, 7, 0x4, 28),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_INTBUS_SEL, "aud_intbus_sel",
			     mt6878_parents_aud_intbus_sel, 0x80, 0x84, 0x88, 8, 2, 15, 0x4,
			     29),
	MUX_CLR_SET_UPD(CLK_TOP_ATB_SEL, "atb_sel", mt6878_parents_atb_sel, 0x80, 0x84, 0x88,
			16, 2, 0x4, 30),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_USB_TOP_SEL, "usb_sel", mt6878_parents_usb_sel, 0x90, 0x94,
			     0x98, 0, 2, 7, 0x8, 1),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_USB_XHCI_SEL, "usb_xhci_sel", mt6878_parents_usb_sel, 0x90,
			     0x94, 0x98, 8, 2, 15, 0x8, 2),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_I2C_SEL, "i2c_sel", mt6878_parents_i2c_sel, 0x90, 0x94,
			     0x98, 16, 2, 23, 0x8, 3),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF_SEL, "seninf_sel", mt6878_parents_seninf_sel, 0x90,
			     0x94, 0x98, 24, 3, 31, 0x8, 4),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF1_SEL, "seninf1_sel", mt6878_parents_seninf_sel,
			     0xa0, 0xa4, 0xa8, 0, 3, 7, 0x8, 5),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF2_SEL, "seninf2_sel", mt6878_parents_seninf_sel,
			     0xa0, 0xa4, 0xa8, 8, 3, 15, 0x8, 6),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_SENINF3_SEL, "seninf3_sel", mt6878_parents_seninf_sel,
			     0xa0, 0xa4, 0xa8, 16, 3, 23, 0x8, 7),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_ENGEN1_SEL, "aud_engen1_sel",
			     mt6878_parents_aud_engen1_sel, 0xa0, 0xa4, 0xa8, 24, 2, 31, 0x8,
			     8),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_ENGEN2_SEL, "aud_engen2_sel",
			     mt6878_parents_aud_engen2_sel, 0xb0, 0xb4, 0xb8, 0, 2, 7, 0x8, 9),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AES_UFSFDE_SEL, "aes_ufsfde_sel",
			     mt6878_parents_aes_ufsfde_sel, 0xb0, 0xb4, 0xb8, 8, 3, 15, 0x8,
			     10),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_UFS_SEL, "ufs_sel", mt6878_parents_ufs_sel, 0xb0, 0xb4,
			     0xb8, 16, 3, 23, 0x8, 11),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_UFS_MBIST_SEL, "ufs_mbist_sel",
			     mt6878_parents_ufs_mbist_sel, 0xb0, 0xb4, 0xb8, 24, 2, 31, 0x8,
			     12),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_1_SEL, "aud_1_sel", mt6878_parents_aud_1_sel, 0xc0,
			     0xc4, 0xc8, 0, 1, 7, 0x8, 13),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUD_2_SEL, "aud_2_sel", mt6878_parents_aud_2_sel, 0xc0,
			     0xc4, 0xc8, 8, 1, 15, 0x8, 14),
	MUX_CLR_SET_UPD(CLK_TOP_DPMAIF_MAIN_SEL, "dpmaif_main_sel",
			mt6878_parents_dpmaif_main_sel, 0xc0, 0xc4, 0xc8, 16, 3, 0x8, 15),
	MUX_GATE_HWV_PREPARE_CLR_SET_UPD(CLK_TOP_VENC_SEL, "venc_sel", mt6878_parents_venc_sel,
					 0xc0, 0xc4, 0xc8, 0x1c0c, 0x18, 0x1c, 24, 4, 31, 0x8,
					 16),
	MUX_CLR_SET_UPD(CLK_TOP_VDEC_SEL, "vdec_sel", mt6878_parents_vdec_sel, 0xd0, 0xd4, 0xd8,
			0, 4, 0x8, 17),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_PWM_SEL, "pwm_sel", mt6878_parents_pwm_sel, 0xd0, 0xd4,
			     0xd8, 8, 1, 15, 0x8, 18),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_AUDIO_H_SEL, "audio_h_sel", mt6878_parents_audio_h_sel,
			     0xd0, 0xd4, 0xd8, 16, 2, 23, 0x8, 19),
	MUX_CLR_SET_UPD(CLK_TOP_MCUPM_SEL, "mcupm_sel", mt6878_parents_mcupm_sel, 0xd0, 0xd4,
			0xd8, 24, 2, 0x8, 20),
	MUX_CLR_SET_UPD(CLK_TOP_MEM_SUB_SEL, "mem_sub_sel", mt6878_parents_mem_sub_sel, 0xe0,
			0xe4, 0xe8, 0, 4, 0x8, 21),
	MUX_CLR_SET_UPD(CLK_TOP_MEM_SUBP_SEL, "mem_subp_sel", mt6878_parents_mem_subp_sel, 0xe0,
			0xe4, 0xe8, 8, 3, 0x8, 22),
	MUX_CLR_SET_UPD(CLK_TOP_MEM_SUB_UFS_SEL, "mem_sub_ufs_sel", mt6878_parents_mem_subp_sel,
			0xe0, 0xe4, 0xe8, 16, 3, 0x8, 23),
	MUX_CLR_SET_UPD(CLK_TOP_EMI_N_SEL, "emi_n_sel", mt6878_parents_emi_n_sel, 0xe0, 0xe4,
			0xe8, 24, 2, 0x8, 24),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_DSI_OCC_SEL, "dsi_occ_sel", mt6878_parents_dsi_occ_sel,
			     0xf0, 0xf4, 0xf8, 0, 2, 7, 0x8, 25),
	MUX_CLR_SET_UPD(CLK_TOP_AP2CONN_HOST_SEL, "ap2conn_host_sel",
			mt6878_parents_ap2conn_host_sel, 0xf0, 0xf4, 0xf8, 8, 1, 0x8, 26),
	MUX_CLR_SET_UPD(CLK_TOP_IMG1_SEL, "img1_sel", mt6878_parents_img1_sel, 0xf0, 0xf4, 0xf8,
			16, 4, 0x8, 27),
	MUX_CLR_SET_UPD(CLK_TOP_IPE_SEL, "ipe_sel", mt6878_parents_ipe_sel, 0xf0, 0xf4, 0xf8,
			24, 4, 0x8, 28),
	MUX_CLR_SET_UPD(CLK_TOP_CAM_SEL, "cam_sel", mt6878_parents_cam_sel, 0x100, 0x104, 0x108,
			0, 4, 0x8, 29),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CCUSYS_SEL, "ccusys_sel", mt6878_parents_ccusys_sel, 0x100,
			     0x104, 0x108, 8, 4, 15, 0x8, 30),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CAMTM_SEL, "camtm_sel", mt6878_parents_camtm_sel, 0x100,
			     0x104, 0x108, 16, 2, 23, 0xc, 0),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CCU_AHB_SEL, "ccu_ahb_sel", mt6878_parents_ccu_ahb_sel,
			     0x100, 0x104, 0x108, 24, 2, 31, 0xc, 1),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_CCUTM_SEL, "ccutm_sel", mt6878_parents_ccutm_sel, 0x110,
			     0x114, 0x118, 0, 3, 7, 0xc, 2),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MSDC_1P_RX_SEL, "msdc_1p_rx_sel",
			     mt6878_parents_msdc30_1_sel, 0x110, 0x114, 0x118, 8, 3, 15, 0xc,
			     3),
	MUX_CLR_SET_UPD(CLK_TOP_DSP_SEL, "dsp_sel", mt6878_parents_dsp_sel, 0x110, 0x114, 0x118,
			16, 3, 0xc, 4),
	MUX_CLR_SET_UPD(CLK_TOP_EMI_INF_546_SEL, "md_emi_sel", mt6878_parents_md_emi_sel, 0x110,
			0x114, 0x118, 24, 1, 0xc, 5),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MFG_REF_SEL, "mfg_ref_sel", mt6878_parents_mfg_ref_sel,
			     0x190, 0x194, 0x198, 8, 2, 15, 0xc, 11),
	MUX_GATE_CLR_SET_UPD(CLK_TOP_MFGSC_REF_SEL, "mfgsc_ref_sel", mt6878_parents_mfg_ref_sel,
			     0x190, 0x194, 0x198, 16, 2, 23, 0xc, 12),
	MUX_CLR_SET(CLK_TOP_MFG_INT0_SEL, "mfg_int0_sel", mt6878_parents_mfg_int0_sel, 0x120,
		    0x124, 0x128, 16, 1),
	MUX_CLR_SET(CLK_TOP_MFG1_INT1_SEL, "mfg1_int1_sel", mt6878_parents_mfg1_int1_sel, 0x120,
		    0x124, 0x128, 17, 1),
};

static const struct mtk_composite mt6878_top_audio[] = {
	MUX(CLK_TOP_APLL_SI0_MCK_SEL, "apll_SI0_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    16, 1),
	MUX(CLK_TOP_APLL_SI1_MCK_SEL, "apll_SI1_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    17, 1),
	MUX(CLK_TOP_APLL_SI2_MCK_SEL, "apll_SI2_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    18, 1),
	MUX(CLK_TOP_APLL_SI3_MCK_SEL, "apll_SI3_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    19, 1),
	MUX(CLK_TOP_APLL_SI4_MCK_SEL, "apll_SI4_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    20, 1),
	MUX(CLK_TOP_APLL_SI6_MCK_SEL, "apll_SI6_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    21, 1),
	MUX(CLK_TOP_APLL_SO0_MCK_SEL, "apll_SO0_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    22, 1),
	MUX(CLK_TOP_APLL_SO1_MCK_SEL, "apll_SO1_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    23, 1),
	MUX(CLK_TOP_APLL_SO2_MCK_SEL, "apll_SO2_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    24, 1),
	MUX(CLK_TOP_APLL_SO3_MCK_SEL, "apll_SO3_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    25, 1),
	MUX(CLK_TOP_APLL_SO4_MCK_SEL, "apll_SO4_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    26, 1),
	MUX(CLK_TOP_APLL_SO6_MCK_SEL, "apll_SO6_m_sel", mt6878_parents_apll_si0_m_sel, 0x320,
	    27, 1),
	MUX(CLK_TOP_APLL_FMI2S_MCK_SEL, "apll_fmi2s_m_sel", mt6878_parents_apll_si0_m_sel,
	    0x320, 28, 1),
	MUX(CLK_TOP_APLL_TD_MCK_SEL, "apll_td_m_sel", mt6878_parents_apll_si0_m_sel, 0x320, 29,
	    1),
	DIV_GATE(CLK_TOP_APLL12_CK_DIV_TD_M, "apll12_div_td_m", "apll_td_m_sel", 0x320, 13,
		 0x33c, 8, 8),
};

/* Clock helpers unwind their own partial group on registration failure. */
struct mt6878_top {
	struct clk_hw_onecell_data *clocks;
	unsigned int registered;
};

static void mt6878_top_release(void *data)
{
	struct mt6878_top *top = data;

	if (top->registered >= 3)
		mtk_clk_unregister_composites(mt6878_top_audio,
					      ARRAY_SIZE(mt6878_top_audio), top->clocks);
	if (top->registered >= 2)
		mtk_clk_unregister_muxes(mt6878_top_muxes,
					 ARRAY_SIZE(mt6878_top_muxes), top->clocks);
	if (top->registered >= 1)
		mtk_clk_unregister_factors(mt6878_top_factors,
					   ARRAY_SIZE(mt6878_top_factors), top->clocks);
	top->registered = 0;
}

static int mt6878_top_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6878_top *top;
	void __iomem *base;
	int ret;

	top = devm_kzalloc(dev, sizeof(*top), GFP_KERNEL);
	if (!top)
		return -ENOMEM;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	/* IDs are a binding namespace, not the number of populated records. */
	top->clocks = mtk_devm_alloc_clk_data(dev, CLK_TOP_NR_CLK);
	if (!top->clocks)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, mt6878_top_release, top);
	if (ret)
		return ret;

	ret = mtk_clk_register_factors(mt6878_top_factors,
				       ARRAY_SIZE(mt6878_top_factors), top->clocks);
	if (ret)
		return ret;
	top->registered = 1;

	ret = mtk_clk_register_muxes(dev, mt6878_top_muxes,
				     ARRAY_SIZE(mt6878_top_muxes), dev->of_node,
				     NULL, top->clocks);
	if (ret)
		return ret;
	top->registered = 2;

	ret = mtk_clk_register_composites(dev, mt6878_top_audio,
					  ARRAY_SIZE(mt6878_top_audio), base,
					  NULL, top->clocks);
	if (ret)
		return ret;
	top->registered = 3;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, top->clocks);
}

static const struct of_device_id mt6878_top_match[] = {
	{ .compatible = "mediatek,mt6878-topckgen" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6878_top_match);

static struct platform_driver mt6878_top_driver = {
	.probe = mt6878_top_probe,
	.driver = {
		.name = "clk-mt6878-topck",
		.of_match_table = mt6878_top_match,
	},
};
module_platform_driver(mt6878_top_driver);

MODULE_DESCRIPTION("MediaTek MT6878 top clock provider");
MODULE_LICENSE("GPL");

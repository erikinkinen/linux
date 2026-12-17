/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DT_BINDINGS_CLK_MEDIATEK_MT6877_H
#define _DT_BINDINGS_CLK_MEDIATEK_MT6877_H

/* IDs follow the MT6877 infracfg hardware clock binding. */
#define CLK_IFRAO_PMIC_TMR              0
#define CLK_IFRAO_PMIC_AP               1
#define CLK_IFRAO_SSUSB                 36
#define CLK_IFRAO_UNIPRO_SYSCLK         43
#define CLK_IFRAO_UFS_MP_SAP_BCLK       44
#define CLK_IFRAO_APDMA                 45
#define CLK_IFRAO_UFS                   49
#define CLK_IFRAO_AES_UFSFDE            50
#define CLK_IFRAO_SSUSB_XHCI            51
#define CLK_IFRAO_NR_CLK                63

/* MT6877 MMSYS clock IDs. */
#define CLK_MM_DISP_MUTEX0              0
#define CLK_MM_APB_BUS                  1
#define CLK_MM_DISP_OVL0                2
#define CLK_MM_DISP_RDMA0               3
#define CLK_MM_DISP_OVL0_2L             4
#define CLK_MM_DISP_WDMA0               5
#define CLK_MM_DISP_CCORR1              6
#define CLK_MM_DISP_RSZ0                7
#define CLK_MM_DISP_AAL0                8
#define CLK_MM_DISP_CCORR0              9
#define CLK_MM_DISP_COLOR0              10
#define CLK_MM_SMI_INFRA                11
#define CLK_MM_DISP_GAMMA0              12
#define CLK_MM_DISP_POSTMASK0           13
#define CLK_MM_DISP_SPR0                14
#define CLK_MM_DISP_DITHER0             15
#define CLK_MM_SMI_COMMON               16
#define CLK_MM_DISP_CM0                 17
#define CLK_MM_DSI0                     18
#define CLK_MM_SMI_GALS                 19
#define CLK_MM_DISP_DSC_WRAP            20
#define CLK_MM_SMI_IOMMU                21
#define CLK_MM_DISP_OVL1_2L             22
#define CLK_MM_DISP_UFBC_WDMA0          23
#define CLK_MM_DSI0_DSI_CK_DOMAIN       24
#define CLK_MM_DISP_26M                 25
#define CLK_MM_NR_CLK                   26

/* Top clock generator IDs follow the MT6877 hardware clock map. */
#define CLK_TOP_MAINPLL_D4              2
#define CLK_TOP_MAINPLL_D4_D2           3
#define CLK_TOP_MAINPLL_D4_D4           4
#define CLK_TOP_MAINPLL_D4_D8           5
#define CLK_TOP_MAINPLL_D5_D2           8
#define CLK_TOP_MAINPLL_D6              11
#define CLK_TOP_MAINPLL_D6_D2           12
#define CLK_TOP_MAINPLL_D7_D2           16
#define CLK_TOP_UNIVPLL_D4              21
#define CLK_TOP_UNIVPLL_D4_D2           22
#define CLK_TOP_UNIVPLL_D4_D4           23
#define CLK_TOP_UNIVPLL_D5_D2           26
#define CLK_TOP_UNIVPLL_D5_D4           27
#define CLK_TOP_UNIVPLL_D6              28
#define CLK_TOP_UNIVPLL_D6_D2           29
#define CLK_TOP_UNIVPLL_D6_D4           30
#define CLK_TOP_MMPLL_D5_D2             52
#define CLK_TOP_MMPLL_D6_D2             54
#define CLK_TOP_MMPLL_D7                55
#define CLK_TOP_TVDPLL                  61
#define CLK_TOP_TCK_26M_MX9            67
#define CLK_TOP_MSDCPLL_D2              64
#define CLK_TOP_AXI                     78
#define CLK_TOP_DISP0                   79
#define CLK_TOP_FUSB_TOP                99
#define CLK_TOP_FSSUSB_XHCI             100
#define CLK_TOP_I2C                     101
#define CLK_TOP_AES_UFSFDE              105
#define CLK_TOP_UFS                     106
#define CLK_TOP_AXI_SEL                 122
#define CLK_TOP_DISP0_SEL               126
#define CLK_TOP_USB_TOP_SEL             154
#define CLK_TOP_SSUSB_XHCI_SEL          155
#define CLK_TOP_I2C_SEL                 156
#define CLK_TOP_AES_UFSFDE_SEL          164
#define CLK_TOP_UFS_SEL                 165
#define CLK_TOP_NR_CLK                  206

#define CLK_APMIXED_MAINPLL             3
#define CLK_APMIXED_UNIVPLL             4
#define CLK_APMIXED_MSDCPLL             5
#define CLK_APMIXED_MMPLL               6
#define CLK_APMIXED_TVDPLL              8
#define CLK_APMIXED_USBPLL              12
#define CLK_APMIXED_NR_CLK              13

#define CLK_IMPW_AP_CLOCK_I2C0          0
#define CLK_IMPW_NR_CLK                 1
#define CLK_IMPS_AP_CLOCK_I2C5          0
#define CLK_IMPS_NR_CLK                 1

#endif

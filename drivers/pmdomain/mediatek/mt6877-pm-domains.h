/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6877_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6877_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6877-power.h>
#include "mtk-pm-domains.h"

#define MT6877_DISP_PROT_MM_0	(BIT(0) | BIT(2) | BIT(10) | BIT(12) | \
				 BIT(14) | BIT(16) | BIT(24) | BIT(26))
#define MT6877_DISP_PROT_MM_1	(BIT(1) | BIT(3) | BIT(15) | BIT(17) | \
				 BIT(25) | BIT(27))

static const struct scpsys_domain_data mt6877_domains[] = {
	[MT6877_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = BIT(18),
		.ctl_offs = 0xe48,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6877_DISP_PROT_MM_0,
					0x2d4, 0x2d8, 0x2ec),
			BUS_PROT_WR_IGN(INFRA, BIT(6), 0x2a0, 0x2a4, 0x228),
			BUS_PROT_WR_IGN(INFRA, MT6877_DISP_PROT_MM_1,
					0x2d4, 0x2d8, 0x2ec),
		},
	},
};

static const struct scpsys_soc_data mt6877_scpsys_data = {
	.domains_data = mt6877_domains,
	.num_domains = ARRAY_SIZE(mt6877_domains),
};

#endif

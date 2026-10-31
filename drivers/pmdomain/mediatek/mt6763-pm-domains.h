/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6763_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6763_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6763-power.h>
#include "mtk-pm-domains.h"

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6763[] = {
	BUS_PROT_BLOCK_INFRA,
};

/* MT6763 spm_mtcmos_ctrl_dis(): acknowledge protection before SRAM off. */
static const struct scpsys_domain_data scpsys_domain_data_mt6763[] = {
	[MT6763_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = BIT(3),
		.ctl_offs = 0x030c,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(1) | BIT(2),
					0x02a0, 0x02a4, 0x0228),
		},
	},
};

static const struct scpsys_soc_data mt6763_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6763,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6763),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6763,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6763),
};

#endif

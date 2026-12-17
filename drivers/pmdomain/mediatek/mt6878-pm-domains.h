/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6878_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6878_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6878-power.h>
#include "mtk-pm-domains.h"

static enum scpsys_bus_prot_block mt6878_bus_prot_blocks[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_domain_data mt6878_domains[] = {
	[MT6878_POWER_DOMAIN_SSUSB] = {
		.name = "ssusb",
		.caps = MTK_SCPD_SEQUENTIAL_PWR_ACK,
		.sta_mask = BIT(30),
		.sta2nd_mask = BIT(31),
		.ctl_offs = 0xea8,
		.pwr_sta_offs = 0xea8,
		.pwr_sta2nd_offs = 0xea8,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(7), 0xc84, 0xc88, 0xc8c),
		},
	},
};

static const struct scpsys_soc_data mt6878_scpsys_data = {
	.domains_data = mt6878_domains,
	.num_domains = ARRAY_SIZE(mt6878_domains),
	.bus_prot_blocks = mt6878_bus_prot_blocks,
	.num_bus_prot_blocks = ARRAY_SIZE(mt6878_bus_prot_blocks),
};

#endif

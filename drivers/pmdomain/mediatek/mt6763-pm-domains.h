/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6763_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6763_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6763-power.h>
#include "mtk-pm-domains.h"

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6763[] = {
	BUS_PROT_BLOCK_INFRA,
	BUS_PROT_BLOCK_INFRA_NAO,
};

#define MT6763_SPM_MD_SRAM_ISO_CON	0x0394
#define MT6763_SPM_MD_EXTRA_PWR_CON	0x0398
#define MT6763_SPM_MBIST_EFUSE_REPAIR_ACK_STA	0x03d0
#define MT6763_PD_OFF	(MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_PRIMARY_OFF_FIRST)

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
	[MT6763_POWER_DOMAIN_VEN] = {
		.name = "ven",
		.sta_mask = PWR_STATUS_VENC,
		.ctl_offs = 0x0304,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = GENMASK(11, 8),
		.sram_pdn_ack_bits = GENMASK(15, 12),
		.caps = MT6763_PD_OFF | MTK_SCPD_SEQUENTIAL_SRAM,
	},
	[MT6763_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = PWR_STATUS_ISP,
		.ctl_offs = 0x0308,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = GENMASK(9, 8),
		.sram_pdn_ack_bits = GENMASK(13, 12),
		.caps = MT6763_PD_OFF | MTK_SCPD_SEQUENTIAL_SRAM,
	},
	[MT6763_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(27),
		.ctl_offs = 0x0344,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = GENMASK(9, 8),
		.sram_pdn_ack_bits = GENMASK(13, 12),
		.sram_repair_offs = MT6763_SPM_MBIST_EFUSE_REPAIR_ACK_STA,
		.sram_repair_mask = BIT(1),
		.caps = MT6763_PD_OFF | MTK_SCPD_SEQUENTIAL_SRAM,
	},
	[MT6763_POWER_DOMAIN_MFG_ASYNC] = {
		.name = "mfg_async",
		.sta_mask = PWR_STATUS_MFG_ASYNC,
		.ctl_offs = 0x0334,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.caps = MT6763_PD_OFF,
	},
	[MT6763_POWER_DOMAIN_MFG] = {
		.name = "mfg",
		.sta_mask = PWR_STATUS_MFG,
		.ctl_offs = 0x0338,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = GENMASK(9, 8),
		.sram_pdn_ack_bits = GENMASK(17, 16),
		.sram_repair_offs = MT6763_SPM_MBIST_EFUSE_REPAIR_ACK_STA,
		.sram_repair_mask = BIT(0),
		.caps = MT6763_PD_OFF | MTK_SCPD_SEQUENTIAL_SRAM,
	},
	[MT6763_POWER_DOMAIN_MFG_CORE0] = {
		.name = "mfg_core0",
		.sta_mask = BIT(31),
		.ctl_offs = 0x033c,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = BIT(5),
		.sram_pdn_ack_bits = BIT(6),
		.caps = MT6763_PD_OFF,
	},
	[MT6763_POWER_DOMAIN_MFG_CORE1] = {
		.name = "mfg_core1",
		.sta_mask = BIT(30),
		.ctl_offs = 0x0340,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = BIT(5),
		.sram_pdn_ack_bits = BIT(6),
		/* CORE1 is the last GPU domain on and the first one off. */
		.bp_cfg = {
			{
				.bus_prot_block = BUS_PROT_BLOCK_INFRA,
				.bus_prot_sta_block = BUS_PROT_BLOCK_INFRA_NAO,
				.bus_prot_set_clr_mask = BIT(7),
				.bus_prot_set = 0x0200,
				.bus_prot_clr = 0x0200,
				.bus_prot_sta = 0x0000,
				.bus_prot_sta_mask = BIT(24),
				.bus_prot_busy_mask = GENMASK(15, 14),
				.flags = BUS_PROT_INVERTED | BUS_PROT_REG_UPDATE |
					 BUS_PROT_IGNORE_SET_ACK,
			},
			/* Only bit 21 acknowledges the first three requests. */
			_BUS_PROT(INFRA, GENMASK(21, 19), 0x02a8, 0x02ac,
				  BIT(21), 0x0258, BUS_PROT_IGNORE_CLR_ACK),
			BUS_PROT_WR_IGN(INFRA, GENMASK(22, 21), 0x02a0, 0x02a4, 0x0228),
		},
		.caps = MT6763_PD_OFF,
	},
	[MT6763_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = BIT(24),
		.ctl_offs = 0x0314,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = GENMASK(11, 8),
		.sram_pdn_ack_bits = GENMASK(15, 12),
		.caps = MT6763_PD_OFF | MTK_SCPD_SEQUENTIAL_SRAM,
	},
	[MT6763_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = BIT(1),
		.ctl_offs = 0x032c,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, GENMASK(14, 13),
					0x02a0, 0x02a4, 0x0228),
		},
		.caps = MT6763_PD_OFF | MTK_SCPD_ACTIVE_WAKEUP,
	},
	[MT6763_POWER_DOMAIN_MD1] = {
		.name = "md1",
		.sta_mask = PWR_STATUS_MD1,
		.ctl_offs = 0x0320,
		.pwr_sta_offs = 0x0180,
		.pwr_sta2nd_offs = 0x0184,
		.sram_pdn_bits = BIT(8),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, BIT(3) | BIT(4) | BIT(7),
					0x02a0, 0x02a4, 0x0228),
			BUS_PROT_WR_IGN(INFRA, BIT(6), 0x02a8, 0x02ac, 0x0258),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY |
			MTK_SCPD_MT6763_MD1 | MTK_SCPD_ACTIVE_WAKEUP,
	},
};

static const struct scpsys_soc_data mt6763_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6763,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6763),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6763,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6763),
	.min_bus_prot_blocks = 1,
};

#endif

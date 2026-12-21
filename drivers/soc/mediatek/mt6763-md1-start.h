/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_START_H
#define __MT6763_MD1_START_H

#define MD1_A9_LOCKS		(MD1_REQUIRED_LOCKS | BIT(31))
#define MD1_PERI_SET		0x2a0
#define MD1_PERI_ACK		0x228
#define MD1_INBOUND		BIT(7)
#define MD1_BUS_CLR		0x2ac

/* A9's SET service keeps its own locks. Never synthesize hardware bits. */
static int md1_a9_ready(struct mt6763_md1 *md)
{
	const struct md1_rail *rail = &md->rail[MD1_PREPARED];
	int ret;

	if (md->confirmed != MD1_A9_LOCKS || !md1_rail_managed(rail) ||
	    md->layout.lock_request != MD1_REQUIRED_LOCKS ||
	    !md1_matches(md->hw.infra, MD1_BUS_ACK, MD1_OUTBOUND, MD1_OUTBOUND) ||
	    readl(md->hw.boot) || atomic_read(&md->wdt_count))
		return -EACCES;

	ret = md1_rail_valid(rail);
	if (ret)
		return ret;

	return mt6763_ccci_ap_policy(md->handoff, &md->policy, false);
}

/* No modem-side register can be accessed after switching the bus. */
static int md1_switch_bus(struct mt6763_md1 *md)
{
	struct regmap *infra = md->hw.infra;
	u32 value;
	int ret;

	ret = regmap_write(infra, MD1_PERI_SET, MD1_INBOUND);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(infra, MD1_PERI_ACK, value,
				       value & MD1_INBOUND, 10, 20000);
	if (ret)
		return ret;
	if (!md1_matches(infra, 0x220, MD1_INBOUND, MD1_INBOUND))
		return -EIO;
	md->bus_stage = 1;

	ret = regmap_write(infra, MD1_BUS_CLR, MD1_OUTBOUND);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(infra, MD1_BUS_ACK, value,
				       !(value & MD1_OUTBOUND), 10, 20000);
	if (ret)
		return ret;
	if (!md1_matches(infra, 0x250, MD1_OUTBOUND, 0))
		return -EIO;
	md->bus_stage = 2;

	ret = regmap_set_bits(infra, MD1_AP_DUMMY, BIT(0));
	if (ret)
		return ret;
	if (!md1_matches(infra, MD1_AP_DUMMY, BIT(0), BIT(0)) ||
	    !md1_matches(infra, MD1_PERI_ACK, MD1_INBOUND, MD1_INBOUND) ||
	    !md1_matches(infra, MD1_BUS_ACK, MD1_OUTBOUND, 0))
		return -EIO;
	md->bus_stage = 3;

	return 0;
}

#endif

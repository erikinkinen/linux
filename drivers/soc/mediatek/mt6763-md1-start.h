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

/*
 * The modem debug area initially contains the LK directory. Give it
 * up only after committing the validated handoff to private AP storage.
 * Preserve CCB control and everything beyond the exception rings. Only a
 * radio session owns the audio window between CCB control and CCIF.
 */
static int md1_first_memory(struct mt6763_md1 *md)
{
	struct ccci_ring data[CCCI_RING_COUNT], fault[CCCI_RING_COUNT];
	void __iomem *base;
	int ret;

	if (md->layout.shared_size != SZ_1M || md->layout.lk_size > MD1_HS_RUNTIME ||
	    md->layout.shared_md_addr != 0x40000000 || md->layout.ccb_md_addr != 0x4e000000)
		return -EINVAL;
	base = ioremap_wc(md->layout.shared, CCCI_FAULT_END);
	if (!base)
		return -ENOMEM;

	ret = ccci_rings_map(data, false, base + CCCI_DATA_OFFSET,
			     CCCI_FAULT_OFFSET - CCCI_DATA_OFFSET);
	if (!ret)
		ret = ccci_rings_map(fault, true, base + CCCI_FAULT_OFFSET,
				     CCCI_FAULT_END - CCCI_FAULT_OFFSET);
	if (ret)
		goto out;

	if (md->restart) {
		/* The original directory is gone. Never parse shared bytes again. */
		if (!md->layout.consumed || !md->layout.ap_protected ||
		    !md->layout.emi_checked || md->layout.emi_invalid ||
		    md->layout.emi_grants || md->layout.emi_overlaps) {
			ret = -EACCES;
			goto out;
		}
	} else {
		ret = mt6763_ccci_consume(md->handoff, &md->layout);
		if (ret)
			goto out;
	}

	memset_io(base, 0, 96 * SZ_1K);
	memset_io(base + 100 * SZ_1K, 0, SZ_8K);
	if (md->wwan)
		md1_speech_format(base + CCCI_AUDIO_OFFSET);
	for (int i = 0; i < CCCI_RING_COUNT; i++) {
		ccci_ring_init(&data[i]);
		ccci_ring_init(&fault[i]);
	}
	for (int i = 0; i < CCCI_SRAM_SIZE; i += sizeof(u32)) {
		writel(0, md->sram + i);
		writel(0, md->peer + 0x100 + i);
	}
	/* Flush ring and SRAM initialization before testing the apertures. */
	mb();
	for (int i = 0; i < CCCI_SRAM_SIZE; i += sizeof(u32)) {
		if (readl(md->sram + i) || readl(md->peer + 0x100 + i)) {
			ret = -EIO;
			goto out;
		}
	}
out:
	iounmap(base);
	return ret;
}

/* Mailbox callbacks count both IRQ banks, including ACKed notifications. */
static u32 md1_first_events(struct mt6763_md1 *md)
{
	u32 events = 0;

	for (int i = 0; i < ARRAY_SIZE(md->channels); i++)
		if (atomic_read(&md->channels[i].count))
			events |= BIT(i);

	return events;
}

static int md1_first_result(struct mt6763_md1 *md)
{
	md->events = md1_first_events(md);
	if (atomic_read(&md->wdt_count))
		return -EIO;
	if (md->events & GENMASK(23, 16))
		return -ECONNABORTED;
	if (md->events != BIT(MD1_HS_SRAM_CH) ||
	    atomic_read(&md->channels[MD1_HS_SRAM_CH].count) != 1)
		return -EPROTO;

	return 0;
}

/* Observe a single firmware query. No AP doorbell or DMA queue is started. */
static int md1_first_boot(struct mt6763_md1 *md)
{
	struct ccci_query query;
	u32 events;
	int ret;

	if (md->released)
		return -EALREADY;
	ret = md1_a9_ready(md);
	if (ret)
		return ret;
	if (!md->layout.consumed || !md1_ccif_idle(md) || !md1_dma_idle(md) ||
	    md1_first_events(md) || atomic_read(&md->wdt_count))
		return -EBUSY;

	if (READ_ONCE(md->blocked))
		return -ERFKILL;
	writel(1, md->hw.boot);
	md->released = true;
	md->hw.boot_after = readl(md->hw.boot);
	md1_account(&md->telemetry, MD1_RELEASE);
	if (md->hw.boot_after != 1)
		return -EIO;
	ret = md1_switch_bus(md);
	if (ret)
		return ret;

	ret = read_poll_timeout(md1_first_events, events, events || atomic_read(&md->wdt_count),
				200, 4000000, false, md);
	md->events = events;
	if (ret)
		return ret;
	ret = md1_first_result(md);
	if (ret)
		return ret;

	for (int i = 0; i < sizeof(query); i += sizeof(u32))
		put_unaligned_le32(readl(md->sram + i), (u8 *)&query + i);

	if (!ccci_hs1_valid(&query, sizeof(query)))
		return -EBADMSG;
	ret = md1_first_result(md);
	if (ret)
		return ret;
	memcpy(md->features, query.feature, sizeof(md->features));
	md->hs_stage = CCCI_WAIT_HS2;
	md1_account(&md->telemetry, MD1_HS1_ACCEPTED);

	return 0;
}

/*
 * Runtime suspend can succeed while genpd fails to power off. Isolate
 * the master independently using only always-on infrastructure registers.
 * Keep resources pinned on any uncertain shutdown until a board reset.
 */
static void md1_contain(struct mt6763_md1 *md)
{
	struct regmap *infra = md->hw.infra;
	u32 value;
	int ret;

	md->fault = true;
	__module_get(THIS_MODULE);
	ret = regmap_write(infra, MD1_BUS_SET, MD1_OUTBOUND);
	if (!ret)
		ret = regmap_read_poll_timeout(infra, MD1_BUS_ACK, value,
					       value & MD1_OUTBOUND, 10, 20000);
	regmap_clear_bits(infra, MD1_AP_DUMMY, BIT(0));
	dev_err(md->dev, "MD1 shutdown failed, outbound isolation error %d, reset required\n",
		ret);
}

#endif

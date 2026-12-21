/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_RUNTIME_H
#define __MT6763_MD1_RUNTIME_H

/* Only the transport and debug areas prepared for this short boot exist. */
static int md1_runtime_build(struct mt6763_md1 *md, struct ccci_query *query,
			     __le32 *reply, struct ccci_runtime *rt)
{
	enum ccci_handshake state = CCCI_WAIT_HS1;
	int len;

	if (!ccci_hs1_valid(query, sizeof(*query)) ||
	    memcmp(md->features, query->feature, CCCI_FEATURE_COUNT))
		return -EBADMSG;

	for (int i = 0; i < CCCI_FEATURE_COUNT; i++) {
		u8 expected = i ? (i <= 32 ? CCCI_OPTIONAL : CCCI_ABSENT) : CCCI_REQUIRED;

		/* A single shared window uses v2 with no MULTI_MD_MPU record data. */
		if (i == CCCI_MULTI_MD_MPU && query->feature[i] <= CCCI_UNSUPPORTED)
			continue;
		if (query->feature[i] != expected)
			return -EOPNOTSUPP;
	}

	/* Do not offer SCP, CLDMA or audio services during the handshake. */
	query->feature[CCCI_CCISM_MEMORY] = CCCI_UNSUPPORTED;
	query->feature[CCCI_CCMNI_MTU] = CCCI_UNSUPPORTED;
	query->feature[CCCI_AUDIO_MEMORY] = CCCI_UNSUPPORTED;
	len = ccci_hs1(&state, &md->layout, query, sizeof(*query), reply, CCCI_V2_SIZE, rt);
	if (len < 0)
		return len;
	if (len != (rt->multi ? CCCI_V21_SIZE : CCCI_V2_SIZE) || rt->used != 552)
		return -EPROTO;

	return 0;
}

/* Validate the first frame without copying a service payload or advancing RX. */
static int md1_runtime_header(struct mt6763_md1 *md, const struct ccci_fifo *rx, u32 queue)
{
	enum ccci_handshake state = CCCI_WAIT_HS2;
	struct ccci_query pkt = {};
	u32 rd, wr, len, end;
	int used = ccci_fifo_used(rx, &rd, &wr);

	if (used < CCCI_HEADER_SIZE + 16 || rd)
		return -EPROTO;
	/* Sample the committed producer index before the frame. */
	rmb();
	if (readl(rx->data) != CCCI_FRAME_HEAD)
		return -EPROTO;
	len = readl(rx->data + 4);
	if (len < CCCI_HEADER_SIZE || len > used - 16U)
		return -EPROTO;
	end = 8 + ALIGN(len, 8);
	if (readl(rx->data + end) != CCCI_FRAME_TAIL ||
	    readl(rx->data + end + 4) != CCCI_FRAME_TAIL)
		return -EPROTO;
	memcpy_fromio(&pkt, rx->data + 8, CCCI_HEADER_SIZE);
	md->rx_queue = queue;
	md->rx_channel = le32_to_cpu(pkt.channel) & 0xffff;
	md->rx_length = len;
	/* Only collect RPC envelope fields. Never expose argument data. */
	if (queue == 1 && md->rx_channel == 32 && len >= 28 && len <= SZ_2K &&
	    le32_to_cpu(pkt.event) == len) {
		md->rpc_op = readl(rx->data + 24);
		md->rpc_args = readl(rx->data + 28);
		md->rpc_length = readl(rx->data + 32);
		md->rpc_slot = le32_to_cpu(pkt.check);
	}
	if (queue || md->rx_channel)
		return -EOPNOTSUPP;
	if (used != CCCI_HEADER_SIZE + 16 || ccci_hs2(&state, &pkt, len))
		return -EPROTO;
	md->frames++;
	md->hs_stage = state;
	return 0;
}

static int md1_runtime_events(struct mt6763_md1 *md)
{
	md->events = md1_first_events(md);
	if (atomic_read(&md->wdt_count) || (md->rx_enabled && completion_done(&md->engine.event)))
		return -EIO;
	if (md->events & GENMASK(23, 16))
		return -ECONNABORTED;
	if (md->frames && (md->events != (BIT(MD1_HS_SRAM_CH) | BIT(MD1_HS_CONTROL_CH)) ||
			   atomic_read(&md->channels[MD1_HS_CONTROL_CH].count) != 1))
		return -EPROTO;
	if (atomic_read(&md->channels[MD1_HS_SRAM_CH].count) != 1 ||
	    (md->events & GENMASK(14, 8)))
		return -EPROTO;

	return 0;
}

static int md1_runtime_exchange(struct mt6763_md1 *md, void __iomem *base,
				struct ccci_runtime *rt)
{
	struct ccci_ring data[CCCI_RING_COUNT];
	struct md1_hs_sram sram;
	__le32 reply[CCCI_V2_SIZE / sizeof(__le32)];
	size_t reply_size;
	u32 events;
	int ret;

	ret = ccci_rings_map(data, false, base + CCCI_DATA_OFFSET,
			     CCCI_FAULT_OFFSET - CCCI_DATA_OFFSET);
	if (ret)
		return ret;
	md1_hs_read(md, &sram);
	ret = md1_runtime_build(md, &sram.query, reply, rt);
	if (ret)
		return ret;
	reply_size = rt->multi ? CCCI_V21_SIZE : CCCI_V2_SIZE;
	ret = mt6763_ccci_ap_policy(md->handoff, &md->policy, false);
	if (ret)
		return ret;

	/* DBM has 160 zero bytes between two 8-byte guards on MT6763. */
	memset_io(base + SZ_64K - 176, 0x44, 8);
	memset_io(base + SZ_64K - 8, 0x44, 8);
	memcpy_toio(base + MD1_HS_RUNTIME, rt->data, CCCI_RUNTIME_SIZE);
	/* Publish runtime data before the SRAM record that refers to it. */
	wmb();
	md1_hs_write(md->sram + CCCI_QUERY_SIZE, reply, reply_size);
	/* Verify the committed response before ringing the doorbell. */
	mb();
	md1_hs_read(md, &sram);
	if (!ccci_hs1_valid(&sram.query, sizeof(sram.query)) ||
	    memcmp(sram.query.feature, md->features, CCCI_FEATURE_COUNT) ||
	    memcmp(sram.reply, reply, reply_size))
		return -EBADMSG;
	ret = md1_first_result(md);
	if (ret)
		return ret;
	if (md->rx_enabled && completion_done(&md->engine.event))
		return -EIO;
	ret = mbox_send_message_sync(md->channels[MD1_HS_SRAM_CH].chan, NULL);
	if (ret)
		return ret;
	md->runtime_bytes = rt->used;
	md->replies++;

	ret = read_poll_timeout(md1_first_events, events,
				(md->rx_enabled && completion_done(&md->engine.event)) ||
				events != BIT(MD1_HS_SRAM_CH) || atomic_read(&md->wdt_count) ||
				atomic_read(&md->channels[MD1_HS_SRAM_CH].count) != 1,
				200, 4000000, false, md);
	if (ret)
		return ret;
	ret = md1_runtime_events(md);
	if (ret)
		return ret;
	events = md->events & GENMASK(7, 0);
	if (!is_power_of_2(events))
		return -EPROTO;

	return md1_runtime_header(md, &data[__ffs(events)].rx, __ffs(events));
}

static int md1_runtime_probe(struct mt6763_md1 *md)
{
	struct ccci_runtime *rt __free(kfree) = kzalloc_obj(*rt);
	void __iomem *base;
	int ret;

	if (!rt)
		return -ENOMEM;
	if (!md->released || md->hs_stage != CCCI_WAIT_HS2 || md->bus_stage != 3 ||
	    md->layout.shared_size != SZ_1M || !md->layout.consumed || md->replies)
		return -EACCES;
	base = ioremap_wc(md->layout.shared, CCCI_FAULT_OFFSET);
	if (!base)
		return -ENOMEM;
	ret = md1_runtime_exchange(md, base, rt);
	iounmap(base);
	return ret;
}

#endif

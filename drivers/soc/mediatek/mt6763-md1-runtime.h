/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_RUNTIME_H
#define __MT6763_MD1_RUNTIME_H

#include "mt6763-md1-disk.h"
#include "mt6763-md1-rpc-eint.h"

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

	/* Only the radio session owns an IP interface. */
	query->feature[CCCI_CCISM_MEMORY] = CCCI_UNSUPPORTED;
	if (!md->wwan) {
		query->feature[CCCI_CCMNI_MTU] = CCCI_UNSUPPORTED;
		query->feature[CCCI_AUDIO_MEMORY] = CCCI_UNSUPPORTED;
	}
	len = ccci_hs1(&state, &md->layout, query, sizeof(*query), reply, CCCI_V2_SIZE, rt);
	if (len < 0)
		return len;
	if (len != (rt->multi ? CCCI_V21_SIZE : CCCI_V2_SIZE) || rt->used != (md->wwan ? 564 : 552))
		return -EPROTO;

	return 0;
}

/* Validate the first frame without copying a service payload or advancing RX. */
static int md1_runtime_header(struct mt6763_md1 *md, const struct ccci_fifo *rx, u32 queue)
{
	enum ccci_handshake state = CCCI_WAIT_HS2;
	struct ccci_query pkt = {};
	void __iomem *frame;
	u32 rd, wr, len, end;
	u32 offset = queue == 4 && md->disk_replied ? 64 : 0;
	int used = ccci_fifo_used(rx, &rd, &wr);

	if (used < CCCI_HEADER_SIZE + 16 || rd != offset || used > rx->size - rd)
		return -EPROTO;
	frame = rx->data + rd;
	/* Sample the committed producer index before the frame. */
	rmb();
	if (readl(frame) != CCCI_FRAME_HEAD)
		return -EPROTO;
	len = readl(frame + 4);
	if (len < CCCI_HEADER_SIZE || len > used - 16U)
		return -EPROTO;
	end = 8 + ALIGN(len, 8);
	if (readl(frame + end) != CCCI_FRAME_TAIL ||
	    readl(frame + end + 4) != CCCI_FRAME_TAIL)
		return -EPROTO;
	memcpy_fromio(&pkt, frame + 8, CCCI_HEADER_SIZE);
	md->rx_queue = queue;
	md->rx_channel = le32_to_cpu(pkt.channel) & 0xffff;
	md->rx_length = len;
	/* Only collect RPC envelope fields. Never expose argument data. */
	if (queue == 1 && md->rx_channel == 32 && len >= 28 && len <= SZ_2K &&
	    le32_to_cpu(pkt.event) == len) {
		md->rpc_op = readl(frame + 24);
		md->rpc_args = readl(frame + 28);
		md->rpc_length = readl(frame + 32);
		md->rpc_slot = le32_to_cpu(pkt.check);
	}
	/* The filesystem port has a four-byte operation ID after CCCI. */
	if (queue == 4 && md->rx_channel == 14 && len >= 20 && len <= 3476 &&
	    le32_to_cpu(pkt.event) == len) {
		md->fs_op = readl(frame + 24);
		/* GETDISKINFO has two length-prefixed arguments. Skip both values. */
		if (md->fs_op == MD1_FS_DISK_INFO && len == MD1_DISK_REQUEST && !offset) {
			md->fs_channel = le32_to_cpu(pkt.channel);
			md->fs_data = le32_to_cpu(pkt.data);
			md->fs_slot = le32_to_cpu(pkt.check);
			md->fs_args = readl(frame + 28);
			if (md->fs_args == 2 && !(md->fs_data & BIT(31))) {
				md->fs_first = readl(frame + 32);
				if (md->fs_first > 4 && md->fs_first <= 8)
					md->fs_second = readl(frame + 44);
			}
		}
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
	u32 expected = BIT(MD1_HS_SRAM_CH) | BIT(MD1_HS_CONTROL_CH);
	u32 peer, delta;

	if (md->rpc_replies)
		expected |= BIT(1);
	if (md->disk_replied)
		expected |= BIT(4);
	md->events = md1_first_events(md);
	if (atomic_read(&md->wdt_count) ||
	    (!md->wwan && md->rx_enabled && completion_done(&md->engine.event)))
		return -EIO;
	peer = atomic_read_acquire(&md->channels[MD1_PEER_WAKE].count);
	delta = peer - md->peer_seen;
	if ((md->events & GENMASK(23, 16) & ~BIT(MD1_PEER_WAKE)) ||
	    READ_ONCE(md->peer_conflict))
		return -ECONNABORTED;
	/* The final check after WWAN detach sees already handled bits too. */
	if (delta && (!md->peer_ws || !md->released || md->fault || !md->session ||
		      !md->wwan || !md->wwan->managed || !md->wwan->port ||
		      md->state != MD1_STATE_READY || md->hs_stage != CCCI_HS_DONE))
		return -ECONNABORTED;
	if (!md->session && md->frames) {
		if (md->events != expected ||
		    atomic_read(&md->channels[MD1_HS_CONTROL_CH].count) != 1)
			return -EPROTO;
	}
	if (atomic_read(&md->channels[MD1_HS_SRAM_CH].count) != 1 ||
	    (md->events & GENMASK(14, 8)))
		return -EPROTO;

	if (delta) {
		md->peer_seen = peer;
		if (!READ_ONCE(md->blocked) && !READ_ONCE(md->suspending)) {
			/* Protect delivery for one second, without arming a wake IRQ. */
			__pm_wakeup_event(md->peer_ws, MSEC_PER_SEC);
			atomic64_add(delta, &md->peer_accepted);
			atomic64_inc(&md->peer_holds);
		}
	}
	return 0;
}

/* Only one fixed-size disk query is supported on the first FS interrupt. */
static int md1_reply_disk(struct mt6763_md1 *md, struct ccci_ring *fs, unsigned long deadline)
{
	__le32 in[MD1_DISK_REQUEST / sizeof(__le32)];
	__le32 out[MD1_DISK_REPLY / sizeof(__le32)];
	u32 rd, wr;
	int ret;

	if (md->rpc_replies != 12 || md->disk_replied || md->rx_channel != 14 ||
	    md->rx_length != sizeof(in) || md->fs_op != MD1_FS_DISK_INFO ||
	    atomic_read(&md->channels[4].count) != 1)
		return -EOPNOTSUPP;
	if (ccci_fifo_used(&fs->rx, &rd, &wr) != 64 || rd ||
	    ccci_fifo_used(&fs->tx, &rd, &wr) || rd)
		return -EPROTO;

	ret = ccci_fifo_pop(&fs->rx, (u8 *)in, sizeof(in));
	if (ret < 0)
		return ret;
	ret = md1_disk_info(in, ret, md->disk_blocks, out);
	if (ret < 0)
		return ret;
	ret = md1_runtime_events(md);
	if (ret)
		return ret;
	if (md->events != (BIT(MD1_HS_SRAM_CH) | BIT(1) | BIT(4)) ||
	    atomic_read(&md->channels[4].count) != 1)
		return -ECONNABORTED;
	if (!time_before(jiffies, deadline))
		return -ETIMEDOUT;
	ret = ccci_fifo_push(&fs->tx, (const u8 *)out, sizeof(out));
	if (ret)
		return ret;
	ret = mbox_send_message_sync(md->channels[4].chan, NULL);
	if (!ret)
		md->disk_replied = true;
	return ret;
}

/* One deadline covers both boot services, including coalesced requests. */
static int md1_service_boot(struct mt6763_md1 *md, struct ccci_ring *rings)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(2000);
	struct ccci_ring *rpc = &rings[1];
	__le32 in[MD1_RPC_EINT_REQUEST / sizeof(__le32)];
	__le32 out[MD1_RPC_EINT_REPLY / sizeof(__le32)];
	u32 previous = 0x7fff;

	if (!of_machine_is_compatible("volla,yggdrasil") || !md->released || !md->rx_enabled ||
	    md->hs_stage != CCCI_WAIT_HS2 || md->rpc_replies)
		return -EACCES;

	while (time_before(jiffies, deadline)) {
		u32 other, rd, wr, channel;
		int ret, used;

		ret = md1_runtime_events(md);
		if (ret)
			return ret;
		other = md->events & (GENMASK(7, 0) & ~BIT(1));
		if (md->disk_replied) {
			/* The doorbell mask is cumulative. Inspect the next header only. */
			other &= ~BIT(4);
			used = ccci_fifo_used(&rings[4].rx, &rd, &wr);
			if (used < 0 || rd != 64)
				return -EPROTO;
			if (used)
				return md1_runtime_header(md, &rings[4].rx, 4);
		}
		if (other) {
			if (!is_power_of_2(other))
				return -EPROTO;
			ret = md1_runtime_header(md, &rings[__ffs(other)].rx, __ffs(other));
			if (ret != -EOPNOTSUPP || other != BIT(4) || !md->disk_blocks)
				return ret;
			ret = md1_reply_disk(md, &rings[4], deadline);
			if (ret)
				return ret;
			continue;
		}

		used = ccci_fifo_used(&rpc->rx, &rd, &wr);
		if (used < 0)
			return used;
		if (!used) {
			usleep_range(100, 200);
			continue;
		}
		if (md->rpc_replies >= 24)
			return -ELOOP;
		ret = ccci_fifo_pop(&rpc->rx, (u8 *)in, sizeof(in));
		if (ret == -EMSGSIZE) {
			const struct ccci_fifo *rx = &rpc->rx;

			/* The FIFO validated the frame but did not consume it. */
			md->rx_queue = 1;
			md->rx_length = readl(rx->data + rd + 4);
			md->rx_channel = readl(rx->data + ((rd + 16) % rx->size)) & 0xffff;
			if (md->rx_channel != 32)
				return -EPROTO;
			md->rpc_op = readl(rx->data + ((rd + 24) % rx->size));
			md->rpc_args = readl(rx->data + ((rd + 28) % rx->size));
			md->rpc_length = readl(rx->data + ((rd + 32) % rx->size));
			md->rpc_slot = readl(rx->data + ((rd + 20) % rx->size));
		}
		if (ret < 0)
			return ret;
		if (ret < 28)
			return -EPROTO;

		channel = le32_to_cpu(in[2]);
		md->rx_queue = 1;
		md->rx_channel = channel & 0xffff;
		md->rx_length = ret;
		if (md->rx_channel != 32)
			return -EPROTO;
		md->rpc_op = le32_to_cpu(in[4]);
		md->rpc_args = le32_to_cpu(in[5]);
		md->rpc_length = le32_to_cpu(in[6]);
		md->rpc_slot = le32_to_cpu(in[3]);
		md->rpc_seq = (channel >> 16) & 0x7fff;
		/*
		 * The 6293 starts RX at -1, then permits repeated zeroes
		 * before sequence checking starts. Only enforce an asserted
		 * sequence. TX has its own independent counter.
		 */
		if ((channel & BIT(31)) && previous && md->rpc_seq != ((previous + 1) & 0x7fff))
			return -EPROTO;
		previous = md->rpc_seq;

		ret = md1_rpc_eint(in, ret, md->rpc_replies, out);
		if (ret < 0)
			return ret;
		if (md1_runtime_events(md) || (md->events & GENMASK(7, 0)) != BIT(1))
			return -ECONNABORTED;
		ret = ccci_fifo_push(&rpc->tx, (const u8 *)out, sizeof(out));
		if (ret)
			return ret;
		/* The frame has been published. Never enqueue it twice. */
		ret = mbox_send_message_sync(md->channels[1].chan, NULL);
		if (ret)
			return ret;
		md->rpc_replies++;
	}

	return -ETIMEDOUT;
}

static int md1_native_loop(struct mt6763_md1 *md, struct ccci_ring *rings,
			   void __iomem *audio);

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
	if (md->wwan && !md1_speech_valid(base + CCCI_AUDIO_OFFSET))
		return -EUCLEAN;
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
	if (md->session) {
		ret = md1_native_loop(md, data, base + CCCI_AUDIO_OFFSET);
		if (md->wwan && !md1_speech_valid(base + CCCI_AUDIO_OFFSET))
			return ret ?: -EUCLEAN;
		return ret;
	}
	events = md->events & GENMASK(7, 0);
	if (!is_power_of_2(events))
		return -EPROTO;

	if (md->board_rpc && events == BIT(1))
		return md1_service_boot(md, data);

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

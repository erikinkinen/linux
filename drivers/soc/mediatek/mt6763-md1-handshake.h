/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_HANDSHAKE_H
#define __MT6763_MD1_HANDSHAKE_H

/* The 6293 uses CCIF SRAM for HS1 and normal receive queue zero for HS2. */
#define MD1_HS_SRAM_CH		15
#define MD1_HS_CONTROL_CH	0
#define MD1_HS_RUNTIME		(58 * SZ_1K)

struct md1_hs_sram {
	struct ccci_query query;
	__le32 reply[CCCI_V2_SIZE / sizeof(__le32)];
};

struct md1_hs_copy {
	struct md1_hs_sram sram;
	u8 runtime[CCCI_RUNTIME_SIZE];
	u8 ring[];
};

struct md1_hs_test {
	struct ccci_runtime rt;
	struct md1_hs_copy *check;
	void __iomem *runtime;
	void __iomem *ring;
	size_t span;
};

static bool md1_hs_isolated(struct mt6763_md1 *md)
{
	return md1_idle(md) && md1_dma_idle(md) && md1_ccif_idle(md);
}

/* Access the SRAM aperture only in aligned 32-bit words. */
static void md1_hs_write(void __iomem *dst, const void *src, size_t size)
{
	for (size_t i = 0; i < size; i += sizeof(u32))
		writel(get_unaligned_le32(src + i), dst + i);
}

static void md1_hs_read(struct mt6763_md1 *md, struct md1_hs_sram *sram)
{
	for (size_t i = 0; i < sizeof(*sram); i += sizeof(u32))
		put_unaligned_le32(readl(md->sram + i), (u8 *)sram + i);
}

static void md1_hs_snapshot(struct mt6763_md1 *md, struct md1_hs_test *test,
			    struct md1_hs_copy *copy)
{
	md1_hs_read(md, &copy->sram);
	memcpy_fromio(copy->runtime, test->runtime, sizeof(copy->runtime));
	memcpy_fromio(copy->ring, test->ring, test->span);
}

/* A missing peer must time out on the same mailbox as a successful exchange. */
static int md1_hs_receive(struct mt6763_md1 *md, unsigned int id, bool missing)
{
	struct md1_channel *ch = &md->channels[id];
	int ret;

	if (!md1_hs_isolated(md))
		return -EBUSY;
	if (md1_ex_check(md, 0))
		return -ECONNABORTED;
	if (atomic_read(&md->channels[MD1_HS_SRAM_CH].count) != md->replies ||
	    atomic_read(&md->channels[MD1_HS_CONTROL_CH].count) != md->frames)
		return -EPROTO;

	if (missing)
		ret = wait_for_completion_timeout(&ch->rx, msecs_to_jiffies(80)) ?
			-EPROTO : -ETIMEDOUT;
	else
		ret = md1_doorbell(md, id, true);

	if (md1_ex_check(md, 0))
		return -ECONNABORTED;
	return ret;
}

static int md1_hs_query(struct mt6763_md1 *md, struct md1_hs_test *test,
			enum md1_request request, enum ccci_handshake *state, bool multi)
{
	struct ccci_query query = {
		.data = cpu_to_le32(U32_MAX),
		.check = cpu_to_le32(CCCI_BOOT_CHECK),
		.head = cpu_to_le32(CCCI_QUERY_MARK),
		.tail = cpu_to_le32(CCCI_QUERY_MARK),
		.feature = {
			[CCCI_BOOT_INFO] = CCCI_REQUIRED,
			[CCCI_EXCEPTION_MEMORY] = CCCI_REQUIRED,
			[CCCI_CCIF_MEMORY] = CCCI_REQUIRED,
			[CCCI_CCISM_EXP_MEMORY] = CCCI_COMPATIBLE,
			[CCCI_AUDIO_MEMORY] = CCCI_OPTIONAL,
			[CCCI_CCMNI_MTU] = CCCI_REQUIRED,
		},
	};
	__le32 reply[CCCI_V2_SIZE / sizeof(__le32)] = {};
	struct md1_hs_copy *check = test->check;
	int len, ret;

	if (request == MD1_HS_TIMEOUT)
		return md1_hs_receive(md, MD1_HS_SRAM_CH, true);
	if (multi)
		query.feature[CCCI_MULTI_MD_MPU] = CCCI_REQUIRED;
	if (request == MD1_HS_INVALID)
		query.tail = 0;
	if (!md1_hs_isolated(md))
		return -EBUSY;
	md1_hs_write(md->sram, &query, sizeof(query));
	/* Publish the synthetic query before ringing the SRAM doorbell. */
	wmb();
	ret = md1_hs_receive(md, MD1_HS_SRAM_CH, false);
	if (ret)
		return ret;

	md1_hs_read(md, &check->sram);
	if (memcmp(&query, &check->sram.query, sizeof(query)))
		return -EBADMSG;
	len = ccci_hs1(state, &md->layout, &check->sram.query, sizeof(query),
		       reply, sizeof(reply), &test->rt);
	if (len < 0)
		return len;
	if (len != (multi ? CCCI_V21_SIZE : CCCI_V2_SIZE) || test->rt.multi != multi)
		return -EPROTO;

	if (!md1_hs_isolated(md))
		return -EBUSY;
	memcpy_toio(test->runtime, test->rt.data, CCCI_RUNTIME_SIZE);
	/* Publish the AP records before the reply that points to them. */
	wmb();
	md1_hs_write(md->sram + CCCI_QUERY_SIZE, reply, sizeof(reply));
	/* Finish both writes before verifying the AP response. */
	mb();
	memcpy_fromio(check->runtime, test->runtime, CCCI_RUNTIME_SIZE);
	md1_hs_read(md, &check->sram);
	if (memcmp(check->runtime, test->rt.data, CCCI_RUNTIME_SIZE) ||
	    memcmp(check->sram.reply, reply, sizeof(reply)) ||
	    memcmp(&query, &check->sram.query, sizeof(query)))
		return -EBADMSG;
	ret = md1_doorbell(md, MD1_HS_SRAM_CH, false);
	if (ret)
		return ret;
	md->runtime_bytes = test->rt.used;
	md->replies++;
	md->hs_stage = 2;
	return 0;
}

static int md1_hs_control(struct mt6763_md1 *md, struct md1_hs_test *test,
			  enum ccci_handshake *state)
{
	struct ccci_fifo rx = {
		.ctrl = test->ring + 8,
		.data = test->ring + 32,
		.size = test->span - 32,
	};
	struct ccci_query packet = {};
	__le32 header[] = { cpu_to_le32(U32_MAX), 0, 0, 0 };
	int ret;

	/* Only the RX half of queue zero is mapped. Leave TX and all other queues alone. */
	if (!md1_hs_isolated(md))
		return -EBUSY;
	writel(0, rx.ctrl);
	writel(0, rx.ctrl + 4);
	writel(rx.size, rx.ctrl + 8);
	ret = ccci_fifo_push(&rx, (u8 *)header, sizeof(header));
	if (ret)
		return ret;
	/* Publish the producer index before notifying the AP. */
	wmb();
	ret = md1_hs_receive(md, MD1_HS_CONTROL_CH, false);
	if (ret)
		return ret;
	if (!md1_hs_isolated(md))
		return -EBUSY;
	ret = ccci_fifo_pop(&rx, (u8 *)&packet, CCCI_HEADER_SIZE);
	if (ret < 0)
		return ret;
	if (ret != sizeof(header) || memcmp(&packet, header, sizeof(header)))
		return -EBADMSG;
	ret = ccci_hs2(state, &packet, ret);
	if (ret)
		return ret;
	md->frames++;
	md->hs_stage = 3;
	return 0;
}

static int md1_hs_exchange(struct mt6763_md1 *md, struct md1_hs_test *test,
			   enum md1_request request, bool multi)
{
	enum ccci_handshake state = CCCI_WAIT_HS1;
	int ret;

	md->hs_stage = 1;
	if (request != MD1_HS_ORDER) {
		ret = md1_hs_query(md, test, request, &state, multi);
		if (ret)
			return ret;
	}
	if (request == MD1_HS_EXCEPTION)
		return md1_hs_receive(md, MD1_EX_INIT, false);
	if (request == MD1_HS_NO_REPLY)
		return md1_hs_receive(md, MD1_HS_CONTROL_CH, true);

	return md1_hs_control(md, test, &state);
}

static int md1_handshake(struct mt6763_md1 *md, enum md1_request request)
{
	size_t span = 32 + ccci_ring_sizes[0][0][0] * SZ_1K;
	size_t size = sizeof(struct md1_hs_copy) + span;
	struct md1_hs_copy *saved __free(kvfree) = kvmalloc(size, GFP_KERNEL);
	struct md1_hs_copy *check __free(kvfree) = kvmalloc(size, GFP_KERNEL);
	struct md1_hs_test *test __free(kfree) = kzalloc_obj(*test);
	int ret = -EBUSY;

	static_assert(sizeof(struct ccci_query) == CCCI_QUERY_SIZE);
	static_assert(sizeof(struct md1_hs_sram) <= CCCI_SRAM_SIZE);
	if (!saved || !check || !test)
		return -ENOMEM;
	/* The LK table begins at shared offset zero and may be up to 64 KiB. */
	if (!md->layout.lk_size || md->layout.lk_size > MD1_HS_RUNTIME ||
	    md->layout.shared_size < CCCI_DATA_OFFSET + span)
		return -ERANGE;
	if (!md1_hs_isolated(md))
		return -EBUSY;

	test->span = span;
	test->check = check;
	test->runtime = ioremap_wc(md->layout.shared + MD1_HS_RUNTIME, CCCI_RUNTIME_SIZE);
	if (!test->runtime)
		return -ENOMEM;
	test->ring = ioremap_wc(md->layout.shared + CCCI_DATA_OFFSET, span);
	if (!test->ring) {
		iounmap(test->runtime);
		return -ENOMEM;
	}

	md1_hs_snapshot(md, test, saved);
	/* Detect competing writes between two independent snapshots. */
	mb();
	md1_hs_snapshot(md, test, check);
	if (memcmp(saved, check, size) || !md1_hs_isolated(md))
		goto unmap;

	ret = md1_hs_exchange(md, test, request, false);
	if (!ret && request == MD1_HS)
		ret = md1_hs_exchange(md, test, request, true);

	/* A failed exchange can indicate a loss of ownership. Never write then. */
	mb();
	if (!md1_idle(md) || !md1_dma_idle(md))
		goto fault;
	memcpy_toio(test->ring, saved->ring, span);
	memcpy_toio(test->runtime, saved->runtime, CCCI_RUNTIME_SIZE);
	md1_hs_write(md->sram, &saved->sram, sizeof(saved->sram));
	/* Drain the WC stores before checking the restored bytes. */
	mb();
	md1_hs_snapshot(md, test, check);
	if (!memcmp(saved, check, size))
		goto unmap;
fault:
	md->fault = true;
	ret = -EUCLEAN;
unmap:
	iounmap(test->ring);
	iounmap(test->runtime);
	memzero_explicit(saved, size);
	memzero_explicit(check, size);
	return ret;
}

#endif

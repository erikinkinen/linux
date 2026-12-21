/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_RING_H
#define __MT6763_CCCI_RING_H

/* Generation 6293 CCIF rings. The caller serializes each producer and consumer. */

#define CCCI_RING_HEAD		0xee0000ee
#define CCCI_RING_TAIL		0xff0000ff
#define CCCI_FRAME_HEAD		0xaabbaabb
#define CCCI_FRAME_TAIL		0xccddeeff
#define CCCI_HEADER_SIZE	16
#define CCCI_RING_COUNT		8
#define CCCI_DATA_OFFSET	(160 * SZ_1K)
#define CCCI_FAULT_OFFSET	(865 * SZ_1K)
#define CCCI_FAULT_END		(986 * SZ_1K)

struct ccci_fifo {
	void __iomem *ctrl;
	void __iomem *data;
	u32 size;
};

struct ccci_ring {
	struct ccci_fifo rx;
	struct ccci_fifo tx;
};

static const u8 ccci_ring_sizes[2][CCCI_RING_COUNT][2] = {
	{ { 80, 128 }, { 80, 40 }, { 40, 8 }, { 80, 40 },
	  { 20, 20 }, { 20, 20 }, { 64, 64 }, { 0, 0 } },
	{ { 12, 12 }, { 32, 32 }, { 8, 8 }, { 0, 0 },
	  { 0, 0 }, { 0, 0 }, { 8, 8 }, { 0, 0 } },
};

/* Keep all offsets and sizes in AP memory, independent of the peer. */
static inline int ccci_rings_map(struct ccci_ring *rings, bool exception,
				 void __iomem *base, size_t span)
{
	size_t offset = 0;

	for (int i = 0; i < CCCI_RING_COUNT; i++) {
		u32 rx = ccci_ring_sizes[exception][i][0] * SZ_1K;
		u32 tx = ccci_ring_sizes[exception][i][1] * SZ_1K;
		void __iomem *header = base + offset;

		if (span - offset < 40 + rx + tx)
			return -ENOSPC;
		rings[i].rx = (struct ccci_fifo) {
			.ctrl = header + 8, .data = header + 32, .size = rx,
		};
		rings[i].tx = (struct ccci_fifo) {
			.ctrl = header + 20, .data = header + 32 + rx, .size = tx,
		};
		offset += 40 + rx + tx;
	}
	return 0;
}

/* Only initialize a queue while the other endpoint is stopped. */
static inline void ccci_ring_init(const struct ccci_ring *ring)
{
	void __iomem *head = ring->rx.ctrl - 8;
	void __iomem *tail = ring->tx.data + ring->tx.size;

	memset_io(head, 0, 32 + ring->rx.size + ring->tx.size);
	writel(CCCI_RING_HEAD, head);
	writel(CCCI_RING_HEAD, head + 4);
	writel(ring->rx.size, ring->rx.ctrl + 8);
	writel(ring->tx.size, ring->tx.ctrl + 8);
	writel(CCCI_RING_TAIL, tail);
	writel(CCCI_RING_TAIL, tail + 4);
}

static inline int ccci_fifo_used(const struct ccci_fifo *fifo, u32 *rd, u32 *wr)
{
	if (!fifo->size)
		return -ENXIO;
	*rd = readl(fifo->ctrl);
	*wr = readl(fifo->ctrl + 4);
	if (readl(fifo->ctrl + 8) != fifo->size ||
	    *rd >= fifo->size || *wr >= fifo->size || !IS_ALIGNED(*rd | *wr, 8))
		return -EPROTO;

	return *wr >= *rd ? *wr - *rd : fifo->size - *rd + *wr;
}

static inline int ccci_fifo_push(const struct ccci_fifo *fifo, const u8 *buf, size_t len)
{
	u32 rd, wr, start, split, end, size = fifo->size;
	int used = ccci_fifo_used(fifo, &rd, &wr);

	if (used < 0)
		return used;
	if (len < CCCI_HEADER_SIZE || len > size - 24)
		return -EMSGSIZE;
	/* Never let a full ring look empty. Both indices move in units of 8. */
	if (16 + ALIGN(len, 8) >= size - used)
		return -ENOSPC;

	writel(CCCI_FRAME_HEAD, fifo->data + wr);
	writel(len, fifo->data + wr + 4);
	start = (wr + 8) % size;
	split = min_t(size_t, len, size - start);
	memcpy_toio(fifo->data + start, buf, split);
	if (split < len)
		memcpy_toio(fifo->data, buf + split, len - split);
	end = (start + ALIGN(len, 8)) % size;
	if (!IS_ALIGNED(len, 8))
		memset_io(fifo->data + ((start + len) % size), 0, ALIGN(len, 8) - len);
	writel(CCCI_FRAME_TAIL, fifo->data + end);
	writel(CCCI_FRAME_TAIL, fifo->data + end + 4);

	/* Complete all writes to the WC mapping before publishing the frame. */
	wmb();
	writel((end + 8) % size, fifo->ctrl + 4);
	return 0;
}

static inline int ccci_fifo_pop(const struct ccci_fifo *fifo, u8 *buf, size_t capacity)
{
	u32 rd, wr, start, split, end, len, size = fifo->size;
	int used = ccci_fifo_used(fifo, &rd, &wr);

	if (used < 0)
		return used;
	if (!used)
		return -EAGAIN;
	/* Observe frame contents after sampling the producer index. */
	rmb();
	if (used < CCCI_HEADER_SIZE + 16 || readl(fifo->data + rd) != CCCI_FRAME_HEAD)
		return -EPROTO;
	len = readl(fifo->data + rd + 4);
	if (len < CCCI_HEADER_SIZE || len > used - 16U)
		return -EPROTO;

	start = (rd + 8) % size;
	end = (start + ALIGN(len, 8)) % size;
	if (readl(fifo->data + end) != CCCI_FRAME_TAIL ||
	    readl(fifo->data + end + 4) != CCCI_FRAME_TAIL)
		return -EPROTO;
	if (len > capacity)
		return -EMSGSIZE;
	split = min(len, size - start);
	memcpy_fromio(buf, fifo->data + start, split);
	if (len > split)
		memcpy_fromio(buf + split, fifo->data, len - split);
	/* Finish copying before handing the space back to the producer. */
	mb();
	writel((end + 8) % size, fifo->ctrl);
	return len;
}

#endif

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_QUEUE_H
#define __MT6763_MD1_QUEUE_H

struct md1_rx_buffer {
	void *data;
	dma_addr_t dma;
};

struct md1_cldma {
	struct cldma_gpd *descriptors;
	dma_addr_t dma;
	unsigned int mapped;
	bool peer;
	struct md1_rx_buffer buffers[CLDMA_RX_COUNT];
};

#define MD1_GPD_COUNT	(CLDMA_RX_COUNT + CLDMA_TX_RINGS * CLDMA_TX_COUNT)
#define MD1_GPD_SIZE	(MD1_GPD_COUNT * sizeof(struct cldma_gpd))

static enum dma_data_direction md1_rx_direction(const struct md1_cldma *dma)
{
	return dma->peer ? DMA_BIDIRECTIONAL : DMA_FROM_DEVICE;
}

static void md1_free_queues(struct device *dev, struct md1_cldma *dma)
{
	while (dma->mapped) {
		struct md1_rx_buffer *buf = &dma->buffers[--dma->mapped];

		dma_unmap_single(dev, buf->dma, CLDMA_RX_SIZE, md1_rx_direction(dma));
		kfree(buf->data);
	}
	if (dma->descriptors)
		dma_free_coherent(dev, MD1_GPD_SIZE, dma->descriptors, dma->dma);
}

static int md1_prepare_ring(struct device *dev, struct md1_cldma *dma,
			    unsigned int start, unsigned int count, bool receive)
{
	for (unsigned int i = 0; i < count; i++) {
		unsigned int next = start + (i + 1) % count;
		dma_addr_t addr = 0;
		int ret;

		if (receive) {
			struct md1_rx_buffer *buf = &dma->buffers[i];

			buf->data = kmalloc(CLDMA_RX_SIZE, GFP_KERNEL);
			if (!buf->data)
				return -ENOMEM;
			addr = dma_map_single(dev, buf->data, CLDMA_RX_SIZE,
					      md1_rx_direction(dma));
			if (dma_mapping_error(dev, addr)) {
				kfree(buf->data);
				return -EIO;
			}
			buf->dma = addr;
			dma->mapped++;
		}

		ret = cldma_prepare_gpd(&dma->descriptors[start + i], receive,
					dma->dma + next * sizeof(struct cldma_gpd), addr);
		if (ret)
			return ret;
	}
	return 0;
}

static int md1_prepare_queues(struct device *dev, struct md1_cldma *dma)
{
	int ret;

	static_assert(sizeof(struct cldma_gpd) == 16);
	dma->descriptors = dma_alloc_coherent(dev, MD1_GPD_SIZE, &dma->dma, GFP_KERNEL);
	if (!dma->descriptors)
		return -ENOMEM;

	ret = md1_prepare_ring(dev, dma, 0, CLDMA_RX_COUNT, true);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < CLDMA_TX_RINGS; i++) {
		unsigned int start = CLDMA_RX_COUNT + i * CLDMA_TX_COUNT;

		ret = md1_prepare_ring(dev, dma, start, CLDMA_TX_COUNT, false);
		if (ret)
			return ret;
	}
	return 0;
}

/* Only the controller worker manipulates queue cursors and mappings. */
struct md1_tx_buffer {
	void *data;
	dma_addr_t dma;
	unsigned int length;
};

struct md1_tx_queue {
	unsigned int head;
	unsigned int count;
	struct md1_tx_buffer buffers[CLDMA_TX_COUNT];
};

struct md1_packets {
	struct md1_telemetry *telemetry;
	struct device *dev;
	struct md1_cldma *dma;
	struct md1_tx_queue tx[CLDMA_TX_RINGS];
	unsigned int rx;
	int (*receive)(void *context, u8 interface, const u8 *data, size_t length);
	void *context;
};

static struct cldma_gpd *md1_tx_gpd(struct md1_cldma *dma, unsigned int q, unsigned int i)
{
	return &dma->descriptors[CLDMA_RX_COUNT + q * CLDMA_TX_COUNT + i];
}

static void md1_tx_free(struct device *dev, struct md1_tx_buffer *buf)
{
	dma_unmap_single(dev, buf->dma, buf->length, DMA_TO_DEVICE);
	kfree(buf->data);
	buf->data = NULL;
}

static int md1_tx_submit(struct md1_packets *packets, unsigned int q, u8 interface,
			 const void *data, size_t length)
{
	struct md1_cldma *dma = packets->dma;
	struct device *dev = packets->dev;
	struct md1_tx_buffer *buf;
	struct md1_tx_queue *tx;
	struct cldma_gpd *gpd;
	unsigned int index;
	dma_addr_t next;
	int ret;

	if (q >= CLDMA_TX_RINGS || interface > 31 || !data || !length || length > CLDMA_RX_SIZE)
		return -EINVAL;
	tx = &packets->tx[q];
	if (tx->count == CLDMA_TX_COUNT)
		return -ENOSPC;

	index = (tx->head + tx->count) % CLDMA_TX_COUNT;
	gpd = md1_tx_gpd(dma, q, index);
	buf = &tx->buffers[index];
	if (buf->data || (READ_ONCE(gpd->flags) & CLDMA_HWO))
		return -EBUSY;

	buf->data = kmemdup(data, length, GFP_KERNEL);
	if (!buf->data)
		return -ENOMEM;
	buf->length = length;
	buf->dma = dma_map_single(dev, buf->data, length, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, buf->dma)) {
		kfree(buf->data);
		buf->data = NULL;
		return -EIO;
	}

	next = md1_tx_base(dma->dma, q) + ((index + 1) % CLDMA_TX_COUNT) * sizeof(*gpd);
	ret = cldma_prepare_gpd(gpd, false, next, buf->dma);
	if (ret || buf->dma > CLDMA_ADDR_MASK - (length - 1)) {
		md1_tx_free(dev, buf);
		return -ERANGE;
	}

	gpd->tx.interface = interface;
	gpd->length = cpu_to_le16(length);
	tx->count++;
	md1_publish(gpd);
	md1_account(packets->telemetry, MD1_TX_SUBMITTED);
	return 0;
}

/* A completion interrupt may cover several descriptors, or race a poll. */
static int md1_tx_done(struct md1_packets *packets, unsigned int q)
{
	struct md1_tx_queue *tx = &packets->tx[q];
	unsigned int done = 0;

	while (tx->count) {
		struct cldma_gpd *gpd = md1_tx_gpd(packets->dma, q, tx->head);
		struct md1_tx_buffer *buf = &tx->buffers[tx->head];

		if (READ_ONCE(gpd->flags) & CLDMA_HWO)
			break;
		/* Read writeback only after the hardware relinquishes ownership. */
		dma_rmb();
		if (!buf->data || le16_to_cpu(gpd->length) != buf->length ||
		    le32_to_cpu(gpd->buffer) != lower_32_bits(buf->dma) ||
		    (gpd->tx.high & 0xf) != upper_32_bits(buf->dma))
			return -EBADMSG;
		md1_tx_free(packets->dev, buf);
		/* Return the unowned slot to its original state for the shutdown audit. */
		cldma_prepare_gpd(gpd, false, md1_tx_base(packets->dma->dma, q) +
				  ((tx->head + 1) % CLDMA_TX_COUNT) * sizeof(*gpd), 0);
		tx->head = (tx->head + 1) % CLDMA_TX_COUNT;
		tx->count--;
		md1_account(packets->telemetry, MD1_TX_RECLAIMED);
		done++;
	}
	return done;
}

#define MD1_LHIF_SIZE	4

static int md1_rx_done(struct md1_packets *packets)
{
	struct md1_cldma *dma = packets->dma;
	struct device *dev = packets->dev;
	unsigned int done = 0;

	while (done < CLDMA_RX_COUNT) {
		struct md1_rx_buffer *buf = &dma->buffers[packets->rx];
		struct cldma_gpd *gpd = &dma->descriptors[packets->rx];
		unsigned int next = (packets->rx + 1) % CLDMA_RX_COUNT;
		dma_addr_t addr = dma->dma + next * sizeof(*gpd);
		struct cldma_gpd expected;
		const u8 *data = buf->data;
		unsigned int length;
		int ret;

		if (READ_ONCE(gpd->flags) & CLDMA_HWO)
			break;
		/* Never use a peer-provided address or size for DMA accounting. */
		dma_rmb();
		md1_account(packets->telemetry, MD1_RX_RETURNED);
		length = le16_to_cpu(gpd->length);
		if (length <= MD1_LHIF_SIZE || length > CLDMA_RX_SIZE)
			return -EMSGSIZE;
		ret = cldma_prepare_gpd(&expected, true, addr, buf->dma);
		if (ret || expected.next != gpd->next || expected.capacity != gpd->capacity ||
		    expected.rx.high != gpd->rx.high || expected.buffer != gpd->buffer)
			return -EBADMSG;

		dma_sync_single_for_cpu(dev, buf->dma, CLDMA_RX_SIZE, md1_rx_direction(dma));
		ret = packets->receive(packets->context, data[3] & 0x1f,
				       data + MD1_LHIF_SIZE, length - MD1_LHIF_SIZE);
		dma_sync_single_for_device(dev, buf->dma, CLDMA_RX_SIZE, md1_rx_direction(dma));
		if (ret)
			return ret;

		*gpd = expected;
		md1_publish(gpd);
		packets->rx = next;
		md1_account(packets->telemetry, MD1_RX_REPOSTED);
		done++;
	}
	return done;
}

static int md1_service(struct md1_packets *packets, struct md1_dma_stats *stats, u32 tx, u32 rx)
{
	int ret;

	if (tx & CLDMA_TX_ERROR || rx & CLDMA_RX_ERROR)
		return -EIO;

	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
		if (!(tx & (BIT(q) | BIT(q + 4))))
			continue;
		ret = md1_tx_done(packets, q);
		if (ret < 0)
			return ret;
		stats->sent += ret;
	}

	if (rx & (CLDMA_RX_DONE | CLDMA_RX_EMPTY)) {
		ret = md1_rx_done(packets);
		if (ret < 0)
			return ret;
		stats->received += ret;
	}
	return 0;
}

/* Only after quiescence, or for queues never published to the controller. */
static void md1_cancel_packets(struct md1_packets *packets)
{
	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
		struct md1_tx_queue *tx = &packets->tx[q];

		while (tx->count) {
			md1_tx_free(packets->dev, &tx->buffers[tx->head]);
			tx->head = (tx->head + 1) % CLDMA_TX_COUNT;
			tx->count--;
			md1_account(packets->telemetry, MD1_TX_CANCELLED);
		}
	}
}

#endif

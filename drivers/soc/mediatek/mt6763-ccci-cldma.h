/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_CLDMA_H
#define __MT6763_CCCI_CLDMA_H

/* 6293 has one downlink ring and four independent uplink rings. */
#define CLDMA_TX_RINGS		4
#define CLDMA_TX_COUNT		256
#define CLDMA_RX_COUNT		512
#define CLDMA_RX_SIZE		3584
#define CLDMA_HWO		BIT(0)
#define CLDMA_IOC		BIT(7)
#define CLDMA_ADDR_MASK		DMA_BIT_MASK(36)

/*
 * The upper nibbles of the two bus addresses share a byte. On transmit
 * that byte precedes the pointers, on receive it follows the byte count.
 */
struct cldma_gpd {
	u8 flags;
	u8 reserved;
	union {
		__le16 capacity;
		struct {
			u8 high;
			u8 interface;
		} tx;
	};
	__le32 next;
	__le32 buffer;
	__le16 length;
	union {
		__le16 sequence;
		struct {
			u8 high;
			u8 reserved;
		} rx;
	};
};

static inline int cldma_prepare_gpd(struct cldma_gpd *gpd, bool receive,
				    dma_addr_t next, dma_addr_t buffer)
{
	u8 high;

	if (!IS_ALIGNED(next, sizeof(*gpd)) || next > CLDMA_ADDR_MASK ||
	    buffer > CLDMA_ADDR_MASK || (receive && buffer > CLDMA_ADDR_MASK - CLDMA_RX_SIZE + 1))
		return -ERANGE;

	high = upper_32_bits(next) << 4 | upper_32_bits(buffer);
	/* Set completion policy but leave hardware ownership clear. */
	*gpd = (struct cldma_gpd) {
		.flags = CLDMA_IOC,
		.next = cpu_to_le32(lower_32_bits(next)),
		.buffer = cpu_to_le32(lower_32_bits(buffer)),
	};
	if (receive) {
		gpd->capacity = cpu_to_le16(CLDMA_RX_SIZE);
		gpd->rx.high = high;
	} else {
		gpd->tx.high = high;
	}
	return 0;
}

#endif

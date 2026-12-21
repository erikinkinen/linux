/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_HS_H
#define __MT6763_CCCI_HS_H

/* 6293 control messages. The AP response follows the MD query in CCIF SRAM. */
#define CCCI_SRAM_SIZE		512
#define CCCI_QUERY_SIZE		240
#define CCCI_V2_SIZE		236
#define CCCI_V21_SIZE		172
#define CCCI_BOOT_CHECK		0x5555ffff
#define CCCI_QUERY_MARK		0x49434343
#define CCCI_REPLY_MARK		0x43434349
#define CCCI_MULTI_MD_MPU	27
#define CCCI_FEATURE_COUNT	64

enum ccci_handshake {
	CCCI_WAIT_HS1,
	CCCI_WAIT_HS2,
	CCCI_HS_DONE,
};

struct ccci_query {
	__le32 data;
	__le32 event;
	__le32 channel;
	__le32 check;
	__le32 head;
	u8 feature[CCCI_FEATURE_COUNT];
	__le32 tail;
	u8 reserved[152];
};

static inline bool ccci_boot_control(const struct ccci_query *q)
{
	/* The high half of the channel word contains the sequence number. */
	return !q->event && !(le32_to_cpu(q->channel) & 0xffff);
}

/*
 * Only negotiate the SRAM envelope here. Reject mandatory runtime
 * features that need a separate record in the AP shared memory pool.
 */
static inline int ccci_hs1(enum ccci_handshake *state, const struct mt6763_ccci_layout *layout,
			   const struct ccci_query *query, size_t length,
			   __le32 *reply, size_t capacity)
{
	u32 base = layout->shared_md_addr;
	bool multi = false;
	size_t size;

	if (*state != CCCI_WAIT_HS1 || length != CCCI_QUERY_SIZE ||
	    !ccci_boot_control(query) || le32_to_cpu(query->check) != CCCI_BOOT_CHECK ||
	    le32_to_cpu(query->head) != CCCI_QUERY_MARK ||
	    le32_to_cpu(query->tail) != CCCI_QUERY_MARK)
		return -EPROTO;

	for (unsigned int i = 0; i < CCCI_FEATURE_COUNT; i++) {
		u8 mask = query->feature[i] & 15;
		u8 version = query->feature[i] >> 4;

		if (mask > 4)
			return -EPROTO;
		if (i == CCCI_MULTI_MD_MPU)
			multi = mask == 2 || mask == 4 || (mask == 3 && !version);
		else if (mask == 2)
			return -EOPNOTSUPP;
	}

	size = multi ? CCCI_V21_SIZE : CCCI_V2_SIZE;
	if (capacity < size)
		return -ENOSPC;
	if (layout->shared_size < 62 * SZ_1K || base > U32_MAX - layout->shared_size ||
	    (multi && (!layout->ccb_size || layout->ccb_md_addr > U32_MAX - layout->ccb_size)))
		return -ERANGE;

	memset(reply, 0, size);
	reply[1] = cpu_to_le32(size);
	reply[2] = cpu_to_le32(1);
	reply[3] = cpu_to_le32(CCCI_BOOT_CHECK);
	reply[4] = cpu_to_le32(CCCI_REPLY_MARK);
	/* AP feature 1 advertises runtime protocol version 1. */
	reply[5] = cpu_to_le32(0x1000);
	reply[21] = cpu_to_le32(multi ? 2 : 1);
	reply[22] = cpu_to_le32(base + 58 * SZ_1K);
	reply[23] = cpu_to_le32(2 * SZ_1K);
	reply[24] = cpu_to_le32(base + 60 * SZ_1K);
	reply[25] = cpu_to_le32(2 * SZ_1K);
	reply[26] = cpu_to_le32(base);
	reply[27] = cpu_to_le32(layout->shared_size);
	if (multi) {
		reply[28] = cpu_to_le32(layout->ccb_md_addr);
		reply[29] = cpu_to_le32(layout->ccb_size);
		reply[42] = cpu_to_le32(CCCI_REPLY_MARK);
	} else {
		reply[28] = cpu_to_le32(CCCI_REPLY_MARK);
	}

	*state = CCCI_WAIT_HS2;
	return size;
}

static inline int ccci_hs2(enum ccci_handshake *state, const struct ccci_query *packet,
			   size_t length)
{
	if (*state != CCCI_WAIT_HS2 || length != CCCI_HEADER_SIZE ||
	    !ccci_boot_control(packet) || le32_to_cpu(packet->check) == CCCI_BOOT_CHECK)
		return -EPROTO;

	*state = CCCI_HS_DONE;
	return 0;
}

#endif

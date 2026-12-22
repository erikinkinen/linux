/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_CCCI_RUNTIME_H
#define __MT6763_CCCI_RUNTIME_H

/* The AP and modem each have a 2 KiB runtime area in bank 4. */
#define CCCI_RUNTIME_SIZE	(2 * SZ_1K)
#define CCCI_FEATURE_COUNT	64
#define CCCI_AUDIO_OFFSET	(108 * SZ_1K)
#define CCCI_AUDIO_SIZE		(CCCI_DATA_OFFSET - CCCI_AUDIO_OFFSET)

enum ccci_feature_id {
	CCCI_BOOT_INFO = 0,
	CCCI_EXCEPTION_MEMORY = 1,
	CCCI_CCIF_MEMORY = 2,
	CCCI_CCISM_MEMORY = 14,
	CCCI_CCMNI_MTU = 20,
	CCCI_AUDIO_MEMORY = 26,
	CCCI_MULTI_MD_MPU = 27,
	CCCI_CCISM_EXP_MEMORY = 28,
};

enum ccci_support {
	CCCI_ABSENT,
	CCCI_UNSUPPORTED,
	CCCI_REQUIRED,
	CCCI_OPTIONAL,
	CCCI_COMPATIBLE,
};

struct ccci_runtime {
	__le32 data[CCCI_RUNTIME_SIZE / sizeof(__le32)];
	unsigned int used;
	bool multi;
};

/*
 * All supported payloads are version zero. A feature record consists of
 * the ID, version/support byte, two reserved bytes and a byte count,
 * followed by at most four little-endian words. Addresses use the modem bus view.
 */
static inline int ccci_feature_data(const struct mt6763_ccci_layout *layout,
				    unsigned int id, __le32 *data)
{
	u32 start, end;

	switch (id) {
	case CCCI_BOOT_INFO:
		/* Control RX, normal boot, idle logging, no attributes. */
		return 4;
	case CCCI_EXCEPTION_MEMORY:
		start = 0;
		end = 64 * SZ_1K;
		break;
	case CCCI_CCISM_MEMORY:
		/* The SCP window is separate from the MCU's CCIF queues. */
		start = 64 * SZ_1K;
		end = 96 * SZ_1K;
		break;
	case CCCI_CCIF_MEMORY:
		start = CCCI_DATA_OFFSET;
		/* 704 KiB of payloads and eight 40-byte ring control records. */
		end = start + 704 * SZ_1K + 8 * 40;
		break;
	case CCCI_CCISM_EXP_MEMORY:
		start = CCCI_FAULT_OFFSET;
		end = CCCI_FAULT_END;
		break;
	case CCCI_AUDIO_MEMORY:
		start = CCCI_AUDIO_OFFSET;
		end = CCCI_DATA_OFFSET;
		break;
	case CCCI_CCMNI_MTU:
		data[0] = cpu_to_le32(CLDMA_RX_SIZE - CCCI_HEADER_SIZE);
		return 1;
	case CCCI_MULTI_MD_MPU:
		return 0;
	default:
		return -EOPNOTSUPP;
	}

	if (end > layout->shared_size || layout->shared_md_addr > U32_MAX - end)
		return -ERANGE;

	data[0] = cpu_to_le32(layout->shared_md_addr + start);
	data[1] = cpu_to_le32(end - start);
	return 2;
}

/*
 * Optional features require a version match. Backward compatible requests
 * can use version zero. MULTI_MD_MPU is a flag without a versioned payload.
 */
static inline int ccci_negotiate(const struct mt6763_ccci_layout *layout,
				 unsigned int id, u8 request, u8 *support, __le32 *data)
{
	u8 mask = request & 15, version = request >> 4;
	int words;

	if (mask > CCCI_COMPATIBLE)
		return -EPROTO;

	*support = CCCI_UNSUPPORTED;
	if (mask == CCCI_ABSENT) {
		*support = request;
		return 0;
	}
	if (mask == CCCI_UNSUPPORTED || (mask == CCCI_OPTIONAL && version))
		return 0;
	if (mask == CCCI_REQUIRED && version && id != CCCI_MULTI_MD_MPU)
		return -EOPNOTSUPP;

	words = ccci_feature_data(layout, id, data);
	if (words == -EOPNOTSUPP && mask != CCCI_REQUIRED)
		return 0;
	if (words < 0)
		return words;

	*support = mask == CCCI_REQUIRED ? request : CCCI_REQUIRED;
	return words;
}

/* Return the number of bytes staged in AP memory, without publishing it. */
static inline int ccci_runtime_prepare(struct ccci_runtime *rt,
				       const struct mt6763_ccci_layout *layout,
				       const u8 *features, bool *multi)
{
	unsigned int pos = 0;

	memset(rt, 0, sizeof(*rt));
	for (unsigned int i = 0; i < CCCI_FEATURE_COUNT; i++) {
		__le32 data[4] = {};
		u8 support;
		int words;

		words = ccci_negotiate(layout, i, features[i], &support, data);
		if (words < 0)
			return words;
		if (pos + 2 + words > ARRAY_SIZE(rt->data))
			return -ENOSPC;
		if (i == CCCI_MULTI_MD_MPU)
			*multi = (support & 15) == CCCI_REQUIRED;

		rt->data[pos++] = cpu_to_le32(i | (support << 8));
		rt->data[pos++] = cpu_to_le32(words * sizeof(*data));
		memcpy(&rt->data[pos], data, words * sizeof(*data));
		pos += words;
	}

	return pos * sizeof(*rt->data);
}

#endif

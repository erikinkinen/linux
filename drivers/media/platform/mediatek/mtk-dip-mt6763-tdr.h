/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6763 DIP tile descriptors for IMGI to IMG3O, packed YUYV output. */

#ifndef MTK_DIP_MT6763_TDR_H
#define MTK_DIP_MT6763_TDR_H

#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>
#include <asm/byteorder.h>

/* Consecutive payloads, with no gaps between tile descriptors. */
#define MT6763_DIP_TDR_WORDS		15U
#define MT6763_DIP_TDR_YUYV_WORDS	11U
#define MT6763_DIP_TDR_MAX_TILES	7U
#define MT6763_DIP_TDR_MAX_WORDS	(MT6763_DIP_TDR_MAX_TILES * MT6763_DIP_TDR_WORDS)

/*
 * RAW10 demosaic needs six pixels on the left and four on the right
 * of each output stripe. The input window is 64 to 708 pixels wide.
 * Packed YUYV bypasses demosaic and uses one full-width tile.
 */
#define DIP_TDR_RAW_MIN_WIDTH		64U
#define DIP_TDR_RAW_MAX_WIDTH		708U
#define DIP_TDR_RAW_LEFT		6U
#define DIP_TDR_RAW_RIGHT		4U
#define DIP_TDR_RAW_OVERLAP		(DIP_TDR_RAW_LEFT + DIP_TDR_RAW_RIGHT)
#define DIP_TDR_RAW_STEP		(DIP_TDR_RAW_MAX_WIDTH - DIP_TDR_RAW_OVERLAP)

/*
 * Return the number of tile starts to issue, or zero without modifying
 * the buffer if the geometry or capacity is invalid. Dimensions are in
 * pixels, DMA offsets and horizontal size fields in bytes. Both size
 * fields are inclusive. Phase is the hardware pixel ID.
 */
static inline unsigned int mt6763_dip_tdr(__le32 *tdr, unsigned int words,
					 bool raw, unsigned int phase,
					 unsigned int width, unsigned int height)
{
	unsigned int i, tiles = 1;
	unsigned int stride = raw ? MT6763_DIP_TDR_WORDS : MT6763_DIP_TDR_YUYV_WORDS;
	u32 lines;

	if (!tdr || phase > 3 || width < DIP_TDR_RAW_MIN_WIDTH || width > 4608 ||
	    height < 8 || height > 3456 || (width | height) & 1)
		return 0;

	if (raw)
		tiles = DIV_ROUND_UP(width - DIP_TDR_RAW_OVERLAP, DIP_TDR_RAW_STEP);
	if (tiles > MT6763_DIP_TDR_MAX_TILES || words < tiles * stride)
		return 0;

	memset(tdr, 0, tiles * stride * sizeof(*tdr));
	lines = (height - 1) << 16;
	if (!raw) {
		tdr[0] = cpu_to_le32(0x000af02f | phase << 6);
		tdr[1] = cpu_to_le32(0xa0002001);
		tdr[5] = cpu_to_le32(lines | (width * 2 - 1));
		tdr[7] = tdr[5];
		tdr[9] = cpu_to_le32(0xf);
		tdr[10] = tdr[9];
		return 1;
	}

	for (i = 0; i < tiles; i++, tdr += MT6763_DIP_TDR_WORDS) {
		unsigned int x = i * DIP_TDR_RAW_STEP;
		unsigned int start = min(x, width - DIP_TDR_RAW_MIN_WIDTH);
		unsigned int end = min(x + DIP_TDR_RAW_MAX_WIDTH, width);
		unsigned int out = i ? x + DIP_TDR_RAW_LEFT : 0;
		unsigned int out_end = end == width ? end : end - DIP_TDR_RAW_RIGHT;
		unsigned int first_bit = start * 10, end_bit = end * 10;
		unsigned int offset = first_bit / 32 * 4;
		unsigned int size = DIV_ROUND_UP(end_bit, 32) * 4 - offset;
		u32 edges = 0xc | (i ? 0 : 1) | (end == width ? 2 : 0);
		u32 flags = end == width ? 0x20 : 0;

		tdr[0] = cpu_to_le32(0xe0000 | edges << 12 | phase << 6 | flags | edges);
		tdr[1] = cpu_to_le32(0xc3222001);
		tdr[4] = cpu_to_le32(offset);
		tdr[5] = cpu_to_le32(lines | (size - 1));
		tdr[6] = cpu_to_le32(out * 2);
		tdr[7] = cpu_to_le32(lines | ((out_end - out) * 2 - 1));
		/* If the final window was widened, discard the extra pixels. */
		tdr[8] = cpu_to_le32(x - start);
		tdr[9] = cpu_to_le32((end_bit % 32) << 16 | (first_bit % 32));
		tdr[10] = cpu_to_le32(edges);
		tdr[14] = tdr[10];
	}

	return tiles;
}

#endif /* MTK_DIP_MT6763_TDR_H */

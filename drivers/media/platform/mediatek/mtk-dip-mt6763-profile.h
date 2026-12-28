/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6763 DIP command queue for IMGI to IMG3O. */
#ifndef __MTK_DIP_MT6763_PROFILE_H__
#define __MTK_DIP_MT6763_PROFILE_H__

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <asm/byteorder.h>

#include "mtk-dip-mt6763.h"
#include "mtk-dip-mt6763-tdr.h"

#define DIP_IMGI			0x400
#define DIP_IMG3O			0x290
#define DIP_STRIP_WIDTH			640U
#define DIP_STRIP_BORDER		16U
#define DIP_HD_STRIP_WIDTH		(DIP_STRIP_WIDTH + 2 * DIP_STRIP_BORDER)
#define DIP_HD_SLOTS			3
#define DIP_GRBG			2
#define DIP_DESCRIPTORS			90
#define DIP_CQ_NOP			0x04004184
#define DIP_CQ_END			0x1c000000
#define DIP_CQ_SUBSYS			(2U << 29)
#define DIP_CQ_OFFSET			0x2000

struct dip_desc {
	__le32 command;
	__le32 source;
};

/*
 * The hardware interprets each descriptor as an ordered block transfer
 * out of the register shadow. Unused slots must contain a NOP and zero
 * address. No user-provided data is interpreted as a descriptor.
 */
struct dip_profile {
	struct dip_desc cq[DIP_DESCRIPTORS];
	__le32 tdr[MT6763_DIP_TDR_WORDS] __aligned(256);
	__le32 regs[0x1500 / sizeof(__le32)] __aligned(4096);
};

enum dip_path {
	DIP_COMMON,
	DIP_RAW,
	DIP_YUV,
};

struct dip_module {
	u16 reg;
	u16 words;
	u8 slot;
	u8 path;
};

/* Slot order and register block lengths are specific to MT6763. */
static const struct dip_module dip_modules[] = {
	{ 0x004,      7,   0 },        /* Pipeline selects and enables */
	{ 0x050,      4,   1 },        /* Tile controls */
	{ 0x210,      1,   4 },
	{ 0x21c,      1,   5 },
	{ DIP_IMG3O,  7,  10 },
	{ 0x2b8,      1,  11 },
	{ DIP_IMGI,   7,  19 },
	{ 0x780,     19,  32, DIP_RAW },  /* Demosaic */
	{ 0x7f0,      8,  33, DIP_RAW },  /* RGB matrix */
	{ 0x840,     13,  37, DIP_RAW },  /* RGB to YUV */
	{ 0x880,      1,  38 },        /* 4:4:4 to 4:2:2 */
	{ 0xe30,      1,  60, DIP_RAW },  /* Unpack */
	{ 0xea0,      1,  65, DIP_YUV },        /* 4:2:2 to 4:4:4 */
	{ 0x1000,   289,  69, DIP_RAW },  /* Gamma */
};

static inline unsigned int dip_input_bytes(bool raw, unsigned int width)
{
	return raw ? width * 5 / 4 : width * 2;
}

static inline unsigned int dip_input_pitch(bool raw, unsigned int width)
{
	return ALIGN(dip_input_bytes(raw, width), 4);
}

/* Remove the sensor pedestal before demosaic and keep white at 1023. */
static inline void dip_linear_table(u16 *lut, unsigned int black)
{
	unsigned int range = DIP_RAW_MAX - black;
	unsigned int i;

	for (i = 0; i <= black; i++)
		lut[i] = 0;
	for (; i <= DIP_RAW_MAX; i++)
		lut[i] = ((i - black) * DIP_RAW_MAX + range / 2) / range;
}

/* IMGI consumes contiguous little-endian 10-bit samples, four per group. */
static inline void dip_pack_raw10(u8 *out, const u8 *in, unsigned int width,
				  unsigned int height, unsigned int src_width,
				  const u16 *lut, u8 *row)
{
	/*
	 * Imported frames and coherent DMA storage may both be uncached.
	 * Transfer contiguous rows in bulk and pack on the CPU's cached
	 * scratch row. Each group consumes eight bytes before writing five, so
	 * in-place conversion never overwrites an unread sample.
	 */
	unsigned int x, y, pitch = dip_input_pitch(true, width);

	for (y = 0; y < height; y++, out += pitch) {
		const u8 *src = row;
		u8 *p = row;

		memcpy(row, in + y * src_width * 2, width * 2);
		for (x = 0; x < width; x += 4, src += 8, p += 5) {
			u16 a = get_unaligned_le16(src) & 0x3ff;
			u16 b = get_unaligned_le16(src + 2) & 0x3ff;
			u16 c = get_unaligned_le16(src + 4) & 0x3ff;
			u16 d = get_unaligned_le16(src + 6) & 0x3ff;

			if (lut) {
				a = lut[a];
				b = lut[b];
				c = lut[c];
				d = lut[d];
			}
			put_unaligned_le32(a | (b << 10) | (c << 20) | ((u32)d << 30), p);
			p[4] = d >> 2;
		}
		memset(p, 0, pitch - width * 5 / 4);
		memcpy(out, row, pitch);
	}
}

static inline u32 dip_ccm_word(u16 biased, int gain)
{
	int v = (biased - DIP_CCM_BIAS) * gain;

	v = DIV_ROUND_CLOSEST(v, (int)DIP_GAIN_UNITY);
	return clamp(v, -DIP_CCM_BIAS, DIP_CCM_BIAS - 1) & DIP_CCM_MASK;
}

/* MT6763's no-tuning defaults for UDM and G2C. */
static inline void dip_raw_config(__le32 *regs, const struct dip_color *color)
{
	static const u32 udm[] = {
		0x38303060, 0x1430063f, 0x00600600, 0x07ff0100,
		0x02008020, 0x003fffe0, 0x08421000, 0x81028000,
		0x00000050, 0x00000000, 0x145034dc, 0x0034ff55,
		0x00df2064, 0x007fa800, 0x0000000f, 0x00000000,
		0x0000000f, 0x00000000, 0x00000000,
	};
	static const u32 g2c[] = {
		0x012d0099, 0x0000003a, 0x075607aa, 0x00000100,
		0x072a0100, 0x000007d6, 0x0118000e, 0x0074b740,
		0x00000133, 0x079f0a5a, 0x00000000, 0x03f70080,
		0x1ce539ce,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(udm); i++)
		regs[0x780 / 4 + i] = cpu_to_le32(udm[i]);

	/* Combine the signed Q9 color correction with per-input Q8 gains. */
	for (i = 0; i < 3; i++) {
		const u16 *row = color->ccm + 3 * i;
		u32 r = dip_ccm_word(row[0], color->red);
		u32 g = dip_ccm_word(row[1], DIP_GAIN_UNITY);
		u32 b = dip_ccm_word(row[2], color->blue);

		regs[0x7f0 / 4 + 2 * i] = cpu_to_le32(r | (g << 16));
		regs[0x7f4 / 4 + 2 * i] = cpu_to_le32(b);
	}
	regs[0x808 / 4] = cpu_to_le32(9);

	for (i = 0; i < ARRAY_SIZE(g2c); i++)
		regs[0x840 / 4 + i] = cpu_to_le32(g2c[i]);

	/* Keep the same tone response on all three channels. */
	for (i = 0; i < DIP_GAMMA_KNOTS - 1; i++) {
		u32 delta = color->gamma[i + 1] - color->gamma[i];
		u32 v = (delta << 10) | color->gamma[i];

		regs[0x1000 / 4 + i] = cpu_to_le32(v | (v << 16));
		regs[0x1240 / 4 + i] = cpu_to_le32(v);
	}
	regs[0x1480 / 4] = cpu_to_le32(0x7fe);
}

static inline unsigned int dip_build_profile(struct dip_profile *p, u32 shadow,
					     u32 src, u32 dst, bool raw,
					     unsigned int width, unsigned int height,
					     const struct dip_color *color)
{
	unsigned int phase = raw ? DIP_GRBG : 0;
	unsigned int i, tiles;
	__le32 *r = p->regs;

	memset(p, 0, sizeof(*p));
	if (raw && (width > DIP_HD_STRIP_WIDTH || !color || color->red > DIP_GAIN_MAX ||
		    color->blue > DIP_GAIN_MAX || color->black > DIP_BLACK_MAX ||
		    !dip_gamma_valid(color->gamma) || !dip_ccm_valid(color->ccm)))
		return 0;
	tiles = mt6763_dip_tdr(p->tdr, ARRAY_SIZE(p->tdr), raw, phase, width, height);
	if (!tiles || (width & 3))
		return 0;

	for (i = 0; i < DIP_DESCRIPTORS - 1; i++)
		p->cq[i].command = cpu_to_le32(DIP_CQ_NOP);
	p->cq[i].command = cpu_to_le32(DIP_CQ_END);
	for (i = 0; i < ARRAY_SIZE(dip_modules); i++) {
		const struct dip_module *m = &dip_modules[i];
		struct dip_desc *desc = &p->cq[m->slot];
		u32 command;

		if (m->path != DIP_COMMON && m->path != (raw ? DIP_RAW : DIP_YUV))
			continue;

		command = DIP_CQ_SUBSYS | ((m->words - 1) << 16) | (DIP_CQ_OFFSET + m->reg);
		desc->command = cpu_to_le32(command);
		desc->source = cpu_to_le32(shadow + m->reg);
	}

	/* Only the IMGI and IMG3O DMA ports are enabled. */
	r[0x004 / 4] = cpu_to_le32(raw ? 0x18 : 0x14);
	r[0x00c / 4] = cpu_to_le32(raw ? 0xd1 : 0);
	r[0x010 / 4] = cpu_to_le32(BIT(13) | BIT(0));
	r[0x014 / 4] = cpu_to_le32(BIT(31) | (phase << 28) | (raw ? 9 : 0));
	r[0x018 / 4] = cpu_to_le32(raw ? 0x16040 : 0x16050);
	r[0x01c / 4] = cpu_to_le32(0x10);
	r[0x050 / 4] = cpu_to_le32(0xa);
	r[0x058 / 4] = cpu_to_le32(raw ? 0x08182002 : 0x2002);
	r[0x05c / 4] = cpu_to_le32(raw ? 0x100 : 0x180);

	r[DIP_IMGI / 4] = cpu_to_le32(src);
	r[(DIP_IMGI + 0x10) / 4] = cpu_to_le32(dip_input_bytes(raw, width) - 1);
	r[(DIP_IMGI + 0x14) / 4] = cpu_to_le32(height - 1);
	r[(DIP_IMGI + 0x18) / 4] = cpu_to_le32((raw ? 0x40010000 : 0x41910000) |
					      dip_input_pitch(raw, width));

	r[DIP_IMG3O / 4] = cpu_to_le32(dst);
	r[(DIP_IMG3O + 0x10) / 4] = cpu_to_le32(width * 2 - 1);
	r[(DIP_IMG3O + 0x14) / 4] = cpu_to_le32(height - 1);
	r[(DIP_IMG3O + 0x18) / 4] = cpu_to_le32(0x01910000 | (width * 2));

	r[0x880 / 4] = cpu_to_le32(0xf0);
	if (raw)
		dip_raw_config(r, color);
	else
		r[0xea0 / 4] = cpu_to_le32(0xf);

	return tiles;
}

#endif

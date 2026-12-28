/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_DIP_MT6763_H__
#define __MTK_DIP_MT6763_H__

#include <linux/types.h>

struct device;

#define DIP_GAIN_UNITY		256U
#define DIP_GAIN_MAX		1023U
#define DIP_BLACK_MAX		255U
#define DIP_GAMMA_KNOTS		145U
#define DIP_RAW_MAX		1023U
#define DIP_CCM_ELEMENTS	9U
#define DIP_CCM_UNITY		512
#define DIP_CCM_BIAS		4096
#define DIP_CCM_MASK		0x1fff

/* A snapshot of the file handle's Bayer controls at OUTPUT QBUF. */
struct dip_color {
	u16 red;
	u16 blue;
	u16 black;
	u16 gamma[DIP_GAMMA_KNOTS];
	u16 ccm[DIP_CCM_ELEMENTS];
};

static inline u16 dip_ccm_identity(unsigned int i)
{
	return DIP_CCM_BIAS + (i % 4 ? 0 : DIP_CCM_UNITY);
}

static inline bool dip_ccm_valid(const u16 *ccm)
{
	unsigned int row, col;

	/* A calibrated matrix preserves neutral gray before white balance. */
	for (row = 0; row < 3; row++) {
		int sum = 0;

		for (col = 0; col < 3; col++) {
			u16 v = ccm[row * 3 + col];

			if (v > DIP_CCM_MASK)
				return false;
			sum += v - DIP_CCM_BIAS;
		}
		if (sum != DIP_CCM_UNITY)
			return false;
	}
	return true;
}

static inline u16 dip_gamma_x(unsigned int i)
{
	if (i < 64)
		return i * 2;
	if (i < 96)
		return 128 + (i - 64) * 4;
	if (i < 128)
		return 256 + (i - 96) * 8;
	if (i < 144)
		return 512 + (i - 128) * 32;
	return DIP_RAW_MAX;
}

static inline bool dip_gamma_valid(const u16 *gamma)
{
	unsigned int i;

	/* Each 16-bit GGM entry contains a 10-bit base and a 6-bit delta. */
	if (gamma[0] || gamma[DIP_GAMMA_KNOTS - 1] != DIP_RAW_MAX)
		return false;
	for (i = 1; i < DIP_GAMMA_KNOTS; i++)
		if (gamma[i] < gamma[i - 1] || gamma[i] - gamma[i - 1] > 63)
			return false;
	return true;
}

/*
 * Process a single packed YUYV or unpacked GRBG10 frame into packed YUYV.
 * The caller owns width * height * 2 bytes at each address until return.
 */
int mt6763_dip_process(struct device *dev, const void *src, void *dst,
		       u32 fourcc, unsigned int width, unsigned int height,
		       const struct dip_color *color);
void mt6763_dip_release_staging(struct device *dev);

#endif

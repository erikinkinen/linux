/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_ISP_MT6763_STATS_H__
#define __MTK_ISP_MT6763_STATS_H__

/*
 * MT6763 CAM_A single-pipe statistics. No secondary TG, command queue,
 * FBC, frame header, pixel histograms or extended AF records.
 */
#define CAM_STATS_EN		(BIT(23) | BIT(19) | BIT(18) | BIT(17)) /* RCP, AA, SGG1, AF */
#define CAM_STATS_DMA		(BIT(5) | BIT(3)) /* AAO, AFO */
#define CAM_STATS_DONE		(BIT(7) | BIT(5))
#define CAM_STATS_COLS		16
#define CAM_STATS_ROWS		16
#define CAM_STATS_AAO_SIZE	(CAM_STATS_COLS * CAM_STATS_ROWS * 5)
#define CAM_STATS_AAO_MAX	(CAM_STATS_AAO_SIZE * 3 * 3)
#define CAM_STATS_AFO_PITCH	(CAM_STATS_COLS * 16)
#define CAM_STATS_AFO_SIZE	(CAM_STATS_AFO_PITCH * CAM_STATS_ROWS)

#define ST_CTL_DMA_EN		0x008
#define ST_FBC_AFO_CTL1		0x130
#define ST_FBC_AAO_CTL1		0x138
#define ST_AAO_BASE_ADDR	0x280
#define ST_AAO_OFST_ADDR	0x288
#define ST_AAO_XSIZE		0x290
#define ST_AAO_YSIZE		0x294
#define ST_AAO_STRIDE		0x298
#define ST_AAO_CON		0x29c
#define ST_AAO_CON2		0x2a0
#define ST_AAO_CON3		0x2a4
#define ST_AFO_BASE_ADDR	0x2b0
#define ST_AFO_OFST_ADDR	0x2b8
#define ST_AFO_XSIZE		0x2c0
#define ST_AFO_YSIZE		0x2c4
#define ST_AFO_STRIDE		0x2c8
#define ST_AFO_CON		0x2cc
#define ST_AFO_CON2		0x2d0
#define ST_AFO_CON3		0x2d4
#define ST_AAO_ERR_STAT		0x44c
#define ST_AFO_ERR_STAT		0x450
#define ST_TG_SEN_MODE		0x500
#define ST_TG_VF_CON		0x504
#define ST_AF_CON		0x800
#define ST_AF_TH_0		0x804
#define ST_AF_TH_1		0x808
#define ST_AF_FLT_1		0x80c
#define ST_AF_FLT_2		0x810
#define ST_AF_FLT_3		0x814
#define ST_AF_FLT_4		0x818
#define ST_AF_FLT_5		0x81c
#define ST_AF_FLT_6		0x820
#define ST_AF_FLT_7		0x824
#define ST_AF_FLT_8		0x828
#define ST_AF_SIZE		0x830
#define ST_AF_VLD		0x834
#define ST_AF_BLK_0		0x838
#define ST_AF_BLK_1		0x83c
#define ST_AF_TH_2		0x840
#define ST_RCP_CROP_CON1	0x8f0
#define ST_RCP_CROP_CON2	0x8f4
#define ST_SGG1_PGN		0x900
#define ST_SGG1_GMRC_1		0x904
#define ST_SGG1_GMRC_2		0x908
#define ST_AWB_WIN_ORG		0x920
#define ST_AWB_WIN_SIZE		0x924
#define ST_AWB_WIN_PIT		0x928
#define ST_AWB_WIN_NUM		0x92c
#define ST_AWB_GAIN1_0		0x930
#define ST_AWB_GAIN1_1		0x934
#define ST_AWB_LMT1_0		0x938
#define ST_AWB_LMT1_1		0x93c
#define ST_AWB_LOW_THR		0x940
#define ST_AWB_HI_THR		0x944
#define ST_AWB_PIXEL_CNT0	0x948
#define ST_AWB_PIXEL_CNT1	0x94c
#define ST_AWB_PIXEL_CNT2	0x950
#define ST_AE_GAIN2_0		0x9e0
#define ST_AE_GAIN2_1		0x9e4
#define ST_AE_PIX_HST_CTL	0xa10
#define ST_AE_STAT_EN		0xa3c
#define ST_DMA_FRAME_HEADER_EN	0xe00
#define ST_AAO_FH_BASE_ADDR	0xe0c
#define ST_AFO_FH_BASE_ADDR	0xe10

struct cam_stats_reg {
	u32 offset;
	u32 value;
};

/*
 * The green sum wraps at 24 bits. At saturation each cell must have
 * at most 4096 green sites. Keep densely tiled windows and preserve
 * the 16x16 userspace grid by combining adjacent cells.
 */
static inline u32 cam_stats_scale(u32 width)
{
	return width == 4608 ? 3 : width == 1920 ? 1 : 2;
}

static inline void cam_stats_compact(const u8 *src, u8 *dst, u32 scale)
{
	u32 cols = CAM_STATS_COLS * scale;
	u32 n = scale * scale;
	u32 y, x;

	/* Each row contains an array of RGB + class words, then AE bytes. */
	for (y = 0; y < CAM_STATS_ROWS; y++) {
		for (x = 0; x < CAM_STATS_COLS; x++) {
			u32 sum[4] = {};
			u32 dy, dx, c;

			for (dy = 0; dy < scale; dy++) {
				const u8 *row = src + dy * cols * 5;

				for (dx = 0; dx < scale; dx++) {
					u32 col = x * scale + dx;

					for (c = 0; c < 3; c++)
						sum[c] += row[4 * col + c];
					sum[3] += row[4 * cols + col];
				}
			}
			for (c = 0; c < 3; c++)
				dst[4 * x + c] = (sum[c] + n / 2) / n;
			/* The class is categorical. Keep the top-left assignment. */
			dst[4 * x + 3] = src[4 * x * scale + 3];
			dst[4 * CAM_STATS_COLS + x] = (sum[3] + n / 2) / n;
		}
		src += scale * cols * 5;
		dst += CAM_STATS_COLS * 5;
	}
}

static int cam_stats_write(void __iomem *base, const struct cam_stats_reg *regs, u32 count)
{
	u32 i;

	for (i = 0; i < count; i++)
		writel(regs[i].value, base + regs[i].offset);
	for (i = 0; i < count; i++)
		if (readl(base + regs[i].offset) != regs[i].value)
			return -EIO;

	return 0;
}

/* The caller owns the payloads and their guards and arms DMA only on success. */
static int cam_stats_setup(void __iomem *base, u32 width, u32 height, u32 aao, u32 afo)
{
	u32 scale = cam_stats_scale(width);
	u32 cols = CAM_STATS_COLS * scale, rows = CAM_STATS_ROWS * scale;
	u32 cw = (width / cols) & ~1U;
	u32 ch = (height / rows) & ~1U;
	u32 x = (width - cw * cols) / 2;
	u32 y = (height - ch * rows) / 2;
	u32 bytes = CAM_STATS_AAO_SIZE * scale * scale;
	u32 inv;
	int ret;

	if (!((width == 1920 && height == 1080) ||
	      (width == 2304 && height == 1728) ||
	      (width == 2328 && height == 1752) ||
	      (width == 4608 && height == 3456)))
		return -EINVAL;
	if (!aao || !afo || aao == afo || !IS_ALIGNED(aao, PAGE_SIZE) ||
	    !IS_ALIGNED(afo, PAGE_SIZE))
		return -EINVAL;
	if (cw * ch > 8192 || bytes > CAM_STATS_AAO_MAX ||
	    (aao < afo && afo - aao < bytes + PAGE_SIZE) ||
	    (afo < aao && aao - afo < CAM_STATS_AFO_SIZE + PAGE_SIZE))
		return -EINVAL;
	if (readl(base + ST_CTL_DMA_EN) || readl(base + ST_DMA_FRAME_HEADER_EN) ||
	    ((readl(base + ST_TG_SEN_MODE) | readl(base + ST_TG_VF_CON)) & BIT(0)) ||
	    ((readl(base + ST_FBC_AAO_CTL1) | readl(base + ST_FBC_AFO_CTL1)) & BIT(15)))
		return -EBUSY;

	/* Q24 reciprocals for one red, two green and one blue per Bayer tile. */
	inv = BIT(24) / (cw * ch);
	{
		const struct cam_stats_reg aa[] = {
			{ ST_AWB_WIN_ORG, y << 16 | x },
			{ ST_AWB_WIN_SIZE, ch << 16 | cw },
			{ ST_AWB_WIN_PIT, ch << 16 | cw },
			{ ST_AWB_WIN_NUM, rows << 16 | cols },
			{ ST_AWB_GAIN1_0, 0x02000200 },
			{ ST_AWB_GAIN1_1, 0x0200 },
			{ ST_AWB_LMT1_0, 0x0fff0fff },
			{ ST_AWB_LMT1_1, 0x0fff },
			{ ST_AWB_LOW_THR, 0 },
			{ ST_AWB_HI_THR, 0xffffff },
			{ ST_AWB_PIXEL_CNT0, inv * 4 },
			{ ST_AWB_PIXEL_CNT1, inv * 2 },
			{ ST_AWB_PIXEL_CNT2, inv * 4 },
			{ ST_AE_GAIN2_0, 0x02000200 },
			{ ST_AE_GAIN2_1, 0x0200 },
			{ ST_AE_PIX_HST_CTL, 0 },
			{ ST_AE_STAT_EN, 0 },
		};

		ret = cam_stats_write(base, aa, ARRAY_SIZE(aa));
		if (ret)
			return ret;
	}

	/*
	 * Fixed, centred 1280x1024 AF region. The width of an individual
	 * focus cell must fit in 8 bits even on the full-resolution mode.
	 * Use the board's normal AF filters and SGG1 curve, no SGG5.
	 */
	{
		const struct cam_stats_reg af[] = {
			{ ST_RCP_CROP_CON1, (width - 1) << 16 },
			{ ST_RCP_CROP_CON2, (height - 1) << 16 },
			{ ST_SGG1_PGN, 0x10 },
			{ ST_SGG1_GMRC_1, 0x3e2b1d14 },
			{ ST_SGG1_GMRC_2, 0x00b47e58 },
			{ ST_AF_CON, 0x00301731 },
			{ ST_AF_TH_0, 0x00010001 },
			{ ST_AF_TH_1, 0xf0f0f001 },
			{ ST_AF_TH_2, 0xffffffff },
			{ ST_AF_FLT_1, 0x242b240f },
			{ ST_AF_FLT_2, 0x00020a16 },
			{ ST_AF_FLT_3, 0 },
			{ ST_AF_FLT_4, 0x242b240f },
			{ ST_AF_FLT_5, 0x00020a16 },
			{ ST_AF_FLT_6, 0 },
			{ ST_AF_FLT_7, 0x01000100 },
			{ ST_AF_FLT_8, 0x07000700 },
			{ ST_AF_SIZE, width },
			{ ST_AF_VLD, ((height - 1024) / 2) << 16 | (width - 1280) / 2 },
			{ ST_AF_BLK_0, (64 << 16) | 80 },
			{ ST_AF_BLK_1, (CAM_STATS_ROWS << 16) | CAM_STATS_COLS },
		};

		ret = cam_stats_write(base, af, ARRAY_SIZE(af));
		if (ret)
			return ret;
	}

	{
		const struct cam_stats_reg ports[] = {
			{ ST_AAO_FH_BASE_ADDR, aao - PAGE_SIZE },
			{ ST_AFO_FH_BASE_ADDR, afo - PAGE_SIZE },
			{ ST_AAO_OFST_ADDR, 0 },
			{ ST_AFO_OFST_ADDR, 0 },
			{ ST_AAO_XSIZE, bytes - 1 },
			{ ST_AAO_YSIZE, 0 },
			{ ST_AAO_STRIDE, bytes },
			{ ST_AAO_CON, BIT(31) | 64 },
			{ ST_AAO_CON2, 0x00100010 },
			{ ST_AAO_CON3, 0x00080008 },
			{ ST_AFO_XSIZE, CAM_STATS_AFO_PITCH - 1 },
			{ ST_AFO_YSIZE, CAM_STATS_ROWS - 1 },
			{ ST_AFO_STRIDE, CAM_STATS_AFO_PITCH },
			{ ST_AFO_CON, BIT(31) | 128 },
			{ ST_AFO_CON2, 0x00400040 },
			{ ST_AFO_CON3, 0x002a002a },
			{ ST_AAO_BASE_ADDR, aao },
			{ ST_AFO_BASE_ADDR, afo },
		};

		return cam_stats_write(base, ports, ARRAY_SIZE(ports));
	}
}

static int cam_stats_error(void __iomem *base)
{
	u32 aa = readl(base + ST_AAO_ERR_STAT);
	u32 af = readl(base + ST_AFO_ERR_STAT);

	return ((aa | af) & GENMASK(15, 0)) ? -EIO : 0;
}

static void cam_stats_clear(void __iomem *base)
{
	writel(0, base + ST_AAO_BASE_ADDR);
	writel(0, base + ST_AFO_BASE_ADDR);
	writel(0, base + ST_AAO_FH_BASE_ADDR);
	writel(0, base + ST_AFO_FH_BASE_ADDR);
}

#endif

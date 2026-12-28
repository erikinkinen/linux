/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_ISP_MT6763_RRZO_H__
#define __MTK_ISP_MT6763_RRZO_H__

/* MT6763 CAM_A single-pipe RRZ + RMX, uncompressed full-green Bayer. */
#define CAM_RRZO_EN		(BIT(1) | BIT(10) | BIT(11) | BIT(12))
#define CAM_RRZO_DMA		BIT(2)
#define CAM_RRZO_DONE		BIT(2)
#define CAM_RRZO_FMT(depth)	((depth) == 10 ? BIT(2) : 0)
#define CAM_RRZO_PITCH(w, d)	((w) * 3 * (d) / 16)

#define RR_CTL_DMA_EN		0x008
#define RR_CTL_FMT_SEL		0x00c
#define RR_CTL_SEL		0x010
#define RR_FBC_RRZO_CTL1	0x118
#define RR_RRZO_BASE_ADDR	0x250
#define RR_RRZO_OFST_ADDR	0x258
#define RR_RRZO_XSIZE		0x260
#define RR_RRZO_YSIZE		0x264
#define RR_RRZO_STRIDE		0x268
#define RR_RRZO_CON		0x26c
#define RR_RRZO_CON2		0x270
#define RR_RRZO_CON3		0x274
#define RR_RRZO_CROP		0x278
#define RR_RRZO_ERR_STAT	0x448
#define RR_TG_SEN_MODE		0x500
#define RR_TG_VF_CON		0x504
#define RR_DMX_CTL		0x580
#define RR_DMX_CROP		0x584
#define RR_DMX_VSIZE		0x588
#define RR_RRZ_CTL		0x6e0
#define RR_RRZ_IN_IMG		0x6e4
#define RR_RRZ_OUT_IMG		0x6e8
#define RR_RRZ_HORI_STEP	0x6ec
#define RR_RRZ_VERT_STEP	0x6f0
#define RR_RRZ_HORI_INT_OFST	0x6f4
#define RR_RRZ_HORI_SUB_OFST	0x6f8
#define RR_RRZ_VERT_INT_OFST	0x6fc
#define RR_RRZ_VERT_SUB_OFST	0x700
#define RR_RRZ_MODE_TH		0x704
#define RR_RRZ_MODE_CTL		0x708
#define RR_RMX_CTL		0x740
#define RR_RMX_CROP		0x744
#define RR_RMX_VSIZE		0x748
#define RR_DMA_FRAME_HEADER_EN	0xe00
#define RR_RRZO_FH_BASE_ADDR	0xe08

/* CAM_UNI, shared by CAM_A and CAM_B. Only claim the resizer line buffer. */
#define RR_UNI_TOP_SW_CTL	0x008
#define RR_UNI_TOP_RAWI_TRIG	0x00c
#define RR_UNI_TOP_MOD_EN	0x010
#define RR_UNI_TOP_DMA_EN	0x014
#define RR_UNI_RLB		BIT(29)

/*
 * Caller owns the UNI resource exclusively and has CAM_A stopped.
 * Refuse active UNI functions, RAWI triggers, DMA or a reset in progress.
 * Leave a previously enabled line buffer alone. Never reset shared blocks.
 */
static inline int cam_rrzo_rlb_update(void __iomem *uni, u32 value, u32 *saved)
{
	u32 active, next;

	if (!uni)
		return -ENODEV;

	active = readl(uni + RR_UNI_TOP_MOD_EN);
	if ((active & ~RR_UNI_RLB) || readl(uni + RR_UNI_TOP_DMA_EN) ||
	    (readl(uni + RR_UNI_TOP_RAWI_TRIG) & BIT(0)) ||
	    (readl(uni + RR_UNI_TOP_SW_CTL) & 0x555))
		return -EBUSY;

	next = (active & ~RR_UNI_RLB) | (value & RR_UNI_RLB);
	if (active != next) {
		writel(next, uni + RR_UNI_TOP_MOD_EN);
		if (readl(uni + RR_UNI_TOP_MOD_EN) != next)
			return -EIO;
	}

	if (saved)
		*saved = active;
	return 0;
}

static inline int cam_rrzo_rlb_get(void __iomem *uni, u32 *saved)
{
	return cam_rrzo_rlb_update(uni, RR_UNI_RLB, saved);
}

static inline int cam_rrzo_rlb_put(void __iomem *uni, u32 saved)
{
	return cam_rrzo_rlb_update(uni, saved, NULL);
}

struct cam_rrzo_mode {
	u32 width, height, out_w, out_h;
	u32 ctl, hstep, vstep;
};

/* Full input, no phase shift. Steps are in units of 1/32768 pixel. */
static const struct cam_rrzo_mode cam_rrzo_modes[] = {
	{ 1920, 1080, 1920, 1080, 0x1f1f0003, 0x08000, 0x08000 },
	{ 1920, 1080, 1280,  720, 0x0d0d0003, 0x0c00c, 0x0c016 },
	{ 2304, 1728, 1280,  960, 0x11110003, 0x0e67a, 0x0e681 },
	{ 2328, 1752, 1280,  960, 0x12120003, 0x0e8e1, 0x0e9b5 },
	{ 4608, 3456, 1280,  960, 0x1d1d0003, 0x1cd0f, 0x1cd25 },
};

/*
 * Caller reserves a guard page at either end of the page-rounded payload,
 * sets FMT_SEL and SEL, and enables DMA only after all readbacks pass.
 */
static int cam_rrzo_setup(void __iomem *base, u32 width, u32 height,
			  u32 out_w, u32 out_h, u32 depth, u32 addr)
{
	const struct cam_rrzo_mode *mode;
	u32 pitch, i;

	for (i = 0; i < ARRAY_SIZE(cam_rrzo_modes); i++) {
		mode = &cam_rrzo_modes[i];
		if (width == mode->width && height == mode->height &&
		    out_w == mode->out_w && out_h == mode->out_h)
			break;
	}
	if (i == ARRAY_SIZE(cam_rrzo_modes) || (depth != 8 && depth != 10))
		return -EINVAL;

	pitch = CAM_RRZO_PITCH(out_w, depth);
	if (!addr || !IS_ALIGNED(addr, PAGE_SIZE) ||
	    addr > U32_MAX - pitch * out_h - PAGE_SIZE + 1)
		return -EINVAL;
	if (readl(base + RR_CTL_DMA_EN) || readl(base + RR_DMA_FRAME_HEADER_EN) ||
	    (readl(base + RR_FBC_RRZO_CTL1) & BIT(15)) ||
	    ((readl(base + RR_TG_SEN_MODE) | readl(base + RR_TG_VF_CON)) & BIT(0)))
		return -EBUSY;
	if ((readl(base + RR_CTL_FMT_SEL) & GENMASK(3, 2)) != CAM_RRZO_FMT(depth) ||
	    (readl(base + RR_CTL_SEL) & BIT(24)))
		return -EINVAL;

	{
		const struct {
			u32 offset, value;
		} words[] = {
			{ RR_DMX_CTL, 0x000f01b0 },
			{ RR_DMX_CROP, (width - 1) << 16 },
			{ RR_DMX_VSIZE, height },
			{ RR_RRZ_MODE_CTL, 0 },
			{ RR_RRZ_MODE_TH, 0 },
			{ RR_RRZ_CTL, mode->ctl },
			{ RR_RRZ_IN_IMG, height << 16 | width },
			{ RR_RRZ_OUT_IMG, out_h << 16 | out_w },
			{ RR_RRZ_HORI_STEP, mode->hstep },
			{ RR_RRZ_VERT_STEP, mode->vstep },
			{ RR_RRZ_HORI_INT_OFST, 0 },
			{ RR_RRZ_HORI_SUB_OFST, 0 },
			{ RR_RRZ_VERT_INT_OFST, 0 },
			{ RR_RRZ_VERT_SUB_OFST, 0 },
			{ RR_RMX_CTL, 0x001f0128 },
			{ RR_RMX_CROP, (out_w - 1) << 16 },
			{ RR_RMX_VSIZE, out_h },
			{ RR_RRZO_FH_BASE_ADDR, addr - PAGE_SIZE },
			{ RR_RRZO_OFST_ADDR, 0 },
			{ RR_RRZO_CROP, 0 },
			{ RR_RRZO_XSIZE, pitch - 1 },
			{ RR_RRZO_YSIZE, out_h - 1 },
			{ RR_RRZO_STRIDE, pitch },
			{ RR_RRZO_CON, BIT(31) | 384 },
			{ RR_RRZO_CON2, 0x00c000c0 },
			{ RR_RRZO_CON3, 0x00800080 },
			{ RR_RRZO_BASE_ADDR, addr },
		};

		for (i = 0; i < ARRAY_SIZE(words); i++) {
			writel(words[i].value, base + words[i].offset);
			if (readl(base + words[i].offset) != words[i].value)
				return -EIO;
		}
	}
	return 0;
}

static int cam_rrzo_error(void __iomem *base)
{
	return (readl(base + RR_RRZO_ERR_STAT) & GENMASK(15, 0)) ? -EIO : 0;
}

static void cam_rrzo_clear(void __iomem *base)
{
	writel(0, base + RR_RRZO_BASE_ADDR);
	writel(0, base + RR_RRZO_FH_BASE_ADDR);
}

/*
 * In each pair of output pixels the resizer produces both green samples
 * and one red (even line) or blue (odd line). Retain the green at its
 * Bayer site to supply the same GRBG10 layout as IMGO. For the verified
 * GRBG sensor phase the FG10 triplets are G0 R1 G1 and B0 G0 G1.
 */
#define RR_CHUNK_PIXELS		256

static inline u64 cam_rrzo_unpack_four(u64 value, u32 odd)
{
	/* Align the two 30-bit groups on 32-bit boundaries. */
	u64 pairs = (u32)value | ((value << 2) & 0xffffffff00000000ULL);
	u64 first = pairs & 0x000003ff000003ffULL;

	if (odd)
		return first | ((pairs & 0x3ff000003ff00000ULL) >> 4);

	return first | ((pairs & 0x000ffc00000ffc00ULL) << 6);
}

static inline void cam_rrzo_unpack_row(const u8 *src, u8 *dst, u32 width, u32 odd)
{
	u8 packed[CAM_RRZO_PITCH(RR_CHUNK_PIXELS, 10)];
	u32 x, i;

	for (x = 0; x < width; x += RR_CHUNK_PIXELS) {
		u32 count = width - x;
		const u8 *p = packed;

		if (count > RR_CHUNK_PIXELS)
			count = RR_CHUNK_PIXELS;

		/* Cache 15 bytes per eight pixels, including a partial final chunk. */
		memcpy(packed, src, CAM_RRZO_PITCH(count, 10));
		src += CAM_RRZO_PITCH(count, 10);
		for (i = 0; i < count; i += 8, p += 15) {
			u64 lo = get_unaligned_le64(p);
			u64 hi = get_unaligned_le64(p + 7) >> 4;

			/* Two 60-bit groups share the byte at p[7]. */
			put_unaligned_le64(cam_rrzo_unpack_four(lo, odd), dst);
			put_unaligned_le64(cam_rrzo_unpack_four(hi, odd), dst + 8);
			dst += 16;
		}
	}
}

static inline void cam_rrzo_unpack(const u8 *src, void *dst, u32 width, u32 height)
{
	u32 pitch = CAM_RRZO_PITCH(width, 10);
	u32 y;

	for (y = 0; y < height; y += 2) {
		cam_rrzo_unpack_row(src, dst, width, 0);
		cam_rrzo_unpack_row(src + pitch, dst + width * 2, width, 1);
		src += 2 * pitch;
		dst += 4 * width;
	}
}

#endif

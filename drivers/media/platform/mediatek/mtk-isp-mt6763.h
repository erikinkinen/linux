/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_ISP_MT6763_H__
#define __MTK_ISP_MT6763_H__

#include <linux/types.h>

struct device;

#define MT6763_AAO_BYTES	(16 * 16 * 5)
#define MT6763_AFO_BYTES	(16 * 16 * 16)
#define MT6763_STATS_BYTES	(MT6763_AAO_BYTES + MT6763_AFO_BYTES)

/*
 * One private IMGO or RRZO frame and its optional statistics. The pointers remain
 * valid only for the duration of the synchronous deliver callback.
 */
struct mt6763_isp_frame {
	const u8 *pixels;
	const u8 *aao;
	const u8 *afo;
	u64 timestamp;
	void (*unpack)(const u8 *pixels, void *dst, u32 width, u32 height);
};

/* Only sof runs in hard IRQ context. more tests the queue behind its head. */
struct mt6763_isp_job {
	void *priv;
	u32 sequence;
	u32 output_width;
	u32 output_height;
	bool statistics;
	void (*sof)(void *priv, u32 sequence);
	bool (*more)(void *priv);
	int (*deliver)(void *priv, const struct mt6763_isp_frame *frame);
};

/*
 * SENINF looks up these operations under the device lock. For capture it
 * takes stream_lock before dropping that lock. Removal drains stream_lock
 * before releasing the driver and its private mappings.
 */
struct mt6763_isp_ops {
	int (*format)(u32 width, u32 height, u32 *pixelformat, u32 *stride);
	int (*capture)(struct device *dev, u32 width, u32 height,
		       u32 pixelformat, u32 stride, const struct mt6763_isp_job *job);
	bool statistics;
	struct mutex *stream_lock;
	bool resize;
};

/* Preserve the entire sensor field for each supported preview aspect. */
static inline u32 mt6763_isp_scaled_height(u32 width, u32 height)
{
	if (width == 1920 && height == 1080)
		return 720;
	if ((width == 2304 && height == 1728) || (width == 2328 && height == 1752))
		return 960;
	return 0;
}

#endif

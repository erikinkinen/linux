/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_VDEC_H__
#define __MT6763_VDEC_H__

#include <linux/atomic.h>
#include <linux/interrupt.h>
#include <linux/sizes.h>
#include <linux/wait.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#define MT6763_VGA_WIDTH	640
#define MT6763_VGA_HEIGHT	480
#define MT6763_MAX_REFS		4
#define MT6763_MAX_SLICE	SZ_256K
#define MT6763_MM21_HEIGHT(h)	ALIGN((h), 32)

/* One immutable set of format limits and DMA offsets per device. */
struct mt6763_geometry {
	u32 max_width;
	u32 max_height;
	u32 height_step;
	u32 work_size;
	u32 mv_size;
	u32 ref_offset;
	u32 out_offset;
	u32 ref_mv_offset;
};

const struct mt6763_geometry *mt6763_h264_geometry(bool extended);

struct mt6763_vdec {
	struct device *dev;
	struct video_device video;
	struct v4l2_device v4l2;
	struct media_device media;
	const struct mt6763_geometry *geometry;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock; /* Serializes the two queues and format changes. */
	struct work_struct work;
	struct clk *clk;
	struct mux_state *mux;
	void __iomem *regs;
	int irq;
	atomic_t irq_armed; /* One disable per enable, by worker or handler. */
	wait_queue_head_t picture_wait;
	bool picture_done;
	/* The first reference already has space in the main mapping. */
	struct {
		u8 *cpu;
		dma_addr_t dma;
	} extra[MT6763_MAX_REFS - 1];
	u8 *workbuf;
	struct sg_table *work_sgt;
	dma_addr_t dma;
	bool broken;
};

struct mt6763_ctx {
	struct v4l2_fh fh;
	struct mt6763_vdec *vdec;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *sps;
	struct v4l2_ctrl *pps;
	struct v4l2_ctrl *decode;
	struct v4l2_pix_format_mplane src_fmt;
	struct v4l2_pix_format_mplane dst_fmt;
	u32 sequence[2];
};

void *mt6763_vdec_mv(struct vb2_buffer *vb, bool write);
int mt6763_vdec_extra(struct mt6763_vdec *vdec, unsigned int slot, u8 **cpu, u32 *dma);
irqreturn_t mt6763_h264_irq(int irq, void *data);
int mt6763_h264_run(struct mt6763_ctx *ctx, struct vb2_buffer *src, struct vb2_buffer *dst);

#endif

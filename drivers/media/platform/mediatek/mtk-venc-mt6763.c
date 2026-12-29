// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 H.264 encoder */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mux/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/rational.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include <dt-bindings/memory/mtk-memory-port.h>

#define VENC_NAME		"mtk-venc-mt6763"
#define VENC_MIN_WIDTH		128U
#define VENC_MIN_HEIGHT		96U
#define VENC_MAX_WIDTH		(extended_geometry ? 1920U : 640U)
#define VENC_MAX_HEIGHT		(extended_geometry ? 1080U : 480U)
#define VENC_STEP		(extended_geometry ? 2U : 16U)
#define VENC_DEFAULT_FPS	30U
#define VENC_MIN_QP		8
#define VENC_MAX_QP		51
#define VENC_MAX_GOP		300
#define VENC_LEVEL		(extended_geometry ? 40U : 30U)

#define AVC_MODE		0x00
#define AVC_SEQUENCE		0x04
#define AVC_SEARCH		0x08
#define AVC_PREDICTION		0x0c
#define AVC_PICTURE		0x10
#define AVC_PICTURE_BASE	0x108400
#define AVC_PICTURE_IDR		0x3006
#define AVC_PREV_P		BIT(8)
#define AVC_IDR_PIC_ID		BIT(3)
#define AVC_FRAME_NUM		0x14
#define AVC_POC			0x18
#define AVC_SLICE		0x1c
#define AVC_SIZE		0x24
#define AVC_PITCH		0x28
#define AVC_PROFILE		0x30
#define AVC_CABAC		BIT(31)
#define AVC_HIGH_PROFILE	BIT(30)
#define AVC_TRANSFORM_8X8	BIT(21)
#define AVC_RC_CTRL		0x48
#define AVC_RC_RATE		0x4c
#define AVC_QP_LIMITS		0x50
#define AVC_RC_CONFIG		0x54
#define AVC_START		0x58
#define AVC_STATUS		0x5c
#define AVC_ACK			0x60
#define AVC_BASE		0x64
#define AVC_BOUNDS		0x68
#define AVC_INPUT_Y		0x6c
#define AVC_INPUT_C		0x70
#define AVC_WORK(n)		(0x74 + (n) * 4)
#define AVC_INPUT_V		0x94
#define AVC_BYTES		0x98
#define AVC_IRQ_ENABLE		0xa4
#define AVC_RESET_N		0xa8
#define AVC_PAUSE		0xac
#define AVC_FRAME		BIT(2)
#define AVC_PAUSED		BIT(4)
#define AVC_EVENTS		GENMASK(5, 0)

/*
 * The encoder uses 16-byte address units and 128-byte capacity units.
 * Keep the bitstream, input, and two sets of reconstructed Y, UV and
 * motion vectors in separate slots in a single private DMA allocation.
 */
#define VENC_SLOTS		8
#define VENC_GUARD		0xa5

static bool extended_geometry = true;
module_param(extended_geometry, bool, 0444);
MODULE_PARM_DESC(extended_geometry, "Allow even H.264 sizes through 1920x1080");

/* Preserve the VGA layout. Every slot fits a padded NV12 picture and a guard. */
static u32 venc_slot_size(u32 width, u32 height)
{
	u32 luma = ALIGN(width, 16) * ALIGN(height, 16);

	return max_t(u32, SZ_512K, ALIGN(luma * 3 / 2 + SZ_4K, SZ_64K));
}

/* Snapshot the controls for each OUTPUT buffer at QBUF, including buttons. */
struct venc_params {
	struct v4l2_fract interval;
	u32 gop;
	u32 bitrate;
	u32 i_qp;
	u32 p_qp;
	bool rc;
	bool force_idr;
};

struct venc_buffer {
	struct v4l2_m2m_buffer m2m;
	struct venc_params params;
};

struct venc_frame {
	struct v4l2_fract interval;
	u64 job;
	u32 num;
	u32 gop;
	u32 qp;
	bool idr_id;
	s32 target;
	s32 debt;
};

struct venc_dev {
	struct device *dev;
	struct clk *clk;
	struct mux_state *mux;
	void __iomem *regs;
	int irq;
	u32 status;
	struct completion done;
	u8 *workbuf;
	dma_addr_t dma;
	bool broken;
	u64 job;

	struct mutex lock; /* Serializes ioctls, queue release and suspend. */
	struct mutex drain_lock; /* Serializes commands with job completion. */
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct work_struct work;
};

struct venc_ctx {
	struct v4l2_fh fh;
	struct venc_dev *venc;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_pix_format src;
	struct v4l2_pix_format dst;
	u32 sequence[2];
	struct v4l2_fract interval;
	struct venc_params pending;
	struct venc_frame frame;
};

static const struct v4l2_event venc_eos = { .type = V4L2_EVENT_EOS };

static struct venc_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct venc_ctx, fh);
}

struct venc_rbsp {
	u8 data[24];
	unsigned int len;
};

static void venc_put_bits(struct venc_rbsp *rbsp, unsigned int len, u32 bits)
{
	while (len--) {
		if (bits & BIT(len))
			rbsp->data[rbsp->len / 8] |= BIT(7 - rbsp->len % 8);
		rbsp->len++;
	}
}

static void venc_put_ue(struct venc_rbsp *rbsp, u32 value)
{
	venc_put_bits(rbsp, 2 * fls(value + 1) - 1, value + 1);
}

/*
 * VENC produces Annex B slices, but no parameter sets. Emit a
 * High profile SPS and PPS before every independently usable
 * picture. At most 148 bits follow level_idc including the crop offsets.
 */
static unsigned int venc_headers(u8 *out, u32 width, u32 height,
				 struct v4l2_fract interval)
{
	const u8 sps[] = { 0, 0, 0, 1, 0x67, 100, 0, VENC_LEVEL };
	/* PPS 0, CABAC, initial QP 26, deblocking control and 8x8 transform. */
	static const u8 pps[] = { 0, 0, 0, 1, 0x68, 0xea, 0x43, 0xcb };
	u32 cols = DIV_ROUND_UP(width, 16);
	u32 rows = DIV_ROUND_UP(height, 16);
	u32 right = (cols * 16 - width) / 2;
	u32 bottom = (rows * 16 - height) / 2;
	unsigned int i, len = sizeof(sps);
	struct venc_rbsp rbsp = {};

	/* SPS 0, 16-bit frame number and type 0 POC, one reference, no gaps. */
	venc_put_bits(&rbsp, 27, 0x560d8d4);
	venc_put_ue(&rbsp, cols - 1);
	venc_put_ue(&rbsp, rows - 1);
	/* Progressive 4:2:0 crops in units of two pixels on each axis. */
	venc_put_bits(&rbsp, 2, 3);
	venc_put_bits(&rbsp, 1, right || bottom);
	if (right || bottom) {
		venc_put_ue(&rbsp, 0);
		venc_put_ue(&rbsp, right);
		venc_put_ue(&rbsp, 0);
		venc_put_ue(&rbsp, bottom);
	}
	/* Timing-only VUI. */
	venc_put_bits(&rbsp, 6, 0x21);
	venc_put_bits(&rbsp, 32, interval.numerator);
	venc_put_bits(&rbsp, 32, 2 * interval.denominator);
	/* Fixed frame rate, no HRD, picture structure or restrictions, stop bit. */
	venc_put_bits(&rbsp, 6, 0x21);

	memcpy(out, sps, sizeof(sps));
	for (i = 0; i < DIV_ROUND_UP(rbsp.len, 8); i++) {
		/* Escape start code emulation in the timing fields. */
		if (!out[len - 2] && !out[len - 1] && rbsp.data[i] < 4)
			out[len++] = 3;
		out[len++] = rbsp.data[i];
	}
	memcpy(out + len, pps, sizeof(pps));
	return len + sizeof(pps);
}

static void venc_reset(void __iomem *base)
{
	/* Drain the posted writes on each edge. RESET_N reads back zero. */
	writel(0, base + AVC_RESET_N);
	writel(0, base + AVC_RESET_N);
	readl(base + AVC_RESET_N);
	writel(0, base + AVC_PAUSE);
	writel(1, base + AVC_RESET_N);
	readl(base + AVC_RESET_N);
}

static u32 venc_ack(void __iomem *base)
{
	u32 status = readl(base + AVC_STATUS) & AVC_EVENTS;
	u32 mask = status;

	/* The acknowledgment register accepts a single event per write. */
	while (mask) {
		u32 bit = BIT(__ffs(mask));

		writel(bit, base + AVC_ACK);
		mask &= ~bit;
	}
	return status;
}

static irqreturn_t venc_irq(int irq, void *data)
{
	struct venc_dev *venc = data;
	u32 status = venc_ack(venc->regs);

	if (!status)
		return IRQ_NONE;
	venc->status |= status;
	complete(&venc->done);
	return IRQ_HANDLED;
}

static void venc_configure(struct venc_ctx *ctx)
{
	struct venc_dev *venc = ctx->venc;
	struct venc_frame *frame = &ctx->frame;
	void __iomem *base = venc->regs;
	u32 cols = DIV_ROUND_UP(ctx->src.width, 16);
	u32 rows = DIV_ROUND_UP(ctx->src.height, 16);
	u32 luma = cols * rows * 256;
	u32 slot = ctx->dst.sizeimage;
	u32 dma = venc->dma;
	u32 picture = AVC_PICTURE_BASE;
	u32 period = frame->gop <= 30 ? frame->gop : 0;
	unsigned int i;

	/* Fixed QP per picture. The intra and inter QPs live in different words. */
	writel((frame->qp << 26) | (period << 14) | frame->gop, base + AVC_SEQUENCE);
	writel(0x626e03ae | (frame->qp << 10), base + AVC_SEARCH);
	writel(0x924e0000, base + AVC_PREDICTION);
	writel((rows * cols << 16) | (rows << 8) | cols, base + AVC_SIZE);
	writel((cols << 21) | (cols << 11), base + AVC_PITCH);
	writel(AVC_CABAC | AVC_HIGH_PROFILE | (VENC_LEVEL << 22) | AVC_TRANSFORM_8X8,
	       base + AVC_PROFILE);
	writel(0x1f4, base + 0x12c);
	if (!frame->num)
		picture |= AVC_PICTURE_IDR | (frame->idr_id ? AVC_IDR_PIC_ID : 0);
	else if (frame->num > 1)
		picture |= AVC_PREV_P;
	writel(picture, base + AVC_PICTURE);
	writel(frame->num, base + AVC_FRAME_NUM);
	writel(frame->num, base + AVC_POC);
	writel(0, base + AVC_SLICE);
	writel(0, base + AVC_RC_CTRL);
	writel(30 << 16, base + AVC_RC_RATE);
	writel((VENC_MAX_QP << 8) | VENC_MIN_QP, base + AVC_QP_LIMITS);
	writel(0x800, base + AVC_RC_CONFIG);
	writel(0, base + 0x124);
	writel(BIT(16), base + 0x128);

	writel((slot - SZ_4K) >> 7, base + AVC_BOUNDS);
	writel(dma >> 4, base + AVC_BASE);
	writel((dma + slot) >> 4, base + AVC_INPUT_Y);
	writel((dma + slot + luma) >> 4, base + AVC_INPUT_C);
	writel(0, base + AVC_INPUT_V);
	/* Swap the Y/UV pairs together and the two motion-vector slots separately. */
	for (i = 0; i < 6; i++) {
		unsigned int index = i;

		if (frame->num & 1)
			index ^= i < 4 ? 2 : 1;
		writel((dma + (index + 2) * slot) >> 4, base + AVC_WORK(i));
	}

	writel(AVC_EVENTS, base + AVC_IRQ_ENABLE);
	writel(0x0200bfe0, base + AVC_MODE);
}

static int venc_submit(struct venc_ctx *ctx, u32 *count)
{
	struct venc_dev *venc = ctx->venc;
	void __iomem *base = venc->regs;
	u32 capacity = ctx->dst.sizeimage - SZ_4K;
	unsigned long done;
	u32 val;
	int ret = 0;

	venc_reset(base);
	venc_ack(base);
	venc_configure(ctx);
	if (readl(base + AVC_BOUNDS) != capacity >> 7 ||
	    readl(base + AVC_BASE) != venc->dma >> 4) {
		ret = -EIO;
		goto reset;
	}

	venc->status = 0;
	reinit_completion(&venc->done);
	enable_irq(venc->irq);
	writel(1, base + 0xec);
	writel(AVC_FRAME, base + AVC_START);
	done = wait_for_completion_timeout(&venc->done, msecs_to_jiffies(500));
	disable_irq(venc->irq);
	*count = readl(base + AVC_BYTES);
	if (!done || venc->status != AVC_FRAME) {
		dev_err_ratelimited(venc->dev, "encode failed, IRQ %#x status %#x\n",
				    venc->status, readl(base + AVC_STATUS));
		writel(1, base + AVC_PAUSE);
		ret = readl_poll_timeout(base + AVC_STATUS, val,
					 val & (AVC_PAUSED | AVC_FRAME), 5, 50000);
		if (ret)
			venc->broken = true;
		ret = done ? -EIO : -ETIMEDOUT;
	} else if (!*count || *count > capacity) {
		ret = -EBADMSG;
	}
reset:
	writel(0, base + AVC_IRQ_ENABLE);
	venc_reset(base);
	venc_ack(base);
	return ret;
}

static int venc_encode(struct venc_ctx *ctx, u32 *count)
{
	struct venc_dev *venc = ctx->venc;
	int ret, err;

	ret = pm_runtime_resume_and_get(venc->dev);
	if (ret < 0)
		return ret;
	ret = clk_prepare_enable(venc->clk);
	if (ret)
		goto suspend;
	ret = mux_state_select(venc->mux);
	if (ret)
		goto disable;
	ret = venc_submit(ctx, count);
	err = mux_state_deselect(venc->mux);
	if (err)
		ret = err;
disable:
	clk_disable_unprepare(venc->clk);
suspend:
	err = pm_runtime_put_sync_suspend(venc->dev);
	return err < 0 ? err : ret;
}

/* Keep userspace planes tightly packed. Extend the edges of partial blocks. */
static void venc_copy_input(struct venc_ctx *ctx, const u8 *src)
{
	u32 width = ctx->src.width, height = ctx->src.height;
	u32 pitch = ALIGN(width, 16), rows = ALIGN(height, 16);
	u32 plane = width * height / 4;
	u8 *dst = ctx->venc->workbuf + ctx->dst.sizeimage;
	unsigned int i, j;

	for (i = 0; i < height; i++) {
		memcpy(dst, src, width);
		memset(dst + width, src[width - 1], pitch - width);
		dst += pitch;
		src += width;
	}
	for (; i < rows; i++) {
		memcpy(dst, dst - pitch, pitch);
		dst += pitch;
	}

	for (i = 0; i < height / 2; i++) {
		switch (ctx->src.pixelformat) {
		case V4L2_PIX_FMT_NV12:
			memcpy(dst, src, width);
			src += width;
			break;
		case V4L2_PIX_FMT_NV21:
			for (j = 0; j < width; j += 2) {
				dst[j] = src[j + 1];
				dst[j + 1] = src[j];
			}
			src += width;
			break;
		case V4L2_PIX_FMT_YUV420:
		case V4L2_PIX_FMT_YVU420: {
			unsigned int uv = ctx->src.pixelformat == V4L2_PIX_FMT_YVU420;

			for (j = 0; j < width / 2; j++) {
				dst[2 * j + uv] = src[j];
				dst[2 * j + !uv] = src[j + plane];
			}
			src += width / 2;
			break;
		}
		}
		for (j = width; j < pitch; j++)
			dst[j] = dst[j - 2];
		dst += pitch;
	}
	for (; i < rows / 2; i++) {
		memcpy(dst, dst - pitch, pitch);
		dst += pitch;
	}
}

static void venc_select_frame(struct venc_ctx *ctx, const struct venc_params *p)
{
	struct venc_frame *f = &ctx->frame;
	s32 target = 0;

	/*
	 * Only the last successfully completed job owns the reference slots.
	 * An intervening job (even a failed one) starts a new closed GOP.
	 * The serial worker is the sole writer of the device job number.
	 */
	if (!f->job || f->job != ctx->venc->job || p->force_idr ||
	    f->num + 1 >= p->gop || f->gop != p->gop ||
	    f->interval.numerator != p->interval.numerator ||
	    f->interval.denominator != p->interval.denominator)
		f->num = 0;
	else
		f->num++;

	if (p->rc)
		target = div_u64((u64)p->bitrate * p->interval.numerator,
				 p->interval.denominator);
	if (!target || !f->job || target != f->target) {
		f->qp = f->num ? p->p_qp : p->i_qp;
		f->debt = 0;
	}
	f->interval = p->interval;
	f->gop = p->gop;
	f->target = target;
	ctx->venc->job++;
}

/*
 * Frame-level VBR. Carry excess bits across pictures, including parameter
 * sets, and bound the history to eight frames to recover after a scene cut.
 * Adjust QP by at most four units per picture. With a 25 Mbit/s maximum
 * at 1 fps, even the largest history and access unit fit in signed 32 bits.
 */
static void venc_update_rate(struct venc_frame *f, u32 bytes)
{
	s32 target = f->target;
	s32 error, delta;

	if (!target)
		return;

	error = (s32)(bytes * 8) - target;
	f->debt = clamp(f->debt + error, -8 * target, 8 * target);
	error += f->debt / 4;
	if (abs(error) < target / 8)
		return;
	delta = abs(error) > target ? 4 : abs(error) > target / 2 ? 2 : 1;
	if (error < 0)
		delta = -delta;
	f->qp = clamp((s32)f->qp + delta, VENC_MIN_QP, VENC_MAX_QP);
}

static int venc_run(struct venc_ctx *ctx, const struct venc_params *params,
		    struct vb2_buffer *src, struct vb2_buffer *dst)
{
	struct venc_dev *venc = ctx->venc;
	struct venc_frame *frame = &ctx->frame;
	u8 *out = vb2_plane_vaddr(dst, 0);
	u8 *buf = venc->workbuf;
	u32 slot = ctx->dst.sizeimage;
	unsigned int i, len = 0;
	u32 count;
	int ret;

	if (venc->broken)
		return -EIO;

	/* Preserve reconstructed planes only for the owner of the last job. */
	venc_select_frame(ctx, params);
	memset(buf, 0, frame->num ? slot : VENC_SLOTS * slot);
	venc_copy_input(ctx, vb2_plane_vaddr(src, 0));
	for (i = slot - SZ_4K; i < VENC_SLOTS * slot; i += slot)
		memset(buf + i, VENC_GUARD, SZ_4K);
	dma_wmb();
	ret = venc_encode(ctx, &count);
	dma_rmb();
	for (i = slot - SZ_4K; i < VENC_SLOTS * slot; i += slot) {
		if (memchr_inv(buf + i, VENC_GUARD, SZ_4K)) {
			dev_err(venc->dev, "encoder overran DMA slot %u\n", i / slot);
			venc->broken = true;
			return -EOVERFLOW;
		}
	}
	if (ret)
		return ret;
	if (count < 6 || get_unaligned_be32(buf) != 1 ||
	    (buf[4] & 0x1f) != (frame->num ? 1 : 5))
		return -EBADMSG;

	if (!frame->num) {
		len = venc_headers(out, ctx->src.width, ctx->src.height, frame->interval);
		frame->idr_id = !frame->idr_id;
	}
	memcpy(out + len, buf, count);
	vb2_set_plane_payload(dst, 0, len + count);
	venc_update_rate(frame, len + count);
	frame->job = venc->job;
	return 0;
}

static void venc_work(struct work_struct *work)
{
	struct venc_dev *venc = container_of(work, struct venc_dev, work);
	struct venc_ctx *ctx = v4l2_m2m_get_curr_priv(venc->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	struct venc_buffer *in = container_of(src, struct venc_buffer, m2m.vb);
	int ret;

	ret = venc_run(ctx, &in->params, &src->vb2_buf, &dst->vb2_buf);
	src->sequence = ctx->sequence[0]++;
	dst->sequence = ctx->sequence[1]++;
	v4l2_m2m_buf_copy_metadata(src, dst);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
	if (!ret)
		dst->flags |= ctx->frame.num ? V4L2_BUF_FLAG_PFRAME : V4L2_BUF_FLAG_KEYFRAME;

	mutex_lock(&venc->drain_lock);
	if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m);
		v4l2_event_queue_fh(&ctx->fh, &venc_eos);
	}
	v4l2_m2m_buf_done_and_job_finish(venc->m2m, m2m, ret ? VB2_BUF_STATE_ERROR :
					 VB2_BUF_STATE_DONE);
	mutex_unlock(&venc->drain_lock);
}

static void venc_device_run(void *priv)
{
	struct venc_ctx *ctx = priv;

	schedule_work(&ctx->venc->work);
}

static const struct v4l2_m2m_ops venc_ops = {
	.device_run = venc_device_run,
};

static struct v4l2_pix_format *venc_pix(struct venc_ctx *ctx,
					enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int venc_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vq);
	u32 size = venc_pix(ctx, vq->type)->sizeimage;

	if (*num_planes)
		return *num_planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int venc_buf_prepare(struct vb2_buffer *vb)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = venc_pix(ctx, vb->type)->sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		if (vb2_get_plane_payload(vb, 0) < size)
			return -EINVAL;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void venc_buf_queue(struct vb2_buffer *vb)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_CAPTURE(vb->type) && v4l2_m2m_dst_buf_is_last(m2m)) {
		buf->sequence = ctx->sequence[1]++;
		v4l2_m2m_last_buffer_done(m2m, buf);
		v4l2_event_queue_fh(&ctx->fh, &venc_eos);
		return;
	}
	v4l2_m2m_buf_queue(m2m, buf);
}

static int venc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vq);

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);
	ctx->sequence[!V4L2_TYPE_IS_OUTPUT(vq->type)] = 0;
	ctx->frame.job = 0;
	return 0;
}

static void venc_stop_streaming(struct vb2_queue *vq)
{
	struct venc_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	v4l2_m2m_update_stop_streaming_state(m2m, vq);
	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			buf = v4l2_m2m_src_buf_remove(m2m);
		else
			buf = v4l2_m2m_dst_buf_remove(m2m);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops venc_queue_ops = {
	.queue_setup = venc_queue_setup,
	.buf_prepare = venc_buf_prepare,
	.buf_queue = venc_buf_queue,
	.start_streaming = venc_start_streaming,
	.stop_streaming = venc_stop_streaming,
};

static int venc_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct venc_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	for (unsigned int i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->io_modes = VB2_MMAP;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct venc_buffer);
		q->ops = &venc_queue_ops;
		q->mem_ops = &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->venc->lock;
		q->dev = ctx->venc->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int venc_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, VENC_NAME);
	strscpy(cap->card, "MediaTek MT6763 video encoder");
	return 0;
}

static const u32 venc_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_YUV420, V4L2_PIX_FMT_YVU420,
};

static bool venc_raw_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(venc_formats); i++)
		if (fourcc == venc_formats[i])
			return true;
	return false;
}

static int venc_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *fmt)
{
	if (V4L2_TYPE_IS_OUTPUT(fmt->type)) {
		if (fmt->index >= ARRAY_SIZE(venc_formats))
			return -EINVAL;
		fmt->pixelformat = venc_formats[fmt->index];
	} else {
		if (fmt->index)
			return -EINVAL;
		fmt->pixelformat = V4L2_PIX_FMT_H264;
		fmt->flags = V4L2_FMT_FLAG_COMPRESSED;
	}
	return 0;
}

static int venc_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *f)
{
	if (f->index || (f->pixel_format != V4L2_PIX_FMT_H264 && !venc_raw_format(f->pixel_format)))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise = (struct v4l2_frmsize_stepwise) {
		.min_width = VENC_MIN_WIDTH,
		.max_width = VENC_MAX_WIDTH,
		.step_width = VENC_STEP,
		.min_height = VENC_MIN_HEIGHT,
		.max_height = VENC_MAX_HEIGHT,
		.step_height = VENC_STEP,
	};
	return 0;
}

static void venc_fill_fmt(struct v4l2_pix_format *pix, u32 width, u32 height, u32 fourcc)
{
	bool coded = fourcc == V4L2_PIX_FMT_H264;

	*pix = (struct v4l2_pix_format) {
		.width = width,
		.height = height,
		.pixelformat = fourcc,
		.bytesperline = coded ? 0 : width,
		.sizeimage = coded ? venc_slot_size(width, height) : width * height * 3 / 2,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_SMPTE170M,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_LIM_RANGE,
		.xfer_func = V4L2_XFER_FUNC_709,
	};
}

static int venc_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct venc_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	u32 width, height;

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		*pix = ctx->dst;
		return 0;
	}
	width = clamp(pix->width, VENC_MIN_WIDTH, VENC_MAX_WIDTH);
	height = clamp(pix->height, VENC_MIN_HEIGHT, VENC_MAX_HEIGHT);
	venc_fill_fmt(pix, ALIGN(width, VENC_STEP), ALIGN(height, VENC_STEP),
		      venc_raw_format(pix->pixelformat) ? pix->pixelformat : venc_formats[0]);
	return 0;
}

static int venc_get_parm(struct file *file, void *fh, struct v4l2_streamparm *parm)
{
	struct venc_ctx *ctx = file_to_ctx(file);

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	parm->parm.output = (struct v4l2_outputparm) {
		.capability = V4L2_CAP_TIMEPERFRAME,
		.timeperframe = ctx->interval,
	};
	return 0;
}

static int venc_set_parm(struct file *file, void *fh, struct v4l2_streamparm *parm)
{
	struct v4l2_fract frame = parm->parm.output.timeperframe;
	struct venc_ctx *ctx = file_to_ctx(file);
	unsigned long num, den;

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	if (!frame.numerator || !frame.denominator ||
	    frame.denominator >= (u64)frame.numerator * VENC_DEFAULT_FPS) {
		frame = (struct v4l2_fract) { 1, VENC_DEFAULT_FPS };
	} else if (frame.numerator >= frame.denominator) {
		frame = (struct v4l2_fract) { 1, 1 };
	} else {
		/* Progressive VUI time_scale is twice the frame rate numerator. */
		rational_best_approximation(frame.numerator, frame.denominator,
					    U32_MAX, U32_MAX / 2, &num, &den);
		frame = (struct v4l2_fract) { num, den };
	}

	/* Serialized with QBUF. Existing queued pictures keep their interval. */
	ctx->interval = frame;
	return venc_get_parm(file, fh, parm);
}

static int venc_encoder_cmd(struct file *file, void *fh, struct v4l2_encoder_cmd *cmd)
{
	struct venc_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	bool stopped;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, fh, cmd);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
		return 0;

	mutex_lock(&ctx->venc->drain_lock);
	stopped = v4l2_m2m_has_stopped(m2m);
	ret = v4l2_m2m_ioctl_encoder_cmd(file, fh, cmd);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(m2m))
		v4l2_event_queue_fh(&ctx->fh, &venc_eos);
	if (!ret && cmd->cmd == V4L2_ENC_CMD_START) {
		if (stopped)
			ctx->frame.job = 0;
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
		v4l2_m2m_try_schedule(m2m);
	}
	mutex_unlock(&ctx->venc->drain_lock);
	return ret;
}

static int venc_subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int venc_get_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix = *venc_pix(file_to_ctx(file), f->type);
	return 0;
}

static int venc_set_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct venc_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;

	venc_try_fmt(file, fh, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)))
			return -EBUSY;
		venc_fill_fmt(&ctx->dst, f->fmt.pix.width, f->fmt.pix.height,
			      ctx->dst.pixelformat);
	}
	*venc_pix(ctx, f->type) = f->fmt.pix;
	return 0;
}

static int venc_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venc_ctx *ctx = file_to_ctx(file);
	struct venc_buffer *in;
	struct vb2_buffer *vb;
	int ret;

	if (buf->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return v4l2_m2m_ioctl_qbuf(file, fh, buf);

	/* vb2 can defer buf_queue() for several buffers until STREAMON. */
	vb = vb2_get_buffer(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx), buf->index);
	if (!vb || vb->state != VB2_BUF_STATE_DEQUEUED)
		return -EINVAL;
	in = container_of(to_vb2_v4l2_buffer(vb), struct venc_buffer, m2m.vb);
	mutex_lock(ctx->ctrls.lock);
	in->params = ctx->pending;
	in->params.interval = ctx->interval;
	ctx->pending.force_idr = false;
	mutex_unlock(ctx->ctrls.lock);

	ret = v4l2_m2m_ioctl_qbuf(file, fh, buf);
	if (ret && in->params.force_idr) {
		mutex_lock(ctx->ctrls.lock);
		ctx->pending.force_idr = true;
		mutex_unlock(ctx->ctrls.lock);
	}
	return ret;
}

static const struct v4l2_ioctl_ops venc_ioctl_ops = {
	.vidioc_g_parm = venc_get_parm,
	.vidioc_s_parm = venc_set_parm,
	.vidioc_querycap = venc_querycap,
	.vidioc_enum_framesizes = venc_enum_framesizes,
	.vidioc_encoder_cmd = venc_encoder_cmd,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_enum_fmt_vid_cap = venc_enum_fmt,
	.vidioc_enum_fmt_vid_out = venc_enum_fmt,
	.vidioc_g_fmt_vid_cap = venc_get_fmt,
	.vidioc_g_fmt_vid_out = venc_get_fmt,
	.vidioc_s_fmt_vid_cap = venc_set_fmt,
	.vidioc_s_fmt_vid_out = venc_set_fmt,
	.vidioc_try_fmt_vid_cap = venc_try_fmt,
	.vidioc_try_fmt_vid_out = venc_try_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_qbuf = venc_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = venc_subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int venc_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct venc_ctx *ctx = container_of(ctrl->handler, struct venc_ctx, ctrls);
	struct venc_params *p = &ctx->pending;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		p->gop = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		p->force_idr = true;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		p->rc = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		p->bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		p->i_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
		p->p_qp = ctrl->val;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct v4l2_ctrl_ops venc_ctrl_ops = {
	.s_ctrl = venc_set_ctrl,
};

static int venc_init_ctrls(struct venc_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;
	const u32 profile = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
	const u32 entropy = V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC;
	const u32 level = extended_geometry ? V4L2_MPEG_VIDEO_H264_LEVEL_4_0 :
					      V4L2_MPEG_VIDEO_H264_LEVEL_3_0;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(hdl, 12);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       profile, BIT_ULL(profile) - 1, profile);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       level, BIT_ULL(level) - 1, level);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
			       entropy, BIT_ULL(entropy) - 1, entropy);
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MPEG_VIDEO_H264_8X8_TRANSFORM, 0, 1, 1, 1);
	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR, 0,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	list_for_each_entry(ctrl, &hdl->ctrls, node)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
			  1, VENC_MAX_GOP, 1, 30);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE,
			  0, 1, 1, 1);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_BITRATE,
			  64000, extended_geometry ? 25000000 : 12500000, 1, 4000000);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
			  VENC_MIN_QP, VENC_MAX_QP, 1, 22);
	v4l2_ctrl_new_std(hdl, &venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
			  VENC_MIN_QP, VENC_MAX_QP, 1, 23);
	if (hdl->error)
		return hdl->error;
	return v4l2_ctrl_handler_setup(hdl);
}

static int venc_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct venc_dev *venc = video_drvdata(file);
	struct venc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->venc = venc;
	ctx->interval = (struct v4l2_fract) { 1, VENC_DEFAULT_FPS };
	venc_fill_fmt(&ctx->src, 320, 240, V4L2_PIX_FMT_NV12);
	venc_fill_fmt(&ctx->dst, 320, 240, V4L2_PIX_FMT_H264);
	v4l2_fh_init(&ctx->fh, vdev);
	ret = venc_init_ctrls(ctx);
	if (ret)
		goto free_ctx;

	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(venc->m2m, ctx, venc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_ctx:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int venc_release(struct file *file)
{
	struct venc_ctx *ctx = file_to_ctx(file);

	mutex_lock(&ctx->venc->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->venc->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations venc_fops = {
	.owner = THIS_MODULE,
	.open = venc_open,
	.release = venc_release,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int venc_check_ports(struct device *dev)
{
	struct iommu_fwspec *spec = dev_iommu_fwspec_get(dev);
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	u32 ports = 0;
	unsigned int i;

	if (!spec || !domain || !iommu_is_dma_domain(domain))
		return -ENODEV;

	/* All VENC/VDEC aliases on LARB3 must use translation. 5 and 6 are JPEG. */
	for (i = 0; i < spec->num_ids; i++) {
		u32 port = MTK_M4U_TO_PORT(spec->ids[i]);

		if (spec->ids[i] != MTK_M4U_ID(3, port))
			return -EINVAL;
		ports |= BIT(port);
	}
	return ports == (GENMASK(10, 7) | GENMASK(4, 0)) ? 0 : -EINVAL;
}

static int venc_init_hw(struct platform_device *pdev, struct venc_dev *venc)
{
	struct device *dev = &pdev->dev;
	u32 size = VENC_SLOTS * venc_slot_size(VENC_MAX_WIDTH, VENC_MAX_HEIGHT);
	int ret;

	ret = venc_check_ports(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Missing VENC DMA translation\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	venc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(venc->regs))
		return PTR_ERR(venc->regs);
	venc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(venc->clk))
		return dev_err_probe(dev, PTR_ERR(venc->clk), "VENC gate\n");
	venc->mux = devm_mux_state_get(dev, NULL);
	if (IS_ERR(venc->mux))
		return dev_err_probe(dev, PTR_ERR(venc->mux), "VENC selector\n");
	venc->workbuf = dmam_alloc_coherent(dev, size, &venc->dma, GFP_KERNEL);
	if (!venc->workbuf)
		return -ENOMEM;
	if (!IS_ALIGNED(venc->dma, SZ_4K) || venc->dma > U32_MAX - (size - 1))
		return -ERANGE;

	init_completion(&venc->done);
	venc->irq = platform_get_irq(pdev, 0);
	if (venc->irq < 0)
		return venc->irq;
	ret = devm_request_irq(dev, venc->irq, venc_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), venc);
	if (ret)
		return dev_err_probe(dev, ret, "VENC interrupt\n");

	return devm_pm_runtime_enable(dev);
}

static void venc_v4l2_release(struct v4l2_device *v4l2)
{
	struct venc_dev *venc = container_of(v4l2, struct venc_dev, v4l2);

	v4l2_m2m_release(venc->m2m);
	kfree(venc);
}

static void venc_unregister(void *data)
{
	struct venc_dev *venc = data;

	v4l2_device_unregister(&venc->v4l2);
	v4l2_device_put(&venc->v4l2);
}

static int venc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct venc_dev *venc;
	struct video_device *vdev;
	int ret;

	venc = kzalloc_obj(*venc);
	if (!venc)
		return -ENOMEM;
	venc->dev = dev;
	mutex_init(&venc->lock);
	mutex_init(&venc->drain_lock);
	INIT_WORK(&venc->work, venc_work);
	venc->m2m = v4l2_m2m_init(&venc_ops);
	if (IS_ERR(venc->m2m)) {
		ret = PTR_ERR(venc->m2m);
		kfree(venc);
		return ret;
	}

	venc->v4l2.release = venc_v4l2_release;
	ret = v4l2_device_register(dev, &venc->v4l2);
	if (ret) {
		venc_v4l2_release(&venc->v4l2);
		return ret;
	}
	platform_set_drvdata(pdev, venc);

	ret = devm_add_action_or_reset(dev, venc_unregister, venc);
	if (ret)
		return ret;

	ret = venc_init_hw(pdev, venc);
	if (ret)
		return ret;

	vdev = &venc->vdev;
	strscpy(vdev->name, VENC_NAME);
	vdev->v4l2_dev = &venc->v4l2;
	vdev->fops = &venc_fops;
	vdev->ioctl_ops = &venc_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &venc->lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M;
	video_set_drvdata(vdev, venc);
	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

static void venc_remove(struct platform_device *pdev)
{
	struct venc_dev *venc = platform_get_drvdata(pdev);

	video_unregister_device(&venc->vdev);
	mutex_lock(&venc->lock);
	v4l2_m2m_suspend(venc->m2m);
	mutex_unlock(&venc->lock);
	cancel_work_sync(&venc->work);
}

static int venc_suspend(struct device *dev)
{
	struct venc_dev *venc = dev_get_drvdata(dev);

	mutex_lock(&venc->lock);
	v4l2_m2m_suspend(venc->m2m);
	mutex_unlock(&venc->lock);
	return 0;
}

static int venc_resume(struct device *dev)
{
	struct venc_dev *venc = dev_get_drvdata(dev);

	v4l2_m2m_resume(venc->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(venc_pm_ops, venc_suspend, venc_resume);

static const struct of_device_id venc_of_match[] = {
	{ .compatible = "mediatek,mt6763-venc" },
	{ }
};
MODULE_DEVICE_TABLE(of, venc_of_match);

static struct platform_driver venc_driver = {
	.probe = venc_probe,
	.remove = venc_remove,
	.driver = {
		.name = VENC_NAME,
		.of_match_table = venc_of_match,
		.pm = pm_sleep_ptr(&venc_pm_ops),
	},
};
module_platform_driver(venc_driver);

MODULE_DESCRIPTION("MediaTek MT6763 H.264 encoder");
MODULE_LICENSE("GPL");

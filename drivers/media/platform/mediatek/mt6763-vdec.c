// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 frame-based H.264 decoder */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mux/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>

#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-vmalloc.h>

#include <dt-bindings/memory/mtk-memory-port.h>

#include "mt6763-vdec.h"

#define VDEC_NAME "mtk-vdec-mt6763"

static struct mt6763_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mt6763_ctx, fh);
}

static int vdec_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, VDEC_NAME);
	strscpy(cap->card, "MediaTek MT6763 video decoder");
	return 0;
}

static int vdec_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *fmt)
{
	if (fmt->index)
		return -EINVAL;
	fmt->pixelformat = V4L2_TYPE_IS_OUTPUT(fmt->type) ?
			   V4L2_PIX_FMT_H264_SLICE : V4L2_PIX_FMT_MM21;
	return 0;
}

static bool extended_geometry = true;
module_param(extended_geometry, bool, 0444);
MODULE_PARM_DESC(extended_geometry, "Allow H.264 pictures up to 1920x1088");

static bool cached_workbuf = true;
module_param(cached_workbuf, bool, 0444);
MODULE_PARM_DESC(cached_workbuf, "Use a cacheable, explicitly synchronized VDEC scratch buffer");

static int vdec_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *f)
{
	const struct mt6763_geometry *g = file_to_ctx(file)->vdec->geometry;

	if (f->index || f->pixel_format != V4L2_PIX_FMT_H264_SLICE)
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise = (struct v4l2_frmsize_stepwise) {
		.min_width = 64, .max_width = g->max_width, .step_width = 16,
		.min_height = 64, .max_height = g->max_height, .step_height = g->height_step,
	};
	return 0;
}

static void vdec_coded_format(struct mt6763_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	const struct mt6763_geometry *g = ctx->vdec->geometry;
	u32 w = clamp_t(u32, pix->width, 64, g->max_width);
	u32 h = clamp_t(u32, pix->height, 64, g->max_height);

	*pix = (struct v4l2_pix_format_mplane) {
		.width = ALIGN(w, 16),
		.height = ALIGN(h, g->height_step),
		.field = V4L2_FIELD_NONE,
		.pixelformat = V4L2_PIX_FMT_H264_SLICE,
		.num_planes = 1,
		.plane_fmt[0].sizeimage = MT6763_MAX_SLICE,
		.colorspace = pix->colorspace ?: V4L2_COLORSPACE_REC709,
		.xfer_func = pix->xfer_func,
		.ycbcr_enc = pix->ycbcr_enc,
		.quantization = pix->quantization,
	};
}

static void vdec_capture_format(struct mt6763_ctx *ctx)
{
	struct v4l2_pix_format_mplane *pix = &ctx->dst_fmt;

	*pix = ctx->src_fmt;
	/* An odd number of coded macroblock rows ends in a half-full MM21 tile. */
	pix->height = MT6763_MM21_HEIGHT(pix->height);
	pix->pixelformat = V4L2_PIX_FMT_MM21;
	pix->num_planes = 2;
	pix->plane_fmt[0].bytesperline = pix->width;
	pix->plane_fmt[0].sizeimage = pix->width * pix->height;
	pix->plane_fmt[1].bytesperline = pix->width;
	pix->plane_fmt[1].sizeimage = pix->width * pix->height / 2;
}

static int vdec_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6763_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	return 0;
}

static int vdec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	if (!V4L2_TYPE_IS_OUTPUT(f->type))
		return vdec_get_fmt(file, priv, f);
	vdec_coded_format(file_to_ctx(file), &f->fmt.pix_mp);
	return 0;
}

static int vdec_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6763_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		struct vb2_queue *src = v4l2_m2m_get_src_vq(m2m);

		/*
		 * Resolution changes reuse the fixed-size H.264 slice buffers.
		 * OUTPUT requires requests, so uses_requests covers even a QBUF
		 * before the request is submitted. STREAMOFF clears it.
		 */
		if (vb2_is_streaming(src) || src->uses_requests ||
		    (vb2_is_busy(src) &&
		     f->fmt.pix_mp.pixelformat != ctx->src_fmt.pixelformat))
			return -EBUSY;
		ctx->src_fmt = f->fmt.pix_mp;
		vdec_coded_format(ctx, &ctx->src_fmt);
		vdec_capture_format(ctx);
	}
	return vdec_get_fmt(file, priv, f);
}

static const struct v4l2_ioctl_ops vdec_ioctls = {
	.vidioc_querycap = vdec_querycap,
	.vidioc_enum_fmt_vid_cap = vdec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vdec_enum_fmt,
	.vidioc_enum_framesizes = vdec_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = vdec_get_fmt,
	.vidioc_g_fmt_vid_out_mplane = vdec_get_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vdec_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = vdec_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vdec_set_fmt,
	.vidioc_s_fmt_vid_out_mplane = vdec_set_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vdec_queue_setup(struct vb2_queue *q, unsigned int *nbufs, unsigned int *nplanes,
			    unsigned int sizes[], struct device *alloc_devs[])
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_pix_format_mplane *fmt = V4L2_TYPE_IS_OUTPUT(q->type) ?
					     &ctx->src_fmt : &ctx->dst_fmt;
	unsigned int i;

	if (*nplanes && *nplanes != fmt->num_planes)
		return -EINVAL;
	for (i = 0; i < fmt->num_planes; i++) {
		if (*nplanes && sizes[i] < fmt->plane_fmt[i].sizeimage)
			return -EINVAL;
		sizes[i] = fmt->plane_fmt[i].sizeimage;
	}
	*nplanes = fmt->num_planes;
	return 0;
}

static int vdec_validate_field(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *buf = to_vb2_v4l2_buffer(vb);

	if (buf->field != V4L2_FIELD_ANY && buf->field != V4L2_FIELD_NONE)
		return -EINVAL;
	buf->field = V4L2_FIELD_NONE;
	return 0;
}

static int vdec_prepare(struct vb2_buffer *vb)
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		if (vb->planes[0].data_offset || !vb2_get_plane_payload(vb, 0) ||
		    vb2_get_plane_payload(vb, 0) > MT6763_MAX_SLICE)
			return -EINVAL;
	} else {
		for (i = 0; i < 2; i++)
			vb2_set_plane_payload(vb, i, ctx->dst_fmt.plane_fmt[i].sizeimage);
	}
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

/* Co-located motion vectors belong to the decoded picture. Unlike the
 * CAPTURE planes, they are never mapped into userspace or used for DMA.
 */
struct mt6763_capture {
	struct v4l2_m2m_buffer m2m;
	void *mv;
	bool mv_valid;
};

static struct mt6763_capture *to_capture(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct mt6763_capture, m2m.vb);
}

void *mt6763_vdec_mv(struct vb2_buffer *vb, bool write)
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mt6763_capture *capture = to_capture(vb);

	if (!write)
		return capture->mv_valid ? capture->mv : NULL;
	if (!capture->mv)
		capture->mv = kvmalloc(ctx->vdec->geometry->mv_size, GFP_KERNEL_ACCOUNT);
	capture->mv_valid = !!capture->mv;
	return capture->mv;
}

static void vdec_cleanup(struct vb2_buffer *vb)
{
	if (!V4L2_TYPE_IS_OUTPUT(vb->type))
		kvfree(to_capture(vb)->mv);
}

static void vdec_queue(struct vb2_buffer *vb)
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (!V4L2_TYPE_IS_OUTPUT(vb->type))
		to_capture(vb)->mv_valid = false;
	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void vdec_request_complete(struct vb2_buffer *vb)
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrls);
}

static int vdec_start(struct vb2_queue *q, unsigned int count)
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(q);

	ctx->sequence[V4L2_TYPE_IS_OUTPUT(q->type)] = 0;
	return 0;
}

static void vdec_stop(struct vb2_queue *q)
{
	struct mt6763_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;
	bool output = V4L2_TYPE_IS_OUTPUT(q->type);

	for (;;) {
		buf = output ? v4l2_m2m_src_buf_remove(m2m) : v4l2_m2m_dst_buf_remove(m2m);
		if (!buf)
			return;
		if (output)
			vdec_request_complete(&buf->vb2_buf);
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops vdec_vb2_ops = {
	.queue_setup = vdec_queue_setup,
	.buf_out_validate = vdec_validate_field,
	.buf_prepare = vdec_prepare,
	.buf_queue = vdec_queue,
	.buf_cleanup = vdec_cleanup,
	.buf_request_complete = vdec_request_complete,
	.start_streaming = vdec_start,
	.stop_streaming = vdec_stop,
};

static int vdec_init_queues(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct mt6763_ctx *ctx = priv;
	struct vb2_queue *q;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->supports_requests = true;
	src->requires_requests = true;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	for (q = src; q; q = q == src ? dst : NULL) {
		q->io_modes = VB2_MMAP;
		q->drv_priv = ctx;
		q->ops = &vdec_vb2_ops;
		q->buf_struct_size = q == src ? sizeof(struct v4l2_m2m_buffer) :
						sizeof(struct mt6763_capture);
		q->mem_ops = &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->vdec->lock;
		q->dev = ctx->vdec->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int vdec_validate(struct media_request *req)
{
	if (vb2_request_buffer_cnt(req) != 1)
		return -EINVAL;
	return vb2_request_validate(req);
}

static const struct media_device_ops vdec_media_ops = {
	.req_validate = vdec_validate,
	.req_queue = v4l2_m2m_request_queue,
};

static int vdec_setup_request(struct mt6763_ctx *ctx, struct media_request *req)
{
	struct v4l2_ctrl_handler *hdl;
	bool complete;

	hdl = v4l2_ctrl_request_hdl_find(req, &ctx->ctrls);
	if (!hdl)
		return -EINVAL;
	/* The SPS can be set once per sequence. Request setup preserves
	 * controls omitted by a client. Validate the current SPS against the
	 * negotiated dimensions and this picture's PPS for every slice.
	 */
	complete = v4l2_ctrl_request_hdl_ctrl_find(hdl, ctx->pps->id) &&
		   v4l2_ctrl_request_hdl_ctrl_find(hdl, ctx->decode->id);
	v4l2_ctrl_request_hdl_put(hdl);
	if (!complete)
		return -EINVAL;

	return v4l2_ctrl_request_setup(req, &ctx->ctrls);
}

static void vdec_work(struct work_struct *work)
{
	struct mt6763_vdec *vdec = container_of(work, struct mt6763_vdec, work);
	struct mt6763_ctx *ctx = v4l2_m2m_get_curr_priv(vdec->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	int ret;

	ret = vdec_setup_request(ctx, src->vb2_buf.req_obj.req);
	if (!ret)
		ret = mt6763_h264_run(ctx, &src->vb2_buf, &dst->vb2_buf);

	src->sequence = ctx->sequence[1]++;
	dst->sequence = ctx->sequence[0]++;
	v4l2_m2m_buf_copy_metadata(src, dst);
	if (ret)
		dst->vb2_buf.copied_timestamp = 0;
	vdec_request_complete(&src->vb2_buf);
	if (ret)
		dev_dbg(vdec->dev, "frame %u failed (%d)\n", src->sequence, ret);
	v4l2_m2m_buf_done_and_job_finish(vdec->m2m, m2m, ret ? VB2_BUF_STATE_ERROR :
					 VB2_BUF_STATE_DONE);
}

static void vdec_schedule(void *priv)
{
	struct mt6763_ctx *ctx = priv;

	schedule_work(&ctx->vdec->work);
}

static const struct v4l2_m2m_ops vdec_m2m_ops = {
	.device_run = vdec_schedule,
};

static int vdec_init_ctrls(struct mt6763_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;
	static const struct v4l2_ctrl_config mode = {
		.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	};
	static const struct v4l2_ctrl_config start = {
		.id = V4L2_CID_STATELESS_H264_START_CODE,
		.min = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
	};
	static const struct v4l2_ctrl_config sps = { .id = V4L2_CID_STATELESS_H264_SPS };
	static const struct v4l2_ctrl_config pps = { .id = V4L2_CID_STATELESS_H264_PPS };
	static const struct v4l2_ctrl_config decode = {
		.id = V4L2_CID_STATELESS_H264_DECODE_PARAMS,
	};

	v4l2_ctrl_handler_init(hdl, 5);
	v4l2_ctrl_new_custom(hdl, &mode, NULL);
	v4l2_ctrl_new_custom(hdl, &start, NULL);
	ctx->sps = v4l2_ctrl_new_custom(hdl, &sps, NULL);
	ctx->pps = v4l2_ctrl_new_custom(hdl, &pps, NULL);
	ctx->decode = v4l2_ctrl_new_custom(hdl, &decode, NULL);
	return hdl->error;
}

static int vdec_open(struct file *file)
{
	struct mt6763_vdec *vdec = video_drvdata(file);
	struct mt6763_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->vdec = vdec;
	ctx->src_fmt.width = MT6763_VGA_WIDTH;
	ctx->src_fmt.height = MT6763_VGA_HEIGHT;
	vdec_coded_format(ctx, &ctx->src_fmt);
	vdec_capture_format(ctx);
	v4l2_fh_init(&ctx->fh, &vdec->video);
	ret = vdec_init_ctrls(ctx);
	if (ret)
		goto free_ctx;
	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vdec->m2m, ctx, vdec_init_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_ctx:
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return ret;
}

static int vdec_close(struct file *file)
{
	struct mt6763_ctx *ctx = file_to_ctx(file);

	mutex_lock(&ctx->vdec->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->vdec->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vdec_fops = {
	.owner = THIS_MODULE,
	.open = vdec_open,
	.release = vdec_close,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

static int vdec_check_ports(struct device *dev)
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

static void vdec_free_cached(void *data)
{
	struct mt6763_vdec *vdec = data;

	dma_vunmap_noncontiguous(vdec->dev, vdec->workbuf);
	dma_free_noncontiguous(vdec->dev, vdec->geometry->work_size, vdec->work_sgt,
			       DMA_BIDIRECTIONAL);
}

/* Preserve the single, private linear IOVA and all inter-region guards.
 * Only the CPU mapping changes. VDEC reads the input slice and reference,
 * writes the output and uses the rest as read/write scratch space.
 */
static int vdec_alloc_cached(struct device *dev, struct mt6763_vdec *vdec)
{
	size_t size = vdec->geometry->work_size;
	struct sg_table *sgt;
	int ret;

	sgt = dma_alloc_noncontiguous(dev, size, DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
	if (!sgt)
		return -ENOMEM;
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < size) {
		ret = -ERANGE;
		goto free_dma;
	}
	vdec->workbuf = dma_vmap_noncontiguous(dev, size, sgt);
	if (!vdec->workbuf) {
		ret = -ENOMEM;
		goto free_dma;
	}
	vdec->work_sgt = sgt;
	vdec->dma = sg_dma_address(sgt->sgl);
	dma_sync_sgtable_for_cpu(dev, sgt, DMA_BIDIRECTIONAL);
	return devm_add_action_or_reset(dev, vdec_free_cached, vdec);

free_dma:
	dma_free_noncontiguous(dev, size, sgt, DMA_BIDIRECTIONAL);
	return ret;
}

/* One worker per engine. Allocate additional reference slots only on demand.
 * Keep these mappings alive through a failed drain, like the main buffer.
 */
int mt6763_vdec_extra(struct mt6763_vdec *vdec, unsigned int slot, u8 **cpu, u32 *dma)
{
	const struct mt6763_geometry *g = vdec->geometry;
	unsigned int size = g->out_offset - g->ref_offset + g->mv_size + 2 * SZ_4K;
	dma_addr_t addr;
	u8 *buf;

	if (slot >= ARRAY_SIZE(vdec->extra))
		return -EINVAL;
	if (!vdec->extra[slot].cpu) {
		buf = dmam_alloc_coherent(vdec->dev, size, &addr, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
		if (!IS_ALIGNED(addr, SZ_4K) || addr > U32_MAX - (size - 1)) {
			dmam_free_coherent(vdec->dev, size, buf, addr);
			return -ERANGE;
		}
		vdec->extra[slot].cpu = buf;
		vdec->extra[slot].dma = addr;
	}
	*cpu = vdec->extra[slot].cpu;
	*dma = vdec->extra[slot].dma;
	return 0;
}

static int vdec_init_irq(struct platform_device *pdev, struct mt6763_vdec *vdec)
{
	struct device *dev = &pdev->dev;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	init_waitqueue_head(&vdec->picture_wait);
	ret = devm_request_irq(dev, irq, mt6763_h264_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), vdec);
	if (ret)
		return dev_err_probe(dev, ret, "VDEC interrupt\n");
	/* CIRQ has no irq_disable. Mask at once, including before power-off. */
	irq_set_status_flags(irq, IRQ_DISABLE_UNLAZY);
	vdec->irq = irq;
	return 0;
}

static int vdec_init_hw(struct platform_device *pdev, struct mt6763_vdec *vdec)
{
	struct device *dev = &pdev->dev;
	int ret;

	ret = vdec_check_ports(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Missing VDEC DMA translation\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vdec->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vdec->regs))
		return PTR_ERR(vdec->regs);
	vdec->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(vdec->clk))
		return dev_err_probe(dev, PTR_ERR(vdec->clk), "VDEC gate\n");
	vdec->mux = devm_mux_state_get(dev, NULL);
	if (IS_ERR(vdec->mux))
		return dev_err_probe(dev, PTR_ERR(vdec->mux), "VDEC selector\n");

	vdec->geometry = mt6763_h264_geometry(extended_geometry);
	if (cached_workbuf) {
		ret = vdec_alloc_cached(dev, vdec);
		if (ret)
			return ret;
	} else {
		vdec->workbuf = dmam_alloc_coherent(dev, vdec->geometry->work_size,
						    &vdec->dma, GFP_KERNEL);
		if (!vdec->workbuf)
			return -ENOMEM;
	}
	if (!IS_ALIGNED(vdec->dma, SZ_4K) ||
	    vdec->dma > U32_MAX - (vdec->geometry->work_size - 1))
		return -ERANGE;

	ret = vdec_init_irq(pdev, vdec);
	if (ret)
		return ret;

	return devm_pm_runtime_enable(dev);
}

static void vdec_release(struct v4l2_device *v4l2)
{
	struct mt6763_vdec *vdec = container_of(v4l2, struct mt6763_vdec, v4l2);

	v4l2_m2m_release(vdec->m2m);
	media_device_cleanup(&vdec->media);
	kfree(vdec);
}

static void vdec_unregister(void *data)
{
	struct mt6763_vdec *vdec = data;

	v4l2_device_unregister(&vdec->v4l2);
	v4l2_device_put(&vdec->v4l2);
}

static int vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_vdec *vdec;
	struct video_device *video;
	int ret;

	vdec = kzalloc_obj(*vdec);
	if (!vdec)
		return -ENOMEM;
	vdec->dev = dev;
	mutex_init(&vdec->lock);
	INIT_WORK(&vdec->work, vdec_work);
	vdec->m2m = v4l2_m2m_init(&vdec_m2m_ops);
	if (IS_ERR(vdec->m2m)) {
		ret = PTR_ERR(vdec->m2m);
		kfree(vdec);
		return ret;
	}

	vdec->media.ops = &vdec_media_ops;
	vdec->media.dev = dev;
	strscpy(vdec->media.model, VDEC_NAME);
	media_device_init(&vdec->media);
	vdec->v4l2.mdev = &vdec->media;
	vdec->v4l2.release = vdec_release;
	ret = v4l2_device_register(dev, &vdec->v4l2);
	if (ret) {
		vdec_release(&vdec->v4l2);
		return ret;
	}
	platform_set_drvdata(pdev, vdec);
	ret = devm_add_action_or_reset(dev, vdec_unregister, vdec);
	if (ret)
		return ret;
	ret = vdec_init_hw(pdev, vdec);
	if (ret)
		return ret;
	video = &vdec->video;
	strscpy(video->name, VDEC_NAME);
	video->v4l2_dev = &vdec->v4l2;
	video->fops = &vdec_fops;
	video->ioctl_ops = &vdec_ioctls;
	video->release = video_device_release_empty;
	video->lock = &vdec->lock;
	video->vfl_dir = VFL_DIR_M2M;
	video->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	video_set_drvdata(video, vdec);
	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;
	ret = v4l2_m2m_register_media_controller(vdec->m2m, video,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto unregister_video;
	ret = media_device_register(&vdec->media);
	if (!ret)
		return 0;
	v4l2_m2m_unregister_media_controller(vdec->m2m);
unregister_video:
	video_unregister_device(video);
	return ret;
}

static void vdec_remove(struct platform_device *pdev)
{
	struct mt6763_vdec *vdec = platform_get_drvdata(pdev);

	media_device_unregister(&vdec->media);
	v4l2_m2m_unregister_media_controller(vdec->m2m);
	video_unregister_device(&vdec->video);
	mutex_lock(&vdec->lock);
	v4l2_m2m_suspend(vdec->m2m);
	mutex_unlock(&vdec->lock);
	cancel_work_sync(&vdec->work);
}

static int vdec_suspend(struct device *dev)
{
	struct mt6763_vdec *vdec = dev_get_drvdata(dev);

	mutex_lock(&vdec->lock);
	v4l2_m2m_suspend(vdec->m2m);
	mutex_unlock(&vdec->lock);
	return 0;
}

static int vdec_resume(struct device *dev)
{
	struct mt6763_vdec *vdec = dev_get_drvdata(dev);

	v4l2_m2m_resume(vdec->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vdec_pm_ops, vdec_suspend, vdec_resume);

static const struct of_device_id vdec_of_match[] = {
	{ .compatible = "mediatek,mt6763-vdec" },
	{ }
};
MODULE_DEVICE_TABLE(of, vdec_of_match);

static struct platform_driver vdec_driver = {
	.probe = vdec_probe,
	.remove = vdec_remove,
	.driver = {
		.name = VDEC_NAME,
		.of_match_table = vdec_of_match,
		.pm = pm_sleep_ptr(&vdec_pm_ops),
	},
};
module_platform_driver(vdec_driver);

MODULE_DESCRIPTION("MediaTek MT6763 H.264 decoder");
MODULE_LICENSE("GPL");

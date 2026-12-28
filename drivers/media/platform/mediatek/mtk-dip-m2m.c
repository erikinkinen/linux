// SPDX-License-Identifier: GPL-2.0-only
/* V4L2 interface for the MT6763 DIP IMGI -> IMG3O pipeline. */

#include <linux/dma-buf.h>
#include <linux/module.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include "mtk-dip-m2m.h"
#include "mtk-dip-mt6763.h"

#define V4L2_CID_MT6763_DIP_GAMMA_CURVE	(V4L2_CID_USER_BASE + 0x2000)
#define V4L2_CID_MT6763_DIP_COLOR_MATRIX	(V4L2_CID_USER_BASE + 0x2001)

struct mt6763_dip_video {
	struct v4l2_device v4l2;
	struct media_device media;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct mutex lock; /* Serializes formats, both queues and stream teardown. */
	struct work_struct work;
};

struct dip_ctx {
	struct mt6763_dip_video *video;
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *red;
	struct v4l2_ctrl *blue;
	struct v4l2_ctrl *black;
	struct v4l2_ctrl *gamma;
	struct v4l2_ctrl *ccm;
	struct v4l2_pix_format src;
	struct v4l2_pix_format dst;
	unsigned int sequence[2];
};

struct dip_buffer {
	struct v4l2_m2m_buffer m2m;
	struct dip_color color;
};

static const struct v4l2_frmsize_discrete dip_sizes[] = {
	{ 320, 240 },
	{ 640, 480 },
	{ 1280, 720 },
	{ 1280, 960 },
	{ 1920, 1080 },
	{ 2304, 1728 },
	{ 2328, 1752 },
	{ 4608, 3456 },
};

static struct dip_ctx *file_to_ctx(struct file *file)
{
	return container_of(file->private_data, struct dip_ctx, fh);
}

static void dip_gamma_init(const struct v4l2_ctrl *ctrl, u32 from_idx, union v4l2_ctrl_ptr ptr)
{
	unsigned int i;

	for (i = from_idx; i < ctrl->elems; i++)
		ptr.p_u16[i] = dip_gamma_x(i);
}

static int dip_gamma_validate(const struct v4l2_ctrl *ctrl, union v4l2_ctrl_ptr ptr)
{
	if (ctrl->new_elems != DIP_GAMMA_KNOTS || !dip_gamma_valid(ptr.p_u16))
		return -ERANGE;
	return 0;
}

static void dip_ccm_init(const struct v4l2_ctrl *ctrl, u32 from_idx, union v4l2_ctrl_ptr ptr)
{
	unsigned int i;

	for (i = from_idx; i < ctrl->elems; i++)
		ptr.p_u16[i] = dip_ccm_identity(i);
}

static int dip_ccm_validate(const struct v4l2_ctrl *ctrl, union v4l2_ctrl_ptr ptr)
{
	if (ctrl->new_elems != DIP_CCM_ELEMENTS || !dip_ccm_valid(ptr.p_u16))
		return -ERANGE;
	return 0;
}

static const struct v4l2_ctrl_type_ops dip_gamma_ops = {
	.init = dip_gamma_init,
	.validate = dip_gamma_validate,
	.log = v4l2_ctrl_type_op_log,
	.equal = v4l2_ctrl_type_op_equal,
};

static const struct v4l2_ctrl_config dip_gamma_config = {
	.id = V4L2_CID_MT6763_DIP_GAMMA_CURVE,
	.name = "DIP Gamma Curve",
	.type = V4L2_CTRL_TYPE_U16,
	.type_ops = &dip_gamma_ops,
	.dims = { DIP_GAMMA_KNOTS },
	.min = 0,
	.max = DIP_RAW_MAX,
	.step = 1,
};

static const struct v4l2_ctrl_type_ops dip_ccm_ops = {
	.init = dip_ccm_init,
	.validate = dip_ccm_validate,
	.log = v4l2_ctrl_type_op_log,
	.equal = v4l2_ctrl_type_op_equal,
};

static const struct v4l2_ctrl_config dip_ccm_config = {
	.id = V4L2_CID_MT6763_DIP_COLOR_MATRIX,
	.name = "DIP Color Matrix",
	.type = V4L2_CTRL_TYPE_U16,
	.type_ops = &dip_ccm_ops,
	.dims = { DIP_CCM_ELEMENTS },
	.min = 0,
	.max = DIP_CCM_MASK,
	.step = 1,
};

static int dip_controls_init(struct dip_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;

	v4l2_ctrl_handler_init(hdl, 5);
	ctx->red = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_RED_BALANCE,
				     0, DIP_GAIN_MAX, 1, DIP_GAIN_UNITY);
	ctx->blue = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_BLUE_BALANCE,
				      0, DIP_GAIN_MAX, 1, DIP_GAIN_UNITY);
	ctx->black = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_BLACK_LEVEL,
				       0, DIP_BLACK_MAX, 1, 0);
	ctx->gamma = v4l2_ctrl_new_custom(hdl, &dip_gamma_config, NULL);
	ctx->ccm = v4l2_ctrl_new_custom(hdl, &dip_ccm_config, NULL);
	ctx->fh.ctrl_handler = hdl;
	return hdl->error;
}

/*
 * PREPARE_BUF can run before settings are known and buf_queue may wait
 * until STREAMON. Take a single snapshot at the actual OUTPUT QBUF, and
 * never update an already queued or active buffer on a duplicate QBUF.
 */
static int dip_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct dip_ctx *ctx = file_to_ctx(file);

	if (buf->type == V4L2_BUF_TYPE_VIDEO_OUTPUT) {
		struct vb2_queue *vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
		struct vb2_buffer *vb = vb2_get_buffer(vq, buf->index);
		struct dip_buffer *src;

		if (!vb || vb->state != VB2_BUF_STATE_DEQUEUED)
			return -EINVAL;
		src = container_of(vb, struct dip_buffer, m2m.vb.vb2_buf);
		guard(mutex)(ctx->ctrls.lock);
		src->color.red = ctx->red->cur.val;
		src->color.blue = ctx->blue->cur.val;
		src->color.black = ctx->black->cur.val;
		memcpy(src->color.gamma, ctx->gamma->p_cur.p_u16, sizeof(src->color.gamma));
		memcpy(src->color.ccm, ctx->ccm->p_cur.p_u16, sizeof(src->color.ccm));
	}

	return v4l2_m2m_ioctl_qbuf(file, fh, buf);
}

/* Only CPU mappings cross the interface to the private DMA staging area. */
static int dip_convert(struct dip_ctx *ctx, struct vb2_buffer *src, struct vb2_buffer *dst)
{
	struct dip_buffer *buf = container_of(src, struct dip_buffer, m2m.vb.vb2_buf);
	struct dma_buf *in = src->planes[0].dbuf;
	struct dma_buf *out = dst->planes[0].dbuf;
	void *from = vb2_plane_vaddr(src, 0);
	void *to = vb2_plane_vaddr(dst, 0);
	int ret, err;

	if (!from || !to || (in && in == out))
		return -EINVAL;
	if (in) {
		ret = dma_buf_begin_cpu_access(in, DMA_FROM_DEVICE);
		if (ret)
			return ret;
	}
	if (out) {
		ret = dma_buf_begin_cpu_access(out, DMA_TO_DEVICE);
		if (ret)
			goto finish_input;
	}

	ret = mt6763_dip_process(ctx->video->v4l2.dev, from, to, ctx->src.pixelformat,
				 ctx->src.width, ctx->src.height, &buf->color);
	if (out) {
		err = dma_buf_end_cpu_access(out, DMA_TO_DEVICE);
		if (!ret)
			ret = err;
	}
finish_input:
	if (in) {
		err = dma_buf_end_cpu_access(in, DMA_FROM_DEVICE);
		if (!ret)
			ret = err;
	}

	return ret;
}

static void dip_work(struct work_struct *work)
{
	struct mt6763_dip_video *video = container_of(work, struct mt6763_dip_video, work);
	struct dip_ctx *ctx = v4l2_m2m_get_curr_priv(video->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	int ret;

	ret = dip_convert(ctx, &src->vb2_buf, &dst->vb2_buf);
	src->sequence = ctx->sequence[0]++;
	dst->sequence = ctx->sequence[1]++;
	v4l2_m2m_buf_copy_metadata(src, dst);
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : ctx->dst.sizeimage);
	v4l2_m2m_buf_done_and_job_finish(video->m2m, m2m, ret ?
					VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void dip_device_run(void *priv)
{
	struct dip_ctx *ctx = priv;

	schedule_work(&ctx->video->work);
}

static const struct v4l2_m2m_ops dip_ops = {
	.device_run = dip_device_run,
};

static struct v4l2_pix_format *dip_pix(struct dip_ctx *ctx, enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int dip_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct dip_ctx *ctx = vb2_get_drv_priv(vq);
	u32 size = dip_pix(ctx, vq->type)->sizeimage;

	if (*num_planes)
		return *num_planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int dip_buf_prepare(struct vb2_buffer *vb)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = dip_pix(ctx, vb->type)->sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type) && vb2_get_plane_payload(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void dip_buf_queue(struct vb2_buffer *vb)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int dip_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(vq);

	ctx->sequence[!V4L2_TYPE_IS_OUTPUT(vq->type)] = 0;
	return 0;
}

static void dip_stop_streaming(struct vb2_queue *vq)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			buf = v4l2_m2m_src_buf_remove(m2m);
		else
			buf = v4l2_m2m_dst_buf_remove(m2m);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}

	/* Removal drains the worker and releases the staging area itself. */
	if (video_is_registered(&ctx->video->vdev))
		mt6763_dip_release_staging(ctx->video->v4l2.dev);
}

static const struct vb2_ops dip_queue_ops = {
	.queue_setup = dip_queue_setup,
	.buf_prepare = dip_buf_prepare,
	.buf_queue = dip_buf_queue,
	.start_streaming = dip_start_streaming,
	.stop_streaming = dip_stop_streaming,
};

static int dip_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct dip_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	for (unsigned int i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct dip_buffer);
		q->ops = &dip_queue_ops;
		q->mem_ops = &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->video->lock;
		q->dev = ctx->video->v4l2.dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int dip_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-dip-mt6763");
	strscpy(cap->card, "MediaTek MT6763 DIP");
	return 0;
}

static int dip_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *fmt)
{
	if (!fmt->index)
		fmt->pixelformat = V4L2_PIX_FMT_YUYV;
	else if (fmt->index == 1 && V4L2_TYPE_IS_OUTPUT(fmt->type))
		fmt->pixelformat = V4L2_PIX_FMT_SGRBG10;
	else
		return -EINVAL;

	return 0;
}

static int dip_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *size)
{
	if (size->index >= ARRAY_SIZE(dip_sizes) ||
	    (size->pixel_format != V4L2_PIX_FMT_YUYV &&
	     size->pixel_format != V4L2_PIX_FMT_SGRBG10))
		return -EINVAL;
	size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	size->discrete = dip_sizes[size->index];
	return 0;
}

static void dip_fill_fmt(struct v4l2_pix_format *pix, u32 width, u32 height, u32 fourcc)
{
	bool raw = fourcc == V4L2_PIX_FMT_SGRBG10;

	*pix = (struct v4l2_pix_format) {
		.width = width,
		.height = height,
		.pixelformat = raw ? V4L2_PIX_FMT_SGRBG10 : V4L2_PIX_FMT_YUYV,
		.field = V4L2_FIELD_NONE,
		.bytesperline = width * 2,
		.sizeimage = width * height * 2,
		.colorspace = raw ? V4L2_COLORSPACE_RAW : V4L2_COLORSPACE_SRGB,
		.xfer_func = raw ? V4L2_XFER_FUNC_NONE : V4L2_XFER_FUNC_SRGB,
		.ycbcr_enc = raw ? V4L2_YCBCR_ENC_DEFAULT : V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
	};
}

static int dip_get_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix = *dip_pix(file_to_ctx(file), f->type);
	return 0;
}

static int dip_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	const struct v4l2_frmsize_discrete *size;
	struct v4l2_pix_format *pix = &f->fmt.pix;

	if (!V4L2_TYPE_IS_OUTPUT(f->type))
		return dip_get_fmt(file, fh, f);

	size = v4l2_find_nearest_size(dip_sizes, ARRAY_SIZE(dip_sizes), width, height,
				      pix->width, pix->height);
	dip_fill_fmt(pix, size->width, size->height, pix->pixelformat);
	return 0;
}

static int dip_set_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct dip_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	/* The output queue determines both geometries. No scaling here. */
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	if (!V4L2_TYPE_IS_OUTPUT(f->type))
		return dip_get_fmt(file, fh, f);
	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m)))
		return -EBUSY;

	dip_try_fmt(file, fh, f);
	ctx->src = f->fmt.pix;
	dip_fill_fmt(&ctx->dst, ctx->src.width, ctx->src.height, V4L2_PIX_FMT_YUYV);
	return 0;
}

static const struct v4l2_ioctl_ops dip_ioctl_ops = {
	.vidioc_querycap = dip_querycap,
	.vidioc_enum_fmt_vid_cap = dip_enum_fmt,
	.vidioc_enum_fmt_vid_out = dip_enum_fmt,
	.vidioc_g_fmt_vid_cap = dip_get_fmt,
	.vidioc_g_fmt_vid_out = dip_get_fmt,
	.vidioc_s_fmt_vid_cap = dip_set_fmt,
	.vidioc_s_fmt_vid_out = dip_set_fmt,
	.vidioc_try_fmt_vid_cap = dip_try_fmt,
	.vidioc_try_fmt_vid_out = dip_try_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_qbuf = dip_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_enum_framesizes = dip_enum_framesizes,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int dip_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct mt6763_dip_video *video = video_drvdata(file);
	struct dip_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->video = video;
	dip_fill_fmt(&ctx->src, 320, 240, V4L2_PIX_FMT_YUYV);
	ctx->dst = ctx->src;
	v4l2_fh_init(&ctx->fh, vdev);
	ret = dip_controls_init(ctx);
	if (ret)
		goto free_ctx;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(video->m2m, ctx, dip_queue_init);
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

static int dip_release(struct file *file)
{
	struct dip_ctx *ctx = file_to_ctx(file);

	mutex_lock(&ctx->video->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->video->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations dip_fops = {
	.owner = THIS_MODULE,
	.open = dip_open,
	.release = dip_release,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static void dip_v4l2_release(struct v4l2_device *v4l2)
{
	struct mt6763_dip_video *video = container_of(v4l2, struct mt6763_dip_video, v4l2);

	v4l2_m2m_release(video->m2m);
	media_device_cleanup(&video->media);
	mutex_destroy(&video->lock);
	kfree(video);
}

struct mt6763_dip_video *mt6763_dip_video_register(struct device *dev)
{
	struct mt6763_dip_video *video;
	struct video_device *vdev;
	int ret;

	video = kzalloc_obj(*video);
	if (!video)
		return ERR_PTR(-ENOMEM);
	video->m2m = v4l2_m2m_init(&dip_ops);
	if (IS_ERR(video->m2m)) {
		ret = PTR_ERR(video->m2m);
		kfree(video);
		return ERR_PTR(ret);
	}

	mutex_init(&video->lock);
	INIT_WORK(&video->work, dip_work);
	video->media.dev = dev;
	strscpy(video->media.model, "MediaTek MT6763 DIP");
	media_device_init(&video->media);
	video->v4l2.mdev = &video->media;
	video->v4l2.release = dip_v4l2_release;
	ret = v4l2_device_register(dev, &video->v4l2);
	if (ret) {
		dip_v4l2_release(&video->v4l2);
		return ERR_PTR(ret);
	}

	vdev = &video->vdev;
	strscpy(vdev->name, "mtk-dip-mt6763");
	vdev->v4l2_dev = &video->v4l2;
	vdev->fops = &dip_fops;
	vdev->ioctl_ops = &dip_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &video->lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M;
	video_set_drvdata(vdev, video);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto unregister;

	ret = v4l2_m2m_register_media_controller(video->m2m, vdev, MEDIA_ENT_F_PROC_VIDEO_ISP);
	if (ret)
		goto unregister_video;
	ret = media_device_register(&video->media);
	if (!ret)
		return video;

	v4l2_m2m_unregister_media_controller(video->m2m);
unregister_video:
	video_unregister_device(vdev);
	mt6763_dip_video_suspend(video);
	cancel_work_sync(&video->work);
	/* A client could have started a job before media registration failed. */
	mt6763_dip_release_staging(dev);
unregister:
	v4l2_device_unregister(&video->v4l2);
	v4l2_device_put(&video->v4l2);
	return ERR_PTR(ret);
}

void mt6763_dip_video_suspend(struct mt6763_dip_video *video)
{
	if (!video)
		return;

	guard(mutex)(&video->lock);
	v4l2_m2m_suspend(video->m2m);
}

void mt6763_dip_video_resume(struct mt6763_dip_video *video)
{
	if (video)
		v4l2_m2m_resume(video->m2m);
}

void mt6763_dip_video_unregister(struct mt6763_dip_video *video)
{
	if (!video)
		return;

	media_device_unregister(&video->media);
	v4l2_m2m_unregister_media_controller(video->m2m);
	video_unregister_device(&video->vdev);
	mt6763_dip_video_suspend(video);
	cancel_work_sync(&video->work);
	v4l2_device_unregister(&video->v4l2);
	v4l2_device_put(&video->v4l2);
}

MODULE_IMPORT_NS("DMA_BUF");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6763 four-lane CSI-2 capture via SENINF, CAMSV0 and CAM_A.
 *
 * CAMSV converts ten-bit samples to eight bits. The optional CAM_A
 * path preserves ten bits and shares the same sensor and media links.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "mtk-isp-mt6763.h"

#define MTK_CAM_NAME			"mtk-cam-mt6763"
#define MTK_CAM_CODE			MEDIA_BUS_FMT_SGRBG10_1X10
#define MTK_CAM_LINK_FLAGS		(MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE)

#define PHY_BANK_SIZE			0x1000
#define PHY_CTRL			0x000
#define PHY_BG_EN			BIT(3)
#define PHY_RX_EN			BIT(2)
#define PHY_EQ_D0			0x018
#define PHY_EQ_D1			0x01c
#define PHY_EQ_D2			0x020
#define PHY_LDO				0x024
#define PHY_RX_MODE			0x040
#define PHY_TERM			0x080
#define PHY_LANE_EN			0x0a8

#define SENINF_TOP_CTRL			0x000
#define SENINF_TOP_MUX			0x008
#define SENINF_TOP_CAM_MUX		0x010
#define SENINF_TOP_PHY(n)		(0x01c + 4 * (n))
#define SENINF_INPUT(n)			(0x1000 * (n))
#define SENINF_CTRL			0x200
#define SENINF_CTRL_EXT			0x204
#define SENINF_CSI_LANES		0x824
#define SENINF_CSI_CTRL			0xa00
#define SENINF_CSI_DELAY		0xa08
#define SENINF_CSI_DPCM			0xa0c
#define SENINF_CSI_INT_EN		0xa10
#define SENINF_CSI_INT_ST		0xa14
#define SENINF_CSI_SPARE		0xa20
#define SENINF_CSI_RESYNC		0xa74
#define SENINF_CSI_HS_TRAIL		0xae8
#define SENINF_CSI_DPHY_SYNC		0xb20
#define SENINF_MUX_CTRL			0xd00
#define SENINF_MUX_INT_EN		0xd04
#define SENINF_MUX_SIZE			0xd14
#define SENINF_MUX_SPARE		0xd2c
#define SENINF_MUX_CTRL_EXT		0xd3c

#define CAMSV_MODULE_EN			0x010
#define CAMSV_TG_EN			BIT(0)
#define CAMSV_PAK_EN			BIT(2)
#define CAMSV_IMGO_EN			BIT(4)
#define CAMSV_DB_EN			BIT(30)
#define CAMSV_FMT_SEL			0x014
#define CAMSV_FMT_RAW10			1
#define CAMSV_INT_EN			0x018
#define CAMSV_INT_STATUS		0x01c
#define CAMSV_IRQ_TG_ERR		BIT(4)
#define CAMSV_IRQ_GRAB_ERR		BIT(5)
#define CAMSV_IRQ_SOF			BIT(7)
#define CAMSV_IRQ_DONE			BIT(10)
#define CAMSV_IRQ_IMGO_ERR		BIT(16)
#define CAMSV_IRQ_IMGO_OVERRUN		BIT(17)
#define CAMSV_IRQ_ERRORS		(CAMSV_IRQ_TG_ERR | CAMSV_IRQ_GRAB_ERR | \
					 CAMSV_IRQ_IMGO_ERR | CAMSV_IRQ_IMGO_OVERRUN)
#define CAMSV_SW_CTL			0x020
#define CAMSV_SW_RST			BIT(2)
#define CAMSV_IMGO_RST			BIT(0)
#define CAMSV_IMGO_ACK			BIT(1)
#define CAMSV_CLK_EN			0x030
#define CAMSV_CLK_TG			BIT(0)
#define CAMSV_CLK_PAK			BIT(2)
#define CAMSV_CLK_IMGO			BIT(15)
#define CAMSV_PAK			0x04c
#define CAMSV_PAK_RAW8			0
#define CAMSV_IMGO_BASE			0x220
#define CAMSV_IMGO_XSIZE		0x230
#define CAMSV_IMGO_YSIZE		0x234
#define CAMSV_IMGO_STRIDE		0x238
#define CAMSV_IMGO_CON			0x23c
#define CAMSV_IMGO_CON2			0x240
#define CAMSV_IMGO_ERR			0x444
#define CAMSV_TG_SEN_MODE		0x500
#define CAMSV_TG_VF_CON			0x504
#define CAMSV_TG_GRAB_PXL		0x508
#define CAMSV_TG_GRAB_LIN		0x50c
#define CAMSV_TG_PATH			0x510
#define CAMSV_TG_DATA_CNT		0x530
#define CAMSV_TG_STATUS			0x53c
#define CAMSV_FRAME_HEADER_EN		0xe00
#define CAMSV_FRAME_HEADER_BASE		0xe04

struct mtk_cam_mode {
	u32 width;
	u32 height;
	u32 link_freq;
	u32 settle;
};

/* Fixed RAW10 input. SENINF runs at 208 MHz. */
static const struct mtk_cam_mode mtk_cam_modes[] = {
	{ 2304, 1728, 384000000, 21 },
	{ 4608, 3456, 360000000, 25 },
	{ 1920, 1080, 480000000, 21 },
	{ 2328, 1752, 600000000, 21 },
};

#define MTK_CAM_MAX_FORMATS (2 * ARRAY_SIZE(mtk_cam_modes))

struct mtk_cam_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

static const char * const mtk_cam_clocks[] = {
	"gals", "larb", "seninf", "cam", "camtg", "cam-seninf", "camsv0",
};

struct mtk_cam_stats {
	struct video_device video;
	struct vb2_queue queue;
	struct list_head buffers;
	bool streaming;
};

struct mtk_cam {
	struct mtk_cam_hw *hw;
	struct device *dev;
	unsigned int port;
	void __iomem *input;
	void __iomem *seninf;
	void __iomem *camsv;
	void __iomem *phy;
	int irq;
	u32 lanes;
	struct mtk_cam_mode modes[ARRAY_SIZE(mtk_cam_modes)];
	unsigned int num_modes;
	const struct mtk_cam_mode *mode;
	struct v4l2_pix_format pix;

	struct v4l2_subdev bridge;
	struct media_pad pads[2];
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	struct device_link *sensor_link;
	struct video_device video;
	struct media_pad sink;
	struct mtk_cam_stats stats;
	struct vb2_queue queue;

	spinlock_t qlock; /* Protects the capture list and streaming flag. */
	struct list_head buffers;
	struct work_struct work;
	struct completion done;
	bool streaming;
	bool paused;
	bool faulted;
	bool sof_seen;
	u32 irq_status;
	u64 irq_timestamp;
	u32 sequence;
	void *header;
	dma_addr_t header_dma;
};

/*
 * Each CSI port has a fixed media path and its own format and queue. Both
 * paths feed MUX0 and share the CAMSV0 and CAM_A output engines.
 */
struct mtk_cam_hw {
	struct media_device media;
	struct v4l2_device v4l2;
	struct clk_bulk_data clks[ARRAY_SIZE(mtk_cam_clocks)];
	struct mutex lock; /* All queues, sensor (un)binding and engine ownership. */
	struct mutex isp_lock; /* Serialize worker and format queries without the queue lock. */
	struct mtk_cam *active;
	struct device *isp;
	struct device_link *isp_link;
	struct workqueue_struct *capture_wq;
	struct mtk_cam *ports[2];
	void __iomem *seninf;
	void __iomem *camsv;
	void __iomem *phy0;
	int irq;
};

static void mtk_cam_update(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static void mtk_cam_phy_enable(struct mtk_cam *cam)
{
	void __iomem *a = cam->phy;
	void __iomem *b = a + PHY_BANK_SIZE;
	unsigned int i;

	/* Each receiver combines two three-pair PHYs. Pair 2 in bank A is the clock. */
	for (i = 0; i < 2; i++) {
		void __iomem *bank = a + i * PHY_BANK_SIZE;

		mtk_cam_update(bank + PHY_CTRL, BIT(0) | BIT(5) | BIT(8) | BIT(11),
			       BIT(6) | BIT(9) | BIT(12) | (i ? 0 : BIT(11)));
		mtk_cam_update(bank + PHY_LANE_EN, 0, GENMASK(2, 0));
		mtk_cam_update(bank + PHY_EQ_D0, GENMASK(7, 4), 5 << 4);
		mtk_cam_update(bank + PHY_EQ_D1, GENMASK(23, 20), 5 << 20);
		mtk_cam_update(bank + PHY_EQ_D2, GENMASK(23, 20), 5 << 20);
		mtk_cam_update(bank + PHY_LDO, GENMASK(31, 24), 0x40 << 24);
		mtk_cam_update(bank + PHY_TERM, GENMASK(17, 16), 0);
	}

	/* Both ports use the common RX mode register in CSI0A. */
	mtk_cam_update(cam->hw->phy0 + PHY_RX_MODE, 0, 0x90);
	mtk_cam_update(a, 0, PHY_BG_EN);
	mtk_cam_update(b, 0, PHY_BG_EN);
	usleep_range(20, 40);
	mtk_cam_update(a, 0, PHY_RX_EN);
	mtk_cam_update(b, 0, PHY_RX_EN);
	usleep_range(50, 100);
}

static void mtk_cam_seninf_enable(struct mtk_cam *cam)
{
	void __iomem *s = cam->seninf;
	void __iomem *input = cam->input;
	u32 mux;

	mtk_cam_phy_enable(cam);
	writel(0, s + SENINF_MUX_INT_EN);
	mtk_cam_update(s + SENINF_TOP_CTRL, BIT(31), BIT(10) | BIT(11));
	mtk_cam_update(s + SENINF_TOP_PHY(cam->port), BIT(0) | GENMASK(10, 8), BIT(31) | (2 << 8));
	mtk_cam_update(input + SENINF_CSI_LANES, GENMASK(31, 24), cam->lanes);

	writel(BIT(0), input + SENINF_CTRL);
	writel(BIT(6), input + SENINF_CTRL_EXT);
	writel(0, input + SENINF_CSI_INT_EN);
	writel(0, input + SENINF_CSI_DPCM);
	writel(cam->mode->settle << 8, input + SENINF_CSI_DELAY);
	mtk_cam_update(input + SENINF_CSI_CTRL, BIT(7), BIT(27) | BIT(16) | GENMASK(4, 0));
	mtk_cam_update(input + SENINF_CSI_RESYNC, GENMASK(11, 10) | GENMASK(2, 0), 3);
	mtk_cam_update(input + SENINF_CSI_HS_TRAIL, GENMASK(10, 0), 0);
	writel(0x1dff00, input + SENINF_CSI_DPHY_SYNC);
	mtk_cam_update(input + SENINF_CSI_SPARE, BIT(0), 0);
	mtk_cam_update(input + SENINF_CTRL, 0, BIT(7));
	udelay(1);
	mtk_cam_update(input + SENINF_CTRL, BIT(7), 0);
	writel(0, input + SENINF_CSI_INT_EN);

	/* Route SENINF0 (CSI0) or SENINF2 (CSI1) to MUX0, then to CAMSV0. */
	writel(cam->port ? 0x00043012 : 0x00043210, s + SENINF_TOP_MUX);
	writel(0x76543012, s + SENINF_TOP_CAM_MUX);
	mtk_cam_update(s + SENINF_MUX_CTRL_EXT, BIT(4) | GENMASK(1, 0), BIT(0));
	mux = BIT(31) | BIT(29) | (0x1b << 22) | (0x1f << 16) | (8 << 12) | BIT(7);
	writel(mux | GENMASK(1, 0), s + SENINF_MUX_CTRL);
	udelay(1);
	writel(mux, s + SENINF_MUX_CTRL);
	writel(0xc2000, s + SENINF_MUX_SPARE);
	writel(0, s + SENINF_MUX_INT_EN);
}

static void mtk_cam_seninf_disable(struct mtk_cam *cam)
{
	void __iomem *s = cam->seninf;
	void __iomem *input = cam->input;

	writel(0, input + SENINF_CSI_CTRL);
	writel(GENMASK(1, 0), s + SENINF_MUX_CTRL);
	writel(0, s + SENINF_MUX_CTRL);
	writel(0, input + SENINF_CTRL);
	writel(0, input + SENINF_CTRL_EXT);
	writel(0x76543210, s + SENINF_TOP_CAM_MUX);
	writel(0x00043210, s + SENINF_TOP_MUX);
	writel(0, s + SENINF_TOP_PHY(cam->port));
	writel(0, s + SENINF_TOP_CTRL);
	mtk_cam_update(cam->phy, PHY_RX_EN | PHY_BG_EN, 0);
	mtk_cam_update(cam->phy + PHY_BANK_SIZE, PHY_RX_EN | PHY_BG_EN, 0);
}

/* The statistics queue is optional and never backpressures image capture. */
static void mtk_cam_stats_done(struct mtk_cam *cam, const struct mt6763_isp_frame *frame,
			       u32 sequence)
{
	struct mtk_cam_stats *stats = &cam->stats;
	struct mtk_cam_buf *buf;
	struct vb2_buffer *vb;
	u8 *dst;

	if (!stats->streaming || list_empty(&stats->buffers) || !frame->aao || !frame->afo)
		return;

	buf = list_first_entry(&stats->buffers, struct mtk_cam_buf, list);
	list_del(&buf->list);
	vb = &buf->vb.vb2_buf;
	dst = vb2_plane_vaddr(vb, 0);
	memcpy(dst, frame->aao, MT6763_AAO_BYTES);
	memcpy(dst + MT6763_AAO_BYTES, frame->afo, MT6763_AFO_BYTES);
	vb->timestamp = frame->timestamp;
	buf->vb.sequence = sequence;
	buf->vb.field = V4L2_FIELD_NONE;
	vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
}

/*
 * CAM_A can be a module while SENINF is built in. Keep only a device
 * reference between calls. Never block on driver removal from the worker
 * that streamoff and system suspend wait for.
 */
static const struct mt6763_isp_ops *mtk_cam_lock_isp(struct mtk_cam_hw *hw)
{
	struct device *dev = hw->isp;
	const struct mt6763_isp_ops *ops = NULL;

	mutex_lock(&hw->isp_lock);
	if (!dev || !device_trylock(dev)) {
		mutex_unlock(&hw->isp_lock);
		return NULL;
	}

	if (device_is_bound(dev) && !strcmp(dev->driver->name, "mtk-isp-mt6763"))
		ops = dev_get_drvdata(dev);
	if (!ops) {
		device_unlock(dev);
		mutex_unlock(&hw->isp_lock);
	}

	return ops;
}

static void mtk_cam_unlock_isp(struct mtk_cam_hw *hw)
{
	device_unlock(hw->isp);
	mutex_unlock(&hw->isp_lock);
}

static void mtk_cam_frame_sync(void *priv, u32 sequence)
{
	struct mtk_cam *cam = priv;
	struct v4l2_event event = {
		.type = V4L2_EVENT_FRAME_SYNC,
		.u.frame_sync.frame_sequence = sequence,
	};

	v4l2_subdev_notify_event(&cam->bridge, &event);
}

static bool mtk_cam_more(void *priv)
{
	struct mtk_cam *cam = priv;
	bool more;

	spin_lock(&cam->qlock);
	more = cam->streaming && !list_is_singular(&cam->buffers) && !list_empty(&cam->buffers);
	spin_unlock(&cam->qlock);
	return more;
}

static int mtk_cam_store(struct mtk_cam *cam, struct vb2_buffer *vb,
			 const struct mt6763_isp_frame *frame)
{
	struct dma_buf *dbuf = vb->planes[0].dbuf;
	struct iosys_map map;
	void *dst;
	int ret;

	if (vb2_plane_size(vb, 0) < cam->pix.sizeimage)
		return -EINVAL;

	/* CAM_A writes only to its private, guarded IOMMU mapping. */
	if (dbuf) {
		ret = dma_buf_vmap_unlocked(dbuf, &map);
		if (ret)
			return ret;
		ret = -EOPNOTSUPP;
		if (map.is_iomem)
			goto unmap;
		ret = dma_buf_begin_cpu_access(dbuf, DMA_TO_DEVICE);
		if (ret)
			goto unmap;
		dst = map.vaddr;
	} else {
		dst = vb2_plane_vaddr(vb, 0);
		if (!dst)
			return -EFAULT;
	}

	frame->unpack(frame->pixels, dst, cam->pix.width, cam->pix.height);
	if (!dbuf)
		return 0;

	ret = dma_buf_end_cpu_access(dbuf, DMA_TO_DEVICE);
unmap:
	dma_buf_vunmap_unlocked(dbuf, &map);
	return ret;
}

/* Return statistics before their image, with the same sequence and timestamp. */
static int mtk_cam_deliver(void *priv, const struct mt6763_isp_frame *frame)
{
	struct mtk_cam *cam = priv;
	struct mtk_cam_buf *buf;
	struct vb2_buffer *vb;
	int ret;

	spin_lock(&cam->qlock);
	buf = list_first_entry(&cam->buffers, struct mtk_cam_buf, list);
	spin_unlock(&cam->qlock);
	vb = &buf->vb.vb2_buf;
	ret = mtk_cam_store(cam, vb, frame);
	if (ret)
		return ret;

	vb->timestamp = frame->timestamp;
	buf->vb.sequence = cam->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	spin_lock(&cam->qlock);
	list_del(&buf->list);
	mtk_cam_stats_done(cam, frame, buf->vb.sequence);
	spin_unlock(&cam->qlock);
	vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
	return 0;
}

static int mtk_cam_isp_capture(struct mtk_cam *cam)
{
	const struct mt6763_isp_ops *ops = mtk_cam_lock_isp(cam->hw);
	struct mt6763_isp_job job = {
		.priv = cam,
		.sequence = cam->sequence,
		.output_width = cam->pix.width,
		.output_height = cam->pix.height,
		.sof = mtk_cam_frame_sync,
		.more = mtk_cam_more,
		.deliver = mtk_cam_deliver,
	};
	int ret;

	if (!ops)
		return -ENODEV;

	/*
	 * Hold the stream lock for the entire job, but let format queries
	 * and unbind proceed while we wait for frames. The ISP's remove
	 * callback stops rearming and waits for this job to drain.
	 */
	if (!mutex_trylock(ops->stream_lock)) {
		mtk_cam_unlock_isp(cam->hw);
		return -EBUSY;
	}
	mtk_cam_unlock_isp(cam->hw);
	spin_lock(&cam->qlock);
	job.statistics = cam->stats.streaming;
	spin_unlock(&cam->qlock);
	ret = ops->capture(cam->hw->isp, cam->mode->width, cam->mode->height,
			   cam->pix.pixelformat, cam->pix.bytesperline, &job);
	mutex_unlock(ops->stream_lock);
	return ret;
}

static u32 mtk_cam_size(const struct mtk_cam_mode *mode)
{
	return mode->width * mode->height;
}

static int mtk_cam_sv_reset(struct mtk_cam *cam)
{
	void __iomem *v = cam->camsv;
	u32 val;
	int ret;

	writel(0, v + CAMSV_INT_EN);
	writel(0, v + CAMSV_TG_VF_CON);
	writel(0, v + CAMSV_TG_SEN_MODE);
	writel(CAMSV_DB_EN | CAMSV_TG_EN, v + CAMSV_MODULE_EN);
	writel(CAMSV_SW_RST, v + CAMSV_SW_CTL);
	writel(0, v + CAMSV_SW_CTL);
	writel(CAMSV_IMGO_RST, v + CAMSV_SW_CTL);
	ret = readl_poll_timeout(v + CAMSV_SW_CTL, val, val & CAMSV_IMGO_ACK, 10, 1000);
	writel(0, v + CAMSV_SW_CTL);

	return ret;
}

static void mtk_cam_sv_setup(struct mtk_cam *cam)
{
	void __iomem *v = cam->camsv;

	writel(CAMSV_CLK_IMGO | CAMSV_CLK_PAK | CAMSV_CLK_TG, v + CAMSV_CLK_EN);
	writel(CAMSV_DB_EN | CAMSV_TG_EN, v + CAMSV_MODULE_EN);
	writel(CAMSV_FMT_RAW10, v + CAMSV_FMT_SEL);
	writel(cam->mode->width << 16, v + CAMSV_TG_GRAB_PXL);
	writel(cam->mode->height << 16, v + CAMSV_TG_GRAB_LIN);
	writel(BIT(12), v + CAMSV_TG_PATH);
}

static int mtk_cam_sv_arm(struct mtk_cam *cam, dma_addr_t addr)
{
	const struct mtk_cam_mode *mode = cam->mode;
	void __iomem *v = cam->camsv;
	u32 en = CAMSV_DB_EN | CAMSV_TG_EN | CAMSV_PAK_EN;

	/* CAMSV has a 32-bit image base and no high address extension. */
	if (!IS_ALIGNED(addr, 16) || addr > U32_MAX - (mtk_cam_size(mode) - 1))
		return -EINVAL;

	mtk_cam_sv_setup(cam);
	/*
	 * Reset enables all seven frame headers with base address zero.
	 * Disable those writes and give them a separate, mapped scratch
	 * page before enabling any image DMA.
	 */
	writel(0, v + CAMSV_FRAME_HEADER_EN);
	writel(lower_32_bits(cam->header_dma), v + CAMSV_FRAME_HEADER_BASE);
	writel(en, v + CAMSV_MODULE_EN);
	writel(CAMSV_PAK_RAW8, v + CAMSV_PAK);
	writel(mode->width - 1, v + CAMSV_IMGO_XSIZE);
	writel(mode->height - 1, v + CAMSV_IMGO_YSIZE);
	writel(0xb0000 | mode->width, v + CAMSV_IMGO_STRIDE);
	writel(0x80000080, v + CAMSV_IMGO_CON);
	writel(0x00800080, v + CAMSV_IMGO_CON2);
	writel(lower_32_bits(addr), v + CAMSV_IMGO_BASE);
	writel(BIT(0), v + CAMSV_TG_SEN_MODE);
	if (readl(v + CAMSV_FRAME_HEADER_EN) ||
	    readl(v + CAMSV_FRAME_HEADER_BASE) != cam->header_dma ||
	    readl(v + CAMSV_IMGO_BASE) != addr ||
	    readl(v + CAMSV_IMGO_XSIZE) != mode->width - 1 ||
	    readl(v + CAMSV_IMGO_YSIZE) != mode->height - 1 ||
	    (readl(v + CAMSV_IMGO_STRIDE) & GENMASK(15, 0)) != mode->width)
		return -EIO;

	/* INT_STATUS is read-to-clear. Discard events from the previous grab. */
	readl(v + CAMSV_INT_STATUS);
	reinit_completion(&cam->done);
	cam->sof_seen = false;
	enable_irq(cam->irq);
	writel(CAMSV_IRQ_SOF | CAMSV_IRQ_DONE | CAMSV_IRQ_ERRORS, v + CAMSV_INT_EN);
	writel(en | CAMSV_IMGO_EN, v + CAMSV_MODULE_EN);
	writel(BIT(0), v + CAMSV_TG_VF_CON);

	return 0;
}

static irqreturn_t mtk_cam_irq(int irq, void *data)
{
	struct mtk_cam *cam = data;
	void __iomem *v = cam->camsv;
	u32 status = readl(v + CAMSV_INT_STATUS);

	if (!(status & (CAMSV_IRQ_SOF | CAMSV_IRQ_DONE | CAMSV_IRQ_ERRORS)))
		return IRQ_NONE;

	/* One frame sync per armed buffer, including coalesced SOF/DONE. */
	if ((status & CAMSV_IRQ_SOF) && !cam->sof_seen && !cam->irq_status) {
		cam->sof_seen = true;
		mtk_cam_frame_sync(cam, cam->sequence);
	}
	if (!(status & (CAMSV_IRQ_DONE | CAMSV_IRQ_ERRORS)))
		return IRQ_HANDLED;

	writel(0, v + CAMSV_INT_EN);
	writel(0, v + CAMSV_TG_VF_CON);
	cam->irq_timestamp = ktime_get_ns();
	cam->irq_status = status;
	complete(&cam->done);

	return IRQ_HANDLED;
}

static int mtk_cam_sv_capture(struct mtk_cam *cam, struct vb2_buffer *vb)
{
	unsigned long timeout;
	int ret;

	cam->irq_status = 0;
	ret = mtk_cam_sv_arm(cam, vb2_dma_contig_plane_dma_addr(vb, 0));
	if (!ret) {
		timeout = wait_for_completion_timeout(&cam->done, msecs_to_jiffies(250));
		/* Fence a late frame IRQ before reset or buffer ownership changes. */
		disable_irq(cam->irq);
		if (!timeout)
			ret = -ETIMEDOUT;
		else if ((cam->irq_status & CAMSV_IRQ_ERRORS) ||
			 (readl(cam->camsv + CAMSV_IMGO_ERR) & GENMASK(15, 0)))
			ret = -EIO;
	}

	/*
	 * The base is double-buffered. Stop the timing generator and wait
	 * for the DMA reset acknowledgment before returning this buffer.
	 * The sensor can keep streaming while the output is unarmed.
	 */
	if (mtk_cam_sv_reset(cam))
		ret = -ETIMEDOUT;
	if (ret)
		dev_err(cam->dev, "CAMSV capture failed (%d), status %#x, TG %#x\n",
			ret, cam->irq_status, readl(cam->camsv + CAMSV_TG_STATUS));

	return ret;
}

static void mtk_cam_capture(struct work_struct *work)
{
	struct mtk_cam *cam = container_of(work, struct mtk_cam, work);
	struct mtk_cam_buf *buf;
	struct vb2_buffer *vb;
	int ret;

	spin_lock(&cam->qlock);
	if (!cam->streaming || cam->faulted || list_empty(&cam->buffers)) {
		spin_unlock(&cam->qlock);
		return;
	}
	buf = list_first_entry(&cam->buffers, struct mtk_cam_buf, list);
	spin_unlock(&cam->qlock);

	vb = &buf->vb.vb2_buf;
	if (cam->pix.pixelformat == V4L2_PIX_FMT_SGRBG10) {
		ret = mtk_cam_isp_capture(cam);
		if (!ret) {
			spin_lock(&cam->qlock);
			if (cam->streaming && !list_empty(&cam->buffers))
				queue_work(cam->hw->capture_wq, &cam->work);
			spin_unlock(&cam->qlock);
			return;
		}
	} else {
		ret = mtk_cam_sv_capture(cam, vb);
	}
	if (ret) {
		spin_lock(&cam->qlock);
		cam->faulted = true;
		if (cam->stats.streaming)
			vb2_queue_error(&cam->stats.queue);
		spin_unlock(&cam->qlock);
		vb2_queue_error(&cam->queue);
		return;
	}

	vb->timestamp = cam->irq_timestamp;
	buf->vb.sequence = cam->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	spin_lock(&cam->qlock);
	list_del(&buf->list);
	if (cam->streaming && !list_empty(&cam->buffers))
		queue_work(cam->hw->capture_wq, &cam->work);
	spin_unlock(&cam->qlock);
	vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
}

static int mtk_cam_queue_setup(struct vb2_queue *queue, unsigned int *nbufs,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct mtk_cam *cam = vb2_get_drv_priv(queue);
	u32 size = cam->pix.sizeimage;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= size ? 0 : -EINVAL;

	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int mtk_cam_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = cam->pix.sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void mtk_cam_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_cam_buf *buf = container_of(to_vb2_v4l2_buffer(vb), struct mtk_cam_buf, vb);

	spin_lock(&cam->qlock);
	list_add_tail(&buf->list, &cam->buffers);
	if (cam->streaming)
		queue_work(cam->hw->capture_wq, &cam->work);
	spin_unlock(&cam->qlock);
}

static void mtk_cam_return_buffers(struct mtk_cam *cam, enum vb2_buffer_state state)
{
	struct mtk_cam_buf *buf, *tmp;

	/* Called with queue lock held and capture work stopped. */
	list_for_each_entry_safe(buf, tmp, &cam->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static void mtk_cam_power_off(struct mtk_cam *cam)
{
	void __iomem *v = cam->camsv;

	if (mtk_cam_sv_reset(cam))
		dev_err(cam->dev, "CAMSV DMA reset timed out\n");

	writel(0, v + CAMSV_IMGO_BASE);
	writel(0, v + CAMSV_FRAME_HEADER_BASE);
	writel(CAMSV_DB_EN, v + CAMSV_MODULE_EN);
	writel(0, v + CAMSV_CLK_EN);
	mtk_cam_seninf_disable(cam);
	clk_bulk_disable_unprepare(ARRAY_SIZE(cam->hw->clks), cam->hw->clks);
	pm_runtime_put_sync(cam->dev);
	dma_free_coherent(cam->dev, PAGE_SIZE, cam->header, cam->header_dma);
}

static int mtk_cam_power_on(struct mtk_cam *cam)
{
	void __iomem *v = cam->camsv;
	u32 val;
	int ret;

	cam->header = dma_alloc_coherent(cam->dev, PAGE_SIZE, &cam->header_dma, GFP_KERNEL);
	if (!cam->header)
		return -ENOMEM;

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret < 0)
		goto free_header;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cam->hw->clks), cam->hw->clks);
	if (ret)
		goto put_pm;

	writel(CAMSV_CLK_IMGO | CAMSV_CLK_PAK | CAMSV_CLK_TG, v + CAMSV_CLK_EN);
	ret = mtk_cam_sv_reset(cam);
	if (ret)
		goto power_off;

	/* Verify the incoming geometry using the timing generator alone. */
	mtk_cam_seninf_enable(cam);
	mtk_cam_sv_setup(cam);
	writel(BIT(0), v + CAMSV_TG_SEN_MODE);
	writel(BIT(0), v + CAMSV_TG_VF_CON);
	ret = v4l2_subdev_enable_streams(cam->sensor, 0, BIT_ULL(0));
	if (ret)
		goto power_off;

	ret = readl_poll_timeout(v + CAMSV_TG_STATUS, val, (val >> 24) >= 2, 500, 250000);
	if (!ret && (readl(cam->seninf + SENINF_MUX_SIZE) !=
		     ((cam->mode->width << 16) | cam->mode->height) ||
		     readl(v + CAMSV_TG_DATA_CNT) != mtk_cam_size(cam->mode) - 1))
		ret = -EPIPE;

	if (!ret)
		ret = mtk_cam_sv_reset(cam);
	if (!ret && cam->pix.pixelformat == V4L2_PIX_FMT_SGRBG10) {
		/* CAMSV is idle. Switch MUX0 from output 2 to CAM_A (0). */
		writel(0x76543210, cam->seninf + SENINF_TOP_CAM_MUX);
		if (readl(cam->seninf + SENINF_TOP_CAM_MUX) != 0x76543210)
			ret = -EIO;
	}
	if (!ret)
		return 0;

	dev_err(cam->dev, "CSI%u frame sync failed (%d), CSI %#x, mux %#x, TG %#x\n",
		cam->port, ret, readl(cam->input + SENINF_CSI_INT_ST),
		readl(cam->seninf + SENINF_MUX_SIZE), readl(v + CAMSV_TG_DATA_CNT));
	v4l2_subdev_disable_streams(cam->sensor, 0, BIT_ULL(0));
power_off:
	mtk_cam_power_off(cam);
	return ret;

put_pm:
	pm_runtime_put_sync(cam->dev);
free_header:
	dma_free_coherent(cam->dev, PAGE_SIZE, cam->header, cam->header_dma);
	return ret;
}

static int mtk_cam_validate_format(struct mtk_cam *cam)
{
	struct v4l2_subdev_state *state;
	struct v4l2_mbus_framefmt *fmt;
	int ret = 0;

	/* The pipeline validates the sensor link. Check CAMSV against SENINF too. */
	state = v4l2_subdev_lock_and_get_active_state(&cam->bridge);
	fmt = v4l2_subdev_state_get_format(state, 1);
	if (fmt->width != cam->mode->width || fmt->height != cam->mode->height ||
	    fmt->code != MTK_CAM_CODE)
		ret = -EPIPE;
	v4l2_subdev_unlock_state(state);
	if (ret)
		return ret;

	if (v4l2_get_link_freq(&cam->sensor->entity.pads[0], 10, 8) != cam->mode->link_freq)
		return -EPIPE;

	return 0;
}

static int mtk_cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_cam *cam = vb2_get_drv_priv(q);
	int ret;

	if (!cam->sensor) {
		ret = -ENOLINK;
		goto return_buffers;
	}

	if (cam->hw->active) {
		ret = -EBUSY;
		goto return_buffers;
	}

	ret = video_device_pipeline_alloc_start(&cam->video);
	if (ret)
		goto return_buffers;

	ret = mtk_cam_validate_format(cam);
	if (ret)
		goto stop_pipeline;

	ret = mtk_cam_power_on(cam);
	if (ret)
		goto stop_pipeline;

	/* The IRQ stays disabled until this queue arms a buffer. */
	WRITE_ONCE(cam->hw->active, cam);
	cam->sequence = 0;
	cam->faulted = false;
	spin_lock(&cam->qlock);
	cam->streaming = true;
	spin_unlock(&cam->qlock);
	queue_work(cam->hw->capture_wq, &cam->work);

	return 0;

stop_pipeline:
	video_device_pipeline_stop(&cam->video);
return_buffers:
	mtk_cam_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_cam_quiesce(struct mtk_cam *cam)
{
	spin_lock(&cam->qlock);
	cam->streaming = false;
	spin_unlock(&cam->qlock);
	cancel_work_sync(&cam->work);
	v4l2_subdev_disable_streams(cam->sensor, 0, BIT_ULL(0));
	mtk_cam_power_off(cam);
}

static void mtk_cam_stop_streaming(struct vb2_queue *q)
{
	struct mtk_cam *cam = vb2_get_drv_priv(q);

	if (cam->streaming || cam->paused) {
		if (cam->streaming)
			mtk_cam_quiesce(cam);
		cam->paused = false;
		WRITE_ONCE(cam->hw->active, NULL);
		if (cam->stats.streaming)
			vb2_queue_error(&cam->stats.queue);
		video_device_pipeline_stop(&cam->video);
	}
	mtk_cam_return_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mtk_cam_queue_ops = {
	.queue_setup = mtk_cam_queue_setup,
	.buf_prepare = mtk_cam_buf_prepare,
	.buf_queue = mtk_cam_buf_queue,
	.start_streaming = mtk_cam_start_streaming,
	.stop_streaming = mtk_cam_stop_streaming,
};

static int mtk_cam_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_CAM_NAME);
	strscpy(cap->card, video_devdata(file)->name);
	return 0;
}

/*
 * Filter per sensor. The full-resolution mode can exceed the CAM_A
 * single-pipe limit even when the same sensor supports smaller modes.
 */
static unsigned int mtk_cam_formats(struct mtk_cam *cam, u32 fourcc,
				    struct v4l2_pix_format *formats)
{
	const struct mt6763_isp_ops *ops = NULL;
	unsigned int i, n = 0;

	if (fourcc == V4L2_PIX_FMT_SGRBG10) {
		ops = mtk_cam_lock_isp(cam->hw);
		if (!ops)
			return 0;
	} else if (fourcc != V4L2_PIX_FMT_SGRBG8) {
		return 0;
	}

	for (i = 0; i < cam->num_modes; i++) {
		const struct mtk_cam_mode *mode = &cam->modes[i];
		u32 stride = mode->width;
		u32 format;

		if (ops && (ops->format(mode->width, mode->height, &format, &stride) ||
			    format != fourcc || stride != mode->width * 2))
			continue;

		formats[n++] = (struct v4l2_pix_format) {
			.width = mode->width,
			.height = mode->height,
			.pixelformat = fourcc,
			.field = V4L2_FIELD_NONE,
			.bytesperline = stride,
			.sizeimage = stride * mode->height,
			.colorspace = V4L2_COLORSPACE_RAW,
			.quantization = V4L2_QUANTIZATION_FULL_RANGE,
			.xfer_func = V4L2_XFER_FUNC_NONE,
		};
	}
	if (ops && ops->resize) {
		unsigned int native = n;

		for (i = 0; i < native; i++) {
			struct v4l2_pix_format scaled = formats[i];
			u32 height = mt6763_isp_scaled_height(scaled.width, scaled.height);
			unsigned int j;

			if (!height)
				continue;
			for (j = native; j < n; j++)
				if (formats[j].height == height)
					break;
			if (j < n)
				continue;
			scaled.width = 1280;
			scaled.height = height;
			scaled.bytesperline = scaled.width * 2;
			scaled.sizeimage = scaled.bytesperline * height;
			formats[n++] = scaled;
		}
	}
	if (ops)
		mtk_cam_unlock_isp(cam->hw);

	return n;
}

static int mtk_cam_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *fmt)
{
	struct v4l2_pix_format formats[MTK_CAM_MAX_FORMATS];
	struct mtk_cam *cam = video_drvdata(file);

	if (fmt->mbus_code && fmt->mbus_code != MTK_CAM_CODE)
		return -EINVAL;

	if (!fmt->index)
		fmt->pixelformat = V4L2_PIX_FMT_SGRBG8;
	else if (fmt->index == 1 && mtk_cam_formats(cam, V4L2_PIX_FMT_SGRBG10, formats))
		fmt->pixelformat = V4L2_PIX_FMT_SGRBG10;
	else
		return -EINVAL;

	return 0;
}

static int mtk_cam_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *size)
{
	struct v4l2_pix_format formats[MTK_CAM_MAX_FORMATS];
	struct mtk_cam *cam = video_drvdata(file);

	if (size->index >= mtk_cam_formats(cam, size->pixel_format, formats))
		return -EINVAL;

	size->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	size->discrete.width = formats[size->index].width;
	size->discrete.height = formats[size->index].height;
	return 0;
}

static const struct mtk_cam_mode *mtk_cam_find_mode(struct mtk_cam *cam, u32 width, u32 height)
{
	return v4l2_find_nearest_size(cam->modes, cam->num_modes, width, height, width, height);
}

static int mtk_cam_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_cam *cam = video_drvdata(file);

	f->fmt.pix = cam->pix;
	return 0;
}

static void mtk_cam_choose_fmt(struct mtk_cam *cam, struct v4l2_pix_format *pix)
{
	struct v4l2_pix_format formats[MTK_CAM_MAX_FORMATS];
	unsigned int n;

	n = mtk_cam_formats(cam, pix->pixelformat, formats);
	if (!n)
		n = mtk_cam_formats(cam, V4L2_PIX_FMT_SGRBG8, formats);

	*pix = *v4l2_find_nearest_size(formats, n, width, height, pix->width, pix->height);
}

static int mtk_cam_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	mtk_cam_choose_fmt(video_drvdata(file), &f->fmt.pix);
	return 0;
}

static int mtk_cam_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_cam *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->queue) || cam->stats.streaming)
		return -EBUSY;

	mtk_cam_choose_fmt(cam, &f->fmt.pix);
	/*
	 * CAMSV writes the vb2 allocation directly. CAM_A writes a private
	 * packed image and the CPU expands it into this queue. Keep that
	 * intermediate buffer cached for metering, autofocus and DIP input.
	 * The queue lock and busy check above exclude live allocations.
	 */
	cam->queue.mem_ops = f->fmt.pix.pixelformat == V4L2_PIX_FMT_SGRBG10 ?
			     &vb2_vmalloc_memops : &vb2_dma_contig_memops;
	cam->pix = f->fmt.pix;
	/* RRZO scales after SENINF. The bridge and sensor stay full size. */
	if (cam->pix.width == 1280 && cam->pix.height == 960)
		cam->mode = mtk_cam_find_mode(cam, 2304, 1728);
	else
		cam->mode = mtk_cam_find_mode(cam, cam->pix.width, cam->pix.height);
	return 0;
}

static const struct v4l2_ioctl_ops mtk_cam_ioctls = {
	.vidioc_querycap = mtk_cam_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_cam_enum_fmt,
	.vidioc_enum_framesizes = mtk_cam_enum_framesizes,
	.vidioc_g_fmt_vid_cap = mtk_cam_get_fmt,
	.vidioc_s_fmt_vid_cap = mtk_cam_set_fmt,
	.vidioc_try_fmt_vid_cap = mtk_cam_try_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_remove_bufs = vb2_ioctl_remove_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations mtk_cam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int mtk_stats_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
				 unsigned int *planes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	if (*planes)
		return *planes == 1 && sizes[0] >= MT6763_STATS_BYTES ? 0 : -EINVAL;

	*planes = 1;
	sizes[0] = MT6763_STATS_BYTES;
	return 0;
}

static int mtk_stats_prepare(struct vb2_buffer *vb)
{
	if (vb2_plane_size(vb, 0) < MT6763_STATS_BYTES || !vb2_plane_vaddr(vb, 0))
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, MT6763_STATS_BYTES);
	return 0;
}

static void mtk_stats_queue(struct vb2_buffer *vb)
{
	struct mtk_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_cam_buf *buf = container_of(to_vb2_v4l2_buffer(vb), struct mtk_cam_buf, vb);

	spin_lock(&cam->qlock);
	list_add_tail(&buf->list, &cam->stats.buffers);
	spin_unlock(&cam->qlock);
}

static void mtk_stats_return(struct mtk_cam *cam, enum vb2_buffer_state state)
{
	struct mtk_cam_buf *buf, *tmp;
	LIST_HEAD(buffers);

	spin_lock(&cam->qlock);
	cam->stats.streaming = false;
	list_splice_init(&cam->stats.buffers, &buffers);
	spin_unlock(&cam->qlock);

	list_for_each_entry_safe(buf, tmp, &buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int mtk_stats_start(struct vb2_queue *q, unsigned int count)
{
	struct mtk_cam *cam = vb2_get_drv_priv(q);
	const struct mt6763_isp_ops *ops;
	int ret = -EPIPE;

	/* Configure statistics before the first image, never midway through a job. */
	if (cam->streaming || cam->paused) {
		ret = -EBUSY;
		goto fail;
	}
	if (!cam->sensor || cam->pix.pixelformat != V4L2_PIX_FMT_SGRBG10)
		goto fail;

	ops = mtk_cam_lock_isp(cam->hw);
	if (ops) {
		ret = ops->statistics ? 0 : -EOPNOTSUPP;
		mtk_cam_unlock_isp(cam->hw);
	}
	if (ret)
		goto fail;

	spin_lock(&cam->qlock);
	cam->stats.streaming = true;
	spin_unlock(&cam->qlock);
	return 0;

fail:
	mtk_stats_return(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_stats_stop(struct vb2_queue *q)
{
	mtk_stats_return(vb2_get_drv_priv(q), VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mtk_stats_ops = {
	.queue_setup = mtk_stats_queue_setup,
	.buf_prepare = mtk_stats_prepare,
	.buf_queue = mtk_stats_queue,
	.start_streaming = mtk_stats_start,
	.stop_streaming = mtk_stats_stop,
};

static int mtk_stats_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *fmt)
{
	if (fmt->index)
		return -EINVAL;
	fmt->pixelformat = V4L2_META_FMT_MT6763_3A;
	return 0;
}

static int mtk_stats_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.meta = (struct v4l2_meta_format) {
		.dataformat = V4L2_META_FMT_MT6763_3A,
		.buffersize = MT6763_STATS_BYTES,
	};
	return 0;
}

static const struct v4l2_ioctl_ops mtk_stats_ioctls = {
	.vidioc_querycap = mtk_cam_querycap,
	.vidioc_enum_fmt_meta_cap = mtk_stats_enum_fmt,
	.vidioc_g_fmt_meta_cap = mtk_stats_fmt,
	.vidioc_s_fmt_meta_cap = mtk_stats_fmt,
	.vidioc_try_fmt_meta_cap = mtk_stats_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_remove_bufs = vb2_ioctl_remove_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static int mtk_cam_register_stats(struct mtk_cam *cam)
{
	struct video_device *video = &cam->stats.video;
	struct vb2_queue *q = &cam->stats.queue;
	int ret;

	INIT_LIST_HEAD(&cam->stats.buffers);
	q->type = V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP;
	q->drv_priv = cam;
	q->ops = &mtk_stats_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->buf_struct_size = sizeof(struct mtk_cam_buf);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &cam->hw->lock;
	q->min_queued_buffers = 1;
	q->dev = cam->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	snprintf(video->name, sizeof(video->name), "mt6763-isp-stats%u", cam->port);
	video->v4l2_dev = &cam->hw->v4l2;
	video->fops = &mtk_cam_fops;
	video->ioctl_ops = &mtk_stats_ioctls;
	video->release = video_device_release_empty;
	video->lock = &cam->hw->lock;
	video->queue = q;
	video->device_caps = V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(video, cam);

	return video_register_device(video, VFL_TYPE_VIDEO, -1);
}

static void mtk_cam_bridge_set_state(struct v4l2_subdev_state *state,
				     const struct mtk_cam_mode *mode)
{
	struct v4l2_mbus_framefmt *sink = v4l2_subdev_state_get_format(state, 0);

	*sink = (struct v4l2_mbus_framefmt) {
		.width = mode->width,
		.height = mode->height,
		.code = MTK_CAM_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
	*v4l2_subdev_state_get_format(state, 1) = *sink;
}

static int mtk_cam_bridge_init_state(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state)
{
	struct mtk_cam *cam = container_of(sd, struct mtk_cam, bridge);

	mtk_cam_bridge_set_state(state, &cam->modes[0]);
	return 0;
}

static int mtk_cam_bridge_enum_code(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MTK_CAM_CODE;
	return 0;
}

static int mtk_cam_bridge_enum_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	struct mtk_cam *cam = container_of(sd, struct mtk_cam, bridge);
	const struct mtk_cam_mode *mode;

	if (fse->index >= cam->num_modes || fse->code != MTK_CAM_CODE)
		return -EINVAL;

	mode = &cam->modes[fse->index];
	fse->min_width = mode->width;
	fse->max_width = mode->width;
	fse->min_height = mode->height;
	fse->max_height = mode->height;
	return 0;
}

static int mtk_cam_bridge_set_fmt(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_format *fmt)
{
	struct mtk_cam *cam = container_of(sd, struct mtk_cam, bridge);
	const struct mtk_cam_mode *mode;

	if (fmt->pad)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && media_entity_is_streaming(&sd->entity))
		return -EBUSY;

	mode = mtk_cam_find_mode(cam, fmt->format.width, fmt->format.height);
	mtk_cam_bridge_set_state(state, mode);
	fmt->format = *v4l2_subdev_state_get_format(state, 0);
	return 0;
}

static const struct v4l2_subdev_pad_ops mtk_cam_bridge_pad_ops = {
	.enum_mbus_code = mtk_cam_bridge_enum_code,
	.enum_frame_size = mtk_cam_bridge_enum_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_cam_bridge_set_fmt,
};

static int mtk_cam_subscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
				   struct v4l2_event_subscription *sub)
{
	if (sub->type != V4L2_EVENT_FRAME_SYNC || sub->id)
		return -EINVAL;

	return v4l2_event_subscribe(fh, sub, 32, NULL);
}

static const struct v4l2_subdev_core_ops mtk_cam_bridge_core_ops = {
	.subscribe_event = mtk_cam_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops mtk_cam_bridge_ops = {
	.core = &mtk_cam_bridge_core_ops,
	.pad = &mtk_cam_bridge_pad_ops,
};

static const struct v4l2_subdev_internal_ops mtk_cam_bridge_internal_ops = {
	.init_state = mtk_cam_bridge_init_state,
};

static const struct media_entity_operations mtk_cam_bridge_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int mtk_cam_register_bridge(struct mtk_cam *cam)
{
	struct v4l2_subdev *sd = &cam->bridge;
	int ret;

	v4l2_subdev_init(sd, &mtk_cam_bridge_ops);
	sd->internal_ops = &mtk_cam_bridge_internal_ops;
	sd->owner = THIS_MODULE;
	sd->dev = cam->dev;
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &mtk_cam_bridge_entity_ops;
	snprintf(sd->name, sizeof(sd->name), "mt6763-seninf%u", cam->port * 2);
	cam->pads[0].flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	cam->pads[1].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sd->entity, ARRAY_SIZE(cam->pads), cam->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		return ret;

	return v4l2_device_register_subdev(&cam->hw->v4l2, sd);
}

static int mtk_cam_register_video(struct mtk_cam *cam)
{
	struct video_device *video = &cam->video;
	struct vb2_queue *q = &cam->queue;
	int ret;

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = cam;
	q->ops = &mtk_cam_queue_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_cam_buf);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &cam->hw->lock;
	q->min_queued_buffers = 1;
	q->dev = cam->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	strscpy(video->name, cam->port ? "mt6763-camsv0-csi1" : "mt6763-camsv0");
	video->v4l2_dev = &cam->hw->v4l2;
	video->fops = &mtk_cam_fops;
	video->ioctl_ops = &mtk_cam_ioctls;
	video->release = video_device_release_empty;
	video->lock = &cam->hw->lock;
	video->queue = q;
	video->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	cam->sink.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	video_set_drvdata(video, cam);
	ret = media_entity_pads_init(&video->entity, 1, &cam->sink);
	if (ret)
		return ret;

	ret = video_register_device(video, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	ret = media_create_pad_link(&cam->bridge.entity, 1, &video->entity, 0,
				    MTK_CAM_LINK_FLAGS);
	if (ret)
		vb2_video_unregister_device(video);

	return ret;
}

static int mtk_cam_bound(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
			 struct v4l2_async_connection *asc)
{
	struct mtk_cam *cam = container_of(nf, struct mtk_cam, notifier);
	int ret;

	if (sd->entity.num_pads != 1 || !(sd->entity.pads[0].flags & MEDIA_PAD_FL_SOURCE))
		return -EINVAL;

	/* Stop streaming before the sensor powers down, and resume it last. */
	cam->sensor_link = device_link_add(cam->dev, sd->dev, DL_FLAG_STATELESS);
	if (!cam->sensor_link)
		return -EINVAL;

	ret = media_create_pad_link(&sd->entity, 0, &cam->bridge.entity, 0,
				    MTK_CAM_LINK_FLAGS);
	if (ret) {
		device_link_del(cam->sensor_link);
		return ret;
	}

	guard(mutex)(&cam->hw->lock);
	cam->sensor = sd;
	return 0;
}

static void mtk_cam_unbind(struct v4l2_async_notifier *nf, struct v4l2_subdev *sd,
			   struct v4l2_async_connection *asc)
{
	struct mtk_cam *cam = container_of(nf, struct mtk_cam, notifier);

	guard(mutex)(&cam->hw->lock);
	if (cam->stats.streaming)
		vb2_queue_error(&cam->stats.queue);
	if (cam->streaming || cam->paused) {
		vb2_queue_error(&cam->queue);
		mtk_cam_stop_streaming(&cam->queue);
	}
	cam->sensor = NULL;
	device_link_del(cam->sensor_link);
}

static int mtk_cam_complete(struct v4l2_async_notifier *nf)
{
	struct mtk_cam *cam = container_of(nf, struct mtk_cam, notifier);

	return v4l2_device_register_subdev_nodes(&cam->hw->v4l2);
}

static const struct v4l2_async_notifier_operations mtk_cam_notify_ops = {
	.bound = mtk_cam_bound,
	.unbind = mtk_cam_unbind,
	.complete = mtk_cam_complete,
};

static int mtk_cam_parse_endpoint(struct mtk_cam *cam, struct fwnode_handle *endpoint)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct v4l2_mbus_config_mipi_csi2 *bus = &ep.bus.mipi_csi2;
	struct v4l2_async_connection *asc;
	unsigned int i, lanes = 0;
	int ret;

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	if (ret)
		return ret;

	ret = -EINVAL;
	if (bus->num_data_lanes != 4 || bus->clock_lane != 2 ||
	    bus->flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK)
		goto free_endpoint;

	for (i = 0; i < ARRAY_SIZE(mtk_cam_modes); i++) {
		unsigned int j;

		for (j = 0; j < ep.nr_of_link_frequencies; j++) {
			if (ep.link_frequencies[j] != mtk_cam_modes[i].link_freq)
				continue;
			cam->modes[cam->num_modes++] = mtk_cam_modes[i];
			break;
		}
	}
	if (!cam->num_modes)
		goto free_endpoint;
	cam->mode = &cam->modes[0];
	cam->pix.width = cam->mode->width;
	cam->pix.height = cam->mode->height;
	mtk_cam_choose_fmt(cam, &cam->pix);

	for (i = 0; i < bus->num_data_lanes; i++) {
		u32 lane = bus->data_lanes[i];

		if (lane > 4 || lane == bus->clock_lane || (lanes & BIT(lane)))
			goto free_endpoint;

		lanes |= BIT(lane);
		/* The lane crossbar numbers only the four data pairs. */
		if (lane > bus->clock_lane)
			lane--;
		cam->lanes |= lane << (24 + 2 * i);
	}

	asc = v4l2_async_nf_add_fwnode_remote(&cam->notifier, endpoint,
					      struct v4l2_async_connection);
	ret = PTR_ERR_OR_ZERO(asc);

free_endpoint:
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

/* The queue owner is published before enable_irq() and cleared after disable_irq(). */
static irqreturn_t mtk_cam_dispatch_irq(int irq, void *data)
{
	struct mtk_cam_hw *hw = data;
	struct mtk_cam *cam = READ_ONCE(hw->active);

	return cam ? mtk_cam_irq(irq, cam) : IRQ_NONE;
}

static void mtk_cam_release(struct v4l2_device *v4l2)
{
	struct mtk_cam_hw *hw = container_of(v4l2, struct mtk_cam_hw, v4l2);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hw->ports); i++) {
		struct mtk_cam *cam = hw->ports[i];

		if (!cam)
			continue;

		v4l2_subdev_cleanup(&cam->bridge);
		media_entity_cleanup(&cam->bridge.entity);
		media_entity_cleanup(&cam->video.entity);
		media_entity_cleanup(&cam->stats.video.entity);
		kfree(cam);
	}

	put_device(hw->isp);
	mutex_destroy(&hw->isp_lock);
	media_device_cleanup(&hw->media);
	mutex_destroy(&hw->lock);
	kfree(hw);
}

static void mtk_cam_unregister(struct mtk_cam_hw *hw)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hw->ports); i++) {
		struct mtk_cam *cam = hw->ports[i];

		if (!cam)
			continue;

		v4l2_async_nf_unregister(&cam->notifier);
		v4l2_async_nf_cleanup(&cam->notifier);
		if (video_is_registered(&cam->stats.video))
			vb2_video_unregister_device(&cam->stats.video);
		if (video_is_registered(&cam->video))
			vb2_video_unregister_device(&cam->video);
	}
	if (hw->isp_link)
		device_link_del(hw->isp_link);
	v4l2_device_unregister(&hw->v4l2);
	media_device_unregister(&hw->media);
	free_irq(hw->irq, hw);
	clk_bulk_put(ARRAY_SIZE(hw->clks), hw->clks);
	v4l2_device_put(&hw->v4l2);
}

static int mtk_cam_add_port(struct platform_device *pdev, struct mtk_cam_hw *hw,
			    struct fwnode_handle *endpoint)
{
	struct device *dev = &pdev->dev;
	struct fwnode_endpoint ep;
	struct mtk_cam *cam;
	int ret;

	ret = fwnode_graph_parse_endpoint(endpoint, &ep);
	if (ret)
		return ret;
	if (ep.port >= ARRAY_SIZE(hw->ports) || hw->ports[ep.port])
		return -EINVAL;

	cam = kzalloc_obj(*cam);
	if (!cam)
		return -ENOMEM;

	cam->dev = dev;
	cam->hw = hw;
	cam->port = ep.port;
	cam->seninf = hw->seninf;
	cam->input = hw->seninf + SENINF_INPUT(2 * ep.port);
	cam->camsv = hw->camsv;
	cam->irq = hw->irq;
	cam->phy = hw->phy0;
	if (ep.port) {
		struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
								   "seninf");

		if (!res || resource_size(res) < SENINF_INPUT(3)) {
			kfree(cam);
			return -EINVAL;
		}
		cam->phy = devm_platform_ioremap_resource_byname(pdev, "csi1");
		if (IS_ERR(cam->phy)) {
			ret = PTR_ERR(cam->phy);
			kfree(cam);
			return ret;
		}
	}

	spin_lock_init(&cam->qlock);
	INIT_LIST_HEAD(&cam->buffers);
	INIT_WORK(&cam->work, mtk_cam_capture);
	init_completion(&cam->done);
	v4l2_async_nf_init(&cam->notifier, &hw->v4l2);
	cam->notifier.ops = &mtk_cam_notify_ops;
	hw->ports[ep.port] = cam;

	ret = mtk_cam_parse_endpoint(cam, endpoint);
	if (ret)
		return ret;

	ret = mtk_cam_register_bridge(cam);
	if (ret)
		return ret;

	ret = mtk_cam_register_video(cam);
	if (ret || !hw->isp)
		return ret;

	return mtk_cam_register_stats(cam);
}

static struct device *mtk_cam_find_isp(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,isp", 0);
	struct platform_device *pdev;

	if (!np || !of_device_is_available(np) ||
	    !of_device_is_compatible(np, "mediatek,mt6763-isp"))
		return NULL;

	pdev = of_find_device_by_node(np);
	return pdev ? &pdev->dev : NULL;
}

static int mtk_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *seninf, *camsv, *phy0;
	struct mtk_cam_hw *hw;
	unsigned int i;
	int ret, irq;

	seninf = devm_platform_ioremap_resource_byname(pdev, "seninf");
	if (IS_ERR(seninf))
		return PTR_ERR(seninf);
	camsv = devm_platform_ioremap_resource_byname(pdev, "camsv0");
	if (IS_ERR(camsv))
		return PTR_ERR(camsv);
	phy0 = devm_platform_ioremap_resource_byname(pdev, "csi0");
	if (IS_ERR(phy0))
		return PTR_ERR(phy0);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	hw = kzalloc_obj(*hw);
	if (!hw)
		return -ENOMEM;

	hw->seninf = seninf;
	hw->camsv = camsv;
	hw->phy0 = phy0;
	hw->irq = irq;
	for (i = 0; i < ARRAY_SIZE(hw->clks); i++)
		hw->clks[i].id = mtk_cam_clocks[i];

	ret = clk_bulk_get(dev, ARRAY_SIZE(hw->clks), hw->clks);
	if (ret)
		goto free_hw;

	ret = request_irq(irq, mtk_cam_dispatch_irq, IRQF_NO_AUTOEN, MTK_CAM_NAME, hw);
	if (ret)
		goto put_clks;

	mutex_init(&hw->lock);
	hw->media.dev = dev;
	strscpy(hw->media.model, "MediaTek MT6763 camera");
	media_device_init(&hw->media);
	hw->v4l2.mdev = &hw->media;
	hw->v4l2.release = mtk_cam_release;
	ret = v4l2_device_register(dev, &hw->v4l2);
	if (ret) {
		media_device_cleanup(&hw->media);
		mutex_destroy(&hw->lock);
		free_irq(irq, hw);
		goto put_clks;
	}

	mutex_init(&hw->isp_lock);
	hw->isp = mtk_cam_find_isp(dev);
	if (hw->isp) {
		/* Quiesce the camera before suspending its optional ISP. */
		hw->isp_link = device_link_add(dev, hw->isp, DL_FLAG_STATELESS);
		if (!hw->isp_link) {
			ret = -EINVAL;
			goto unregister;
		}
	}

	/* A continuous capture may outlive a flush of the system workqueue. */
	hw->capture_wq = devm_alloc_ordered_workqueue(dev, "mt6763-camera", 0);
	if (!hw->capture_wq) {
		ret = -ENOMEM;
		goto unregister;
	}
	fwnode_graph_for_each_endpoint_scoped(dev_fwnode(dev), endpoint) {
		ret = mtk_cam_add_port(pdev, hw, endpoint);
		if (ret)
			goto unregister;
	}
	if (!hw->ports[0] && !hw->ports[1]) {
		ret = -ENODEV;
		goto unregister;
	}

	ret = media_device_register(&hw->media);
	if (ret)
		goto unregister;

	/* A missing sensor must not block registration of the other port. */
	for (i = 0; i < ARRAY_SIZE(hw->ports); i++) {
		if (!hw->ports[i])
			continue;
		ret = v4l2_async_nf_register(&hw->ports[i]->notifier);
		if (ret)
			goto unregister;
	}

	platform_set_drvdata(pdev, hw);
	return 0;

unregister:
	mtk_cam_unregister(hw);
	return ret;

put_clks:
	clk_bulk_put(ARRAY_SIZE(hw->clks), hw->clks);
free_hw:
	kfree(hw);
	return ret;
}

static void mtk_cam_remove(struct platform_device *pdev)
{
	mtk_cam_unregister(platform_get_drvdata(pdev));
}

static int mtk_cam_suspend(struct device *dev)
{
	struct mtk_cam_hw *hw = dev_get_drvdata(dev);
	struct mtk_cam *cam;

	guard(mutex)(&hw->lock);
	cam = hw->active;
	if (cam && cam->streaming) {
		/* Keep the media pipeline and queued buffers across system sleep. */
		mtk_cam_quiesce(cam);
		cam->paused = true;
	}

	return 0;
}

static int mtk_cam_resume(struct device *dev)
{
	struct mtk_cam_hw *hw = dev_get_drvdata(dev);
	struct mtk_cam *cam;
	int ret;

	guard(mutex)(&hw->lock);
	cam = hw->active;
	if (!cam || !cam->paused)
		return 0;

	ret = mtk_cam_power_on(cam);
	if (ret) {
		vb2_queue_error(&cam->queue);
		mtk_cam_stop_streaming(&cam->queue);
		return ret;
	}

	cam->paused = false;
	spin_lock(&cam->qlock);
	cam->streaming = true;
	spin_unlock(&cam->qlock);
	queue_work(cam->hw->capture_wq, &cam->work);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_cam_pm_ops, mtk_cam_suspend, mtk_cam_resume);

static const struct of_device_id mtk_cam_of_match[] = {
	{ .compatible = "mediatek,mt6763-seninf" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_cam_of_match);

static struct platform_driver mtk_cam_driver = {
	.probe = mtk_cam_probe,
	.remove = mtk_cam_remove,
	.driver = {
		.name = MTK_CAM_NAME,
		.of_match_table = mtk_cam_of_match,
		.pm = pm_sleep_ptr(&mtk_cam_pm_ops),
	},
};
module_platform_driver(mtk_cam_driver);

MODULE_IMPORT_NS("DMA_BUF");
MODULE_DESCRIPTION("MediaTek MT6763 SENINF, CAMSV and CAM_A capture");
MODULE_LICENSE("GPL");

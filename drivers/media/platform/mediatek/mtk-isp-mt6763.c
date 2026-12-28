// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 CAM_A first-pass image processor */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>
#include <linux/videodev2.h>

#include "mtk-isp-mt6763.h"

#define CAM_START		0x000
#define CAM_EN			0x004
#define CAM_DMA_EN		0x008
#define CAM_INT_EN		0x020
#define CAM_INT2_EN		0x030
#define CAM_SW_CTL		0x040
#define CAM_SW_RESET_REQ	BIT(0)
#define CAM_SW_RESET_ACK	BIT(1)
#define CAM_HW_RESET		BIT(2)
#define CAM_DATE_CODE		0x078
#define CAM_PROJECT_CODE	0x07c
#define CAM_RAW_REQ		0x0a0
#define CAM_DMA_REQ		0x0a4
#define CAM_CQ_EN		0x160
#define CAM_CQ_IDLE_CFG		BIT(4)
#define CAM_CQ_CTL(n)		(0x164 + 12 * (n))
#define CAM_CQ_THREADS		13
#define CAM_CQ_ENABLE		BIT(0)
#define CAM_TG_SEN_MODE		0x500
#define CAM_TG_VF_CON		0x504
#define CAM_TG_ENABLE		BIT(0)
#define CAM_TG_STATUS		0x53c
#define CAM_TG_STATE		GENMASK(13, 8)
#define CAM_TG_IDLE		1

struct cam_state {
	u32 date, project;
	u32 start, enabled, dma, reset;
	u32 irq, irq2, raw_req, dma_req;
	u32 cq, threads;
	u32 sensor, vf, tg;
};

static void cam_read_state(void __iomem *base, struct cam_state *s)
{
	unsigned int i;

	s->date = readl(base + CAM_DATE_CODE);
	s->project = readl(base + CAM_PROJECT_CODE);
	s->start = readl(base + CAM_START);
	s->enabled = readl(base + CAM_EN);
	s->dma = readl(base + CAM_DMA_EN);
	s->reset = readl(base + CAM_SW_CTL);
	s->irq = readl(base + CAM_INT_EN);
	s->irq2 = readl(base + CAM_INT2_EN);
	s->raw_req = readl(base + CAM_RAW_REQ);
	s->dma_req = readl(base + CAM_DMA_REQ);
	s->cq = readl(base + CAM_CQ_EN);
	s->threads = 0;
	for (i = 0; i < CAM_CQ_THREADS; i++)
		if (readl(base + CAM_CQ_CTL(i)) & CAM_CQ_ENABLE)
			s->threads |= BIT(i);
	s->sensor = readl(base + CAM_TG_SEN_MODE);
	s->vf = readl(base + CAM_TG_VF_CON);
	s->tg = FIELD_GET(CAM_TG_STATE, readl(base + CAM_TG_STATUS));
}

static bool cam_idle(const struct cam_state *s)
{
	/*
	 * SW_CTL can report reset completion while idle. CQ_EN bit 4 is
	 * set at power-up and by Android's CAM_TOP_CTRL configuration.
	 * Test each queue's enable independently and reject all other bits.
	 */
	return !s->start && !s->enabled && !s->dma && !(s->reset & ~CAM_SW_RESET_ACK) &&
	       !s->irq && !s->irq2 && !s->raw_req && !s->dma_req &&
	       !(s->cq & ~CAM_CQ_IDLE_CFG) && !s->threads && !(s->sensor & CAM_TG_ENABLE) &&
	       !(s->vf & CAM_TG_ENABLE) && s->tg == CAM_TG_IDLE;
}

/*
 * Only the CAM_A-local reset is safe here. SENINF, CAMSV, the camera
 * power domain and the LARB are shared with the sensor capture driver.
 */
static int cam_reset_idle(void __iomem *base, struct cam_state *s)
{
	u32 date = s->date, project = s->project;
	u32 ack;

	if (!cam_idle(s))
		return -EBUSY;

	cam_read_state(base, s);
	if (!cam_idle(s))
		return -EBUSY;

	writel(CAM_SW_RESET_ACK, base + CAM_SW_CTL);
	writel(CAM_SW_RESET_REQ, base + CAM_SW_CTL);
	usleep_range(1000, 1500);
	ack = readl(base + CAM_SW_CTL);
	/* Always complete the stock reset sequence and deassert the reset. */
	writel(CAM_HW_RESET, base + CAM_SW_CTL);
	writel(0, base + CAM_SW_CTL);

	cam_read_state(base, s);
	if (ack != CAM_SW_RESET_ACK)
		return -ETIMEDOUT;
	if (!cam_idle(s) || s->date != date || s->project != project)
		return -EIO;

	return 0;
}

static bool reset_test;
module_param(reset_test, bool, 0400);
MODULE_PARM_DESC(reset_test, "Verify local CAM_A reset at probe with all cameras idle");

static void cam_report(struct device *dev, const struct cam_state *s)
{
	dev_info(dev, "CAM_A date=%#x project=%#x start=%#x en=%#x dma=%#x reset=%#x\n",
		 s->date, s->project, s->start, s->enabled, s->dma, s->reset);
	dev_info(dev, "CAM_A irq=%#x/%#x req=%#x/%#x cq=%#x threads=%#x sensor=%#x vf=%#x tg=%u\n",
		 s->irq, s->irq2, s->raw_req, s->dma_req, s->cq, s->threads,
		 s->sensor, s->vf, s->tg);
}

static bool capture = true;
module_param(capture, bool, 0400);
MODULE_PARM_DESC(capture, "Expose the single-pipe IMGO RAW10 output");

static bool statistics = true;
module_param(statistics, bool, 0400);
MODULE_PARM_DESC(statistics, "Allow AAO and AFO when a statistics queue is streaming");

static bool pipeline = true;
module_param(pipeline, bool, 0400);
MODULE_PARM_DESC(pipeline, "Overlap IMGO capture with delivery to the video queue");

static bool cached_workbuf = true;
module_param(cached_workbuf, bool, 0400);
MODULE_PARM_DESC(cached_workbuf, "Use cached, independently synchronized CAM_A slots");

static bool resize = true;
module_param(resize, bool, 0400);
MODULE_PARM_DESC(resize, "Enable the RRZO preview sizes on the RAW10 video queue");

static bool timing_only;
module_param(timing_only, bool, 0400);
MODULE_PARM_DESC(timing_only, "Test a single CAM_A frame with all DMA disabled");

#define CAM_DATE_MT6763			0x20140831
#define CAM_PROJECT_MT6763		0x65990000
#define CAM_EN_TG			BIT(0)
#define CAM_EN_PAK			BIT(15)
#define CAM_DMA_IMGO			BIT(0)
#define CAM_FMT_SEL			0x00c
#define CAM_FMT_GRBG			2
#define CAM_FMT_IMGO_RAW10		(9 << 4)
#define CAM_FMT_TG_RAW10		(1 << 12)
#define CAM_FMT_P1			BIT(30)
#define CAM_SEL				0x010
#define CAM_SEL_PURE_RAW		0x02025000
#define CAM_MISC			0x014
#define CAM_MISC_P1			BIT(4)
#define CAM_INT_STATUS			0x024
#define CAM_INT_EXPDONE			BIT(3)
#define CAM_INT_HW_DONE			BIT(11)
#define CAM_INT_SOF			BIT(12)
#define CAM_INT_ERRORS			(GENMASK(8, 4) | GENMASK(26, 15) | BIT(29))
#define CAM_INT2_STATUS			0x034
#define CAM_INT2_IMGO_DONE		BIT(0)
#define CAM_FBC_IMGO			0x110
#define CAM_FBC_ENABLE			BIT(15)
#define CAM_IMGO_BASE			0x220
#define CAM_IMGO_OFFSET			0x228
#define CAM_IMGO_XSIZE			0x230
#define CAM_IMGO_YSIZE			0x234
#define CAM_IMGO_STRIDE			0x238
#define CAM_IMGO_CON			0x23c
#define CAM_IMGO_FIFO			(BIT(31) | 384)
#define CAM_IMGO_CON2			0x240
#define CAM_IMGO_HIGH			((48 << 16) | 48)
#define CAM_IMGO_CON3			0x244
#define CAM_IMGO_LOW			((24 << 16) | 24)
#define CAM_IMGO_CROP			0x248
#define CAM_IMGO_ERR			0x444
#define CAM_TG_SEN_P1			BIT(16)
#define CAM_TG_VF_SINGLE		BIT(1)
#define CAM_TG_GRAB_PXL			0x508
#define CAM_TG_GRAB_LIN			0x50c
#define CAM_TG_ERR_CTL			0x52c
#define CAM_TG_ERR_P1			BIT(5)
#define CAM_TG_DAT_NO			0x530
#define CAM_TG_FRMSIZE			0x538
#define CAM_TG_SUB_PERIOD		0x574
#define CAM_FH_EN			0xe00
#define CAM_FH_IMGO			0xe04

#define CAM_PACKED_BYTES(w)		((w) / 4 * 5)
#define CAM_PITCH(w)			ALIGN(CAM_PACKED_BYTES(w), 16)
#define CAM_MAX_PAYLOAD			(CAM_PITCH(4608) * 3456)
#define CAM_CANARY			0xa5

#include "mtk-isp-mt6763-stats.h"
#include "mtk-isp-mt6763-rrzo.h"

/* Leave a full header guard before AFO even for the largest AAO grid. */
#define CAM_AF_OFFSET			(PAGE_ALIGN(CAM_STATS_AAO_MAX) + PAGE_SIZE)

struct cam_slot {
	void *cpu;
	dma_addr_t dma;
	struct sg_table *sgt;
	size_t size;
	bool device_owned;
};

struct cam_isp {
	struct mt6763_isp_ops ops;
	struct mutex stream_lock;
	bool removing;
	void __iomem *base;
	void __iomem *uni;
	struct clk_bulk_data clocks[2];
	int irq;
	struct completion done;
	struct cam_slot slots[2];
	unsigned int active;
	bool faulted;
	bool rlb_faulted;
	u32 status, dma_status;
	u64 timestamp;
	const struct mt6763_isp_job *job;
	u32 sequence;
	u32 required;
	size_t aa_offset;
	size_t rr_offset;
	u32 rr_width, rr_height, rr_depth;
	u8 metering[MT6763_AAO_BYTES];
};

static int cam_format(u32 width, u32 height, u32 *pixelformat, u32 *stride)
{
	/* Only the fixed RAW10 modes produced by the two front ends. */
	if (!((width == 1920 && height == 1080) ||
	      (width == 2304 && height == 1728) ||
	      (width == 2328 && height == 1752) ||
	      (width == 4608 && height == 3456)))
		return -EINVAL;

	*pixelformat = V4L2_PIX_FMT_SGRBG10;
	*stride = width * sizeof(__le16);
	return 0;
}

static bool cam_match_id(const struct cam_state *s)
{
	return s->date == CAM_DATE_MT6763 && s->project == CAM_PROJECT_MT6763;
}

static void cam_mask_irqs(void __iomem *base)
{
	writel(0, base + CAM_INT_EN);
	writel(0, base + CAM_INT2_EN);
	readl(base + CAM_INT2_EN);
}

static irqreturn_t cam_irq(int irq, void *data)
{
	struct cam_isp *isp = data;
	void __iomem *base = isp->base;
	u32 status, dma;
	bool done;

	/* The two status banks are read-to-clear. */
	status = readl(base + CAM_INT_STATUS);
	dma = readl(base + CAM_INT2_STATUS);
	if (!status && !dma)
		return IRQ_NONE;

	if ((status & CAM_INT_SOF) && !(isp->status & CAM_INT_SOF) &&
	    !(status & CAM_INT_ERRORS) && isp->job->sof)
		isp->job->sof(isp->job->priv, isp->sequence);

	isp->status |= status;
	isp->dma_status |= dma;
	done = capture ? (isp->dma_status & isp->required) == isp->required :
			 isp->status & (CAM_INT_EXPDONE | CAM_INT_HW_DONE);
	if (!(status & CAM_INT_ERRORS) && (!(isp->status & CAM_INT_SOF) || !done))
		return IRQ_HANDLED;

	isp->timestamp = ktime_get_ns();
	cam_mask_irqs(base);
	writel(CAM_TG_VF_SINGLE, base + CAM_TG_VF_CON);
	complete(&isp->done);
	return IRQ_HANDLED;
}

static int cam_setup_tg(struct cam_isp *isp, u32 width, u32 height)
{
	void __iomem *base = isp->base;
	u32 fmt = CAM_FMT_P1 | CAM_FMT_TG_RAW10 | CAM_FMT_IMGO_RAW10 | CAM_FMT_GRBG;

	if (isp->rr_offset)
		fmt |= CAM_RRZO_FMT(isp->rr_depth);

	/* Program directly while idle, without a command queue or frame headers. */
	writel(0, base + CAM_DMA_EN);
	writel(0, base + CAM_FH_EN);
	writel(CAM_EN_TG, base + CAM_EN);
	writel(fmt, base + CAM_FMT_SEL);
	writel(CAM_SEL_PURE_RAW, base + CAM_SEL);
	writel(CAM_TG_SEN_P1, base + CAM_TG_SEN_MODE);
	writel(0, base + CAM_TG_SUB_PERIOD);
	writel(CAM_TG_VF_SINGLE, base + CAM_TG_VF_CON);
	writel(width << 16, base + CAM_TG_GRAB_PXL);
	writel(height << 16, base + CAM_TG_GRAB_LIN);
	writel(CAM_TG_ERR_P1, base + CAM_TG_ERR_CTL);

	if (readl(base + CAM_DMA_EN) || readl(base + CAM_FH_EN) ||
	    readl(base + CAM_EN) != CAM_EN_TG || readl(base + CAM_FMT_SEL) != fmt ||
	    readl(base + CAM_SEL) != CAM_SEL_PURE_RAW ||
	    readl(base + CAM_TG_GRAB_PXL) != width << 16 ||
	    readl(base + CAM_TG_GRAB_LIN) != height << 16)
		return -EIO;

	return 0;
}

/* Never synchronize the peer slot while it can still be receiving a frame. */
static void cam_slot_cpu(struct device *dev, struct cam_slot *slot)
{
	if (!slot->device_owned)
		return;

	invalidate_kernel_vmap_range(slot->cpu, slot->size);
	dma_sync_sgtable_for_cpu(dev, slot->sgt, DMA_BIDIRECTIONAL);
	slot->device_owned = false;
}

static void cam_slot_prepare(struct device *dev, struct cam_slot *slot)
{
	memset(slot->cpu, CAM_CANARY, slot->size);
	if (slot->sgt) {
		flush_kernel_vmap_range(slot->cpu, slot->size);
		dma_sync_sgtable_for_device(dev, slot->sgt, DMA_BIDIRECTIONAL);
		slot->device_owned = true;
	}
	dma_wmb();
}

static void cam_slot_free(struct device *dev, struct cam_slot *slot)
{
	if (slot->sgt) {
		if (slot->cpu)
			dma_vunmap_noncontiguous(dev, slot->cpu);
		dma_free_noncontiguous(dev, slot->size, slot->sgt, DMA_BIDIRECTIONAL);
	} else if (slot->cpu) {
		dma_free_coherent(dev, slot->size, slot->cpu, slot->dma);
	}
	*slot = (struct cam_slot){};
}

static void cam_free_slots(struct device *dev, struct cam_isp *isp)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(isp->slots); i++)
		cam_slot_free(dev, &isp->slots[i]);
}

/* The hardware requires a single contiguous, page-aligned 32-bit IOVA. */
static int cam_slot_alloc(struct device *dev, struct cam_slot *slot, size_t size)
{
	struct sg_table *sgt = NULL;

	if (slot->cpu && slot->size == size)
		return 0;
	cam_slot_free(dev, slot);
	slot->size = size;
	if (cached_workbuf)
		sgt = dma_alloc_noncontiguous(dev, size, DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
	if (sgt) {
		slot->sgt = sgt;
		if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < size)
			return -ERANGE;
		slot->dma = sg_dma_address(sgt->sgl);
		slot->cpu = dma_vmap_noncontiguous(dev, size, sgt);
		if (slot->cpu) {
			slot->device_owned = true;
			cam_slot_cpu(dev, slot);
		} else {
			cam_slot_free(dev, slot);
		}
	}
	if (!slot->cpu) {
		slot->size = size;
		slot->cpu = dma_alloc_coherent(dev, size, &slot->dma, GFP_KERNEL);
		if (!slot->cpu)
			return -ENOMEM;
	}
	if (!slot->dma || !IS_ALIGNED(slot->dma, PAGE_SIZE) ||
	    slot->dma > U32_MAX - (size - 1))
		return -ERANGE;
	return 0;
}

/*
 * Keep device addresses private even when the video queue imports a
 * dma-buf. Every writer has a preceding header guard and a trailing
 * guard. A second slot lets us deliver one frame while the next runs.
 */
static int cam_prepare_dma(struct device *dev, struct cam_isp *isp, u32 width, u32 height,
			   bool overlap, bool stats)
{
	u32 payload = CAM_PITCH(width) * height;
	size_t slot = PAGE_ALIGN(payload) + 2 * PAGE_SIZE;
	int ret;

	isp->active = 0;
	isp->aa_offset = stats ? slot : 0;
	if (stats)
		slot += CAM_AF_OFFSET + 2 * PAGE_SIZE;
	isp->rr_offset = 0;
	if (isp->rr_width) {
		u32 pitch = CAM_RRZO_PITCH(isp->rr_width, isp->rr_depth);

		isp->rr_offset = slot + PAGE_SIZE;
		slot += PAGE_ALIGN(pitch * isp->rr_height) + 2 * PAGE_SIZE;
	}
	if (payload > CAM_MAX_PAYLOAD)
		return -EINVAL;
	if (!overlap || isp->slots[1].size != slot)
		cam_slot_free(dev, &isp->slots[1]);
	ret = cam_slot_alloc(dev, &isp->slots[0], slot);
	if (!ret && overlap)
		ret = cam_slot_alloc(dev, &isp->slots[1], slot);
	if (ret)
		cam_free_slots(dev, isp);
	return ret;
}

static int cam_setup_imgo(struct cam_isp *isp, u32 width, u32 height)
{
	void __iomem *base = isp->base;
	u32 enable = CAM_EN_TG | CAM_EN_PAK;
	u32 dma = CAM_DMA_IMGO;
	u32 header = lower_32_bits(isp->slots[isp->active].dma);
	u32 image = header + PAGE_SIZE;
	u32 pitch = CAM_PITCH(width);
	u32 xsize = CAM_PACKED_BYTES(width) - 1;
	u32 ysize = height - 1;

	/* Only reprogram writers between single-shot triggers. */
	if (readl(base + CAM_FBC_IMGO) & CAM_FBC_ENABLE)
		return -EBUSY;

	writel(header, base + CAM_FH_IMGO);
	writel(0, base + CAM_IMGO_OFFSET);
	writel(0, base + CAM_IMGO_CROP);
	writel(xsize, base + CAM_IMGO_XSIZE);
	writel(ysize, base + CAM_IMGO_YSIZE);
	writel(pitch, base + CAM_IMGO_STRIDE);
	writel(CAM_IMGO_FIFO, base + CAM_IMGO_CON);
	writel(CAM_IMGO_HIGH, base + CAM_IMGO_CON2);
	writel(CAM_IMGO_LOW, base + CAM_IMGO_CON3);
	writel(image, base + CAM_IMGO_BASE);

	if (readl(base + CAM_FH_EN) || readl(base + CAM_FH_IMGO) != header ||
	    readl(base + CAM_IMGO_OFFSET) || readl(base + CAM_IMGO_CROP) ||
	    readl(base + CAM_IMGO_XSIZE) != xsize || readl(base + CAM_IMGO_YSIZE) != ysize ||
	    readl(base + CAM_IMGO_STRIDE) != pitch || readl(base + CAM_IMGO_BASE) != image ||
	    readl(base + CAM_DMA_EN) || (readl(base + CAM_TG_VF_CON) & CAM_TG_ENABLE))
		return -EIO;

	isp->required = CAM_INT2_IMGO_DONE;
	if (isp->aa_offset) {
		u32 aa = header + isp->aa_offset;
		int ret;

		ret = cam_stats_setup(base, width, height, aa, aa + CAM_AF_OFFSET);
		if (ret)
			return ret;
		enable |= CAM_STATS_EN;
		dma |= CAM_STATS_DMA;
		isp->required |= CAM_STATS_DONE;
	}

	if (isp->rr_offset) {
		int ret;

		ret = cam_rrzo_setup(base, width, height, isp->rr_width, isp->rr_height,
				     isp->rr_depth, header + isp->rr_offset);
		if (ret)
			return ret;
		enable |= CAM_RRZO_EN;
		dma |= CAM_RRZO_DMA;
		isp->required |= CAM_RRZO_DONE;
	}

	writel(enable, base + CAM_EN);
	if (readl(base + CAM_EN) != enable)
		return -EIO;

	writel(dma, base + CAM_DMA_EN);
	return readl(base + CAM_DMA_EN) == dma ? 0 : -EIO;
}

/*
 * The private DMA and vb2 buffers may both be uncached. Batch their
 * accesses into sequential copies, keeping all sub-word accesses in
 * cache. 256 pixels span five input cache lines and eight output lines.
 */
#define CAM_UNPACK_CHUNK	256

/* Spread two pairs of packed 10-bit samples into four 16-bit lanes. */
static u64 cam_unpack_four(u64 packed)
{
	u64 pairs = (packed & 0xfffff) | ((packed & 0xfffff00000ULL) << 12);

	return (pairs & 0x000003ff000003ffULL) |
	       ((pairs & 0x000ffc00000ffc00ULL) << 6);
}

static void cam_unpack(const u8 *src, void *dst, u32 width, u32 height)
{
	u8 packed[CAM_PACKED_BYTES(CAM_UNPACK_CHUNK)];
	unsigned int x, y, i;

	for (y = 0; y < height; y++) {
		const u8 *line = src + y * CAM_PITCH(width);

		for (x = 0; x < width; x += CAM_UNPACK_CHUNK) {
			u32 count = width - x;
			const u8 *p = packed;

			if (count > CAM_UNPACK_CHUNK)
				count = CAM_UNPACK_CHUNK;
			memcpy(packed, line + CAM_PACKED_BYTES(x), CAM_PACKED_BYTES(count));

			/*
			 * Each supported width is a multiple of eight. Read exactly
			 * ten bytes, including in the last, shorter chunk.
			 */
			for (i = 0; i < count; i += 8, p += 10) {
				u64 first = get_unaligned_le64(p);
				u64 second = get_unaligned_le64(p + 2) >> 24;

				put_unaligned_le64(cam_unpack_four(first), dst);
				put_unaligned_le64(cam_unpack_four(second), dst + 8);
				dst += 16;
			}
		}
	}
}

/* Fence and check all writer boundaries before enabling any DMA again. */
static int cam_check_guards(struct cam_isp *isp, u32 width, u32 height)
{
	const struct cam_slot *active = &isp->slots[isp->active];
	const u8 *slot = active->cpu;
	const u8 *image = slot + PAGE_SIZE;
	const u8 *end = image + CAM_PITCH(width) * height;
	const u8 *limit = slot + active->size;
	u32 scale = cam_stats_scale(width);
	u32 pitch = scale * CAM_STATS_COLS * 5;
	u32 rows = scale * CAM_STATS_ROWS;

	dma_rmb();
	if (isp->rr_offset) {
		const u8 *rr = slot + isp->rr_offset;
		u32 stride = CAM_RRZO_PITCH(isp->rr_width, isp->rr_depth);
		const u8 *tail = rr + stride * isp->rr_height;

		if (memchr_inv(rr - PAGE_SIZE, CAM_CANARY, PAGE_SIZE) ||
		    memchr_inv(tail, CAM_CANARY, limit - tail))
			return -EOVERFLOW;
		limit = rr - PAGE_SIZE;
	}
	if (isp->aa_offset) {
		const u8 *aa = slot + isp->aa_offset;
		const u8 *af = aa + CAM_AF_OFFSET;

		if (memchr_inv(aa + pitch * rows, CAM_CANARY,
			       af - aa - pitch * rows) ||
		    memchr_inv(af + CAM_STATS_AFO_SIZE, CAM_CANARY,
			       limit - af - CAM_STATS_AFO_SIZE))
			return -EOVERFLOW;
		limit = aa;
	}
	if (memchr_inv(slot, CAM_CANARY, PAGE_SIZE) ||
	    memchr_inv(end, CAM_CANARY, limit - end))
		return -EOVERFLOW;
	return 0;
}

/*
 * The binned rear mode has about 2 ms of vertical blanking. Check for
 * unwritten lines and compact statistics on the completed slot while
 * its peer is active. Only the worker switches between slots.
 */
static int cam_finish_dma(struct cam_isp *isp, u32 width, u32 height,
			  const u8 *slot, u64 timestamp, struct mt6763_isp_frame *frame)
{
	const u8 *image = slot + PAGE_SIZE;
	const u8 *aa = NULL, *af = NULL;
	unsigned int y;

	if (isp->rr_offset) {
		const u8 *rr = slot + isp->rr_offset;
		u32 stride = CAM_RRZO_PITCH(isp->rr_width, isp->rr_depth);

		for (y = 0; y < isp->rr_height; y++)
			if (!memchr_inv(rr + stride * y, CAM_CANARY, stride))
				return -ENODATA;
	}

	for (y = 0; y < height; y++)
		if (!memchr_inv(image + CAM_PITCH(width) * y, CAM_CANARY,
				CAM_PACKED_BYTES(width)))
			return -ENODATA;

	if (isp->aa_offset) {
		u32 scale = cam_stats_scale(width);
		u32 pitch = scale * CAM_STATS_COLS * 5;
		u32 rows = scale * CAM_STATS_ROWS;

		aa = slot + isp->aa_offset;
		af = aa + CAM_AF_OFFSET;
		for (y = 0; y < rows; y++)
			if (!memchr_inv(aa + y * pitch, CAM_CANARY, pitch))
				return -ENODATA;
		for (y = 0; y < CAM_STATS_ROWS; y++)
			if (!memchr_inv(af + y * CAM_STATS_AFO_PITCH, CAM_CANARY,
					CAM_STATS_AFO_PITCH))
				return -ENODATA;
		if (scale > 1) {
			cam_stats_compact(aa, isp->metering, scale);
			aa = isp->metering;
		}
	}

	*frame = (struct mt6763_isp_frame) {
		.pixels = image,
		.aao = aa,
		.afo = af,
		.timestamp = timestamp,
		.unpack = cam_unpack,
	};
	if (isp->rr_offset && isp->ops.resize) {
		frame->pixels = slot + isp->rr_offset;
		frame->unpack = cam_rrzo_unpack;
	}
	return 0;
}

static void cam_start(struct cam_isp *isp)
{
	void __iomem *base = isp->base;

	isp->status = 0;
	isp->dma_status = 0;
	isp->timestamp = 0;
	reinit_completion(&isp->done);
	readl(base + CAM_INT_STATUS);
	readl(base + CAM_INT2_STATUS);
	writel(CAM_MISC_P1, base + CAM_MISC);
	writel(CAM_TG_SEN_P1 | CAM_TG_ENABLE, base + CAM_TG_SEN_MODE);
	enable_irq(isp->irq);
	if (capture)
		writel(isp->required, base + CAM_INT2_EN);
	writel(CAM_INT_SOF | CAM_INT_ERRORS | (capture ? 0 : CAM_INT_EXPDONE | CAM_INT_HW_DONE),
	       base + CAM_INT_EN);
	writel(CAM_TG_VF_SINGLE | CAM_TG_ENABLE, base + CAM_TG_VF_CON);
}

static int cam_stop(struct device *dev, struct cam_isp *isp)
{
	void __iomem *base = isp->base;
	struct cam_state state;
	u32 value;
	int ret, ack;

	cam_mask_irqs(base);

	writel(CAM_TG_VF_SINGLE, base + CAM_TG_VF_CON);
	ret = readl_poll_timeout(base + CAM_TG_STATUS, value,
				 FIELD_GET(CAM_TG_STATE, value) == CAM_TG_IDLE, 100, 150000);
	writel(0, base + CAM_TG_SEN_MODE);
	writel(0, base + CAM_DMA_EN);
	writel(0, base + CAM_EN);
	writel(0, base + CAM_TG_VF_CON);

	/* Complete the local shutdown even on a lost sensor or IRQ timeout. */
	writel(CAM_SW_RESET_REQ, base + CAM_SW_CTL);
	ack = readl_poll_timeout(base + CAM_SW_CTL, value,
				 value == CAM_SW_RESET_ACK, 100, 100000);
	writel(CAM_HW_RESET, base + CAM_SW_CTL);
	writel(0, base + CAM_SW_CTL);
	cam_read_state(base, &state);
	if (ack || !cam_match_id(&state) || !cam_idle(&state)) {
		isp->faulted = true;
		dev_err(dev, "CAM_A reset failed, ack=%d idle=%d\n", ack, cam_idle(&state));
		if (capture)
			dev_err(dev, "CAM_A DMA quarantine until reboot\n");
		cam_report(dev, &state);
		return ack ?: -EIO;
	}

	if (capture) {
		writel(0, base + CAM_IMGO_BASE);
		writel(0, base + CAM_FH_IMGO);
		if (isp->aa_offset)
			cam_stats_clear(base);
		if (isp->rr_offset)
			cam_rrzo_clear(base);
	}

	return ret;
}

/* Disable and drain all writers before changing any of their addresses. */
static int cam_pause(void __iomem *base)
{
	u32 value;
	int ret;

	cam_mask_irqs(base);
	writel(CAM_TG_VF_SINGLE, base + CAM_TG_VF_CON);
	ret = readl_poll_timeout(base + CAM_TG_STATUS, value,
				 FIELD_GET(CAM_TG_STATE, value) == CAM_TG_IDLE, 50, 150000);
	if (ret)
		return ret;
	writel(CAM_TG_SEN_P1, base + CAM_TG_SEN_MODE);
	ret = readl_poll_timeout(base + CAM_DMA_REQ, value,
				 !value && !readl(base + CAM_RAW_REQ), 50, 20000);
	if (ret)
		return ret;
	writel(0, base + CAM_DMA_EN);
	writel(CAM_EN_TG, base + CAM_EN);
	if (readl(base + CAM_DMA_EN) || readl(base + CAM_EN) != CAM_EN_TG ||
	    ((readl(base + CAM_TG_SEN_MODE) | readl(base + CAM_TG_VF_CON)) & CAM_TG_ENABLE))
		return -EIO;

	return 0;
}

static int cam_wait(struct device *dev, struct cam_isp *isp, u32 width, u32 height)
{
	void __iomem *base = isp->base;
	u32 pixels, err;
	int ret = 0;

	if (!wait_for_completion_timeout(&isp->done, msecs_to_jiffies(350)))
		ret = -ETIMEDOUT;
	/* Fence a late IRQ before consuming results or dropping the callback. */
	disable_irq(isp->irq);
	pixels = readl(base + CAM_TG_DAT_NO);
	err = readl(base + CAM_IMGO_ERR);
	if (!ret && ((isp->status & CAM_INT_ERRORS) || pixels != width * height - 1 ||
		     (capture && (err & GENMASK(15, 0))) ||
		     (isp->rr_offset && cam_rrzo_error(base)) ||
		     (isp->aa_offset && cam_stats_error(base))))
		ret = -EIO;
	if (ret && isp->aa_offset)
		dev_err_ratelimited(dev, "CAM_A statistics error AAO=%#x AFO=%#x\n",
				    readl(base + ST_AAO_ERR_STAT), readl(base + ST_AFO_ERR_STAT));
	if (ret && isp->rr_offset)
		dev_err_ratelimited(dev, "CAM_A RRZO error %#x\n",
				    readl(base + RR_RRZO_ERR_STAT));
	if (ret || timing_only)
		dev_info_ratelimited(dev,
				     "CAM_A %s %ux%u irq=%#x/%#x tg=%#x pixels=%u size=%#x err=%#x ret=%d\n",
				     capture ? "IMGO" : "timing", width, height, isp->status,
				     isp->dma_status, readl(base + CAM_TG_STATUS), pixels,
				     readl(base + CAM_TG_FRMSIZE), err, ret);
	return ret;
}

static int cam_capture(struct device *dev, u32 width, u32 height,
		       u32 pixelformat, u32 stride, const struct mt6763_isp_job *job)
{
	struct mt6763_isp_ops *ops = dev_get_drvdata(dev);
	struct cam_isp *isp = container_of(ops, struct cam_isp, ops);
	struct mt6763_isp_frame frame;
	void __iomem *base = isp->base;
	struct cam_state state;
	u32 format, bytes, rlb = 0;
	int ret, stop;
	bool overlap;

	if (cam_format(width, height, &format, &bytes) || format != pixelformat ||
	    !job || !job->deliver || !job->more)
		return -EINVAL;
	isp->rr_width = 0;
	if (job->output_width != width || job->output_height != height) {
		if (!ops->resize || job->output_width != 1280 ||
		    !job->output_height ||
		    job->output_height != mt6763_isp_scaled_height(width, height))
			return -EINVAL;
		isp->rr_width = job->output_width;
		isp->rr_height = job->output_height;
		isp->rr_depth = 10;
		bytes = isp->rr_width * 2;
	}
	if (stride != bytes)
		return -EINVAL;
	if (job->statistics && !ops->statistics)
		return -EOPNOTSUPP;
	if (READ_ONCE(isp->removing))
		return -ENODEV;
	if (isp->faulted || (isp->rr_width && isp->rlb_faulted))
		return -EIO;
	overlap = capture && pipeline && job->more(job->priv);
	if (capture) {
		ret = cam_prepare_dma(dev, isp, width, height, overlap, job->statistics);
		if (ret)
			return ret;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(isp->clocks), isp->clocks);
	if (ret)
		goto put_pm;

	cam_read_state(base, &state);
	if (!cam_match_id(&state)) {
		ret = -ENODEV;
		goto clocks_off;
	}
	ret = cam_reset_idle(base, &state);
	if (ret)
		goto clocks_off;

	if (isp->rr_offset) {
		ret = cam_rrzo_rlb_get(isp->uni, &rlb);
		if (ret)
			goto clocks_off;
	}

	if (capture) {
		cam_slot_prepare(dev, &isp->slots[0]);
		if (overlap)
			cam_slot_prepare(dev, &isp->slots[1]);
	}
	ret = cam_setup_tg(isp, width, height);
	if (!ret && capture)
		ret = cam_setup_imgo(isp, width, height);
	if (ret) {
		dev_err_ratelimited(dev,
				    "CAM_A register check failed (%d) en=%#x dma=%#x fh=%#x fmt=%#x sel=%#x\n",
				    ret, readl(base + CAM_EN), readl(base + CAM_DMA_EN),
				    readl(base + CAM_FH_EN), readl(base + CAM_FMT_SEL),
				    readl(base + CAM_SEL));
		goto stop;
	}

	isp->job = job;
	isp->sequence = job->sequence;
	cam_start(isp);
	for (;;) {
		struct cam_slot *previous = &isp->slots[isp->active];
		u64 timestamp;

		ret = cam_wait(dev, isp, width, height);
		/* Keep the next slot armed across worker scheduling boundaries. */
		if (ret || !overlap || READ_ONCE(isp->removing) || !job->more(job->priv))
			break;

		ret = cam_pause(base);
		if (ret)
			break;
		cam_slot_cpu(dev, previous);
		ret = cam_check_guards(isp, width, height);
		if (ret)
			break;

		timestamp = isp->timestamp;
		isp->active ^= 1;
		ret = cam_setup_imgo(isp, width, height);
		if (ret)
			break;
		isp->sequence++;
		cam_start(isp);

		ret = cam_finish_dma(isp, width, height, previous->cpu, timestamp, &frame);
		if (!ret)
			ret = job->deliver(job->priv, &frame);
		if (ret) {
			/* The second slot may still be receiving its frame. */
			disable_irq(isp->irq);
			break;
		}
		cam_slot_prepare(dev, previous);
	}
stop:
	isp->job = NULL;
	stop = cam_stop(dev, isp);
	if (stop)
		ret = stop;
	if (isp->rr_offset && !isp->faulted && cam_rrzo_rlb_put(isp->uni, rlb)) {
		/* CAM_A is idle. Block further resizes but allow normal DMA cleanup. */
		dev_err(dev, "CAM_A line buffer release failed, resizing disabled\n");
		isp->rlb_faulted = true;
		ret = -EIO;
	}
	if (capture && !isp->faulted) {
		unsigned int i;
		int check;

		for (i = 0; i < ARRAY_SIZE(isp->slots); i++)
			cam_slot_cpu(dev, &isp->slots[i]);
		check = cam_check_guards(isp, width, height);
		if (!check && !ret)
			check = cam_finish_dma(isp, width, height, isp->slots[isp->active].cpu,
					       isp->timestamp, &frame);
		if (check) {
			dev_err_ratelimited(dev, "CAM_A frame integrity check failed (%d)\n",
					    check);
			ret = check;
		}
		if (!ret)
			ret = job->deliver(job->priv, &frame);
		if (isp->aa_offset)
			memset(isp->metering, 0, sizeof(isp->metering));
		for (i = 0; i < ARRAY_SIZE(isp->slots); i++) {
			struct cam_slot *slot = &isp->slots[i];

			if (slot->cpu)
				memset(slot->cpu, 0, slot->size);
		}
	}
	if (!ret && timing_only)
		ret = -ENODATA;
clocks_off:
	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clocks), isp->clocks);
put_pm:
	pm_runtime_put_sync(dev);
	return ret;
}

static_assert(CAM_STATS_AAO_SIZE == MT6763_AAO_BYTES);
static_assert(CAM_STATS_AFO_SIZE == MT6763_AFO_BYTES);
static_assert(CAM_STATS_AAO_SIZE <= PAGE_SIZE && CAM_STATS_AFO_SIZE <= PAGE_SIZE);

static int cam_probe(struct platform_device *pdev)
{
	struct cam_isp *isp;
	struct device *dev = &pdev->dev;
	struct cam_state state;
	void __iomem *base;
	int ret;

	if (capture && timing_only)
		return -EINVAL;
	if (!device_iommu_mapped(dev) || (capture && !dev_dma_iommu(dev)))
		return dev_err_probe(dev, -ENODEV, "CAM_A requires an IOMMU\n");

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	if (capture) {
		ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
		if (ret)
			return ret;
	}

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;
	isp->base = base;
	/* Older device trees describe CAM_A alone. Keep native capture there. */
	if (capture && resize && platform_get_resource(pdev, IORESOURCE_MEM, 1)) {
		isp->uni = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(isp->uni))
			return dev_err_probe(dev, PTR_ERR(isp->uni),
					     "cannot reserve the resizer line buffer\n");
	}
	isp->clocks[0].id = "cam";
	isp->clocks[1].id = "camtg";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(isp->clocks), isp->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get CAM_A clocks\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot power CAM_A\n");
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(isp->clocks), isp->clocks);
	if (ret)
		goto put_pm;

	cam_read_state(base, &state);
	cam_report(dev, &state);
	if (!cam_idle(&state))
		ret = -EBUSY;
	else if ((timing_only || capture) && !cam_match_id(&state))
		ret = -ENODEV;
	else if (reset_test) {
		ret = cam_reset_idle(base, &state);
		if (ret)
			cam_report(dev, &state);
		else
			dev_info(dev, "CAM_A local reset acknowledged and idle\n");
	}

	clk_bulk_disable_unprepare(ARRAY_SIZE(isp->clocks), isp->clocks);
put_pm:
	pm_runtime_put_sync(dev);
	if (ret)
		return dev_err_probe(dev, ret, "CAM_A idle check failed\n");

	if (!timing_only && !capture)
		return 0;

	isp->irq = platform_get_irq(pdev, 0);
	if (isp->irq < 0)
		return isp->irq;
	init_completion(&isp->done);
	ret = devm_request_irq(dev, isp->irq, cam_irq, IRQF_NO_AUTOEN, dev_name(dev), isp);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request CAM_A interrupt\n");

	ret = devm_mutex_init(dev, &isp->stream_lock);
	if (ret)
		return ret;
	isp->ops.stream_lock = &isp->stream_lock;
	isp->ops.format = cam_format;
	isp->ops.capture = cam_capture;
	isp->ops.statistics = capture && statistics;
	isp->ops.resize = !!isp->uni;
	platform_set_drvdata(pdev, &isp->ops);
	return 0;
}

static void cam_remove(struct platform_device *pdev)
{
	struct mt6763_isp_ops *ops = platform_get_drvdata(pdev);
	struct device *dev = &pdev->dev;
	struct cam_isp *isp;

	if (!ops)
		return;

	isp = container_of(ops, struct cam_isp, ops);
	/* No new job can acquire the stream lock once unbind has started. */
	WRITE_ONCE(isp->removing, true);
	guard(mutex)(&isp->stream_lock);
	if (!isp->slots[0].cpu)
		return;

	if (isp->faulted) {
		/* Do not recycle memory while an outstanding write is possible. */
		dev_err(dev, "CAM_A shutdown unconfirmed, retaining private DMA mapping\n");
		return;
	}
	cam_free_slots(dev, isp);
}

static const struct of_device_id cam_match[] = {
	{ .compatible = "mediatek,mt6763-isp" },
	{ }
};
MODULE_DEVICE_TABLE(of, cam_match);

static struct platform_driver cam_driver = {
	.probe = cam_probe,
	.remove = cam_remove,
	.driver = {
		.name = "mtk-isp-mt6763",
		.of_match_table = cam_match,
	},
};
module_platform_driver(cam_driver);

MODULE_DESCRIPTION("MediaTek MT6763 first-pass image processor");
MODULE_LICENSE("GPL");

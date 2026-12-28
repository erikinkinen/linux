// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 second-pass camera processor */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/videodev2.h>

#include <dt-bindings/gce/mediatek,mt6763-gce.h>

#include "mtk-dip-m2m.h"
#include "mtk-dip-mt6763.h"
#include "mtk-dip-mt6763-profile.h"

struct dip_staging {
	u8 *mem;
	dma_addr_t dma;
	struct sg_table *sgt;
	size_t length;
	/* CPU-only assembly area for wide images. */
	u8 *frame;
	size_t frame_bytes;
};

struct dip_recovery {
	struct notifier_block power;
	struct completion off;
	struct dip_staging *active;
	size_t src_bytes;
	size_t dst_bytes;
};

struct mt6763_dip {
	void __iomem *regs;
	struct clk *clk;
	struct dentry *status;
	struct mt6763_dip_video *video;
	struct device *gce;
	struct cmdq_client *cmdq;
	struct cmdq_client_reg gce_reg;
	struct cmdq_pkt pkt;
	struct completion done;
	struct mutex lock; /* Serializes frames and the reusable GCE packet */
	u32 event;
	int result;
	bool faulted;
	struct dip_recovery recovery;
	u16 linear[DIP_RAW_MAX + 1];
	struct dip_staging staging[DIP_HD_SLOTS];
	u8 row[2 * DIP_HD_STRIP_WIDTH] __aligned(64);
};

#define DIP_START		0x000
#define DIP_DMA_EN		0x010
#define DIP_CQ_CTL(n)		(0x104 + 12 * (n))
#define DIP_CQ_RESET_MODE	BIT(4)
#define DIP_CQ_SIZE(n)		(0x10c + 12 * (n))
#define DIP_CQ_THREADS		19
#define DIP_CQ_DESCRIPTORS	90
#define DIP_CQ_BYTES		(DIP_CQ_DESCRIPTORS * 8)
#define DIP_DMA_CON(n)		(0x01c + 4 * (n))
#define DIP_DMA_CON_EN		BIT(31)

static u32 dip_dma_pair(u32 n)
{
	return (n << 16) | n;
}

struct dip_port {
	u16 base;
	u8 depth;
	u8 threshold;
};

/* Per-port FIFO parameters used by the MT6763 second pass. */
static const struct dip_port dip_ports[] = {
	{ 0x230,  64, 20 }, /* IMG2O */
	{ 0x260,  64, 21 }, /* IMG2BO */
	{ 0x290,  64, 20 }, /* IMG3O */
	{ 0x2c0,  32, 10 }, /* IMG3BO */
	{ 0x2f0,  32, 10 }, /* IMG3CO */
	{ 0x320,  64, 21 }, /* FEO */
	{ 0x350,  64, 21 }, /* MFBO */
	{ 0x400, 128, 48 }, /* IMGI */
	{ 0x430,  64, 21 }, /* IMGBI */
	{ 0x460,  64, 21 }, /* IMGCI */
	{ 0x490, 128, 48 }, /* VIPI */
	{ 0x4c0,  64, 20 }, /* VIP2I */
	{ 0x4f0,  64, 20 }, /* VIP3I */
	{ 0x520,  32, 10 }, /* DMGI */
	{ 0x550,  32, 10 }, /* DEPI */
	{ 0x580,  32, 10 }, /* LCEI */
	{ 0x5b0,  32, 10 }, /* UFDI */
};

/*
 * Exercise one configuration word at a time with the engine idle. Always
 * restore the original value, including on a failed readback. Never touch
 * buffer addresses, IRQ enables, queue enables or the start register.
 */
static int dip_check_word(void __iomem *reg, u32 value)
{
	u32 saved = readl(reg);
	u32 actual;

	writel(value, reg);
	actual = readl(reg);
	writel(saved, reg);
	if (readl(reg) != saved || actual != value)
		return -EIO;

	return 0;
}

/* Reset leaves the trigger mode selected on MT6763. Bit 0 enables a queue. */
static bool dip_queue_idle(u32 ctl)
{
	return ctl == 0 || ctl == DIP_CQ_RESET_MODE;
}

static int dip_check_idle(void __iomem *base)
{
	unsigned int i, j;
	int ret;

	if (readl(base + DIP_START) || readl(base + DIP_DMA_EN))
		return -EBUSY;

	for (i = 0; i < DIP_CQ_THREADS; i++)
		if (!dip_queue_idle(readl(base + DIP_CQ_CTL(i))))
			return -EBUSY;

	for (i = 0; i < DIP_CQ_THREADS; i++) {
		ret = dip_check_word(base + DIP_CQ_SIZE(i), DIP_CQ_BYTES);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(dip_ports); i++) {
		const struct dip_port *port = &dip_ports[i];
		const u32 config[] = {
			DIP_DMA_CON_EN | port->depth,
			dip_dma_pair(port->depth),
			dip_dma_pair(port->threshold),
		};

		for (j = 0; j < ARRAY_SIZE(config); j++) {
			ret = dip_check_word(base + port->base + DIP_DMA_CON(j), config[j]);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int dip_runtime_resume(struct device *dev)
{
	struct mt6763_dip *dip = dev_get_drvdata(dev);

	return clk_prepare_enable(dip->clk);
}

static int dip_runtime_suspend(struct device *dev)
{
	struct mt6763_dip *dip = dev_get_drvdata(dev);

	clk_disable_unprepare(dip->clk);
	return 0;
}

static int dip_suspend(struct device *dev)
{
	struct mt6763_dip *dip = dev_get_drvdata(dev);

	mt6763_dip_video_suspend(dip->video);
	mt6763_dip_release_staging(dev);
	if (dip->faulted) {
		mt6763_dip_video_resume(dip->video);
		return -EBUSY;
	}

	return 0;
}

static int dip_resume(struct device *dev)
{
	struct mt6763_dip *dip = dev_get_drvdata(dev);

	mt6763_dip_video_resume(dip->video);
	return 0;
}

static const struct dev_pm_ops dip_pm_ops = {
	RUNTIME_PM_OPS(dip_runtime_suspend, dip_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(dip_suspend, dip_resume)
};

#define DIP_INT_EN(n)		(0x020 + (n) * 4)
#define DIP_INT_STATUS		0x030
#define DIP_CQ_STATUS		0x034
#define DIP_CQ_LOAD_STATUS	0x038
#define DIP_CTL_INIT		0x090
#define DIP_CQ_BASE(n)		(0x108 + 12 * (n))
#define DIP_CQ_ENABLE		BIT(0)
#define DIP_TILE_BASE		0x204
#define DIP_GUARD		0xa5
#define DIP_TIMEOUT_MS		500

static bool process = true;
module_param(process, bool, 0400);
MODULE_PARM_DESC(process, "Expose the IMGI to IMG3O processor");

static bool cached_workbuf = true;
module_param(cached_workbuf, bool, 0400);
MODULE_PARM_DESC(cached_workbuf, "Use cached, explicitly synchronized private frame storage");

static bool hd_strips = true;
module_param(hd_strips, bool, 0400);
MODULE_PARM_DESC(hd_strips, "Use 672-pixel Bayer strips for widths of 1280 and 1920");

static bool hd_slots = true;
module_param(hd_slots, bool, 0400);
MODULE_PARM_DESC(hd_slots, "Assemble HD output directly from separately fenced cached strips");

static bool dip_geometry(unsigned int width, unsigned int height)
{
	return (width == 320 && height == 240) ||
	       (width == 640 && height == 480) ||
	       (width == 1280 && (height == 720 || height == 960)) ||
	       (width == 1920 && height == 1080) ||
	       (width == 2304 && height == 1728) ||
	       (width == 2328 && height == 1752) ||
	       (width == 4608 && height == 3456);
}

static void dip_gce_done(struct mbox_client *cl, void *msg)
{
	struct cmdq_cb_data *data = msg;
	struct mt6763_dip *dip = container_of(data->pkt, struct mt6763_dip, pkt);

	dip->result = data->sta;
	complete(&dip->done);
}

static void dip_gce_free(void *data)
{
	struct mt6763_dip *dip = data;
	struct cmdq_pkt *pkt = &dip->pkt;

	if (dip->cmdq)
		cmdq_mbox_destroy(dip->cmdq);
	dma_free_coherent(dip->gce, pkt->buf_size, pkt->va_base, pkt->pa_base);
}

static int dip_gce_init(struct device *dev, struct mt6763_dip *dip)
{
	struct cmdq_pkt *pkt = &dip->pkt;
	int ret;

	ret = cmdq_dev_get_client_reg(dev, &dip->gce_reg, 0);
	if (ret)
		return ret;
	ret = of_property_read_u32(dev->of_node, "mediatek,gce-events", &dip->event);
	if (ret)
		return ret;
	if (dip->gce_reg.subsys != SUBSYS_1502XXXX || dip->gce_reg.offset != 0x2000 ||
	    dip->gce_reg.size != 0x3000 || dip->event != CMDQ_EVENT_DIP_CQ_THREAD0_FRAME_DONE)
		return -EINVAL;

	init_completion(&dip->done);
	dip->cmdq = cmdq_mbox_create(dev, 0);
	if (IS_ERR(dip->cmdq))
		return PTR_ERR(dip->cmdq);

	dip->cmdq->client.rx_callback = dip_gce_done;
	dip->gce = dip->cmdq->chan->mbox->dev;
	pkt->buf_size = SZ_512;
	pkt->va_base = dma_alloc_coherent(dip->gce, pkt->buf_size, &pkt->pa_base, GFP_KERNEL);
	if (!pkt->va_base) {
		cmdq_mbox_destroy(dip->cmdq);
		return -ENOMEM;
	}
	cmdq_get_mbox_priv(dip->cmdq->chan, &pkt->priv);

	return devm_add_action_or_reset(dev, dip_gce_free, dip);
}

/* A GCE packet contains exactly one thread-zero start and one frame fence. */
static int dip_gce_prepare(struct mt6763_dip *dip, u32 queue, u32 tdr)
{
	struct cmdq_pkt *pkt = &dip->pkt;
	u8 subsys = dip->gce_reg.subsys;
	u16 base = dip->gce_reg.offset;
	int ret;

	pkt->cmd_buf_size = 0;
	ret = cmdq_pkt_clear_event(pkt, dip->event);
	if (!ret)
		ret = cmdq_pkt_write(pkt, subsys, base + DIP_CQ_BASE(0), queue);
	if (!ret)
		ret = cmdq_pkt_write(pkt, subsys, base + DIP_TILE_BASE, tdr);
	if (!ret)
		ret = cmdq_pkt_write_mask(pkt, subsys, base + DIP_START, BIT(0), BIT(0));
	if (!ret)
		ret = cmdq_pkt_wfe(pkt, dip->event, true);
	if (!ret)
		ret = cmdq_pkt_eoc(pkt);
	if (!ret)
		ret = cmdq_pkt_jump_rel(pkt, CMDQ_INST_SIZE, pkt->priv.shift_pa);

	return ret;
}

static int dip_arm(void __iomem *base)
{
	unsigned int i;
	int ret;

	ret = dip_check_idle(base);
	if (ret)
		return ret;

	/* Use the frame event alone. Keep the four local IRQ banks masked. */
	writel(1, base + DIP_CTL_INIT);
	for (i = 0; i < 4; i++)
		writel(0, base + DIP_INT_EN(i));
	readl(base + DIP_INT_STATUS);
	readl(base + DIP_CQ_STATUS);
	readl(base + DIP_CQ_LOAD_STATUS);

	for (i = 0; i < ARRAY_SIZE(dip_ports); i++) {
		const struct dip_port *port = &dip_ports[i];
		void __iomem *fifo = base + port->base;

		writel(DIP_DMA_CON_EN | port->depth, fifo + DIP_DMA_CON(0));
		writel(dip_dma_pair(port->depth), fifo + DIP_DMA_CON(1));
		writel(dip_dma_pair(port->threshold), fifo + DIP_DMA_CON(2));
	}

	writel(DIP_CQ_BYTES, base + DIP_CQ_SIZE(0));
	writel(DIP_CQ_RESET_MODE | DIP_CQ_ENABLE, base + DIP_CQ_CTL(0));
	if (readl(base + DIP_CQ_CTL(0)) != (DIP_CQ_RESET_MODE | DIP_CQ_ENABLE) ||
	    readl(base + DIP_CQ_SIZE(0)) != DIP_CQ_BYTES) {
		writel(DIP_CQ_RESET_MODE, base + DIP_CQ_CTL(0));
		readl(base + DIP_CQ_CTL(0));
		return -EIO;
	}

	return 0;
}

/* Called only after a frame fence, or if no start was submitted. */
static int dip_disarm(void __iomem *base)
{
	u32 start;
	int ret;

	ret = readl_poll_timeout(base + DIP_START, start, !start, 10, 10000);
	if (ret)
		return ret;

	writel(DIP_CQ_RESET_MODE, base + DIP_CQ_CTL(0));
	writel(0, base + DIP_DMA_EN);
	if (!dip_queue_idle(readl(base + DIP_CQ_CTL(0))) || readl(base + DIP_DMA_EN))
		return -EIO;

	writel(0, base + DIP_CQ_BASE(0));
	writel(0, base + DIP_TILE_BASE);
	writel(0, base + DIP_IMGI);
	writel(0, base + DIP_IMG3O);
	if (readl(base + DIP_CQ_BASE(0)) || readl(base + DIP_TILE_BASE) ||
	    readl(base + DIP_IMGI) || readl(base + DIP_IMG3O))
		return -EIO;
	return 0;
}

static int dip_wait_for_frame(struct device *dev, struct mt6763_dip *dip)
{
	struct mbox_chan *chan = dip->cmdq->chan;
	struct cmdq_client *client;
	bool completed;

	completed = wait_for_completion_timeout(&dip->done, msecs_to_jiffies(DIP_TIMEOUT_MS));
	if (completed && !dip->result)
		return 0;

	/*
	 * A late IRQ can race the timeout. The MTK mailbox aborts a pending
	 * WFE on flush. If flush fails, channel shutdown services any latched
	 * IRQ before aborting the remaining tasks. Only a successful callback
	 * for this packet proves the frame fence was crossed in either case.
	 * With no callback at all a request could still be queued in the
	 * mailbox core. Rebinding also discards that request before reuse.
	 */
	if (mbox_flush(chan, 10000) || (!completed && !completion_done(&dip->done))) {
		cmdq_mbox_destroy(dip->cmdq);
		dip->cmdq = NULL;

		/* The coherent packet is mapped for this GCE only. */
		client = cmdq_mbox_create(dev, 0);
		if (IS_ERR(client))
			return PTR_ERR(client);
		if (client->chan != chan || client->chan->mbox->dev != dip->gce) {
			cmdq_mbox_destroy(client);
			return -ENODEV;
		}
		client->client.rx_callback = dip_gce_done;
		dip->cmdq = client;
	}

	if (completed)
		return dip->result;
	if (!try_wait_for_completion(&dip->done) || dip->result)
		return -ETIMEDOUT;

	dev_warn_ratelimited(dev, "DIP frame fence received after timeout\n");
	return 0;
}

static int dip_submit(struct device *dev, struct mt6763_dip *dip)
{
	struct mbox_chan *chan = dip->cmdq->chan;
	void __iomem *base = dip->regs;
	int ret, stop;

	ret = pm_runtime_resume_and_get(dip->gce);
	if (ret < 0)
		return ret;

	ret = dip_arm(base);
	if (ret)
		goto put_gce;

	reinit_completion(&dip->done);
	dma_wmb();
	ret = mbox_send_message(chan, &dip->pkt);
	if (ret < 0)
		goto disarm;

	mbox_client_txdone(chan, 0);
	ret = dip_wait_for_frame(dev, dip);
	if (ret)
		goto fault;
disarm:
	stop = dip_disarm(base);
	if (!stop)
		goto put_gce;
	ret = stop;
fault:
	/*
	 * Stopping the mailbox does not prove that the image engine drained.
	 * Leave the private mapping in device ownership until a proven reset.
	 */
	dip->faulted = true;
	dev_err(dev, "DIP fence failed (%d), start=%#x dma=%#x irq=%#x cq=%#x load=%#x\n",
		ret, readl(base + DIP_START), readl(base + DIP_DMA_EN),
		readl(base + DIP_INT_STATUS), readl(base + DIP_CQ_STATUS),
		readl(base + DIP_CQ_LOAD_STATUS));
put_gce:
	pm_runtime_mark_last_busy(dip->gce);
	pm_runtime_put_autosuspend(dip->gce);
	return ret;
}

static void dip_staging_cpu(struct device *dev, const struct dip_staging *buf)
{
	if (buf->sgt) {
		invalidate_kernel_vmap_range(buf->mem, buf->length);
		dma_sync_sgtable_for_cpu(dev, buf->sgt, DMA_BIDIRECTIONAL);
	}
}

static void dip_staging_device(struct device *dev, const struct dip_staging *buf)
{
	if (buf->sgt) {
		flush_kernel_vmap_range(buf->mem, buf->length);
		dma_sync_sgtable_for_device(dev, buf->sgt, DMA_BIDIRECTIONAL);
	}
}

static void dip_staging_free(struct device *dev, struct dip_staging *buf)
{
	kvfree(buf->frame);
	if (buf->sgt) {
		if (buf->mem)
			dma_vunmap_noncontiguous(dev, buf->mem);
		dma_free_noncontiguous(dev, buf->length, buf->sgt, DMA_BIDIRECTIONAL);
	} else if (buf->mem) {
		dma_free_coherent(dev, buf->length, buf->mem, buf->dma);
	}
	*buf = (struct dip_staging){};
}

static void dip_staging_trim(struct device *dev, struct mt6763_dip *dip, unsigned int keep)
{
	unsigned int i;

	for (i = keep; i < ARRAY_SIZE(dip->staging); i++)
		dip_staging_free(dev, &dip->staging[i]);
}

static bool dip_guards_ok(const struct dip_staging *buf, size_t src_bytes, size_t dst_bytes)
{
	size_t end = sizeof(struct dip_profile);
	size_t in = PAGE_ALIGN(end) + PAGE_SIZE;
	size_t out = in + PAGE_ALIGN(src_bytes) + PAGE_SIZE;

	dma_rmb();
	return !memchr_inv(buf->mem + end, DIP_GUARD, in - end) &&
	       !memchr_inv(buf->mem + in + src_bytes, DIP_GUARD, out - in - src_bytes) &&
	       !memchr_inv(buf->mem + out + dst_bytes, DIP_GUARD, buf->length - out - dst_bytes);
}

static int dip_domain_notify(struct notifier_block *nb, unsigned long event, void *data)
{
	struct dip_recovery *r = container_of(nb, struct dip_recovery, power);

	/* Keep the reset evidence available for retries until the next fault. */
	if (event == GENPD_NOTIFY_OFF)
		complete_all(&r->off);

	return NOTIFY_DONE;
}

static void dip_domain_unwatch(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

/*
 * MT6763's ISP power-off sequence isolates the domain, asserts reset
 * and waits for both power acknowledgements. A clock gate alone gives
 * no such guarantee. Observe a real OFF after the failed submission,
 * without forcing other ISP users off or pulsing the shared TOPRGU reset.
 *
 * Called under dip->lock. A concurrent user may hold the domain active
 * beyond the first wait. Retry the check on streamoff or the next job.
 */
static void dip_recover(struct device *dev, struct mt6763_dip *dip)
{
	struct dip_recovery *r = &dip->recovery;
	void __iomem *base = dip->regs;
	int ret;

	if (!r->active || !completion_done(&r->off))
		return;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return;

	/* CQ size remains programmed until the domain resets. */
	if (readl(base + DIP_CQ_SIZE(0)) || readl(base + DIP_CQ_BASE(0)) ||
	    readl(base + DIP_TILE_BASE) || readl(base + DIP_IMGI) ||
	    readl(base + DIP_IMG3O))
		ret = -EIO;
	else
		ret = dip_check_idle(base);
	pm_runtime_put_sync(dev);
	if (ret)
		return;

	dip->faulted = false;
	dip_staging_cpu(dev, r->active);
	if (!dip_guards_ok(r->active, r->src_bytes, r->dst_bytes)) {
		dip->faulted = true;
		dev_err(dev, "DIP frame guard changed after reset\n");
	} else {
		dip_staging_trim(dev, dip, 0);
		dev_warn_ratelimited(dev, "DIP recovered after ISP domain reset, frame dropped\n");
	}
	r->active = NULL;
}

void mt6763_dip_release_staging(struct device *dev)
{
	struct mt6763_dip *dip = dev_get_drvdata(dev);

	mutex_lock(&dip->lock);
	dip_recover(dev, dip);
	if (!dip->faulted)
		dip_staging_trim(dev, dip, 0);
	mutex_unlock(&dip->lock);
}

/* Preserve the entire guarded layout in one contiguous DIP address range. */
static int dip_staging_get(struct device *dev, struct dip_staging *buf,
			   size_t length, size_t frame_bytes)
{
	struct sg_table *sgt;

	if (buf->sgt && buf->length == length && buf->frame_bytes == frame_bytes)
		return 0;
	dip_staging_free(dev, buf);

	/* Do not publish even a partial image if a subsequent strip fails. */
	if (frame_bytes) {
		buf->frame = kvmalloc(frame_bytes, GFP_KERNEL);
		if (!buf->frame)
			return -ENOMEM;
		buf->frame_bytes = frame_bytes;
	}

	buf->length = length;
	/* Legacy ARM uses its own DMA ops, without the IOMMU SG allocator. */
	if (!cached_workbuf || !dev_dma_iommu(dev)) {
		buf->mem = dma_alloc_coherent(dev, length, &buf->dma, GFP_KERNEL);
		return buf->mem ? 0 : -ENOMEM;
	}

	sgt = dma_alloc_noncontiguous(dev, length, DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
	if (!sgt)
		return -ENOMEM;
	buf->sgt = sgt;
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < length)
		return -ERANGE;
	buf->dma = sg_dma_address(sgt->sgl);
	buf->mem = dma_vmap_noncontiguous(dev, length, sgt);
	if (!buf->mem)
		return -ENOMEM;

	dip_staging_cpu(dev, buf);
	return 0;
}

/*
 * Allocate every slot before the first START. Only allocation pressure can
 * select the single-slot fallback, and that choice lasts until release or
 * a change in geometry.
 */
static int dip_staging_reserve(struct device *dev, struct mt6763_dip *dip, size_t length,
			       size_t frame_bytes, unsigned int *slots)
{
	struct dip_staging *first = dip->staging;
	unsigned int i;
	int ret;

	if (*slots > 1 && first->length == length && first->frame_bytes == frame_bytes)
		*slots = 1;
	dip_staging_trim(dev, dip, *slots);
	for (i = 0; i < *slots; i++) {
		struct dip_staging *buf = &dip->staging[i];

		ret = dip_staging_get(dev, buf, length, *slots == 1 ? frame_bytes : 0);
		if (ret == -ENOMEM && *slots > 1) {
			dip_staging_trim(dev, dip, 0);
			*slots = 1;
			return dip_staging_get(dev, first, length, frame_bytes);
		}
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * The hardware sees private staging storage, never the caller's buffers.
 * A full guard page follows each region. Check the boundaries before
 * exposing any output to the caller.
 */
int mt6763_dip_process(struct device *dev, const void *src, void *dst,
		       u32 fourcc, unsigned int width, unsigned int height,
		       const struct dip_color *color)
{
	struct mt6763_dip *dip = dev_get_drvdata(dev);
	struct dip_staging *buf = dip->staging;
	const u8 *rows[DIP_HD_SLOTS] = {};
	bool raw = fourcc == V4L2_PIX_FMT_SGRBG10;
	size_t in, out, length, src_bytes, dst_bytes;
	unsigned int strip, step, x, y, i, slots = 1;
	const u16 *lut = NULL;
	struct dip_profile *p;
	u8 *mem;
	int ret;

	if (!src || !dst || (!raw && fourcc != V4L2_PIX_FMT_YUYV) ||
	    !dip_geometry(width, height))
		return -EINVAL;
	if (!process)
		return -EOPNOTSUPP;

	/*
	 * Use independent complete frames for wide Bayer images. Each crop
	 * has an even origin. The 16-pixel overlap at each internal edge
	 * exceeds the six left and four right pixels required by UDM.
	 */
	strip = raw ? min(width, DIP_STRIP_WIDTH) : width;
	/* A 640-pixel interior avoids an additional DMA pass for the tail. */
	if (raw && hd_strips && (width == 1280 || width == 1920))
		strip = DIP_HD_STRIP_WIDTH;
	step = strip == width ? width : strip - 2 * DIP_STRIP_BORDER;
	if (hd_slots && cached_workbuf && dev_dma_iommu(dev) && raw &&
	    strip == DIP_HD_STRIP_WIDTH && width % step == 0 &&
	    width / step <= ARRAY_SIZE(dip->staging))
		slots = width / step;
	src_bytes = dip_input_pitch(raw, strip) * height;
	dst_bytes = strip * height * 2;
	in = PAGE_ALIGN(sizeof(*p)) + PAGE_SIZE;
	out = in + PAGE_ALIGN(src_bytes) + PAGE_SIZE;
	length = out + PAGE_ALIGN(dst_bytes) + PAGE_SIZE;
	mutex_lock(&dip->lock);
	dip_recover(dev, dip);
	if (dip->faulted) {
		ret = -EIO;
		goto unlock;
	}

	ret = dip_staging_reserve(dev, dip, length, strip == width ? 0 : width * height * 2,
				  &slots);
	if (ret)
		goto free;

	for (i = 0; i < slots; i++) {
		dma_addr_t addr = dip->staging[i].dma;

		if (!addr || upper_32_bits((u64)addr + length - 1)) {
			ret = -ERANGE;
			goto free;
		}
		mem = dip->staging[i].mem;
		p = (struct dip_profile *)mem;
		if (dip_build_profile(p, addr + offsetof(struct dip_profile, regs),
				      addr + in, addr + out, raw, strip, height, color) != 1) {
			ret = -EINVAL;
			goto free;
		}

		memset(mem + sizeof(*p), DIP_GUARD, in - sizeof(*p));
		memset(mem + in + src_bytes, DIP_GUARD, out - in - src_bytes);
		/* Reinitialize the complete DMA layout before each new frame. */
		if (dip->staging[i].sgt)
			memset(mem + out, 0, dst_bytes);
		memset(mem + out + dst_bytes, DIP_GUARD, length - out - dst_bytes);
	}
	if (raw && color->black) {
		dip_linear_table(dip->linear, color->black);
		lut = dip->linear;
	}
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto free;

	for (x = 0; x < width; x += step) {
		unsigned int left = x ? min(x - DIP_STRIP_BORDER, width - strip) : 0;
		unsigned int count = min(step, width - x);

		i = slots == 1 ? 0 : x / step;
		buf = &dip->staging[i];
		mem = buf->mem;
		if (!x || slots > 1) {
			ret = dip_gce_prepare(dip, buf->dma,
					      buf->dma + offsetof(struct dip_profile, tdr));
			if (ret)
				break;
		}
		if (raw)
			dip_pack_raw10(mem + in, src + left * 2, strip, height, width,
				       lut, dip->row);
		else
			memcpy(mem + in, src, src_bytes);

		dip_staging_device(dev, buf);
		ret = dip_submit(dev, dip);
		/* Do not transfer ownership back until DMA has stopped. */
		if (dip->faulted) {
			/* The runtime PM reference still excludes earlier OFF events. */
			if (dip->cmdq) {
				reinit_completion(&dip->recovery.off);
				dip->recovery.active = buf;
				dip->recovery.src_bytes = src_bytes;
				dip->recovery.dst_bytes = dst_bytes;
			}
			break;
		}
		dip_staging_cpu(dev, buf);
		if (ret)
			break;

		if (!dip_guards_ok(buf, src_bytes, dst_bytes)) {
			dip->faulted = true;
			dev_err(dev, "DIP frame guard changed\n");
			ret = -EIO;
			break;
		}
		rows[i] = mem + out + (x - left) * 2;
		if (buf->frame) {
			for (y = 0; y < height; y++)
				memcpy(buf->frame + (y * width + x) * 2,
				       rows[i] + y * strip * 2, count * 2);
		}
	}
	pm_runtime_put_sync(dev);
	if (dip->faulted) {
		kvfree(buf->frame);
		buf->frame = NULL;
		if (dip->recovery.active) {
			wait_for_completion_timeout(&dip->recovery.off, msecs_to_jiffies(250));
			dip_recover(dev, dip);
		}
		if (dip->faulted)
			dev_err(dev, "DIP buffers quarantined\n");
		goto unlock;
	}
	if (!ret) {
		/* Publish only after every strip has fenced and passed its guards. */
		if (slots > 1) {
			for (y = 0; y < height; y++)
				for (i = 0; i < slots; i++)
					memcpy(dst + (y * width + i * step) * 2,
					       rows[i] + y * strip * 2, step * 2);
		} else {
			memcpy(dst, buf->frame ?: rows[0], width * height * 2);
		}
		/* Only a fully fenced, disarmed, checked mapping may be reused. */
		if (buf->sgt)
			goto unlock;
	}
free:
	dip_staging_trim(dev, dip, 0);
unlock:
	mutex_unlock(&dip->lock);
	return ret;
}

/* Report configuration only. Avoid DMA addresses and clear-on-read IRQ state. */
static void dip_report_busy(struct device *dev, void __iomem *base)
{
	unsigned int i;
	u32 ctl;

	dev_info(dev, "DIP busy start=%#x dma=%#x\n",
		 readl(base + DIP_START), readl(base + DIP_DMA_EN));
	for (i = 0; i < DIP_CQ_THREADS; i++) {
		ctl = readl(base + DIP_CQ_CTL(i));
		if (!dip_queue_idle(ctl))
			dev_info(dev, "DIP queue=%u ctl=%#x bytes=%u\n",
				 i, ctl, readl(base + DIP_CQ_SIZE(i)));
	}
}

static int dip_status_show(struct seq_file *s, void *data)
{
	struct device *dev = s->private;
	struct mt6763_dip *dip = dev_get_drvdata(dev);
	unsigned int i, configured = 0;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	for (i = 0; i < DIP_CQ_THREADS; i++)
		if (!dip_queue_idle(readl(dip->regs + DIP_CQ_CTL(i))))
			configured++;

	seq_printf(s, "start=%#x dma=%#x queues=%u\n",
		   readl(dip->regs + DIP_START), readl(dip->regs + DIP_DMA_EN),
		   configured);

	pm_runtime_put_sync(dev);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dip_status);

static bool dip_dma_supported(struct device *dev)
{
#ifdef CONFIG_ARM_DMA_USE_IOMMU
	/* arm_iommu_create_mapping() owns a paging domain on 32-bit ARM. */
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);

	return domain && domain->type == IOMMU_DOMAIN_UNMANAGED;
#else
	return dev_dma_iommu(dev);
#endif
}

static int dip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_dip *dip;
	int ret;

	static_assert(sizeof_field(struct dip_profile, cq) == DIP_CQ_BYTES);
	static_assert(offsetof(struct dip_profile, regs) == 4096);

	if (!device_iommu_mapped(dev) || (process && !dip_dma_supported(dev)))
		return dev_err_probe(dev, -ENODEV, "DIP requires a translated DMA domain\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dip = devm_kzalloc_obj(dev, *dip);
	if (!dip)
		return -ENOMEM;

	dip->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dip->regs))
		return PTR_ERR(dip->regs);

	dip->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(dip->clk))
		return dev_err_probe(dev, PTR_ERR(dip->clk), "cannot get DIP clock\n");

	platform_set_drvdata(pdev, dip);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot power DIP\n");

	ret = dip_check_idle(dip->regs);
	if (ret == -EBUSY)
		dip_report_busy(dev, dip->regs);
	pm_runtime_put_sync(dev);
	if (ret)
		return dev_err_probe(dev, ret, "DIP idle register check failed\n");

	mutex_init(&dip->lock);
	if (process) {
		init_completion(&dip->recovery.off);
		dip->recovery.power.notifier_call = dip_domain_notify;
		ret = dev_pm_genpd_add_notifier(dev, &dip->recovery.power);
		if (ret)
			return dev_err_probe(dev, ret, "cannot observe ISP domain reset\n");
		ret = devm_add_action_or_reset(dev, dip_domain_unwatch, dev);
		if (ret)
			return ret;
		ret = dip_gce_init(dev, dip);
		if (ret)
			return dev_err_probe(dev, ret, "cannot initialize DIP frame event\n");
		dip->video = mt6763_dip_video_register(dev);
		if (IS_ERR(dip->video))
			return dev_err_probe(dev, PTR_ERR(dip->video),
					     "cannot register DIP video\n");
	}

	dip->status = debugfs_create_file(dev_name(dev), 0400, NULL, dev, &dip_status_fops);
	dev_info(dev, "verified %u idle queues and %zu DMA FIFOs\n",
		 DIP_CQ_THREADS, ARRAY_SIZE(dip_ports));
	return 0;
}

static void dip_remove(struct platform_device *pdev)
{
	struct mt6763_dip *dip = platform_get_drvdata(pdev);

	mt6763_dip_video_unregister(dip->video);
	mt6763_dip_release_staging(&pdev->dev);
	debugfs_remove(dip->status);
}

static const struct of_device_id dip_match[] = {
	{ .compatible = "mediatek,mt6763-dip" },
	{ }
};
MODULE_DEVICE_TABLE(of, dip_match);

static struct platform_driver dip_driver = {
	.probe = dip_probe,
	.remove = dip_remove,
	.driver = {
		.name = "mtk-dip-mt6763",
		.of_match_table = dip_match,
		.pm = pm_ptr(&dip_pm_ops),
	},
};
module_platform_driver(dip_driver);

MODULE_DESCRIPTION("MediaTek MT6763 second-pass camera processor");
MODULE_LICENSE("GPL");

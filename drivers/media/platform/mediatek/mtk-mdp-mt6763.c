// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6763 media data path.
 *
 * RDMA0 feeds WROT0 directly or through RSZ0. The independent WDMA
 * path goes through RSZ1 in relay mode and cannot rotate the image.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/mailbox_controller.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/soc/mediatek/mtk-mmsys.h>
#include <linux/soc/mediatek/mtk-mutex.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mdp3/mdp_reg_rdma.h"
#include "mdp3/mdp_reg_rsz.h"
#include "mdp3/mdp_reg_wdma.h"
#include "mdp3/mdp_reg_wrot.h"

#define MDP_RDMA0_MOUT_EN	0xf84
#define MDP_RSZ0_MOUT_EN	0xf8c
#define MDP_RSZ1_MOUT_EN	0xf90
#define MDP_PATH1_SOUT_SEL	0xfac
#define MDP_RSZ0_SEL_IN		0xfc0
#define MDP_RSZ1_SEL_IN		0xfc4
#define MDP_WDMA_SEL_IN		0xfd4
#define MDP_PATH1_SEL_IN	0xfe4
#define RDMA0_TO_RSZ0		BIT(0)
#define RDMA0_TO_RSZ1		BIT(1)
#define RSZ0_TO_PATH0		BIT(0)
#define RSZ1_TO_PATH1		BIT(2)
#define MDP_PATH0_SOUT_SEL	0xfa8
#define MDP_WROT0_SEL_IN	0xfd0
#define MDP_PATH0_SEL_IN	0xfe0
#define RDMA0_TO_PATH0		BIT(2)
#define PATH0_FROM_RDMA0	3

#define MDP_FMT_UYVY		4
#define MDP_FMT_YUYV		5
#define MDP_MUTEX_ID		5
#define RDMA_FMT_MASK		0x03c8fe0f
#define WROT_ROT_180		BIT(21)
#define WROT_CHROMA_REVERSE	BIT(28)
#define MDP_MIN_WIDTH		32
#define MDP_TILE_WIDTH		512
#define MDP_MAX_WIDTH		1920
#define MDP_MIN_HEIGHT		16
#define MDP_MAX_HEIGHT		2048

static bool tile_frames = true;
module_param(tile_frames, bool, 0444);
MODULE_PARM_DESC(tile_frames, "Allow horizontal tiling for wide MMAP frames");

static bool scale_frames = true;
module_param(scale_frames, bool, 0444);
MODULE_PARM_DESC(scale_frames, "Allow single-tile resizing");

static bool use_wdma;
module_param(use_wdma, bool, 0644);
MODULE_PARM_DESC(use_wdma, "Use experimental write DMA for unscaled, unrotated UYVY output");

struct mdp_tile {
	u32 left;
	u32 width;
	bool rotate;
	bool scale;
	bool wdma;
};

struct mdp_dev {
	struct device *dev;
	struct clk_bulk_data clks[3];
	struct clk *rsz_clk;
	struct clk *wdma_clk;
	void __iomem *rsz0;
	void __iomem *rsz1;
	void __iomem *wdma;
	u32 events[3];
	void __iomem *rdma;
	void __iomem *wrot;
	struct regmap *mmsys;
	struct mtk_mutex *mutex;
	struct cmdq_client *cmdq;
	struct device *gce;
	struct cmdq_pkt pkt;
	struct completion done;
	int status;

	struct mutex lock; /* Serializes ioctls, queue release and suspend. */
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct work_struct work;
};

struct mdp_ctx {
	struct v4l2_fh fh;
	struct mdp_dev *mdp;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *rotate;
	struct v4l2_pix_format src;
	struct v4l2_pix_format dst;
	u32 sequence[2];
};

static inline struct mdp_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mdp_ctx, fh);
}

static u32 mdp_format(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_YUYV ? MDP_FMT_YUYV : MDP_FMT_UYVY;
}

static int mdp_reset(struct mdp_dev *mdp, bool wdma)
{
	u32 val;
	int rdma_ret, ret;

	writel(1, mdp->rdma + MDP_RDMA_RESET);
	rdma_ret = readl_poll_timeout(mdp->rdma + MDP_RDMA_MON_STA_1, val,
				      val & BIT(8), 1, 10000);
	writel(0, mdp->rdma + MDP_RDMA_RESET);
	if (rdma_ret)
		dev_err_ratelimited(mdp->dev, "RDMA reset failed\n");

	if (wdma) {
		writel(1, mdp->wdma + WDMA_RST);
		ret = readl_poll_timeout(mdp->wdma + WDMA_FLOW_CTRL_DBG, val,
					 (val & GENMASK(9, 0)) == 1, 1, 10000);
		writel(0, mdp->wdma + WDMA_RST);
		return rdma_ret ?: ret;
	}

	writel(1, mdp->wrot + VIDO_SOFT_RST);
	ret = readl_poll_timeout(mdp->wrot + VIDO_SOFT_RST_STAT, val,
				 val & BIT(0), 1, 10000);
	writel(0, mdp->wrot + VIDO_SOFT_RST);
	if (!ret)
		ret = readl_poll_timeout(mdp->wrot + VIDO_SOFT_RST_STAT, val,
					 !(val & BIT(0)), 1, 10000);
	if (ret)
		dev_err_ratelimited(mdp->dev, "WROT reset failed\n");

	return rdma_ret ?: ret;
}

static int mdp_connect(struct mdp_dev *mdp, const struct mdp_tile *tile)
{
	bool wdma = tile->wdma;
	u32 src = RDMA0_TO_PATH0;
	int ret;

	ret = regmap_update_bits(mdp->mmsys, wdma ? MDP_WDMA_SEL_IN : MDP_WROT0_SEL_IN,
				 BIT(0), 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(mdp->mmsys, wdma ? MDP_PATH1_SOUT_SEL : MDP_PATH0_SOUT_SEL,
				 BIT(0), 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(mdp->mmsys, wdma ? MDP_PATH1_SEL_IN : MDP_PATH0_SEL_IN,
				 GENMASK(1, 0), wdma || tile->scale ? 0 : PATH0_FROM_RDMA0);
	if (ret)
		return ret;
	if (wdma || tile->scale) {
		src = wdma ? RDMA0_TO_RSZ1 : RDMA0_TO_RSZ0;
		ret = regmap_update_bits(mdp->mmsys, wdma ? MDP_RSZ1_SEL_IN : MDP_RSZ0_SEL_IN,
					 wdma ? GENMASK(2, 0) : BIT(0), 1);
		if (ret)
			return ret;
		ret = regmap_update_bits(mdp->mmsys, wdma ? MDP_RSZ1_MOUT_EN : MDP_RSZ0_MOUT_EN,
					 wdma ? GENMASK(4, 0) : GENMASK(2, 0),
					 wdma ? RSZ1_TO_PATH1 : RSZ0_TO_PATH0);
		if (ret)
			return ret;
	}
	return regmap_update_bits(mdp->mmsys, MDP_RDMA0_MOUT_EN, GENMASK(2, 0), src);
}

static void mdp_disconnect(struct mdp_dev *mdp, const struct mdp_tile *tile)
{
	regmap_clear_bits(mdp->mmsys, MDP_RDMA0_MOUT_EN, GENMASK(2, 0));
	if (tile->wdma)
		regmap_clear_bits(mdp->mmsys, MDP_RSZ1_MOUT_EN, RSZ1_TO_PATH1);
	if (tile->scale)
		regmap_clear_bits(mdp->mmsys, MDP_RSZ0_MOUT_EN, RSZ0_TO_PATH0);
}

static void mdp_config_rdma(struct mdp_ctx *ctx, dma_addr_t addr,
			    const struct mdp_tile *tile)
{
	void __iomem *base = ctx->mdp->rdma;
	const struct v4l2_pix_format *fmt = &ctx->src;
	u32 size = fmt->height << 16 | tile->width;

	writel(0x10071, base + MDP_RDMA_GMCIF_CON);
	/* Keep the address control bits at their hardware defaults. */
	writel((readl(base + MDP_RDMA_SRC_CON) & ~RDMA_FMT_MASK) |
	       0x80600 | mdp_format(fmt->pixelformat), base + MDP_RDMA_SRC_CON);
	writel(addr, base + MDP_RDMA_SRC_BASE_0);
	writel(addr + fmt->sizeimage, base + MDP_RDMA_SRC_END_0);
	writel(fmt->bytesperline, base + MDP_RDMA_MF_BKGD_SIZE_IN_BYTE);
	writel(0, base + MDP_RDMA_TRANSFORM_0);

	/* Frame mode, packed 16-bit pixels. Only the main plane is fetched. */
	writel(0x03000028, base + MDP_RDMA_DMABUF_CON_0);
	writel(0x78005000, base + MDP_RDMA_ULTRA_TH_HIGH_CON_0);
	writel(0x03000000, base + MDP_RDMA_ULTRA_TH_LOW_CON_0);
	writel(0, base + MDP_RDMA_DMABUF_CON_1);
	writel(0x03000000, base + MDP_RDMA_ULTRA_TH_HIGH_CON_1);
	writel(0, base + MDP_RDMA_ULTRA_TH_LOW_CON_1);

	writel(0x1010, base + MDP_RDMA_CON);
	writel(tile->left * 2, base + MDP_RDMA_SRC_OFFSET_0);
	writel(size, base + MDP_RDMA_MF_SRC_SIZE);
	writel(size, base + MDP_RDMA_MF_CLIP_SIZE);
	writel(0, base + MDP_RDMA_MF_OFFSET_1);
	writel(1, base + MDP_RDMA_EN);
}

static void mdp_config_wrot(struct mdp_ctx *ctx, dma_addr_t addr,
			    const struct mdp_tile *tile)
{
	void __iomem *base = ctx->mdp->wrot;
	const struct v4l2_pix_format *fmt = &ctx->dst;
	u32 width = tile->scale ? fmt->width : tile->width;
	u32 size = fmt->height << 16 | width;
	u32 ctrl = 0x80005000 | mdp_format(fmt->pixelformat);
	u32 offset = tile->left * 2;

	if (tile->rotate) {
		/* Mirror the strip in the full frame and start at its last byte. */
		ctrl |= WROT_ROT_180 | WROT_CHROMA_REVERSE;
		offset = fmt->sizeimage - 1 - offset;
	}

	writel(addr, base + VIDO_BASE_ADDR);
	writel(ctrl, base + VIDO_CTRL);
	writel(0x30008, base + VIDO_DMA_PREULTRA);
	writel(fmt->bytesperline, base + VIDO_STRIDE);
	writel(0, base + VIDO_MAT_CTRL);
	writel(0xff000000, base + VIDO_DITHER);
	writel(BIT(31), base + VIDO_RSV_1);
	writel(128, base + VIDO_FIFO_TEST);
	writel(offset, base + VIDO_OFST_ADDR);
	writel(size, base + VIDO_IN_SIZE);
	writel(size, base + VIDO_TAR_SIZE);
	writel(0, base + VIDO_CROP_OFST);
	/* 32 lines at the maximum tile width fill the 16K pixel buffer. */
	writel(width << 16 | 32 << 8, base + VIDO_MAIN_BUF_SIZE);
	writel(BIT(0), base + VIDO_ROT_EN);
}

static void mdp_config_wdma(struct mdp_ctx *ctx, dma_addr_t addr,
			    const struct mdp_tile *tile)
{
	void __iomem *base = ctx->mdp->wdma;
	const struct v4l2_pix_format *fmt = &ctx->dst;
	u32 size = fmt->height << 16 | tile->width;

	writel(0x10101050, base + WDMA_BUF_CON2);
	writel(MDP_FMT_UYVY << 4, base + WDMA_CFG);
	writel(addr, base + WDMA_DST_ADDR);
	writel(fmt->bytesperline, base + WDMA_DST_W_IN_BYTE);
	writel(tile->left * 2, base + WDMA_DST_ADDR_OFFSET);
	writel(size, base + WDMA_SRC_SIZE);
	writel(size, base + WDMA_CLIP_SIZE);
	writel(0, base + WDMA_CLIP_COORD);
	writel(BIT(31) | BIT(0), base + WDMA_EN);
}

/* MT6763 six-tap FIR filter banks, indexed by the Q15 source step. */
static u32 mdp_rsz_table(u32 step)
{
	static const u32 limits[] = { 36408, 40960, 46811, 54613, 59578, 65536 };
	unsigned int i;

	if (step <= BIT(15))
		return 27;
	for (i = 0; i < ARRAY_SIZE(limits); i++)
		if (step <= limits[i])
			break;
	return 20 + i;
}

static void mdp_config_rsz(struct mdp_ctx *ctx)
{
	void __iomem *base = ctx->mdp->rsz0;
	const struct v4l2_pix_format *src = &ctx->src;
	const struct v4l2_pix_format *dst = &ctx->dst;
	u32 x = (src->width - 1) << 15, y = (src->height - 1) << 15;
	u32 step_x = x / (dst->width - 1), step_y = y / (dst->height - 1);
	u32 ctrl = mdp_rsz_table(step_x) << 16 | mdp_rsz_table(step_y) << 21;

	/* Centre the residual error from rounding down the two steps. */
	x = (x - (dst->width - 1) * step_x) / 2;
	y = (y - (dst->height - 1) * step_y) / 2;
	if (src->width != dst->width)
		ctrl |= BIT(0);
	if (src->height != dst->height)
		ctrl |= BIT(1);
	if (src->width < dst->width)
		ctrl |= BIT(4); /* Vertical first keeps the line buffer narrow. */

	writel(ctrl, base + PRZ_CONTROL_1);
	writel(BIT(12), base + PRZ_CONTROL_2); /* No padding for even width. */
	writel(src->height << 16 | src->width, base + PRZ_INPUT_IMAGE);
	writel(dst->height << 16 | dst->width, base + PRZ_OUTPUT_IMAGE);
	writel(step_x, base + PRZ_HORIZONTAL_COEFF_STEP);
	writel(step_y, base + PRZ_VERTICAL_COEFF_STEP);
	writel(0, base + PRZ_LUMA_HORIZONTAL_INTEGER_OFFSET);
	writel(x, base + PRZ_LUMA_HORIZONTAL_SUBPIXEL_OFFSET);
	writel(0, base + PRZ_CHROMA_HORIZONTAL_INTEGER_OFFSET);
	writel(x, base + PRZ_CHROMA_HORIZONTAL_SUBPIXEL_OFFSET);
	writel(0, base + PRZ_LUMA_VERTICAL_INTEGER_OFFSET);
	writel(y, base + PRZ_LUMA_VERTICAL_SUBPIXEL_OFFSET);
	writel(1, base + PRZ_ENABLE);
}

static void mdp_cmdq_done(struct mbox_client *cl, void *msg)
{
	struct cmdq_cb_data *data = msg;
	struct mdp_dev *mdp = container_of(data->pkt, struct mdp_dev, pkt);

	mdp->status = data->sta;
	complete(&mdp->done);
}

static void mdp_free_cmdq(void *data)
{
	struct mdp_dev *mdp = data;

	if (mdp->cmdq)
		cmdq_mbox_destroy(mdp->cmdq);
	dma_free_coherent(mdp->gce, mdp->pkt.buf_size, mdp->pkt.va_base,
			  mdp->pkt.pa_base);
}

static int mdp_init_cmdq(struct mdp_dev *mdp)
{
	struct cmdq_pkt *pkt = &mdp->pkt;
	struct device *dev = mdp->dev;
	int count = mdp->wdma ? 3 : 2;
	int ret;

	ret = of_property_read_u32_array(dev->of_node, "mediatek,gce-events",
					 mdp->events, count);
	if (ret)
		return ret;

	for (int i = 0; i < count; i++)
		if (mdp->events[i] >= CMDQ_MAX_EVENT)
			return -EINVAL;

	init_completion(&mdp->done);
	mdp->cmdq = cmdq_mbox_create(dev, 0);
	if (IS_ERR(mdp->cmdq))
		return PTR_ERR(mdp->cmdq);
	mdp->cmdq->client.rx_callback = mdp_cmdq_done;

	mdp->gce = mdp->cmdq->chan->mbox->dev;
	pkt->buf_size = SZ_128;
	pkt->va_base = dma_alloc_coherent(mdp->gce, pkt->buf_size,
					  &pkt->pa_base, GFP_KERNEL);
	if (!pkt->va_base) {
		cmdq_mbox_destroy(mdp->cmdq);
		return -ENOMEM;
	}
	cmdq_get_mbox_priv(mdp->cmdq->chan, &pkt->priv);

	return devm_add_action_or_reset(dev, mdp_free_cmdq, mdp);
}

static int mdp_prepare_cmdq(struct mdp_dev *mdp, bool wdma)
{
	struct cmdq_pkt *pkt = &mdp->pkt;
	u32 read_done = mdp->events[0];
	u32 write_done = mdp->events[wdma ? 2 : 1];
	int ret;

	/* Only the serialized M2M worker updates the idle packet. */
	pkt->cmd_buf_size = 0;
	ret = cmdq_pkt_clear_event(pkt, read_done);
	if (!ret)
		ret = cmdq_pkt_clear_event(pkt, write_done);
	if (!ret)
		ret = mtk_mutex_enable_by_cmdq(mdp->mutex, pkt);
	if (!ret)
		ret = cmdq_pkt_wfe(pkt, read_done, true);
	if (!ret)
		ret = cmdq_pkt_wfe(pkt, write_done, true);
	if (!ret)
		ret = cmdq_pkt_eoc(pkt);
	if (!ret)
		ret = cmdq_pkt_jump_rel(pkt, CMDQ_INST_SIZE, pkt->priv.shift_pa);
	return ret;
}

static int mdp_trigger(struct mdp_dev *mdp)
{
	struct mbox_chan *chan = mdp->cmdq->chan;
	int ret;

	ret = pm_runtime_resume_and_get(mdp->gce);
	if (ret < 0)
		return ret;

	reinit_completion(&mdp->done);
	ret = mbox_send_message(chan, &mdp->pkt);
	if (ret < 0)
		goto put_gce;
	mbox_client_txdone(chan, 0);

	if (wait_for_completion_timeout(&mdp->done, msecs_to_jiffies(250))) {
		ret = mdp->status;
	} else {
		/* Do not let a late trigger run after buffers have been returned. */
		if (mbox_flush(chan, 10000)) {
			cmdq_mbox_destroy(mdp->cmdq);
			mdp->cmdq = NULL;
		}
		dev_err_ratelimited(mdp->dev, "MDP frame timed out\n");
		ret = -ETIMEDOUT;
	}
put_gce:
	pm_runtime_mark_last_busy(mdp->gce);
	pm_runtime_put_autosuspend(mdp->gce);
	return ret;
}

static int mdp_run_tile(struct mdp_ctx *ctx, dma_addr_t src, dma_addr_t dst,
			const struct mdp_tile *tile)
{
	struct mdp_dev *mdp = ctx->mdp;
	struct clk *clk = tile->wdma ? mdp->wdma_clk : tile->scale ? mdp->rsz_clk : NULL;
	void __iomem *rsz = tile->wdma ? mdp->rsz1 : tile->scale ? mdp->rsz0 : NULL;
	unsigned int output = tile->wdma ? MUTEX_MOD_IDX_MDP_WDMA : MUTEX_MOD_IDX_MDP_WROT0;
	unsigned int scaler = tile->wdma ? MUTEX_MOD_IDX_MDP_RSZ1 : MUTEX_MOD_IDX_MDP_RSZ0;
	int ret;

	if (!mdp->cmdq)
		return -EIO;
	ret = mdp_prepare_cmdq(mdp, tile->wdma);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(mdp->dev);
	if (ret < 0)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(mdp->clks), mdp->clks);
	if (ret)
		goto put_pm;
	ret = clk_prepare_enable(clk);
	if (ret)
		goto disable_clks;
	ret = mtk_mutex_prepare(mdp->mutex);
	if (ret)
		goto disable_extra;

	if (rsz) {
		/* RSZ1 stays in relay mode while RDMA uses the shared SRAM. */
		writel(0, rsz + PRZ_ENABLE);
		writel(BIT(16), rsz + PRZ_ENABLE);
		writel(0, rsz + PRZ_ENABLE);
	}
	ret = mdp_reset(mdp, tile->wdma);
	if (ret)
		goto unprepare;
	ret = mtk_mutex_write_mod(mdp->mutex, MUTEX_MOD_IDX_MDP_RDMA0, false);
	if (ret)
		goto unprepare;
	ret = mtk_mutex_write_mod(mdp->mutex, output, false);
	if (ret)
		goto clear_rdma;
	if (rsz) {
		ret = mtk_mutex_write_mod(mdp->mutex, scaler, false);
		if (ret)
			goto clear_output;
	}
	ret = mtk_mutex_write_sof(mdp->mutex, MUTEX_SOF_IDX_SINGLE_MODE);
	if (ret)
		goto clear_rsz;
	ret = mdp_connect(mdp, tile);
	if (ret)
		goto disconnect;

	mdp_config_rdma(ctx, src, tile);
	if (tile->scale)
		mdp_config_rsz(ctx);
	if (tile->wdma)
		mdp_config_wdma(ctx, dst, tile);
	else
		mdp_config_wrot(ctx, dst, tile);
	ret = mdp_trigger(mdp);
	mtk_mutex_disable(mdp->mutex);
	writel(0, mdp->rdma + MDP_RDMA_EN);
	if (rsz)
		writel(0, rsz + PRZ_ENABLE);
	if (tile->wdma)
		writel(0, mdp->wdma + WDMA_EN);
	else
		writel(0, mdp->wrot + VIDO_ROT_EN);
	if (ret && mdp_reset(mdp, tile->wdma))
		dev_err_ratelimited(mdp->dev, "DMA recovery failed\n");
disconnect:
	mdp_disconnect(mdp, tile);
clear_rsz:
	if (rsz)
		mtk_mutex_write_mod(mdp->mutex, scaler, true);
clear_output:
	mtk_mutex_write_mod(mdp->mutex, output, true);
clear_rdma:
	mtk_mutex_write_mod(mdp->mutex, MUTEX_MOD_IDX_MDP_RDMA0, true);
unprepare:
	mtk_mutex_unprepare(mdp->mutex);
disable_extra:
	clk_disable_unprepare(clk);
disable_clks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(mdp->clks), mdp->clks);
put_pm:
	pm_runtime_put_sync(mdp->dev);
	return ret;
}

static bool mdp_scaling(struct mdp_ctx *ctx)
{
	return ctx->src.width != ctx->dst.width || ctx->src.height != ctx->dst.height;
}

static int mdp_run(struct mdp_ctx *ctx, dma_addr_t src, dma_addr_t dst)
{
	struct mdp_tile tile = { .rotate = v4l2_ctrl_g_ctrl(ctx->rotate) };
	int ret;

	tile.scale = mdp_scaling(ctx);
	/* WROT format 5 is YUYV, but MT6763 WDMA writes luma only for 5. */
	tile.wdma = ctx->mdp->wdma && READ_ONCE(use_wdma) && !tile.rotate &&
		    !tile.scale && ctx->dst.pixelformat == V4L2_PIX_FMT_UYVY;
	while (tile.left < ctx->src.width) {
		tile.width = ctx->src.width - tile.left;
		/* Keep even a short final strip within the tested width limits. */
		if (tile.width > MDP_TILE_WIDTH)
			tile.width = min_t(u32, MDP_TILE_WIDTH,
					   tile.width - MDP_MIN_WIDTH);

		ret = mdp_run_tile(ctx, src, dst, &tile);
		if (ret)
			return ret;
		tile.left += tile.width;
	}

	return 0;
}

static void mdp_work(struct work_struct *work)
{
	struct mdp_dev *mdp = container_of(work, struct mdp_dev, work);
	struct mdp_ctx *ctx = v4l2_m2m_get_curr_priv(mdp->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	int ret;

	ret = mdp_run(ctx, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
		      vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	src->sequence = ctx->sequence[0]++;
	dst->sequence = ctx->sequence[1]++;
	v4l2_m2m_buf_copy_metadata(src, dst);
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : ctx->dst.sizeimage);
	v4l2_m2m_buf_done_and_job_finish(mdp->m2m, m2m, ret ?
					VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void mdp_device_run(void *priv)
{
	struct mdp_ctx *ctx = priv;

	schedule_work(&ctx->mdp->work);
}

static const struct v4l2_m2m_ops mdp_ops = {
	.device_run = mdp_device_run,
};

static struct v4l2_pix_format *mdp_pix(struct mdp_ctx *ctx,
				       enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int mdp_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct mdp_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format *fmt = mdp_pix(ctx, vq->type);
	u32 size = fmt->sizeimage;

	/* Reimporting a source as destination could overwrite unread strips. */
	if ((fmt->width > MDP_TILE_WIDTH || mdp_scaling(ctx)) && vq->memory != VB2_MEMORY_MMAP)
		return -EINVAL;

	if (*num_planes)
		return *num_planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int mdp_buf_prepare(struct vb2_buffer *vb)
{
	struct mdp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = mdp_pix(ctx, vb->type)->sizeimage;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (vb2_plane_size(vb, 0) < size || !IS_ALIGNED(addr, 16) ||
	    addr > U32_MAX - size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type) && vb2_get_plane_payload(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void mdp_buf_queue(struct vb2_buffer *vb)
{
	struct mdp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int mdp_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mdp_ctx *ctx = vb2_get_drv_priv(vq);

	ctx->sequence[!V4L2_TYPE_IS_OUTPUT(vq->type)] = 0;
	return 0;
}

static void mdp_stop_streaming(struct vb2_queue *vq)
{
	struct mdp_ctx *ctx = vb2_get_drv_priv(vq);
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
}

static const struct vb2_ops mdp_queue_ops = {
	.queue_setup = mdp_queue_setup,
	.buf_prepare = mdp_buf_prepare,
	.buf_queue = mdp_buf_queue,
	.start_streaming = mdp_start_streaming,
	.stop_streaming = mdp_stop_streaming,
};

static int mdp_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct mdp_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	for (unsigned int i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &mdp_queue_ops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->mdp->lock;
		q->dev = ctx->mdp->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int mdp_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-mdp-mt6763");
	strscpy(cap->card, "MediaTek MT6763 MDP");
	return 0;
}

static int mdp_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *fmt)
{
	static const u32 formats[] = { V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_UYVY };

	if (fmt->index >= ARRAY_SIZE(formats))
		return -EINVAL;
	fmt->pixelformat = formats[fmt->index];
	return 0;
}

static void mdp_fill_fmt(struct v4l2_pix_format *pix, u32 width, u32 height,
			 u32 fourcc)
{
	*pix = (struct v4l2_pix_format) {
		.width = width,
		.height = height,
		.pixelformat = fourcc == V4L2_PIX_FMT_UYVY ? fourcc : V4L2_PIX_FMT_YUYV,
		.bytesperline = width * 2,
		.sizeimage = width * height * 2,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_SMPTE170M,
		.ycbcr_enc = V4L2_YCBCR_ENC_601,
		.quantization = V4L2_QUANTIZATION_LIM_RANGE,
		.xfer_func = V4L2_XFER_FUNC_709,
	};
}

static int mdp_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mdp_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	u32 width = ctx->src.width;
	u32 height = ctx->src.height;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		u32 max_width = tile_frames ? MDP_MAX_WIDTH : MDP_TILE_WIDTH;

		width = clamp(pix->width, MDP_MIN_WIDTH, max_width);
		width = ALIGN(width, 8);
		height = clamp(pix->height, MDP_MIN_HEIGHT, MDP_MAX_HEIGHT);
	} else if (scale_frames && ctx->mdp->rsz0 && width <= MDP_TILE_WIDTH &&
		   pix->width && pix->height) {
		/* Keep both sides in one strip until boundary phases are known. */
		u32 min_w = max_t(u32, MDP_MIN_WIDTH, width / 2);
		u32 max_w = min_t(u32, MDP_TILE_WIDTH, 2 * width);
		u32 min_h = max_t(u32, MDP_MIN_HEIGHT, DIV_ROUND_UP(height, 2));
		u32 max_h = min_t(u32, MDP_MAX_HEIGHT, 2 * height);

		width = ALIGN(clamp(pix->width, min_w, max_w), 8);
		height = clamp(pix->height, min_h, max_h);
	}
	mdp_fill_fmt(pix, width, height, pix->pixelformat);
	return 0;
}

static int mdp_get_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix = *mdp_pix(file_to_ctx(file), f->type);
	return 0;
}

static int mdp_set_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mdp_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_vq(m2m, f->type)))
		return -EBUSY;

	mdp_try_fmt(file, fh, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
			return -EBUSY;
		mdp_fill_fmt(&ctx->dst, f->fmt.pix.width, f->fmt.pix.height,
			     ctx->dst.pixelformat);
	} else if ((ctx->src.width != f->fmt.pix.width ||
		    ctx->src.height != f->fmt.pix.height) &&
		   vb2_is_busy(v4l2_m2m_get_src_vq(m2m)) &&
		   v4l2_m2m_get_src_vq(m2m)->memory != VB2_MEMORY_MMAP) {
		return -EBUSY;
	}
	*mdp_pix(ctx, f->type) = f->fmt.pix;
	return 0;
}

static const struct v4l2_ioctl_ops mdp_ioctl_ops = {
	.vidioc_querycap = mdp_querycap,
	.vidioc_enum_fmt_vid_cap = mdp_enum_fmt,
	.vidioc_enum_fmt_vid_out = mdp_enum_fmt,
	.vidioc_g_fmt_vid_cap = mdp_get_fmt,
	.vidioc_g_fmt_vid_out = mdp_get_fmt,
	.vidioc_s_fmt_vid_cap = mdp_set_fmt,
	.vidioc_s_fmt_vid_out = mdp_set_fmt,
	.vidioc_try_fmt_vid_cap = mdp_try_fmt,
	.vidioc_try_fmt_vid_out = mdp_try_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int mdp_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct mdp_dev *mdp = video_drvdata(file);
	struct mdp_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->mdp = mdp;
	mdp_fill_fmt(&ctx->src, 320, 240, V4L2_PIX_FMT_YUYV);
	ctx->dst = ctx->src;
	v4l2_fh_init(&ctx->fh, vdev);
	v4l2_ctrl_handler_init(&ctx->ctrls, 1);
	ctx->rotate = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_ROTATE,
					0, 180, 180, 0);
	ret = ctx->ctrls.error;
	if (ret)
		goto free_ctx;

	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(mdp->m2m, ctx, mdp_queue_init);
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

static int mdp_release(struct file *file)
{
	struct mdp_ctx *ctx = file_to_ctx(file);

	mutex_lock(&ctx->mdp->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->mdp->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mdp_fops = {
	.owner = THIS_MODULE,
	.open = mdp_open,
	.release = mdp_release,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static void mdp_put_mutex(void *data)
{
	mtk_mutex_put(data);
}

static int mdp_get_mutex(struct mdp_dev *mdp)
{
	struct device *dev = mdp->dev;
	struct platform_device *pdev;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "mediatek,mutex", 0);
	if (!np)
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(&pdev->dev);
		return -EINVAL;
	}
	/* Keep mutex 0 available for the display stream EOF event. */
	mdp->mutex = mtk_mutex_get_by_id(&pdev->dev, MDP_MUTEX_ID);
	put_device(&pdev->dev);
	if (IS_ERR(mdp->mutex))
		return PTR_ERR(mdp->mutex);
	return devm_add_action_or_reset(dev, mdp_put_mutex, mdp->mutex);
}

static void mdp_v4l2_release(struct v4l2_device *v4l2)
{
	struct mdp_dev *mdp = container_of(v4l2, struct mdp_dev, v4l2);

	v4l2_m2m_release(mdp->m2m);
	kfree(mdp);
}

static void mdp_unregister(void *data)
{
	struct mdp_dev *mdp = data;

	v4l2_device_unregister(&mdp->v4l2);
	v4l2_device_put(&mdp->v4l2);
}

static int mdp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mdp_dev *mdp;
	struct video_device *vdev;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	mdp = kzalloc_obj(*mdp);
	if (!mdp)
		return -ENOMEM;
	mdp->dev = dev;
	mutex_init(&mdp->lock);
	INIT_WORK(&mdp->work, mdp_work);
	mdp->m2m = v4l2_m2m_init(&mdp_ops);
	if (IS_ERR(mdp->m2m)) {
		ret = PTR_ERR(mdp->m2m);
		kfree(mdp);
		return ret;
	}

	mdp->v4l2.release = mdp_v4l2_release;
	ret = v4l2_device_register(dev, &mdp->v4l2);
	if (ret) {
		mdp_v4l2_release(&mdp->v4l2);
		return ret;
	}
	platform_set_drvdata(pdev, mdp);

	ret = devm_add_action_or_reset(dev, mdp_unregister, mdp);
	if (ret)
		return ret;

	mdp->rdma = devm_platform_ioremap_resource_byname(pdev, "rdma0");
	if (IS_ERR(mdp->rdma))
		return PTR_ERR(mdp->rdma);
	mdp->wrot = devm_platform_ioremap_resource_byname(pdev, "wrot0");
	if (IS_ERR(mdp->wrot))
		return PTR_ERR(mdp->wrot);
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "rsz0")) {
		mdp->rsz0 = devm_platform_ioremap_resource_byname(pdev, "rsz0");
		if (IS_ERR(mdp->rsz0))
			return PTR_ERR(mdp->rsz0);
		mdp->rsz_clk = devm_clk_get(dev, "rsz0");
		if (IS_ERR(mdp->rsz_clk))
			return dev_err_probe(dev, PTR_ERR(mdp->rsz_clk), "No RSZ0 clock\n");
	}
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "wdma")) {
		mdp->rsz1 = devm_platform_ioremap_resource_byname(pdev, "rsz1");
		if (IS_ERR(mdp->rsz1))
			return PTR_ERR(mdp->rsz1);
		mdp->wdma = devm_platform_ioremap_resource_byname(pdev, "wdma");
		if (IS_ERR(mdp->wdma))
			return PTR_ERR(mdp->wdma);
		mdp->wdma_clk = devm_clk_get(dev, "wdma");
		if (IS_ERR(mdp->wdma_clk))
			return dev_err_probe(dev, PTR_ERR(mdp->wdma_clk), "No WDMA clock\n");
	}
	mdp->mmsys = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,mmsys");
	if (IS_ERR(mdp->mmsys))
		return dev_err_probe(dev, PTR_ERR(mdp->mmsys), "No MMSYS\n");

	mdp->clks[0].id = "rdma0";
	mdp->clks[1].id = "wrot0";
	/* RDMA reads from the shared line buffer clocked by RSZ1. */
	mdp->clks[2].id = "rsz1";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(mdp->clks), mdp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get MDP clocks\n");
	ret = mdp_get_mutex(mdp);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to acquire MDP mutex\n");
	ret = mdp_init_cmdq(mdp);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set up MDP commands\n");
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	vdev = &mdp->vdev;
	strscpy(vdev->name, "mtk-mdp-mt6763");
	vdev->v4l2_dev = &mdp->v4l2;
	vdev->fops = &mdp_fops;
	vdev->ioctl_ops = &mdp_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &mdp->lock;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M;
	video_set_drvdata(vdev, mdp);
	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

static void mdp_remove(struct platform_device *pdev)
{
	struct mdp_dev *mdp = platform_get_drvdata(pdev);

	video_unregister_device(&mdp->vdev);
	mutex_lock(&mdp->lock);
	v4l2_m2m_suspend(mdp->m2m);
	mutex_unlock(&mdp->lock);
	cancel_work_sync(&mdp->work);
}

static int mdp_suspend(struct device *dev)
{
	struct mdp_dev *mdp = dev_get_drvdata(dev);

	mutex_lock(&mdp->lock);
	v4l2_m2m_suspend(mdp->m2m);
	mutex_unlock(&mdp->lock);
	return 0;
}

static int mdp_resume(struct device *dev)
{
	struct mdp_dev *mdp = dev_get_drvdata(dev);

	v4l2_m2m_resume(mdp->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mdp_pm_ops, mdp_suspend, mdp_resume);

static const struct of_device_id mdp_of_match[] = {
	{ .compatible = "mediatek,mt6763-mdp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mdp_of_match);

static struct platform_driver mdp_driver = {
	.probe = mdp_probe,
	.remove = mdp_remove,
	.driver = {
		.name = "mtk-mdp-mt6763",
		.of_match_table = mdp_of_match,
		.pm = pm_sleep_ptr(&mdp_pm_ops),
	},
};
module_platform_driver(mdp_driver);

MODULE_DESCRIPTION("MediaTek MT6763 media data path");
MODULE_LICENSE("GPL");

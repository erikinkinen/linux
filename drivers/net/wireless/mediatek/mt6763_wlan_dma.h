/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6763 AHB WLAN AP DMA channel. The caller serializes all HIF access. */
#ifndef _MT6763_WLAN_DMA_H
#define _MT6763_WLAN_DMA_H

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define HIF_DMA_FLAG		0x00
#define HIF_DMA_INT_EN		0x04
#define HIF_DMA_EN		0x08
#define HIF_DMA_RST		0x0c
#define HIF_DMA_CON		0x18
#define HIF_DMA_SRC		0x1c
#define HIF_DMA_DST		0x20
#define HIF_DMA_LEN		0x24
#define HIF_DMA_SRC_HI		0x54
#define HIF_DMA_DST_HI		0x58
#define HIF_DMA_BURST		GENMASK(17, 16)
#define HIF_DMA_DIR_RX		BIT(0)
#define HIF_DMA_FIX		BIT(1)
#define HIF_DMA_INCR		BIT(31)

struct mt6763_dma {
	struct device *dev;
	struct clk *clk;
	void __iomem *regs;
	void __iomem *hif;
	resource_size_t fifo;
	void *buf;
	dma_addr_t addr;
	bool active;
};

static int mt6763_dma_init(struct mt6763_dma *dma, struct platform_device *pdev,
			   void __iomem *hif)
{
	struct device *dev = pdev->dev.parent;
	struct resource *mem, *channel;
	u64 mask;

	mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	channel = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!mem || !channel || !dev || !hif)
		return -ENODEV;
	/* Only the dedicated slice is safe. The other channels include I2C. */
	if (mem->start != 0x180f0000 || resource_size(mem) < HSTCR + 4 ||
	    channel->start != 0x11000080 || resource_size(channel) != 0x80)
		return -EINVAL;

	/* Keep the parent's existing limits, including a narrower DMA mask. */
	if (!dev->dma_mask || !*dev->dma_mask || !dev->coherent_dma_mask)
		return -ENODEV;
	mask = min_t(u64, dma_get_mask(dev), dev->coherent_dma_mask);
	mask = min_t(u64, mask, DMA_BIT_MASK(34));
	if (mask < DMA_BIT_MASK(32))
		return -ERANGE;

	dma->regs = devm_ioremap_resource(&pdev->dev, channel);
	if (IS_ERR(dma->regs))
		return PTR_ERR(dma->regs);
	dma->clk = clk_get(dev, "wlan-dma");
	if (IS_ERR(dma->clk))
		return PTR_ERR(dma->clk);

	/* The shared allocation is serialized by the HIF mutex. Keep both
	 * allocation and clock outside devres in case the channel wedges.
	 */
	dma->buf = dma_alloc_coherent(dev, HIF_MAX_PACKET, &dma->addr, GFP_KERNEL);
	if (!dma->buf) {
		clk_put(dma->clk);
		return -ENOMEM;
	}
	if (!IS_ALIGNED(dma->addr, 4) || dma->addr > mask - (HIF_MAX_PACKET - 1)) {
		dma_free_coherent(dev, HIF_MAX_PACKET, dma->buf, dma->addr);
		dma->buf = NULL;
		clk_put(dma->clk);
		return -ERANGE;
	}
	dma->dev = dev;
	dma->fifo = mem->start + WTDR0;
	dma->hif = hif;
	return 0;
}

/* Only a completed RX has a destination. Even after reset, the engine
 * must release the buffer before we can copy or erase any bytes.
 */
static bool mt6763_dma_finish(struct mt6763_dma *dma, void *rx, size_t len)
{
	if (readl(dma->regs + HIF_DMA_EN) & BIT(0))
		return false;
	if (rx)
		memcpy(rx, dma->buf, len);
	memzero_explicit(dma->buf, len);
	clk_disable_unprepare(dma->clk);
	dma->active = false;
	module_put(THIS_MODULE);
	return true;
}

/* A late idle indication has no live request. Discard the whole packet. */
static bool mt6763_dma_idle(struct mt6763_dma *dma)
{
	return !dma->active || mt6763_dma_finish(dma, NULL, HIF_MAX_PACKET);
}

static int mt6763_dma_wait_idle(struct mt6763_dma *dma)
{
	u32 v;

	return readl_poll_timeout(dma->regs + HIF_DMA_EN, v, !(v & BIT(0)), 10, 10000);
}

static void mt6763_dma_reset(struct mt6763_dma *dma)
{
	void __iomem *rst = dma->regs + HIF_DMA_RST;

	/* Warm reset lets a pending transfer finish. Escalate only on this
	 * channel. Even a hard reset must be followed by an idle check.
	 */
	writel(BIT(0), rst);
	if (!mt6763_dma_wait_idle(dma))
		return;
	writel(BIT(1), rst);
	usleep_range(1000, 1500);
	writel(0, rst);
	mt6763_dma_wait_idle(dma);
}

/* Only -EAGAIN permits the caller to issue the same FIFO request by PIO. */
static int mt6763_dma_transfer(struct mt6763_dma *dma, u32 port, void *buf,
			       int n, bool write)
{
	void __iomem *regs = dma->regs, *hif = dma->hif;
	bool tx = port < 2;
	u64 fifo, src, dst;
	u32 v, int_en;
	int ret;

	if (dma->active)
		return -EBUSY;
	if (!buf || n <= 0 || n > HIF_MAX_PACKET || port > 3 || write != tx)
		return -EINVAL;
	if (!dma->buf || !IS_ALIGNED(n, 4))
		return -EAGAIN;
	/* Keep the driver, its parent dependency and the channel owner alive
	 * until EN clears, including after both reset attempts have failed.
	 */
	if (!try_module_get(THIS_MODULE))
		return -EAGAIN;
	if (clk_prepare_enable(dma->clk)) {
		module_put(THIS_MODULE);
		return -EAGAIN;
	}
	dma->active = true;
	if (readl(regs + HIF_DMA_EN) & BIT(0))
		return -EBUSY;

	/* Clear any previous completion before selecting a HIF FIFO. */
	writel(0, regs + HIF_DMA_INT_EN);
	writel(0, regs + HIF_DMA_FLAG);
	if (readl(regs + HIF_DMA_FLAG) & BIT(0))
		return mt6763_dma_idle(dma) ? -EAGAIN : -EBUSY;

	fifo = dma->fifo + port * 4;
	src = write ? dma->addr : fifo;
	dst = write ? fifo : dma->addr;
	if (write)
		memcpy(dma->buf, buf, n);

	int_en = readl(hif + WHLPCR) & HIF_INT_ENABLE;
	if (int_en)
		writel(HIF_INT_DISABLE, hif + WHLPCR);
	readl(hif + WHIER);
	readl(hif + HSTCR);
	writel(BIT(24) | (port << 20) | n, hif + HSTCR);

	v = readl(regs + HIF_DMA_CON);
	v &= ~(HIF_DMA_INCR | HIF_DMA_FIX | HIF_DMA_DIR_RX | HIF_DMA_BURST);
	v |= HIF_DMA_BURST;
	if (!write)
		v |= HIF_DMA_DIR_RX;
	writel(v, regs + HIF_DMA_CON);
	writel(lower_32_bits(src), regs + HIF_DMA_SRC);
	writel(upper_32_bits(src), regs + HIF_DMA_SRC_HI);
	writel(lower_32_bits(dst), regs + HIF_DMA_DST);
	writel(upper_32_bits(dst), regs + HIF_DMA_DST_HI);
	writel(n, regs + HIF_DMA_LEN);
	writel(BIT(0), regs + HIF_DMA_INT_EN);
	/* Ordered MMIO publishes coherent writes before launch. */
	writel(BIT(0), regs + HIF_DMA_EN);
	ret = readl_poll_timeout(regs + HIF_DMA_FLAG, v, v & BIT(0), 5, 50000);
	writel(0, regs + HIF_DMA_INT_EN);
	writel(0, regs + HIF_DMA_FLAG);
	if (mt6763_dma_wait_idle(dma)) {
		mt6763_dma_reset(dma);
		ret = -ETIMEDOUT;
	}
	if (!mt6763_dma_finish(dma, !ret && !write ? buf : NULL, n))
		return -EIO;
	if (!ret && int_en)
		writel(HIF_INT_ENABLE, hif + WHLPCR);
	return ret;
}

static bool mt6763_dma_exit(struct mt6763_dma *dma)
{
	if (!dma->buf)
		return true;
	if (!mt6763_dma_idle(dma)) {
		dev_crit(dma->dev, "WLAN DMA still active, retaining buffer and clock\n");
		return false;
	}
	memzero_explicit(dma->buf, HIF_MAX_PACKET);
	dma_free_coherent(dma->dev, HIF_MAX_PACKET, dma->buf, dma->addr);
	dma->buf = NULL;
	clk_put(dma->clk);
	return true;
}

#endif /* _MT6763_WLAN_DMA_H */

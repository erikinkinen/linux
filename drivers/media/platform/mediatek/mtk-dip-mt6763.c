// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 second-pass camera processor */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>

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
#define DIP_DMA_PAIR(n)		(((n) << 16) | (n))

struct mt6763_dip {
	void __iomem *regs;
	struct clk *clk;
	struct dentry *status;
};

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
			DIP_DMA_PAIR(port->depth),
			DIP_DMA_PAIR(port->threshold),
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

static DEFINE_RUNTIME_DEV_PM_OPS(dip_pm_ops, dip_runtime_suspend,
				 dip_runtime_resume, NULL);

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

static int dip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_dip *dip;
	int ret;

	if (!device_iommu_mapped(dev))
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

	dip->status = debugfs_create_file(dev_name(dev), 0400, NULL, dev, &dip_status_fops);
	dev_info(dev, "verified %u idle queues and %zu DMA FIFOs\n",
		 DIP_CQ_THREADS, ARRAY_SIZE(dip_ports));
	return 0;
}

static void dip_remove(struct platform_device *pdev)
{
	struct mt6763_dip *dip = platform_get_drvdata(pdev);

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

// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 CAM_A first-pass image processor */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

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

static int cam_probe(struct platform_device *pdev)
{
	struct clk_bulk_data clocks[] = {
		{ .id = "cam" },
		{ .id = "camtg" },
	};
	struct device *dev = &pdev->dev;
	struct cam_state state;
	void __iomem *base;
	unsigned int i;
	int ret;

	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV, "CAM_A requires an IOMMU\n");

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	for (i = 0; i < ARRAY_SIZE(clocks); i++) {
		clocks[i].clk = devm_clk_get(dev, clocks[i].id);
		if (IS_ERR(clocks[i].clk))
			return dev_err_probe(dev, PTR_ERR(clocks[i].clk),
					     "cannot get %s clock\n", clocks[i].id);
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot power CAM_A\n");
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(clocks), clocks);
	if (ret)
		goto put_pm;

	cam_read_state(base, &state);
	cam_report(dev, &state);
	if (!cam_idle(&state))
		ret = -EBUSY;
	else if (reset_test) {
		ret = cam_reset_idle(base, &state);
		if (ret)
			cam_report(dev, &state);
		else
			dev_info(dev, "CAM_A local reset acknowledged and idle\n");
	}

	clk_bulk_disable_unprepare(ARRAY_SIZE(clocks), clocks);
put_pm:
	pm_runtime_put_sync(dev);
	if (ret)
		return dev_err_probe(dev, ret, "CAM_A idle check failed\n");

	return 0;
}

static const struct of_device_id cam_match[] = {
	{ .compatible = "mediatek,mt6763-isp" },
	{ }
};
MODULE_DEVICE_TABLE(of, cam_match);

static struct platform_driver cam_driver = {
	.probe = cam_probe,
	.driver = {
		.name = "mtk-isp-mt6763",
		.of_match_table = cam_match,
	},
};
module_platform_driver(cam_driver);

MODULE_DESCRIPTION("MediaTek MT6763 first-pass image processor");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 modem Cross Core Interface doorbells */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define CCIF_BUSY	0x04
#define CCIF_TCHNUM	0x0c
#define CCIF_RCHNUM	0x10
#define CCIF_ACK	0x14

#define CCIF_CHANNELS	24

struct mtk_ccif {
	struct mbox_controller mbox;
	struct mbox_chan channels[CCIF_CHANNELS];
	struct clk_bulk_data clks[2];
	void __iomem *base;
	int irq[2];
	unsigned long active;
	spinlock_t tx_lock; /* Serialize the shared transmit selector */
};

static struct mtk_ccif *chan_to_ccif(struct mbox_chan *chan)
{
	return container_of(chan->mbox, struct mtk_ccif, mbox);
}

static unsigned long mtk_ccif_mask(unsigned int bank)
{
	return bank ? GENMASK(CCIF_CHANNELS - 1, 16) : GENMASK(15, 0);
}

static irqreturn_t mtk_ccif_irq(int irq, void *data)
{
	struct mtk_ccif *ccif = data;
	unsigned long pending;
	unsigned int i;

	pending = readl(ccif->base + CCIF_RCHNUM);
	pending &= mtk_ccif_mask(irq == ccif->irq[1]);
	if (!pending)
		return IRQ_NONE;

	/*
	 * Doorbells carry no payload. Rearm before the client drains its
	 * shared queue so that new work can raise another notification.
	 */
	writel(pending, ccif->base + CCIF_ACK);
	/* Pair with startup before dereferencing any channel client. */
	pending &= smp_load_acquire(&ccif->active);
	for_each_set_bit(i, &pending, CCIF_CHANNELS)
		mbox_chan_received_data(&ccif->channels[i], NULL);

	return IRQ_HANDLED;
}

static bool mtk_ccif_peek(struct mbox_chan *chan)
{
	struct mtk_ccif *ccif = chan_to_ccif(chan);

	return readl(ccif->base + CCIF_RCHNUM) & BIT(chan - ccif->channels);
}

static int mtk_ccif_send(struct mbox_chan *chan, void *data)
{
	struct mtk_ccif *ccif = chan_to_ccif(chan);
	unsigned int id = chan - ccif->channels;

	guard(spinlock_irqsave)(&ccif->tx_lock);
	if (readl(ccif->base + CCIF_BUSY) & BIT(id))
		return -EBUSY;

	/* BUSY is write-one-to-set. TCHNUM takes an index, not a mask. */
	writel(BIT(id), ccif->base + CCIF_BUSY);
	writel(id, ccif->base + CCIF_TCHNUM);

	return 0;
}

static int mtk_ccif_startup(struct mbox_chan *chan)
{
	struct mtk_ccif *ccif = chan_to_ccif(chan);
	unsigned int id = chan - ccif->channels;
	unsigned int bank = id / 16;
	unsigned long active = ccif->active;
	int ret;

	/* The mailbox core serializes channel startup and shutdown. */
	if (!active) {
		ret = clk_bulk_prepare_enable(ARRAY_SIZE(ccif->clks), ccif->clks);
		if (ret)
			return ret;
	}

	/* Publish the initialized client before allowing delivery. */
	smp_store_release(&ccif->active, active | BIT(id));
	if (!(active & mtk_ccif_mask(bank)))
		enable_irq(ccif->irq[bank]);

	return 0;
}

static void mtk_ccif_shutdown(struct mbox_chan *chan)
{
	struct mtk_ccif *ccif = chan_to_ccif(chan);
	unsigned int id = chan - ccif->channels;
	unsigned int bank = id / 16;
	unsigned long active = ccif->active & ~BIT(id);

	/* Exclude this channel before draining callbacks already in flight. */
	smp_store_release(&ccif->active, active);
	if (active & mtk_ccif_mask(bank))
		synchronize_irq(ccif->irq[bank]);
	else
		disable_irq(ccif->irq[bank]);

	if (!active)
		clk_bulk_disable_unprepare(ARRAY_SIZE(ccif->clks), ccif->clks);
}

static const struct mbox_chan_ops mtk_ccif_ops = {
	.startup = mtk_ccif_startup,
	.shutdown = mtk_ccif_shutdown,
	.peek_data = mtk_ccif_peek,
	.send_data_sync = mtk_ccif_send,
};

static int mtk_ccif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_ccif *ccif;
	unsigned int i;
	int ret;

	ccif = devm_kzalloc(dev, sizeof(*ccif), GFP_KERNEL);
	if (!ccif)
		return -ENOMEM;

	ccif->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ccif->base))
		return PTR_ERR(ccif->base);

	ccif->clks[0].id = "ap";
	ccif->clks[1].id = "md";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(ccif->clks), ccif->clks);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get interface clocks\n");

	spin_lock_init(&ccif->tx_lock);
	for (i = 0; i < ARRAY_SIZE(ccif->irq); i++) {
		ccif->irq[i] = platform_get_irq(pdev, i);
		if (ccif->irq[i] < 0)
			return ccif->irq[i];

		ret = devm_request_irq(dev, ccif->irq[i], mtk_ccif_irq,
				       IRQF_NO_AUTOEN, dev_name(dev), ccif);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to request IRQ %u\n", i);
	}

	ccif->mbox.dev = dev;
	ccif->mbox.ops = &mtk_ccif_ops;
	ccif->mbox.chans = ccif->channels;
	ccif->mbox.num_chans = ARRAY_SIZE(ccif->channels);
	for (i = 0; i < ccif->mbox.num_chans; i++)
		ccif->channels[i].sync_caps = MBOX_CHAN_CAP_SYNC_ATOMIC;

	return devm_mbox_controller_register(dev, &ccif->mbox);
}

static const struct of_device_id mtk_ccif_match[] = {
	{ .compatible = "mediatek,mt6763-ccif" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_ccif_match);

static struct platform_driver mtk_ccif_driver = {
	.probe = mtk_ccif_probe,
	.driver = {
		.name = "mtk-ccif",
		.of_match_table = mtk_ccif_match,
	},
};
module_platform_driver(mtk_ccif_driver);

MODULE_DESCRIPTION("MediaTek modem Cross Core Interface doorbells");
MODULE_LICENSE("GPL");

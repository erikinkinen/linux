// SPDX-License-Identifier: GPL-2.0-only
/* GNSS byte stream over the MediaTek MT6763 connectivity processor's STP. */

#include <linux/gnss.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mt6763-consys.h>

static void mt6763_gnss_error(struct gnss_device *gdev)
{
	WRITE_ONCE(gdev->io_error, true);
	wake_up_interruptible(&gdev->read_queue);
}

static void mt6763_gnss_receive(void *ctx, const u8 *data, size_t len)
{
	struct gnss_device *gdev = ctx;

	if (READ_ONCE(gdev->io_error))
		return;

	/*
	 * One STP worker produces the stream. Readers can only increase the
	 * available space here. A missing fragment invalidates the stream
	 * until the last close, even if later payloads would fit.
	 */
	if (!data || len > kfifo_avail(&gdev->read_fifo)) {
		mt6763_gnss_error(gdev);
		dev_warn_ratelimited(&gdev->dev, "GNSS receive %s\n",
				     data ? "overrun" : "interrupted");
		return;
	}

	gnss_insert_raw(gdev, data, len);
}

static int mt6763_gnss_open(struct gnss_device *gdev)
{
	const struct mt6763_stp_transport *t = gnss_get_drvdata(gdev);

	return t->open(t->port, gdev, mt6763_gnss_receive);
}

static void mt6763_gnss_close(struct gnss_device *gdev)
{
	const struct mt6763_stp_transport *t = gnss_get_drvdata(gdev);

	t->close(t->port);
}

static int mt6763_gnss_write(struct gnss_device *gdev, const u8 *data, size_t len)
{
	const struct mt6763_stp_transport *t = gnss_get_drvdata(gdev);
	int ret;

	ret = t->send(t->port, data, len);
	/* A lost ACK leaves STP unusable. Wake readers awaiting a reply. */
	if (ret == -ETIMEDOUT)
		mt6763_gnss_error(gdev);
	if (ret)
		return ret;

	return len;
}

static const struct gnss_operations mt6763_gnss_ops = {
	.open = mt6763_gnss_open,
	.close = mt6763_gnss_close,
	.write_raw = mt6763_gnss_write,
};

static int mt6763_gnss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gnss_device *gdev;
	int ret;

	if (!dev_get_platdata(dev))
		return -ENODEV;

	gdev = gnss_allocate_device(dev);
	if (!gdev)
		return -ENOMEM;

	gdev->ops = &mt6763_gnss_ops;
	gdev->type = GNSS_TYPE_MTK;
	gdev->supports_exclusive = true;
	/* Keep each escaped DSP upload fragment within a single STP packet. */
	gdev->write_buf_size = SZ_2K;
	gnss_set_drvdata(gdev, dev_get_platdata(dev));
	platform_set_drvdata(pdev, gdev);

	ret = gnss_register_device(gdev);
	if (ret)
		gnss_put_device(gdev);
	return ret;
}

static void mt6763_gnss_remove(struct platform_device *pdev)
{
	struct gnss_device *gdev = platform_get_drvdata(pdev);

	gnss_deregister_device(gdev);
	gnss_put_device(gdev);
}

/* Serialize against the GNSS core's first open, writes and final close. */
static int mt6763_gnss_suspend(struct device *dev)
{
	struct gnss_device *gdev = dev_get_drvdata(dev);

	guard(rwsem_write)(&gdev->rwsem);
	if (gdev->count && !gdev->disconnected) {
		mt6763_gnss_close(gdev);
		guard(mutex)(&gdev->read_mutex);
		kfifo_reset(&gdev->read_fifo);
	}

	return 0;
}

static int mt6763_gnss_resume(struct device *dev)
{
	struct gnss_device *gdev = dev_get_drvdata(dev);
	int ret;

	guard(rwsem_write)(&gdev->rwsem);
	if (!gdev->count || gdev->disconnected || READ_ONCE(gdev->io_error))
		return 0;

	ret = mt6763_gnss_open(gdev);
	if (ret)
		mt6763_gnss_error(gdev);

	return ret;
}

static void mt6763_gnss_shutdown(struct platform_device *pdev)
{
	mt6763_gnss_suspend(&pdev->dev);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6763_gnss_pm_ops, mt6763_gnss_suspend, mt6763_gnss_resume);

static struct platform_driver mt6763_gnss_driver = {
	.probe = mt6763_gnss_probe,
	.remove = mt6763_gnss_remove,
	.shutdown = mt6763_gnss_shutdown,
	.driver = {
		.name = "mt6763-gnss",
		.pm = pm_sleep_ptr(&mt6763_gnss_pm_ops),
	},
};
module_platform_driver(mt6763_gnss_driver);

MODULE_ALIAS("platform:mt6763-gnss");
MODULE_DESCRIPTION("GNSS transport for MediaTek MT6763");
MODULE_LICENSE("GPL");

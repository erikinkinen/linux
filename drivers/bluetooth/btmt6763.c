// SPDX-License-Identifier: GPL-2.0-only
/* Bluetooth HCI over the MT6763 connectivity processor's STP channel. */

#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/usb.h>
#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>
#include <net/bluetooth/hci_h4.h>

#include "btmtk.h"

#define MT6763_BT_ADDR	"mediatek/mt6763/BT_Addr"
#define MT6763_BT_TX_DEPTH	128

struct btmt6763 {
	struct device *parent;
	struct hci_dev *hdev;
	const struct mt6763_bt_transport *transport;
	struct sk_buff_head queue;
	struct work_struct tx;
	struct sk_buff *rx;
	bool transport_up;
	bool tx_failed;
};

static const struct h4_recv_pkt btmt6763_pkts[] = {
	{ H4_RECV_ACL, .recv = hci_recv_frame },
	{ H4_RECV_SCO, .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = hci_recv_frame },
};

/* A failed send and a shared transport failure may report the same loss. */
static void btmt6763_fail(struct btmt6763 *bt)
{
	bool reset = false;

	scoped_guard(spinlock_irqsave, &bt->queue.lock) {
		if (bt->tx_failed)
			return;

		bt->tx_failed = true;
		reset = bt->transport_up;
	}
	skb_queue_purge(&bt->queue);
	if (reset && test_bit(HCI_UP, &bt->hdev->flags))
		hci_reset_dev(bt->hdev);
}

static void btmt6763_receive(void *ctx, const u8 *data, size_t len)
{
	struct btmt6763 *bt = ctx;
	struct hci_dev *hdev = bt->hdev;

	bt->rx = h4_recv_skb(hdev, NULL, NULL, bt->rx, data, len,
			     btmt6763_pkts, ARRAY_SIZE(btmt6763_pkts));
	if (IS_ERR(bt->rx)) {
		hdev->stat.err_rx++;
		bt->rx = NULL;
		return;
	}

	hdev->stat.byte_rx += len;
}

static int btmt6763_open(struct hci_dev *hdev)
{
	struct btmt6763 *bt = hci_get_drvdata(hdev);
	const struct mt6763_bt_transport *t = bt->transport;
	int ret;

	ret = pm_runtime_resume_and_get(bt->parent);
	if (ret)
		return ret;

	ret = t->open(t->btif, bt, btmt6763_receive);
	if (ret) {
		pm_runtime_put_sync_suspend(bt->parent);
		return ret;
	}

	guard(spinlock_irqsave)(&bt->queue.lock);
	bt->tx_failed = false;
	bt->transport_up = true;
	return 0;
}

static int btmt6763_flush(struct hci_dev *hdev)
{
	struct btmt6763 *bt = hci_get_drvdata(hdev);

	cancel_work_sync(&bt->tx);
	skb_queue_purge(&bt->queue);
	return 0;
}

static int btmt6763_close(struct hci_dev *hdev)
{
	struct btmt6763 *bt = hci_get_drvdata(hdev);
	const struct mt6763_bt_transport *t = bt->transport;

	scoped_guard(spinlock_irqsave, &bt->queue.lock) {
		if (!bt->transport_up)
			return 0;

		bt->transport_up = false;
	}
	btmt6763_flush(hdev);
	t->close(t->btif);
	kfree_skb(bt->rx);
	bt->rx = NULL;
	pm_runtime_put_sync_suspend(bt->parent);
	return 0;
}

static void btmt6763_tx(struct work_struct *work)
{
	struct btmt6763 *bt = container_of(work, struct btmt6763, tx);
	const struct mt6763_bt_transport *t = bt->transport;
	struct hci_dev *hdev = bt->hdev;
	struct sk_buff *skb;
	int ret;

	while ((skb = skb_dequeue(&bt->queue))) {
		ret = skb_linearize(skb);
		if (!ret)
			ret = t->send(t->btif, skb->data, skb->len);
		if (ret) {
			hdev->stat.err_tx++;
			dev_err_ratelimited(&hdev->dev, "STP send failed: %d\n", ret);
		} else {
			hdev->stat.byte_tx += skb->len;
		}
		kfree_skb(skb);
		if (ret == -ETIMEDOUT) {
			/*
			 * A scheduled worker can run again before HCI closes
			 * the transport. No more packets can enter the STP
			 * window until the controller has been reopened.
			 */
			scoped_guard(spinlock_irqsave, &bt->queue.lock)
				bt->tx_failed = true;
			skb_queue_purge(&bt->queue);
			if (test_bit(HCI_UP, &hdev->flags))
				hci_reset_dev(hdev);
			break;
		}
	}
}

static int btmt6763_enqueue(struct btmt6763 *bt, struct sk_buff *skb, u8 type)
{
	struct hci_dev *hdev = bt->hdev;

	guard(spinlock_irqsave)(&bt->queue.lock);
	if (!bt->transport_up || bt->tx_failed)
		return -EHOSTDOWN;
	if (bt->queue.qlen >= MT6763_BT_TX_DEPTH)
		return -ENOBUFS;

	switch (type) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		break;
	default:
		return -EINVAL;
	}

	*(u8 *)skb_push(skb, 1) = type;
	__skb_queue_tail(&bt->queue, skb);
	schedule_work(&bt->tx);
	return 0;
}

static int btmt6763_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmt6763 *bt = hci_get_drvdata(hdev);
	u8 type = hci_skb_pkt_type(skb);
	int ret;

	if (skb->len > HCI_MAX_FRAME_SIZE)
		return -EMSGSIZE;
	ret = skb_cow_head(skb, 1);
	if (!ret)
		ret = btmt6763_enqueue(bt, skb, type);
	if (ret != -ENOMEM && ret != -ENOBUFS)
		return ret;

	/*
	 * HCI accounts a data credit even when ->send() fails. The
	 * controller cannot complete a packet it never received. Commands
	 * propagate the error and SCO without flow control has no credit
	 * to recover. HCI retains ownership of the rejected skb.
	 */
	hdev->stat.err_tx++;
	if (hci_dev_test_flag(hdev, HCI_USER_CHANNEL))
		return ret;
	if (type == HCI_ACLDATA_PKT ||
	    (type == HCI_SCODATA_PKT && hci_dev_test_flag(hdev, HCI_SCO_FLOWCTL)))
		btmt6763_fail(bt);

	return ret;
}

static int btmt6763_read_addr(struct device *dev, bdaddr_t *addr)
{
	const struct firmware *fw;
	u8 p[sizeof(*addr)];
	int ret;

	ret = mt6763_consys_read_cell(dev->parent, "bd-address", p, sizeof(p));
	if (ret == -ENOENT) {
		/* The legacy factory file has the same six leading bytes. */
		ret = request_firmware_direct(&fw, MT6763_BT_ADDR, dev);
		if (ret)
			return ret;
		if (fw->size == 112)
			memcpy(p, fw->data, sizeof(p));
		else
			ret = -EINVAL;
		release_firmware(fw);
	}
	if (ret)
		return ret;

	if ((p[0] & 1) || !memchr_inv(p, p[0], sizeof(p)) ||
	    (!p[0] && !p[1] && p[2] == 0x46))
		return -EINVAL;

	/* Factory data is most significant byte first, HCI is LSB first. */
	for (int i = 0; i < sizeof(p); i++)
		addr->b[i] = p[sizeof(p) - 1 - i];
	return 0;
}

static int btmt6763_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hci_dev *hdev;
	struct btmt6763 *bt;
	int ret;

	if (!dev_get_platdata(dev))
		return -ENODEV;

	hdev = hci_alloc_dev_priv(sizeof(*bt));
	if (!hdev)
		return -ENOMEM;

	bt = hci_get_priv(hdev);
	bt->hdev = hdev;
	bt->parent = dev->parent;
	bt->transport = dev_get_platdata(dev);
	skb_queue_head_init(&bt->queue);
	INIT_WORK(&bt->tx, btmt6763_tx);

	hdev->bus = HCI_IPC;
	hdev->manufacturer = 70;
	hdev->open = btmt6763_open;
	hdev->close = btmt6763_close;
	hdev->flush = btmt6763_flush;
	hdev->send = btmt6763_send;
	hdev->set_bdaddr = btmtk_set_bdaddr;

	/*
	 * HCI reapplies the factory address after each domain power loss.
	 * Older installations can still supply an absent record over MGMT.
	 * Never advertise the shared ROM address or accept malformed data.
	 */
	ret = btmt6763_read_addr(dev, &hdev->public_addr);
	if (ret && ret != -ENOENT) {
		hci_free_dev(hdev);
		return dev_err_probe(dev, ret, "invalid Bluetooth factory record\n");
	}
	hci_set_quirk(hdev, HCI_QUIRK_INVALID_BDADDR);
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	SET_HCIDEV_DEV(hdev, dev);
	hci_set_drvdata(hdev, bt);
	platform_set_drvdata(pdev, hdev);

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		hci_free_dev(hdev);
		return ret;
	}

	return 0;
}

static void btmt6763_remove(struct platform_device *pdev)
{
	struct hci_dev *hdev = platform_get_drvdata(pdev);

	hci_unregister_dev(hdev);
	hci_free_dev(hdev);
}

static void btmt6763_shutdown(struct platform_device *pdev)
{
	btmt6763_close(platform_get_drvdata(pdev));
}

/*
 * The HCI core suspends links in its PM notifier. MT6763 subsequently
 * loses the entire CONN domain, including the controller's address and
 * link state. Quiesce BTIF before that happens. On return let the core
 * reopen the controller and run non-persistent setup from scratch.
 */
static int btmt6763_suspend(struct device *dev)
{
	struct hci_dev *hdev = dev_get_drvdata(dev);

	return btmt6763_close(hdev);
}

static int btmt6763_resume(struct device *dev)
{
	struct hci_dev *hdev = dev_get_drvdata(dev);

	return hci_restart_dev(hdev);
}

static DEFINE_SIMPLE_DEV_PM_OPS(btmt6763_pm_ops, btmt6763_suspend, btmt6763_resume);

static struct platform_driver btmt6763_driver = {
	.probe = btmt6763_probe,
	.remove = btmt6763_remove,
	.shutdown = btmt6763_shutdown,
	.driver = {
		.name = "btmt6763",
		.pm = pm_sleep_ptr(&btmt6763_pm_ops),
	},
};
module_platform_driver(btmt6763_driver);

MODULE_FIRMWARE(MT6763_BT_ADDR);
MODULE_ALIAS("platform:btmt6763");
MODULE_DESCRIPTION("Bluetooth HCI transport for MediaTek MT6763");
MODULE_LICENSE("GPL");

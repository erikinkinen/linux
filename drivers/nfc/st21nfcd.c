// SPDX-License-Identifier: GPL-2.0-only
/* ST21NFCD uses NCI directly on I2C, without the ST21NFCB/C NDLC layer. */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nfc.h>
#include <linux/of.h>
#include <net/nfc/nci_core.h>

#define ST21NFCD_IDLE			0x7e
#define ST21NFCD_RESET_ROUTER		0x01
#define ST21NFCD_MANUFACTURER		0x02
#define ST21NFCD_MIFARE_CLASSIC		0x90
#define ST21NFCD_BOOT_TIMEOUT_MS	500
#define ST21NFCD_MODE_SET		0x02

#define ST21NFCD_PROTOCOLS (NFC_PROTO_JEWEL_MASK | NFC_PROTO_MIFARE_MASK | \
			    NFC_PROTO_FELICA_MASK | NFC_PROTO_ISO14443_MASK | \
			    NFC_PROTO_ISO14443_B_MASK | NFC_PROTO_ISO15693_MASK)

enum st21nfcd_state {
	ST21NFCD_OFF,
	ST21NFCD_BOOTING,
	ST21NFCD_READY,
};

struct st21nfcd {
	struct i2c_client *client;
	struct gpio_desc *reset;
	struct nci_dev *ndev;
	struct completion boot;
	struct completion credits;
	bool mode_accepted;
	struct mutex lock; /* Serializes power, RX and TX. */
	enum st21nfcd_state state;
	int error;
};

static int st21nfcd_read(struct i2c_client *client, u8 *buf, unsigned int len)
{
	int ret = i2c_master_recv(client, buf, len);

	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EREMOTEIO;
}

static struct sk_buff *st21nfcd_recv(struct i2c_client *client)
{
	u8 hdr[NCI_CTRL_HDR_SIZE];
	struct sk_buff *skb;
	unsigned int idle;
	int ret;

	ret = st21nfcd_read(client, hdr, sizeof(hdr));
	/* A controller leaving standby may NACK its first address phase.
	 * Only retry a missing ACK before any frame data was read.
	 */
	if (ret == -ENXIO) {
		usleep_range(1000, 4000);
		ret = st21nfcd_read(client, hdr, sizeof(hdr));
	}
	if (ret) {
		dev_err_ratelimited(&client->dev, "NCI header read failed (%d)\n", ret);
		return ERR_PTR(ret);
	}

	/* Some controllers precede the header with an idle byte. Never
	 * resynchronise by scanning arbitrary data or reading through fill.
	 */
	for (idle = 0; idle < sizeof(hdr) && hdr[idle] == ST21NFCD_IDLE; idle++)
		;
	if (idle == sizeof(hdr)) {
		dev_err_ratelimited(&client->dev, "idle fill on asserted interrupt\n");
		return ERR_PTR(-EPROTO);
	}
	if (idle) {
		memmove(hdr, hdr + idle, sizeof(hdr) - idle);
		ret = st21nfcd_read(client, hdr + sizeof(hdr) - idle, idle);
		if (ret) {
			dev_err_ratelimited(&client->dev, "NCI header continuation failed (%d)\n",
					    ret);
			return ERR_PTR(ret);
		}
	}

	/* A frame-interface data packet and a response both carry status. */
	if (nci_mt(hdr) != NCI_MT_NTF_PKT &&
	    (!nci_plen(hdr) || (nci_mt(hdr) != NCI_MT_RSP_PKT &&
			       nci_mt(hdr) != NCI_MT_DATA_PKT)))
		return ERR_PTR(-EPROTO);

	skb = alloc_skb(sizeof(hdr) + nci_plen(hdr), GFP_KERNEL);
	if (!skb)
		return ERR_PTR(-ENOMEM);

	skb_put_data(skb, hdr, sizeof(hdr));
	if (nci_plen(hdr)) {
		ret = st21nfcd_read(client, skb_put(skb, nci_plen(hdr)), nci_plen(hdr));
		if (ret) {
			dev_err_ratelimited(&client->dev, "NCI payload read failed (%d)\n", ret);
			kfree_skb(skb);
			return ERR_PTR(ret);
		}
	}

	return skb;
}

/* The hardware reset notification precedes any command from the host.
 * Check the ST router signature, including the first vendor byte (silicon
 * revision), before letting the NCI core send CORE_RESET or CORE_INIT.
 */
static int st21nfcd_identify(struct st21nfcd *st, const struct sk_buff *skb)
{
	const struct nci_core_reset_ntf *ntf;
	const u8 *hdr = skb->data;
	u8 revision;

	if (nci_mt(hdr) != NCI_MT_NTF_PKT || nci_pbf(hdr) != NCI_PBF_LAST ||
	    nci_opcode(hdr) != NCI_OP_CORE_RESET_NTF || hdr[1] ||
	    nci_plen(hdr) < sizeof(*ntf))
		return -EPROTO;

	ntf = (const void *)(hdr + NCI_CTRL_HDR_SIZE);
	if (ntf->reset_trigger != ST21NFCD_RESET_ROUTER ||
	    (ntf->nci_ver & 0xf0) != NCI_VER_2_MASK ||
	    ntf->manufact_id != ST21NFCD_MANUFACTURER ||
	    ntf->manufacturer_specific_len !=
		    nci_plen(hdr) - offsetof(struct nci_core_reset_ntf, manufact_specific_info))
		return -ENODEV;

	revision = le32_to_cpu(ntf->manufact_specific_info) & 0xff;
	if (revision != 0x03 && revision != 0x04)
		return -ENODEV;

	dev_dbg(&st->client->dev, "ST21NFCD revision %u, NCI 0x%02x\n",
		revision, ntf->nci_ver);
	return 0;
}

static void st21nfcd_stop_locked(struct st21nfcd *st)
{
	lockdep_assert_held(&st->lock);
	if (st->state == ST21NFCD_OFF)
		return;

	disable_irq_nosync(st->client->irq);
	if (gpiod_set_value_cansleep(st->reset, 1))
		dev_err(&st->client->dev, "failed to assert reset\n");
	st->state = ST21NFCD_OFF;
}

static irqreturn_t st21nfcd_irq(int irq, void *data)
{
	struct st21nfcd *st = data;
	struct sk_buff *skb;
	bool booting;

	guard(mutex)(&st->lock);
	if (st->state == ST21NFCD_OFF)
		return IRQ_HANDLED;

	booting = st->state == ST21NFCD_BOOTING;
	skb = st21nfcd_recv(st->client);
	if (IS_ERR(skb)) {
		st->error = PTR_ERR(skb);
	} else if (booting) {
		st->error = st21nfcd_identify(st, skb);
		kfree_skb(skb);
		if (!st->error)
			st->state = ST21NFCD_READY;
		else
			dev_err(&st->client->dev, "unrecognized NCI boot notification\n");
	} else if (nci_mt(skb->data) == NCI_MT_NTF_PKT &&
		   nci_opcode_gid(nci_opcode(skb->data)) == NCI_GID_PROPRIETARY) {
		/* ST sends vendor RF notifications in addition to the NCI events. */
		kfree_skb(skb);
	} else if (st->ndev) {
		bool restarting = nci_mt(skb->data) == NCI_MT_RSP_PKT &&
			nci_opcode(skb->data) == nci_opcode_pack(NCI_GID_PROPRIETARY,
								 ST21NFCD_MODE_SET);

		nci_recv_frame(st->ndev, skb);
		/* The level IRQ can assert with only idle bytes during reset. */
		if (restarting)
			msleep(80);
	} else {
		kfree_skb(skb);
	}

	/* A malformed/short transfer can leave the level interrupt asserted. */
	if (st->error)
		st21nfcd_stop_locked(st);
	if (booting)
		complete(&st->boot);

	return IRQ_HANDLED;
}

static void st21nfcd_stop(struct st21nfcd *st)
{
	scoped_guard(mutex, &st->lock)
		st21nfcd_stop_locked(st);
	synchronize_irq(st->client->irq);
}

static int st21nfcd_reset(struct st21nfcd *st)
{
	int i, ret;

	/* A pair of active-low reset pulses, 20 ms per half-cycle. */
	for (i = 0; i < 4; i++) {
		ret = gpiod_set_value_cansleep(st->reset, !(i & 1));
		if (ret) {
			gpiod_set_value_cansleep(st->reset, 1);
			return ret;
		}
		if (i < 3)
			msleep(20);
	}

	return 0;
}

static int st21nfcd_start(struct st21nfcd *st)
{
	unsigned long timeout;
	int ret;

	scoped_guard(mutex, &st->lock) {
		reinit_completion(&st->boot);
		st->error = 0;
		ret = st21nfcd_reset(st);
		if (ret)
			return ret;
		/* Do not service a latched IRQ from the first pulse while the
		 * controller is still rebooting after the second one.
		 */
		usleep_range(80000, 85000);
		st->state = ST21NFCD_BOOTING;
		enable_irq(st->client->irq);
	}

	timeout = msecs_to_jiffies(ST21NFCD_BOOT_TIMEOUT_MS);
	timeout = wait_for_completion_timeout(&st->boot, timeout);
	scoped_guard(mutex, &st->lock)
		ret = timeout ? st->error : -ETIMEDOUT;
	if (ret)
		st21nfcd_stop(st);
	return ret;
}

static int st21nfcd_open(struct nci_dev *ndev)
{
	struct st21nfcd *st = nci_get_drvdata(ndev);

	reinit_completion(&st->credits);
	return st21nfcd_start(st);
}

static int st21nfcd_close(struct nci_dev *ndev)
{
	st21nfcd_stop(nci_get_drvdata(ndev));
	return 0;
}

static int st21nfcd_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct st21nfcd *st = nci_get_drvdata(ndev);
	int ret;

	guard(mutex)(&st->lock);
	if (st->state != ST21NFCD_READY) {
		ret = -EHOSTDOWN;
	} else {
		ret = i2c_master_send(st->client, skb->data, skb->len);
		if (ret >= 0)
			ret = ret == skb->len ? 0 : -EREMOTEIO;
		if (ret)
			st21nfcd_stop_locked(st);
	}
	kfree_skb(skb);
	return ret;
}

static u32 st21nfcd_rf_protocol(struct nci_dev *ndev, u8 protocol)
{
	return protocol == ST21NFCD_MIFARE_CLASSIC ? NFC_PROTO_MIFARE_MASK : 0;
}

static int st21nfcd_credits(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct st21nfcd *st = nci_get_drvdata(ndev);

	complete(&st->credits);
	return 0;
}

static int st21nfcd_mode_rsp(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct st21nfcd *st = nci_get_drvdata(ndev);
	u8 status = skb->len ? skb->data[0] : NCI_STATUS_SYNTAX_ERROR;

	/* On success the subsequent CORE_RESET_NTF completes the request. */
	if (status != NCI_STATUS_OK)
		nci_req_complete(ndev, status);
	else
		st->mode_accepted = true;
	return 0;
}

static int st21nfcd_post_setup(struct nci_dev *ndev)
{
	struct st21nfcd *st = nci_get_drvdata(ndev);
	static const u8 enable[] = { 0x02, 0x01 };
	static const struct nci_core_init_v2_cmd init;
	int ret;

	/*
	 * The router starts with RF disabled. ST's HAL waits for the first
	 * credit notification before enabling NFC mode. The controller then
	 * resets itself and needs another NCI 2.0 init before RF mapping.
	 */
	if (!wait_for_completion_timeout(&st->credits, msecs_to_jiffies(500)))
		return -ETIMEDOUT;

	st->mode_accepted = false;
	ret = nci_prop_cmd(ndev, ST21NFCD_MODE_SET, sizeof(enable), enable);
	if (ret)
		return ret;
	if (!st->mode_accepted)
		return -EPROTO;

	return nci_core_cmd(ndev, NCI_OP_CORE_INIT_CMD, sizeof(init), (const u8 *)&init);
}

static const struct nci_driver_ops st21nfcd_core_ops[] = {
	{ .opcode = NCI_OP_CORE_CONN_CREDITS_NTF, .ntf = st21nfcd_credits },
};

static const struct nci_driver_ops st21nfcd_prop_ops[] = {
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY, ST21NFCD_MODE_SET),
		.rsp = st21nfcd_mode_rsp,
	},
};

static const struct nci_ops st21nfcd_ops = {
	.post_setup = st21nfcd_post_setup,
	.core_ops = st21nfcd_core_ops,
	.n_core_ops = ARRAY_SIZE(st21nfcd_core_ops),
	.prop_ops = st21nfcd_prop_ops,
	.n_prop_ops = ARRAY_SIZE(st21nfcd_prop_ops),
	.open = st21nfcd_open,
	.close = st21nfcd_close,
	.send = st21nfcd_send,
	.keep_config = true,
	.get_rfprotocol = st21nfcd_rf_protocol,
};

static int st21nfcd_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct st21nfcd *st;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	if (!client->irq)
		return -EINVAL;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;

	st->client = client;
	i2c_set_clientdata(client, st);
	mutex_init(&st->lock);
	init_completion(&st->boot);
	init_completion(&st->credits);
	st->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(st->reset))
		return dev_err_probe(dev, PTR_ERR(st->reset), "cannot assert reset\n");

	ret = devm_request_threaded_irq(dev, client->irq, NULL, st21nfcd_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN | IRQF_TRIGGER_HIGH,
					dev_name(dev), st);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request interrupt\n");

	ret = st21nfcd_start(st);
	if (ret)
		return dev_err_probe(dev, ret, "missing ST21NFCD boot notification\n");
	st21nfcd_stop(st);

	st->ndev = nci_allocate_device(&st21nfcd_ops, ST21NFCD_PROTOCOLS, 0, 0);
	if (!st->ndev)
		return -ENOMEM;

	nci_set_parent_dev(st->ndev, dev);
	nci_set_drvdata(st->ndev, st);
	ret = nci_register_device(st->ndev);
	if (ret)
		nci_free_device(st->ndev);

	return ret;
}

static void st21nfcd_remove(struct i2c_client *client)
{
	struct st21nfcd *st = i2c_get_clientdata(client);

	nci_unregister_device(st->ndev);
	nci_free_device(st->ndev);
}

static void st21nfcd_shutdown(struct i2c_client *client)
{
	st21nfcd_stop(i2c_get_clientdata(client));
}

static const struct of_device_id st21nfcd_of_match[] = {
	{ .compatible = "st,st21nfcd" },
	{ }
};
MODULE_DEVICE_TABLE(of, st21nfcd_of_match);

static struct i2c_driver st21nfcd_driver = {
	.driver = {
		.name = "st21nfcd",
		.of_match_table = st21nfcd_of_match,
	},
	.probe = st21nfcd_probe,
	.remove = st21nfcd_remove,
	.shutdown = st21nfcd_shutdown,
};
module_i2c_driver(st21nfcd_driver);

MODULE_DESCRIPTION("ST21NFCD NCI over I2C");
MODULE_LICENSE("GPL");

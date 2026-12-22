/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_WWAN_H
#define __MT6763_MD1_WWAN_H

/* The session thread is the sole CCIF and CLDMA producer. Port callbacks
 * enqueue bounded work and do not touch clocks, MMIO or descriptor memory.
 */
#define MD1_AT_MAX		2048
#define MD1_AT_WINDOW		16
#define MD1_DATA_WINDOW		64
#define MD1_NET_MTU		1500

struct md1_wwan {
	struct wwan_port *port;
	struct net_device *net;
	struct sk_buff_head commands;
	struct sk_buff_head data;
	struct md1_packets packets;
	bool opened;
	int interface;
	bool tx_started;
	unsigned long tx_deadline;
};

static int md1_port_start(struct wwan_port *port)
{
	struct md1_wwan *radio = wwan_port_get_drvdata(port);

	WRITE_ONCE(radio->opened, true);
	return 0;
}

static void md1_port_stop(struct wwan_port *port)
{
	struct md1_wwan *radio = wwan_port_get_drvdata(port);

	WRITE_ONCE(radio->opened, false);
	skb_queue_purge(&radio->commands);
	wwan_port_txon(port);
}

static int md1_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct md1_wwan *radio = wwan_port_get_drvdata(port);

	if (!skb->len || skb->len > MD1_AT_MAX)
		return -EMSGSIZE;
	spin_lock_bh(&radio->commands.lock);
	if (radio->commands.qlen >= MD1_AT_WINDOW) {
		spin_unlock_bh(&radio->commands.lock);
		return -EAGAIN;
	}
	__skb_queue_tail(&radio->commands, skb);
	if (radio->commands.qlen == MD1_AT_WINDOW)
		wwan_port_txoff(port);
	spin_unlock_bh(&radio->commands.lock);
	return 0;
}

static const struct wwan_port_ops md1_port_ops = {
	.start = md1_port_start,
	.stop = md1_port_stop,
	.tx = md1_port_tx,
};

static int md1_port_rx(struct md1_wwan *radio, const __le32 *frame, int bytes)
{
	struct sk_buff *skb;

	if (bytes <= CCCI_HEADER_SIZE || frame[0] || le32_to_cpu(frame[1]) != bytes)
		return -EPROTO;
	if (!READ_ONCE(radio->opened))
		return 0;
	skb = alloc_skb(bytes - CCCI_HEADER_SIZE, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_put_data(skb, frame + 4, bytes - CCCI_HEADER_SIZE);
	wwan_port_rx(radio->port, skb);
	return 0;
}

/* CCMNI passes raw IPv4 or IPv6 without an Ethernet header. */
static __be16 md1_ip_protocol(const u8 *data, size_t length)
{
	if (length >= 20 && data[0] >> 4 == 4 && (data[0] & 15) >= 5 &&
	    (data[0] & 15) * 4 <= length && get_unaligned_be16(data + 2) == length)
		return htons(ETH_P_IP);
	if (length >= 40 && data[0] >> 4 == 6 && get_unaligned_be16(data + 4) + 40 == length)
		return htons(ETH_P_IPV6);
	return 0;
}

static int md1_net_rx(void *context, u8 interface, const u8 *data, size_t length)
{
	struct md1_wwan *radio = context;
	struct net_device *net = radio->net;
	struct sk_buff *skb;
	__be16 protocol;

	if (!net)
		return 0;
	protocol = md1_ip_protocol(data, length);
	if (interface != radio->interface || !protocol || !netif_running(net) ||
	    length > READ_ONCE(net->mtu))
		goto drop;
	skb = netdev_alloc_skb_ip_align(net, length);
	if (!skb)
		goto drop;
	skb_put_data(skb, data, length);
	skb->protocol = protocol;
	skb_reset_mac_header(skb);
	dev_sw_netstats_rx_add(net, length);
	netif_rx(skb);
	return 0;

drop:
	dev_core_stats_rx_dropped_inc(net);
	return 0;
}

static netdev_tx_t md1_net_tx(struct sk_buff *skb, struct net_device *net)
{
	struct md1_wwan *radio = netdev_priv(net);

	if (skb_linearize(skb) || skb->len > net->mtu ||
	    !md1_ip_protocol(skb->data, skb->len)) {
		dev_core_stats_tx_dropped_inc(net);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	spin_lock_bh(&radio->data.lock);
	__skb_queue_tail(&radio->data, skb);
	if (radio->data.qlen >= MD1_DATA_WINDOW)
		netif_stop_queue(net);
	spin_unlock_bh(&radio->data.lock);
	return NETDEV_TX_OK;
}

static ssize_t ccmni_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct md1_wwan *radio = netdev_priv(to_net_dev(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(radio->interface));
}
static DEVICE_ATTR_RO(ccmni_id);

static struct attribute *md1_net_attrs[] = {
	&dev_attr_ccmni_id.attr,
	NULL,
};
ATTRIBUTE_GROUPS(md1_net);

static int md1_net_open(struct net_device *net)
{
	struct md1_wwan *radio = netdev_priv(net);

	if (radio->interface < 0)
		return -ENOLINK;
	netif_start_queue(net);
	return 0;
}

static int md1_net_stop(struct net_device *net)
{
	struct md1_wwan *radio = netdev_priv(net);

	netif_tx_disable(net);
	skb_queue_purge(&radio->data);
	return 0;
}

static const struct net_device_ops md1_net_ops = {
	.ndo_open = md1_net_open,
	.ndo_start_xmit = md1_net_tx,
	.ndo_stop = md1_net_stop,
	.ndo_get_stats64 = dev_get_tstats64,
};

static void md1_net_setup(struct net_device *net)
{
	net->type = ARPHRD_RAWIP;
	net->flags = IFF_POINTOPOINT | IFF_NOARP | IFF_MULTICAST;
	net->mtu = MD1_NET_MTU;
	net->min_mtu = 68;
	net->max_mtu = MD1_NET_MTU;
	net->tx_queue_len = MD1_DATA_WINDOW;
	net->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	net->sysfs_groups[0] = md1_net_groups[0];
	net->netdev_ops = &md1_net_ops;
}

static int md1_wwan_attach(struct mt6763_md1 *md)
{
	struct md1_wwan *radio = md->wwan;
	struct net_device *net = radio->net;
	int ret;

	radio->interface = -1;
	radio->packets.dev = md->dev;
	radio->packets.dma = md->live_rx;
	radio->packets.context = radio;
	radio->packets.receive = md1_net_rx;
	SET_NETDEV_DEV(net, md->dev);
	ret = register_netdev(net);
	if (ret)
		return ret;
	radio->port = wwan_create_port(md->dev, WWAN_PORT_AT, &md1_port_ops, NULL, radio);
	if (IS_ERR(radio->port)) {
		ret = PTR_ERR(radio->port);
		radio->port = NULL;
		unregister_netdev(net);
		return ret;
	}
	return 0;
}

static void md1_wwan_detach(struct md1_wwan *radio)
{
	if (!radio->port)
		return;
	wwan_remove_port(radio->port);
	radio->port = NULL;
	unregister_netdev(radio->net);
	skb_queue_purge(&radio->commands);
	skb_queue_purge(&radio->data);
}

static void md1_dma_unmask(struct md1_engine *engine)
{
	for (int i = 0; i < CLDMA_L3_BANKS; i++) {
		writel(~0U, engine->pd + CLDMA_L3_TX_UNMASK(i));
		writel(~0U, engine->pd + CLDMA_L3_RX_UNMASK(i));
	}
	md1_mask_rx(engine, false);
	writel(CLDMA_TX_EVENTS, engine->pd + CLDMA_TX_UNMASK);
}

static int md1_wwan_dma(struct mt6763_md1 *md)
{
	struct md1_wwan *radio = md->wwan;
	struct md1_engine *engine = &md->engine;
	struct md1_dma_stats *stats = &engine->stats;
	struct md1_packets *packets = &radio->packets;
	unsigned int before = packets->tx[0].count;
	struct sk_buff *skb;
	int ret;

	if (try_wait_for_completion(&engine->event)) {
		if (!radio->port)
			return -EIO;
		for (int i = 0; i < CLDMA_L3_BANKS; i++)
			if (stats->l3_tx[i] || stats->l3_rx[i])
				return -EIO;
		ret = md1_service(packets, stats, stats->tx, stats->rx);
		if (ret)
			return ret;
		if (packets->tx[0].count < before)
			radio->tx_deadline = jiffies + msecs_to_jiffies(5000);
		if (!(readl(engine->ao + CLDMA_RX_ACTIVE) & BIT(0))) {
			writel(BIT(0), engine->pd + CLDMA_RX_RESUME);
			readl(engine->pd + CLDMA_RX_RESUME);
		}
		md1_dma_unmask(engine);
	}
	if (packets->tx[0].count && time_after_eq(jiffies, radio->tx_deadline))
		return -ETIMEDOUT;
	if (radio->interface < 0 || packets->tx[0].count == CLDMA_TX_COUNT)
		return 0;
	skb = skb_dequeue(&radio->data);
	if (!skb)
		return 0;
	if (!packets->tx[0].count)
		radio->tx_deadline = jiffies + msecs_to_jiffies(5000);
	ret = md1_tx_submit(packets, 0, radio->interface, skb->data, skb->len);
	if (!ret) {
		dev_sw_netstats_tx_add(radio->net, 1, skb->len);
		if (!radio->tx_started) {
			writel(CLDMA_TX_QUEUES, engine->pd + CLDMA_TX_START);
			readl(engine->pd + CLDMA_TX_START);
			radio->tx_started = true;
		} else if (!(readl(engine->pd + CLDMA_TX_ACTIVE) & BIT(0))) {
			writel(BIT(0), engine->pd + CLDMA_TX_RESUME);
			readl(engine->pd + CLDMA_TX_RESUME);
		}
	}
	consume_skb(skb);
	if (netif_running(radio->net) && netif_queue_stopped(radio->net))
		netif_wake_queue(radio->net);
	return ret;
}

#endif

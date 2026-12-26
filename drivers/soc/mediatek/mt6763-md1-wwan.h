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

/* Each LHIF class owns its own software queue and CLDMA descriptor ring. */
#define MD1_TX_DATA	0
#define MD1_TX_IMS	3

struct md1_link {
	struct sk_buff_head data;
	int interface;
	unsigned long tx_deadline;
};

struct md1_wwan {
	struct wwan_port *port;
	struct net_device *net;
	struct net_device *ims;
	struct sk_buff_head commands;
	struct md1_packets packets;
	bool managed;
	bool paused;
	bool opened;
	bool tx_started;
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
	if (radio->paused || radio->commands.qlen >= MD1_AT_WINDOW) {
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
	struct md1_link *link;
	struct sk_buff *skb;
	__be16 protocol;

	if (!net)
		return 0;
	link = netdev_priv(net);
	if (interface != link->interface && radio->ims) {
		net = radio->ims;
		link = netdev_priv(net);
	}
	protocol = md1_ip_protocol(data, length);
	if (interface != link->interface || !protocol || !netif_running(net) ||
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
	struct md1_link *link = netdev_priv(net);

	if (skb_linearize(skb) || skb->len > net->mtu ||
	    !md1_ip_protocol(skb->data, skb->len)) {
		dev_core_stats_tx_dropped_inc(net);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	spin_lock_bh(&link->data.lock);
	__skb_queue_tail(&link->data, skb);
	if (link->data.qlen >= MD1_DATA_WINDOW)
		netif_stop_queue(net);
	spin_unlock_bh(&link->data.lock);
	return NETDEV_TX_OK;
}

static ssize_t ccmni_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct md1_link *link = netdev_priv(to_net_dev(dev));

	return sysfs_emit(buf, "%d\n", READ_ONCE(link->interface));
}
static DEVICE_ATTR_RO(ccmni_id);

static struct attribute *md1_net_attrs[] = {
	&dev_attr_ccmni_id.attr,
	NULL,
};
ATTRIBUTE_GROUPS(md1_net);

static int md1_net_open(struct net_device *net)
{
	struct md1_link *link = netdev_priv(net);

	if (link->interface < 0)
		return -ENOLINK;
	netif_start_queue(net);
	return 0;
}

static int md1_net_stop(struct net_device *net)
{
	struct md1_link *link = netdev_priv(net);

	netif_tx_disable(net);
	skb_queue_purge(&link->data);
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

static const struct device_type md1_wwan_type = {
	.name = "wwan",
};

static struct net_device *md1_link_register(struct md1_wwan *radio, bool ims)
{
	const char *name = ims ? "ccmni-ims%d" : "ccmni%d";
	struct net_device *net;
	struct md1_link *link;
	int ret;

	net = alloc_netdev(sizeof(*link), name, NET_NAME_ENUM, md1_net_setup);
	if (!net)
		return ERR_PTR(-ENOMEM);
	/* Only the firmware-created secondary link belongs below the WWAN device. */
	if (ims) {
		SET_NETDEV_DEV(net, wwan_port_get_wwan_device(radio->port));
		SET_NETDEV_DEVTYPE(net, &md1_wwan_type);
	} else {
		SET_NETDEV_DEV(net, radio->packets.dev);
	}
	link = netdev_priv(net);
	link->interface = -1;
	skb_queue_head_init(&link->data);
	ret = register_netdev(net);
	if (ret) {
		free_netdev(net);
		return ERR_PTR(ret);
	}
	return net;
}

static void md1_link_unregister(struct net_device *net)
{
	struct md1_link *link;

	if (!net)
		return;
	link = netdev_priv(net);
	unregister_netdev(net);
	skb_queue_purge(&link->data);
	free_netdev(net);
}

/*
 * Android's port_rpc.c maps LHIF 2 to CLDMA TX0 and LHIF 3 to TX3.
 * Create the dedicated IMS endpoint only when the modem asks for it.
 * Never rebind a running link or move an outstanding frame between PDNs.
 */
static int md1_link_map(struct md1_wwan *radio, u32 interface, u32 lhif)
{
	struct net_device *net, *other;
	struct md1_link *link, *peer;
	bool ims = lhif == 3;
	unsigned int q = ims ? MD1_TX_IMS : MD1_TX_DATA;
	unsigned int alt = ims ? MD1_TX_DATA : MD1_TX_IMS;
	int ret = -EBUSY;

	if (interface >= 21 || (lhif != 2 && !ims))
		return -EINVAL;
	if (ims && !radio->ims) {
		net = md1_link_register(radio, true);
		if (IS_ERR(net))
			return PTR_ERR(net);
		radio->ims = net;
	}
	net = ims ? radio->ims : radio->net;
	other = ims ? radio->net : radio->ims;
	link = netdev_priv(net);
	peer = other ? netdev_priv(other) : NULL;

	rtnl_lock();
	if (link->interface == (int)interface) {
		ret = 0;
		goto out;
	}
	if (netif_running(net) || radio->packets.tx[q].count)
		goto out;
	if (peer && peer->interface == (int)interface) {
		if (netif_running(other) || radio->packets.tx[alt].count)
			goto out;
		WRITE_ONCE(peer->interface, -1);
	}
	WRITE_ONCE(link->interface, interface);
	ret = 0;
out:
	rtnl_unlock();
	return ret;
}

static int md1_wwan_attach(struct mt6763_md1 *md)
{
	struct md1_wwan *radio = md->wwan;
	struct net_device *net;
	int ret;

	radio->packets.dev = md->dev;
	radio->packets.telemetry = &md->telemetry;
	radio->packets.dma = md->live_rx;
	radio->packets.context = radio;
	radio->packets.receive = md1_net_rx;
	net = md1_link_register(radio, false);
	if (IS_ERR(net))
		return PTR_ERR(net);
	radio->net = net;
	radio->port = wwan_create_port(md->dev, WWAN_PORT_AT, &md1_port_ops, NULL, radio);
	if (IS_ERR(radio->port)) {
		ret = PTR_ERR(radio->port);
		radio->port = NULL;
		md1_link_unregister(net);
		radio->net = NULL;
		return ret;
	}
	return 0;
}

static void md1_wwan_detach(struct md1_wwan *radio)
{
	if (!radio->port)
		return;
	/* The last port can release the WWAN parent. */
	md1_link_unregister(radio->ims);
	radio->ims = NULL;
	wwan_remove_port(radio->port);
	radio->port = NULL;
	md1_link_unregister(radio->net);
	radio->net = NULL;
	skb_queue_purge(&radio->commands);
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

static int md1_link_tx(struct mt6763_md1 *md, struct net_device *net, unsigned int q,
		       unsigned int before)
{
	struct md1_link *link = netdev_priv(net);
	struct md1_wwan *radio = md->wwan;
	struct md1_packets *packets = &radio->packets;
	struct md1_engine *engine = &md->engine;
	struct sk_buff *skb;
	int ret;

	if (packets->tx[q].count < before)
		link->tx_deadline = jiffies + msecs_to_jiffies(5000);
	if (packets->tx[q].count && time_after_eq(jiffies, link->tx_deadline))
		return -ETIMEDOUT;
	if (link->interface < 0 || packets->tx[q].count == CLDMA_TX_COUNT)
		return 0;
	skb = skb_dequeue(&link->data);
	if (!skb)
		return 0;
	if (!packets->tx[q].count)
		link->tx_deadline = jiffies + msecs_to_jiffies(5000);
	ret = md1_tx_submit(packets, q, link->interface, skb->data, skb->len);
	if (!ret) {
		dev_sw_netstats_tx_add(net, 1, skb->len);
		if (!radio->tx_started) {
			writel(CLDMA_TX_QUEUES, engine->pd + CLDMA_TX_START);
			readl(engine->pd + CLDMA_TX_START);
			radio->tx_started = true;
		} else if (!(readl(engine->pd + CLDMA_TX_ACTIVE) & BIT(q))) {
			writel(BIT(q), engine->pd + CLDMA_TX_RESUME);
			readl(engine->pd + CLDMA_TX_RESUME);
		}
	}
	consume_skb(skb);
	if (netif_running(net) && netif_queue_stopped(net))
		netif_wake_queue(net);
	return ret;
}

/*
 * The controller can fetch an empty GPD before the producer sets HWO,
 * yet still report the queue active when the producer checks UL_STATUS.
 * Recheck after draining DONE/EMPTY with the IRQ sources masked. Resume
 * only at a stopped cursor pointing into the current set of submissions.
 */
static int md1_resume_stopped_tx(struct mt6763_md1 *md)
{
	struct md1_packets *p = &md->wwan->packets;
	void __iomem *pd = md->engine.pd;

	if (!md->wwan->tx_started)
		return 0;
	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
		struct md1_tx_queue *tx = &p->tx[q];
		struct cldma_gpd *gpd;
		unsigned int index;
		u64 offset;

		if (!tx->count || !(md->engine.tx_event & (BIT(q) | BIT(q + 4))) ||
		    (readl(pd + CLDMA_TX_ACTIVE) & BIT(q)))
			continue;
		offset = md1_dma_pointer(pd, CLDMA_TX_CURRENT(q), CLDMA_TX_CURRENT_HIGH, q) -
			 md1_tx_base(p->dma->dma, q);
		if (offset >= CLDMA_TX_COUNT * sizeof(*gpd) || !IS_ALIGNED(offset, sizeof(*gpd)))
			return -ESTALE;
		index = offset / sizeof(*gpd);
		/* A completion can reach memory while we sample the cursor. */
		if ((index + CLDMA_TX_COUNT - tx->head) % CLDMA_TX_COUNT >= tx->count)
			continue;
		gpd = md1_tx_gpd(p->dma, q, index);
		if (!(READ_ONCE(gpd->flags) & CLDMA_HWO))
			continue;
		if (!tx->buffers[index].data || md1_l3_pending(pd) ||
		    (readl(pd + CLDMA_TX_STATUS) & CLDMA_TX_ERROR) ||
		    (readl(pd + CLDMA_RX_STATUS) & CLDMA_RX_ERROR))
			return -EIO;
		writel(BIT(q), pd + CLDMA_TX_RESUME);
		readl(pd + CLDMA_TX_RESUME);
		md->standby.tx_kicks++;
	}
	return 0;
}

static int md1_wwan_dma(struct mt6763_md1 *md)
{
	struct md1_wwan *radio = md->wwan;
	struct md1_engine *engine = &md->engine;
	struct md1_dma_stats *stats = &engine->stats;
	struct md1_packets *packets = &radio->packets;
	unsigned int data = packets->tx[MD1_TX_DATA].count;
	unsigned int ims = packets->tx[MD1_TX_IMS].count;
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
		ret = md1_resume_stopped_tx(md);
		if (ret)
			return ret;
		if (!(readl(engine->ao + CLDMA_RX_ACTIVE) & BIT(0))) {
			writel(BIT(0), engine->pd + CLDMA_RX_RESUME);
			readl(engine->pd + CLDMA_RX_RESUME);
		}
		md1_dma_unmask(engine);
	}
	if (radio->ims) {
		ret = md1_link_tx(md, radio->ims, MD1_TX_IMS, ims);
		if (ret)
			return ret;
	}
	return md1_link_tx(md, radio->net, MD1_TX_DATA, data);
}

#endif

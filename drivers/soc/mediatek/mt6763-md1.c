// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 modem controller. Each boot requires a fresh request. */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/firmware.h>
#include <linux/if_arp.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/mailbox/mtk-ccif.h>
#include <linux/mailbox_client.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/net.h>
#include <linux/netdevice.h>
#include <linux/of_platform.h>
#include <linux/panic.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/rfkill.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mt6763-dvfsrc.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/wwan.h>
#include <net/sock.h>
#include <sound/mt6763-speech.h>
#include <uapi/linux/mt6293.h>

#include "mt6763-ccci.h"
#include "mt6763-ccci-cldma.h"
#include "mt6763-ccci-ring.h"
#include "mt6763-ccci-hs.h"
#include "mt6763-md1-ims.h"
#include "mt6763-md1-speech.h"
#include "mt6763-md1-telemetry.h"
#include "mt6763-md1-dma.h"
#include "mt6763-md1-pll.h"
#include "mt6763-md1-power.h"
#include "mt6763-md1-queue.h"

#define MD1_CCIF_GATES		(BIT(23) | BIT(26))
#define MD1_CCIF1_GATES		GENMASK(13, 12)
#define MD1_CLDMA_GATE		BIT(3)
#define MD1_CCIF_BUSY		0x04
#define MD1_CCIF_TX		0x0c
#define MD1_CCIF_RX		0x10
#define MD1_CCIF_ACK		0x14
#define MD1_EX_INIT		16
#define MD1_EX_INIT_DONE	17
#define MD1_EX_CLEAR_DONE	18
#define MD1_EX_RESET		19
#define MD1_PEER_WAKE		20
#define MD1_EX_ACK		16
#define MD1_EX_CLEAR_ACK	17
#define MD1_CLOCK_MODE		GENMASK(9, 8)
#define MD1_DRAM_MIN_KHZ	1500000

static bool retain_session;
module_param(retain_session, bool, 0400);
MODULE_PARM_DESC(retain_session, "Retain the managed MT6293 session across system suspend");

static bool ap_status_ind;
module_param(ap_status_ind, bool, 0600);
MODULE_PARM_DESC(ap_status_ind, "Notify MT6293 IPCORE of retained suspend and resume");

static bool peer_notifications;
module_param(peer_notifications, bool, 0400);
MODULE_PARM_DESC(peer_notifications, "Accept MT6293 peer notifications during managed WWAN");

struct md1_channel {
	struct mbox_client client;
	struct mbox_chan *chan;
	struct completion rx;
	atomic_t count;
};

enum md1_state {
	MD1_STATE_OFF,
	MD1_STATE_PREPARING,
	MD1_STATE_STARTING,
	MD1_STATE_HANDSHAKING,
	MD1_STATE_READY,
	MD1_STATE_EXCEPTION,
	MD1_STATE_STOPPING,
	MD1_STATE_FAILED,
};

struct md1_soc_data {
	const char *manufacturer;
	const char *product;
};

enum md1_park_state {
	MD1_RUNNING,
	MD1_REQUESTED,
	MD1_PARKED,
	MD1_REFUSED,
	MD1_RESUMING,
	MD1_PARKING,
};

struct md1_standby {
	atomic_t state;
	wait_queue_head_t wait;
	unsigned int armed;
	u32 entries, resumes, refused, restored, faults;
	u32 early_rx, tx_kicks, tx_cfg_restored;
	u32 ap_sleep, ap_awake;
	bool rx_resumed;
	bool tx_8g;
	unsigned int stage;
	int park_error;
	int error;
	atomic_t ccif, cldma, wdt, event;
};

struct mt6763_md1 {
	struct md1_standby standby;
	const struct md1_soc_data *soc;
	struct md1_control *ctl;
	struct md1_session *session;
	struct md1_wwan *wwan;
	struct md1_ims ims;
	struct md1_speech speech;
	struct rfkill *rfkill;
	struct notifier_block pm;
	bool suspending;
	bool blocked;
	bool restartable;
	bool restart;
	u32 fs_replies;
	u32 drains;
	u32 polls;
	u32 responses;
	u32 unclaimed;
	u32 ipc_seq_drops;
	u32 ipc_initial_seq_drops;
	u32 received;
	u32 ready_ms;
	enum md1_state state;
	u32 history;
	u32 cancel_stage;
	struct device *dev;
	struct device *handoff;
	struct device *dvfs;
	struct dev_pm_qos_request vote;
	struct device *pd;
	struct regulator *vmodem;
	struct regmap *spm;
	struct regmap *pmic;
	struct md1_rail rail[MD1_PHASES];
	u32 samples;
	struct md1_hw hw;
	struct md1_engine engine;
	struct md1_telemetry telemetry;
	int wdt_irq;
	struct completion wdt_event;
	atomic_t wdt_count;
	bool wdt_injected;
	struct md1_cldma *quarantine;
	struct md1_cldma *live_rx;
	bool rx_programmed;
	bool rx_enabled;
	void __iomem *peer;
	void __iomem *sram;
	struct clk_bulk_data clks[3];
	struct reset_control_bulk_data resets[3];
	struct md1_channel channels[24];
	struct wakeup_source *peer_ws;
	atomic64_t peer_received;
	atomic64_t peer_mixed;
	atomic64_t peer_accepted;
	atomic64_t peer_holds;
	u32 peer_seen;
	bool peer_conflict;
	struct mt6763_ccci_layout layout;
	struct mt6763_ccci_locks locks;
	struct mt6763_ccci_policy policy;
	struct dentry *debugfs;
	struct mutex lock; /* Serialize pre-boot and diagnostic requests. */
	u32 ex_events;
	u32 ex_acks;
	bool ex_assisted;
	u32 hs_stage;
	u32 confirmed;
	u32 bus_stage;
	u32 events;
	u32 rx_queue, rx_channel, rx_length;
	u32 rpc_op, rpc_args, rpc_length, rpc_slot;
	u32 shutdown_selector;
	u32 wake_selector;
	struct md1_rail baseline;
	u32 rpc_replies, rpc_seq;
	u32 lhif_requests, lhif_interface, lhif_queue;
	u32 disk_blocks;
	bool disk_replied;
	u32 fs_op;
	u32 fs_data, fs_channel, fs_slot, fs_args, fs_first, fs_second;
	bool board_rpc;
	u8 features[CCCI_FEATURE_COUNT];
	bool released;
	bool turn_verified;
	unsigned int requests;
	unsigned int frames;
	unsigned int descriptors;
	unsigned int replies;
	unsigned int runtime_bytes;
	int result;
	bool fault;
};

#include "mt6763-md1-audio.h"

/* Record the ordered transitions of the current serialized request. */
static void md1_transition(struct mt6763_md1 *md, enum md1_state state)
{
	lockdep_assert_held(&md->lock);
	md->history = (md->history << 4) | state;
	md->state = state;
	scoped_guard(spinlock, &md->telemetry.lock)
		md->telemetry.live.state = state;
}

static bool md1_pm_busy(struct mt6763_md1 *md)
{
	return READ_ONCE(md->suspending) || atomic_read(&md->standby.state) != MD1_RUNNING;
}

static bool md1_matches(struct regmap *map, u32 offset, u32 mask, u32 expected)
{
	u32 value;

	return !regmap_read(map, offset, &value) && (value & mask) == expected;
}

static bool md1_powered_off(struct mt6763_md1 *md)
{
	return md1_matches(md->spm, 0x180, BIT(0), 0) &&
	       md1_matches(md->spm, 0x184, BIT(0), 0);
}

/* LK can leave the reset bit set until the first power-down. */
static bool md1_isolated(struct mt6763_md1 *md)
{
	struct regmap *infra = md->hw.infra;

	return md1_powered_off(md) &&
	       md1_matches(md->spm, 0x320, GENMASK(31, 1), 0x112) &&
	       md1_matches(md->spm, 0x394, BIT(0), 0) &&
	       md1_matches(md->spm, 0x398, BIT(0), BIT(0)) &&
	       md1_matches(infra, 0x220, 0x98, 0x98) &&
	       md1_matches(infra, 0x228, 0x98, 0x98) &&
	       md1_matches(infra, 0x250, MD1_OUTBOUND, MD1_OUTBOUND) &&
	       md1_matches(infra, MD1_BUS_ACK, MD1_OUTBOUND, MD1_OUTBOUND) &&
	       md1_matches(md->hw.top, 0, MD1_CLOCK_MODE, MD1_CLOCK_MODE);
}

static bool md1_domain_ready(struct mt6763_md1 *md, u32 inbound)
{
	return md1_matches(md->spm, 0x180, BIT(0), BIT(0)) &&
	       md1_matches(md->spm, 0x184, BIT(0), BIT(0)) &&
	       md1_matches(md->spm, 0x320, 0x11f, 0x0d) &&
	       md1_matches(md->spm, 0x394, BIT(0), BIT(0)) &&
	       md1_matches(md->spm, 0x398, BIT(0), 0) &&
	       md1_matches(md->hw.top, 0, MD1_CLOCK_MODE, 0) &&
	       md1_matches(md->hw.infra, 0x220, 0x98, inbound) &&
	       md1_matches(md->hw.infra, 0x250, MD1_OUTBOUND, 0);
}

static bool md1_idle(struct mt6763_md1 *md)
{
	return pm_runtime_suspended(md->pd) && md1_isolated(md) &&
	       md1_matches(md->hw.infra, MD1_SRC_CLK_ENA, MD1_SRC_MASK, 0) &&
	       md1_matches(md->hw.infra, MD1_AP_DUMMY, BIT(0), 0);
}

static bool md1_gated(struct mt6763_md1 *md)
{
	u32 mask = MD1_CCIF_GATES | MD1_CCIF1_GATES;

	return md1_matches(md->hw.infra, 0x94, mask, mask) &&
	       md1_matches(md->hw.infra, 0xac, MD1_CLDMA_GATE, MD1_CLDMA_GATE);
}

static bool md1_dma_idle(struct mt6763_md1 *md)
{
	return md1_matches(md->hw.infra, 0x94, MD1_CCIF1_GATES, 0) &&
	       md1_matches(md->hw.infra, 0xac, MD1_CLDMA_GATE, 0) &&
	       !readl(md->engine.ao + CLDMA_RX_ACTIVE) &&
	       !readl(md->engine.pd + CLDMA_TX_ACTIVE);
}

static void md1_standby_event(struct mt6763_md1 *md, atomic_t *counter)
{
	int state = atomic_read(&md->standby.state);

	if (state == MD1_REQUESTED || state == MD1_PARKING || state == MD1_PARKED) {
		atomic_set(&md->standby.event, 1);
		atomic_inc(counter);
		pm_wakeup_ws_event(md->peer_ws, MSEC_PER_SEC, true);
	}
}

static void md1_rx(struct mbox_client *client, void *data)
{
	struct md1_channel *ch = container_of(client, struct md1_channel, client);
	struct mt6763_md1 *md = dev_get_drvdata(client->dev);

	md1_standby_event(md, &md->standby.ccif);
	atomic_inc(&ch->count);
	complete(&ch->rx);
}

static void md1_peer_rx(struct mbox_client *client, void *data)
{
	struct md1_channel *ch = container_of(client, struct md1_channel, client);
	struct mt6763_md1 *md = container_of(ch, struct mt6763_md1, channels[MD1_PEER_WAKE]);

	md1_standby_event(md, &md->standby.ccif);
	atomic64_inc(&md->peer_received);
	/* A sibling fault can still be waiting for its own callback. */
	if (!data || *(u32 *)data != BIT(MD1_PEER_WAKE)) {
		WRITE_ONCE(md->peer_conflict, true);
		if (data)
			atomic64_inc(&md->peer_mixed);
	}
	/* Publish the bank check before the session worker sees the count. */
	atomic_inc_return_release(&ch->count);
	complete(&ch->rx);
}

static void md1_close(struct mt6763_md1 *md)
{
	for (int i = ARRAY_SIZE(md->channels) - 1; i >= 0; i--) {
		struct md1_channel *ch = &md->channels[i];

		if (ch->chan) {
			mbox_free_channel(ch->chan);
			ch->chan = NULL;
		}
	}
	if (md->peer_ws)
		__pm_relax(md->peer_ws);
}

static int md1_open(struct mt6763_md1 *md)
{
	md->peer_seen = 0;
	md->peer_conflict = false;
	for (unsigned int i = 0; i < ARRAY_SIZE(md->channels); i++) {
		struct md1_channel *ch = &md->channels[i];
		struct mbox_chan *chan;

		ch->client.dev = md->dev;
		ch->client.rx_callback = i == MD1_PEER_WAKE ? md1_peer_rx : md1_rx;
		init_completion(&ch->rx);
		atomic_set(&ch->count, 0);
		chan = mbox_request_channel(&ch->client, i);
		if (IS_ERR(chan))
			return PTR_ERR(chan);
		ch->chan = chan;
	}
	return 0;
}

static bool md1_ccif_idle(struct mt6763_md1 *md)
{
	if (!md1_matches(md->hw.infra, 0x94, MD1_CCIF_GATES, 0))
		return false;
	for (unsigned int i = 0; i < ARRAY_SIZE(md->channels); i++)
		if (mbox_client_peek_data(md->channels[i].chan))
			return false;

	return !readl(md->peer + MD1_CCIF_BUSY) && !readl(md->peer + MD1_CCIF_RX);
}

/* Emulate the peer only while both power status bits are clear. */
static int md1_doorbell(struct mt6763_md1 *md, unsigned int id, bool receive)
{
	struct md1_channel *ch = &md->channels[id];
	u32 value;
	int ret;

	if (!md1_idle(md) || !md1_ccif_idle(md))
		return -EBUSY;

	if (receive) {
		int before = atomic_read(&ch->count);

		reinit_completion(&ch->rx);
		writel(BIT(id), md->peer + MD1_CCIF_BUSY);
		writel(id, md->peer + MD1_CCIF_TX);
		if (!wait_for_completion_timeout(&ch->rx, msecs_to_jiffies(80)))
			return -ETIMEDOUT;
		if (atomic_read(&ch->count) != before + 1)
			return -EIO;
		return readl_poll_timeout(md->peer + MD1_CCIF_BUSY, value, !value, 5, 10000);
	}

	ret = mbox_send_message_sync(ch->chan, NULL);
	if (ret)
		return ret;
	ret = readl_poll_timeout(md->peer + MD1_CCIF_RX, value, value == BIT(id), 5, 10000);
	if (!ret && mbox_send_message_sync(ch->chan, NULL) != -EBUSY)
		ret = -EIO;
	writel(BIT(id), md->peer + MD1_CCIF_ACK);
	return ret;
}

static int md1_loop_frame(struct mt6763_md1 *md, struct ccci_fifo *fifo,
			  unsigned int id, bool receive)
{
	u8 pattern[127], reply[sizeof(pattern)];
	int ret;

	if (!fifo->size)
		return 0;

	/* Force wrap after the frame header. */
	writel(fifo->size - 8, fifo->ctrl);
	writel(fifo->size - 8, fifo->ctrl + 4);
	for (unsigned int i = 0; i < sizeof(pattern); i++)
		pattern[i] = i + id;
	ret = ccci_fifo_push(fifo, pattern, sizeof(pattern));
	if (ret)
		return ret;
	/* Publish the new index before notifying the peer. */
	wmb();
	ret = md1_doorbell(md, id, receive);
	if (ret)
		return ret;
	ret = ccci_fifo_pop(fifo, reply, sizeof(reply));
	if (ret != sizeof(reply) || memcmp(pattern, reply, sizeof(reply)))
		return -EBADMSG;
	md->frames++;
	return 0;
}

static int md1_loop_queues(struct mt6763_md1 *md, void __iomem *base, bool exception)
{
	struct ccci_ring rings[CCCI_RING_COUNT];
	size_t span = exception ? CCCI_FAULT_END - CCCI_FAULT_OFFSET :
				  CCCI_FAULT_OFFSET - CCCI_DATA_OFFSET;
	int ret;

	ret = ccci_rings_map(rings, exception, base, span);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(rings); i++) {
		ccci_ring_init(&rings[i]);
		ret = md1_loop_frame(md, &rings[i].rx, i, true);
		if (ret)
			return ret;
		ret = md1_loop_frame(md, &rings[i].tx, i, false);
		if (ret)
			return ret;
	}
	return 0;
}

/* Check the AP half of CCIF SRAM against synthetic v2 and v2.1 requests. */
static int md1_check_sram(struct mt6763_md1 *md)
{
	struct ccci_runtime *rt __free(kfree) = kmalloc(sizeof(*rt), GFP_KERNEL);
	struct ccci_query query = {
		.feature = {
			[CCCI_BOOT_INFO] = CCCI_REQUIRED,
			[CCCI_EXCEPTION_MEMORY] = CCCI_REQUIRED,
			[CCCI_CCIF_MEMORY] = CCCI_REQUIRED,
			[CCCI_CCISM_MEMORY] = CCCI_OPTIONAL,
			[CCCI_CCISM_EXP_MEMORY] = CCCI_COMPATIBLE,
			[CCCI_AUDIO_MEMORY] = CCCI_OPTIONAL,
			[CCCI_CCMNI_MTU] = CCCI_REQUIRED,
		},
		.data = cpu_to_le32(U32_MAX),
		.check = cpu_to_le32(CCCI_BOOT_CHECK),
		.head = cpu_to_le32(CCCI_QUERY_MARK),
		.tail = cpu_to_le32(CCCI_QUERY_MARK),
	};
	struct ccci_query hs2 = { .data = cpu_to_le32(U32_MAX) };
	__le32 reply[CCCI_V2_SIZE / sizeof(u32)];
	const size_t start = CCCI_QUERY_SIZE / sizeof(u32);
	u32 saved[CCCI_SRAM_SIZE / sizeof(u32)];

	if (!rt)
		return -ENOMEM;

	static_assert(sizeof(query) == CCCI_QUERY_SIZE);
	static_assert(CCCI_QUERY_SIZE + CCCI_V2_SIZE <= CCCI_SRAM_SIZE);

	for (unsigned int i = 0; i < ARRAY_SIZE(saved); i++)
		saved[i] = readl(md->sram + i * sizeof(u32));

	for (unsigned int mode = 0; mode < 2; mode++) {
		enum ccci_handshake state = CCCI_WAIT_HS1;
		unsigned int words;
		int len, ret = 0;

		query.feature[CCCI_MULTI_MD_MPU] = mode ? CCCI_REQUIRED : CCCI_ABSENT;
		len = ccci_hs1(&state, &md->layout, &query, sizeof(query),
			       reply, sizeof(reply), rt);
		if (len < 0)
			return len;
		if (!md1_idle(md) || !md1_ccif_idle(md))
			return -EBUSY;

		words = len / sizeof(u32);
		for (unsigned int i = 0; i < words; i++)
			writel(le32_to_cpu(reply[i]), md->sram + (start + i) * sizeof(u32));

		for (unsigned int i = 0; i < ARRAY_SIZE(saved); i++) {
			u32 expected = saved[i];

			if (i >= start && i < start + words)
				expected = le32_to_cpu(reply[i - start]);
			if (readl(md->sram + i * sizeof(u32)) != expected)
				ret = -EIO;
		}

		if (!md1_idle(md) || !md1_dma_idle(md)) {
			md->fault = true;
			return -EUCLEAN;
		}
		for (unsigned int i = start; i < start + words; i++)
			writel(saved[i], md->sram + i * sizeof(u32));
		for (unsigned int i = 0; i < ARRAY_SIZE(saved); i++) {
			if (readl(md->sram + i * sizeof(u32)) != saved[i]) {
				md->fault = true;
				return -EUCLEAN;
			}
		}

		if (ret)
			return ret;
		ret = ccci_hs2(&state, &hs2, CCCI_HEADER_SIZE);
		if (ret)
			return ret;
		/* The runtime pool stays private until a live peer is safe. */
		md->runtime_bytes = rt->used;
		md->replies++;
	}
	return 0;
}

/* Save and verify the queue area. Keep the LK directory and CCB untouched. */
static int md1_shared_queues(struct mt6763_md1 *md, bool fault_only)
{
	size_t offset = fault_only ? CCCI_FAULT_OFFSET : CCCI_DATA_OFFSET;
	size_t span = CCCI_FAULT_END - offset;

	u8 *saved __free(kvfree) = kvmalloc(span, GFP_KERNEL);
	u8 *check __free(kvfree) = kvmalloc(span, GFP_KERNEL);
	void __iomem *base;
	int ret;

	if (!saved || !check)
		return -ENOMEM;
	if (md->layout.shared_size < CCCI_FAULT_END)
		return -EINVAL;
	base = ioremap_wc(md->layout.shared + offset, span);
	if (!base)
		return -ENOMEM;
	memcpy_fromio(saved, base, span);
	/* Check for peer writes between independent snapshots. */
	mb();
	memcpy_fromio(check, base, span);
	ret = -EBUSY;
	if (!memcmp(saved, check, span) && md1_idle(md) && md1_dma_idle(md)) {
		ret = fault_only ? 0 : md1_loop_queues(md, base, false);
		if (!ret)
			ret = md1_loop_queues(md, base + (CCCI_FAULT_OFFSET - offset), true);
		/* A failed doorbell may mean ownership changed during the loop. */
		mb();
		if (!md1_idle(md) || !md1_dma_idle(md)) {
			md->fault = true;
			ret = -EUCLEAN;
			goto unmap;
		}
		memcpy_toio(base, saved, span);
		/* Flush the WC stores before verifying the restored bytes. */
		mb();
		memcpy_fromio(check, base, span);
		if (memcmp(saved, check, span)) {
			md->fault = true;
			ret = -EUCLEAN;
		}
	}
unmap:
	iounmap(base);
	return ret;
}

static int md1_loopback(struct mt6763_md1 *md)
{
	int ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(md->channels); i++) {
		ret = md1_doorbell(md, i, true);
		if (!ret)
			ret = md1_doorbell(md, i, false);
		if (ret)
			return ret;
	}

	return md1_shared_queues(md, false);
}

static int md1_check_packet(void *context, u8 interface, const u8 *data, size_t length)
{
	unsigned int *sequence = context;

	if (interface != (*sequence & 0x1f) || length != sizeof(__le32) ||
	    get_unaligned_le32(data) != *sequence)
		return -EBADMSG;
	(*sequence)++;
	return 0;
}

static int md1_peer_reply(struct md1_packets *packets, unsigned int q, unsigned int index)
{
	struct md1_cldma *dma = packets->dma;
	struct device *dev = packets->dev;
	struct md1_rx_buffer *buf = &dma->buffers[packets->rx];
	struct cldma_gpd *rx = &dma->descriptors[packets->rx];
	struct md1_tx_buffer *src = &packets->tx[q].buffers[index];
	struct cldma_gpd *tx = md1_tx_gpd(dma, q, index);
	u8 *data = buf->data;

	if (!dma->peer || !(tx->flags & CLDMA_HWO) || !(rx->flags & CLDMA_HWO) ||
	    src->length > CLDMA_RX_SIZE - MD1_LHIF_SIZE)
		return -EIO;
	dma_sync_single_for_cpu(dev, src->dma, src->length, DMA_TO_DEVICE);
	dma_sync_single_for_cpu(dev, buf->dma, CLDMA_RX_SIZE, DMA_BIDIRECTIONAL);
	put_unaligned_le32((u32)tx->tx.interface << 24, data);
	memcpy(data + MD1_LHIF_SIZE, src->data, src->length);
	dma_sync_single_for_device(dev, buf->dma, CLDMA_RX_SIZE, DMA_BIDIRECTIONAL);
	dma_sync_single_for_device(dev, src->dma, src->length, DMA_TO_DEVICE);
	rx->length = cpu_to_le16(MD1_LHIF_SIZE + src->length);
	WRITE_ONCE(tx->flags, CLDMA_IOC);
	WRITE_ONCE(rx->flags, CLDMA_IOC);
	return 0;
}

/* Emulate writeback only on rings whose bases were never programmed. */
static int md1_packet_loop(struct md1_packets *packets, struct md1_dma_stats *stats)
{
	struct md1_cldma *dma = packets->dma;
	unsigned int sequence = 0;
	int ret;

	packets->receive = md1_check_packet;
	packets->context = &sequence;
	for (unsigned int i = 0; i < CLDMA_RX_COUNT; i++)
		md1_publish(&dma->descriptors[i]);

	for (unsigned int i = 0; i <= CLDMA_TX_COUNT; i++) {
		for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
			__le32 payload = cpu_to_le32(sequence);

			ret = md1_tx_submit(packets, q, sequence & 0x1f, &payload, sizeof(payload));
			if (ret)
				return ret;
			ret = md1_peer_reply(packets, q, i % CLDMA_TX_COUNT);
			if (ret)
				return ret;
			ret = md1_service(packets, stats, BIT(q), CLDMA_RX_DONE);
			if (ret)
				return ret;
		}
	}
	if (sequence != (CLDMA_TX_COUNT + 1) * CLDMA_TX_RINGS ||
	    stats->received != sequence || stats->sent != sequence)
		return -EIO;
	return 0;
}

static int md1_test_packets(struct device *dev, struct md1_cldma *dma, struct md1_dma_stats *stats)
{
	struct md1_packets *packets __free(kvfree) = kvzalloc_obj(*packets);
	int ret;

	if (!packets)
		return -ENOMEM;
	packets->dev = dev;
	packets->dma = dma;
	ret = md1_packet_loop(packets, stats);
	md1_cancel_packets(packets);
	return ret;
}

/* Validate the mappings independently with MD1_QUEUES. */
enum md1_request {
	MD1_LOOPBACK = 1,
	MD1_IDENTIFY,
	MD1_PREPARE,
	MD1_QUEUES,
	MD1_PREFLIGHT,
	MD1_EMPTY,
	MD1_TIMEOUT,
	MD1_RX_POST,
	MD1_PACKETS,
	MD1_RAIL,
	MD1_RX_START,
	MD1_WATCHDOG,
	MD1_EXCEPTION,
	MD1_EX_TIMEOUT,
	MD1_EX_ORDER,
	MD1_EX_EARLY,
	MD1_LOCKS,
	MD1_AUDIT,
	MD1_HS,
	MD1_HS_TIMEOUT,
	MD1_HS_ORDER,
	MD1_HS_EXCEPTION,
	MD1_HS_INVALID,
	MD1_HS_NO_REPLY,
	MD1_PROTECT,
	MD1_BOOT_FAULT,
	MD1_A9_TURN,
	MD1_FIRST_BOOT,
	MD1_RUNTIME,
	MD1_RUNTIME_RX,
	MD1_BOARD_RPC,
};

static bool md1_live_request(enum md1_request request)
{
	return request == MD1_FIRST_BOOT || request == MD1_RUNTIME ||
	       request == MD1_RUNTIME_RX || request == MD1_BOARD_RPC;
}

static irqreturn_t md1_cldma_irq(int irq, void *data)
{
	struct mt6763_md1 *md = container_of(data, struct mt6763_md1, engine);
	irqreturn_t rc = md1_dma_irq(irq, data);

	if (rc == IRQ_HANDLED)
		md1_standby_event(md, &md->standby.cldma);
	return rc;
}

static irqreturn_t md1_wdt_irq(int irq, void *data)
{
	struct mt6763_md1 *md = data;

	md1_standby_event(md, &md->standby.wdt);
	atomic_inc(&md->wdt_count);
	complete(&md->wdt_event);
	return IRQ_HANDLED;
}

/* Exercise the AP interrupt path without starting MD1 or its timer. */
static int md1_inject_watchdog(struct mt6763_md1 *md)
{
	bool pending;
	int ret;

	if (atomic_read(&md->wdt_count) || readl(md->hw.boot) ||
	    !md1_matches(md->hw.infra, MD1_BUS_ACK, MD1_OUTBOUND, MD1_OUTBOUND))
		return -EBUSY;

	ret = irq_get_irqchip_state(md->wdt_irq, IRQCHIP_STATE_PENDING, &pending);
	if (ret || pending)
		return ret ?: -EBUSY;
	ret = irq_set_irqchip_state(md->wdt_irq, IRQCHIP_STATE_PENDING, true);
	if (ret)
		return ret;
	md->wdt_injected = true;
	if (!wait_for_completion_timeout(&md->wdt_event, msecs_to_jiffies(80)))
		return -ETIMEDOUT;

	return 0;
}

/* After reset the peer must have left every isolated descriptor untouched. */
static int md1_verify_queues(struct md1_cldma *dma, unsigned int posted)
{
	for (unsigned int i = 0; i < MD1_GPD_COUNT; i++) {
		bool rx = i < CLDMA_RX_COUNT;
		unsigned int count = rx ? CLDMA_RX_COUNT : CLDMA_TX_COUNT;
		unsigned int next = (i + 1) % count ? i + 1 : i + 1 - count;
		dma_addr_t buffer = rx ? dma->buffers[i].dma : 0;
		struct cldma_gpd expected;
		int ret;

		ret = cldma_prepare_gpd(&expected, rx, dma->dma + next * sizeof(expected), buffer);
		if (ret)
			return ret;
		if (i < posted)
			expected.flags |= CLDMA_HWO;
		if (memcmp(&expected, &dma->descriptors[i], sizeof(expected)))
			return -EBADMSG;
	}
	return 0;
}

/* The mailbox IRQ can acknowledge an early event before the next phase. */
static int md1_ex_check(struct mt6763_md1 *md, u32 expected)
{
	for (unsigned int id = MD1_EX_INIT; id <= MD1_EX_RESET; id++) {
		int count = atomic_read(&md->channels[id].count);

		if (count > 1)
			return -EPROTO;
		if (count)
			md->ex_events |= BIT(id);
	}

	return md->ex_events == expected ? 0 : -EPROTO;
}

/* Drive the peer bank only in isolation. The AP receives real CCIF IRQs. */
static int md1_ex_receive(struct mt6763_md1 *md, unsigned long send, u32 expected)
{
	unsigned long wait = send ?: expected;
	unsigned int id;
	u32 value;
	int ret;

	if (!md1_idle(md) || !md1_ccif_idle(md))
		return -EBUSY;

	ret = md1_ex_check(md, md->ex_events);
	if (ret)
		return ret;
	for_each_set_bit(id, &send, ARRAY_SIZE(md->channels)) {
		writel(BIT(id), md->peer + MD1_CCIF_BUSY);
		writel(id, md->peer + MD1_CCIF_TX);
	}

	for_each_set_bit(id, &wait, ARRAY_SIZE(md->channels)) {
		struct md1_channel *ch = &md->channels[id];

		if (!wait_for_completion_timeout(&ch->rx, msecs_to_jiffies(80)))
			return -ETIMEDOUT;
	}

	ret = readl_poll_timeout(md->peer + MD1_CCIF_BUSY, value, !value, 5, 10000);
	if (ret)
		return ret;

	return md1_ex_check(md, md->ex_events | expected);
}

/* On 6293 the peer may announce INIT_DONE and CLEARQ_DONE together. */
static int md1_ex_begin(struct mt6763_md1 *md, enum md1_request request)
{
	u32 done = BIT(MD1_EX_INIT_DONE) | BIT(MD1_EX_CLEAR_DONE);
	int ret;

	ret = md1_ex_receive(md, BIT(MD1_EX_INIT), BIT(MD1_EX_INIT));
	if (ret)
		return ret;
	/* This test only started RX. No TX queue is outstanding at INIT. */
	ret = md1_doorbell(md, MD1_EX_ACK, false);
	if (ret)
		return ret;
	md->ex_acks |= BIT(MD1_EX_ACK);

	return md1_ex_receive(md, request == MD1_EX_ORDER ? BIT(MD1_EX_RESET) : done, done);
}

static bool md1_exception_test(enum md1_request request)
{
	return request == MD1_EXCEPTION || request == MD1_EX_TIMEOUT ||
	       request == MD1_EX_ORDER || request == MD1_EX_EARLY;
}

static int md1_check_queues(struct mt6763_md1 *md, enum md1_request request)
{
	struct md1_cldma *dma __free(kfree) = kzalloc_obj(*dma);
	int ret;

	if (!dma)
		return -ENOMEM;

	dma->peer = request == MD1_PACKETS;
	ret = md1_prepare_queues(md->dev, dma);
	if (!ret) {
		md->descriptors = MD1_GPD_COUNT;
		if (!md1_dma_idle(md)) {
			ret = -EBUSY;
		} else if (request == MD1_EMPTY || request == MD1_WATCHDOG) {
			if (!md1_matches(md->hw.infra, MD1_BUS_ACK, MD1_OUTBOUND, MD1_OUTBOUND) ||
			    readl(md->hw.boot))
				ret = -EBUSY;
		} else if (!md1_idle(md)) {
			ret = -EBUSY;
		}
	}
	if (!ret && dma->peer) {
		ret = md1_test_packets(md->dev, dma, &md->engine.stats);
	} else if (!ret && request != MD1_QUEUES) {
		struct cldma_gpd *rx = request == MD1_RX_POST ? dma->descriptors : NULL;
		int stop;

		ret = md1_dma_program(&md->engine, dma->dma);
		if (!ret && (request == MD1_RX_START || md1_exception_test(request)))
			ret = md1_dma_post(&md->engine, dma->descriptors, false, NULL);
		else if (!ret)
			ret = md1_dma_empty(&md->engine, dma->dma, rx,
					    request == MD1_TIMEOUT);
		if (!ret && md1_exception_test(request))
			ret = md1_ex_begin(md, request);
		if (!ret && request == MD1_WATCHDOG)
			ret = md1_inject_watchdog(md);

		stop = md1_dma_stop(&md->engine, &md->resets[1]);
		if (stop == -EUCLEAN) {
			/* Preserve mappings if the engine could still fetch them. */
			md->fault = true;
			md->quarantine = no_free_ptr(dma);
			dev_err(md->dev, "CLDMA reset failed, retaining DMA mappings\n");
			return -EUCLEAN;
		}
		if (md1_verify_queues(dma, md->engine.stats.posted) ||
		    (md->engine.stats.reset_assisted && !md1_idle(md))) {
			md->fault = true;
			ret = -EBADMSG;
		} else if (stop) {
			ret = stop;
		}
	}
	md1_free_queues(md->dev, dma);
	return ret;
}

#include "mt6763-md1-handshake.h"
#include "mt6763-md1-start.h"
#include "mt6763-md1-wwan.h"
#include "mt6763-md1-live-rx.h"
#include "mt6763-md1-runtime.h"
static int md1_park_session(struct mt6763_md1 *md, struct ccci_ring *rings);
#include "mt6763-md1-session.h"

static int md1_exception(struct mt6763_md1 *md, enum md1_request request)
{
	struct md1_dma_stats *stats = &md->engine.stats;
	int ret;

	/* Stop and verify both DMA banks before switching to exception rings. */
	ret = md1_check_queues(md, request);
	if (ret)
		return ret;
	ret = md1_shared_queues(md, true);
	if (ret)
		return ret;
	if (request == MD1_EX_EARLY) {
		ret = md1_doorbell(md, MD1_EX_RESET, true);
		if (ret)
			return ret;
	}
	ret = md1_ex_check(md, md->ex_events);
	if (ret)
		return ret;
	ret = md1_doorbell(md, MD1_EX_CLEAR_ACK, false);
	if (ret)
		return ret;
	md->ex_acks |= BIT(MD1_EX_CLEAR_ACK);
	ret = md1_ex_receive(md, request == MD1_EX_TIMEOUT ? 0 : BIT(MD1_EX_RESET),
			     BIT(MD1_EX_RESET));
	if (ret)
		return ret;

	/* Verify a fresh empty-queue interrupt only after ALLQ_RESET. */
	md->ex_assisted = stats->reset_assisted;
	memset(stats, 0, sizeof(*stats));
	return md1_check_queues(md, MD1_RX_POST);
}

static int md1_supply_map(struct mt6763_md1 *md)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(md->dev->of_node, "vmodem-supply", 0);
	struct device_node *regulators __free(device_node) = of_get_parent(np);
	struct device_node *pmic __free(device_node) = of_get_parent(regulators);

	if (!of_device_is_compatible(pmic, "mediatek,mt6356") ||
	    !of_node_name_eq(np, "buck-vmodem"))
		return -ENODEV;

	md->pmic = regulator_get_regmap(md->vmodem);
	return PTR_ERR_OR_ZERO(md->pmic);
}

static int md1_read_supply(struct mt6763_md1 *md, struct md1_rail *rail)
{
	int ret;

	ret = regulator_is_enabled(md->vmodem);
	if (ret <= 0)
		return ret ?: -EHOSTDOWN;

	ret = regmap_read(md->pmic, MT6356_BUCK_VMODEM_CON0, &rail->control);
	if (ret)
		return ret;
	ret = regmap_read(md->pmic, MT6356_BUCK_VMODEM_OP_EN, &rail->enable);
	if (ret)
		return ret;
	ret = regmap_read(md->pmic, MT6356_BUCK_VMODEM_OP_CFG, &rail->config);
	if (ret)
		return ret;
	ret = regmap_read(md->pmic, MT6356_BUCK_VMODEM_ELR0, &rail->selector);
	if (ret)
		return ret;
	rail->uv = regulator_get_voltage(md->vmodem);
	if (rail->uv < 0)
		return rail->uv;
	return regmap_read(md->pmic, MT6356_BUCK_VMODEM_DBG1, &rail->status);
}

static int md1_check_supply(struct mt6763_md1 *md, enum md1_rail_phase phase)
{
	const struct md1_rail *initial = &md->rail[MD1_BEFORE];
	struct md1_rail *rail = &md->rail[phase];
	int ret = md1_read_supply(md, rail);

	if (ret)
		return ret;

	md->samples |= BIT(phase);
	if (!md1_rail_matches(rail, initial, (md->samples & BIT(MD1_ARMED)) &&
			      phase != MD1_RESTORED))
		return -ESTALE;

	return md1_rail_valid(rail);
}

static int md1_restore_selector(struct mt6763_md1 *md)
{
	u32 value;
	int ret;

	ret = regmap_read(md->pmic, MT6356_BUCK_VMODEM_ELR0, &value);
	if (ret || value != 0x1c)
		return ret ?: -ESTALE;
	ret = regmap_update_bits(md->pmic, MT6356_BUCK_VMODEM_ELR0, GENMASK(6, 0),
				 MD1_VMODEM_SEL);
	if (ret)
		return ret;
	return regmap_read_poll_timeout(md->pmic, MT6356_BUCK_VMODEM_DBG0, value,
				       (value & GENMASK(6, 0)) == MD1_VMODEM_SEL, 10, 20000);
}

/*
 * On Yggdrasil a runtime reply can leave VMODEM at 675 mV. Return
 * only that observed stable state to the original 775 mV setting,
 * after both domain acknowledgments and bus isolation. ELR0 requests
 * the selector and DBG0 reports the voltage actually applied.
 */
static int md1_shutdown_supply(struct mt6763_md1 *md)
{
	const struct md1_rail *initial = &md->rail[MD1_BEFORE];
	struct md1_rail check;
	int ret;

	ret = md1_check_supply(md, MD1_AFTER);
	if (!ret || !md->released || ret != -ESTALE)
		return ret;

	check = md->rail[MD1_AFTER];
	md->shutdown_selector = check.selector;
	if (!md1_idle(md) || initial->selector != MD1_VMODEM_SEL ||
	    initial->uv != MD1_VMODEM_UV || check.selector != 0x1c || check.uv != 675000 ||
	    check.status != (MD1_BUCK_EN | MD1_BUCK_STABLE) || !md1_rail_managed(&check))
		return -ESTALE;
	check.selector = initial->selector;
	if (!md1_rail_matches(&check, initial, md->samples & BIT(MD1_ARMED)))
		return -ESTALE;

	ret = md1_restore_selector(md);
	if (ret)
		return ret;

	return md1_check_supply(md, MD1_AFTER);
}

/*
 * Deep sleep can reapply the lower voltage even after a clean shutdown.
 * Only recover a previously qualified session on the next active request.
 * No PM callback owns the rail and a new LK boot has no saved baseline.
 */
static int md1_wake_supply(struct mt6763_md1 *md)
{
	struct md1_rail check = md->rail[MD1_BEFORE];
	int ret;

	if (!md->layout.consumed || md1_rail_valid(&md->baseline) ||
	    md->baseline.selector != MD1_VMODEM_SEL || check.selector != 0x1c ||
	    check.uv != 675000 || check.status != (MD1_BUCK_EN | MD1_BUCK_STABLE))
		return -ERANGE;
	md->wake_selector = check.selector;
	check.selector = MD1_VMODEM_SEL;
	if (!md1_rail_matches(&check, &md->baseline, false))
		return -ESTALE;

	ret = mt6763_ccci_ap_policy(md->handoff, &md->policy, false);
	if (ret)
		return ret;
	if (!md1_idle(md) || !md1_gated(md))
		return -EBUSY;

	ret = md1_restore_selector(md);
	if (!ret)
		ret = md1_check_supply(md, MD1_BEFORE);
	if (ret || !md1_rail_matches(&md->rail[MD1_BEFORE], &md->baseline, false)) {
		md->fault = true;
		return -EUCLEAN;
	}

	return 0;
}

/* A masked watchdog edge must never carry over to another power cycle. */
static int md1_wdt_quiet(struct mt6763_md1 *md)
{
	bool pending;

	if (irq_get_irqchip_state(md->wdt_irq, IRQCHIP_STATE_PENDING, &pending) || pending) {
		md->fault = true;
		return -EUCLEAN;
	}

	return 0;
}

static int md1_wdt_finish(struct mt6763_md1 *md, int ret)
{
	int count;

	disable_irq(md->wdt_irq);
	count = atomic_read(&md->wdt_count);
	if (md1_wdt_quiet(md))
		return -EUCLEAN;
	if (md->wdt_injected && count != 1) {
		md->fault = true;
		return -EUCLEAN;
	}
	if (!md->wdt_injected && count)
		return -EIO;

	return ret ?: (count ? -EIO : 0);
}

static int md1_power_cycle(struct mt6763_md1 *md, enum md1_request request)
{
	struct md1_hw *hw = &md->hw;
	int ret, suspend, restore;
	u32 mixed;

	ret = md1_wdt_quiet(md);
	if (ret)
		return ret;
	ret = regmap_read(hw->mixed, 0, &mixed);
	if (ret)
		return ret;
	ret = mt6763_dvfsrc_wait_opp0(md->dvfs);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(md->pd);
	if (ret < 0)
		return ret;

	ret = md1_domain_ready(md, 0) ? 0 : -EIO;
	if (!ret)
		ret = md1_check_supply(md, MD1_POWERED);
	if (!ret)
		ret = mt6763_dvfsrc_wait_opp0(md->dvfs);
	if (!ret)
		ret = md1_preboot(hw, request != MD1_IDENTIFY && md->cancel_stage != 1);
	if (!ret && md->cancel_stage == 1)
		ret = -ECANCELED;
	if (!ret && (!md1_matches(hw->infra, MD1_SRC_CLK_ENA, MD1_SRC_MASK, MD1_SRC_ON) ||
		     !md1_matches(hw->infra, MD1_BUS_ACK, MD1_OUTBOUND, MD1_OUTBOUND)))
		ret = -EIO;
	if (!ret)
		ret = mt6763_dvfsrc_wait_opp0(md->dvfs);

	if (!ret)
		ret = md1_check_supply(md, MD1_PREPARED);
	if (!ret && md->cancel_stage == 2)
		ret = -ECANCELED;
	if (!ret && (request == MD1_EMPTY || request == MD1_PREFLIGHT ||
		     request == MD1_RAIL || request == MD1_WATCHDOG ||
		     request == MD1_A9_TURN)) {
		reinit_completion(&md->wdt_event);
		enable_irq(md->wdt_irq);
		ret = md1_check_queues(md, request == MD1_WATCHDOG ? request : MD1_EMPTY);
		ret = md1_wdt_finish(md, ret);
		hw->boot_after = readl(hw->boot);
		if (hw->boot_after ||
		    !md1_matches(hw->infra, MD1_BUS_ACK, MD1_OUTBOUND, MD1_OUTBOUND)) {
			md->fault = true;
			ret = -EUCLEAN;
		}
	}
	if (!ret && md->cancel_stage == 3)
		ret = -ECANCELED;
	if (!ret && request == MD1_PREFLIGHT) {
		/* Recheck after power-up with outbound AXI still blocked. */
		ret = mt6763_ccci_snapshot(md->handoff, &md->layout);
		if (!ret)
			ret = md1_access_check(&md->layout, &md->rail[MD1_PREPARED]);
	}

	if (!ret && request == MD1_A9_TURN) {
		ret = md1_a9_ready(md);
		if (!ret)
			ret = md1_switch_bus(md);
	}

	if (!ret && md1_live_request(request)) {
		md1_transition(md, MD1_STATE_STARTING);
		enable_irq(md->wdt_irq);
		ret = md1_first_boot(md);
		if (!ret)
			md1_transition(md, MD1_STATE_HANDSHAKING);
		if (!ret && md->live_rx)
			ret = md1_live_rx_start(md);
		if (!ret && request != MD1_FIRST_BOOT)
			ret = md1_runtime_probe(md);
		if (md->wwan) {
			md1_ims_offline(&md->ims);
			md1_speech_offline(&md->speech);
			mt6763_speech_detach(&md->speech);
			md1_wwan_detach(md->wwan);
		}
		if (ret == -ERFKILL && md->session && md->hs_stage == CCCI_HS_DONE) {
			md->ready_ms = jiffies_to_msecs(jiffies - md->session->ready);
			ret = 0;
		}
		if (!ret && !md->session && md->hs_stage == CCCI_HS_DONE)
			md1_transition(md, MD1_STATE_READY);
		ret = md1_wdt_finish(md, ret);
	}

	if (ret)
		md1_transition(md, MD1_STATE_EXCEPTION);
	md1_transition(md, MD1_STATE_STOPPING);
	/* Drop temporary clock requests only after both power acks clear. */
	suspend = pm_runtime_put_sync_suspend(md->pd);
	if (suspend < 0 || !md1_powered_off(md)) {
		md->fault = true;
		return -EHOSTDOWN;
	}
	restore = regmap_clear_bits(hw->infra, MD1_SRC_CLK_ENA, MD1_SRC_MASK);
	restore |= regmap_clear_bits(hw->infra, MD1_AP_DUMMY, BIT(0));
	restore |= regmap_update_bits(hw->mixed, 0, MD1_CLKSQ_FILTER, mixed);
	if (restore || md1_shutdown_supply(md) ||
	    !md1_matches(hw->mixed, 0, MD1_CLKSQ_FILTER, mixed & MD1_CLKSQ_FILTER) ||
	    !md1_matches(md->spm, 0x320, U32_MAX, 0x112)) {
		md->fault = true;
		return -EUCLEAN;
	}

	/* Cover the interval between masking the interrupt and powering off. */
	return md1_wdt_quiet(md) ?: ret;
}

/*
 * The MT6356 uses the same bit for SW and SPM. Only borrow the two
 * initially unused SRCLKEN inputs. Select low-power control before
 * enabling either input so neither can ever switch the rail off.
 */
static int md1_rail_cycle(struct mt6763_md1 *md, enum md1_request request)
{
	const struct md1_rail *initial = &md->rail[MD1_BEFORE];
	u32 value;
	int ret;

	if (md1_rail_managed(initial))
		return md1_power_cycle(md, request);

	if (initial->enable != MD1_SW_SPM || initial->config != MD1_ON_OP)
		return -EBUSY;

	ret = regmap_write(md->pmic, MT6356_BUCK_VMODEM_OP_CFG_SET, MD1_SRCLKEN);
	if (!ret)
		ret = regmap_read(md->pmic, MT6356_BUCK_VMODEM_OP_CFG, &value);
	if (!ret && value != (initial->config | MD1_SRCLKEN))
		ret = -EIO;
	if (!ret)
		ret = regmap_write(md->pmic, MT6356_BUCK_VMODEM_OP_EN_SET, MD1_SRCLKEN);
	if (!ret)
		ret = md1_check_supply(md, MD1_ARMED);
	if (!ret)
		ret = md1_power_cycle(md, request);

	/* Never restore on/off control while the corresponding request is enabled. */
	if (!md1_powered_off(md) ||
	    regmap_write(md->pmic, MT6356_BUCK_VMODEM_OP_EN_CLR, MD1_SRCLKEN) ||
	    regmap_read(md->pmic, MT6356_BUCK_VMODEM_OP_EN, &value) ||
	    value != initial->enable ||
	    regmap_write(md->pmic, MT6356_BUCK_VMODEM_OP_CFG_CLR, MD1_SRCLKEN) ||
	    md1_check_supply(md, MD1_RESTORED)) {
		md->fault = true;
		return -EUCLEAN;
	}

	return ret;
}

static int md1_run(struct mt6763_md1 *md, enum md1_request request)
{
	int ret;

	if (!md1_idle(md) || !md1_gated(md))
		return -EBUSY;
	ret = mt6763_ccci_snapshot(md->handoff, &md->layout);
	if (ret)
		return ret;
	ret = md1_check_supply(md, MD1_BEFORE);
	if (ret == -ERANGE && (request < MD1_LOCKS || request == MD1_A9_TURN ||
			       (request >= MD1_HS && request <= MD1_HS_NO_REPLY)))
		ret = md1_wake_supply(md);
	if (ret)
		return ret;

	if (request == MD1_LOCKS || request == MD1_AUDIT || request == MD1_PROTECT ||
	    request == MD1_BOOT_FAULT) {
		if (!md1_idle(md) || !md1_gated(md))
			return -EBUSY;
		if (request == MD1_BOOT_FAULT) {
			if (md->policy.attempted)
				return -EBUSY;
			ret = mt6763_ccci_ack_boot_fault(md->handoff);
			if (!ret)
				md->policy.violation = 0;
		} else if (request == MD1_LOCKS) {
			ret = mt6763_ccci_lock_md1(md->handoff, &md->locks);
		} else {
			bool install = request == MD1_PROTECT;

			if (install &&
			    (md->locks.failed || (md->locks.applied | md->locks.denied |
			     md->layout.lock_readback) != MD1_REQUIRED_LOCKS))
				return -EACCES;
			ret = mt6763_ccci_ap_policy(md->handoff, &md->policy, install);
		}
		if (ret == -EUCLEAN || !md1_idle(md) || !md1_gated(md)) {
			md->fault = true;
			return -EUCLEAN;
		}
		if (!ret)
			ret = mt6763_ccci_snapshot(md->handoff, &md->layout);
		return ret;
	}

	if (md1_live_request(request) &&
	    (!md->turn_verified || md->layout.consumed != md->restart))
		return -EACCES;
	if (request == MD1_A9_TURN || md1_live_request(request)) {
		ret = mt6763_ccci_confirm_a9(md->handoff, &md->policy, &md->confirmed);
		if (ret == -EUCLEAN || !md1_idle(md) || !md1_gated(md)) {
			md->fault = true;
			return -EUCLEAN;
		}
		if (ret || md->confirmed != MD1_A9_LOCKS)
			return ret ?: -EACCES;
	} else if (md->policy.attempted) {
		ret = mt6763_ccci_ap_policy(md->handoff, &md->policy, false);
		if (ret)
			return ret;
	}

	ret = md1_open(md);
	if (ret)
		goto close;
	ret = dev_pm_qos_add_request(md->dvfs, &md->vote, DEV_PM_QOS_MIN_FREQUENCY,
				     MD1_DRAM_MIN_KHZ);
	if (ret < 0)
		goto close;
	ret = mt6763_dvfsrc_wait_opp0(md->dvfs);
	if (ret)
		goto drop;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(md->clks), md->clks);
	if (ret)
		goto drop;

	if (!md1_idle(md) || !md1_ccif_idle(md) || !md1_dma_idle(md)) {
		ret = -EBUSY;
		goto disable;
	}
	ret = reset_control_bulk_reset(ARRAY_SIZE(md->resets), md->resets);
	if (ret)
		goto disable;
	if (!md1_idle(md) || !md1_ccif_idle(md) || !md1_dma_idle(md)) {
		ret = -EIO;
		goto disable;
	}

	if (md1_live_request(request)) {
		int stop;

		if (request == MD1_RUNTIME_RX || request == MD1_BOARD_RPC)
			ret = md1_live_rx_prepare(md);
		else
			ret = 0;
		if (!ret)
			ret = md1_first_memory(md);
		if (!ret)
			ret = md1_rail_cycle(md, request);
		if (md->released && !md1_idle(md)) {
			if (md->rx_enabled) {
				disable_irq(md->engine.irq);
				md->rx_enabled = false;
			}
			md1_contain(md);
			return -EHOSTDOWN;
		}
		stop = md1_live_rx_finish(md);
		if (stop == -EUCLEAN) {
			md1_contain(md);
			return stop;
		}
		if (stop)
			ret = stop;
		if (md->released) {
			int count = md->engine.stats.resets ? 1 : ARRAY_SIZE(md->resets);

			if (reset_control_bulk_reset(count, md->resets))
				md->fault = true;
		}
	} else if (request == MD1_QUEUES || request == MD1_TIMEOUT || request == MD1_RX_POST ||
	    request == MD1_PACKETS || request == MD1_RX_START) {
		ret = md1_check_queues(md, request);
	} else if (request == MD1_RAIL || request == MD1_PREFLIGHT ||
		   request == MD1_WATCHDOG || request == MD1_A9_TURN) {
		ret = md1_rail_cycle(md, request);
	} else if (request == MD1_LOOPBACK || md1_exception_test(request) ||
		   (request >= MD1_HS && request <= MD1_HS_NO_REPLY)) {
		if (request >= MD1_HS) {
			ret = md1_handshake(md, request);
		} else if (request == MD1_LOOPBACK) {
			ret = md1_check_sram(md);
			if (!ret)
				ret = md1_loopback(md);
		} else {
			ret = md1_exception(md, request);
		}
		if (ret && md1_idle(md) && reset_control_reset(md->resets[0].rstc))
			md->fault = true;
	} else {
		ret = md1_power_cycle(md, request);
	}
	if (!md1_ccif_idle(md) || !md1_dma_idle(md))
		md->fault = true;

disable:
	clk_bulk_disable_unprepare(ARRAY_SIZE(md->clks), md->clks);
drop:
	dev_pm_qos_remove_request(&md->vote);
close:
	md1_close(md);
	if (md->released) {
		int late = md->replies ? md1_runtime_events(md) : md1_first_result(md);

		if (!ret)
			ret = late;
	}
	if (md->policy.attempted && mt6763_ccci_ap_policy(md->handoff, &md->policy, false))
		md->fault = true;
	if (!md1_idle(md) || !md1_gated(md))
		md->fault = true;
	if (md->released && !md->fault) {
		md->baseline = md->rail[MD1_BEFORE];
		/* Only a fully dismantled native session can reuse the loaded image. */
		md->restartable = md->session && !md->live_rx && !md->rx_enabled &&
				  !md->rx_programmed && !md->quarantine &&
				  md->confirmed == MD1_A9_LOCKS && md->bus_stage == 3;
	}
	return md->fault ? -EUCLEAN : ret;
}

static int md1_run_request(void *data, u64 value, u32 blocks, u32 cancel,
			   struct md1_session *session)
{
	struct mt6763_md1 *md = data;
	bool radio = session && session->wwan;
	unsigned int flags = 0;
	int ret;

	if (value < MD1_LOOPBACK || value > MD1_BOARD_RPC)
		return -EINVAL;

	/* PM parks a retained owner or drains a power-off session before freezing. */
	if (!radio)
		flags = lock_system_sleep();
	if (!mutex_trylock(&md->lock)) {
		ret = -EBUSY;
		goto out;
	}
	if (md1_pm_busy(md) || md->fault || md->state != MD1_STATE_OFF) {
		ret = -EHOSTDOWN;
	} else {
		md->history = 0;
		md->session = session;
		md->wwan = session ? session->wwan : NULL;
		md->restart = session && md->restartable;
		md->fs_replies = 0;
		md->drains = 0;
		md->polls = 0;
		md->responses = 0;
		md->unclaimed = 0;
		md->ipc_seq_drops = 0;
		md->ipc_initial_seq_drops = 0;
		md->received = 0;
		md->ready_ms = 0;
		md->cancel_stage = cancel;
		md->requests++;
		md->samples = 0;
		md->ex_events = 0;
		md->ex_acks = 0;
		md->ex_assisted = false;
		md->wdt_injected = false;
		atomic_set(&md->wdt_count, 0);
		memset(&md->layout, 0, sizeof(md->layout));
		memset(&md->engine.stats, 0, sizeof(md->engine.stats));
		md->frames = 0;
		md->descriptors = 0;
		md->replies = 0;
		md->runtime_bytes = 0;
		md->hs_stage = 0;
		md->confirmed = 0;
		md->events = 0;
		md->shutdown_selector = 0;
		md->wake_selector = 0;
		md->board_rpc = value == MD1_BOARD_RPC;
		md->rpc_replies = 0;
		md->rpc_seq = 0;
		md->lhif_requests = 0;
		md->disk_blocks = blocks;
		md->disk_replied = false;
		md->fs_op = 0;
		md->fs_data = 0;
		md->fs_channel = 0;
		md->fs_slot = 0;
		md->fs_args = 0;
		md->fs_first = 0;
		md->fs_second = 0;
		md->rpc_op = 0;
		md->rpc_args = 0;
		md->rpc_length = 0;
		md->rpc_slot = 0;
		md->rx_queue = 0;
		md->rx_channel = 0;
		md->rx_length = 0;
		md->released = false;
		memset(md->features, 0, sizeof(md->features));
		md->bus_stage = 0;
		md->hw.stage = 0;
		md->hw.switch_status = 0;
		md->hw.wdt_before = 0;
		md->hw.wdt_after = 0;
		md->hw.boot_after = 0;
		md1_transition(md, MD1_STATE_PREPARING);
		if (md1_live_request(value) && READ_ONCE(md->blocked))
			md->result = -ERFKILL;
		else
			md->result = md1_run(md, value);
		if (md->state != MD1_STATE_STOPPING) {
			if (md->result)
				md1_transition(md, MD1_STATE_EXCEPTION);
			md1_transition(md, MD1_STATE_STOPPING);
		}
		md1_transition(md, md->fault ? MD1_STATE_FAILED : MD1_STATE_OFF);
		if (md->wwan && md->live_rx) {
			/* Retain the transmit mappings with the quarantined RX ring. */
			session->wwan = NULL;
		} else {
			md->wwan = NULL;
		}
		md->session = NULL;
		md->turn_verified = value == MD1_A9_TURN && !md->result && md->bus_stage == 3;
		ret = md->result;
	}
	mutex_unlock(&md->lock);
out:
	if (!radio)
		unlock_system_sleep(flags);
	return ret;
}

static int md1_session_run(void *data, u64 fd, bool radio, bool managed);

#include "mt6763-md1-control.h"

static int md1_diagnostic(struct mt6763_md1 *md, u64 value, u32 blocks, u32 cancel)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	ACQUIRE(mutex_try, owner)(&md->ctl->owner);
	if (ACQUIRE_ERR(mutex_try, &owner))
		return -EBUSY;

	return md1_run_request(md, value, blocks, cancel, NULL);
}

static int md1_request_set(void *data, u64 value)
{
	return md1_diagnostic(data, value, 0, 0);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_request_fops, NULL, md1_request_set, "%llu\n");

/* Cancel after identification, PLL setup or an isolated DMA interrupt. */
static int md1_cancel_set(void *data, u64 stage)
{
	if (!stage || stage > 3)
		return -EINVAL;

	return md1_diagnostic(data, MD1_RAIL, 0, stage);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_cancel_fops, NULL, md1_cancel_set, "%llu\n");

/* Opt in to a single disk reply for this boot only. No path or file I/O. */
static int md1_disk_boot_set(void *data, u64 blocks)
{
	if (!blocks || blocks > MD1_DISK_MAX_BLOCKS)
		return -EINVAL;

	return md1_diagnostic(data, MD1_BOARD_RPC, blocks, 0);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_disk_boot_fops, NULL, md1_disk_boot_set, "%llu\n");

/* Hold the connected local endpoint only for this synchronous power cycle. */
static int md1_session_run(void *data, u64 fd, bool radio, bool managed)
{
	struct md1_session *session;
	struct sockaddr_storage peer;
	struct socket *sock;
	int ret;

	if (fd > INT_MAX)
		return -EBADF;
	sock = sockfd_lookup(fd, &ret);
	if (!sock)
		return ret;
	ret = -EPROTOTYPE;
	if (sock->type != SOCK_SEQPACKET || sock->ops->family != AF_UNIX ||
	    kernel_getpeername(sock, (struct sockaddr *)&peer) < 0)
		goto out;

	session = kzalloc_obj(*session);
	if (!session) {
		ret = -ENOMEM;
		goto out;
	}
	if (radio) {
		session->wwan = kvzalloc_obj(*session->wwan);
		if (!session->wwan) {
			kfree(session);
			ret = -ENOMEM;
			goto out;
		}
		session->wwan->managed = managed;
		skb_queue_head_init(&session->wwan->commands);
	}
	session->socket = sock;
	ret = managed ? md1_managed_prepare(data) : 0;
	if (!ret)
		ret = md1_run_request(data, MD1_BOARD_RPC, 0, 0, session);
	kvfree(session->wwan);
	kfree_sensitive(session);
out:
	sockfd_put(sock);
	return ret;
}

static int md1_debug_session(struct mt6763_md1 *md, u64 fd, bool radio)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	ACQUIRE(mutex_try, owner)(&md->ctl->owner);
	if (ACQUIRE_ERR(mutex_try, &owner))
		return -EBUSY;

	return md1_session_run(md, fd, radio, false);
}

static int md1_radio_set(void *data, u64 fd)
{
	return md1_debug_session(data, fd, true);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_radio_fops, NULL, md1_radio_set, "%llu\n");

static int md1_session_set(void *data, u64 fd)
{
	return md1_debug_session(data, fd, false);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_session_fops, NULL, md1_session_set, "%llu\n");

static int md1_peer_show(struct seq_file *s, void *unused)
{
	struct mt6763_md1 *md = s->private;

	seq_printf(s, "enabled=%u hold_ms=%ld received=%lld mixed=%lld accepted=%lld holds=%lld\n",
		   !!md->peer_ws, MSEC_PER_SEC, atomic64_read(&md->peer_received),
		   atomic64_read(&md->peer_mixed), atomic64_read(&md->peer_accepted),
		   atomic64_read(&md->peer_holds));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_peer);

static int md1_status_show(struct seq_file *s, void *unused)
{
	struct mt6763_md1 *md = s->private;
	struct md1_hw *hw = &md->hw;
	struct md1_dma_stats *stats = &md->engine.stats;

	ACQUIRE(mutex_try, held)(&md->lock);
	if (ACQUIRE_ERR(mutex_try, &held))
		return -EBUSY;
	seq_printf(s, "requests=%u result=%d fault=%u isolated=%u gated=%u\n",
		   md->requests, md->result, md->fault, md1_idle(md), md1_gated(md));
	seq_printf(s, "state=%u history=%#x cancel=%u\n",
		   md->state, md->history, md->cancel_stage);
	seq_printf(s, "restart=%u restartable=%u received=%u fs_replies=%u ready_ms=%u\n",
		   md->restart, md->restartable, md->received, md->fs_replies, md->ready_ms);
	seq_printf(s, "packets_tx=%u packets_rx=%u\n", stats->sent, stats->received);
	seq_printf(s, "fragment_drains=%u\n", md->drains);
	seq_printf(s, "blocked=%u\n", READ_ONCE(md->blocked));
	seq_printf(s, "polls=%u responses=%u unclaimed=%u\n",
		   md->polls, md->responses, md->unclaimed);
	seq_printf(s, "ipc_seq_drops=%u\n", md->ipc_seq_drops);
	seq_printf(s, "ipc_initial_seq_drops=%u\n", md->ipc_initial_seq_drops);
	seq_printf(s, "frames=%u stage=%u replies=%u\n", md->frames, hw->stage, md->replies);
	seq_printf(s, "runtime_bytes=%u\n", md->runtime_bytes);
	seq_printf(s, "a9_confirmed=%#x bus_stage=%u\n", md->confirmed, md->bus_stage);
	if (md->wake_selector)
		seq_printf(s, "wake_selector=%#x\n", md->wake_selector);
	if (md->shutdown_selector)
		seq_printf(s, "shutdown_selector=%#x\n", md->shutdown_selector);
	if (md->disk_blocks)
		seq_printf(s, "disk_blocks=%u disk_replied=%u\n",
			   md->disk_blocks, md->disk_replied);
	if (md->fs_op)
		seq_printf(s, "fs_op=%#x\n", md->fs_op);
	if (md->fs_channel)
		seq_printf(s, "fs_data=%#x fs_channel=%#x fs_slot=%u fs_args=%u fs_lengths=%u,%u\n",
			   md->fs_data, md->fs_channel, md->fs_slot, md->fs_args,
			   md->fs_first, md->fs_second);
	if (md->board_rpc)
		seq_printf(s, "rpc_replies=%u rpc_seq=%u\n", md->rpc_replies, md->rpc_seq);
	if (md->lhif_requests)
		seq_printf(s, "lhif_requests=%u interface=%u queue=%u\n",
			   md->lhif_requests, md->lhif_interface, md->lhif_queue);
	if (md->rpc_op)
		seq_printf(s, "rpc_op=%#x rpc_args=%u first_arg=%u slot=%u\n",
			   md->rpc_op, md->rpc_args, md->rpc_length, md->rpc_slot);
	if (md->rx_length)
		seq_printf(s, "first_queue=%u first_channel=%u first_length=%u\n",
			   md->rx_queue, md->rx_channel, md->rx_length);
	seq_printf(s, "consumed=%u released=%u events=%#x\n",
		   md->layout.consumed, md->released, md->events);
	if (md->released && !md->result && md->hs_stage == CCCI_WAIT_HS2)
		seq_printf(s, "features=%*phN\n", CCCI_FEATURE_COUNT, md->features);
	seq_printf(s, "hs_stage=%u\n", md->hs_stage);
	seq_printf(s, "wdt_irqs=%d injected=%u\n", atomic_read(&md->wdt_count),
		   md->wdt_injected);
	if (md->ex_events)
		seq_printf(s, "ex_events=%#x ex_acks=%#x ex_assisted=%u\n",
			   md->ex_events, md->ex_acks, md->ex_assisted);
	seq_printf(s, "descriptors=%u\n", md->descriptors);
	if (md->descriptors)
		seq_printf(s, "irqs=%u tx=%#x rx=%#x pending=%#x posted=%u resets=%u timeouts=%u\n",
			   stats->irqs, stats->tx, stats->rx, stats->pending, stats->posted,
			   stats->resets, stats->timeouts);
	if (md->descriptors)
		seq_printf(s, "active=%#x mask=%#x busy=%#x cursors=%#x stuck=%#x\n",
			   stats->active, stats->mask, stats->busy, stats->cursors,
			   stats->stuck);
	if (md->descriptors)
		seq_printf(s, "stop=rx%u busy=%#x->%#x at_head=%u\n",
			   stats->rx_initial, stats->busy_initial, stats->busy_final,
			   stats->rx_current);
	if (md->descriptors)
		seq_printf(s, "assisted=%u late_tx=%#x late_rx=%#x\n",
			   stats->reset_assisted, stats->late_tx, stats->late_rx);
	if (md->descriptors)
		seq_printf(s, "l3_tx=%#x,%#x l3_rx=%#x,%#x\n",
			   stats->l3_tx[0], stats->l3_tx[1], stats->l3_rx[0], stats->l3_rx[1]);
	if (stats->sent || stats->received)
		seq_printf(s, "packets=%s tx=%u rx=%u\n", md->lhif_requests ? "ccmni" : "synthetic",
			   stats->sent, stats->received);
	if (md->layout.image_size) {
		seq_printf(s, "lock_request=%#x lock_readback=%#x\n",
			   md->layout.lock_request, md->layout.lock_readback);
		seq_printf(s, "missing_locks=%#x ap_protected=%u ap_locked=%u\n",
			   (md->layout.lock_request | (u32)MD1_REQUIRED_LOCKS) &
			   ~md->layout.lock_readback, md->layout.ap_protected,
			   md->layout.ap_locked);
		seq_printf(s, "lock_applied=%#x lock_denied=%#x lock_failed=%#x\n",
			   md->locks.applied, md->locks.denied, md->locks.failed);
		seq_printf(s, "clients=%#x violation=%#x ap_attempted=%u ap_groups=%#x\n",
			   md->policy.clients, md->policy.violation, md->policy.attempted,
			   md->policy.groups);
		seq_printf(s, "lk_size=%u\n", md->layout.lk_size);
		seq_printf(s, "ap_checked=%u ap_empty=%u\n",
			   md->layout.ap_checked, md->layout.ap_empty);
		seq_printf(s, "emi_checked=%u active_regions=%#x invalid_regions=%#x\n",
			   md->layout.emi_checked, md->layout.emi_active, md->layout.emi_invalid);
		seq_printf(s, "other_grants=%#x overlaps=%#x\n",
			   md->layout.emi_grants, md->layout.emi_overlaps);
	}
	for (int i = 0; i < MD1_PHASES; i++) {
		const struct md1_rail *rail = &md->rail[i];

		if (md->samples & BIT(i))
			seq_printf(s, "rail=%d uv=%d con=%#x en=%#x cfg=%#x sel=%#x status=%#x srclken=%u\n",
				   i, rail->uv, rail->control, rail->enable, rail->config,
				   rail->selector, rail->status, md1_rail_managed(rail));
	}
	if (hw->stage >= 3)
		seq_printf(s, "pll=%#x status=%#x wdt=%#x->%#x boot=%#x->%#x\n",
			   hw->version, hw->switch_status, hw->wdt_before, hw->wdt_after,
			   hw->boot_before, hw->boot_after);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_status);

static struct device *md1_link(struct device *dev, const char *name)
{
	struct device_node *np __free(device_node) = of_parse_phandle(dev->of_node, name, 0);
	struct platform_device *pdev;
	struct device *supplier;

	if (!np)
		return ERR_PTR(-EINVAL);
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	supplier = &pdev->dev;
	if (!device_is_bound(supplier))
		supplier = ERR_PTR(-EPROBE_DEFER);
	else if (!device_link_add(dev, supplier, DL_FLAG_AUTOREMOVE_CONSUMER))
		supplier = ERR_PTR(-ENOMEM);
	put_device(&pdev->dev);
	return supplier;
}

static void md1_destroy_mcu(void *data)
{
	of_platform_device_destroy(data, NULL);
}

static void md1_detach(void *data)
{
	dev_pm_domain_detach(data, true);
}

static int md1_attach(struct mt6763_md1 *md)
{
	struct device *dev = md->dev;
	struct device_node *np __free(device_node) = of_get_child_by_name(dev->of_node, "mcu");
	struct platform_device *mcu;
	int ret;

	/* A domain on the controller itself would power up before probe. */
	if (!np)
		return -ENODEV;
	mcu = of_platform_device_create(np, NULL, dev);
	if (!mcu)
		return -ENODEV;
	ret = devm_add_action_or_reset(dev, md1_destroy_mcu, &mcu->dev);
	if (ret)
		return ret;
	md->pd = dev_pm_domain_attach_by_name(&mcu->dev, "md1");
	if (IS_ERR_OR_NULL(md->pd))
		return md->pd ? PTR_ERR(md->pd) : -ENODEV;

	return devm_add_action_or_reset(dev, md1_detach, md->pd);
}

static int md1_map(struct platform_device *pdev, struct mt6763_md1 *md)
{
	struct device_node *np = pdev->dev.of_node;
	struct md1_hw *hw = &md->hw;
	void __iomem *boot;
	struct {
		const char *name;
		void __iomem **base;
		size_t size;
	} regs[] = {
		{ "cldma-ao", &md->engine.ao, 0x1000 },
		{ "cldma-pd", &md->engine.pd, 0x1000 },
		{ "sram", &md->sram, 0x200 },
		{ "ccif-md", &md->peer, 0x1000 },
		{ "boot", &boot, 4 },
		{ "wdt", &hw->wdt, 4 },
		{ "pll", &hw->pll, 0x1000 },
		{ "mux", &hw->mux, 0x1000 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, regs[i].name);
		if (!res || resource_size(res) < regs[i].size)
			return -EINVAL;
		*regs[i].base = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(*regs[i].base))
			return PTR_ERR(*regs[i].base);
	}
	hw->boot = boot;
	hw->infra = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(hw->infra))
		return PTR_ERR(hw->infra);
	hw->top = syscon_regmap_lookup_by_phandle(np, "mediatek,topckgen");
	if (IS_ERR(hw->top))
		return PTR_ERR(hw->top);
	hw->mixed = syscon_regmap_lookup_by_phandle(np, "mediatek,apmixedsys");
	if (IS_ERR(hw->mixed))
		return PTR_ERR(hw->mixed);
	md->spm = syscon_regmap_lookup_by_phandle(np, "mediatek,scpsys");
	return PTR_ERR_OR_ZERO(md->spm);
}

/* Block new releases immediately and wait for any active run to unwind. */
#include "mt6763-md1-suspend.h"

static int md1_set_block(void *data, bool blocked)
{
	struct mt6763_md1 *md = data;

	if (retain_session && md1_pm_busy(md)) {
		/* rfkill_resume() replays the saved state before PM_POST_SUSPEND. */
		if (blocked == READ_ONCE(md->blocked))
			return 0;

		pm_wakeup_ws_event(md->peer_ws, MSEC_PER_SEC, true);
		return -EBUSY;
	}
	WRITE_ONCE(md->blocked, blocked);
	if (!blocked)
		return 0;

	guard(mutex)(&md->lock);
	return md->fault || !md1_idle(md) || !md1_gated(md) ? -EIO : 0;
}

static const struct rfkill_ops md1_rfkill_ops = {
	.set_block = md1_set_block,
};

static int md1_pm_notify(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct mt6763_md1 *md = container_of(nb, struct mt6763_md1, pm);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		if (retain_session)
			return md1_prepare_standby(md);
		fallthrough;
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		WRITE_ONCE(md->suspending, true);
		mutex_lock(&md->lock);
		if (md->fault || !md1_idle(md) || !md1_gated(md)) {
			WRITE_ONCE(md->suspending, false);
			mutex_unlock(&md->lock);
			return NOTIFY_BAD;
		}
		md1_pm_snapshot(&md->telemetry, true);
		mutex_unlock(&md->lock);
		break;
	case PM_POST_SUSPEND:
		if (retain_session) {
			md1_pm_snapshot(&md->telemetry, false);
			md1_unpark(md);
			break;
		}
		fallthrough;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		md1_pm_snapshot(&md->telemetry, false);
		WRITE_ONCE(md->suspending, false);
		break;
	}
	return NOTIFY_OK;
}

static ssize_t manufacturer_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	const struct mt6763_md1 *md = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", md->soc->manufacturer);
}
static DEVICE_ATTR_RO(manufacturer);

static ssize_t product_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	const struct mt6763_md1 *md = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", md->soc->product);
}
static DEVICE_ATTR_RO(product);

static ssize_t suspend_retention_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", retain_session);
}
static DEVICE_ATTR_RO(suspend_retention);

static struct attribute *md1_attrs[] = {
	&dev_attr_suspend_retention.attr,
	&dev_attr_manufacturer.attr,
	&dev_attr_product.attr,
	NULL,
};
ATTRIBUTE_GROUPS(md1);

static void md1_peer_unregister(void *data)
{
	wakeup_source_unregister(data);
}

static int md1_peer_init(struct mt6763_md1 *md)
{
	if (!peer_notifications && !retain_session)
		return 0;
	if (!IS_ENABLED(CONFIG_PM_SLEEP) || !of_machine_is_compatible("volla,yggdrasil"))
		return -EOPNOTSUPP;

	md->peer_ws = wakeup_source_register(md->dev, "mt6763-md1-peer");
	if (!md->peer_ws)
		return -ENOMEM;
	return devm_add_action_or_reset(md->dev, md1_peer_unregister, md->peer_ws);
}

static int mt6763_md1_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_md1 *md;
	int ret;

	md = devm_kzalloc_obj(dev, *md);
	if (!md)
		return -ENOMEM;
	md->soc = device_get_match_data(dev);
	if (!md->soc)
		return -ENODEV;
	md->dev = dev;
	mutex_init(&md->lock);
	init_waitqueue_head(&md->standby.wait);
	spin_lock_init(&md->telemetry.lock);
	md->telemetry.bind_ns = ktime_get_boottime_ns();
	mutex_init(&md->ims.lock);
	mutex_init(&md->speech.lock);
	mutex_init(&md->speech.writer);
	init_completion(&md->speech.done);
	md->handoff = md1_link(dev, "mediatek,firmware");
	if (IS_ERR(md->handoff))
		return dev_err_probe(dev, PTR_ERR(md->handoff), "no firmware handoff\n");
	md->dvfs = md1_link(dev, "mediatek,dvfsrc");
	if (IS_ERR(md->dvfs))
		return dev_err_probe(dev, PTR_ERR(md->dvfs), "no DVFS controller\n");

	ret = dma_set_mask_and_coherent(dev, CLDMA_ADDR_MASK);
	if (ret)
		return dev_err_probe(dev, ret, "unsupported CLDMA address mask\n");

	ret = md1_map(pdev, md);
	if (ret)
		return dev_err_probe(dev, ret, "cannot map controller registers\n");
	md->vmodem = devm_regulator_get_optional(dev, "vmodem");
	if (IS_ERR(md->vmodem))
		return dev_err_probe(dev, PTR_ERR(md->vmodem), "no modem supply\n");

	ret = md1_supply_map(md);
	if (ret)
		return dev_err_probe(dev, ret, "cannot inspect modem supply requests\n");

	md->clks[0].id = "cldma";
	md->clks[1].id = "ccif1-ap";
	md->clks[2].id = "ccif1-md";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(md->clks), md->clks);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get interface clocks\n");

	md->resets[0].id = "ccif";
	md->resets[1].id = "cldma-ao";
	md->resets[2].id = "cldma-pd";
	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(md->resets), md->resets);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get interface resets\n");

	if (!md1_isolated(md))
		return dev_err_probe(dev, -EBUSY, "modem is not isolated\n");
	ret = md1_attach(md);
	if (ret)
		return dev_err_probe(dev, ret, "cannot attach modem domain\n");

	md->engine.irq = platform_get_irq_byname(pdev, "cldma");
	if (md->engine.irq < 0)
		return md->engine.irq;
	init_completion(&md->engine.event);
	ret = devm_request_irq(dev, md->engine.irq, md1_cldma_irq, IRQF_NO_AUTOEN,
			       "mt6763-cldma", &md->engine);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request CLDMA interrupt\n");

	md->wdt_irq = platform_get_irq_byname(pdev, "wdt");
	if (md->wdt_irq < 0)
		return md->wdt_irq;
	init_completion(&md->wdt_event);
	ret = devm_request_irq(dev, md->wdt_irq, md1_wdt_irq, IRQF_NO_AUTOEN,
			       "mt6763-md1-wdt", md);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request modem watchdog interrupt\n");

	ret = md1_peer_init(md);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register modem peer wakeup source\n");

	md->rfkill = rfkill_alloc("mt6763-md1", dev, RFKILL_TYPE_WWAN, &md1_rfkill_ops, md);
	if (!md->rfkill)
		return -ENOMEM;
	ret = rfkill_register(md->rfkill);
	if (ret) {
		rfkill_destroy(md->rfkill);
		return dev_err_probe(dev, ret, "cannot register WWAN switch\n");
	}

	md->pm.notifier_call = md1_pm_notify;
	ret = register_pm_notifier(&md->pm);
	if (ret) {
		rfkill_unregister(md->rfkill);
		rfkill_destroy(md->rfkill);
		return ret;
	}

	ret = md1_control_register(md);
	if (ret) {
		unregister_pm_notifier(&md->pm);
		rfkill_unregister(md->rfkill);
		rfkill_destroy(md->rfkill);
		return dev_err_probe(dev, ret, "cannot register modem control\n");
	}

	platform_set_drvdata(pdev, md);
	md->debugfs = debugfs_create_dir("mt6763-md1", NULL);
	debugfs_create_file("status", 0400, md->debugfs, md, &md1_status_fops);
	debugfs_create_file("telemetry", 0400, md->debugfs, &md->telemetry, &md1_telemetry_fops);
	debugfs_create_file("request", 0200, md->debugfs, md, &md1_request_fops);
	debugfs_create_file("radio", 0200, md->debugfs, md, &md1_radio_fops);
	debugfs_create_file("ims", 0400, md->debugfs, &md->ims, &md1_ims_fops);
	debugfs_create_file("ims_usim_ready", 0200, md->debugfs, &md->ims, &md1_ims_ready_fops);
	debugfs_create_file("ims_get_version", 0200, md->debugfs, &md->ims,
			    &md1_imsm_version_fops);
	debugfs_create_file("ims_activate", 0200, md->debugfs, &md->ims,
			    &md1_imsm_activate_fops);
	debugfs_create_file("speech", 0400, md->debugfs, &md->speech, &md1_speech_fops);
	debugfs_create_file("speech_config", 0200, md->debugfs, &md->speech,
			    &md1_speech_config_fops);
	debugfs_create_file("speech_mute", 0200, md->debugfs, &md->speech,
			    &md1_speech_mute_fops);
	debugfs_create_file("speech_dl_mute", 0200, md->debugfs, &md->speech,
			    &md1_speech_dl_mute_fops);
	debugfs_create_file("speech_attenuation", 0200, md->debugfs, &md->speech,
			    &md1_speech_attenuation_fops);
	debugfs_create_file("speech_ul_gain", 0200, md->debugfs, &md->speech,
			    &md1_speech_ul_gain_fops);
	debugfs_create_file("session", 0200, md->debugfs, md, &md1_session_fops);
	debugfs_create_file("cancel_prepare", 0200, md->debugfs, md, &md1_cancel_fops);
	debugfs_create_file("standby", 0400, md->debugfs, md, &md1_standby_fops);
	debugfs_create_file("peer", 0400, md->debugfs, md, &md1_peer_fops);
	debugfs_create_file("disk_boot", 0200, md->debugfs, md, &md1_disk_boot_fops);
	return 0;
}

static void mt6763_md1_remove(struct platform_device *pdev)
{
	struct mt6763_md1 *md = platform_get_drvdata(pdev);

	WRITE_ONCE(md->blocked, true);
	debugfs_remove_recursive(md->debugfs);
	md1_control_unregister(md);
	unregister_pm_notifier(&md->pm);
	rfkill_unregister(md->rfkill);
	rfkill_destroy(md->rfkill);
}

static const struct md1_soc_data mt6763_md1_data = {
	.manufacturer = "MediaTek",
	.product = "MT6293",
};

static const struct of_device_id mt6763_md1_match[] = {
	{ .compatible = "mediatek,mt6763-md1", .data = &mt6763_md1_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_md1_match);

static struct platform_driver mt6763_md1_driver = {
	.probe = mt6763_md1_probe,
	.remove = mt6763_md1_remove,
	.driver = {
		.name = "mt6763-md1",
		.dev_groups = md1_groups,
		.pm = pm_sleep_ptr(&md1_pm_ops),
		.suppress_bind_attrs = true,
		.of_match_table = mt6763_md1_match,
	},
};
module_platform_driver(mt6763_md1_driver);

MODULE_DESCRIPTION("MediaTek MT6763 modem controller");
MODULE_LICENSE("GPL");

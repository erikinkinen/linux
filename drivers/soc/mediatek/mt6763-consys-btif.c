// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 BTIF, WMT and multiplexed STP radio ports */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/crc16.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device/driver.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/serial_reg.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "mt6763-consys.h"

/* UART-like byte FIFOs sit on a 32-bit bus. */
#define BTIF_DATA			0x00
#define BTIF_IER			0x04
#define BTIF_FIFO_CTRL			0x08
#define BTIF_FAKE_LCR			0x0c
#define BTIF_LSR			0x14
#define BTIF_DMA_EN			0x4c
#define BTIF_DMA_RX			BIT(0)
#define BTIF_DMA_TX			BIT(1)
#define BTIF_DMA_AUTO_RESET		BIT(2)
#define BTIF_TRIG			0x60
#define BTIF_TX_THRESHOLD		GENMASK(3, 0)
#define BTIF_RX_THRESHOLD		GENMASK(6, 4)
#define BTIF_HANDSHAKE			0x6c
#define BTIF_NEW_HANDSHAKE		BIT(0)

#define STP_PREFIX			0x80
#define STP_BT_CHANNEL			0
#define STP_FM_CHANNEL			1
#define STP_GNSS_CHANNEL		2
#define STP_WMT_CHANNEL			4
#define STP_RX_DEPTH			8
#define STP_IRQ_BUDGET			32
#define STP_IRQ_SLICE_MS		8
#define STP_IRQ_FRAME_MS		500
#define STP_BOOT_BUDGET			8
#define STP_LIVE_BUDGET			64
#define WMT_TIMEOUT_MS			2000
#define WMT_COMMAND			1
#define WMT_EVENT			2
#define WMT_FUNCTION			6
#define WMT_RF_CALIBRATION		0x14
#define WMT_COEX_EVENT			0x16
#define WMT_REGISTER			8
#define WMT_READ			2
#define WMT_HARDWARE_VERSION		0x80000000
#define WMT_FIRMWARE_VERSION		0x80000004
#define WMT_HARDWARE_CODE		0x80000008
#define WMT_GNSS_SYNC			0x80050078
#define WMT_GNSS_SYNC_MASK		GENMASK(30, 28)

struct mt6763_stp_packet {
	size_t len;
	u8 data[];
};

enum mt6763_fm_rx_state {
	FM_RX_IDLE,
	FM_RX_WAIT_ACK,
	FM_RX_READY,
};

struct mt6763_stp_port {
	struct mt6763_btif *btif;
	struct platform_device *child;
	struct gpio_desc *lna;
	u8 type;
	bool online;
	bool starting;
	bool gap;
	void *ctx;
	void (*receive)(void *ctx, const u8 *data, size_t len);
	/* Keep room for a loss marker even at the packet limit. */
	DECLARE_KFIFO(queue, struct mt6763_stp_packet *, STP_RX_DEPTH * 2);
	struct work_struct work;
};

struct mt6763_btif {
	void __iomem *base;
	struct device *dev;
	struct clk *clk;
	const struct firmware *fw[2];
	u32 dma;
	u32 trig;
	u32 handshake;
	bool active;
	u8 ack;
	u8 txseq;
	bool full;
	bool pending;
	enum mt6763_fm_rx_state fm_rx;
	int irq;
	struct completion acked;
	struct mutex lock; /* Serializes STP sequence numbers and FIFO access. */
	struct mutex session; /* Serializes port changes and complete TX attempts. */
	struct device *parent;
	struct mt6763_stp_port ports[STP_GNSS_CHANNEL + 1];
	unsigned int users;
	bool irq_enabled;
	bool failed;
	u8 *rx;
};

/*
 * Boot and firmware download are serialized by the runtime PM callbacks.
 * One packet can be outstanding. Only the sequenced HCI channel can
 * be retried after a lost acknowledgment.
 */
static int mt6763_btif_write(struct mt6763_btif *btif, const u8 *p, size_t n)
{
	void __iomem *base = btif->base;
	u32 lsr;
	int ret;

	/*
	 * BTIF can lose bytes in a burst after deep sleep, even if the
	 * FIFO was empty before the burst. Wait for the transmitter to
	 * drain between bytes. A lost ROM command cannot be replayed.
	 */
	while (n--) {
		ret = readl_poll_timeout_atomic(base + BTIF_LSR, lsr,
					       lsr & UART_LSR_TEMT, 1, 1000);
		if (ret)
			return ret;

		writeb(*p++, base + BTIF_DATA);
	}

	return 0;
}

static int mt6763_btif_read(struct mt6763_btif *btif, u8 *p, size_t n, ktime_t deadline)
{
	void __iomem *base = btif->base;
	int ret;
	u32 lsr;

	for (size_t i = 0; i < n; i++) {
		s64 left = ktime_us_delta(deadline, ktime_get());
		s64 timeout_us = 10000;

		if (left <= 0)
			return -ETIMEDOUT;
		/* Only polling WMT with the IRQ drained can wait for a reply. */
		if ((!i && !btif->irq_enabled) || left < timeout_us)
			timeout_us = left;

		ret = readl_poll_timeout(base + BTIF_LSR, lsr,
					 lsr & UART_LSR_DR, 10, timeout_us);
		if (ret)
			return ret;

		p[i] = readb(base + BTIF_DATA);
	}

	return 0;
}

#define STP_SEQ			GENMASK(5, 3)
#define STP_ACK			GENMASK(2, 0)
#define STP_TYPE		GENMASK(6, 4)
#define STP_LEN_HI		GENMASK(3, 0)

static u8 mt6763_stp_sum(const u8 *hdr)
{
	return hdr[0] + hdr[1] + hdr[2];
}

static int mt6763_stp_send(struct mt6763_btif *btif, u8 type, const u8 *data, size_t len)
{
	u8 hdr[4] = { STP_PREFIX, FIELD_PREP(STP_TYPE, type) | (len >> 8), len };
	__le16 crc = 0;
	int ret;

	if (btif->full) {
		reinit_completion(&btif->acked);
		btif->pending = true;
		hdr[0] |= FIELD_PREP(STP_SEQ, btif->txseq) | btif->ack;
		hdr[3] = mt6763_stp_sum(hdr);
		crc = cpu_to_le16(crc16(0, data, len));
	}

	ret = mt6763_btif_write(btif, hdr, sizeof(hdr));
	if (ret)
		return ret;

	ret = mt6763_btif_write(btif, data, len);
	if (ret)
		return ret;

	return mt6763_btif_write(btif, (u8 *)&crc, sizeof(crc));
}

/* Return the number of payload bytes, or zero for a pure ACK or duplicate. */
static int mt6763_stp_recv(struct mt6763_btif *btif, u8 *type, ktime_t deadline)
{
	u8 hdr[4], ack[4] = {};
	bool duplicate;
	__le16 crc;
	size_t len;
	int ret;
	u8 seq;

	/* STP prefixes its retransmit window with four 0x7f bytes. */
	for (int i = 0; i < 16; i++) {
		ret = mt6763_btif_read(btif, hdr, 1, deadline);
		if (ret)
			return ret;
		if (hdr[0] != 0x7f && hdr[0] != 0x55)
			break;
	}
	ret = mt6763_btif_read(btif, hdr + 1, sizeof(hdr) - 1, deadline);
	if (ret)
		return ret;
	if ((hdr[0] & 0xc0) != STP_PREFIX ||
	    (btif->full && hdr[3] != mt6763_stp_sum(hdr)))
		return -EBADMSG;

	*type = FIELD_GET(STP_TYPE, hdr[1]);
	len = FIELD_GET(STP_LEN_HI, hdr[1]) << 8 | hdr[2];
	if (len) {
		ret = mt6763_btif_read(btif, btif->rx, len, deadline);
		if (ret)
			return ret;
		ret = mt6763_btif_read(btif, (u8 *)&crc, sizeof(crc), deadline);
		if (ret)
			return ret;
		if (!btif->full)
			return len;
		if (le16_to_cpu(crc) != crc16(0, btif->rx, len))
			return -EBADMSG;
	}

	if (btif->pending && FIELD_GET(STP_ACK, hdr[0]) == btif->txseq) {
		btif->txseq = (btif->txseq + 1) & 7;
		btif->pending = false;
		/* The first FM reply may carry the ACK for its command. */
		if (btif->fm_rx == FM_RX_WAIT_ACK)
			btif->fm_rx = FM_RX_READY;
		complete(&btif->acked);
	}
	if (!len)
		return 0;

	seq = FIELD_GET(STP_SEQ, hdr[0]);
	/* Ack only a contiguous prefix. The peer will resend a missing frame. */
	duplicate = seq != ((btif->ack + 1) & 7);
	ack[0] = STP_PREFIX | (duplicate ? btif->ack : seq);
	ack[3] = mt6763_stp_sum(ack);
	ret = mt6763_btif_write(btif, ack, sizeof(ack));
	if (ret)
		return ret;

	/* If the ACK stalls, the undelivered frame must remain replayable. */
	if (duplicate)
		return 0;
	btif->ack = seq;
	return len;
}

static void mt6763_stp_rx_work(struct work_struct *work)
{
	struct mt6763_stp_port *port = container_of(work, struct mt6763_stp_port, work);
	struct mt6763_stp_packet *pkt;

	while (kfifo_get(&port->queue, &pkt)) {
		if (!pkt) {
			port->receive(port->ctx, NULL, 0);
			continue;
		}
		port->receive(port->ctx, pkt->data, pkt->len);
		kfree(pkt);
	}
}

/* A reader may be waiting for the last packet of a reply. */
static void mt6763_stp_gap(struct mt6763_stp_port *port)
{
	if (port->gap)
		return;

	port->gap = true;
	kfifo_put(&port->queue, NULL);
	if (port->online)
		schedule_work(&port->work);
}

/* Hold the session mutex and either drain the IRQ or hold the FIFO lock. */
static void mt6763_btif_fail(struct mt6763_btif *btif)
{
	if (btif->failed)
		return;

	/* All clients lose the stream, even on another port's timeout. */
	btif->failed = true;
	for (int i = 0; i < ARRAY_SIZE(btif->ports); i++)
		if (btif->ports[i].online)
			mt6763_stp_gap(&btif->ports[i]);
}

/*
 * There is one producer, either the threaded IRQ or the polling WMT
 * transaction with the IRQ drained. Never let a slow reader stall ACKs.
 */
static void mt6763_stp_dispatch(struct mt6763_btif *btif, u8 type, size_t len)
{
	struct mt6763_stp_packet *pkt;
	struct mt6763_stp_port *port;

	if (btif->failed || type >= ARRAY_SIZE(btif->ports))
		return;

	port = &btif->ports[type];
	if (!port->online && !port->starting)
		return;

	/*
	 * FM has no unsolicited events enabled. Data already in the FIFO
	 * before the first command must never reach its reply parser.
	 */
	if (type == STP_FM_CHANNEL && btif->fm_rx != FM_RX_READY)
		return;

	/* Preserve direct H4 stream delivery without an allocation or drop. */
	if (type == STP_BT_CHANNEL) {
		port->receive(port->ctx, btif->rx, len);
		return;
	}

	if (kfifo_len(&port->queue) >= STP_RX_DEPTH)
		goto drop;
	pkt = kmalloc(struct_size(pkt, data, len), GFP_KERNEL);
	if (!pkt)
		goto drop;

	pkt->len = len;
	memcpy(pkt->data, btif->rx, len);
	port->gap = false;
	kfifo_put(&port->queue, pkt);
	if (port->online)
		schedule_work(&port->work);
	return;

drop:
	dev_warn_ratelimited(btif->dev, "STP channel %u RX overrun\n", type);
	mt6763_stp_gap(port);
}

static int mt6763_wmt_cmd(struct mt6763_btif *btif, const u8 *cmd, size_t n,
			  u8 *evt, size_t len)
{
	ktime_t deadline = ktime_add_ms(ktime_get(), WMT_TIMEOUT_MS);
	int budget = STP_BOOT_BUDGET;
	int ret;
	u8 type;

	/* The first receiver may stream before its function event adds a user. */
	if (btif->users || cmd[1] == WMT_FUNCTION)
		budget = STP_LIVE_BUDGET;

	ret = mt6763_stp_send(btif, STP_WMT_CHANNEL, cmd, n);
	if (ret)
		return ret;

	/* The peer may acknowledge a command separately before its event. */
	for (int i = 0; i < budget; i++) {
		ret = mt6763_stp_recv(btif, &type, deadline);
		if (ret < 0) {
			dev_dbg(btif->dev, "WMT opcode %#x receive %d pending %d: %d\n",
				cmd[1], i, btif->pending, ret);
			return ret;
		}
		if (!ret)
			continue;
		if (type < ARRAY_SIZE(btif->ports)) {
			mt6763_stp_dispatch(btif, type, ret);
			continue;
		}

		/* Unsolicited coexistence reports can precede a function reply. */
		if (type == STP_WMT_CHANNEL && ret >= 5 &&
		    btif->rx[0] == WMT_EVENT && btif->rx[1] == WMT_COEX_EVENT &&
		    get_unaligned_le16(btif->rx + 2) == ret - 4)
			continue;

		/* Calibration replies may append the per-radio calibration data. */
		if (type != STP_WMT_CHANNEL || btif->pending || ret < len ||
		    (ret != len && cmd[1] != WMT_RF_CALIBRATION))
			return -EPROTO;

		memcpy(evt, btif->rx, len);
		if (evt[0] != WMT_EVENT || evt[1] != cmd[1] ||
		    get_unaligned_le16(evt + 2) != ret - 4)
			return -EPROTO;
		return evt[4] ? -EREMOTEIO : 0;
	}

	return -ETIMEDOUT;
}

static int mt6763_wmt_reg(struct mt6763_btif *btif, u32 addr, u32 val, u32 mask, u16 *read)
{
	u8 cmd[20] = { WMT_COMMAND, WMT_REGISTER, 16, 0, read ? WMT_READ : 1, 1, 0, 1 };
	u8 evt[16];
	int ret;

	put_unaligned_le32(addr, cmd + 8);
	put_unaligned_le32(val, cmd + 12);
	put_unaligned_le32(mask, cmd + 16);
	ret = mt6763_wmt_cmd(btif, cmd, sizeof(cmd), evt, read ? 16 : 8);
	if (ret)
		return ret;

	if (evt[7] != 1)
		return -EPROTO;

	if (read) {
		if (get_unaligned_le32(evt + 8) != addr)
			return -EPROTO;
		*read = get_unaligned_le16(evt + 12);
	}

	return 0;
}

static int mt6763_wmt_read16(struct mt6763_btif *btif, u32 addr, u16 *val)
{
	return mt6763_wmt_reg(btif, addr, 0, U16_MAX, val);
}

static int mt6763_wmt_full_mode(struct mt6763_btif *btif)
{
	static const u8 query[] = { WMT_COMMAND, 4, 1, 0, 4 };
	static const u8 set[] = { WMT_COMMAND, 4, 5, 0, 3, 0xdb, 0x0e, 0x68, 0x01 };
	u8 evt[10];
	int ret;

	ret = mt6763_wmt_cmd(btif, query, sizeof(query), evt, sizeof(evt));
	if (ret)
		return ret;
	if (evt[5] != 4 || get_unaligned_le32(evt + 6) != 0x11)
		return -EPROTO;

	ret = mt6763_wmt_cmd(btif, set, sizeof(set), evt, 6);
	if (ret)
		return ret;
	if (evt[5] != 3)
		return -EPROTO;

	btif->full = true;
	btif->ack = 7;
	btif->txseq = 0;
	usleep_range(10000, 11000);
	ret = mt6763_wmt_cmd(btif, query, sizeof(query), evt, sizeof(evt));
	if (ret)
		return ret;

	if (evt[5] != 4 || memcmp(evt + 6, set + 5, 4))
		return -EPROTO;

	return 0;
}

#define MT6763_ILM_PATCH	"mediatek/mt6763/ROMv2_lm_patch_1_1_hdr.bin"
#define MT6763_DLM_PATCH	"mediatek/mt6763/ROMv2_lm_patch_1_0_hdr.bin"
#define WMT_PATCH_OFFSET	28
#define WMT_PATCH_BLOCK		1000

/*
 * Both images must belong to this ROM and build. The low byte of
 * the destination is replaced by the file count and download index.
 * Never use firmware-supplied values as arbitrary register addresses.
 */
static int mt6763_wmt_validate(const struct firmware *fw,
			      const struct mt6763_wmt_id *id, int index)
{
	const u8 *p = fw->data;
	u32 target = index ? 0x00060022 : 0xf00a0021;

	if (fw->size <= WMT_PATCH_OFFSET || fw->size > SZ_512K ||
	    memcmp(p + 16, "ALPS", 4) || get_unaligned_be16(p + 20) != id->hw ||
	    get_unaligned_be16(p + 22) != id->fw ||
	    get_unaligned_le32(p + 24) != target)
		return -EINVAL;

	return 0;
}

static int mt6763_wmt_patch(struct mt6763_btif *btif, const struct firmware *fw)
{
	static const u8 reset[] = { WMT_COMMAND, 7, 1, 0, 4 };
	const u8 *data = fw->data + WMT_PATCH_OFFSET;
	size_t left = fw->size - WMT_PATCH_OFFSET;
	u32 addr = get_unaligned_le32(fw->data + 24) & GENMASK(31, 8);
	u8 cmd[WMT_PATCH_BLOCK + 5] = { WMT_COMMAND, 1 };
	u8 evt[5];
	int ret;

	ret = mt6763_wmt_reg(btif, 0x02090240, 0, U32_MAX, NULL);
	if (ret)
		return ret;
	ret = mt6763_wmt_reg(btif, 0x020904c8, addr, U32_MAX, NULL);
	if (ret)
		return ret;

	while (left) {
		size_t len = min_t(size_t, left, WMT_PATCH_BLOCK);

		put_unaligned_le16(len + 1, cmd + 2);
		/* WMT fragment type: first, intermediate or last. */
		cmd[4] = left == len ? 3 : data == fw->data + WMT_PATCH_OFFSET ? 1 : 2;
		memcpy(cmd + 5, data, len);
		ret = mt6763_wmt_cmd(btif, cmd, len + 5, evt, sizeof(evt));
		if (ret) {
			dev_err(btif->dev, "patch %#x, %zu bytes left: %d\n", addr, left, ret);
			return ret;
		}

		data += len;
		left -= len;
		cond_resched();
	}

	return mt6763_wmt_cmd(btif, reset, sizeof(reset), evt, sizeof(evt));
}

static void mt6763_wmt_release(void *data)
{
	struct mt6763_btif *btif = data;

	for (int i = 0; i < ARRAY_SIZE(btif->fw); i++) {
		release_firmware(btif->fw[i]);
		btif->fw[i] = NULL;
	}
}

/* Cache both patches so runtime resume never depends on filesystem I/O. */
int mt6763_btif_load(struct mt6763_btif *btif, struct device *dev)
{
	static const char * const files[] = { MT6763_ILM_PATCH, MT6763_DLM_PATCH };
	int ret;

	btif->parent = dev;
	ret = devm_add_action_or_reset(dev, mt6763_wmt_release, btif);
	if (ret)
		return ret;

	for (int i = 0; i < ARRAY_SIZE(files); i++) {
		ret = request_firmware_direct(&btif->fw[i], files[i], dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to get %s\n", files[i]);
	}

	return 0;
}

static int mt6763_wmt_download(struct mt6763_btif *btif, const struct mt6763_wmt_id *id)
{
	static const u32 masks[] = { GENMASK(11, 8), GENMASK(7, 4), BIT(3) };
	static const u8 loop[] = { WMT_COMMAND, 2, 5, 0, 7, 0xa5, 0x69, 0x5a, 0x96 };
	u8 evt[sizeof(loop)];
	int ret;

	if (id->chip != 0x0690 || id->hw != 0x8a00 || id->fw != 0x8a00)
		return -ENODEV;

	for (int i = 0; i < ARRAY_SIZE(btif->fw); i++) {
		ret = mt6763_wmt_validate(btif->fw[i], id, i);
		if (ret)
			return ret;
	}

	if (memcmp(btif->fw[0]->data, btif->fw[1]->data, 16))
		return -EINVAL;

	/* Power the DLM banks before copying code into the two SRAMs. */
	for (int i = 0; i < ARRAY_SIZE(masks); i++) {
		ret = mt6763_wmt_reg(btif, 0x80100060, 0, masks[i], NULL);
		if (ret)
			return ret;
	}

	/* Run the MCU at 138.67 MHz during the patch transfer. */
	ret = mt6763_wmt_reg(btif, 0x80000334, BIT(16), U32_MAX, NULL);
	if (ret)
		return ret;
	ret = mt6763_wmt_reg(btif, 0x8000010c, 0x844d59, U32_MAX, NULL);
	if (ret)
		return ret;

	for (int i = 0; i < ARRAY_SIZE(btif->fw); i++) {
		ret = mt6763_wmt_patch(btif, btif->fw[i]);
		if (ret)
			return ret;
		dev_dbg(btif->dev, "patch %d applied (%zu bytes)\n", i + 1,
			 btif->fw[i]->size - WMT_PATCH_OFFSET);
	}

	ret = mt6763_wmt_reg(btif, 0x8000010c, 0x844d00, U32_MAX, NULL);
	if (ret)
		return ret;
	ret = mt6763_wmt_reg(btif, 0x80000334, 0, U32_MAX, NULL);
	if (ret)
		return ret;

	ret = mt6763_wmt_cmd(btif, loop, sizeof(loop), evt, sizeof(evt));
	if (!ret && memcmp(loop + 5, evt + 5, sizeof(loop) - 5))
		ret = -EIO;
	return ret;
}

int mt6763_wmt_calibrate(struct mt6763_btif *btif)
{
	static const u8 chip[] = { WMT_COMMAND, 2, 5, 0, 0x11, 0x63, 0x67, 0, 0 };
	static const u8 rf[] = { WMT_COMMAND, WMT_RF_CALIBRATION, 1, 0, 1 };
	static const u8 xo[] = { WMT_COMMAND, 0x0a, 2, 0, 8, 3 };
	u8 evt[6];
	int ret;

	ret = mt6763_wmt_cmd(btif, chip, sizeof(chip), evt, 5);
	if (ret)
		return ret;
	ret = mt6763_wmt_cmd(btif, rf, sizeof(rf), evt, sizeof(evt));
	if (ret)
		return ret;
	if (evt[5] != 1)
		return -EPROTO;

	return mt6763_wmt_cmd(btif, xo, sizeof(xo), evt, 5);
}

MODULE_FIRMWARE(MT6763_ILM_PATCH);
MODULE_FIRMWARE(MT6763_DLM_PATCH);

int mt6763_btif_identify(struct mt6763_btif *btif, struct mt6763_wmt_id *id)
{
	void __iomem *base = btif->base;
	u32 dma;
	int ret;

	ret = clk_prepare_enable(btif->clk);
	if (ret)
		return ret;

	dma = readl(base + BTIF_DMA_EN);
	if ((dma & (BTIF_DMA_RX | BTIF_DMA_TX)) || readl(base + BTIF_IER)) {
		ret = -EBUSY;
		goto disable;
	}

	btif->dma = dma;
	btif->handshake = readl(base + BTIF_HANDSHAKE);
	btif->trig = readl(base + BTIF_TRIG);
	writel(0, base + BTIF_FAKE_LCR);
	writel(btif->handshake | BTIF_NEW_HANDSHAKE, base + BTIF_HANDSHAKE);
	writel(UART_FCR_CLEAR_RCVR, base + BTIF_FIFO_CTRL);
	writel(0, base + BTIF_FIFO_CTRL);
	writel(UART_FCR_CLEAR_XMIT, base + BTIF_FIFO_CTRL);
	writel(0, base + BTIF_FIFO_CTRL);
	writel(FIELD_PREP(BTIF_TX_THRESHOLD, 8) | FIELD_PREP(BTIF_RX_THRESHOLD, 1),
	       base + BTIF_TRIG);
	writel(dma | BTIF_DMA_AUTO_RESET, base + BTIF_DMA_EN);

	btif->pending = false;
	btif->failed = false;
	btif->full = false;
	ret = mt6763_wmt_read16(btif, WMT_HARDWARE_CODE, &id->chip);
	if (!ret)
		ret = mt6763_wmt_read16(btif, WMT_HARDWARE_VERSION, &id->hw);
	if (!ret)
		ret = mt6763_wmt_read16(btif, WMT_FIRMWARE_VERSION, &id->fw);

	if (!ret)
		ret = mt6763_wmt_full_mode(btif);

	if (!ret)
		ret = mt6763_wmt_download(btif, id);

	btif->active = true;
	if (ret)
		mt6763_btif_stop(btif);

	return ret;

disable:
	clk_disable_unprepare(btif->clk);
	return ret;
}

void mt6763_btif_stop(struct mt6763_btif *btif)
{
	if (!btif->active)
		return;

	writel(btif->dma, btif->base + BTIF_DMA_EN);
	writel(btif->trig, btif->base + BTIF_TRIG);
	writel(btif->handshake, btif->base + BTIF_HANDSHAKE);
	clk_disable_unprepare(btif->clk);
	btif->active = false;
}

bool mt6763_btif_idle(struct mt6763_btif *btif)
{
	guard(mutex)(&btif->session);
	return !btif->users && !btif->pending && !btif->failed;
}

bool mt6763_btif_failed(struct mt6763_btif *btif)
{
	guard(mutex)(&btif->session);
	return btif->failed;
}

void mt6763_btif_invalidate(struct mt6763_btif *btif)
{
	guard(mutex)(&btif->session);
	guard(mutex)(&btif->lock);
	mt6763_btif_fail(btif);
}

struct mt6763_btif *mt6763_btif_get(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,btif", 0);
	struct device *supplier __free(put_device) = NULL;

	if (!np || !of_device_is_available(np))
		return ERR_PTR(-ENODEV);

	supplier = driver_find_device_by_of_node(&mt6763_btif_driver.driver, np);
	if (!supplier || !dev_get_drvdata(supplier))
		return ERR_PTR(-EPROBE_DEFER);

	if (!device_link_add(dev, supplier, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-EINVAL);

	return dev_get_drvdata(supplier);
}

static irqreturn_t mt6763_btif_irq(int irq, void *arg)
{
	struct mt6763_btif *btif = arg;
	ktime_t yield_at;
	int ret;
	u8 type;

	guard(mutex)(&btif->lock);
	yield_at = ktime_add_ms(ktime_get(), STP_IRQ_SLICE_MS);
	for (int i = 0; i < STP_IRQ_BUDGET && (readl(btif->base + BTIF_LSR) & UART_LSR_DR); i++) {
		/*
		 * A maximum frame needs 356 ms at 115200 baud. Give each
		 * frame its own deadline so a slow stream cannot keep TX
		 * and disable_irq() waiting for 10 ms per byte.
		 */
		ktime_t deadline = ktime_add_ms(ktime_get(), STP_IRQ_FRAME_MS);

		ret = mt6763_stp_recv(btif, &type, deadline);
		if (ret < 0) {
			dev_err_ratelimited(btif->dev, "STP receive error: %d\n", ret);
			break;
		}
		if (ret)
			mt6763_stp_dispatch(btif, type, ret);
		/* Yield at a frame boundary. Pending data retriggers the level IRQ. */
		if (!ktime_before(ktime_get(), yield_at))
			break;
	}

	return IRQ_HANDLED;
}

static void mt6763_btif_pause(struct mt6763_btif *btif)
{
	if (!btif->irq_enabled)
		return;

	writel(0, btif->base + BTIF_IER);
	disable_irq(btif->irq);
	btif->irq_enabled = false;
}

static void mt6763_btif_restart(struct mt6763_btif *btif)
{
	if (!btif->users)
		return;

	btif->irq_enabled = true;
	enable_irq(btif->irq);
	writel(UART_IER_RDI, btif->base + BTIF_IER);
}

static bool mt6763_stp_purge(struct mt6763_stp_port *port)
{
	struct mt6763_stp_packet *pkt;
	bool lost = false;

	while (kfifo_get(&port->queue, &pkt)) {
		if (!pkt)
			lost = true;
		kfree(pkt);
	}
	port->gap = false;

	return lost;
}

static void mt6763_stp_lna_off(struct mt6763_stp_port *port)
{
	if (port->lna && gpiod_set_value_cansleep(port->lna, 0))
		dev_warn(port->btif->dev, "STP channel %u LNA disable failed\n", port->type);
}

/* FM and GNSS each hold one vote on the same VCN28 supply. */
static int mt6763_stp_power_get(struct mt6763_stp_port *port)
{
	int ret;

	if (port->type == STP_BT_CHANNEL)
		return 0;
	if (!port->lna)
		return -ENODEV;

	if (port->type == STP_FM_CHANNEL) {
		ret = gpiod_set_value_cansleep(port->lna, 1);
		if (ret)
			return ret;
	}

	ret = mt6763_vcn28_get(port->btif->parent);
	if (ret)
		mt6763_stp_lna_off(port);

	return ret;
}

static void mt6763_stp_power_put(struct mt6763_stp_port *port)
{
	if (port->lna)
		mt6763_vcn28_put(port->btif->parent);
}

/* The boot path has already verified the MT6763 connectivity ID (0x0690). */
static int mt6763_gnss_sync(struct mt6763_btif *btif, bool on)
{
	int ret;

	ret = mt6763_wmt_reg(btif, WMT_GNSS_SYNC, on ? BIT(28) : BIT(30) | BIT(28),
			     WMT_GNSS_SYNC_MASK, NULL);
	if (ret)
		mt6763_btif_fail(btif);
	return ret;
}

/* No transaction IDs in function events. Never reuse an ambiguous reply. */
static int mt6763_btif_function(struct mt6763_stp_port *port, bool on)
{
	struct mt6763_btif *btif = port->btif;
	u8 cmd[] = { WMT_COMMAND, WMT_FUNCTION, 2, 0, port->type, on };
	u8 evt[5];
	int ret = 0;

	if (port->type == STP_FM_CHANNEL)
		btif->fm_rx = FM_RX_IDLE;

	if (btif->failed || btif->pending)
		ret = -EHOSTDOWN;
	else if (port->type == STP_GNSS_CHANNEL)
		ret = mt6763_gnss_sync(btif, on);

	if (!on)
		mt6763_stp_lna_off(port);
	if (ret)
		return ret;

	if (on && port->type == STP_GNSS_CHANNEL) {
		ret = gpiod_set_value_cansleep(port->lna, 1);
		if (ret) {
			mt6763_gnss_sync(btif, false);
			return ret;
		}
	}

	/* GNSS can start streaming just before its function event. */
	port->starting = on && port->type == STP_GNSS_CHANNEL;
	ret = mt6763_wmt_cmd(btif, cmd, sizeof(cmd), evt, sizeof(evt));
	port->starting = false;
	if (ret == -EREMOTEIO && on) {
		/* A well-formed negative response leaves the shared bus usable. */
		if (port->type == STP_GNSS_CHANNEL)
			mt6763_gnss_sync(btif, false);
	} else if (ret) {
		mt6763_btif_fail(btif);
	}
	return ret;
}

static int mt6763_btif_open(struct mt6763_stp_port *port, void *ctx,
			    void (*receive)(void *ctx, const u8 *data, size_t len))
{
	struct mt6763_btif *btif = port->btif;
	int ret;

	guard(mutex)(&btif->session);
	if (!receive)
		return -EINVAL;
	if (port->online)
		return -EBUSY;

	ret = pm_runtime_resume_and_get(btif->parent);
	if (ret)
		return ret;

	if (btif->failed) {
		ret = -EHOSTDOWN;
		goto put_parent;
	}

	ret = mt6763_stp_power_get(port);
	if (ret)
		goto put_parent;

	mt6763_btif_pause(btif);
	ret = mt6763_btif_function(port, true);
	if (!ret) {
		port->ctx = ctx;
		port->receive = receive;
		port->online = true;
		btif->users++;
		if (!kfifo_is_empty(&port->queue))
			schedule_work(&port->work);
	}
	mt6763_btif_restart(btif);
	if (!ret)
		return 0;

	mt6763_stp_purge(port);
	mt6763_stp_lna_off(port);
	mt6763_stp_power_put(port);
put_parent:
	pm_runtime_put_sync_suspend(btif->parent);
	return ret;
}

static void mt6763_btif_close(struct mt6763_stp_port *port)
{
	struct mt6763_btif *btif = port->btif;
	bool lost;

	guard(mutex)(&btif->session);
	if (!port->online)
		return;

	mt6763_btif_pause(btif);
	port->online = false;
	if (mt6763_btif_function(port, false))
		dev_warn(btif->dev, "STP channel %u shutdown unconfirmed\n", port->type);
	btif->users--;
	mt6763_btif_restart(btif);

	cancel_work_sync(&port->work);
	lost = mt6763_stp_purge(port);
	/*
	 * GNSS closes its port for suspend while readers remain open.
	 * Report any pending loss without replaying old data on resume.
	 */
	if (lost && port->type == STP_GNSS_CHANNEL)
		port->receive(port->ctx, NULL, 0);
	port->receive = NULL;
	port->ctx = NULL;
	mt6763_stp_power_put(port);
	pm_runtime_put_sync_suspend(btif->parent);
}

static int mt6763_btif_send(struct mt6763_stp_port *port, const u8 *data, size_t len)
{
	struct mt6763_btif *btif = port->btif;
	static const u8 resync[] = { 0x7f, 0x7f, 0x7f, 0x7f };
	static const unsigned int ack_ms[] = { 8, 24, 64, 160, 350, 350, 350 };
	int ret;

	guard(mutex)(&btif->session);
	if (!port->online || btif->failed)
		return -EHOSTDOWN;
	if (!len || len >= SZ_4K)
		return -EMSGSIZE;
	if (!data)
		return -EINVAL;

	/*
	 * One outstanding packet stalls all ACL traffic until its ACK arrives.
	 * Retry promptly on an isolated loss, then back off for a slow peer.
	 * Only sequenced Bluetooth traffic can be retried, never a WMT command.
	 */
	for (unsigned int attempt = 0; attempt < ARRAY_SIZE(ack_ms); attempt++) {
		unsigned int timeout = port->type == STP_BT_CHANNEL ? ack_ms[attempt] : 350;

		scoped_guard(mutex, &btif->lock) {
			if (!attempt && btif->pending)
				return -EBUSY;

			if (attempt && !btif->pending)
				return 0;

			ret = attempt ? mt6763_btif_write(btif, resync, sizeof(resync)) : 0;
			if (!ret)
				ret = mt6763_stp_send(btif, port->type, data, len);
			if (!ret && port->type == STP_FM_CHANNEL && btif->fm_rx == FM_RX_IDLE)
				btif->fm_rx = FM_RX_WAIT_ACK;

			/* A FIFO stall leaves the same sequence outstanding. */
			if (ret && ret != -ETIMEDOUT)
				return ret;
			if (ret)
				dev_dbg_ratelimited(btif->dev, "STP FIFO stalled on attempt %u\n",
						    attempt + 1);
		}

		if (wait_for_completion_timeout(&btif->acked, msecs_to_jiffies(timeout)))
			return 0;
		if (port->type != STP_BT_CHANNEL)
			break;
	}

	/* An ACK can race the last timeout before we reacquire the lock. */
	guard(mutex)(&btif->lock);
	if (!btif->pending)
		return 0;
	if (port->type == STP_FM_CHANNEL)
		btif->fm_rx = FM_RX_IDLE;
	mt6763_btif_fail(btif);
	return -ETIMEDOUT;
}

void mt6763_btif_unregister_ports(struct mt6763_btif *btif)
{
	for (int i = ARRAY_SIZE(btif->ports) - 1; i >= 0; i--) {
		struct mt6763_stp_port *port = &btif->ports[i];

		if (port->child)
			platform_device_unregister(port->child);
		port->child = NULL;
		port->lna = NULL;
	}
}

int mt6763_btif_register_ports(struct mt6763_btif *btif)
{
	static const char * const names[] = {
		[STP_BT_CHANNEL] = "btmt6763",
		[STP_FM_CHANNEL] = "mt6763-fm",
		[STP_GNSS_CHANNEL] = "mt6763-gnss",
	};
	struct mt6763_stp_transport transport = {
		.open = mt6763_btif_open,
		.close = mt6763_btif_close,
		.send = mt6763_btif_send,
	};
	struct device *dev = btif->parent;
	struct platform_device *child;

	for (int i = STP_FM_CHANNEL; i <= STP_GNSS_CHANNEL; i++) {
		const char *id = i == STP_FM_CHANNEL ? "fm-lna" : "gnss-lna";
		struct gpio_desc *lna = devm_gpiod_get_optional(dev, id, GPIOD_OUT_LOW);

		if (IS_ERR(lna))
			return dev_err_probe(dev, PTR_ERR(lna), "failed to get %s GPIO\n", id);

		btif->ports[i].lna = lna;
	}

	for (int i = 0; i < ARRAY_SIZE(names); i++) {
		struct mt6763_stp_port *port = &btif->ports[i];

		/* Only expose receivers on boards that describe their LNAs. */
		if (i != STP_BT_CHANNEL && !port->lna)
			continue;
		transport.port = port;
		child = platform_device_register_data(dev, names[i], PLATFORM_DEVID_AUTO,
						      &transport, sizeof(transport));
		if (IS_ERR(child)) {
			mt6763_btif_unregister_ports(btif);
			return PTR_ERR(child);
		}
		port->child = child;
	}

	return 0;
}

static int mt6763_btif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_btif *btif;
	int ret;

	btif = devm_kzalloc(dev, sizeof(*btif), GFP_KERNEL);
	if (!btif)
		return -ENOMEM;

	btif->dev = dev;
	btif->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(btif->base))
		return PTR_ERR(btif->base);

	btif->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(btif->clk))
		return dev_err_probe(dev, PTR_ERR(btif->clk), "failed to get BTIF clock\n");

	btif->irq = platform_get_irq(pdev, 0);
	if (btif->irq < 0)
		return btif->irq;

	btif->rx = devm_kmalloc(dev, SZ_4K, GFP_KERNEL);
	if (!btif->rx)
		return -ENOMEM;

	mutex_init(&btif->lock);
	mutex_init(&btif->session);
	init_completion(&btif->acked);
	for (int i = 0; i < ARRAY_SIZE(btif->ports); i++) {
		struct mt6763_stp_port *port = &btif->ports[i];

		port->btif = btif;
		port->type = i;
		INIT_KFIFO(port->queue);
		INIT_WORK(&port->work, mt6763_stp_rx_work);
	}

	ret = devm_request_threaded_irq(dev, btif->irq, NULL, mt6763_btif_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), btif);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get BTIF IRQ\n");

	platform_set_drvdata(pdev, btif);

	return 0;
}

static const struct of_device_id mt6763_btif_of_match[] = {
	{ .compatible = "mediatek,mt6763-btif" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_btif_of_match);

struct platform_driver mt6763_btif_driver = {
	.probe = mt6763_btif_probe,
	.driver = {
		.name = "mt6763-btif",
		.of_match_table = mt6763_btif_of_match,
	},
};

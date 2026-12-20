// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 BTIF and mandatory STP management channel */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/crc16.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device/driver.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/serial_reg.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/unaligned.h>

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
#define STP_WMT_CHANNEL			4
#define WMT_COMMAND			1
#define WMT_EVENT			2
#define WMT_RF_CALIBRATION		0x14
#define WMT_COEX_EVENT			0x16
#define WMT_REGISTER			8
#define WMT_READ			2
#define WMT_HARDWARE_VERSION		0x80000000
#define WMT_FIRMWARE_VERSION		0x80000004
#define WMT_HARDWARE_CODE		0x80000008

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
	int irq;
	struct completion acked;
	struct mutex lock; /* Serializes STP sequence numbers and FIFO access. */
	void *ctx;
	void (*receive)(void *ctx, const u8 *data, size_t len);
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

static int mt6763_btif_read(struct mt6763_btif *btif, u8 *p, size_t n)
{
	void __iomem *base = btif->base;
	int ret;
	u32 lsr;

	for (size_t i = 0; i < n; i++) {
		ret = readl_poll_timeout(base + BTIF_LSR, lsr,
					 lsr & UART_LSR_DR, 10,
					 i || btif->receive ? 10000 : 2000000);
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
static int mt6763_stp_recv(struct mt6763_btif *btif, u8 *type)
{
	u8 hdr[4], ack[4] = {};
	bool duplicate;
	__le16 crc;
	size_t len;
	int ret;
	u8 seq;

	/* STP prefixes its retransmit window with four 0x7f bytes. */
	for (int i = 0; i < 16; i++) {
		ret = mt6763_btif_read(btif, hdr, 1);
		if (ret)
			return ret;
		if (hdr[0] != 0x7f && hdr[0] != 0x55)
			break;
	}
	ret = mt6763_btif_read(btif, hdr + 1, sizeof(hdr) - 1);
	if (ret)
		return ret;
	if ((hdr[0] & 0xc0) != STP_PREFIX ||
	    (btif->full && hdr[3] != mt6763_stp_sum(hdr)))
		return -EBADMSG;

	*type = FIELD_GET(STP_TYPE, hdr[1]);
	len = FIELD_GET(STP_LEN_HI, hdr[1]) << 8 | hdr[2];
	if (len) {
		ret = mt6763_btif_read(btif, btif->rx, len);
		if (ret)
			return ret;
		ret = mt6763_btif_read(btif, (u8 *)&crc, sizeof(crc));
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
		complete(&btif->acked);
	}
	if (!len)
		return 0;

	seq = FIELD_GET(STP_SEQ, hdr[0]);
	/* Ack only a contiguous prefix. The peer will resend a missing frame. */
	duplicate = seq != ((btif->ack + 1) & 7);
	if (!duplicate)
		btif->ack = seq;

	ack[0] = STP_PREFIX | btif->ack;
	ack[3] = mt6763_stp_sum(ack);
	ret = mt6763_btif_write(btif, ack, sizeof(ack));
	if (ret)
		return ret;

	return duplicate ? 0 : len;
}

static int mt6763_wmt_cmd(struct mt6763_btif *btif, const u8 *cmd, size_t n,
			  u8 *evt, size_t len)
{
	int ret;
	u8 type;

	ret = mt6763_stp_send(btif, STP_WMT_CHANNEL, cmd, n);
	if (ret)
		return ret;

	/* The peer may acknowledge a command separately before its event. */
	for (int i = 0; i < 8; i++) {
		ret = mt6763_stp_recv(btif, &type);
		if (ret < 0) {
			dev_dbg(btif->dev, "WMT opcode %#x receive %d pending %d: %d\n",
				cmd[1], i, btif->pending, ret);
			return ret;
		}
		if (!ret || type == STP_BT_CHANNEL)
			continue;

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
		    get_unaligned_le16(evt + 2) != ret - 4 || evt[4])
			return -EPROTO;

		return 0;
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
	int ret;
	u8 type;

	guard(mutex)(&btif->lock);
	while (readl(btif->base + BTIF_LSR) & UART_LSR_DR) {
		ret = mt6763_stp_recv(btif, &type);
		if (ret < 0) {
			dev_err_ratelimited(btif->dev, "STP receive error: %d\n", ret);
			break;
		}
		if (ret && type == STP_BT_CHANNEL)
			btif->receive(btif->ctx, btif->rx, ret);
	}

	return IRQ_HANDLED;
}

static int mt6763_btif_function(struct mt6763_btif *btif, bool on)
{
	u8 cmd[] = { WMT_COMMAND, 6, 2, 0, STP_BT_CHANNEL, on };
	u8 evt[5];

	return mt6763_wmt_cmd(btif, cmd, sizeof(cmd), evt, sizeof(evt));
}

static int mt6763_btif_open(struct mt6763_btif *btif, void *ctx,
			    void (*receive)(void *ctx, const u8 *data, size_t len))
{
	int ret;

	ret = mt6763_btif_function(btif, true);
	if (ret)
		return ret;

	btif->ctx = ctx;
	btif->receive = receive;
	enable_irq(btif->irq);
	writel(UART_IER_RDI, btif->base + BTIF_IER);

	return 0;
}

static void mt6763_btif_close(struct mt6763_btif *btif)
{
	writel(0, btif->base + BTIF_IER);
	disable_irq(btif->irq);
	btif->receive = NULL;
	btif->ctx = NULL;

	if (!btif->pending && mt6763_btif_function(btif, false))
		dev_warn(btif->dev, "Bluetooth shutdown failed\n");
}

static int mt6763_btif_send(struct mt6763_btif *btif, const u8 *data, size_t len)
{
	static const u8 resync[] = { 0x7f, 0x7f, 0x7f, 0x7f };
	static const unsigned int ack_ms[] = { 8, 24, 64, 160, 350, 350, 350 };
	int ret;

	if (!len || len >= SZ_4K)
		return -EMSGSIZE;

	/*
	 * One outstanding packet stalls all ACL traffic until its ACK arrives.
	 * Retry promptly on an isolated loss, then back off for a slow peer.
	 * Only sequenced Bluetooth traffic can be retried, never a WMT command.
	 */
	for (unsigned int attempt = 0; attempt < ARRAY_SIZE(ack_ms); attempt++) {
		scoped_guard(mutex, &btif->lock) {
			if (!attempt && btif->pending)
				return -EBUSY;

			if (attempt && !btif->pending)
				return 0;

			ret = attempt ? mt6763_btif_write(btif, resync, sizeof(resync)) : 0;
			if (!ret)
				ret = mt6763_stp_send(btif, STP_BT_CHANNEL, data, len);
			/* A FIFO stall leaves the same sequence outstanding. */
			if (ret && ret != -ETIMEDOUT)
				return ret;
			if (ret)
				dev_dbg_ratelimited(btif->dev, "STP FIFO stalled on attempt %u\n",
						    attempt + 1);
		}

		if (wait_for_completion_timeout(&btif->acked, msecs_to_jiffies(ack_ms[attempt])))
			return 0;
	}

	/* An ACK can race the last timeout before we reacquire the lock. */
	guard(mutex)(&btif->lock);
	return btif->pending ? -ETIMEDOUT : 0;
}

struct platform_device *mt6763_btif_register_bt(struct device *dev, struct mt6763_btif *btif)
{
	struct mt6763_bt_transport transport = {
		.btif = btif,
		.open = mt6763_btif_open,
		.close = mt6763_btif_close,
		.send = mt6763_btif_send,
	};

	return platform_device_register_data(dev, "btmt6763", PLATFORM_DEVID_AUTO,
					     &transport, sizeof(transport));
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
	init_completion(&btif->acked);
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

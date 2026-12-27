// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 Gen2 AHB WLAN station interface */

#include <crypto/algapi.h>
#include <crypto/hash.h>
#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/inetdevice.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/unaligned.h>
#include <net/cfg80211.h>

#define MT6763_FW		"mediatek/mt6763/WIFI_RAM_CODE_6755"
#define MT6763_NV		"mediatek/mt6763/WIFI"

/* Keep new firmware paths opt-in during hardware qualification. */
static bool pmf;
module_param(pmf, bool, 0444);
MODULE_PARM_DESC(pmf, "Enable protected management frames on validated Gen2 stations");

static bool sae;
module_param(sae, bool, 0444);
MODULE_PARM_DESC(sae, "Enable WPA3-Personal with userspace SAE (requires pmf)");

static bool ht20;
module_param(ht20, bool, 0444);
MODULE_PARM_DESC(ht20, "Allow calibrated single-stream HT20 operation");

static bool band5;
module_param(band5, bool, 0444);
MODULE_PARM_DESC(band5, "Allow calibrated non-DFS channels 36-48");

static bool retain;
module_param(retain, bool, 0444);
MODULE_PARM_DESC(retain, "Enable experimental WoWLAN on validated Gen2 stations");

static bool suppress_mdns;
module_param(suppress_mdns, bool, 0444);
MODULE_PARM_DESC(suppress_mdns, "Omit mDNS multicast MACs during experimental WoWLAN");

static bool use_dma;
module_param(use_dma, bool, 0444);
MODULE_PARM_DESC(use_dma, "Use the dedicated DMA channel for large station frames");

#define WCIR			0
#define WHLPCR			4
#define WHISR			0x10
#define WHIER			0x14
#define WTSR0			0x20
#define WTSR1			0x24
#define WTDR0			0x28
#define WRPLR			0x50
#define HSTCR			0x58
#define READY			BIT(21)
#define OWN			BIT(8)
#define GET_OWN			BIT(9)

#define HIF_INT_ENABLE		BIT(0)
#define HIF_INT_DISABLE		BIT(1)
#define HIF_RX_IRQS		(BIT(1) | BIT(2))
#define HIF_MAX_PACKET		4096
#define HIF_TX_HDR_SIZE		16
#define HIF_RX_HDR_SIZE		12
#define HIF_MGMT		0xd0
#define HIF_COMMAND		0x50
#define HIF_TX_80211		BIT(7)
#define HIF_TX_EAPOL		BIT(6)
#define HIF_TX_BURST_END	BIT(5)
#define HIF_RX_SEC_MODE		GENMASK(5, 2)
#define HIF_RX_TYPE		GENMASK(1, 0)
#define HIF_RX_NET_IDX		GENMASK(7, 4)
#define HIF_RX_80211		BIT(0)
#define HIF_RX_RCPI_MAX		220

#define MT6763_MAX_DBM		15
#define GEN2_MAX_GROUPS		32
#define MT6763_MAX_EXTRA_IE	512
/* Extra IEs plus SSID, supported and extended rates, HT capability and WMM. */
#define MT6763_MAX_ASSOC_IE	(MT6763_MAX_EXTRA_IE + 2 + IEEE80211_MAX_SSID_LEN + \
				 10 + 6 + 2 + sizeof(struct ieee80211_ht_cap) + 9)

#define GEN2_CCK_RATES		GENMASK(3, 0)
#define GEN2_OFDM_RATES		GENMASK(13, 6)
#define GEN2_HT_SELECTOR	BIT(14)
#define GEN2_GRANT_MARGIN_MS	10

#include "mt6763_wlan_dma.h"

enum mt6763_command {
	CMD_POWER = 0x05,
	CMD_PS = 0x06,
	CMD_KEY = 0x08,
	CMD_RX_FILTER = 0x0b,
	CMD_DOMAIN = 0x13,
	CMD_IP = 0x14,
	CMD_ACTIVE = 0x15,
	CMD_BSS = 0x16,
	CMD_PEER = 0x17,
	CMD_REMOVE_PEER = 0x18,
	CMD_PM_CONNECTED = 0x1a,
	CMD_PM_ABORT = 0x1b,
	CMD_RLM = 0x1d,
	CMD_SCAN = 0x1e,
	CMD_SCAN_CANCEL = 0x1f,
	CMD_CHANNEL = 0x20,
	CMD_WMM = 0x21,
	CMD_TX_AMPDU = 0x23,
	CMD_REJECT_ADDBA = 0x24,
	CMD_TX_POWER = 0x28,
	CMD_EFUSE = 0x31,
	CMD_EDGE = 0x36,
	CMD_EDGE_5G = 0x3b,
	CMD_BAND = 0x3d,
	CMD_SUSPEND = 0x60,
	CMD_CAPABILITY = 0x80,
	CMD_LINK_QUALITY = 0x81,
	CMD_BASIC = 0xc1,
	CMD_MCAST = 0xc3,
	CMD_NVRAM = 0xef,
	CMD_AIS = 0xf9,
};

enum mt6763_event {
	EVT_RESULT = 0x01,
	EVT_CAPABILITY = 0x02,
	EVT_LINK_QUALITY = 0x05,
	EVT_BASIC = 0x09,
	EVT_SLEEPY = 0x0e,
	EVT_ADDBA = 0x11,
	EVT_SCAN_DONE = 0x15,
	EVT_TX_DONE = 0x17,
	EVT_CHANNEL = 0x18,
	EVT_BEACON_TIMEOUT = 0x1b,
	EVT_AIS = 0xf9,
};

enum mt6763_state {
	STA_DOWN,
	STA_CHANNEL,
	STA_AUTH,
	STA_ASSOC,
	STA_UP,
};

struct mt6763_ht {
	u8 wmm[44];
	u8 rlm[16];
	u8 erp;
	u8 ampdu;
	u16 cap;
};

struct mt6763_igtk {
	struct crypto_ahash *tfm;
	u64 ipn;
	u8 key[16];
};

struct mt6763_wlan {
	struct device *dev;
	struct mt6763_dma dma;
	u64 dma_generation;
	u64 dma_rx;
	u64 dma_tx;
	u64 dma_fallback;
	const struct mt6763_wlan_power *power;
	const struct firmware *fw;
	u8 nv[1024];
	int irq;
	/* Serializes HIF transfers, netdev and cfg80211 operations. */
	struct mutex lock;
	struct completion rate_done;
	struct completion bss_done;
	bool bss_ok;
	u8 bss_seq;
	u8 ps;
	int ps_sent;
	bool pm_error;
	bool rx_filter_failed;
	u8 mc_list[8 + ETH_ALEN * GEN2_MAX_GROUPS];
	bool retained;
	bool wake_pending;
	bool sleepy;
	u16 sleepy_bad_len;
	unsigned int sleepy_yes;
	unsigned int sleepy_no;
	unsigned int sleepy_bad;
	unsigned int control;
	unsigned long rate_refresh;
	u16 tx_rate;
	u8 rate_seq;
	struct delayed_work tx;
	unsigned long deadline;
	struct delayed_work timeout;
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	u8 ssid_len;
	bool owned;
	bool running;
	bool suspended;
	bool failed;
	void __iomem *regs;
	struct wireless_dev wdev;
	struct ieee80211_channel channels[11];
	struct ieee80211_channel channels5[4];
	struct ieee80211_supported_band band5;
	struct mt6763_ht ht;
	bool calibrated;
	bool use_ht;
	bool erp;
	bool high_band;
	bool band2_failed;
	bool band5_failed;
	bool pm_connected;
	u16 aid;
	struct ieee80211_rate rates[12];
	struct ieee80211_supported_band band;
	struct cfg80211_scan_request *scan;
	struct cfg80211_bss *join_bss;
	struct sk_buff_head queue;
	u8 seq, token, txseq;
	enum mt6763_state state;
	u8 bssid[ETH_ALEN], rcpi, channel, dtim;
	u8 previous[ETH_ALEN];
	u8 previous_channel;
	bool reassoc;
	u8 ptk_idx;
	u16 cap, interval, basic, oper;
	bool authorized;
	bool ptk;
	u8 gtk;
	bool mfp;
	bool external;
	bool authenticating;
	u8 auth_seq;
	u64 auth_cookie;
	u8 *auth_frame;
	size_t auth_len;
	struct mt6763_igtk igtk[2];
	struct delayed_work sa_query;
	unsigned long sa_deadline;
	u16 sa_ids[5];
	u8 sa_count;
	unsigned int outstanding;
	u8 ies[MT6763_MAX_ASSOC_IE];
	size_t ie_len;
	u8 rxbuf[HIF_MAX_PACKET] __aligned(4);
	u8 txbuf[HIF_MAX_PACKET] __aligned(4);
};

static const u32 akms[] = { WLAN_AKM_SUITE_PSK, WLAN_AKM_SUITE_PSK_SHA256, WLAN_AKM_SUITE_SAE };
static const u32 ciphers[] = { WLAN_CIPHER_SUITE_CCMP, WLAN_CIPHER_SUITE_AES_CMAC };
static const struct ieee80211_txrx_stypes mgmt_types[NUM_NL80211_IFTYPES] = {
	[NL80211_IFTYPE_STATION] = {
		.tx = BIT(IEEE80211_STYPE_AUTH >> 4),
		.rx = BIT(IEEE80211_STYPE_AUTH >> 4),
	},
};
static const u8 rates[] = { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72, 96, 108 };

/* Only this ROM layout is qualified. Firmware must not select arbitrary
 * destination addresses or run a section before validation completes.
 */
static const struct mt6763_section {
	u32 offset, len, dest;
} sections[] = {
	{ 0x50, 0x2790, 0x6a000 },
	{ 0x27e0, 0x43e0, 0x209f800 },
	{ 0x6bc0, 0x513d0, 0xf0003800 },
	{ 0x57f90, 0x14970, 0xf0056c00 },
};

static int check_fw(const struct firmware *fw)
{
	const u8 *data = fw->data;

	if (fw->size != 444672 || memcmp(data, "MTKW", 4) ||
	    get_unaligned_le32(data + 4) != ~crc32_le(~0, data + 8, fw->size - 8) ||
	    get_unaligned_le32(data + 8) != ARRAY_SIZE(sections))
		return -EBADMSG;
	for (int i = 0; i < ARRAY_SIZE(sections); i++) {
		const u8 *s = data + 16 * (1 + i);

		if (get_unaligned_le32(s) != sections[i].offset ||
		    get_unaligned_le32(s + 8) != sections[i].len ||
		    get_unaligned_le32(s + 12) != sections[i].dest ||
		    sections[i].offset + sections[i].len > fw->size)
			return -EINVAL;
	}
	return 0;
}

/*
 * The HSTCR port selector counts the two transmit FIFOs before the
 * receive pair. Read back the selection registers before issuing the
 * next request. The AHB data port accepts whole words only.
 */
static void transfer(void __iomem *regs, u32 port, void *buf, int n, bool write)
{
	readl(regs + WHIER);
	readl(regs + HSTCR);
	writel(BIT(24) | (port << 20) | ALIGN(n, 4), regs + HSTCR);
	if (write)
		iowrite32_rep(regs + WTDR0 + port * 4, buf, DIV_ROUND_UP(n, 4));
	else
		ioread32_rep(regs + WTDR0 + port * 4, buf, DIV_ROUND_UP(n, 4));
}

static int poll_response(void __iomem *regs, u8 *buf, size_t max, int port)
{
	u32 v;
	int err;

	err = readl_poll_timeout(regs + WRPLR, v, (v >> (16 * port)) & 0xffff, 40, 750000);
	if (err)
		return err;
	v = (v >> (16 * port)) & 0xffff;
	if (ALIGN(v, 4) > max || v < 8)
		return -EMSGSIZE;
	transfer(regs, 2 + port, buf, v, false);
	return v;
}

static int load_fw(void __iomem *regs, const struct firmware *fw, u8 *buf, u8 *seq)
{
	u32 v;
	int err;

	for (int i = 0; i < ARRAY_SIZE(sections); i++) {
		const struct mt6763_section *s = &sections[i];

		for (u32 j = 0; j < s->len; j += 2048) {
			u32 len = min_t(u32, s->len - j, 2048);
			const u8 *payload = fw->data + s->offset + j;

			put_unaligned_le32(24 + len, buf);
			put_unaligned_le32(1 | (++*seq << 8), buf + 4);
			put_unaligned_le32(s->dest + j, buf + 8);
			put_unaligned_le32(len, buf + 12);
			put_unaligned_le32(~crc32_le(~0, payload, len), buf + 16);
			put_unaligned_le32(BIT(31) | BIT(0), buf + 20);
			memcpy(buf + 24, payload, len);
			transfer(regs, 0, buf, 24 + len, true);
			err = poll_response(regs, buf, 32, 0);
			if (err < 0)
				return err;
			if (err != 8 || get_unaligned_le16(buf) != 8 ||
			    buf[2] != 1 || buf[3] != *seq || buf[4])
				return -EPROTO;
			readl(regs + WTSR0);
			readl(regs + WTSR1);
		}
	}
	put_unaligned_le32(16, buf);
	put_unaligned_le32(2 | (++*seq << 8), buf + 4);
	put_unaligned_le32(1, buf + 8);
	put_unaligned_le32(sections[0].dest, buf + 12);
	transfer(regs, 0, buf, 16, true);
	err = readl_poll_timeout(regs + WCIR, v, v & READY, 1000, 2500000);
	if (err)
		return err;
	readl(regs + WHISR);
	readl(regs + WTSR0);
	readl(regs + WTSR1);
	return 0;
}

static void command(void __iomem *regs, u8 *buf, u8 cmd, bool set, u8 seq, int len)
{
	put_unaligned_le16(8 + len, buf);
	buf[2] = 0;
	buf[3] = HIF_COMMAND;
	buf[4] = cmd;
	buf[5] = set;
	buf[6] = seq;
	buf[7] = 0;
	transfer(regs, 1, buf, len + 8, true);
}

static int start_fw(struct mt6763_wlan *wl)
{
	void __iomem *regs = wl->regs;
	u8 *buf = wl->rxbuf;
	u32 v;
	int ret;

	v = readl(regs + WCIR);
	if ((v & 0xffff) != 0x0690 || (v & READY))
		return -ENODEV;

	writel(GET_OWN, regs + WHLPCR);
	ret = readl_poll_timeout(regs + WHLPCR, v, v & OWN, 100, 1000000);
	if (ret)
		return ret;

	wl->owned = true;
	/* A fresh grant permits CMD_POWER even if this startup later fails. */
	wl->failed = false;
	writel(HIF_INT_DISABLE, regs + WHLPCR);
	writel(HIF_RX_IRQS, regs + WHIER);
	wl->seq = 0;
	ret = load_fw(regs, wl->fw, buf, &wl->seq);
	if (ret)
		return ret;

	/* The ready bit precedes completion of the firmware RF setup. */
	msleep(50);
	memset(buf, 0, 20);
	command(regs, buf, CMD_BASIC, false, ++wl->seq, 12);
	ret = poll_response(regs, buf, sizeof(wl->rxbuf), 1);
	if (ret < 0)
		return ret;
	if (ret != 20 || (buf[2] & HIF_RX_TYPE) != 1 ||
	    buf[4] != EVT_BASIC || buf[5] != wl->seq)
		return -EPROTO;

	readl(regs + WTSR1);
	memset(buf, 0, 40);
	command(regs, buf, CMD_CAPABILITY, false, ++wl->seq, 32);
	ret = poll_response(regs, buf, sizeof(wl->rxbuf), 1);
	if (ret < 0)
		return ret;
	if (ret != 40 || (buf[2] & HIF_RX_TYPE) != 1 ||
	    buf[4] != EVT_CAPABILITY || buf[5] != wl->seq ||
	    get_unaligned_le16(buf + 8) != 0x6571 ||
	    get_unaligned_le16(buf + 10) != 0xb01)
		return -EPROTO;
	if (buf[20] || buf[21])
		return -EIO;
	if (wl->high_band && (buf[14] || !(buf[22] & BIT(1))))
		return -EOPNOTSUPP;

	return 0;
}

/* Firmware commands share traffic class 4 with management and EAPOL.
 * Space out configuration writes and collect the returned credits.
 */
static void collect_control(struct mt6763_wlan *wl)
{
	unsigned int released = readl(wl->regs + WTSR1) & 0xff;

	wl->control -= min(wl->control, released);
}

static u8 send_cmd(struct mt6763_wlan *wl, u8 cmd, bool set, const u8 *data, size_t len)
{
	u8 *buf = wl->txbuf;

	lockdep_assert_held(&wl->lock);
	/* Reserve sequence zero for unsolicited events when querying. */
	if (!set && wl->seq == U8_MAX)
		wl->seq = 0;
	memset(buf, 0, ALIGN(8 + len, 4));
	if (len)
		memcpy(buf + 8, data, len);
	wl->control++;
	command(wl->regs, buf, cmd, set, ++wl->seq, len);
	usleep_range(5000, 6500);
	collect_control(wl);
	return wl->seq;
}

static bool set_cmd(struct mt6763_wlan *wl, u8 cmd, const u8 *data, size_t len)
{
	if (!wl->owned || wl->retained || wl->failed)
		return false;
	send_cmd(wl, cmd, true, data, len);
	return true;
}

static void finish_rate_query(struct mt6763_wlan *wl)
{
	if (wl->rate_seq) {
		wl->rate_seq = 0;
		complete(&wl->rate_done);
	}
}

static void active(struct mt6763_wlan *wl, bool enable)
{
	u8 payload[4] = { 0, enable };

	set_cmd(wl, CMD_ACTIVE, payload, sizeof(payload));
}

/* Only use the versioned 1 KiB calibration layout. Per-channel offsets
 * and additional power backoff require commands this path cannot issue.
 */
static bool ht_qualified(const u8 *nv)
{
	if (get_unaligned_le16(nv) != 0x10d || get_unaligned_le16(nv + 2) ||
	    get_unaligned_le16(nv + 256) != 1 || get_unaligned_le16(nv + 258) ||
	    get_unaligned_le16(nv + 250) != 1024 || nv[196] != 1 || nv[198] > 1 ||
	    nv[252] || nv[468])
		return false;

	for (int i = 22; i < 28; i++)
		if (!nv[i] || nv[i] == 0xff)
			return false;
	return true;
}

static bool parse_wmm(const u8 *wmm, u8 *params)
{
	unsigned int seen = 0;

	if (get_unaligned_be32(wmm) != 0x0050f202 || wmm[4] != 1 || wmm[5] != 1)
		return false;
	memset(params, 0, 44);
	for (int i = 0; i < 4; i++) {
		const u8 *ac = wmm + 8 + i * 4;
		u8 aci = (ac[0] >> 5) & 3, aifs = ac[0] & 15;
		u8 min_ecw = ac[1] & 15, max_ecw = ac[1] >> 4;
		bool acm = ac[0] & BIT(4);
		u8 *out = params + 10 * aci;

		/* All ordinary frames currently use best effort. */
		if (seen & BIT(aci) || !aifs || min_ecw > max_ecw || (!aci && acm))
			return false;
		seen |= BIT(aci);
		put_unaligned_le16(BIT(min_ecw) - 1, out);
		put_unaligned_le16(BIT(max_ecw) - 1, out + 2);
		memcpy(out + 4, ac + 2, 2);
		put_unaligned_le16(aifs, out + 6);
		out[9] = acm;
	}
	params[41] = 1;
	return true;
}

static bool parse_ht(const u8 *ies, size_t len, u8 channel, struct mt6763_ht *ht)
{
	const u8 *peer = NULL, *op = NULL, *wmm = NULL;
	const struct element *e;
	u16 mode;

	for_each_element(e, ies, len) {
		switch (e->id) {
		case WLAN_EID_HT_CAPABILITY:
			if (peer || e->datalen != sizeof(struct ieee80211_ht_cap))
				return false;
			peer = e->data;
			break;
		case WLAN_EID_HT_OPERATION:
			if (op || e->datalen != sizeof(struct ieee80211_ht_operation))
				return false;
			op = e->data;
			break;
		case WLAN_EID_VENDOR_SPECIFIC:
			if (e->datalen < 4 || get_unaligned_be32(e->data) != 0x0050f202)
				break;
			if (wmm || e->datalen != 24)
				return false;
			wmm = e->data;
			break;
		}
	}
	/* A single stream, 20 MHz and the long guard interval only. */
	if (!for_each_element_completed(e, ies, len) || !peer || !op || !wmm ||
	    peer[3] != 0xff || op[0] != channel || memchr_inv(op + 7, 0, 15))
		return false;

	if (!parse_wmm(wmm, ht->wmm))
		return false;
	ht->cap = get_unaligned_le16(peer) & IEEE80211_HT_CAP_SM_PS;
	ht->ampdu = peer[2];
	mode = get_unaligned_le16(op + 2);
	ht->rlm[5] = mode & IEEE80211_HT_OP_MODE_PROTECTION;
	ht->rlm[6] = !!(mode & IEEE80211_HT_OP_MODE_NON_GF_STA_PRSNT);
	ht->rlm[7] = !(op[1] & IEEE80211_HT_PARAM_RIFS_MODE);
	memcpy(ht->rlm + 8, op + 4, 2);
	put_unaligned_le16(mode, ht->rlm + 10);
	ht->rlm[12] = op[1] & ~(IEEE80211_HT_PARAM_CHA_SEC_OFFSET |
				IEEE80211_HT_PARAM_CHAN_WIDTH_ANY);
	return true;
}

static bool parse_rlm(const u8 *ies, size_t len, u8 channel, u16 cap, bool use_ht,
		      struct mt6763_ht *ht)
{
	struct mt6763_ht next = {};
	const struct element *e;
	bool ds_seen = false, erp_seen = false;

	/* Association replies can omit ERP. Keep the selected AP's last
	 * protection flags until it advertises a change on 2.4 GHz.
	 */
	if (channel <= 14)
		next.erp = ht->erp;
	for_each_element(e, ies, len) {
		if (e->id == WLAN_EID_DS_PARAMS) {
			if (ds_seen || e->datalen != 1 || e->data[0] != channel)
				return false;
			ds_seen = true;
		} else if (channel <= 14 && e->id == WLAN_EID_ERP_INFO) {
			if (erp_seen || e->datalen != 1)
				return false;
			erp_seen = true;
			next.erp = e->data[0];
		}
	}
	if (!for_each_element_completed(e, ies, len) ||
	    (use_ht && !parse_ht(ies, len, channel, &next)))
		return false;

	next.rlm[1] = channel > 14 ? 2 : 1;
	next.rlm[2] = channel;
	next.rlm[4] = !!(next.erp & WLAN_ERP_USE_PROTECTION);
	next.rlm[13] = (cap & WLAN_CAPABILITY_SHORT_PREAMBLE) &&
		       !(next.erp & WLAN_ERP_BARKER_PREAMBLE);
	next.rlm[14] = !!(cap & WLAN_CAPABILITY_SHORT_SLOT_TIME);
	next.rlm[15] = 0x72;
	*ht = next;
	return true;
}

static bool qualified_5g(const u8 *nv)
{
	if (!ht_qualified(nv) || nv[197] != 1 || nv[262] != 1 || nv[254])
		return false;

	/* Only the default domain. Indexed and custom channel maps may omit UNII-1. */
	if (nv[202] || ((nv[10] || nv[11]) && (nv[10] != '0' || nv[11] != '0')))
		return false;

	/* EFUSE bytes 10-12 select the 5 GHz edge limits for both widths. */
	if (nv[62] && (nv[62] != 1 || !nv[63] || nv[63] > 63 || !nv[64] || nv[64] > 63))
		return false;

	/* Only positive Gen2 half-dBm values. Skip the reserved OFDM byte. */
	for (int i = 34; i < 46; i++)
		if (i != 37 && (!nv[i] || nv[i] > 63))
			return false;
	return true;
}

static void setup_radio(struct mt6763_wlan *wl, const u8 *nv)
{
	u8 basic[12] = {};
	u8 power[40];
	/* World domain, one 2.4 GHz sub-band, channels 1 through 11. */
	u8 dom[56] = { '0', '0', 0, 0, 81, 1, 1, 1, 11, [52] = 1, 1 };

	wl->band2_failed = false;
	wl->band5_failed = false;
	ether_addr_copy(basic, wl->wdev.netdev->dev_addr);
	set_cmd(wl, CMD_BASIC, basic, sizeof(basic));
	set_cmd(wl, CMD_NVRAM, nv, 1024);
	/* Gen2 rates are signed half-dBm. Cap CCK/DSSS, OFDM and HT20
	 * after loading the original record. Leave reserved and HT40 bytes.
	 */
	memcpy(power, nv + 12, sizeof(power));
	for (int i = 12; i < 28; i++)
		if (i != 14 && i != 15 && i != 19)
			power[i - 12] = min((s8)nv[i], 2 * MT6763_MAX_DBM);
	if (wl->high_band)
		for (int i = 34; i < 46; i++)
			if (i != 37)
				power[i - 12] = min((s8)nv[i], 2 * MT6763_MAX_DBM);
	set_cmd(wl, CMD_TX_POWER, power, sizeof(power));
	set_cmd(wl, CMD_EFUSE, nv + 52, 144);
	if (wl->high_band) {
		/* Operating class 115. Stay within the non-DFS 20 MHz subset. */
		static const u8 subband[8] = { 115, 2, 4, 36, 4 };

		memcpy(dom + 12, subband, sizeof(subband));
	}
	set_cmd(wl, CMD_DOMAIN, dom, sizeof(dom));
	if (nv[198]) {
		u8 edge[4] = { min((s8)nv[199], 2 * MT6763_MAX_DBM),
			       min((s8)nv[200], 2 * MT6763_MAX_DBM), nv[201] };

		set_cmd(wl, CMD_EDGE, edge, sizeof(edge));
	}
	if (wl->high_band) {
		u8 enable[4] = { 1 };

		if (nv[62]) {
			u8 edge[4] = { 0, min(nv[63], 2 * MT6763_MAX_DBM),
				       min(nv[64], 2 * MT6763_MAX_DBM) };

			set_cmd(wl, CMD_EDGE_5G, edge, sizeof(edge));
		}
		set_cmd(wl, CMD_BAND, enable, sizeof(enable));
	}
	active(wl, true);
}

/* Gen2 filters apply to the station, including while firmware owns the HIF. */
#define GEN2_RX_DIRECTED	BIT(0)
#define GEN2_RX_MULTICAST	BIT(1)
#define GEN2_RX_ALLMULTI	BIT(2)
#define GEN2_RX_BROADCAST	BIT(3)

static void configure_rx_mode(struct mt6763_wlan *wl, struct netdev_hw_addr_list *snapshot,
			      bool suspend)
{
	static const u8 mdns_v4[ETH_ALEN] = { 0x01, 0x00, 0x5e, 0, 0, 0xfb };
	static const u8 mdns_v6[ETH_ALEN] = { 0x33, 0x33, 0, 0, 0, 0xfb };
	struct net_device *dev = wl->wdev.netdev;
	struct netdev_hw_addr_list *mc = snapshot ?: &dev->mc;
	u8 list[sizeof(wl->mc_list)] = {};
	u8 filter[4] = { GEN2_RX_DIRECTED };
	struct netdev_hw_addr *ha;
	unsigned int count = 0;
	unsigned int flags;

	lockdep_assert_held(&wl->lock);
	/* A PM failure still leaves the awake station needing new groups,
	 * including IPv6 solicited-node multicast for address changes.
	 */
	if (!retain || !wl->calibrated || !wl->running || wl->failed ||
	    wl->rx_filter_failed || wl->retained || !wl->owned)
		return;

	/* Sleep can start before the queued netdev callback runs. Snapshot
	 * the live list then, and drop the address lock before sleeping I/O.
	 */
	if (!snapshot)
		netif_addr_lock_bh(dev);
	flags = READ_ONCE(dev->flags);
	if (flags & IFF_BROADCAST)
		filter[0] |= GEN2_RX_BROADCAST;
	if ((flags & (IFF_ALLMULTI | IFF_PROMISC)) ||
	    ((flags & IFF_MULTICAST) && netdev_hw_addr_list_count(mc) > GEN2_MAX_GROUPS)) {
		filter[0] |= GEN2_RX_ALLMULTI;
	} else if (flags & IFF_MULTICAST) {
		netdev_hw_addr_list_for_each(ha, mc) {
			/* Gen2 filters by MAC. Keep IPv6 all-nodes and solicited-node
			 * groups, including addresses ending in fb, in the sleep list.
			 */
			if (suspend && suppress_mdns &&
			    (!memcmp(ha->addr, mdns_v4, ETH_ALEN) ||
			     !memcmp(ha->addr, mdns_v6, ETH_ALEN)))
				continue;
			ether_addr_copy(list + 8 + count * ETH_ALEN, ha->addr);
			count++;
		}
		filter[0] |= GEN2_RX_MULTICAST;
	}
	if (!snapshot)
		netif_addr_unlock_bh(dev);

	/* Address count, AIS network index zero, padding, 32 MAC slots.
	 * Send the empty list too, so a departed group cannot keep waking us.
	 */
	if (filter[0] & GEN2_RX_MULTICAST) {
		static const u8 empty[sizeof(wl->mc_list)];
		/* The LE count fits in one byte for all 32 slots. */
		unsigned int old = wl->mc_list[0];

		/* On Gen2, shortening a populated list can change the count
		 * but leave a departed group in place of a retained one.
		 * Clear before replacing entries. A straight append or a
		 * replay across suspend doesn't need the empty window.
		 */
		if (count && old &&
		    (old > count || memcmp(wl->mc_list + 8, list + 8, old * ETH_ALEN)) &&
		    !set_cmd(wl, CMD_MCAST, empty, sizeof(empty)))
			return;
		put_unaligned_le32(count, list);
		if (set_cmd(wl, CMD_MCAST, list, sizeof(list)))
			memcpy(wl->mc_list, list, sizeof(list));
	}
	set_cmd(wl, CMD_RX_FILTER, filter, sizeof(filter));
}

static int station_rx_mode(struct net_device *dev, struct netdev_hw_addr_list *uc,
			   struct netdev_hw_addr_list *mc)
{
	struct mt6763_wlan *wl = wiphy_priv(dev->ieee80211_ptr->wiphy);

	guard(mutex)(&wl->lock);
	if (netif_device_present(dev))
		configure_rx_mode(wl, mc, false);
	return 0;
}

static void scan_done(struct mt6763_wlan *wl, bool aborted)
{
	struct cfg80211_scan_info info = { .aborted = aborted };

	if (wl->scan) {
		cfg80211_scan_done(wl->scan, &info);
		wl->scan = NULL;
		cancel_delayed_work(&wl->timeout);
	}
}

static void abort_scan(struct mt6763_wlan *wl)
{
	u8 cancel[4] = { wl->token };

	if (wl->scan) {
		set_cmd(wl, CMD_SCAN_CANCEL, cancel, sizeof(cancel));
		scan_done(wl, true);
	}
}

static bool has_igtk(struct mt6763_wlan *wl)
{
	return wl->igtk[0].tfm || wl->igtk[1].tfm;
}

/* Userspace can authorize the controlled port before the last key is
 * installed. Neither half of that handshake alone admits data traffic.
 */
static bool port_open(struct mt6763_wlan *wl)
{
	return wl->authorized && wl->ptk && (!wl->mfp || has_igtk(wl));
}

static int start_scan(struct wiphy *wiphy, struct cfg80211_scan_request *req)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);
	u8 scan[116] = {};

	guard(mutex)(&wl->lock);
	if (!wl->running || !wl->owned || wl->retained || wl->failed || wl->scan ||
	    (wl->state != STA_DOWN && (wl->state != STA_UP || !port_open(wl))))
		return -EBUSY;
	for (int i = 0; i < req->n_channels; i++) {
		const struct ieee80211_channel *ch = req->channels[i];

		if ((ch->flags & IEEE80211_CHAN_DISABLED) ||
		    (ch->band == NL80211_BAND_2GHZ && wl->band2_failed) ||
		    (ch->band == NL80211_BAND_5GHZ && wl->band5_failed))
			continue;
		if (scan[43] == 32)
			break;
		scan[44 + scan[43] * 2] = ch->band == NL80211_BAND_5GHZ ? 2 : 1;
		scan[45 + scan[43] * 2] = ch->hw_value;
		scan[43]++;
	}
	if (!scan[43])
		return -EINVAL;
	scan[0] = ++wl->token;
	scan[3] = 1;
	scan[5] = 1;
	put_unaligned_le16(120, scan + 6);
	put_unaligned_le16(130, scan + 40);
	scan[42] = 4;
	memset(scan + 108, 0xff, 6);
	wl->scan = req;
	wl->deadline = jiffies + 5 * HZ;
	mod_delayed_work(system_dfl_wq, &wl->timeout, 5 * HZ);
	set_cmd(wl, CMD_SCAN, scan, sizeof(scan));
	return 0;
}

static void set_ps(struct mt6763_wlan *wl, u8 mode)
{
	u8 profile[4] = { 0, mode };

	if (set_cmd(wl, CMD_PS, profile, sizeof(profile)))
		wl->ps_sent = mode;
}

/* Gen2 supplies no positive acknowledgment for a power profile. Report
 * only a submission for this association with a valid post-join TIM.
 */
static int mt6763_ps_show(struct seq_file *s, void *unused)
{
	struct mt6763_wlan *wl = s->private;
	bool ready;

	guard(mutex)(&wl->lock);
	ready = wl->running && wl->state == STA_UP && wl->owned && !wl->retained &&
		!wl->failed && !wl->pm_error && wl->pm_connected && wl->dtim;
	seq_printf(s, "ready=%u requested=%u sent=%d error=%u\n", ready, wl->ps,
		   ready ? wl->ps_sent : -1, wl->pm_error);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6763_ps);

/* Sample completions and pre-launch fallbacks in one firmware lifetime. */
static int mt6763_dma_show(struct seq_file *s, void *unused)
{
	struct mt6763_wlan *wl = s->private;

	guard(mutex)(&wl->lock);
	seq_printf(s, "generation=%llu rx=%llu tx=%llu fallback=%llu\n",
		   wl->dma_generation, wl->dma_rx, wl->dma_tx, wl->dma_fallback);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6763_dma);

static int power_mgmt(struct wiphy *wiphy, struct net_device *ndev, bool enabled, int timeout)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	if (wl->retained)
		return -EBUSY;
	if (enabled && (!wl->calibrated || wl->pm_error))
		return -EOPNOTSUPP;
	wl->ps = enabled ? (timeout < 0 ? 2 : 1) : 0;
	if (wl->running && wl->pm_connected)
		set_ps(wl, wl->ps);
	return 0;
}

/* Only the joined AP's TIM establishes a power-save schedule. The firmware
 * can filter unchanged beacons once it has been told that the BSS is up.
 */
static void update_dtim(struct mt6763_wlan *wl, const u8 *f, int len)
{
	const u8 *tim;
	u8 pm[12] = {};

	if (wl->pm_error || !wl->interval || get_unaligned_le16(f + 32) != wl->interval)
		return;
	tim = cfg80211_find_ie(WLAN_EID_TIM, f + 36, len - 36);
	if (!tim || tim[1] < 4 || !tim[3] || tim[2] >= tim[3])
		return;
	if (wl->pm_connected && wl->dtim == tim[3])
		return;
	wl->dtim = tim[3];
	pm[1] = wl->dtim;
	put_unaligned_le16(wl->aid, pm + 2);
	put_unaligned_le16(wl->interval, pm + 4);
	wl->pm_connected = set_cmd(wl, CMD_PM_CONNECTED, pm, sizeof(pm));
	/* CAM is a real profile, including when power saving was disabled
	 * between associations and cfg80211 already cached the request.
	 */
	if (wl->pm_connected && wl->calibrated)
		set_ps(wl, wl->ps);
}

static void beacon(struct mt6763_wlan *wl, const u8 *f, int len, u8 chan, u8 rcpi)
{
	struct cfg80211_bss *bss;
	struct ieee80211_channel *ch;

	if (len < 36 || !is_valid_ether_addr(f + 16))
		return;

	if (wl->state == STA_UP && chan == wl->channel &&
	    ether_addr_equal(f + 16, wl->bssid) && ether_addr_equal(f + 10, wl->bssid)) {
		struct mt6763_ht ht = { .erp = wl->ht.erp };

		if (rcpi <= HIF_RX_RCPI_MAX)
			wl->rcpi = rcpi;
		update_dtim(wl, f, len);
		if (parse_rlm(f + 36, len - 36, chan, get_unaligned_le16(f + 34),
			      wl->use_ht, &ht)) {
			if (memcmp(ht.rlm, wl->ht.rlm, sizeof(ht.rlm)))
				set_cmd(wl, CMD_RLM, ht.rlm, sizeof(ht.rlm));
			if (wl->use_ht && memcmp(ht.wmm, wl->ht.wmm, sizeof(ht.wmm)))
				set_cmd(wl, CMD_WMM, ht.wmm, sizeof(ht.wmm));
			wl->ht = ht;
		}
	}
	/* Reserved or unavailable RCPI must not become a positive dBm reading. */
	if (!wl->scan || rcpi > HIF_RX_RCPI_MAX)
		return;
	ch = ieee80211_get_channel(wl->wdev.wiphy,
				   ieee80211_channel_to_frequency(chan, chan > 14 ?
				   NL80211_BAND_5GHZ : NL80211_BAND_2GHZ));
	if (!ch || (ch->flags & IEEE80211_CHAN_DISABLED))
		return;

	bss = cfg80211_inform_bss(wl->wdev.wiphy, ch, CFG80211_BSS_FTYPE_BEACON,
				  f + 16, get_unaligned_le64(f + 24),
				  get_unaligned_le16(f + 34), get_unaligned_le16(f + 32),
				  f + 36, len - 36, (int)rcpi * 50 - 11000, GFP_KERNEL);
	if (bss)
		cfg80211_put_bss(wl->wdev.wiphy, bss);
}

/* Validate a candidate completely before changing the current association. */
struct mt6763_candidate {
	struct cfg80211_bss *bss;
	struct mt6763_ht ht;
	bool use_ht;
	bool erp;
	u8 rcpi, channel, dtim;
	u16 cap, interval, basic, oper;
};

/* Pairwise cipher and AKM lists each start with a little-endian count. */
static bool rsn_offers(const u8 **pos, const u8 *end, u32 suite)
{
	const u8 *p = *pos;
	bool found = false;
	u16 count;

	if (end - p < 2)
		return false;
	count = get_unaligned_le16(p);
	p += 2;
	if (count > (end - p) / 4)
		return false;
	for (int i = 0; i < count; i++, p += 4)
		if (get_unaligned_be32(p) == suite)
			found = true;

	*pos = p;
	return found;
}

/* A transition BSS may offer several suites. Match the station's selection
 * and check that both parties will negotiate exactly the requested PMF mode.
 */
static bool rsn_matches(const struct element *e, u32 akm, bool mfp, bool sta_mfpc)
{
	const u8 *p = e->data, *end = p + e->datalen;
	u16 caps, count;

	if (e->datalen < 18 || get_unaligned_le16(p) != 1 ||
	    get_unaligned_be32(p + 2) != WLAN_CIPHER_SUITE_CCMP)
		return false;
	p += 6;
	if (!rsn_offers(&p, end, WLAN_CIPHER_SUITE_CCMP) || !rsn_offers(&p, end, akm))
		return false;
	if (p == end)
		return !mfp;
	if (end - p < 2)
		return false;
	caps = get_unaligned_le16(p);
	if ((caps & BIT(6)) && !mfp) /* MFPR */
		return false;
	if (((caps & BIT(7)) && sta_mfpc) != mfp) /* MFPC */
		return false;
	p += 2;
	if (p == end)
		return true;
	if (end - p < 2)
		return false;
	count = get_unaligned_le16(p);
	p += 2;
	if (count > (end - p) / WLAN_PMKID_LEN)
		return false;
	p += count * WLAN_PMKID_LEN;
	if (p == end)
		return true;

	/* BIP-CMAC-128 is the default when this field is absent. */
	return (caps & BIT(7)) && end - p == 4 &&
	       get_unaligned_be32(p) == WLAN_CIPHER_SUITE_AES_CMAC;
}

static bool channel_allowed(struct mt6763_wlan *wl, const struct ieee80211_channel *ch)
{
	/* This driver cannot reduce the configured power for individual channels. */
	if (ch->max_power < MT6763_MAX_DBM || ch->max_reg_power < MT6763_MAX_DBM ||
	    ch->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_IR |
			 IEEE80211_CHAN_RADAR | IEEE80211_CHAN_NO_OFDM |
			 IEEE80211_CHAN_NO_20MHZ | IEEE80211_CHAN_PSD))
		return false;
	if (ch->band == NL80211_BAND_2GHZ)
		return !wl->band2_failed;
	return ch->band == NL80211_BAND_5GHZ && wl->high_band && !wl->band5_failed;
}

static int select_peer(struct mt6763_wlan *wl, const struct cfg80211_connect_params *sme,
		       u32 akm, struct mt6763_candidate *peer)
{
	const struct cfg80211_bss_ies *ies;
	const struct element *e, *sta, *rsnx = NULL;
	struct cfg80211_bss *bss;
	u16 basic = 0, oper = 0;
	bool sta_mfpc, h2e_required = false;
	bool unknown_basic = false, matched = false;

	bss = cfg80211_get_bss(wl->wdev.wiphy, sme->channel, sme->bssid, sme->ssid,
			       sme->ssid_len, IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ON);
	if (!bss)
		return -ENOENT;

	if (!channel_allowed(wl, bss->channel))
		goto put;

	/* rsn_selected() validated the station's fixed single-suite layout. */
	sta = cfg80211_find_elem(WLAN_EID_RSN, sme->ie, sme->ie_len);
	sta_mfpc = sta && sta->datalen >= 20 && (sta->data[18] & BIT(7));
	peer->dtim = 0;
	rcu_read_lock();
	ies = rcu_dereference(bss->ies);
	for_each_element(e, ies->data, ies->len) {
		if (e->id == WLAN_EID_RSN) {
			if (matched || !rsn_matches(e, akm, sme->mfp == NL80211_MFP_REQUIRED,
						    sta_mfpc)) {
				matched = false;
				break;
			}
			matched = true;
		}
		if (e->id == WLAN_EID_RSNX) {
			if (rsnx || !e->datalen || (e->data[0] & 0xf) + 1 != e->datalen)
				break;
			rsnx = e;
		}
		if (e->id == WLAN_EID_TIM && e->datalen >= 2 && e->data[1])
			peer->dtim = e->data[1];
		if (e->id == WLAN_EID_ERP_INFO && e->datalen == 1 &&
		    bss->channel->band == NL80211_BAND_2GHZ)
			peer->erp = true;
		if (e->id != WLAN_EID_SUPP_RATES && e->id != WLAN_EID_EXT_SUPP_RATES)
			continue;

		for (int i = 0; i < e->datalen; i++) {
			unsigned int j;

			if (e->data[i] == (BIT(7) | BSS_MEMBERSHIP_SELECTOR_SAE_H2E)) {
				h2e_required = true;
				continue;
			}
			if (e->data[i] == 0xff) {
				oper |= GEN2_HT_SELECTOR;
				basic |= GEN2_HT_SELECTOR;
				continue;
			}
			for (j = 0; j < ARRAY_SIZE(rates); j++) {
				if ((e->data[i] & 127) != rates[j])
					continue;
				oper |= BIT(wl->rates[j].hw_value);
				if (e->data[i] & 128)
					basic |= BIT(wl->rates[j].hw_value);
				break;
			}
			if (j == ARRAY_SIZE(rates) && (e->data[i] & 128))
				unknown_basic = true;
		}
	}
	if (h2e_required && akm == WLAN_AKM_SUITE_SAE) {
		sta = cfg80211_find_elem(WLAN_EID_RSNX, sme->ie, sme->ie_len);
		if (!sta || !rsnx ||
		    !(sta->data[0] & rsnx->data[0] & WLAN_RSNX_CAPA_SAE_H2E))
			matched = false;
	}
	if (!matched || unknown_basic || !for_each_element_completed(e, ies->data, ies->len)) {
		rcu_read_unlock();
		goto put;
	}
	peer->use_ht = wl->band.ht_cap.ht_supported &&
		     !(sme->flags & ASSOC_REQ_DISABLE_HT) &&
		     parse_rlm(ies->data, ies->len, bss->channel->hw_value,
			       bss->capability, true, &peer->ht);
	if (!peer->use_ht && !parse_rlm(ies->data, ies->len, bss->channel->hw_value,
					bss->capability, false, &peer->ht)) {
		rcu_read_unlock();
		goto put;
	}
	rcu_read_unlock();
	if ((basic & GEN2_HT_SELECTOR) && !peer->use_ht)
		goto put;
	if (bss->channel->band == NL80211_BAND_5GHZ) {
		if (basic & GEN2_CCK_RATES)
			goto put;
		oper &= ~GEN2_CCK_RATES;
	}
	if (!(oper & (GEN2_CCK_RATES | GEN2_OFDM_RATES)))
		goto put;

	peer->bss = bss;
	peer->channel = bss->channel->hw_value;
	peer->rcpi = clamp(bss->signal / 50 + 220, 0, HIF_RX_RCPI_MAX);
	peer->cap = bss->capability;
	peer->interval = bss->beacon_interval;
	peer->oper = oper;
	peer->basic = basic;
	return 0;
put:
	cfg80211_put_bss(wl->wdev.wiphy, bss);
	return -EINVAL;
}

static u8 phy_set(struct mt6763_wlan *wl)
{
	u8 phy = 0;

	if (wl->basic & GEN2_HT_SELECTOR)
		return BIT(4);
	if (wl->channel > 14) {
		phy = BIT(3);
	} else {
		if ((wl->oper & GEN2_OFDM_RATES) || wl->erp)
			phy |= BIT(1);
		if (!(wl->basic & GEN2_OFDM_RATES) && (wl->oper & GEN2_CCK_RATES))
			phy |= BIT(0);
	}

	return wl->use_ht ? phy | BIT(4) : phy;
}

static u16 listen_interval(struct mt6763_wlan *wl)
{
	return wl->dtim ? 2 * wl->dtim : 10;
}

static void request_channel(struct mt6763_wlan *wl, bool abort)
{
	u8 msg[20] = { 0, wl->token, abort, wl->channel, 0, wl->channel > 14 ? 2 : 1 };

	put_unaligned_le32(3000, msg + 8);
	ether_addr_copy(msg + 12, wl->bssid);
	set_cmd(wl, CMD_CHANNEL, msg, sizeof(msg));
}

static void update_peer(struct mt6763_wlan *wl, u16 aid)
{
	u8 peer[40] = { 0, 0x41 };

	ether_addr_copy(peer + 2, wl->bssid);
	put_unaligned_le16(aid, peer + 8);
	put_unaligned_le16(listen_interval(wl), peer + 10);
	peer[13] = phy_set(wl);
	if (wl->use_ht) {
		peer[18] = 1;
		peer[21] = 0xff;
		peer[23] = wl->ht.ampdu;
		put_unaligned_le16(wl->ht.cap, peer + 24);
	}
	put_unaligned_le16(wl->oper & ~GEN2_HT_SELECTOR, peer + 14);
	put_unaligned_le16(wl->basic, peer + 16);
	peer[20] = aid ? 2 : 0;
	peer[33] = wl->rcpi;
	peer[34] = !!aid;
	set_cmd(wl, CMD_PEER, peer, sizeof(peer));
}

static void update_bss(struct mt6763_wlan *wl, bool joined)
{
	u8 msg[80] = {};

	msg[1] = !joined;
	msg[3] = wl->ssid_len;
	memcpy(msg + 4, wl->ssid, msg[3]);
	ether_addr_copy(msg + 36, wl->bssid);
	put_unaligned_le16(wl->oper, msg + 44);
	put_unaligned_le16(wl->basic, msg + 46);
	msg[48] = joined ? 0 : 0xff;
	/* Gen2 basic PHY, WPA2 PSK and CCMP. */
	msg[42] = wl->use_ht;
	msg[54] = phy_set(wl);
	if (msg[54] & BIT(1))
		msg[51] = 1; /* ERP */
	else if (msg[54] & BIT(3))
		msg[51] = 3; /* 5 GHz OFDM */
	msg[52] = 7;
	msg[53] = 6;
	ether_addr_copy(msg + 55, wl->wdev.netdev->dev_addr);
	/* Radio link management parameters occupy the final 16 bytes. */
	memcpy(msg + 64, wl->ht.rlm, sizeof(wl->ht.rlm));
	set_cmd(wl, CMD_BSS, msg, sizeof(msg));
}

/* Keep the exact request IEs for cfg80211 after the shared TX buffer is reused. */
static void build_assoc_ies(struct mt6763_wlan *wl, const struct cfg80211_connect_params *sme)
{
	u8 *f = wl->ies;
	u8 *count;
	size_t len = 0;

	f[len++] = WLAN_EID_SSID;
	f[len++] = wl->ssid_len;
	memcpy(f + len, wl->ssid, wl->ssid_len);
	len += wl->ssid_len;
	f[len++] = WLAN_EID_SUPP_RATES;
	count = &f[len++];
	*count = 0;
	for (unsigned int i = 0; i < ARRAY_SIZE(rates); i++) {
		u16 bit = BIT(wl->rates[i].hw_value);

		if (!(wl->oper & bit))
			continue;
		if (*count == 8) {
			f[len++] = WLAN_EID_EXT_SUPP_RATES;
			count = &f[len++];
			*count = 0;
		}
		f[len++] = rates[i] | (wl->basic & bit ? BIT(7) : 0);
		(*count)++;
	}
	if (wl->use_ht) {
		f[len++] = WLAN_EID_HT_CAPABILITY;
		f[len++] = sizeof(struct ieee80211_ht_cap);
		memset(f + len, 0, sizeof(struct ieee80211_ht_cap));
		f[len + 3] = 0xff;
		f[len + 15] = IEEE80211_HT_MCS_TX_DEFINED;
		len += sizeof(struct ieee80211_ht_cap);
	}
	memcpy(f + len, sme->ie, sme->ie_len);
	len += sme->ie_len;
	if (wl->use_ht) {
		static const u8 wmm[] = { WLAN_EID_VENDOR_SPECIFIC, 7,
					  0, 0x50, 0xf2, 2, 0, 1, 0 };

		memcpy(f + len, wmm, sizeof(wmm));
		len += sizeof(wmm);
	}
	wl->ie_len = len;
}

/* The transmitter uses the current channel grant and station record 0.
 * The Gen2 TX done event carries this packet sequence, not a command ID.
 */
static void send_mgmt(struct mt6763_wlan *wl, size_t len)
{
	u8 *buf = wl->txbuf;

	put_unaligned_le16(len + HIF_TX_HDR_SIZE, buf);
	buf[2] = 20;
	buf[3] = HIF_MGMT;
	buf[4] = 24;
	buf[5] = HIF_TX_80211;
	buf[11] = HIF_TX_BURST_END;
	buf[12] = ++wl->txseq;
	buf[13] = BIT(0) | BIT(2);
	wl->control++;
	transfer(wl->regs, 1, buf, len + HIF_TX_HDR_SIZE, true);
}

static void mgmt_tx(struct mt6763_wlan *wl, bool assoc)
{
	u8 *buf = wl->txbuf, *f = buf + HIF_TX_HDR_SIZE;
	int len = 30;

	memset(buf, 0, 1024);
	f[0] = IEEE80211_STYPE_AUTH;
	ether_addr_copy(f + 4, wl->bssid);
	ether_addr_copy(f + 10, wl->wdev.netdev->dev_addr);
	ether_addr_copy(f + 16, wl->bssid);
	if (assoc) {
		put_unaligned_le16(wl->cap & (WLAN_CAPABILITY_ESS | WLAN_CAPABILITY_PRIVACY |
						WLAN_CAPABILITY_SHORT_PREAMBLE |
						WLAN_CAPABILITY_SHORT_SLOT_TIME), f + 24);
		put_unaligned_le16(listen_interval(wl), f + 26);
		f[0] = wl->reassoc ? IEEE80211_STYPE_REASSOC_REQ : IEEE80211_STYPE_ASSOC_REQ;
		len = 28;
		if (wl->reassoc) {
			ether_addr_copy(f + len, wl->previous);
			len += ETH_ALEN;
		}
		memcpy(f + len, wl->ies, wl->ie_len);
		len += wl->ie_len;
	} else {
		put_unaligned_le16(1, f + 26);
	}
	send_mgmt(wl, len);
}

static void auth_tx_done(struct mt6763_wlan *wl, bool ack)
{
	if (!wl->auth_frame)
		return;
	cfg80211_mgmt_tx_status(&wl->wdev, wl->auth_cookie, wl->auth_frame,
				wl->auth_len, ack, GFP_KERNEL);
	kfree_sensitive(wl->auth_frame);
	wl->auth_frame = NULL;
}

static int auth_request(struct mt6763_wlan *wl, enum nl80211_external_auth_action action)
{
	struct cfg80211_external_auth_params params = {
		.action = action,
		.key_mgmt_suite = WLAN_AKM_SUITE_SAE,
	};

	params.ssid.ssid_len = wl->ssid_len;
	memcpy(params.ssid.ssid, wl->ssid, wl->ssid_len);
	ether_addr_copy(params.bssid, wl->bssid);
	return cfg80211_external_auth_request(wl->wdev.netdev, &params, GFP_KERNEL);
}

/* The supplicant owns SAE. Only carry its authentication exchange with
 * the selected peer, on the granted channel, while that join is pending.
 */
static int auth_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
		   struct cfg80211_mgmt_tx_params *params, u64 cookie)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);
	const u8 *f = params->buf;
	size_t len = params->len;
	u8 *pending = NULL;

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->failed || !wl->owned || wl->retained ||
	    wl->state != STA_AUTH || !wl->authenticating ||
	    time_after_eq(jiffies, wl->deadline))
		return -ENOTCONN;
	/* During reassociation cfg80211 still reports the old AP's channel.
	 * Accept that hint, but transmit only on the target's channel grant.
	 */
	if (params->chan && params->chan != wl->join_bss->channel &&
	    (!wl->reassoc || params->chan->hw_value != wl->previous_channel))
		return -EINVAL;
	if (wdev != &wl->wdev || params->n_csa_offsets ||
	    len < 30 || len > IEEE80211_MAX_FRAME_LEN ||
	    f[0] != IEEE80211_STYPE_AUTH || f[1] ||
	    get_unaligned_le16(f + 24) != WLAN_AUTH_SAE ||
	    !ether_addr_equal(f + 4, wl->bssid) ||
	    !ether_addr_equal(f + 10, wdev->netdev->dev_addr) ||
	    !ether_addr_equal(f + 16, wl->bssid))
		return -EINVAL;
	if (!params->dont_wait_for_ack) {
		pending = kmemdup(f, len, GFP_KERNEL);
		if (!pending)
			return -ENOMEM;
	}
	/* A retransmission supersedes any missing TX completion. */
	auth_tx_done(wl, false);
	wl->auth_frame = pending;
	wl->auth_len = len;
	wl->auth_cookie = cookie;
	memset(wl->txbuf, 0, ALIGN(HIF_TX_HDR_SIZE + len, 4));
	memcpy(wl->txbuf + HIF_TX_HDR_SIZE, f, len);
	send_mgmt(wl, len);
	wl->auth_seq = wl->txseq;
	memzero_explicit(wl->txbuf, ALIGN(HIF_TX_HDR_SIZE + len, 4));
	return 0;
}

static bool supported_akm(u32 suite)
{
	if (suite == WLAN_AKM_SUITE_SAE)
		return sae && pmf;

	for (unsigned int i = 0; i < ARRAY_SIZE(akms); i++)
		if (suite == akms[i])
			return true;

	return false;
}

static bool rsn_selected(const struct cfg80211_connect_params *sme, u32 *selected_akm)
{
	const struct cfg80211_crypto_settings *crypto = &sme->crypto;
	const struct element *e, *selected = NULL;
	bool mfp = sme->mfp == NL80211_MFP_REQUIRED;
	bool rsnx = false, offered = false, allow_sae = false;
	u16 caps = 0, count = 0;
	const u8 *rsn;
	u32 akm;

	if (!sme->ie || (!mfp && sme->mfp != NL80211_MFP_NO) ||
	    (mfp && (!pmf || !crypto->control_port)))
		return false;

	for_each_element(e, sme->ie, sme->ie_len) {
		/* These IEs are copied verbatim into the association request. */
		if (e->id == WLAN_EID_RSNX) {
			/* The supplicant advertises H2E and optionally SAE-PK. */
			if (rsnx || e->datalen != 1 ||
			    (e->data[0] & ~BIT(6)) != WLAN_RSNX_CAPA_SAE_H2E)
				return false;
			rsnx = true;
		}
		if (e->id == WLAN_EID_VENDOR_SPECIFIC && e->datalen >= 4 &&
		    get_unaligned_be32(e->data) ==
		    SUITE(WLAN_OUI_MICROSOFT, WLAN_OUI_TYPE_MICROSOFT_WPA))
			return false;
		if (e->id != WLAN_EID_RSN)
			continue;
		if (selected)
			return false;
		selected = e;
	}
	if (!for_each_element_completed(e, sme->ie, sme->ie_len) || !selected)
		return false;

	rsn = selected->data;
	if (selected->datalen < 18 || get_unaligned_le16(rsn) != 1 ||
	    get_unaligned_be32(rsn + 2) != WLAN_CIPHER_SUITE_CCMP ||
	    get_unaligned_le16(rsn + 6) != 1 ||
	    get_unaligned_be32(rsn + 8) != WLAN_CIPHER_SUITE_CCMP ||
	    get_unaligned_le16(rsn + 12) != 1)
		return false;

	/* A transition profile can advertise MFPC without MFPR even when
	 * cfg80211 requires PMF for the selected AP. Check the AP separately.
	 */
	if (selected->datalen == 19 || selected->datalen == 21)
		return false;
	if (selected->datalen >= 20)
		caps = get_unaligned_le16(rsn + 18);
	if (caps & ~GENMASK(7, 2) || ((caps & BIT(6)) && !mfp) ||
	    ((caps & BIT(7)) && !pmf) || (mfp && !(caps & BIT(7))))
		return false;
	if (selected->datalen >= 22) {
		size_t len;

		count = get_unaligned_le16(rsn + 20);
		len = 22 + count * WLAN_PMKID_LEN;
		if (selected->datalen != len &&
		    (!mfp || selected->datalen != len + 4 ||
		     get_unaligned_be32(rsn + len) != WLAN_CIPHER_SUITE_AES_CMAC))
			return false;
	}

	/* A transition profile may offer more than one AKM to cfg80211. */
	akm = get_unaligned_be32(rsn + 14);
	if (!supported_akm(akm) || crypto->n_akm_suites < 1 ||
	    crypto->n_akm_suites > CFG80211_MAX_NUM_AKM_SUITES)
		return false;
	for (int i = 0; i < crypto->n_akm_suites; i++) {
		offered |= crypto->akm_suites[i] == akm;
		allow_sae |= crypto->akm_suites[i] == WLAN_AKM_SUITE_SAE;
	}
	if (!offered || (rsnx && (!allow_sae || !supported_akm(WLAN_AKM_SUITE_SAE))))
		return false;

	if (akm == WLAN_AKM_SUITE_SAE) {
		/* Newer supplicants distinguish WPA3, older ones specify RSN. */
		if (!mfp || (crypto->wpa_versions != NL80211_WPA_VERSION_3 &&
			     crypto->wpa_versions != NL80211_WPA_VERSION_2))
			return false;
		/* Open authentication is only valid for a cached SAE PMKSA. */
		if (sme->auth_type == NL80211_AUTHTYPE_OPEN_SYSTEM) {
			if (count != 1)
				return false;
		} else if (!(sme->flags & CONNECT_REQ_EXTERNAL_AUTH_SUPPORT) ||
			   (sme->auth_type != NL80211_AUTHTYPE_SAE &&
			    sme->auth_type != NL80211_AUTHTYPE_AUTOMATIC)) {
			return false;
		}
	} else if (crypto->wpa_versions != NL80211_WPA_VERSION_2 ||
		   (sme->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
		    sme->auth_type != NL80211_AUTHTYPE_AUTOMATIC)) {
		return false;
	}

	*selected_akm = akm;
	return true;
}

static bool drain_tx(struct mt6763_wlan *wl);
static int program_key(struct mt6763_wlan *wl, u8 index, enum nl80211_key_type type, const u8 *addr,
		       struct key_params *params);

static void clear_igtk(struct mt6763_igtk *slot)
{
	if (slot->tfm)
		crypto_free_ahash(slot->tfm);
	memzero_explicit(slot, sizeof(*slot));
}

static u64 management_ipn(const u8 *seq)
{
	return get_unaligned_le32(seq) | (u64)get_unaligned_le16(seq + 4) << 32;
}

/* Gen2 doesn't report a verified group MIC or an initial receive counter.
 * The station never originates group management traffic. Keep receive-only
 * IGTKs on the host and verify the complete MMIE before acting on a frame.
 */
static int manage_igtk(struct mt6763_wlan *wl, u8 index, struct key_params *params)
{
	struct mt6763_igtk *slot = &wl->igtk[index - 4];
	struct crypto_ahash *tfm;
	u64 ipn;
	int ret;

	if (!params) {
		if (!slot->tfm)
			return -ENOENT;
		clear_igtk(slot);
		if (!has_igtk(wl))
			wl->authorized = false;
		return 0;
	}
	if (!wl->mfp || wl->state != STA_UP || params->cipher != WLAN_CIPHER_SUITE_AES_CMAC ||
	    params->key_len != sizeof(slot->key) || !params->seq || params->seq_len != 6)
		return -EINVAL;
	ipn = management_ipn(params->seq);
	if (slot->tfm && !crypto_memneq(slot->key, params->key, sizeof(slot->key))) {
		slot->ipn = max(slot->ipn, ipn);
		return 0;
	}
	tfm = crypto_alloc_ahash("cmac(aes)", 0, CRYPTO_ALG_ASYNC);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);
	if (crypto_ahash_reqsize(tfm) > MAX_SYNC_HASH_REQSIZE ||
	    crypto_ahash_digestsize(tfm) != 16) {
		crypto_free_ahash(tfm);
		return -EOPNOTSUPP;
	}
	ret = crypto_ahash_setkey(tfm, params->key, params->key_len);
	if (ret) {
		crypto_free_ahash(tfm);
		return ret;
	}
	clear_igtk(slot);
	slot->tfm = tfm;
	slot->ipn = ipn;
	memcpy(slot->key, params->key, sizeof(slot->key));
	return 0;
}

static bool valid_group_mgmt(struct mt6763_wlan *wl, const u8 *f, size_t len)
{
	const struct ieee80211_mmie *mmie;
	struct mt6763_igtk *slot;
	u8 *aad = wl->txbuf;
	u8 mic[16];
	u16 id;
	u64 ipn;
	int err;

	if (len < 26 + sizeof(*mmie) || len > IEEE80211_MAX_FRAME_LEN)
		return false;
	mmie = (const void *)(f + len - sizeof(*mmie));
	id = get_unaligned_le16(&mmie->key_id);
	if (mmie->element_id != WLAN_EID_MMIE || mmie->length != sizeof(*mmie) - 2 ||
	    id < 4 || id > 5)
		return false;
	slot = &wl->igtk[id - 4];
	ipn = management_ipn(mmie->sequence_number);
	if (!slot->tfm || ipn <= slot->ipn)
		return false;

	/* BIP-CMAC-128 covers the masked frame control, three addresses
	 * and management body with the eight-byte MIC cleared.
	 */
	put_unaligned_le16(get_unaligned_le16(f) &
			   ~(IEEE80211_FCTL_RETRY | IEEE80211_FCTL_PM | IEEE80211_FCTL_MOREDATA),
			   aad);
	memcpy(aad + 2, f + 4, 3 * ETH_ALEN);
	memcpy(aad + 20, f + 24, len - 24);
	memset(aad + len - 4 - sizeof(mmie->mic), 0, sizeof(mmie->mic));
	{
		HASH_REQUEST_ON_STACK(req, slot->tfm);

		ahash_request_set_virt(req, aad, mic, len - 4);
		err = crypto_ahash_digest(req);
		ahash_request_zero(req);
	}
	if (err || crypto_memneq(mic, mmie->mic, sizeof(mmie->mic)))
		return false;
	slot->ipn = ipn;
	return true;
}

/* cfg80211 removes default keys after the disconnect notification. Retire
 * all installed slots while the old BSS still exists, including both GTKs
 * during a rekey. On HIF failure only forget the local state.
 */
static void retire_keys(struct mt6763_wlan *wl)
{
	cancel_delayed_work(&wl->sa_query);
	wl->sa_count = 0;
	for (int i = 0; i < ARRAY_SIZE(wl->igtk); i++)
		clear_igtk(&wl->igtk[i]);
	wl->mfp = false;
	auth_tx_done(wl, false);
	if (wl->authenticating)
		auth_request(wl, NL80211_EXTERNAL_AUTH_ABORT);
	wl->authenticating = false;
	wl->external = false;

	if (wl->state == STA_UP && wl->owned && !wl->retained && !wl->failed) {
		if (wl->ptk)
			program_key(wl, wl->ptk_idx, NL80211_KEYTYPE_PAIRWISE, wl->bssid, NULL);
		for (int i = 0; i < 4; i++)
			if (wl->gtk & BIT(i))
				program_key(wl, i, NL80211_KEYTYPE_GROUP, NULL, NULL);
	}
	wl->ptk = false;
	wl->ptk_idx = 0;
	wl->gtk = 0;
}

/* cfg80211 checks PREV_BSSID before dispatching a userspace reassociation.
 * Do not pass keys, queued frames or an authorized port to the new peer.
 */
static int start_roam(struct mt6763_wlan *wl, const struct cfg80211_connect_params *sme)
{
	struct net_device *dev = wl->wdev.netdev;
	u8 del[8] = {}, abort[4] = {};

	if (!wl->calibrated || !sme->bssid || !sme->crypto.control_port ||
	    !port_open(wl) || wl->ssid_len != sme->ssid_len ||
	    memcmp(wl->ssid, sme->ssid, wl->ssid_len))
		return -EOPNOTSUPP;
	if (ether_addr_equal(sme->bssid, wl->bssid))
		return -EALREADY;

	netif_tx_disable(dev);
	if (!drain_tx(wl)) {
		netif_wake_queue(dev);
		return -EBUSY;
	}
	finish_rate_query(wl);
	wl->tx_rate = 0;
	wl->authorized = false;
	wl->pm_connected = false;
	wl->sleepy = false;
	retire_keys(wl);

	set_cmd(wl, CMD_PM_ABORT, abort, sizeof(abort));
	update_bss(wl, false);
	ether_addr_copy(del + 2, wl->bssid);
	set_cmd(wl, CMD_REMOVE_PEER, del, sizeof(del));
	ether_addr_copy(wl->previous, wl->bssid);
	wl->previous_channel = wl->channel;
	wl->reassoc = true;
	return 0;
}

static int join(struct wiphy *wiphy, struct net_device *dev,
		struct cfg80211_connect_params *sme)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);
	struct mt6763_candidate peer = {};
	u32 akm;
	int ret;

	guard(mutex)(&wl->lock);
	if (!wl->running || !wl->owned || wl->retained || wl->failed ||
	    wl->scan || (wl->state != STA_DOWN && wl->state != STA_UP))
		return -EBUSY;
	if (!sme->ssid_len || sme->ssid_len > sizeof(wl->ssid))
		return -EINVAL;
	if (sme->ie_len > MT6763_MAX_EXTRA_IE || !sme->privacy ||
	    sme->crypto.n_ciphers_pairwise != 1 ||
	    sme->crypto.ciphers_pairwise[0] != WLAN_CIPHER_SUITE_CCMP ||
	    sme->crypto.cipher_group != WLAN_CIPHER_SUITE_CCMP ||
	    sme->crypto.control_port_over_nl80211 ||
	    sme->crypto.control_port_ethertype != htons(ETH_P_PAE) ||
	    !rsn_selected(sme, &akm))
		return -EOPNOTSUPP;

	ret = select_peer(wl, sme, akm, &peer);
	if (ret)
		return ret;

	if (peer.use_ht && (cfg80211_find_ie(WLAN_EID_HT_CAPABILITY, sme->ie, sme->ie_len) ||
			    cfg80211_find_vendor_ie(0x0050f2, 2, sme->ie, sme->ie_len))) {
		ret = -EINVAL;
		goto put;
	}
	if (wl->state == STA_UP) {
		ret = start_roam(wl, sme);
		if (ret)
			goto put;
	}

	/* The scan entry can expire before authentication and association finish. */
	wl->join_bss = peer.bss;
	wl->mfp = sme->mfp == NL80211_MFP_REQUIRED;
	wl->external = akm == WLAN_AKM_SUITE_SAE &&
		       sme->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM;
	wl->ssid_len = sme->ssid_len;
	memcpy(wl->ssid, sme->ssid, sme->ssid_len);
	ether_addr_copy(wl->bssid, peer.bss->bssid);
	wl->channel = peer.channel;
	wl->dtim = peer.dtim;
	wl->cap = peer.cap;
	wl->rcpi = peer.rcpi;
	wl->interval = peer.interval;
	wl->oper = peer.oper;
	wl->basic = peer.basic;
	wl->erp = peer.erp;
	wl->use_ht = peer.use_ht;
	wl->ht = peer.ht;
	if (wl->use_ht) {
		u8 off[4] = {}, reject[4] = { 1 };

		/* No host reorder queues. Negotiate neither TX nor RX aggregation. */
		set_cmd(wl, CMD_TX_AMPDU, off, sizeof(off));
		set_cmd(wl, CMD_REJECT_ADDBA, reject, sizeof(reject));
	}
	build_assoc_ies(wl, sme);
	wl->authorized = !sme->crypto.control_port;
	wl->state = STA_CHANNEL;
	wl->deadline = jiffies + 3 * HZ;
	mod_delayed_work(system_dfl_wq, &wl->timeout, 3 * HZ);
	wl->token++;
	request_channel(wl, false);
	return 0;
put:
	cfg80211_put_bss(wiphy, peer.bss);
	return ret;
}

/* For a pending join, zero status here means no response with a status code. */
static void leave_status(struct mt6763_wlan *wl, u16 reason, bool local, u16 status,
			 enum nl80211_timeout_reason timeout)
{
	struct net_device *dev = wl->wdev.netdev;
	u8 del[8] = {}, abort[4] = {};

	if (wl->state == STA_DOWN)
		return;
	abort_scan(wl);
	cancel_delayed_work(&wl->timeout);
	netif_carrier_off(dev);
	netif_tx_disable(dev);
	skb_queue_purge(&wl->queue);
	wl->authorized = false;
	wl->pm_connected = false;
	wl->sleepy = false;
	if (wl->bss_seq) {
		wl->bss_seq = 0;
		complete(&wl->bss_done);
	}
	retire_keys(wl);
	wl->tx_rate = 0;
	finish_rate_query(wl);
	if (wl->state == STA_UP) {
		set_cmd(wl, CMD_PM_ABORT, abort, sizeof(abort));
		update_bss(wl, false);
		cfg80211_disconnected(dev, reason, NULL, 0, local, GFP_KERNEL);
	} else {
		request_channel(wl, true);
		cfg80211_put_bss(wl->wdev.wiphy, wl->join_bss);
		wl->join_bss = NULL;
		if (status)
			cfg80211_connect_result(dev, wl->bssid, NULL, 0, NULL, 0,
						status, GFP_KERNEL);
		else
			cfg80211_connect_timeout(dev, wl->bssid, NULL, 0, GFP_KERNEL, timeout);
	}
	if (wl->reassoc) {
		wl->reassoc = false;
		cfg80211_disconnected(dev, reason, NULL, 0, local, GFP_KERNEL);
	}
	if (wl->state >= STA_AUTH) {
		ether_addr_copy(del + 2, wl->bssid);
		set_cmd(wl, CMD_REMOVE_PEER, del, sizeof(del));
	}
	wl->state = STA_DOWN;
	wl->use_ht = false;
}

static void leave(struct mt6763_wlan *wl, u16 reason, bool local)
{
	leave_status(wl, reason, local, 0, NL80211_TIMEOUT_UNSPECIFIED);
}

static void join_timeout(struct mt6763_wlan *wl)
{
	enum nl80211_timeout_reason timeout = NL80211_TIMEOUT_UNSPECIFIED;

	if (wl->state == STA_AUTH)
		timeout = NL80211_TIMEOUT_AUTH;
	else if (wl->state == STA_ASSOC)
		timeout = NL80211_TIMEOUT_ASSOC;
	leave_status(wl, WLAN_REASON_UNSPECIFIED, true, 0, timeout);
}

static int external_auth(struct wiphy *wiphy, struct net_device *dev,
			 struct cfg80211_external_auth_params *params)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->failed || !wl->owned || wl->retained ||
	    !wl->authenticating || wl->state != STA_AUTH ||
	    !ether_addr_equal(params->bssid, wl->bssid) ||
	    params->ssid.ssid_len != wl->ssid_len ||
	    memcmp(params->ssid.ssid, wl->ssid, wl->ssid_len))
		return -ENOENT;
	if (time_after_eq(jiffies, wl->deadline)) {
		join_timeout(wl);
		return -ETIMEDOUT;
	}
	wl->authenticating = false;
	if (params->status) {
		leave_status(wl, WLAN_REASON_UNSPECIFIED, false, params->status,
			     NL80211_TIMEOUT_UNSPECIFIED);
		return 0;
	}
	wl->state = STA_ASSOC;
	mgmt_tx(wl, true);
	return 0;
}

static void channel_grant(struct mt6763_wlan *wl, const u8 *buf, int sz)
{
	unsigned long now = jiffies, delay;
	u32 interval;

	if (sz < 20 || wl->state != STA_CHANNEL || buf[8] || buf[9] != wl->token ||
	    buf[10] || buf[11] != wl->channel)
		return;

	/* Gen2 AIS leaves 10 ms to release the channel. The grant can
	 * shorten, but never extend, the original join deadline.
	 */
	interval = get_unaligned_le32(buf + 16);
	if (interval <= GEN2_GRANT_MARGIN_MS || time_after_eq(now, wl->deadline)) {
		join_timeout(wl);
		return;
	}
	delay = min(wl->deadline - now, msecs_to_jiffies(interval - GEN2_GRANT_MARGIN_MS));
	wl->deadline = now + delay;
	mod_delayed_work(system_dfl_wq, &wl->timeout, delay);
	update_peer(wl, 0);
	wl->state = STA_AUTH;
	/* The peer command sleeps while holding the same lock as the timer. */
	if (time_after_eq(jiffies, wl->deadline)) {
		join_timeout(wl);
	} else if (wl->external) {
		if (auth_request(wl, NL80211_EXTERNAL_AUTH_START))
			leave(wl, WLAN_REASON_UNSPECIFIED, true);
		else
			wl->authenticating = true;
	} else {
		mgmt_tx(wl, false);
	}
}

static void regulatory_changed(struct wiphy *wiphy, struct regulatory_request *request)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->state == STA_DOWN)
		return;
	for (int i = 0; i < ARRAY_SIZE(wl->channels); i++)
		if (wl->channels[i].hw_value == wl->channel &&
		    channel_allowed(wl, &wl->channels[i]))
			return;
	for (int i = 0; i < ARRAY_SIZE(wl->channels5); i++)
		if (wl->channels5[i].hw_value == wl->channel &&
		    channel_allowed(wl, &wl->channels5[i]))
			return;

	if (wl->retained) {
		/* Wake and retire the link once wake_sta() has reclaimed the HIF. */
		wl->pm_error = true;
		pm_wakeup_event(wl->dev, 1000);
		return;
	}
	leave(wl, WLAN_REASON_UNSPECIFIED, true);
}

/* Gen2 uses the station record and the Protected bit to select the PTK
 * for robust unicast management. Keep management traffic on the HIF.
 */
static void protected_tx(struct mt6763_wlan *wl, u8 subtype, u16 value, u16 id)
{
	u8 *f = wl->txbuf + HIF_TX_HDR_SIZE;

	memset(wl->txbuf, 0, HIF_TX_HDR_SIZE + 28);
	put_unaligned_le16(subtype | IEEE80211_FCTL_PROTECTED, f);
	ether_addr_copy(f + 4, wl->bssid);
	ether_addr_copy(f + 10, wl->wdev.netdev->dev_addr);
	ether_addr_copy(f + 16, wl->bssid);
	if (subtype == IEEE80211_STYPE_ACTION) {
		f[24] = WLAN_CATEGORY_SA_QUERY;
		f[25] = value;
		put_unaligned_le16(id, f + 26);
		send_mgmt(wl, 28);
	} else {
		put_unaligned_le16(value, f + 24);
		send_mgmt(wl, 26);
	}
}

static void sa_query_send(struct mt6763_wlan *wl)
{
	unsigned long now = jiffies;
	u16 id;

	if (!wl->sa_count)
		wl->sa_deadline = now + usecs_to_jiffies(1000 * 1024);
	if (time_after_eq(now, wl->sa_deadline)) {
		leave(wl, WLAN_REASON_PREV_AUTH_NOT_VALID, true);
		return;
	}
	if (wl->sa_count < ARRAY_SIZE(wl->sa_ids)) {
		get_random_bytes(&id, sizeof(id));
		wl->sa_ids[wl->sa_count++] = id;
		protected_tx(wl, IEEE80211_STYPE_ACTION, WLAN_ACTION_SA_QUERY_REQUEST, id);
	}
	mod_delayed_work(system_dfl_wq, &wl->sa_query,
			 min_t(unsigned long, wl->sa_deadline - now, usecs_to_jiffies(201 * 1024)));
}

static void sa_query_retry(struct work_struct *work)
{
	struct mt6763_wlan *wl = container_of(to_delayed_work(work), struct mt6763_wlan,
					      sa_query);

	guard(mutex)(&wl->lock);
	if (wl->running && wl->owned && !wl->failed && !wl->retained &&
	    wl->state == STA_UP && wl->mfp && wl->ptk && wl->sa_count)
		sa_query_send(wl);
}

static void sa_query_rx(struct mt6763_wlan *wl, const u8 *f)
{
	u16 id = get_unaligned_le16(f + 26);

	if (f[25] == WLAN_ACTION_SA_QUERY_REQUEST) {
		protected_tx(wl, IEEE80211_STYPE_ACTION, WLAN_ACTION_SA_QUERY_RESPONSE, id);
	} else if (f[25] == WLAN_ACTION_SA_QUERY_RESPONSE) {
		for (int i = 0; i < wl->sa_count; i++)
			if (wl->sa_ids[i] == id) {
				wl->sa_count = 0;
				cancel_delayed_work(&wl->sa_query);
				break;
			}
	}
}

static int disconnect_sta(struct wiphy *wiphy, struct net_device *dev, u16 reason)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	if (!wl->owned || wl->retained)
		return -EBUSY;
	if (wl->state == STA_UP && wl->mfp && wl->ptk && !wl->failed)
		protected_tx(wl, IEEE80211_STYPE_DEAUTH, reason, 0);
	leave(wl, reason, true);
	return 0;
}

static void mgmt_rx(struct mt6763_wlan *wl, const u8 *f, int len, u8 chan, u8 rcpi,
		    u8 security)
{
	struct net_device *dev = wl->wdev.netdev;
	u16 aid, status;
	u8 st, response;

	if (len < 24)
		return;
	st = f[0] & 0xfc;
	if (st == IEEE80211_STYPE_BEACON) {
		beacon(wl, f, len, chan, rcpi);
		return;
	}
	if (wl->state < STA_AUTH || chan != wl->channel ||
	    !ether_addr_equal(f + 16, wl->bssid) || !ether_addr_equal(f + 10, wl->bssid))
		return;
	if (wl->mfp && wl->state == STA_UP && wl->ptk &&
	    (st == IEEE80211_STYPE_DEAUTH || st == IEEE80211_STYPE_DISASSOC ||
	     st == IEEE80211_STYPE_ACTION)) {
		if (len < 26)
			return;
		if (is_broadcast_ether_addr(f + 4)) {
			if (st == IEEE80211_STYPE_ACTION || !valid_group_mgmt(wl, f, len))
				return;
		} else if (!ether_addr_equal(f + 4, dev->dev_addr)) {
			return;
		} else if ((security & BIT(6)) ||
			   !(get_unaligned_le16(f) & IEEE80211_FCTL_PROTECTED)) {
			/* Gen2 marks an unprotected robust unicast in HIF byte 11. */
			u16 reason = get_unaligned_le16(f + 24);

			if (st != IEEE80211_STYPE_ACTION && !wl->sa_count &&
			    (reason == WLAN_REASON_CLASS2_FRAME_FROM_NONAUTH_STA ||
			     reason == WLAN_REASON_CLASS3_FRAME_FROM_NONASSOC_STA))
				sa_query_send(wl);
			return;
		} else if (st == IEEE80211_STYPE_ACTION) {
			if (len >= 28 && f[24] == WLAN_CATEGORY_SA_QUERY)
				sa_query_rx(wl, f);
			return;
		}
	}
	if (st == IEEE80211_STYPE_DEAUTH || st == IEEE80211_STYPE_DISASSOC) {
		if (len < 26)
			return;
		/* An AP shutting down can dismiss all associated stations. */
		if (ether_addr_equal(f + 4, dev->dev_addr) ||
		    (wl->state == STA_UP && is_broadcast_ether_addr(f + 4)))
			leave(wl, get_unaligned_le16(f + 24), false);
		return;
	}
	if (len < 30 || !ether_addr_equal(f + 4, dev->dev_addr))
		return;
	/* A queued RX interrupt can run before the timeout work. */
	if (wl->state != STA_UP && time_after_eq(jiffies, wl->deadline)) {
		join_timeout(wl);
		return;
	}
	response = wl->reassoc ? IEEE80211_STYPE_REASSOC_RESP : IEEE80211_STYPE_ASSOC_RESP;
	if (st == IEEE80211_STYPE_AUTH && wl->state == STA_AUTH) {
		if (wl->external) {
			if (wl->authenticating && get_unaligned_le16(f + 24) == WLAN_AUTH_SAE &&
			    len <= IEEE80211_MAX_FRAME_LEN)
				cfg80211_rx_mgmt(&wl->wdev, wl->join_bss->channel->center_freq,
						 rcpi <= HIF_RX_RCPI_MAX ? rcpi / 2 - 110 : 0,
						 f, len, NL80211_RXMGMT_FLAG_EXTERNAL_AUTH);
			return;
		}
		if (get_unaligned_le16(f + 24) || get_unaligned_le16(f + 26) != 2)
			return;
		status = get_unaligned_le16(f + 28);
		if (status) {
			leave_status(wl, WLAN_REASON_UNSPECIFIED, false, status,
				     NL80211_TIMEOUT_UNSPECIFIED);
			return;
		}
		wl->state = STA_ASSOC;
		mgmt_tx(wl, true);
	} else if (wl->state == STA_ASSOC && st == response) {
		status = get_unaligned_le16(f + 26);
		aid = get_unaligned_le16(f + 28) & 0x3fff;
		if (status || !aid || aid > 2007 ||
		    !parse_rlm(f + 30, len - 30, chan, get_unaligned_le16(f + 24),
			       wl->use_ht, &wl->ht)) {
			leave_status(wl, WLAN_REASON_UNSPECIFIED, false,
				     status ?: WLAN_STATUS_UNSPECIFIED_FAILURE,
				     NL80211_TIMEOUT_UNSPECIFIED);
			return;
		}
		cancel_delayed_work(&wl->timeout);
		auth_tx_done(wl, false);
		wl->external = false;
		wl->state = STA_UP;
		wl->rate_refresh = jiffies;
		if (wl->use_ht)
			set_cmd(wl, CMD_WMM, wl->ht.wmm, sizeof(wl->ht.wmm));
		update_bss(wl, true);
		update_peer(wl, aid);
		request_channel(wl, true);
		wl->aid = aid;
		/* The cached TIM was only for the association listen interval. */
		wl->dtim = 0;
		wl->pm_connected = false;
		wl->ps_sent = -1;
		wl->sleepy = false;
		wl->sleepy_yes = 0;
		wl->sleepy_no = 0;
		wl->sleepy_bad = 0;
		wl->sleepy_bad_len = 0;
		/* Both notifications consume the selected BSS reference. */
		if (wl->reassoc) {
			struct cfg80211_roam_info info = {
				.links[0].bss = wl->join_bss,
				.req_ie = wl->ies,
				.req_ie_len = wl->ie_len,
				.resp_ie = f + 30,
				.resp_ie_len = len - 30,
			};

			cfg80211_roamed(dev, &info, GFP_KERNEL);
			wl->reassoc = false;
		} else {
			cfg80211_connect_bss(dev, wl->bssid, wl->join_bss, wl->ies, wl->ie_len,
					     f + 30, len - 30, WLAN_STATUS_SUCCESS, GFP_KERNEL,
					     NL80211_TIMEOUT_UNSPECIFIED);
		}
		wl->join_bss = NULL;
		netif_carrier_on(dev);
		netif_wake_queue(dev);
	}
}

static int program_key(struct mt6763_wlan *wl, u8 index, enum nl80211_key_type type, const u8 *addr,
		       struct key_params *params)
{
	bool pt = type == NL80211_KEYTYPE_PAIRWISE;
	u8 key[64] = { !!params, pt && params, pt };

	if (!wl->owned || wl->retained || wl->failed)
		return -EBUSY;
	if (type == NL80211_KEYTYPE_GROUP && index >= 4 && index <= 5 && pmf)
		return manage_igtk(wl, index, params);
	if (index > 3 || (!pt && type != NL80211_KEYTYPE_GROUP) || (pt && !addr))
		return -EINVAL;
	if (pt && !ether_addr_equal(addr, wl->bssid))
		return params ? -EINVAL : -ENOENT;
	/* A delete can name any slot, including a GTK already retired during
	 * rotation. Only remove the installed key matching this peer and index.
	 */
	if (!params && (pt ? !wl->ptk || wl->ptk_idx != index : !(wl->gtk & BIT(index))))
		return -ENOENT;
	if (params && (wl->state != STA_UP || params->cipher != WLAN_CIPHER_SUITE_CCMP ||
		       params->key_len != 16 || params->seq_len > 6 || params->seq_len < 0))
		return -EINVAL;
	/* Gen2 removal uses the slot and peer, with no TX or cipher flags.
	 * Group adds use broadcast, group removals leave the peer zeroed.
	 */
	if (pt)
		ether_addr_copy(key + 4, addr);
	else if (params)
		eth_broadcast_addr(key + 4);
	key[12] = index;
	if (params) {
		key[11] = 4; /* Gen2 CCMP key type */
		key[13] = params->key_len;
		memcpy(key + 16, params->key, params->key_len);
		if (params->seq_len)
			memcpy(key + 48, params->seq, params->seq_len);
	}
	set_cmd(wl, CMD_KEY, key, sizeof(key));
	memzero_explicit(key, sizeof(key));
	memzero_explicit(wl->txbuf, sizeof(wl->txbuf));
	if (pt) {
		wl->ptk = !!params;
		wl->ptk_idx = params ? index : 0;
	} else if (params) {
		wl->gtk |= BIT(index);
	} else {
		wl->gtk &= ~BIT(index);
	}
	return 0;
}

static int add_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link,
		   u8 index, enum nl80211_key_type type, const u8 *addr, struct key_params *params)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	return program_key(wl, index, type, addr, params);
}

static int del_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link,
		   u8 index, enum nl80211_key_type type, const u8 *addr)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	if (wl->state != STA_UP)
		return -ENOENT;
	return program_key(wl, index, type, addr, NULL);
}

static int default_key(struct wiphy *wiphy, struct net_device *dev, int link,
		       u8 index, bool unicast, bool multicast)
{
	return index < 4 ? 0 : -EINVAL;
}

static int default_mgmt_key(struct wiphy *wiphy, struct wireless_dev *wdev, int link, u8 index)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	/* In station mode only the AP transmits group management frames. */
	if (index < 4 || index > 5 || !wl->igtk[index - 4].tfm)
		return -ENOENT;
	return 0;
}

static int change_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			  const u8 *mac, struct station_parameters *params)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	if (params->sta_flags_mask != BIT(NL80211_STA_FLAG_AUTHORIZED))
		return -EOPNOTSUPP;

	guard(mutex)(&wl->lock);
	if (!wl->owned || wl->retained || wl->state != STA_UP || !ether_addr_equal(mac, wl->bssid))
		return -ENOENT;
	wl->authorized = params->sta_flags_set & BIT(NL80211_STA_FLAG_AUTHORIZED);
	return 0;
}

static bool station_matches(struct mt6763_wlan *wl, const u8 *mac)
{
	return wl->running && wl->owned && !wl->retained && wl->state == STA_UP &&
	       ether_addr_equal(mac, wl->bssid);
}

static int get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
		       const u8 *mac, struct station_info *sinfo)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);
	bool query = false, timeout = false;

	/* cfg80211 serializes readers with the wiphy mutex. Only the IRQ
	 * path may consume events while the interface is running.
	 */
	scoped_guard(mutex, &wl->lock) {
		if (!station_matches(wl, mac))
			return -ENOENT;
		if (port_open(wl) && time_after_eq(jiffies, wl->rate_refresh)) {
			wl->rate_refresh = jiffies + HZ;
			wl->tx_rate = 0;
			reinit_completion(&wl->rate_done);
			wl->rate_seq = send_cmd(wl, CMD_LINK_QUALITY, false, NULL, 0);
			query = true;
		}
	}
	if (query)
		timeout = !wait_for_completion_timeout(&wl->rate_done, msecs_to_jiffies(100));

	guard(mutex)(&wl->lock);
	if (timeout) {
		wl->rate_seq = 0;
		wl->tx_rate = 0;
	}
	if (!station_matches(wl, mac))
		return -ENOENT;
	sinfo->filled = BIT_ULL(NL80211_STA_INFO_SIGNAL) | BIT_ULL(NL80211_STA_INFO_STA_FLAGS);
	sinfo->signal = wl->rcpi / 2 - 110;
	sinfo->sta_flags.mask = BIT(NL80211_STA_FLAG_AUTHORIZED);
	sinfo->sta_flags.set = port_open(wl) ? sinfo->sta_flags.mask : 0;
	if (wl->mfp && wl->ptk && has_igtk(wl)) {
		sinfo->sta_flags.mask |= BIT(NL80211_STA_FLAG_MFP);
		sinfo->sta_flags.set |= BIT(NL80211_STA_FLAG_MFP);
	}
	if (port_open(wl) && wl->tx_rate) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);
		sinfo->txrate.legacy = wl->tx_rate;
	}
	return 0;
}

static int dump_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			int idx, u8 *mac, struct station_info *sinfo)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	if (idx)
		return -ENOENT;
	scoped_guard(mutex, &wl->lock)
		ether_addr_copy(mac, wl->bssid);
	return get_station(wiphy, wdev, mac, sinfo);
}

static void scan_cancel(struct wiphy *wiphy, struct wireless_dev *wdev);
static int suspend_sta(struct wiphy *wiphy, struct cfg80211_wowlan *wow);
static int resume_sta(struct wiphy *wiphy);

static void set_wakeup(struct wiphy *wiphy, bool enabled)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	device_set_wakeup_enable(wl->dev, enabled);
}

static const struct wiphy_wowlan_support wake_support = {
	.flags = WIPHY_WOWLAN_ANY,
};

static const struct cfg80211_ops station_ops = {
	.set_wakeup = set_wakeup,
	.set_power_mgmt = power_mgmt,
	.suspend = suspend_sta,
	.resume = resume_sta,
	.scan = start_scan,
	.abort_scan = scan_cancel,
	.connect = join,
	.external_auth = external_auth,
	.mgmt_tx = auth_tx,
	.disconnect = disconnect_sta,
	.change_station = change_station,
	.get_station = get_station,
	.dump_station = dump_station,
	.add_key = add_key,
	.del_key = del_key,
	.set_default_key = default_key,
	.set_default_mgmt_key = default_mgmt_key,
};

/* Firmware reports 500 kbit/s units without a rate index or GI. */
static u16 link_bitrate(struct mt6763_wlan *wl, u16 speed)
{
	static const u8 ht_rates[] = { 13, 26, 39, 52, 78, 104, 117, 130 };

	if (wl->use_ht)
		for (unsigned int i = 0; i < ARRAY_SIZE(ht_rates); i++)
			if (speed == ht_rates[i])
				return speed * 5;
	for (unsigned int i = 0; i < ARRAY_SIZE(rates); i++) {
		if (speed == rates[i] && (wl->oper & BIT(wl->rates[i].hw_value)))
			return speed * 5;
	}
	return 0;
}

static void receive_link_quality(struct mt6763_wlan *wl, const u8 *buf, int sz)
{
	if (!wl->rate_seq || buf[5] != wl->rate_seq || wl->state != STA_UP)
		return;

	/* The extended event carries a second, independent P2P result.
	 * Use the station half only when firmware marked it ready.
	 */
	if (sz != 14 && (sz != 20 || buf[13] != 1))
		return;

	wl->tx_rate = link_bitrate(wl, get_unaligned_le16(buf + 10));
	finish_rate_query(wl);
}

static void receive_event(struct mt6763_wlan *wl, u8 *buf, int sz)
{
	switch (buf[4]) {
	case EVT_SLEEPY:
		if (sz != 12 || buf[8] > 1) {
			wl->sleepy_bad++;
			wl->sleepy_bad_len = sz;
			wl->sleepy = false;
			break;
		}
		wl->sleepy = buf[8];
		if (wl->sleepy)
			wl->sleepy_yes++;
		else
			wl->sleepy_no++;
		break;
	case EVT_AIS:
		if (sz == 20 && wl->bss_seq && buf[5] == wl->bss_seq) {
			wl->bss_ok = !get_unaligned_le32(buf + 8) &&
				     !get_unaligned_le32(buf + 12) && buf[16] == 1;
			wl->bss_seq = 0;
			complete(&wl->bss_done);
		}
		break;
	case EVT_LINK_QUALITY:
		receive_link_quality(wl, buf, sz);
		break;
	case EVT_SCAN_DONE:
		if (sz >= 9 && buf[8] == wl->token)
			scan_done(wl, false);
		break;
	case EVT_CHANNEL:
		channel_grant(wl, buf, sz);
		break;
	case EVT_TX_DONE:
		if (sz >= 10 && buf[8] == wl->auth_seq)
			auth_tx_done(wl, !buf[9]);
		break;
	case EVT_ADDBA:
		if (sz == 16 && !buf[8] && wl->use_ht)
			leave(wl, WLAN_REASON_UNSPECIFIED, true);
		break;
	case EVT_BEACON_TIMEOUT:
		if (sz == 12 && !buf[8] && wl->state == STA_UP)
			leave(wl, WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY, false);
		break;
	case EVT_RESULT:
		if (sz >= 10 && buf[9]) {
			dev_warn_ratelimited(wl->dev, "command %#x failed (%u)\n",
					     buf[8], buf[9]);
			if (buf[8] == CMD_PS || buf[8] == CMD_IP || buf[8] == CMD_SUSPEND ||
			    buf[8] == CMD_PM_CONNECTED || buf[8] == CMD_PM_ABORT ||
			    buf[8] == CMD_RX_FILTER || buf[8] == CMD_MCAST) {
				if (!wl->pm_error && wl->pm_connected)
					set_ps(wl, 0);
				/* Keep the requested profile for the next firmware start. */
				wl->pm_connected = false;
				wl->pm_error = true;
				if (buf[8] == CMD_RX_FILTER || buf[8] == CMD_MCAST)
					wl->rx_filter_failed = true;
			}
			/* Setup failures can precede the first channel request. */
			if (buf[8] == CMD_NVRAM || buf[8] == CMD_TX_POWER ||
			    buf[8] == CMD_EFUSE || buf[8] == CMD_DOMAIN) {
				wl->band2_failed = true;
				wl->band5_failed = true;
			} else if (buf[8] == CMD_EDGE) {
				wl->band2_failed = true;
			} else if (buf[8] == CMD_EDGE_5G || buf[8] == CMD_BAND) {
				wl->band5_failed = true;
			}
			if (buf[8] == CMD_KEY || buf[8] == CMD_RLM ||
			    (wl->channel > 14 ? wl->band5_failed : wl->band2_failed) ||
			    (wl->use_ht && (buf[8] == CMD_TX_AMPDU || buf[8] == CMD_REJECT_ADDBA ||
					    buf[8] == CMD_WMM)))
				leave(wl, WLAN_REASON_UNSPECIFIED, true);
			if (sz == 12 && buf[8] == CMD_LINK_QUALITY && buf[5] == wl->rate_seq)
				finish_rate_query(wl);
		}
		break;
	}
}

/* Keep firmware, command and event ports on PIO. A timeout after launch
 * leaves an unknown FIFO position, so only retry a pre-launch refusal.
 */
static int data_transfer(struct mt6763_wlan *wl, u32 port, void *buf, int n, bool write)
{
	int ret;

	lockdep_assert_held(&wl->lock);
	if (wl->dma.buf && !(port & 1) && n >= 128 && port_open(wl)) {
		ret = mt6763_dma_transfer(&wl->dma, port, buf, ALIGN(n, 4), write);
		if (!ret) {
			if (write)
				wl->dma_tx++;
			else
				wl->dma_rx++;
			return 0;
		}
		if (ret != -EAGAIN) {
			wl->failed = true;
			dev_err(wl->dev, "WLAN DMA transfer failed: %d\n", ret);
			return ret;
		}
		wl->dma_fallback++;
	}
	transfer(wl->regs, port, buf, n, write);
	return 0;
}

static void receive(struct mt6763_wlan *wl, int port, int len)
{
	struct net_device *dev = wl->wdev.netdev;
	u8 *buf = wl->rxbuf;
	struct sk_buff *skb;
	int hdr, type, sz;
	bool eap;

	if (len < 8 || ALIGN(len, 4) + 4 > sizeof(wl->rxbuf)) {
		wl->failed = true;
		return;
	}
	if (data_transfer(wl, 2 + port, buf, ALIGN(len, 4) + 4, false)) {
		dev->stats.rx_errors++;
		return;
	}
	sz = get_unaligned_le16(buf);
	type = buf[2] & HIF_RX_TYPE;
	if (sz > len || sz < 8)
		return;
	if (type == 1) {
		receive_event(wl, buf, sz);
		return;
	}
	hdr = HIF_RX_HDR_SIZE + (buf[4] & 3);
	if (sz < hdr + ETH_HLEN)
		return;
	if (type == 3) {
		mgmt_rx(wl, buf + hdr, sz - hdr, buf[10] > 241 ? buf[10] - 241 : buf[10],
			buf[9], buf[11]);
		return;
	}
	if (type != 0 || wl->state != STA_UP || (buf[5] & (HIF_RX_NET_IDX | HIF_RX_80211)))
		return;
	if (buf[5] & BIT(1) || buf[7] & BIT(7)) {
		dev->stats.rx_dropped++;
		return;
	}
	eap = get_unaligned_be16(buf + hdr + 12) == ETH_P_PAE;

	/* Gen2 signals a protected RX frame independently of the TX cipher id. */
	if (!eap && (!port_open(wl) ||
		     (is_multicast_ether_addr(buf + hdr) && !wl->gtk) ||
		     FIELD_GET(HIF_RX_SEC_MODE, buf[2]) != 1)) {
		dev->stats.rx_dropped++;
		return;
	}
	if (buf[9] <= HIF_RX_RCPI_MAX)
		wl->rcpi = buf[9];
	skb = netdev_alloc_skb_ip_align(dev, sz - hdr);
	if (!skb)
		return;
	skb_put_data(skb, buf + hdr, sz - hdr);
	skb->protocol = eth_type_trans(skb, dev);
	if (skb->pkt_type == PACKET_MULTICAST)
		dev->stats.multicast++;
	dev->stats.rx_packets++;
	dev->stats.rx_bytes += sz - hdr;
	netif_rx(skb);
}

static void transmit(struct mt6763_wlan *wl, struct sk_buff *skb)
{
	struct net_device *dev = wl->wdev.netdev;
	u8 *buf = wl->txbuf;
	bool eap = skb->protocol == htons(ETH_P_PAE);
	int len = HIF_TX_HDR_SIZE + skb->len;

	if (wl->state != STA_UP || skb->len < ETH_HLEN || len > 1600)
		goto drop;
	if (!eap && !port_open(wl)) {
		dev_dbg(wl->dev, "dropping data before port authorization\n");
		goto drop;
	}
	memset(buf, 0, ALIGN(len, 4));
	put_unaligned_le16(len, buf);
	buf[2] = 14;
	buf[3] = eap ? 16 : 4;
	buf[4] = ETH_HLEN;
	buf[5] = eap ? HIF_TX_EAPOL : 0;
	buf[11] = HIF_TX_BURST_END;
	buf[13] = eap ? 12 : 0;
	if (skb_copy_bits(skb, 0, buf + HIF_TX_HDR_SIZE, skb->len))
		goto drop;
	if (data_transfer(wl, eap, buf, len, true))
		goto drop;
	if (eap)
		wl->control++;
	else
		wl->outstanding++;
	dev->stats.tx_packets++;
	dev->stats.tx_bytes += skb->len;
	goto free;
drop:
	dev->stats.tx_dropped++;
free:
	consume_skb(skb);
}

static void scan_cancel(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	abort_scan(wl);
}

static void request_timeout(struct work_struct *work)
{
	struct mt6763_wlan *wl = container_of(to_delayed_work(work), struct mt6763_wlan,
					      timeout);

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->retained || time_before(jiffies, wl->deadline))
		return;

	abort_scan(wl);
	if (wl->state != STA_UP)
		join_timeout(wl);
}

static void stop_failed_hif(struct mt6763_wlan *wl)
{
	disable_irq_nosync(wl->irq);
	wl->owned = false;
	scan_done(wl, true);
	leave(wl, WLAN_REASON_UNSPECIFIED, true);
	dev_err(wl->dev, "WLAN HIF failed, stopping interface\n");
}

static irqreturn_t mt6763_wlan_irq(int irq, void *data)
{
	struct mt6763_wlan *wl = data;

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->failed)
		return IRQ_HANDLED;
	if (wl->retained) {
		if (!wl->wake_pending) {
			wl->wake_pending = true;
			disable_irq_nosync(wl->irq);
			pm_wakeup_event(wl->dev, 1000);
		}
		return IRQ_HANDLED;
	}

	readl(wl->regs + WHISR);
	for (int i = 0; i < 32; i++) {
		u32 rxlen = readl(wl->regs + WRPLR);

		if (!rxlen)
			break;
		if (rxlen & 0xffff)
			receive(wl, 0, rxlen & 0xffff);
		if (!wl->failed && rxlen >> 16)
			receive(wl, 1, rxlen >> 16);
		if (wl->failed) {
			stop_failed_hif(wl);
			break;
		}
	}
	return IRQ_HANDLED;
}

static void tx_work(struct work_struct *work)
{
	struct mt6763_wlan *wl = container_of(to_delayed_work(work), struct mt6763_wlan, tx);
	struct net_device *dev = wl->wdev.netdev;
	struct sk_buff *skb;
	u32 releases;

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->retained || wl->state != STA_UP)
		return;

	/* Use a small window of the best-effort traffic class. Its credit
	 * count occupies the second byte of the read-to-clear release word.
	 */
	releases = (readl(wl->regs + WTSR0) >> 8) & 0xff;
	collect_control(wl);
	wl->outstanding -= min(wl->outstanding, releases);
	for (int i = 0; i < 4 && wl->outstanding < 4; i++) {
		skb = skb_dequeue(&wl->queue);
		if (!skb)
			break;
		transmit(wl, skb);
		if (wl->failed) {
			stop_failed_hif(wl);
			return;
		}
	}
	if (netif_device_present(dev) && netif_queue_stopped(dev) && skb_queue_len(&wl->queue) < 16)
		netif_wake_queue(dev);
	if (!skb_queue_empty(&wl->queue))
		schedule_delayed_work(&wl->tx, 1);
}

static netdev_tx_t queue_tx(struct sk_buff *skb, struct net_device *dev)
{
	struct mt6763_wlan *wl = wiphy_priv(dev->ieee80211_ptr->wiphy);

	skb_queue_tail(&wl->queue, skb);
	if (skb_queue_len(&wl->queue) >= 32)
		netif_stop_queue(dev);
	schedule_delayed_work(&wl->tx, 0);
	return NETDEV_TX_OK;
}

static void stop_fw(struct mt6763_wlan *wl)
{
	u8 stop[4] = { 1 };
	u32 v;

	if (readl(wl->regs + WCIR) & READY) {
		set_cmd(wl, CMD_POWER, stop, sizeof(stop));
		if (readl_poll_timeout(wl->regs + WCIR, v, !(v & READY), 1000, 1000000))
			dev_err(wl->dev, "WLAN shutdown timed out\n");
	}
	writel(OWN, wl->regs + WHLPCR);
	wl->owned = false;
	wl->power->disable(wl->dev->parent);
}

/* A failed stop can leave the power vote pinned until DMA really stops.
 * Recheck on suspend as well as open so a down interface can stay down.
 */
static int reap_stopped_dma(struct mt6763_wlan *wl)
{
	lockdep_assert_held(&wl->lock);
	if (!wl->dma.active)
		return 0;
	if (!mt6763_dma_idle(&wl->dma))
		return -EBUSY;
	wl->power->disable(wl->dev->parent);
	return 0;
}

static int enable_sta(struct mt6763_wlan *wl)
{
	int ret;

	guard(mutex)(&wl->lock);
	ret = reap_stopped_dma(wl);
	if (ret)
		return ret;
	ret = wl->power->enable(wl->dev->parent);
	if (ret)
		return ret;

	ret = start_fw(wl);
	if (ret) {
		if (!wl->owned)
			wl->power->disable(wl->dev->parent);
		else
			stop_fw(wl);
		return dev_err_probe(wl->dev, ret, "WLAN startup failed\n");
	}

	wl->dma_generation++;
	wl->dma_tx = 0;
	wl->dma_rx = 0;
	wl->dma_fallback = 0;
	wl->outstanding = 0;
	wl->control = 0;
	wl->pm_error = false;
	wl->rx_filter_failed = false;
	memset(wl->mc_list, 0, sizeof(wl->mc_list));
	wl->sleepy = false;
	setup_radio(wl, wl->nv);
	wl->running = true;
	/* Normal open queues the callback. A firmware restart needs a replay. */
	if (wl->wdev.netdev->flags & IFF_UP)
		configure_rx_mode(wl, NULL, false);
	enable_irq(wl->irq);
	writel(HIF_INT_ENABLE, wl->regs + WHLPCR);
	netif_start_queue(wl->wdev.netdev);
	return 0;
}

static void disable_sta(struct mt6763_wlan *wl)
{
	scoped_guard(mutex, &wl->lock) {
		wl->running = false;
		if (!wl->failed) {
			writel(HIF_INT_DISABLE, wl->regs + WHLPCR);
			disable_irq_nosync(wl->irq);
		}
	}
	synchronize_irq(wl->irq);
	netif_tx_disable(wl->wdev.netdev);
	cancel_delayed_work_sync(&wl->timeout);
	cancel_delayed_work_sync(&wl->sa_query);
	cancel_delayed_work_sync(&wl->tx);

	guard(mutex)(&wl->lock);
	abort_scan(wl);
	leave(wl, WLAN_REASON_DEAUTH_LEAVING, true);
	skb_queue_purge(&wl->queue);
	if (wl->dma.buf)
		dev_info(wl->dev, "DMA frames RX %llu TX %llu PIO fallback %llu\n",
			 wl->dma_rx, wl->dma_tx, wl->dma_fallback);
	if (!wl->failed) {
		active(wl, false);
		stop_fw(wl);
	} else if (mt6763_dma_idle(&wl->dma)) {
		wl->power->disable(wl->dev->parent);
	} else {
		dev_err(wl->dev, "WLAN DMA stuck, holding power\n");
	}
	memzero_explicit(wl->rxbuf, sizeof(wl->rxbuf));
	memzero_explicit(wl->txbuf, sizeof(wl->txbuf));
}

static bool can_retain(struct mt6763_wlan *wl)
{
	return wl->running && wl->owned && !wl->failed && !wl->pm_error &&
	       wl->state == STA_UP && port_open(wl) && wl->gtk && !wl->sa_count &&
	       wl->pm_connected && wl->dtim && !wl->rate_seq && !wl->scan;
}

static int check_bss(struct mt6763_wlan *wl)
{
	u8 query[12] = {};
	int ret;

	lockdep_assert_held(&wl->lock);
	if (!can_retain(wl))
		return -ENOLINK;
	reinit_completion(&wl->bss_done);
	wl->bss_ok = false;
	wl->bss_seq = send_cmd(wl, CMD_AIS, false, query, sizeof(query));
	mutex_unlock(&wl->lock);
	ret = wait_for_completion_timeout(&wl->bss_done, msecs_to_jiffies(250));
	mutex_lock(&wl->lock);
	wl->bss_seq = 0;
	if (!ret)
		return -ETIMEDOUT;
	return wl->bss_ok && can_retain(wl) ? 0 : -ENOLINK;
}

/* inet_select_addr() can fall back to another interface, including USB. */
static __be32 station_ipv4(struct net_device *dev)
{
	struct in_device *in_dev;
	struct in_ifaddr *ifa;

	guard(rcu)();
	in_dev = __in_dev_get_rcu(dev);
	if (!in_dev)
		return 0;

	in_dev_for_each_ifa_rcu(ifa, in_dev) {
		if (ifa->ifa_scope <= RT_SCOPE_LINK &&
		    !(READ_ONCE(ifa->ifa_flags) & IFA_F_SECONDARY) &&
		    ifa->ifa_local)
			return ifa->ifa_local;
	}
	return 0;
}

static void firmware_sleep(struct mt6763_wlan *wl, bool sleep)
{
	u8 state[4] = { sleep };
	u8 list[8] = {};

	if (sleep) {
		__be32 ip = station_ipv4(wl->wdev.netdev);

		if (ip) {
			list[1] = 1;
			memcpy(list + 4, &ip, sizeof(ip));
		}
	} else {
		wl->sleepy = false;
	}
	set_cmd(wl, CMD_IP, list, sizeof(list));
	set_cmd(wl, CMD_SUSPEND, state, sizeof(state));
}

/* The low byte of WTSR1 contains TC4 releases. Data and control
 * completions are read-to-clear. Never relinquish the HIF mid-frame.
 */
static bool drain_tx(struct mt6763_wlan *wl)
{
	unsigned int released = (readl(wl->regs + WTSR0) >> 8) & 0xff;

	wl->outstanding -= min(wl->outstanding, released);
	collect_control(wl);
	return !wl->outstanding && !wl->control && skb_queue_empty(&wl->queue);
}

/* Ownership or the parent power check failed. Do not touch the HIF,
 * including the usual peer removal and firmware power-down commands.
 */
static int lost_hif(struct mt6763_wlan *wl, int error)
{
	struct net_device *ndev = wl->wdev.netdev;
	bool connected = wl->state == STA_UP;

	if (!wl->failed && !wl->wake_pending)
		disable_irq_nosync(wl->irq);
	wl->failed = true;
	wl->running = false;
	wl->owned = false;
	wl->retained = false;
	wl->wake_pending = false;
	netif_carrier_off(ndev);
	wl->state = STA_DOWN;
	wl->authorized = false;
	retire_keys(wl);
	wl->pm_connected = false;
	mutex_unlock(&wl->lock);
	synchronize_irq(wl->irq);
	cancel_delayed_work_sync(&wl->timeout);
	cancel_delayed_work_sync(&wl->sa_query);
	cancel_delayed_work_sync(&wl->tx);
	mutex_lock(&wl->lock);
	skb_queue_purge(&wl->queue);
	memzero_explicit(wl->rxbuf, sizeof(wl->rxbuf));
	memzero_explicit(wl->txbuf, sizeof(wl->txbuf));
	if (mt6763_dma_idle(&wl->dma))
		wl->power->disable(wl->dev->parent);
	if (connected)
		cfg80211_disconnected(ndev, WLAN_REASON_UNSPECIFIED, NULL, 0, true, GFP_KERNEL);
	netif_device_attach(ndev);
	netif_tx_disable(ndev);
	return error;
}

/* Gen2 reissues the host request every 200 ms during firmware wakeup. */
static int reclaim_hif(struct mt6763_wlan *wl)
{
	u32 v;

	for (int i = 0; i < 10; i++) {
		writel(GET_OWN, wl->regs + WHLPCR);
		if (!readl_poll_timeout(wl->regs + WHLPCR, v, v & OWN, 1000, 200000))
			return 0;
	}
	return -ETIMEDOUT;
}

/* A list replacement can take three of the four TC4 buffers (clear,
 * populate, filter). Let firmware return enough credits between batches
 * while the station is detached. WTSR1 is read-to-clear.
 */
static bool pm_command_room(struct mt6763_wlan *wl)
{
	lockdep_assert_held(&wl->lock);
	if (!wl->owned || wl->failed)
		return false;
	for (int i = 0; wl->control > 1; i++) {
		if (i == 50)
			return false;
		usleep_range(1000, 1500);
		collect_control(wl);
	}
	return true;
}

static int sleep_sta(struct mt6763_wlan *wl)
{
	struct device *dev = wl->dev;
	struct net_device *ndev = wl->wdev.netdev;
	unsigned int refusals = 0, polls = 0;
	bool before_ais, after_ais;
	u32 rx = 0, v;
	u8 dtim;
	int ret;

	guard(mutex)(&wl->lock);
	if (!device_may_wakeup(dev))
		return 1;
	if (!can_retain(wl)) {
		dev_info_ratelimited(dev, "WLAN retention unavailable: PM %d, DTIM %u, error %d\n",
				     wl->pm_connected, wl->dtim, wl->pm_error);
		return 1;
	}
	/* Stop new submissions before the last TX credit check. Give the
	 * worker and IRQ thread a chance to finish frames already queued.
	 */
	netif_device_detach(ndev);
	netif_tx_disable(ndev);
	for (int i = 0; !drain_tx(wl); i++) {
		if (i == 50) {
			dev_info_ratelimited(dev, "WLAN retention unavailable: TX pending\n");
			goto attach;
		}
		mutex_unlock(&wl->lock);
		usleep_range(2000, 3000);
		mutex_lock(&wl->lock);
		if (!can_retain(wl))
			goto attach;
	}
	ret = mt6763_consys_wlan_retain(dev->parent);
	if (ret == -EAGAIN)
		goto attach;
	if (ret)
		return lost_hif(wl, ret);
	/* Gen2 can stop reporting sleepy once CMD_SUSPEND is sent.
	 * Request FAST while awake and let the IRQ thread collect a fresh
	 * indication. The AIS query can also deliver it. Neither a stale
	 * indication nor a successful command submission grants ownership.
	 */
	before_ais = wl->sleepy;
	wl->sleepy = false;
	dtim = wl->dtim;
	set_ps(wl, 2);
	for (int i = 0; i < 200 && !wl->sleepy; i++) {
		mutex_unlock(&wl->lock);
		usleep_range(2000, 3000);
		mutex_lock(&wl->lock);
		if (!can_retain(wl))
			goto release;
		if (wl->dtim != dtim || wl->ps_sent != 2)
			break;
	}
	ret = check_bss(wl);
	after_ais = wl->sleepy;
	if (ret) {
		dev_info_ratelimited(dev, "WLAN association query failed: %d\n", ret);
		goto release;
	}

	if (!pm_command_room(wl))
		goto stalled;
	ret = enable_irq_wake(wl->irq);
	if (ret) {
		dev_info_ratelimited(dev, "WLAN wake setup failed: %d\n", ret);
		goto release;
	}
	configure_rx_mode(wl, NULL, true);
	if (!pm_command_room(wl)) {
		disable_irq_wake(wl->irq);
		goto stalled;
	}
	if (wl->dtim != dtim || wl->ps_sent != 2) {
		wl->sleepy = false;
		dtim = wl->dtim;
		set_ps(wl, 2);
	}
	firmware_sleep(wl, true);
	/* While the IRQ thread receives the sleepy event, a beacon can
	 * change the DTIM and reapply the awake profile. Only hand off
	 * with the schedule and FAST profile used for this sleep request.
	 */
	while (polls < 100) {
		polls++;
		mutex_unlock(&wl->lock);
		usleep_range(2000, 3000);
		mutex_lock(&wl->lock);
		if (!can_retain(wl) || wl->dtim != dtim || wl->ps_sent != 2)
			break;
		rx = readl(wl->regs + WRPLR);
		if (wl->sleepy && drain_tx(wl) && !rx) {
			writel(OWN, wl->regs + WHLPCR);
			v = readl(wl->regs + WHLPCR);
			if (!(v & OWN)) {
				wl->owned = false;
				wl->retained = true;
				dev_info(dev, "WLAN station handed to firmware\n");
				return 0;
			}
			/* Cancel a refused handoff before any more HIF accesses. */
			ret = reclaim_hif(wl);
			if (ret) {
				disable_irq_wake(wl->irq);
				mt6763_consys_wlan_release(dev->parent);
				return lost_hif(wl, ret);
			}
			if (++refusals == 2)
				break;
		}
	}
	dev_info_ratelimited(dev,
			     "WLAN handoff failed: sleepy %d, TX %u/%u, RX %d, refusals %u, pre/post AIS %d/%d, yes/no/bad %u/%u/%u, bad size %u, polls %u\n",
			     wl->sleepy, wl->outstanding, wl->control, !!rx, refusals,
			     before_ais, after_ais, wl->sleepy_yes, wl->sleepy_no,
			     wl->sleepy_bad, wl->sleepy_bad_len, polls);
	disable_irq_wake(wl->irq);
	if (!pm_command_room(wl))
		goto stalled;
	firmware_sleep(wl, false);
	if (suppress_mdns) {
		/* The caller can abort suspend before the fallback restart. */
		if (!pm_command_room(wl))
			goto stalled;
		configure_rx_mode(wl, NULL, false);
		if (!pm_command_room(wl))
			goto stalled;
	}
release:
	if (wl->state == STA_UP && !wl->pm_error)
		set_ps(wl, wl->ps);
	ret = mt6763_consys_wlan_release(dev->parent);
	if (ret)
		return lost_hif(wl, ret);
attach:
	netif_device_attach(ndev);
	/* Request cfg80211's normal disconnect + suspend path. */
	dev_info_ratelimited(dev, "WLAN retention unavailable, disconnecting\n");
	return 1;
stalled:
	ret = mt6763_consys_wlan_release(dev->parent);
	return lost_hif(wl, ret ?: -ETIMEDOUT);
}

static int wake_sta(struct mt6763_wlan *wl)
{
	struct net_device *ndev = wl->wdev.netdev;
	int ret;

	guard(mutex)(&wl->lock);
	disable_irq_wake(wl->irq);
	ret = mt6763_consys_wlan_release(wl->dev->parent);
	if (!ret)
		ret = reclaim_hif(wl);
	wl->retained = false;
	if (ret)
		return lost_hif(wl, ret);

	wl->owned = true;
	if (wl->wake_pending) {
		wl->wake_pending = false;
		enable_irq(wl->irq);
	}
	ret = check_bss(wl);
	/* The IRQ thread can stop the HIF while check_bss() drops the lock. */
	if (wl->failed || !wl->owned)
		return lost_hif(wl, -EIO);
	if (!pm_command_room(wl))
		return lost_hif(wl, -ETIMEDOUT);
	firmware_sleep(wl, false);
	if (!ret && !wl->pm_error) {
		set_ps(wl, wl->ps);
		dev_info(wl->dev, "WLAN station retained\n");
	} else {
		leave(wl, WLAN_REASON_UNSPECIFIED, false);
		dev_info(wl->dev, "WLAN station lost during suspend\n");
	}
	if (!pm_command_room(wl))
		return lost_hif(wl, -ETIMEDOUT);
	netif_device_attach(ndev);
	/* Address updates while detached did not schedule an RX mode change. */
	configure_rx_mode(wl, NULL, false);
	if (wl->state != STA_UP)
		netif_tx_disable(ndev);
	return 0;
}

static int open_sta(struct net_device *dev)
{
	return enable_sta(wiphy_priv(dev->ieee80211_ptr->wiphy));
}

static int stop_sta(struct net_device *dev)
{
	struct mt6763_wlan *wl = wiphy_priv(dev->ieee80211_ptr->wiphy);

	if (wl->retained)
		wake_sta(wl);
	if (wl->running)
		disable_sta(wl);
	wl->suspended = false;
	return 0;
}

static int suspend_sta(struct wiphy *wiphy, struct cfg80211_wowlan *wow)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	if (wow && wow->any)
		return sleep_sta(wl);
	wl->suspended = wl->running;
	if (!wl->running) {
		guard(mutex)(&wl->lock);
		return reap_stopped_dma(wl);
	}
	disable_sta(wl);
	return 0;
}

static int resume_sta(struct wiphy *wiphy)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	if (wl->retained)
		return wake_sta(wl);
	if (!wl->suspended)
		return 0;
	wl->suspended = false;
	return enable_sta(wl);
}

static const struct net_device_ops net_ops = {
	.ndo_open = open_sta,
	.ndo_stop = stop_sta,
	.ndo_start_xmit = queue_tx,
	.ndo_set_rx_mode_async = station_rx_mode,
	.ndo_set_mac_address = eth_mac_addr,
	.ndo_validate_addr = eth_validate_addr,
};

static int mt6763_wlan_read_nv(struct mt6763_wlan *wl)
{
	const struct firmware *fw;
	const u8 *nv = wl->nv;
	int ret;

	ret = mt6763_consys_read_cell(wl->dev->parent, "wifi-calibration",
				      wl->nv, sizeof(wl->nv));
	if (ret == -ENOENT) {
		ret = request_firmware_direct(&fw, MT6763_NV, wl->dev);
		if (ret)
			return ret;
		if (fw->size == sizeof(wl->nv))
			memcpy(wl->nv, fw->data, sizeof(wl->nv));
		else
			ret = -EINVAL;
		release_firmware(fw);
	}
	if (ret)
		return ret;

	/* Only the versioned 1 KiB layout with TX power data is supported. */
	if (get_unaligned_le16(nv + 250) != sizeof(wl->nv) ||
	    nv[196] != 1 || !is_valid_ether_addr(nv + 4) ||
	    !memchr_inv(nv + 4, nv[4], ETH_ALEN) ||
	    ((nv[127] & BIT(3)) && !get_unaligned_le32(nv + 80)))
		return -EINVAL;
	return 0;
}

static bool known_gen2(const struct firmware *fw)
{
	static const u8 reference[] = {
		0xb6, 0xae, 0x83, 0x30, 0xd6, 0x24, 0x7c, 0x6a,
		0xa7, 0x25, 0xee, 0x31, 0x34, 0x78, 0x2b, 0xe5,
		0x96, 0xe3, 0x0b, 0xcd, 0x26, 0xd0, 0x77, 0x05,
		0x19, 0x3b, 0x3e, 0x9e, 0x5e, 0x8c, 0xbb, 0x42,
	};
	u8 digest[SHA256_DIGEST_SIZE];

	sha256(fw->data, fw->size, digest);
	return !memcmp(digest, reference, sizeof(digest));
}

static int mt6763_wlan_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6763_wlan *wl;
	struct net_device *ndev;
	const u8 *nv;
	struct wiphy *w;
	int ret;

	w = wiphy_new(&station_ops, sizeof(*wl));
	if (!w)
		return -ENOMEM;

	wl = wiphy_priv(w);
	wl->dev = dev;
	wl->power = dev_get_platdata(dev);
	if (!wl->power) {
		ret = -EINVAL;
		goto free_wiphy;
	}
	wl->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wl->regs)) {
		ret = PTR_ERR(wl->regs);
		goto free_wiphy;
	}
	wl->irq = platform_get_irq(pdev, 0);
	if (wl->irq < 0) {
		ret = wl->irq;
		goto free_wiphy;
	}

	ret = mt6763_wlan_read_nv(wl);
	if (ret)
		goto free_wiphy;
	nv = wl->nv;

	ret = request_firmware_direct(&wl->fw, MT6763_FW, dev);
	if (ret)
		goto free_wiphy;
	ret = check_fw(wl->fw);
	if (ret)
		goto free_fw;

	mutex_init(&wl->lock);
	init_completion(&wl->rate_done);
	init_completion(&wl->bss_done);
	skb_queue_head_init(&wl->queue);
	INIT_DELAYED_WORK(&wl->tx, tx_work);
	INIT_DELAYED_WORK(&wl->timeout, request_timeout);
	INIT_DELAYED_WORK(&wl->sa_query, sa_query_retry);
	set_wiphy_dev(w, dev);
	w->interface_modes = BIT(NL80211_IFTYPE_STATION);
	w->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	w->max_scan_ssids = 1;
	w->akm_suites = akms;
	w->n_akm_suites = ARRAY_SIZE(akms) - !sae;
	w->cipher_suites = ciphers;
	w->n_cipher_suites = ARRAY_SIZE(ciphers) - !pmf;
	if (sae) {
		w->mgmt_stypes = mgmt_types;
		w->features |= NL80211_FEATURE_SAE;
	}
	w->flags &= ~WIPHY_FLAG_PS_ON_BY_DEFAULT;
	w->reg_notifier = regulatory_changed;
	ether_addr_copy(w->perm_addr, nv + 4);
	for (int i = 0; i < ARRAY_SIZE(wl->channels); i++) {
		wl->channels[i].band = NL80211_BAND_2GHZ;
		wl->channels[i].center_freq = 2412 + i * 5;
		wl->channels[i].hw_value = i + 1;
		wl->channels[i].max_power = MT6763_MAX_DBM;
	}
	for (int i = 0; i < ARRAY_SIZE(rates); i++) {
		wl->rates[i].bitrate = rates[i] * 5;
		wl->rates[i].hw_value = i < 4 ? i : i + 2;
	}
	wl->band.channels = wl->channels;
	wl->band.n_channels = ARRAY_SIZE(wl->channels);
	wl->band.bitrates = wl->rates;
	wl->band.n_bitrates = ARRAY_SIZE(rates);
	w->bands[NL80211_BAND_2GHZ] = &wl->band;
	wl->calibrated = ht_qualified(nv) && known_gen2(wl->fw);
	if ((sae && !pmf) || (pmf && !wl->calibrated)) {
		ret = -EOPNOTSUPP;
		goto free_fw;
	}
	if (band5 && (!wl->calibrated || !qualified_5g(nv))) {
		ret = -EOPNOTSUPP;
		goto free_fw;
	}
	if (use_dma) {
		if (!wl->calibrated) {
			ret = -EOPNOTSUPP;
			goto free_fw;
		}
		ret = mt6763_dma_init(&wl->dma, pdev, wl->regs);
		if (ret)
			goto free_fw;
	}
	if (retain && wl->calibrated) {
		device_set_wakeup_capable(dev, true);
		w->wowlan = &wake_support;
	}
	if (ht20 && wl->calibrated) {
		wl->band.ht_cap.ht_supported = true;
		wl->band.ht_cap.mcs.rx_mask[0] = 0xff;
		wl->band.ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	}
	if (band5) {
		wl->high_band = true;
		for (int i = 0; i < ARRAY_SIZE(wl->channels5); i++) {
			wl->channels5[i].band = NL80211_BAND_5GHZ;
			wl->channels5[i].hw_value = 36 + i * 4;
			wl->channels5[i].center_freq = 5180 + i * 20;
			wl->channels5[i].max_power = MT6763_MAX_DBM;
			wl->channels5[i].flags = IEEE80211_CHAN_INDOOR_ONLY;
		}
		wl->band5.channels = wl->channels5;
		wl->band5.n_channels = ARRAY_SIZE(wl->channels5);
		wl->band5.bitrates = wl->rates + 4;
		wl->band5.n_bitrates = ARRAY_SIZE(rates) - 4;
		wl->band5.ht_cap = wl->band.ht_cap;
		w->bands[NL80211_BAND_5GHZ] = &wl->band5;
	}
	wl->wdev.wiphy = w;
	wl->wdev.iftype = NL80211_IFTYPE_STATION;
	ret = wiphy_register(w);
	if (ret)
		goto free_fw;

	ndev = alloc_etherdev(0);
	if (!ndev) {
		ret = -ENOMEM;
		goto unreg;
	}
	wl->wdev.netdev = ndev;
	ndev->ieee80211_ptr = &wl->wdev;
	ndev->netdev_ops = &net_ops;
	SET_NETDEV_DEV(ndev, wiphy_dev(w));
	strscpy(ndev->name, "wlan%d", IFNAMSIZ);
	eth_hw_addr_set(ndev, nv + 4);
	netif_carrier_off(ndev);
	ret = request_threaded_irq(wl->irq, NULL, mt6763_wlan_irq, IRQF_ONESHOT | IRQF_NO_AUTOEN,
				   dev_name(dev), wl);
	if (ret)
		goto free_net;
	ret = register_netdev(ndev);
	if (ret)
		goto free_irq;
	if (!IS_ERR_OR_NULL(w->debugfsdir)) {
		debugfs_create_file("mt6763_ps", 0400, w->debugfsdir, wl, &mt6763_ps_fops);
		debugfs_create_file("mt6763_dma", 0400, w->debugfsdir, wl, &mt6763_dma_fops);
	}
	platform_set_drvdata(pdev, wl);
	return 0;

free_irq:
	free_irq(wl->irq, wl);
free_net:
	free_netdev(ndev);
unreg:
	wiphy_unregister(w);
free_fw:
	mt6763_dma_exit(&wl->dma);
	if (w->wowlan)
		device_init_wakeup(dev, false);
	release_firmware(wl->fw);
free_wiphy:
	wiphy_free(w);
	return dev_err_probe(dev, ret, "failed to initialize WLAN station\n");
}

static void mt6763_wlan_remove(struct platform_device *pdev)
{
	struct mt6763_wlan *wl = platform_get_drvdata(pdev);
	struct net_device *ndev = wl->wdev.netdev;
	struct wiphy *w = wl->wdev.wiphy;
	bool held;

	unregister_netdev(ndev);
	free_irq(wl->irq, wl);
	held = wl->dma.active;
	if (mt6763_dma_exit(&wl->dma) && held)
		wl->power->disable(wl->dev->parent);
	wiphy_unregister(w);
	if (w->wowlan)
		device_init_wakeup(&pdev->dev, false);
	free_netdev(ndev);
	release_firmware(wl->fw);
	wiphy_free(w);
}

static void mt6763_wlan_shutdown(struct platform_device *pdev)
{
	struct mt6763_wlan *wl = platform_get_drvdata(pdev);

	rtnl_lock();
	dev_close(wl->wdev.netdev);
	rtnl_unlock();
}

/*
 * A fatal suspend error skips wiphy_resume() and its interface shutdown.
 * Close the stopped station after cfg80211 has dropped the wiphy lock so
 * the next administrative open can start the firmware again.
 */
static void mt6763_wlan_complete(struct device *dev)
{
	struct mt6763_wlan *wl = dev_get_drvdata(dev);
	struct net_device *ndev = wl->wdev.netdev;
	bool stopped;

	rtnl_lock();
	scoped_guard(mutex, &wl->lock)
		stopped = wl->failed && !wl->running;
	if (stopped && netif_running(ndev))
		dev_close(ndev);
	rtnl_unlock();
}

static const struct dev_pm_ops mt6763_wlan_pm_ops = {
	.complete = mt6763_wlan_complete,
};

static struct platform_driver mt6763_wlan_driver = {
	.probe = mt6763_wlan_probe,
	.remove = mt6763_wlan_remove,
	.shutdown = mt6763_wlan_shutdown,
	.driver.name = "mt6763-wlan",
	.driver.pm = pm_sleep_ptr(&mt6763_wlan_pm_ops),
	/* A manual unbind would bypass the DMA module pin. */
	.driver.suppress_bind_attrs = true,
};
module_platform_driver(mt6763_wlan_driver);

MODULE_DESCRIPTION("MediaTek MT6763 integrated 2.4 GHz WLAN station");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:mt6763-wlan");
MODULE_FIRMWARE(MT6763_FW);

// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 Gen2 AHB WLAN station interface */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/rtnetlink.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/unaligned.h>
#include <net/cfg80211.h>

#define MT6763_FW		"mediatek/mt6763/WIFI_RAM_CODE_6755"
#define MT6763_NV		"mediatek/mt6763/WIFI"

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

enum mt6763_command {
	CMD_POWER = 0x05,
	CMD_KEY = 0x08,
	CMD_DOMAIN = 0x13,
	CMD_ACTIVE = 0x15,
	CMD_BSS = 0x16,
	CMD_PEER = 0x17,
	CMD_REMOVE_PEER = 0x18,
	CMD_PM_CONNECTED = 0x1a,
	CMD_PM_ABORT = 0x1b,
	CMD_SCAN = 0x1e,
	CMD_SCAN_CANCEL = 0x1f,
	CMD_CHANNEL = 0x20,
	CMD_TX_POWER = 0x28,
	CMD_EFUSE = 0x31,
	CMD_CAPABILITY = 0x80,
	CMD_LINK_QUALITY = 0x81,
	CMD_BASIC = 0xc1,
	CMD_NVRAM = 0xef,
};

enum mt6763_event {
	EVT_RESULT = 0x01,
	EVT_CAPABILITY = 0x02,
	EVT_LINK_QUALITY = 0x05,
	EVT_BASIC = 0x09,
	EVT_SCAN_DONE = 0x15,
	EVT_CHANNEL = 0x18,
	EVT_BEACON_TIMEOUT = 0x1b,
};

enum mt6763_state {
	STA_DOWN,
	STA_CHANNEL,
	STA_AUTH,
	STA_ASSOC,
	STA_UP,
};

struct mt6763_wlan {
	struct device *dev;
	const struct mt6763_wlan_power *power;
	const struct firmware *fw;
	u8 nv[1024];
	int irq;
	/* Serializes HIF transfers, netdev and cfg80211 operations. */
	struct mutex lock;
	struct completion rate_done;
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
	struct ieee80211_rate rates[12];
	struct ieee80211_supported_band band;
	struct cfg80211_scan_request *scan;
	struct sk_buff_head queue;
	u8 seq, token, txseq;
	enum mt6763_state state;
	u8 bssid[ETH_ALEN], rcpi, channel, dtim;
	u16 cap, interval, basic, oper;
	bool authorized;
	bool ptk;
	u8 gtk;
	unsigned int outstanding;
	u8 ies[512];
	size_t ie_len;
	u8 rxbuf[HIF_MAX_PACKET] __aligned(4);
	u8 txbuf[HIF_MAX_PACKET] __aligned(4);
};

static const u32 akms[] = { WLAN_AKM_SUITE_PSK, WLAN_AKM_SUITE_PSK_SHA256 };
static const u32 ciphers[] = { WLAN_CIPHER_SUITE_CCMP };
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

	return 0;
}

/* Firmware commands share traffic class 4 with management and EAPOL.
 * Space out configuration writes and collect the returned credits.
 */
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
	command(wl->regs, buf, cmd, set, ++wl->seq, len);
	usleep_range(5000, 6500);
	readl(wl->regs + WTSR1);
	return wl->seq;
}

static void set_cmd(struct mt6763_wlan *wl, u8 cmd, const u8 *data, size_t len)
{
	send_cmd(wl, cmd, true, data, len);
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

static void setup_radio(struct mt6763_wlan *wl, const u8 *nv)
{
	u8 basic[12] = {};
	/* World domain, one 2.4 GHz sub-band, channels 1 through 11. */
	u8 dom[56] = { '0', '0', 0, 0, 81, 1, 1, 1, 11, [52] = 1, 1 };

	ether_addr_copy(basic, wl->wdev.netdev->dev_addr);
	set_cmd(wl, CMD_BASIC, basic, sizeof(basic));
	set_cmd(wl, CMD_NVRAM, nv, 1024);
	set_cmd(wl, CMD_TX_POWER, nv + 12, 40);
	set_cmd(wl, CMD_EFUSE, nv + 52, 144);
	set_cmd(wl, CMD_DOMAIN, dom, sizeof(dom));
	active(wl, true);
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

static int start_scan(struct wiphy *wiphy, struct cfg80211_scan_request *req)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);
	u8 scan[116] = {};

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->failed || wl->scan || wl->state != STA_DOWN)
		return -EBUSY;
	for (int i = 0; i < req->n_channels; i++) {
		const struct ieee80211_channel *ch = req->channels[i];

		if (ch->flags & IEEE80211_CHAN_DISABLED)
			continue;
		if (scan[43] == ARRAY_SIZE(wl->channels))
			break;
		scan[44 + scan[43] * 2] = 1;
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

static void beacon(struct mt6763_wlan *wl, const u8 *f, int len, u8 chan, u8 rcpi)
{
	struct cfg80211_bss *bss;
	struct ieee80211_channel *ch;

	if (!wl->scan || len < 36 || !chan || chan > ARRAY_SIZE(wl->channels) ||
	    !is_valid_ether_addr(f + 16))
		return;

	ch = &wl->channels[chan - 1];
	if (ch->flags & IEEE80211_CHAN_DISABLED)
		return;

	bss = cfg80211_inform_bss(wl->wdev.wiphy, ch, CFG80211_BSS_FTYPE_BEACON,
				  f + 16, get_unaligned_le64(f + 24),
				  get_unaligned_le16(f + 34), get_unaligned_le16(f + 32),
				  f + 36, len - 36, (int)rcpi * 50 - 11000, GFP_KERNEL);
	if (bss)
		cfg80211_put_bss(wl->wdev.wiphy, bss);
}

static int select_peer(struct mt6763_wlan *wl, const struct cfg80211_connect_params *sme)
{
	const struct cfg80211_bss_ies *ies;
	const struct element *e;
	struct cfg80211_bss *bss;
	u16 basic = 0, oper = 0;

	bss = cfg80211_get_bss(wl->wdev.wiphy, sme->channel, sme->bssid, sme->ssid,
			       sme->ssid_len, IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ON);
	if (!bss)
		return -ENOENT;

	if (bss->channel->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_IR))
		goto put;

	wl->dtim = 1;
	rcu_read_lock();
	ies = rcu_dereference(bss->ies);
	for_each_element(e, ies->data, ies->len) {
		if (e->id == WLAN_EID_TIM && e->datalen >= 2 && e->data[1])
			wl->dtim = e->data[1];
		if (e->id != WLAN_EID_SUPP_RATES && e->id != WLAN_EID_EXT_SUPP_RATES)
			continue;

		for (int i = 0; i < e->datalen; i++) {
			for (int j = 0; j < ARRAY_SIZE(rates); j++) {
				if ((e->data[i] & 127) != rates[j])
					continue;
				oper |= BIT(wl->rates[j].hw_value);
				if (e->data[i] & 128)
					basic |= BIT(wl->rates[j].hw_value);
			}
		}
	}
	rcu_read_unlock();

	wl->ssid_len = sme->ssid_len;
	memcpy(wl->ssid, sme->ssid, sme->ssid_len);
	ether_addr_copy(wl->bssid, bss->bssid);
	wl->channel = bss->channel->hw_value;
	wl->rcpi = clamp(bss->signal / 50 + 220, 0, 220);
	wl->cap = bss->capability;
	wl->interval = bss->beacon_interval;
	wl->oper = oper;
	wl->basic = basic;
put:
	cfg80211_put_bss(wl->wdev.wiphy, bss);
	return oper ? 0 : -EINVAL;
}

static void request_channel(struct mt6763_wlan *wl, bool abort)
{
	u8 msg[20] = { 0, wl->token, abort, wl->channel, 0, 1 };

	put_unaligned_le32(3000, msg + 8);
	ether_addr_copy(msg + 12, wl->bssid);
	set_cmd(wl, CMD_CHANNEL, msg, sizeof(msg));
}

static void update_peer(struct mt6763_wlan *wl, u16 aid)
{
	u8 peer[40] = { 0, 0x41 };

	ether_addr_copy(peer + 2, wl->bssid);
	put_unaligned_le16(aid, peer + 8);
	put_unaligned_le16(10, peer + 10);
	peer[13] = 3;
	put_unaligned_le16(wl->oper, peer + 14);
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
	/* Gen2 basic PHY, WPA2 PSK, CCMP and 802.11b/g mode. */
	msg[51] = 1;
	msg[52] = 7;
	msg[53] = 6;
	msg[54] = 3;
	ether_addr_copy(msg + 55, wl->wdev.netdev->dev_addr);
	/* Radio link management parameters occupy the final 16 bytes. */
	msg[65] = 1;
	msg[66] = wl->channel;
	msg[77] = !!(wl->cap & WLAN_CAPABILITY_SHORT_PREAMBLE);
	msg[78] = !!(wl->cap & WLAN_CAPABILITY_SHORT_SLOT_TIME);
	msg[79] = 0x72;
	set_cmd(wl, CMD_BSS, msg, sizeof(msg));
}

static void mgmt_tx(struct mt6763_wlan *wl, bool assoc)
{
	u8 *buf = wl->txbuf, *f = buf + HIF_TX_HDR_SIZE;
	int len = 30;

	memset(buf, 0, 1024);
	f[0] = assoc ? IEEE80211_STYPE_ASSOC_REQ : IEEE80211_STYPE_AUTH;
	ether_addr_copy(f + 4, wl->bssid);
	ether_addr_copy(f + 10, wl->wdev.netdev->dev_addr);
	ether_addr_copy(f + 16, wl->bssid);
	if (assoc) {
		put_unaligned_le16(wl->cap & (WLAN_CAPABILITY_ESS | WLAN_CAPABILITY_PRIVACY |
						WLAN_CAPABILITY_SHORT_PREAMBLE |
						WLAN_CAPABILITY_SHORT_SLOT_TIME), f + 24);
		put_unaligned_le16(10, f + 26);
		f[28] = WLAN_EID_SSID;
		f[29] = wl->ssid_len;
		memcpy(f + 30, wl->ssid, f[29]);
		len += f[29];
		f[len++] = WLAN_EID_SUPP_RATES;
		f[len++] = 8;
		memcpy(f + len, rates, 8);
		len += 8;
		f[len++] = WLAN_EID_EXT_SUPP_RATES;
		f[len++] = 4;
		memcpy(f + len, rates + 8, 4);
		len += 4;
		memcpy(f + len, wl->ies, wl->ie_len);
		len += wl->ie_len;
	} else {
		put_unaligned_le16(1, f + 26);
	}
	put_unaligned_le16(len + HIF_TX_HDR_SIZE, buf);
	buf[2] = 20;
	buf[3] = HIF_MGMT;
	buf[4] = 24;
	buf[5] = HIF_TX_80211;
	buf[11] = HIF_TX_BURST_END;
	buf[12] = ++wl->txseq;
	buf[13] = BIT(0) | BIT(2);
	transfer(wl->regs, 1, buf, len + HIF_TX_HDR_SIZE, true);
}

/* The supplicant handles both AKMs. The device only installs CCMP keys. */
static bool supported_akm(u32 suite)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(akms); i++)
		if (suite == akms[i])
			return true;

	return false;
}

static bool psk_selected(const struct cfg80211_connect_params *sme)
{
	const struct element *e;

	for_each_element(e, sme->ie, sme->ie_len) {
		const u8 *rsn = e->data;

		if (e->id != WLAN_EID_RSN)
			continue;
		return e->datalen >= 18 && get_unaligned_le16(rsn) == 1 &&
		       get_unaligned_be32(rsn + 2) == WLAN_CIPHER_SUITE_CCMP &&
		       get_unaligned_le16(rsn + 6) == 1 &&
		       get_unaligned_be32(rsn + 8) == WLAN_CIPHER_SUITE_CCMP &&
		       get_unaligned_le16(rsn + 12) == 1 &&
		       supported_akm(get_unaligned_be32(rsn + 14));
	}
	return false;
}

static int join(struct wiphy *wiphy, struct net_device *dev,
		struct cfg80211_connect_params *sme)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);
	int ret;

	guard(mutex)(&wl->lock);
	if (!wl->running || wl->failed || wl->scan || wl->state != STA_DOWN)
		return -EBUSY;
	if (!sme->ssid_len || sme->ssid_len > sizeof(wl->ssid))
		return -EINVAL;
	if (sme->ie_len > sizeof(wl->ies) || !sme->privacy ||
	    sme->crypto.wpa_versions != NL80211_WPA_VERSION_2 ||
	    sme->crypto.n_ciphers_pairwise != 1 ||
	    sme->crypto.ciphers_pairwise[0] != WLAN_CIPHER_SUITE_CCMP ||
	    sme->crypto.cipher_group != WLAN_CIPHER_SUITE_CCMP ||
	    sme->mfp == NL80211_MFP_REQUIRED ||
	    sme->crypto.control_port_over_nl80211 ||
	    sme->crypto.control_port_ethertype != htons(ETH_P_PAE) ||
	    !psk_selected(sme))
		return -EOPNOTSUPP;

	ret = select_peer(wl, sme);
	if (ret)
		return ret;

	memcpy(wl->ies, sme->ie, sme->ie_len);
	wl->ie_len = sme->ie_len;
	wl->authorized = !sme->crypto.control_port;
	wl->state = STA_CHANNEL;
	wl->deadline = jiffies + 3 * HZ;
	mod_delayed_work(system_dfl_wq, &wl->timeout, 3 * HZ);
	wl->token++;
	request_channel(wl, false);
	return 0;
}

static void leave(struct mt6763_wlan *wl, u16 reason, bool local)
{
	struct net_device *dev = wl->wdev.netdev;
	u8 del[8] = {}, abort[4] = {};

	if (wl->state == STA_DOWN)
		return;
	cancel_delayed_work(&wl->timeout);
	netif_carrier_off(dev);
	netif_tx_disable(dev);
	skb_queue_purge(&wl->queue);
	wl->authorized = false;
	wl->ptk = false;
	wl->gtk = 0;
	wl->tx_rate = 0;
	finish_rate_query(wl);
	if (wl->state == STA_UP) {
		set_cmd(wl, CMD_PM_ABORT, abort, sizeof(abort));
		update_bss(wl, false);
		cfg80211_disconnected(dev, reason, NULL, 0, local, GFP_KERNEL);
	} else {
		request_channel(wl, true);
		cfg80211_connect_result(dev, wl->bssid, NULL, 0, NULL, 0,
					WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
	}
	if (wl->state >= STA_AUTH) {
		ether_addr_copy(del + 2, wl->bssid);
		set_cmd(wl, CMD_REMOVE_PEER, del, sizeof(del));
	}
	wl->state = STA_DOWN;
}

static int disconnect_sta(struct wiphy *wiphy, struct net_device *dev, u16 reason)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	guard(mutex)(&wl->lock);
	leave(wl, reason, true);
	return 0;
}

static void mgmt_rx(struct mt6763_wlan *wl, const u8 *f, int len, u8 chan, u8 rcpi)
{
	struct net_device *dev = wl->wdev.netdev;
	u8 pm[12] = {};
	u16 aid, status;
	u8 st;

	if (len < 24)
		return;
	st = f[0] & 0xfc;
	if (st == IEEE80211_STYPE_BEACON) {
		beacon(wl, f, len, chan, rcpi);
		return;
	}
	if (wl->state < STA_AUTH || !ether_addr_equal(f + 16, wl->bssid) ||
	    !ether_addr_equal(f + 10, wl->bssid) || !ether_addr_equal(f + 4, dev->dev_addr))
		return;
	if ((st == IEEE80211_STYPE_DEAUTH || st == IEEE80211_STYPE_DISASSOC) && len >= 26) {
		leave(wl, get_unaligned_le16(f + 24), false);
		return;
	}
	if (len < 30)
		return;
	if (st == IEEE80211_STYPE_AUTH && wl->state == STA_AUTH) {
		if (get_unaligned_le16(f + 24) || get_unaligned_le16(f + 26) != 2)
			return;
		status = get_unaligned_le16(f + 28);
		if (status) {
			leave(wl, WLAN_REASON_UNSPECIFIED, false);
			return;
		}
		wl->state = STA_ASSOC;
		mgmt_tx(wl, true);
	} else if (st == IEEE80211_STYPE_ASSOC_RESP && wl->state == STA_ASSOC) {
		status = get_unaligned_le16(f + 26);
		aid = get_unaligned_le16(f + 28) & 0x3fff;
		if (status || !aid || aid > 2007) {
			leave(wl, WLAN_REASON_UNSPECIFIED, false);
			return;
		}
		cancel_delayed_work(&wl->timeout);
		wl->state = STA_UP;
		wl->rate_refresh = jiffies;
		update_bss(wl, true);
		update_peer(wl, aid);
		request_channel(wl, true);
		pm[1] = wl->dtim;
		put_unaligned_le16(aid, pm + 2);
		put_unaligned_le16(wl->interval, pm + 4);
		set_cmd(wl, CMD_PM_CONNECTED, pm, sizeof(pm));
		cfg80211_connect_result(dev, wl->bssid, wl->ies, wl->ie_len, f + 30,
					len - 30, WLAN_STATUS_SUCCESS, GFP_KERNEL);
		netif_carrier_on(dev);
		netif_wake_queue(dev);
	}
}

static int program_key(struct mt6763_wlan *wl, u8 index, enum nl80211_key_type type, const u8 *addr,
		       struct key_params *params)
{
	bool pt = type == NL80211_KEYTYPE_PAIRWISE;
	u8 key[64] = { !!params, pt && params, pt };

	if (index > 3 || (!pt && type != NL80211_KEYTYPE_GROUP) ||
	    (pt && (!addr || !ether_addr_equal(addr, wl->bssid))))
		return -EINVAL;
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
	if (pt)
		wl->ptk = !!params;
	else if (params)
		wl->gtk |= BIT(index);
	else
		wl->gtk &= ~BIT(index);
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
		return 0;
	return program_key(wl, index, type, addr, NULL);
}

static int default_key(struct wiphy *wiphy, struct net_device *dev, int link,
		       u8 index, bool unicast, bool multicast)
{
	return index < 4 ? 0 : -EINVAL;
}

static int change_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			  const u8 *mac, struct station_parameters *params)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	if (params->sta_flags_mask != BIT(NL80211_STA_FLAG_AUTHORIZED))
		return -EOPNOTSUPP;

	guard(mutex)(&wl->lock);
	if (wl->state != STA_UP || !ether_addr_equal(mac, wl->bssid))
		return -ENOENT;
	wl->authorized = params->sta_flags_set & BIT(NL80211_STA_FLAG_AUTHORIZED);
	return 0;
}

static bool station_matches(struct mt6763_wlan *wl, const u8 *mac)
{
	return wl->running && wl->state == STA_UP && ether_addr_equal(mac, wl->bssid);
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
		if (wl->authorized && wl->ptk && time_after_eq(jiffies, wl->rate_refresh)) {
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
	sinfo->sta_flags.set = wl->authorized && wl->ptk ? sinfo->sta_flags.mask : 0;
	if (sinfo->sta_flags.set && wl->tx_rate) {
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

static const struct cfg80211_ops station_ops = {
	.suspend = suspend_sta,
	.resume = resume_sta,
	.scan = start_scan,
	.abort_scan = scan_cancel,
	.connect = join,
	.disconnect = disconnect_sta,
	.change_station = change_station,
	.get_station = get_station,
	.dump_station = dump_station,
	.add_key = add_key,
	.del_key = del_key,
	.set_default_key = default_key,
};

/* Firmware reports 500 kbit/s units without a rate index or GI. */
static u16 link_bitrate(struct mt6763_wlan *wl, u16 speed)
{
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
	case EVT_LINK_QUALITY:
		receive_link_quality(wl, buf, sz);
		break;
	case EVT_SCAN_DONE:
		if (sz >= 9 && buf[8] == wl->token)
			scan_done(wl, false);
		break;
	case EVT_CHANNEL:
		if (sz >= 20 && wl->state == STA_CHANNEL && buf[9] == wl->token &&
		    !buf[10] && buf[11] == wl->channel) {
			update_peer(wl, 0);
			wl->state = STA_AUTH;
			mgmt_tx(wl, false);
		}
		break;
	case EVT_BEACON_TIMEOUT:
		if (wl->state == STA_UP)
			leave(wl, WLAN_REASON_DISASSOC_DUE_TO_INACTIVITY, false);
		break;
	case EVT_RESULT:
		if (sz >= 10 && buf[9]) {
			dev_warn_ratelimited(wl->dev, "command %#x failed (%u)\\n",
					     buf[8], buf[9]);
			if (buf[8] == CMD_KEY)
				leave(wl, WLAN_REASON_UNSPECIFIED, true);
			if (sz == 12 && buf[8] == CMD_LINK_QUALITY && buf[5] == wl->rate_seq)
				finish_rate_query(wl);
		}
		break;
	}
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
	transfer(wl->regs, 2 + port, buf, ALIGN(len, 4) + 4, false);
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
		mgmt_rx(wl, buf + hdr, sz - hdr, buf[10], buf[9]);
		return;
	}
	if (type != 0 || wl->state != STA_UP || (buf[5] & (HIF_RX_NET_IDX | HIF_RX_80211)))
		return;
	eap = get_unaligned_be16(buf + hdr + 12) == ETH_P_PAE;

	/* Gen2 signals a protected RX frame independently of the TX cipher id. */
	if (!eap && (!wl->authorized || !wl->ptk ||
		     (is_multicast_ether_addr(buf + hdr) && !wl->gtk) ||
		     FIELD_GET(HIF_RX_SEC_MODE, buf[2]) != 1)) {
		dev->stats.rx_dropped++;
		return;
	}
	if (buf[9] <= 220)
		wl->rcpi = buf[9];
	skb = netdev_alloc_skb_ip_align(dev, sz - hdr);
	if (!skb)
		return;
	skb_put_data(skb, buf + hdr, sz - hdr);
	skb->protocol = eth_type_trans(skb, dev);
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
	if (!eap && (!wl->authorized || !wl->ptk)) {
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
	transfer(wl->regs, eap, buf, len, true);
	if (!eap)
		wl->outstanding++;
	dev->stats.tx_packets++;
	dev->stats.tx_bytes += skb->len;
	goto free;
drop:
	dev->stats.tx_dropped++;
free:
	consume_skb(skb);
}

static void abort_scan(struct mt6763_wlan *wl)
{
	u8 cancel[4] = { wl->token };

	if (wl->scan) {
		set_cmd(wl, CMD_SCAN_CANCEL, cancel, sizeof(cancel));
		scan_done(wl, true);
	}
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
	if (!wl->running || time_before(jiffies, wl->deadline))
		return;

	abort_scan(wl);
	if (wl->state != STA_UP)
		leave(wl, WLAN_REASON_UNSPECIFIED, true);
}

static irqreturn_t mt6763_wlan_irq(int irq, void *data)
{
	struct mt6763_wlan *wl = data;

	guard(mutex)(&wl->lock);
	if (!wl->running)
		return IRQ_HANDLED;

	readl(wl->regs + WHISR);
	for (int i = 0; i < 32; i++) {
		u32 rxlen = readl(wl->regs + WRPLR);

		if (!rxlen)
			break;
		if (rxlen & 0xffff)
			receive(wl, 0, rxlen & 0xffff);
		if (rxlen >> 16)
			receive(wl, 1, rxlen >> 16);
		if (wl->failed) {
			writel(HIF_INT_DISABLE, wl->regs + WHLPCR);
			dev_err(wl->dev, "invalid WLAN RX length, stopping interface\n");
			scan_done(wl, true);
			leave(wl, WLAN_REASON_UNSPECIFIED, true);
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
	if (!wl->running || wl->state != STA_UP)
		return;

	/* Use a small window of the best-effort traffic class. Its credit
	 * count occupies the second byte of the read-to-clear release word.
	 */
	releases = (readl(wl->regs + WTSR0) >> 8) & 0xff;
	readl(wl->regs + WTSR1);
	wl->outstanding -= min(wl->outstanding, releases);
	for (int i = 0; i < 4 && wl->outstanding < 4; i++) {
		skb = skb_dequeue(&wl->queue);
		if (!skb)
			break;
		transmit(wl, skb);
	}
	if (netif_queue_stopped(dev) && skb_queue_len(&wl->queue) < 16)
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

static int enable_sta(struct mt6763_wlan *wl)
{
	int ret;

	guard(mutex)(&wl->lock);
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

	wl->failed = false;
	wl->outstanding = 0;
	setup_radio(wl, wl->nv);
	wl->running = true;
	enable_irq(wl->irq);
	writel(HIF_INT_ENABLE, wl->regs + WHLPCR);
	netif_start_queue(wl->wdev.netdev);
	return 0;
}

static void disable_sta(struct mt6763_wlan *wl)
{
	scoped_guard(mutex, &wl->lock) {
		wl->running = false;
		writel(HIF_INT_DISABLE, wl->regs + WHLPCR);
	}
	disable_irq(wl->irq);
	netif_tx_disable(wl->wdev.netdev);
	cancel_delayed_work_sync(&wl->timeout);
	cancel_delayed_work_sync(&wl->tx);

	guard(mutex)(&wl->lock);
	abort_scan(wl);
	leave(wl, WLAN_REASON_DEAUTH_LEAVING, true);
	skb_queue_purge(&wl->queue);
	active(wl, false);
	stop_fw(wl);
	memzero_explicit(wl->rxbuf, sizeof(wl->rxbuf));
	memzero_explicit(wl->txbuf, sizeof(wl->txbuf));
}

static int open_sta(struct net_device *dev)
{
	return enable_sta(wiphy_priv(dev->ieee80211_ptr->wiphy));
}

static int stop_sta(struct net_device *dev)
{
	struct mt6763_wlan *wl = wiphy_priv(dev->ieee80211_ptr->wiphy);

	if (wl->running)
		disable_sta(wl);
	wl->suspended = false;
	return 0;
}

static int suspend_sta(struct wiphy *wiphy, struct cfg80211_wowlan *wow)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	wl->suspended = wl->running;
	if (wl->running)
		disable_sta(wl);
	return 0;
}

static int resume_sta(struct wiphy *wiphy)
{
	struct mt6763_wlan *wl = wiphy_priv(wiphy);

	if (!wl->suspended)
		return 0;
	wl->suspended = false;
	return enable_sta(wl);
}

static const struct net_device_ops net_ops = {
	.ndo_open = open_sta,
	.ndo_stop = stop_sta,
	.ndo_start_xmit = queue_tx,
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
	skb_queue_head_init(&wl->queue);
	INIT_DELAYED_WORK(&wl->tx, tx_work);
	INIT_DELAYED_WORK(&wl->timeout, request_timeout);
	set_wiphy_dev(w, dev);
	w->interface_modes = BIT(NL80211_IFTYPE_STATION);
	w->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	w->max_scan_ssids = 1;
	w->akm_suites = akms;
	w->n_akm_suites = ARRAY_SIZE(akms);
	w->cipher_suites = ciphers;
	w->n_cipher_suites = ARRAY_SIZE(ciphers);
	w->flags &= ~WIPHY_FLAG_PS_ON_BY_DEFAULT;
	ether_addr_copy(w->perm_addr, nv + 4);
	for (int i = 0; i < ARRAY_SIZE(wl->channels); i++) {
		wl->channels[i].band = NL80211_BAND_2GHZ;
		wl->channels[i].center_freq = 2412 + i * 5;
		wl->channels[i].hw_value = i + 1;
		wl->channels[i].max_power = 15;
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
	platform_set_drvdata(pdev, wl);
	return 0;

free_irq:
	free_irq(wl->irq, wl);
free_net:
	free_netdev(ndev);
unreg:
	wiphy_unregister(w);
free_fw:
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

	unregister_netdev(ndev);
	free_irq(wl->irq, wl);
	wiphy_unregister(w);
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

static struct platform_driver mt6763_wlan_driver = {
	.probe = mt6763_wlan_probe,
	.remove = mt6763_wlan_remove,
	.shutdown = mt6763_wlan_shutdown,
	.driver.name = "mt6763-wlan",
};
module_platform_driver(mt6763_wlan_driver);

MODULE_DESCRIPTION("MediaTek MT6763 integrated 2.4 GHz WLAN station");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:mt6763-wlan");
MODULE_FIRMWARE(MT6763_FW);

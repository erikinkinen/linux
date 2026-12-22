/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_IMS_H
#define __MT6763_MD1_IMS_H

/* Gen93 IMC control uses CCIF queue 6. The IMSM management channel uses
 * queue 1. Neither channel carries the IP packets on CLDMA TX3.
 */
#define MD1_IMC_TX		54
#define MD1_IMC_RX		55
#define MD1_IMSA_RX		57
#define MD1_IMSM_RX		169
#define MD1_IMSM_TX		170
#define MD1_IMSM_GET_VERSION	0x0402
#define MD1_IMSM_VERSION_CNF	0x8402
#define MD1_IMSM_VERSION	4
#define MD1_IMC_MTU		3456
#define MD1_IMC_HEADER		64
#define MD1_IMC_SIM_READY	0x186a9

struct md1_imc_header {
	__le32 id;
	__le16 sequence;
	u8 endpoint;
	u8 relay;
	__le32 sim;
	__le32 reserved;
	__le32 ctrl_len;
	__le32 extra_len;
	u8 pad[40];
};

enum md1_imsm_query {
	IMSM_IDLE,
	IMSM_QUEUED,
	IMSM_PENDING,
	IMSM_COMPATIBLE,
	IMSM_INCOMPATIBLE,
	IMSM_BAD_REPLY,
	IMSM_TIMEOUT,
};

/*
 * IMSM is a byte stream. An eight-byte envelope precedes the 16-byte
 * inter-layer message (ILM) header and up to two length-delimited bodies.
 * The modem can split a message across CCCI frames.
 */
struct md1_imsm {
	u8 header[24];
	u8 reply[12];
	enum md1_imsm_query query;
	unsigned long deadline;
	unsigned int have;
	unsigned int skip;
	bool failed;
	/* Gen93 envelope index. Physical tray mapping is board-specific. */
	struct {
		u32 state;
		u32 insert;
		u32 usim;
		u32 isim;
	} wire[2];
	u32 state;
	u32 insert;
	u32 usim;
	u32 isim;
	u32 pdn;
	u32 pdn_info;
	u32 pdn_change;
	u32 at_command;
	u32 apn_lock;
	u32 version;
	u32 route;
	u32 other;
};

struct md1_ims {
	struct mutex lock;
	bool online;
	bool queued;
	bool sent;
	bool consumed;
	bool timed_out;
	unsigned long deadline;
	u32 tx_end;
	struct md1_imsm imsm;
	u32 management;
	u32 audio;
	u32 control;
	u32 invalid;
};

static void md1_ims_online(struct md1_ims *ims)
{
	guard(mutex)(&ims->lock);
	ims->queued = false;
	ims->sent = false;
	ims->consumed = false;
	ims->timed_out = false;
	ims->imsm = (struct md1_imsm){};
	ims->management = 0;
	ims->audio = 0;
	ims->control = 0;
	ims->invalid = 0;
	ims->online = true;
}

static void md1_ims_offline(struct md1_ims *ims)
{
	guard(mutex)(&ims->lock);
	ims->online = false;
	ims->queued = false;
	ims->imsm.query = IMSM_IDLE;
}

/*
 * The IMC and IMSM request builders address subscription zero. An event
 * on the other subscription also increments the aggregate USIM count.
 * The caller still needs to check that the selected card is ready.
 */
static bool md1_ims_usim_matches(const struct md1_ims *ims)
{
	const struct md1_imsm *m = &ims->imsm;

	return !ims->invalid && !m->failed && !m->have && !m->isim &&
	       m->usim == 1 && m->wire[0].usim == 1 && !m->wire[1].usim;
}

static int md1_imsm_version_set(void *data, u64 value)
{
	struct md1_ims *ims = data;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (value != 1)
		return -EINVAL;

	guard(mutex)(&ims->lock);
	if (!ims->online)
		return -ENODEV;
	if (ims->imsm.failed || ims->imsm.have)
		return -EPROTO;
	if (ims->imsm.query != IMSM_IDLE || ims->imsm.version)
		return -EALREADY;
	WRITE_ONCE(ims->imsm.query, IMSM_QUEUED);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_imsm_version_fops, NULL, md1_imsm_version_set, "%llu\n");

/*
 * Only userspace can establish that the selected USIM is ready.
 * Never infer this from HS2 or send a notification on an ordinary boot.
 */
static int md1_ims_ready_set(void *data, u64 value)
{
	struct md1_ims *ims = data;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (value != 1)
		return -EINVAL;

	guard(mutex)(&ims->lock);
	if (!ims->online)
		return -ENODEV;
	if (ims->queued || ims->sent)
		return -EALREADY;
	if (!md1_ims_usim_matches(ims))
		return -EPROTO;
	WRITE_ONCE(ims->queued, true);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_ims_ready_fops, NULL, md1_ims_ready_set, "%llu\n");

/* Only one IMC transmission per modem session. The inner sequence,
 * relay flag and the zero-based slot index all start at zero. The wire
 * image includes a full, zero-padded MTU even for the four-byte body.
 */
static void md1_imc_usim_frame(__le32 *frame, u16 seq)
{
	struct md1_imc_header *hdr = (void *)(frame + 4);

	static_assert(sizeof(*hdr) == MD1_IMC_HEADER);
	memset(frame, 0, CCCI_HEADER_SIZE + MD1_IMC_MTU);
	frame[1] = cpu_to_le32(CCCI_HEADER_SIZE + MD1_IMC_MTU);
	frame[2] = cpu_to_le32(BIT(31) | (seq << 16) | MD1_IMC_TX);
	hdr->id = cpu_to_le32(MD1_IMC_SIM_READY);
	hdr->endpoint = 2;
	hdr->ctrl_len = cpu_to_le32(4);
	/* Ready USIM, no ISIM. No subscriber identifier or credentials. */
	*((u8 *)(hdr + 1)) = 1;
}

static bool md1_imsm_version_reply(const struct md1_imsm *m)
{
	return m->query == IMSM_PENDING &&
	       get_unaligned_le16(m->header + 14) == MD1_IMSM_VERSION_CNF &&
	       !m->header[2] && get_unaligned_le16(m->header + 4) == sizeof(m->reply) &&
	       !get_unaligned_le16(m->header + 6);
}

static void md1_imsm_count(struct md1_imsm *m)
{
	u8 index = m->header[2];

	switch (get_unaligned_le16(m->header + 8 + 6)) {
	case 0x8101:
		m->wire[index].state++;
		m->state++;
		break;
	case 0x8102:
		m->wire[index].insert++;
		m->insert++;
		break;
	case 0x8103:
		m->wire[index].usim++;
		m->usim++;
		break;
	case 0x8104:
		m->wire[index].isim++;
		m->isim++;
		break;
	case 0x8301:
		m->pdn++;
		break;
	case 0x8303:
		m->pdn_change++;
		break;
	case 0x8304:
		m->apn_lock++;
		break;
	case 0x8307:
		m->pdn_info++;
		break;
	case MD1_IMSM_VERSION_CNF:
		m->version++;
		if (m->query != IMSM_PENDING)
			break;
		if (time_after_eq(jiffies, m->deadline))
			m->query = IMSM_TIMEOUT;
		else if (!md1_imsm_version_reply(m) ||
			 get_unaligned_le16(m->reply + 2) != sizeof(m->reply))
			m->query = IMSM_BAD_REPLY;
		else if (get_unaligned_le32(m->reply + 8) == MD1_IMSM_VERSION)
			m->query = IMSM_COMPATIBLE;
		else
			m->query = IMSM_INCOMPATIBLE;
		memset(m->reply, 0, sizeof(m->reply));
		break;
	case 0x8601:
		m->at_command++;
		break;
	case 0x8801:
		m->route++;
		break;
	default:
		m->other++;
		break;
	}
}

/* Skip all but the requested version. Never resync inside SIM data. */
static void md1_imsm_receive(struct md1_imsm *m, const u8 *data, unsigned int len)
{
	if (m->failed)
		return;
	while (len) {
		unsigned int n;

		if (m->have < sizeof(m->header)) {
			n = min_t(unsigned int, len, sizeof(m->header) - m->have);
			memcpy(m->header + m->have, data, n);
			m->have += n;
			if (m->have < sizeof(m->header))
				return;
			if (get_unaligned_le16(m->header) != 0x2454 ||
			    m->header[2] >= ARRAY_SIZE(m->wire) || m->header[3] != 16) {
				m->failed = true;
				return;
			}
			m->skip = get_unaligned_le16(m->header + 4) +
				  get_unaligned_le16(m->header + 6);
		} else {
			n = min(len, m->skip);
			if (md1_imsm_version_reply(m))
				memcpy(m->reply + sizeof(m->reply) - m->skip, data, n);
			m->skip -= n;
		}
		if (!m->skip) {
			md1_imsm_count(m);
			m->have = 0;
		}
		len -= n;
		data += n;
	}
}

/* Retain counters only. A control packet is not an IMS registration. */
static void md1_ims_receive(struct md1_ims *ims, u32 channel, const __le32 *buf, int bytes)
{
	const struct md1_imc_header *hdr = (const void *)(buf + 4);
	u32 size;

	guard(mutex)(&ims->lock);
	if (channel == MD1_IMSM_RX) {
		ims->management++;
		if (bytes <= CCCI_HEADER_SIZE || buf[0])
			ims->imsm.failed = true;
		else
			md1_imsm_receive(&ims->imsm, (const u8 *)(buf + 4),
					 bytes - CCCI_HEADER_SIZE);
		return;
	}
	if (channel == MD1_IMSA_RX) {
		ims->audio++;
		return;
	}
	if (channel != MD1_IMC_RX)
		return;

	if (bytes < CCCI_HEADER_SIZE + MD1_IMC_HEADER ||
	    bytes > CCCI_HEADER_SIZE + MD1_IMC_MTU || buf[0])
		goto invalid;
	size = bytes - CCCI_HEADER_SIZE - MD1_IMC_HEADER;
	if (!hdr->id || hdr->endpoint >= 10 || le32_to_cpu(hdr->sim) > 2 ||
	    le32_to_cpu(hdr->ctrl_len) > size ||
	    le32_to_cpu(hdr->extra_len) > size - le32_to_cpu(hdr->ctrl_len))
		goto invalid;
	ims->control++;
	return;
invalid:
	ims->invalid++;
}

static int md1_ims_show(struct seq_file *s, void *unused)
{
	static const char * const states[] = {
		[IMSM_IDLE] = "idle",
		[IMSM_QUEUED] = "queued",
		[IMSM_PENDING] = "pending",
		[IMSM_COMPATIBLE] = "compatible",
		[IMSM_INCOMPATIBLE] = "incompatible",
		[IMSM_BAD_REPLY] = "invalid",
		[IMSM_TIMEOUT] = "timeout",
	};
	struct md1_ims *ims = s->private;
	const struct md1_imsm *m = &ims->imsm;
	unsigned int i;

	guard(mutex)(&ims->lock);
	seq_printf(s, "online=%u queued=%u sent=%u\n", ims->online, ims->queued, ims->sent);
	seq_printf(s, "management=%u audio=%u control=%u invalid=%u\n",
		   ims->management, ims->audio, ims->control, ims->invalid);
	seq_printf(s, "consumed=%u timed_out=%u\n", ims->consumed, ims->timed_out);
	seq_printf(s, "partial=%u malformed=%u state=%u insert=%u usim=%u isim=%u\n",
		   !!m->have, m->failed, m->state, m->insert, m->usim, m->isim);
	for (i = 0; i < ARRAY_SIZE(m->wire); i++)
		seq_printf(s, "wire%u_state=%u wire%u_insert=%u wire%u_usim=%u wire%u_isim=%u\n",
			   i, m->wire[i].state, i, m->wire[i].insert,
			   i, m->wire[i].usim, i, m->wire[i].isim);
	seq_printf(s, "pdn=%u apn_lock=%u version=%u route=%u other=%u\n",
		   m->pdn, m->apn_lock, m->version, m->route, m->other);
	seq_printf(s, "pdn_info=%u pdn_change=%u at_command=%u protocol=%s\n",
		   m->pdn_info, m->pdn_change, m->at_command, states[m->query]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_ims);

#endif

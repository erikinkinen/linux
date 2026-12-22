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

struct md1_ims {
	struct mutex lock;
	bool online;
	bool queued;
	bool sent;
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
}

/* Only the supervisor can establish that slot 1 contains a ready USIM.
 * Never infer this from HS2, or disclose SIM state on an ordinary boot.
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

/* Retain counters only. A control packet is not an IMS registration. */
static void md1_ims_receive(struct md1_ims *ims, u32 channel, const __le32 *buf, int bytes)
{
	const struct md1_imc_header *hdr = (const void *)(buf + 4);
	u32 size;

	guard(mutex)(&ims->lock);
	if (channel == MD1_IMSM_RX) {
		ims->management++;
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
	struct md1_ims *ims = s->private;

	guard(mutex)(&ims->lock);
	seq_printf(s, "online=%u queued=%u sent=%u\n", ims->online, ims->queued, ims->sent);
	seq_printf(s, "management=%u audio=%u control=%u invalid=%u\n",
		   ims->management, ims->audio, ims->control, ims->invalid);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_ims);

#endif

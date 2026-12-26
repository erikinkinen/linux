/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_SPEECH_H
#define __MT6763_MD1_SPEECH_H

/* MT6293 speech service, CCIF queue 0. No PCM samples cross this interface. */
#define MD1_SPH_RX		4
#define MD1_SPH_TX		5
#define MD1_SPH_DL_GAIN		0x2f00
#define MD1_SPH_UL_GAIN		0x2f01
#define MD1_SPH_UL_MUTE		0x2f02
#define MD1_SPH_DL_MUTE		0x2f03
#define MD1_SPH_ON		0x2f20
#define MD1_SPH_OFF		0x2f21
#define MD1_SPH_CHANGE		0x2f2b
#define MD1_SPH_NOTIFY		0xaf70
#define MD1_SPH_EPOF		0xaf78
#define MD1_SPH_NETWORK		0xaf90
#define MD1_SPH_ALIVE		0xafa0
#define MD1_SPH_FROM_MD		BIT(15)
#define MD1_SPH_GUARD		0x0a0a0a0a
#define MD1_SPH_CODEC_SIZE	(10 + 2 * 92)

/* Gen93 version 2.0 on Yggdrasil, in bytes. */
#define MD1_SPH_FILTERS		2136
#define MD1_SPH_DMNR		504
#define MD1_SPH_GENERAL		74
#define MD1_SPH_CLARITY		82
#define MD1_SPH_PARAMS		(MD1_SPH_FILTERS + MD1_SPH_DMNR + MD1_SPH_GENERAL + MD1_SPH_CLARITY)

struct md1_speech_config {
	__le32 rate;
	u8 data[MD1_SPH_PARAMS];
};

struct md1_speech {
	struct mutex writer;
	struct mutex lock;
	struct completion done;
	struct md1_speech_config config;
	bool active;
	bool online;
	bool paused;
	bool failed;
	u16 pending;
	u16 expected;
	u16 param;
	int result;
	u32 rx;
	u32 tx;
	u32 alive;
	u32 network;
	u32 network_shared;
	u32 network_missed;
	u32 codec_rate;
	u32 acks;
	u32 unknown;
	u16 last;
	u16 last_ack;
	u32 consumed;
	u32 published;
};

/*
 * Two status words precede three descriptors (offset, capacity, read,
 * write). The first region holds speech parameters, the others AP and
 * MD data. Never take a memory address or a length from a peer descriptor.
 */
static const struct {
	u32 offset;
	u32 capacity;
} md1_sph_regions[] = {
	{ 0x0080, 0x3000 },
	{ 0x3080, 0x2000 },
	{ 0x5080, 0x7f60 },
};

static void md1_speech_format(void __iomem *base)
{
	static_assert(CCCI_AUDIO_SIZE == 0xd000);

	memset_io(base, 0, CCCI_AUDIO_SIZE);
	memset_io(base, 0x0a, 32);
	memset_io(base + CCCI_AUDIO_SIZE - 32, 0x0a, 32);
	for (int i = 0; i < ARRAY_SIZE(md1_sph_regions); i++) {
		writel(md1_sph_regions[i].offset, base + 0x28 + 16 * i);
		writel(md1_sph_regions[i].capacity, base + 0x2c + 16 * i);
	}
	writel(0x7c, base + 0x7c);
	/* Publish the initialized descriptors before AP ready. */
	wmb();
	writel(BIT(0), base + 0x20);
}

static bool md1_speech_valid(void __iomem *base)
{
	for (int i = 0; i < 32; i += 4)
		if (readl(base + i) != MD1_SPH_GUARD ||
		    readl(base + CCCI_AUDIO_SIZE - 32 + i) != MD1_SPH_GUARD)
			return false;
	for (int i = 0; i < ARRAY_SIZE(md1_sph_regions); i++) {
		void __iomem *desc = base + 0x28 + 16 * i;
		u32 size = md1_sph_regions[i].capacity;

		if (readl(desc) != md1_sph_regions[i].offset || readl(desc + 4) != size ||
		    readl(desc + 8) >= size || readl(desc + 12) >= size)
			return false;
	}
	return true;
}

static void md1_speech_online(struct md1_speech *sp)
{
	guard(mutex)(&sp->lock);
	sp->active = false;
	sp->paused = false;
	sp->online = true;
	sp->last_ack = 0;
	sp->consumed = 0;
	sp->published = 0;
	sp->failed = false;
	sp->alive = 0;
	sp->network = 0;
	sp->network_shared = 0;
	sp->network_missed = 0;
	sp->codec_rate = 0;
	sp->rx = 0;
	sp->tx = 0;
	sp->acks = 0;
	sp->unknown = 0;
	sp->last = 0;
}

static void md1_speech_offline(struct md1_speech *sp)
{
	guard(mutex)(&sp->lock);
	sp->online = false;
	sp->active = false;
	memzero_explicit(&sp->config, sizeof(sp->config));
	if (sp->pending || sp->expected) {
		sp->pending = 0;
		sp->expected = 0;
		sp->result = -ESHUTDOWN;
		complete(&sp->done);
	}
}

/* The session worker is the only ring producer, including for acknowledgements. */
static int md1_speech_submit(struct md1_speech *sp, u16 id, u16 arg,
			     const struct md1_speech_config *cfg)
{
	guard(mutex)(&sp->writer);
	scoped_guard(mutex, &sp->lock) {
		if (sp->paused)
			return -EBUSY;
		if (!sp->online || sp->failed)
			return -EHOSTDOWN;
		if (!sp->active && (id == MD1_SPH_DL_GAIN || id == MD1_SPH_UL_GAIN))
			return -ENOTCONN;
		if (cfg) {
			id = sp->active ? MD1_SPH_CHANGE : MD1_SPH_ON;
			sp->config = *cfg;
		} else if (id == MD1_SPH_OFF && !sp->active) {
			return 0;
		}
		reinit_completion(&sp->done);
		sp->param = arg;
		sp->pending = id;
	}
	wait_for_completion_timeout(&sp->done, msecs_to_jiffies(2000));
	guard(mutex)(&sp->lock);
	if (sp->expected || sp->pending) {
		/* A late modem ACK carries no transaction number. Do not reuse it. */
		sp->failed = true;
		sp->pending = 0;
		sp->expected = 0;
		return -ETIMEDOUT;
	}
	return sp->result;
}

static int md1_speech_mute_set(void *data, u64 value)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (value > 1)
		return -EINVAL;
	return md1_speech_submit(data, MD1_SPH_UL_MUTE, value, NULL);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_speech_mute_fops, NULL, md1_speech_mute_set, "%llu\n");

static int md1_speech_dl_mute_set(void *data, u64 value)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (value > 1)
		return -EINVAL;
	return md1_speech_submit(data, MD1_SPH_DL_MUTE, value, NULL);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_speech_dl_mute_fops, NULL, md1_speech_dl_mute_set, "%llu\n");

/* Accept whole dB. The modem uses signed quarter-dB gain, without an ACK. */
static int md1_speech_attenuation_set(void *data, u64 value)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (value > 22)
		return -EINVAL;
	return md1_speech_submit(data, MD1_SPH_DL_GAIN, -(int)value * 4, NULL);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_speech_attenuation_fops, NULL, md1_speech_attenuation_set,
			 "%llu\n");

static int md1_speech_ul_gain_set(void *data, u64 value)
{
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (value > 16)
		return -EINVAL;
	return md1_speech_submit(data, MD1_SPH_UL_GAIN, value * 4, NULL);
}
DEFINE_DEBUGFS_ATTRIBUTE(md1_speech_ul_gain_fops, NULL, md1_speech_ul_gain_set, "%llu\n");

static bool md1_speech_profile_valid(const struct md1_speech_config *cfg)
{
	static const u16 filters[] = { 1, 2, 0x31, 0x1f, 7, 0x20, 0, 0xaa01 };
	static const u16 dmnr[] = { 1, 2, 0x22, 3, 3, 0x20, 0, 0xaa03 };
	static const u16 general[] = { 1, 1, 1, 1, 0, 0, 0, 0xaa02, 0xf };
	static const u16 clarity[] = { 1, 1, 1, 1, 0, 0, 0, 0xaa04, 0xf };
	const u8 *p = cfg->data;
	u32 rate = le32_to_cpu(cfg->rate);
	u16 profile = get_unaligned_le16(p + 16);

	if ((rate != 8000 && rate != 16000) || (profile & 15) > 2 || profile > 0x62)
		return false;
	for (int i = 0; i < ARRAY_SIZE(filters); i++)
		if (get_unaligned_le16(p + 2 * i) != filters[i])
			return false;
	for (int i = 0; i < 3; i++)
		if (get_unaligned_le16(p + 18 + 706 * i) != (0x1fff + 0x1000 * i))
			return false;
	p += MD1_SPH_FILTERS;
	for (int i = 0; i < ARRAY_SIZE(dmnr); i++)
		if (get_unaligned_le16(p + 2 * i) != dmnr[i])
			return false;
	if (get_unaligned_le16(p + 16) != 0x11 || get_unaligned_le16(p + 106) != 0x12 ||
	    get_unaligned_le16(p + 196) != 0x21 || get_unaligned_le16(p + 350) != 0x22)
		return false;
	p += MD1_SPH_DMNR;
	for (int i = 0; i < ARRAY_SIZE(general); i++)
		if (get_unaligned_le16(p + 2 * i) != general[i] ||
		    get_unaligned_le16(p + MD1_SPH_GENERAL + 2 * i) != clarity[i])
			return false;
	return true;
}

static ssize_t md1_speech_write(struct file *file, const char __user *data,
				size_t size, loff_t *pos)
{
	struct md1_speech *sp = file->private_data;
	struct md1_speech_config *cfg;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (size == sizeof(__le32)) {
		__le32 off;

		if (copy_from_user(&off, data, size))
			return -EFAULT;
		if (off)
			return -EINVAL;
		ret = md1_speech_submit(sp, MD1_SPH_OFF, 0, NULL);
	} else {
		if (size != sizeof(*cfg))
			return -EMSGSIZE;
		cfg = memdup_user(data, size);
		if (IS_ERR(cfg))
			return PTR_ERR(cfg);
		if (md1_speech_profile_valid(cfg))
			ret = md1_speech_submit(sp, 0, 0, cfg);
		else
			ret = -EINVAL;
		kfree_sensitive(cfg);
	}
	if (ret)
		return ret;
	return size;
}

static const struct file_operations md1_speech_config_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = md1_speech_write,
};

static int md1_speech_show(struct seq_file *s, void *unused)
{
	struct md1_speech *sp = s->private;

	guard(mutex)(&sp->lock);
	seq_printf(s, "online=%u failed=%u pending=%#x expected=%#x\n",
		   sp->online, sp->failed, sp->pending, sp->expected);
	seq_printf(s, "active=%u consumed=%u published=%u last_ack=%#x\n",
		   sp->active, sp->consumed, sp->published, sp->last_ack);
	seq_printf(s, "codec_rate=%u\n", sp->codec_rate);
	seq_printf(s, "network_shared=%u network_missed=%u\n",
		   sp->network_shared, sp->network_missed);
	seq_printf(s, "rx=%u tx=%u alive=%u network=%u acks=%u unknown=%u last=%#x\n",
		   sp->rx, sp->tx, sp->alive, sp->network, sp->acks, sp->unknown, sp->last);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_speech);

#endif

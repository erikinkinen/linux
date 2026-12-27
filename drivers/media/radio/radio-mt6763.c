// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6763 STP FM receiver.
 * Register sequences and channel parameters derived from MediaTek's
 * MT6627 Android driver (Copyright (C) 2015 MediaTek Inc.).
 */

#include <crypto/sha2.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mt6763-consys.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

#define FM_PATCH_NAME		"mediatek/mt6763/mt6627_fm_v1_patch.bin"
#define FM_COEFF_NAME		"mediatek/mt6763/mt6627_fm_v1_coeff.bin"
#define FM_SEGMENT_SIZE		512
#define FM_TIMEOUT_MS		3000

/* V4L2_TUNER_CAP_LOW units are 62.5 Hz. The synthesizer steps by 50 kHz. */
#define FM_LOW			(87500U * 16)
#define FM_HIGH			(108000U * 16)
#define FM_STEP			(50U * 16)

#define FM_COMMAND		0x01
#define FM_EVENT		0x04
#define FM_READ			0x03
#define FM_WRITE		0x04
#define FM_ENABLE		0x07
#define FM_TUNE			0x09
#define FM_RAMPDOWN		0x0e
#define FM_PATCH		0x12
#define FM_COEFF		0x13
#define FM_HOST_READ		0x18
#define FM_HOST_WRITE		0x19
#define FM_TOP_WRITE		0x20
#define FM_TOP_READ		0x21
#define FM_TOP			0x04

#define FM_HOST_CSPI		0x8013000c
#define FM_HOST_CLOCK		0x80000224
#define FM_HOST_ADIE		0x80101030
#define FM_HOST_AUDIO		0x80101054
#define FM_HOST_AUDIO_RX	0x3f35
#define FM_TWO_WIRE_RX		0xf9ab

/* Basic operations interpreted by the FM task, all operands little endian. */
#define FM_LE16(v)		(u8)(v), (u8)((v) >> 8)
#define FM_LE32(v)		FM_LE16(v), FM_LE16((u32)(v) >> 16)
#define FM_SET(r, v)		0x80, 3, (r), FM_LE16(v)
#define FM_DELAY_US(v)		0x81, 4, FM_LE32(v)
#define FM_MOD(r, keep, v)	0x83, 5, (r), FM_LE16(keep), FM_LE16(v)
#define FM_TOP_SET(r, v)	0x85, 7, FM_TOP, FM_LE16(r), FM_LE32(v)

struct mt6763_fm_reply {
	u8 data[8];
	u8 used;
	u8 op;
	bool tune_ack;
	bool tune_done;
	bool pending;
	u32 value;
	int error;
};

struct mt6763_fm {
	struct v4l2_device v4l2;
	struct video_device radio;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *mute;
	const struct mt6763_stp_transport *stp;
	/* Keep the verified pair through suspend, until the last close. */
	const struct firmware *patch;
	const struct firmware *coeff;
	/* Serialize hardware access, first open, last close and suspend. */
	struct mutex lock;
	/* The STP receive worker never takes lock or calls the transport. */
	struct mutex rx_lock;
	struct completion done;
	struct mt6763_fm_reply reply;
	u32 frequency;
	bool mono;
	bool identified;
	bool mt6625;
	bool connected;
	bool suspended;
	bool restart;
};

static const u16 mt6763_fm_gain[] = {
	0x0000, 0x0519, 0x066a, 0x0814, 0x0a2b, 0x0ccd, 0x101d, 0x1449,
	0x198a, 0x2027, 0x287a, 0x32f5, 0x4027, 0x50c3, 0x65ad, 0x7fff,
};

/*
 * STP boundaries need not match FM event boundaries. Only accept the
 * requested reply. A tune needs one empty ACK and one positive STC event,
 * in either order.
 * No unsolicited event sources (such as RDS) are enabled.
 */
static int mt6763_fm_parse(struct mt6763_fm_reply *reply, const u8 *data, size_t len)
{
	unsigned int expected;

	if (!len)
		return -EOVERFLOW;

	while (len) {
		reply->data[reply->used++] = *data++;
		len--;
		if (reply->used < 4)
			continue;

		switch (reply->op) {
		case FM_READ:
			expected = 2;
			break;
		case FM_HOST_READ:
		case FM_TOP_READ:
			expected = 4;
			break;
		case FM_TUNE:
			expected = get_unaligned_le16(reply->data + 2);
			if (expected > 1 || (expected ? reply->tune_done : reply->tune_ack))
				return -EPROTO;
			break;
		default:
			expected = 0;
		}

		if (reply->data[0] != FM_EVENT || reply->data[1] != reply->op ||
		    get_unaligned_le16(reply->data + 2) != expected)
			return -EPROTO;
		if (reply->used < 4 + expected)
			continue;

		if (reply->op == FM_TUNE) {
			if (expected) {
				if (reply->data[4] != 1)
					return -EIO;
				reply->tune_done = true;
			} else {
				reply->tune_ack = true;
			}
			if (!reply->tune_ack || !reply->tune_done) {
				reply->used = 0;
				continue;
			}
		} else if (expected == 2) {
			reply->value = get_unaligned_le16(reply->data + 4);
		} else if (expected == 4) {
			reply->value = get_unaligned_le32(reply->data + 4);
		}
		return len ? -EPROTO : 0;
	}

	return -EINPROGRESS;
}

static void mt6763_fm_receive(void *context, const u8 *data, size_t len)
{
	struct mt6763_fm *fm = context;
	struct mt6763_fm_reply *reply = &fm->reply;
	int ret;

	guard(mutex)(&fm->rx_lock);
	if (!reply->pending)
		return;
	ret = mt6763_fm_parse(reply, data, len);
	if (ret == -EINPROGRESS)
		return;
	reply->pending = false;
	reply->error = ret;
	complete(&fm->done);
}

static void mt6763_fm_disconnect(struct mt6763_fm *fm)
{
	fm->stp->close(fm->stp->port);
	fm->connected = false;
}

static int mt6763_fm_cmd(struct mt6763_fm *fm, u8 op, const u8 *payload,
			 size_t len, u32 *value)
{
	u8 packet[4 + 2 + FM_SEGMENT_SIZE];
	int ret;

	if (!fm->connected)
		return -EIO;
	if (len > sizeof(packet) - 4)
		return -EMSGSIZE;

	packet[0] = FM_COMMAND;
	packet[1] = op;
	put_unaligned_le16(len, packet + 2);
	memcpy(packet + 4, payload, len);

	mutex_lock(&fm->rx_lock);
	reinit_completion(&fm->done);
	fm->reply = (struct mt6763_fm_reply) { .op = op, .pending = true };
	mutex_unlock(&fm->rx_lock);

	ret = fm->stp->send(fm->stp->port, packet, len + 4);
	if (!ret && !wait_for_completion_timeout(&fm->done, msecs_to_jiffies(FM_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	if (!ret)
		ret = fm->reply.error;
	if (ret) {
		/* No transaction IDs. Never reuse this session after a lost reply. */
		dev_warn_ratelimited(fm->v4l2.dev, "FM command %#x failed (%d)\n", op, ret);
		mt6763_fm_disconnect(fm);
		return ret;
	}
	if (value)
		*value = fm->reply.value;
	return 0;
}

static int mt6763_fm_read(struct mt6763_fm *fm, u8 op, u32 reg, u32 *value)
{
	const u8 host[] = { FM_LE32(reg) };
	const u8 top[] = { FM_TOP, FM_LE16(reg) };

	switch (op) {
	case FM_HOST_READ:
		return mt6763_fm_cmd(fm, op, host, sizeof(host), value);
	case FM_TOP_READ:
		return mt6763_fm_cmd(fm, op, top, sizeof(top), value);
	case FM_READ:
		return mt6763_fm_cmd(fm, op, host, 1, value);
	default:
		return -EINVAL;
	}
}

static int mt6763_fm_write(struct mt6763_fm *fm, u8 op, u32 reg, u32 value)
{
	const u8 host[] = { FM_LE32(reg), FM_LE32(value) };
	const u8 top[] = { FM_TOP, FM_LE16(reg), FM_LE32(value) };
	const u8 spi[] = { (u8)reg, FM_LE16(value) };

	switch (op) {
	case FM_HOST_WRITE:
		return mt6763_fm_cmd(fm, op, host, sizeof(host), NULL);
	case FM_TOP_WRITE:
		return mt6763_fm_cmd(fm, op, top, sizeof(top), NULL);
	case FM_WRITE:
		return mt6763_fm_cmd(fm, op, spi, sizeof(spi), NULL);
	default:
		return -EINVAL;
	}
}

static int mt6763_fm_update(struct mt6763_fm *fm, u8 op, u32 reg, u32 mask, u32 bits)
{
	u32 value;
	int ret;

	ret = mt6763_fm_read(fm, op, reg, &value);
	if (ret)
		return ret;
	if (op == FM_READ)
		op = FM_WRITE;
	else if (op == FM_HOST_READ)
		op = FM_HOST_WRITE;
	else
		op = FM_TOP_WRITE;
	return mt6763_fm_write(fm, op, reg, (value & ~mask) | bits);
}

/* Bound polls on the host instead of sending a firmware wait-until loop. */
static int mt6763_fm_wait(struct mt6763_fm *fm, u8 op, u32 reg, u32 mask, u32 bits)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(200);
	u32 value;
	int ret;

	do {
		usleep_range(1000, 1500);
		ret = mt6763_fm_read(fm, op, reg, &value);
		if (ret)
			return ret;
		if ((value & mask) == bits)
			return 0;
	} while (time_before(jiffies, deadline));

	return -ETIMEDOUT;
}

static int mt6763_fm_download(struct mt6763_fm *fm, u8 op, const struct firmware *fw)
{
	u8 segment[2 + FM_SEGMENT_SIZE];
	size_t offset, size;
	int ret;

	segment[0] = fw->size / FM_SEGMENT_SIZE + 1;
	for (offset = 0; offset <= fw->size; offset += FM_SEGMENT_SIZE) {
		segment[1] = offset / FM_SEGMENT_SIZE;
		size = min_t(size_t, fw->size - offset, FM_SEGMENT_SIZE);
		memcpy(segment + 2, fw->data + offset, size);
		ret = mt6763_fm_cmd(fm, op, segment, size + 2, NULL);
		if (ret)
			return ret;
	}
	return 0;
}

static int mt6763_fm_clocks(struct mt6763_fm *fm)
{
	static const u8 power[] = {
		FM_TOP_SET(0xa10, 0xffffffff),
		FM_TOP_SET(0x60, 0x30),
		FM_TOP_SET(0x60, 0x35),
	};
	static const u8 clocks[] = {
		FM_TOP_SET(0x60, 0x15),
		FM_TOP_SET(0x60, 0x05),
		FM_DELAY_US(10),
		FM_TOP_SET(0x60, 0x45),
		FM_TOP_SET(0x68, 0x3f),
		FM_TOP_SET(0x50, 0x01),
		FM_DELAY_US(3000),
		FM_TOP_SET(0x50, 0x03),
		FM_TOP_SET(0x50, 0x07),
		FM_TOP_SET(0x00, 0),
		FM_SET(0x70, 0x0040),
		FM_MOD(0x61, 0xefff, 0), /* 50 us de-emphasis */
	};
	int ret;

	ret = mt6763_fm_write(fm, FM_HOST_WRITE, FM_HOST_CSPI, 0x801f);
	if (!ret)
		ret = mt6763_fm_update(fm, FM_HOST_READ, FM_HOST_CLOCK, BIT(0), BIT(0));
	if (!ret)
		ret = mt6763_fm_update(fm, FM_HOST_READ, FM_HOST_CLOCK, BIT(16), BIT(16));
	if (!ret)
		ret = mt6763_fm_update(fm, FM_HOST_READ, FM_HOST_ADIE, BIT(1), BIT(1));
	if (!ret)
		ret = mt6763_fm_update(fm, FM_TOP_READ, 0xc0, 3 << 27, 3 << 27);
	if (!ret)
		ret = mt6763_fm_cmd(fm, FM_ENABLE, power, sizeof(power), NULL);
	if (!ret)
		ret = mt6763_fm_wait(fm, FM_TOP_READ, 0x60, 0xa, 0xa);
	if (ret)
		return ret;

	return mt6763_fm_cmd(fm, FM_ENABLE, clocks, sizeof(clocks), NULL);
}

static int mt6763_fm_identify(struct mt6763_fm *fm)
{
	static const u8 request[] = {
		FM_MOD(0x61, 0x7fff, 0x8000),
		FM_MOD(0x61, 0xfffd, 0x0002),
		FM_MOD(0x61, 0xfffe, 0x0000),
	};
	static const u8 reset[] = {
		FM_MOD(0x61, 0x7fff, 0),
		FM_MOD(0x61, 0xfffc, 1),
	};
	u32 id, rom;
	int ret;

	ret = mt6763_fm_read(fm, FM_READ, 0x62, &id);
	if (ret)
		return ret;
	if (id != 0x6625 && id != 0x6627) {
		dev_err(fm->v4l2.dev, "unsupported FM chip %#x\n", id);
		return -ENODEV;
	}

	fm->identified = true;
	fm->mt6625 = id == 0x6625;
	ret = mt6763_fm_cmd(fm, FM_ENABLE, request, sizeof(request), NULL);
	if (!ret)
		ret = mt6763_fm_wait(fm, FM_READ, 0x84, 0xffff, 1);
	if (!ret)
		ret = mt6763_fm_read(fm, FM_READ, 0x83, &rom);
	if (!ret)
		ret = mt6763_fm_cmd(fm, FM_ENABLE, reset, sizeof(reset), NULL);
	if (ret)
		return ret;

	if (rom >> 8) {
		dev_err(fm->v4l2.dev, "unsupported FM DSP ROM %#x\n", rom >> 8);
		return -ENODEV;
	}
	dev_dbg(fm->v4l2.dev, "MT%04x FM, DSP ROM v1\n", id);
	return 0;
}

static int mt6763_fm_init_dsp(struct mt6763_fm *fm)
{
	static const u8 digital[] = {
		FM_SET(0x21, 0xe000),
		FM_SET(0xd8, 0x03f0),
		FM_SET(0xd9, 0x3f04),
		FM_SET(0xda, 0x0014),
		FM_SET(0xdb, 0x2a38),
		FM_SET(0x23, 0x4000), /* 26 MHz */
		FM_SET(0x6a, 0x0021),
		FM_SET(0x6b, 0x0021),
		FM_TOP_SET(0x50, 0x0f),
		FM_MOD(0x61, 0xfffd, 2),
		FM_MOD(0x61, 0xfffe, 0),
	};
	static const u8 rf[] = {
		FM_TOP_SET(0x50, 0x07),
		FM_SET(0x01, 0xbee8),
		FM_SET(0x03, 0xf6ed),
		FM_SET(0x15, 0x0d80),
		FM_SET(0x16, 0x0068),
		FM_SET(0x17, 0x092a),
		FM_SET(0x34, 0x807f),
		FM_SET(0x35, 0x311e),
		FM_TOP_SET(0x50, 0x0f),
		FM_MOD(0x61, 0xffef, 0), /* long antenna */
		FM_MOD(0x9c, 0xfffc, 3), /* mute until tuned */
		FM_SET(0x9b, FM_TWO_WIRE_RX),
	};
	int ret;

	ret = mt6763_fm_write(fm, FM_WRITE, 0x92, 0);
	if (!ret)
		ret = mt6763_fm_write(fm, FM_WRITE, 0x90, 0x40);
	if (!ret)
		ret = mt6763_fm_write(fm, FM_WRITE, 0x90, 0);
	if (!ret)
		ret = mt6763_fm_cmd(fm, FM_ENABLE, digital, sizeof(digital), NULL);
	if (ret)
		return ret;

	msleep(100);
	ret = mt6763_fm_wait(fm, FM_READ, 0x64, 0x1f, 2);
	if (ret)
		return ret;

	/* Enable the muted two-wire input before the first ramp-down. */
	ret = mt6763_fm_cmd(fm, FM_ENABLE, rf, sizeof(rf), NULL);
	if (ret)
		return ret;
	return mt6763_fm_write(fm, FM_HOST_WRITE, FM_HOST_AUDIO, FM_HOST_AUDIO_RX);
}

static int mt6763_fm_power_down(struct mt6763_fm *fm)
{
	static const u8 reset[] = {
		FM_MOD(0x9b, 0xfff8, 0),
		FM_TOP_SET(0x50, 0x330f),
		FM_SET(0x61, 1),
		/* The digital reset sequence requires four consecutive writes. */
		FM_MOD(0x6e, 0xfff8, 0),
		FM_MOD(0x6e, 0xfff8, 0),
		FM_MOD(0x6e, 0xfff8, 0),
		FM_MOD(0x6e, 0xfff8, 0),
	};
	static const u8 off[] = {
		FM_TOP_SET(0x50, 0),
		FM_TOP_SET(0x50, 0x4000),
		FM_TOP_SET(0x50, 0),
		FM_TOP_SET(0x60, 0x05),
		FM_TOP_SET(0x60, 0x15),
		FM_TOP_SET(0x60, 0x35),
		FM_TOP_SET(0x60, 0x30),
	};
	u32 status;
	int ret, err;

	if (fm->identified) {
		ret = mt6763_fm_read(fm, FM_READ, 0x69, &status);
		if (!ret && (status & 1))
			ret = mt6763_fm_write(fm, FM_WRITE, 0x69, status);
		if (!ret)
			ret = mt6763_fm_update(fm, FM_HOST_READ, FM_HOST_AUDIO, 0x6000, 0);
		if (!ret)
			ret = mt6763_fm_cmd(fm, FM_ENABLE, reset, sizeof(reset), NULL);
		if (ret)
			return ret;
	}

	ret = mt6763_fm_cmd(fm, FM_ENABLE, off, sizeof(off), NULL);
	if (!ret)
		ret = mt6763_fm_wait(fm, FM_TOP_READ, 0x60, 0x0a, 0);
	if (!ret && fm->identified)
		ret = mt6763_fm_write(fm, FM_WRITE, 0x6b, 0);
	/* Leave top_ck_en_adie shared with the other connectivity functions. */
	err = mt6763_fm_update(fm, FM_HOST_READ, FM_HOST_CLOCK, BIT(16), 0);
	return ret ?: err;
}

static void mt6763_fm_stop(struct mt6763_fm *fm)
{
	int ret;

	if (!fm->connected)
		return;
	ret = mt6763_fm_power_down(fm);
	if (ret)
		dev_warn_ratelimited(fm->v4l2.dev, "FM power down failed (%d)\n", ret);
	if (fm->connected)
		mt6763_fm_disconnect(fm);
}

static void mt6763_fm_end_session(struct mt6763_fm *fm)
{
	fm->restart = false;
	mt6763_fm_stop(fm);
	release_firmware(fm->coeff);
	release_firmware(fm->patch);
	fm->coeff = NULL;
	fm->patch = NULL;
}

static int mt6763_fm_ramp_down(struct mt6763_fm *fm)
{
	static const u8 prepare[] = {
		FM_TOP_SET(0x50, 0x07),
		FM_MOD(0x0f, 0xf800, 0),
		FM_TOP_SET(0x50, 0x0f),
		FM_SET(0x6a, 0),
		FM_SET(0x6b, 0),
	};
	static const u8 ramp[] = {
		FM_MOD(0x63, 0xfff0, 0),
		FM_MOD(0x63, 0xffff, 0x0100),
	};
	static const u8 finish[] = {
		FM_MOD(0x63, 0xfeff, 0),
		FM_MOD(0x69, 0xffff, 1),
		FM_SET(0x6b, 0x21),
		FM_SET(0x6a, 0x21),
	};
	int ret;

	ret = mt6763_fm_cmd(fm, FM_ENABLE, prepare, sizeof(prepare), NULL);
	if (!ret)
		ret = mt6763_fm_cmd(fm, FM_RAMPDOWN, ramp, sizeof(ramp), NULL);
	if (!ret)
		ret = mt6763_fm_wait(fm, FM_READ, 0x69, 1, 1);
	if (ret)
		return ret;
	return mt6763_fm_cmd(fm, FM_ENABLE, finish, sizeof(finish), NULL);
}

/* MT6627 channel table, restricted to 87.5-108 MHz, in 10 kHz units. */
static u16 mt6763_fm_channel(u16 freq)
{
	u16 channel = (freq - 6400) / 5;

	switch (freq) {
	case 8810:
	case 9210:
	case 9220:
	case 9230:
	case 9950:
	case 9980:
	case 9990:
	case 10750:
	case 10760:
		return channel | 0x1000;
	case 8850:
	case 9370:
	case 9550:
	case 9840:
	case 10030:
	case 10260:
	case 10410:
	case 10420:
		return channel | 0x2000;
	case 10400:
		return channel | 0x8000;
	default:
		return channel;
	}
}

static bool mt6763_fm_tdd(u16 freq)
{
	return !(freq % 10) && ((freq >= 9040 && freq <= 9110) ||
				(freq >= 9790 && freq <= 9940) || freq >= 10690);
}

static int mt6763_fm_mode(struct mt6763_fm *fm, bool mono)
{
	const u8 mode[] = {
		FM_TOP_SET(0x50, 0x07),
		FM_MOD(0x75, 0xfff7, mono ? 8 : 0),
		FM_TOP_SET(0x50, 0x0f),
	};

	return mt6763_fm_cmd(fm, FM_ENABLE, mode, sizeof(mode), NULL);
}

static int mt6763_fm_tune(struct mt6763_fm *fm, u32 frequency)
{
	u16 freq = frequency / 160;
	bool hop = fm->mt6625 && (freq == 8810 || freq == 9210 ||
				  freq == 9220 || freq == 10240);
	u16 channel = mt6763_fm_channel(freq);
	const u8 setup[] = {
		FM_TOP_SET(0x50, 0x07),
		FM_MOD(0x0f, 0xf800, 0x0455),
		FM_MOD(0x30, 0xfff3, mt6763_fm_tdd(freq) ? 8 : 0),
		FM_TOP_SET(0x50, 0x0f),
		FM_MOD(0x65, 0x0c00, channel),
		FM_SET(0x9b, FM_TWO_WIRE_RX),
	};
	static const u8 tune[] = { FM_MOD(0x63, 0xfff8, 1) };
	int ret;

	ret = mt6763_fm_ramp_down(fm);
	if (!ret)
		ret = mt6763_fm_cmd(fm, FM_ENABLE, setup, sizeof(setup), NULL);
	if (!ret)
		ret = mt6763_fm_write(fm, FM_HOST_WRITE, FM_HOST_AUDIO, FM_HOST_AUDIO_RX);
	if (!ret && fm->mt6625)
		ret = mt6763_fm_update(fm, FM_READ, 0x9c, BIT(7), hop ? BIT(7) : 0);
	if (!ret && hop)
		ret = mt6763_fm_update(fm, FM_HOST_READ, FM_HOST_AUDIO, BIT(15), BIT(15));
	if (!ret)
		ret = mt6763_fm_cmd(fm, FM_TUNE, tune, sizeof(tune), NULL);
	if (ret)
		mt6763_fm_stop(fm);
	else
		fm->frequency = frequency;
	return ret;
}

static int mt6763_fm_firmware(struct mt6763_fm *fm, const char *name, size_t size,
			      const u8 *expected, const struct firmware **fw)
{
	u8 digest[SHA256_DIGEST_SIZE];
	int ret;

	ret = request_firmware_direct(fw, name, fm->v4l2.dev);
	if (ret)
		return ret;
	if ((*fw)->size != size)
		return -EINVAL;
	sha256((*fw)->data, size, digest);
	if (memcmp(digest, expected, sizeof(digest)))
		return -EBADMSG;
	return 0;
}

static int mt6763_fm_load_firmware(struct mt6763_fm *fm)
{
	static const u8 patch_sha256[SHA256_DIGEST_SIZE] = {
		0xba, 0x35, 0xc7, 0x4d, 0x26, 0x66, 0x07, 0x29,
		0xca, 0xf8, 0x3b, 0x41, 0xa5, 0x67, 0xe7, 0x00,
		0xf6, 0x33, 0xb6, 0xc9, 0x93, 0x84, 0xdf, 0xa6,
		0xcb, 0xb3, 0xc1, 0x7c, 0xeb, 0x76, 0x7e, 0x26,
	};
	static const u8 coeff_sha256[SHA256_DIGEST_SIZE] = {
		0xd3, 0x2f, 0x4a, 0x16, 0xb3, 0x5f, 0x95, 0x0e,
		0xd1, 0xa5, 0x7f, 0x2a, 0xe8, 0x8f, 0x77, 0xac,
		0x4b, 0x56, 0x74, 0xd5, 0xc4, 0x21, 0x0b, 0x65,
		0xf6, 0xfe, 0x79, 0x12, 0x90, 0x1f, 0xd8, 0xdb,
	};
	int ret;

	/* Verify the complete v1 pair before taking any radio power vote. */
	ret = mt6763_fm_firmware(fm, FM_PATCH_NAME, 1028, patch_sha256, &fm->patch);
	if (!ret)
		ret = mt6763_fm_firmware(fm, FM_COEFF_NAME, 1092, coeff_sha256, &fm->coeff);
	if (ret)
		dev_err_ratelimited(fm->v4l2.dev, "FM firmware unavailable or invalid (%d)\n", ret);
	return ret;
}

static int mt6763_fm_start(struct mt6763_fm *fm, bool new_session)
{
	int ret;

	fm->identified = false;
	ret = fm->stp->open(fm->stp->port, fm, mt6763_fm_receive);
	if (ret)
		return ret;
	fm->connected = true;
	ret = mt6763_fm_clocks(fm);
	if (!ret)
		ret = mt6763_fm_identify(fm);
	if (!ret)
		ret = mt6763_fm_download(fm, FM_PATCH, fm->patch);
	if (!ret)
		ret = mt6763_fm_download(fm, FM_COEFF, fm->coeff);
	if (!ret)
		ret = mt6763_fm_init_dsp(fm);
	if (!ret)
		ret = mt6763_fm_tune(fm, fm->frequency);
	if (!ret)
		ret = mt6763_fm_mode(fm, fm->mono);
	/* Only a live session resuming from suspend may replay mute=0. */
	if (!ret && new_session)
		ret = v4l2_ctrl_s_ctrl(fm->mute, 1);
	if (!ret)
		ret = v4l2_ctrl_handler_setup(&fm->controls);
	if (ret)
		mt6763_fm_stop(fm);
	return ret;
}

static int mt6763_fm_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mt6763_fm *fm = container_of(ctrl->handler, struct mt6763_fm, controls);

	/* V4L2 skips s_ctrl when the requested value matches its cache. */
	return fm->connected ? 0 : -EIO;
}

static int mt6763_fm_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mt6763_fm *fm = container_of(ctrl->handler, struct mt6763_fm, controls);

	switch (ctrl->id) {
	case V4L2_CID_AUDIO_MUTE:
		return mt6763_fm_update(fm, FM_READ, 0x9c, 3, ctrl->val ? 3 : 0);
	case V4L2_CID_AUDIO_VOLUME:
		return mt6763_fm_write(fm, FM_WRITE, 0x7d, mt6763_fm_gain[ctrl->val]);
	default:
		return -EINVAL;
	}
}

static int mt6763_fm_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "radio-mt6763");
	strscpy(cap->card, "MediaTek MT6763 FM");
	return 0;
}

static int mt6763_fm_get_tuner(struct file *file, void *priv, struct v4l2_tuner *tuner)
{
	struct mt6763_fm *fm = video_drvdata(file);
	int ret, dbm;
	u32 value;

	if (tuner->index)
		return -EINVAL;
	ret = mt6763_fm_read(fm, FM_READ, 0x6c, &value);
	if (ret)
		return ret;

	strscpy(tuner->name, "FM");
	tuner->type = V4L2_TUNER_RADIO;
	tuner->capability = V4L2_TUNER_CAP_LOW | V4L2_TUNER_CAP_STEREO;
	tuner->rangelow = FM_LOW;
	tuner->rangehigh = FM_HIGH;
	tuner->audmode = fm->mono ? V4L2_TUNER_MODE_MONO : V4L2_TUNER_MODE_STEREO;
	tuner->rxsubchans = value & BIT(12) ? V4L2_TUNER_SUB_STEREO : V4L2_TUNER_SUB_MONO;
	/* Signed 10-bit RSSI in 3/8 dBm. Scale -120 to -30 dBm to V4L2. */
	dbm = (sign_extend32(value, 9) * 6) >> 4;
	tuner->signal = clamp(dbm + 120, 0, 90) * 65535 / 90;
	return 0;
}

static int mt6763_fm_set_tuner(struct file *file, void *priv, const struct v4l2_tuner *tuner)
{
	struct mt6763_fm *fm = video_drvdata(file);
	bool mono = tuner->audmode == V4L2_TUNER_MODE_MONO;
	int ret;

	if (tuner->index || (!mono && tuner->audmode != V4L2_TUNER_MODE_STEREO))
		return -EINVAL;
	ret = mt6763_fm_mode(fm, mono);
	if (!ret)
		fm->mono = mono;
	return ret;
}

static int mt6763_fm_get_freq(struct file *file, void *priv, struct v4l2_frequency *freq)
{
	struct mt6763_fm *fm = video_drvdata(file);

	if (freq->tuner)
		return -EINVAL;
	if (!fm->connected)
		return -EIO;
	freq->type = V4L2_TUNER_RADIO;
	freq->frequency = fm->frequency;
	return 0;
}

static int mt6763_fm_set_freq(struct file *file, void *priv, const struct v4l2_frequency *freq)
{
	struct mt6763_fm *fm = video_drvdata(file);
	u32 frequency;

	if (freq->tuner || freq->type != V4L2_TUNER_RADIO)
		return -EINVAL;
	frequency = clamp(freq->frequency, FM_LOW, FM_HIGH);
	frequency = DIV_ROUND_CLOSEST(frequency, FM_STEP) * FM_STEP;
	return mt6763_fm_tune(fm, frequency);
}

static int mt6763_fm_open(struct file *file)
{
	struct mt6763_fm *fm = video_drvdata(file);
	int ret;

	guard(mutex)(&fm->lock);
	if (!video_is_registered(&fm->radio))
		return -ENODEV;
	if (fm->suspended)
		return -EBUSY;
	ret = v4l2_fh_open(file);
	if (ret)
		return ret;
	if (v4l2_fh_is_singular_file(file)) {
		ret = mt6763_fm_load_firmware(fm);
		if (!ret)
			ret = mt6763_fm_start(fm, true);
		if (ret)
			mt6763_fm_end_session(fm);
	} else if (!fm->connected) {
		ret = -EIO;
	}
	if (ret)
		v4l2_fh_release(file);
	return ret;
}

static int mt6763_fm_release(struct file *file)
{
	struct mt6763_fm *fm = video_drvdata(file);

	guard(mutex)(&fm->lock);
	if (v4l2_fh_is_singular_file(file))
		mt6763_fm_end_session(fm);
	return v4l2_fh_release(file);
}

static int mt6763_fm_suspend(struct device *dev)
{
	struct mt6763_fm *fm = dev_get_drvdata(dev);

	guard(mutex)(&fm->lock);
	fm->suspended = true;
	fm->restart = fm->connected;
	mt6763_fm_stop(fm);
	return 0;
}

static int mt6763_fm_resume(struct device *dev)
{
	struct mt6763_fm *fm = dev_get_drvdata(dev);

	guard(mutex)(&fm->lock);
	fm->suspended = false;
	if (!fm->restart)
		return 0;
	fm->restart = false;
	return mt6763_fm_start(fm, false);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6763_fm_pm, mt6763_fm_suspend, mt6763_fm_resume);

static const struct v4l2_ctrl_ops mt6763_fm_ctrl_ops = {
	.try_ctrl = mt6763_fm_try_ctrl,
	.s_ctrl = mt6763_fm_ctrl,
};

static const struct v4l2_file_operations mt6763_fm_fops = {
	.owner = THIS_MODULE,
	.open = mt6763_fm_open,
	.release = mt6763_fm_release,
	.poll = v4l2_ctrl_poll,
	.unlocked_ioctl = video_ioctl2,
};

static const struct v4l2_ioctl_ops mt6763_fm_ioctl_ops = {
	.vidioc_querycap = mt6763_fm_querycap,
	.vidioc_g_tuner = mt6763_fm_get_tuner,
	.vidioc_s_tuner = mt6763_fm_set_tuner,
	.vidioc_g_frequency = mt6763_fm_get_freq,
	.vidioc_s_frequency = mt6763_fm_set_freq,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static void mt6763_fm_free(struct v4l2_device *v4l2)
{
	struct mt6763_fm *fm = container_of(v4l2, struct mt6763_fm, v4l2);

	v4l2_ctrl_handler_free(&fm->controls);
	v4l2_device_unregister(v4l2);
	kfree(fm);
}

static int mt6763_fm_probe(struct platform_device *pdev)
{
	const struct mt6763_stp_transport *stp = dev_get_platdata(&pdev->dev);
	struct mt6763_fm *fm;
	int ret;

	if (!stp)
		return -ENODEV;

	fm = kzalloc_obj(*fm);
	if (!fm)
		return -ENOMEM;
	fm->stp = stp;
	fm->frequency = FM_LOW;
	mutex_init(&fm->lock);
	mutex_init(&fm->rx_lock);
	init_completion(&fm->done);

	/* video_device and open files may outlive the STP platform child. */
	fm->v4l2.release = mt6763_fm_free;
	ret = v4l2_device_register(&pdev->dev, &fm->v4l2);
	if (ret) {
		kfree(fm);
		return ret;
	}
	platform_set_drvdata(pdev, fm);

	v4l2_ctrl_handler_init(&fm->controls, 2);
	v4l2_ctrl_new_std(&fm->controls, &mt6763_fm_ctrl_ops, V4L2_CID_AUDIO_VOLUME,
			  0, ARRAY_SIZE(mt6763_fm_gain) - 1, 1, 8);
	fm->mute = v4l2_ctrl_new_std(&fm->controls, &mt6763_fm_ctrl_ops,
				     V4L2_CID_AUDIO_MUTE, 0, 1, 1, 1);
	ret = fm->controls.error;
	if (ret)
		goto err_put;

	strscpy(fm->radio.name, "MediaTek MT6763 FM");
	fm->radio.v4l2_dev = &fm->v4l2;
	fm->radio.lock = &fm->lock;
	fm->radio.fops = &mt6763_fm_fops;
	fm->radio.ioctl_ops = &mt6763_fm_ioctl_ops;
	fm->radio.ctrl_handler = &fm->controls;
	fm->radio.release = video_device_release_empty;
	fm->radio.device_caps = V4L2_CAP_RADIO | V4L2_CAP_TUNER;
	video_set_drvdata(&fm->radio, fm);
	ret = video_register_device(&fm->radio, VFL_TYPE_RADIO, -1);
	if (!ret)
		return 0;

err_put:
	v4l2_device_put(&fm->v4l2);
	return ret;
}

static void mt6763_fm_remove(struct platform_device *pdev)
{
	struct mt6763_fm *fm = platform_get_drvdata(pdev);

	mutex_lock(&fm->lock);
	video_unregister_device(&fm->radio);
	mt6763_fm_end_session(fm);
	v4l2_device_disconnect(&fm->v4l2);
	mutex_unlock(&fm->lock);
	v4l2_device_put(&fm->v4l2);
}

static void mt6763_fm_shutdown(struct platform_device *pdev)
{
	mt6763_fm_suspend(&pdev->dev);
}

static struct platform_driver mt6763_fm_driver = {
	.probe = mt6763_fm_probe,
	.remove = mt6763_fm_remove,
	.shutdown = mt6763_fm_shutdown,
	.driver = {
		.name = "mt6763-fm",
		.pm = pm_sleep_ptr(&mt6763_fm_pm),
	},
};
module_platform_driver(mt6763_fm_driver);

MODULE_ALIAS("platform:mt6763-fm");
MODULE_FIRMWARE(FM_PATCH_NAME);
MODULE_FIRMWARE(FM_COEFF_NAME);
MODULE_DESCRIPTION("MediaTek MT6763 STP FM receiver");
MODULE_LICENSE("GPL");

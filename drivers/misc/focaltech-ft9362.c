// SPDX-License-Identifier: GPL-2.0-only
/* FocalTech FT9362 SPI fingerprint sensor */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/focaltech_fp.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define FT9362_ID		0x9362
#define FT9362_REG_ID		0x9a8b
#define FT9362_REG_STATUS	0x9a82
#define FT9362_REG_MASK		0x9a83
#define FT9362_REG_ACK		0x9a84
#define FT9362_REG_SCAN		0x9800
#define FT9362_REG_DAC		0x9801
#define FT9362_REG_FIFO		0x9a05
#define FT9362_REG_DETECT	0x9881
#define FT9362_REG_TRIGGER	0x9885
#define FT9362_DOWN		BIT(1)
#define FT9362_UP		BIT(2)
#define FT9362_ADC_DONE		BIT(3)
#define FT9362_FAULT		0x0610
#define FT9362_SCAN_DONE	BIT(5)
#define FT9362_CHANNELS		4
#define FT9362_SFR_BANK		0x9a
#define FT9362_SFR_MODE		0x80
#define FT9362_SFR_SPI		0xc6
#define FT9362_HEADER		6
/* Fit the header and a whole number of rows in one SPI packet. */
#define FT9362_BURST		(7 * FT9362_WIDTH)
#define FT9362_XFER_SIZE	(FT9362_HEADER + FT9362_BURST * 2)

struct ft9362 {
	struct spi_device *spi;
	struct miscdevice misc;
	struct kref ref;
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	struct pinctrl *pinctrl;
	struct pinctrl_state *idle;
	struct pinctrl_state *active;
	struct completion ready;
	struct input_dev *input;
	struct work_struct work;
	struct mutex lock; /* Serializes file operations with suspend and unbind. */
	u8 *tx;
	u8 *rx;
	u16 *frame;
	u8 dac;
	bool opened;
	bool powered;
	bool listening;
	bool detecting;
	bool down;
	bool suspended;
	bool irq_wake;
	bool cleanup_pending;
	bool dead;
};

static void ft9362_release(struct kref *ref)
{
	struct ft9362 *fp = container_of(ref, struct ft9362, ref);

	kfree(fp);
}

static void ft9362_put(void *data)
{
	struct ft9362 *fp = data;

	kref_put(&fp->ref, ft9362_release);
}

static irqreturn_t ft9362_irq(int irq, void *data)
{
	struct ft9362 *fp = data;

	if (READ_ONCE(fp->detecting))
		schedule_work(&fp->work);
	else
		complete(&fp->ready);
	return IRQ_HANDLED;
}

/* Every command and its reply share a single assertion of chip select. */
static int ft9362_transfer(struct ft9362 *fp, u8 opcode, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = fp->tx,
		.rx_buf = fp->rx,
		.len = len,
	};

	fp->tx[0] = opcode;
	fp->tx[1] = ~opcode;
	return spi_sync_transfer(fp->spi, &xfer, 1);
}

static int ft9362_command(struct ft9362 *fp, u8 opcode)
{
	int ret;

	fp->tx[2] = 0;
	ret = ft9362_transfer(fp, opcode, 3);
	if (!ret)
		usleep_range(1000, 1500);
	return ret;
}

static int ft9362_sfr_write(struct ft9362 *fp, u8 reg, u8 value)
{
	fp->tx[2] = reg;
	fp->tx[3] = value;
	return ft9362_transfer(fp, 0x09, 4);
}

static int ft9362_sfr_read(struct ft9362 *fp, u8 reg, u8 *value)
{
	int ret;

	fp->tx[2] = reg;
	fp->tx[3] = 0;
	fp->tx[4] = 0;
	ret = ft9362_transfer(fp, 0x08, 5);
	if (!ret)
		*value = fp->rx[4];
	return ret;
}

/* SRAM and FIFO addresses and words are big endian. Counts start at zero. */
static int ft9362_write(struct ft9362 *fp, u16 reg, u16 value)
{
	put_unaligned_be16(reg, fp->tx + 2);
	put_unaligned_be16(0, fp->tx + 4);
	put_unaligned_be16(value, fp->tx + FT9362_HEADER);
	return ft9362_transfer(fp, 0x05, FT9362_HEADER + 2);
}

static int ft9362_read_reg(struct ft9362 *fp, u16 reg, u16 *value)
{
	int ret;

	put_unaligned_be16(reg, fp->tx + 2);
	memset(fp->tx + 4, 0, 4);
	ret = ft9362_transfer(fp, 0x04, FT9362_HEADER + 2);
	if (!ret)
		*value = get_unaligned_be16(fp->rx + FT9362_HEADER);
	return ret;
}

static int ft9362_idle(struct ft9362 *fp)
{
	u8 mode;
	int ret;

	ret = ft9362_command(fp, 0x5a);
	if (ret)
		return ret;
	ret = ft9362_sfr_read(fp, FT9362_SFR_MODE, &mode);
	if (ret)
		return ret;
	if (mode != 0x50) {
		ret = ft9362_command(fp, 0xc0);
		if (ret)
			return ret;
	}
	return ft9362_command(fp, 0xa5);
}

static int ft9362_identify(struct ft9362 *fp)
{
	u16 id;
	u8 mode;
	int ret, i;

	/* Verify the transport and repeat the ID read before any scan writes. */
	for (i = 0; i < 2; i++) {
		ret = ft9362_sfr_write(fp, FT9362_SFR_SPI, 1);
		if (ret)
			return ret;
		usleep_range(4000, 5000);
		ret = ft9362_sfr_read(fp, FT9362_SFR_SPI, &mode);
		if (ret)
			return ret;
		if (mode != 1)
			return -EPROTO;
		ret = ft9362_read_reg(fp, FT9362_REG_ID, &id);
		if (ret)
			return ret;
		if (id != FT9362_ID)
			return -ENODEV;
	}
	return 0;
}

static int ft9362_configure(struct ft9362 *fp, u8 dac)
{
	/* Volatile image mode settings for the 64 x 80 array, 2 MHz scan. */
	static const struct {
		u16 reg;
		u16 value;
	} scan[] = {
		{ 0x980a, 0x0483 }, { 0x980b, 0x0208 },
		{ 0x9807, 0x18e1 }, { 0x9887, 0x0002 },
		{ 0x9805, 0x0000 }, { 0x9811, 0x01fe },
	};
	static const u8 timing[][2] = {
		{ 0x8e, 0xf4 }, { 0x90, 0x00 }, { 0x91, 0x07 },
		{ 0x92, 0xd0 }, { 0x90, 0x01 },
	};
	u16 value;
	int ret, i;

	ret = ft9362_idle(fp);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_DAC, 0xfc80 | dac);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_SCAN, 0x4ffe);
	if (ret)
		return ret;
	ret = ft9362_write(fp, 0x9804, 0x27ca);
	if (ret)
		return ret;
	ret = ft9362_read_reg(fp, 0x9806, &value);
	if (ret)
		return ret;
	ret = ft9362_write(fp, 0x9806, (value & 0x00ff) | 0x0400);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(scan); i++) {
		ret = ft9362_write(fp, scan[i].reg, scan[i].value);
		if (ret)
			return ret;
	}
	ret = ft9362_read_reg(fp, FT9362_REG_MASK, &value);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_MASK, value | 0x0060);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(timing); i++) {
		ret = ft9362_sfr_write(fp, timing[i][0], timing[i][1]);
		if (ret)
			return ret;
	}
	return 0;
}

static int ft9362_image_mode(struct ft9362 *fp, u8 dac)
{
	u8 mode;
	int ret, i;

	ret = ft9362_configure(fp, dac);
	if (ret)
		return ret;
	ret = ft9362_command(fp, 0xc4);
	if (ret)
		return ret;
	for (i = 0; i < 10; i++) {
		ret = ft9362_sfr_read(fp, FT9362_SFR_MODE, &mode);
		if (ret)
			return ret;
		if (mode == 0x54)
			return 0;
		usleep_range(500, 1000);
	}
	return -ETIMEDOUT;
}

static int ft9362_scan(struct ft9362 *fp, u8 dac)
{
	u16 value;
	unsigned int i, offset, words;
	int ret;

	ret = ft9362_image_mode(fp, dac);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_ACK, FT9362_SCAN_DONE);
	if (ret)
		return ret;
	reinit_completion(&fp->ready);
	ret = ft9362_write(fp, FT9362_REG_SCAN, 0x4fff);
	if (ret)
		return ret;

	/* An IRQ may also signal other conditions. Only trust scan complete. */
	for (i = 0; i < 10; i++) {
		wait_for_completion_timeout(&fp->ready, msecs_to_jiffies(5));
		ret = ft9362_read_reg(fp, FT9362_REG_STATUS, &value);
		if (ret)
			return ret;
		if (value & FT9362_SCAN_DONE)
			break;
	}
	if (!(value & FT9362_SCAN_DONE))
		return -ETIMEDOUT;

	put_unaligned_be16(FT9362_REG_FIFO, fp->tx + 2);
	memset(fp->tx + FT9362_HEADER, 0, FT9362_BURST * 2);
	for (offset = 0; offset < FT9362_FRAME_SIZE; offset += words) {
		words = min_t(unsigned int, FT9362_BURST, FT9362_FRAME_SIZE - offset);
		put_unaligned_be16(words - 1, fp->tx + 4);
		ret = ft9362_transfer(fp, 0x06, FT9362_HEADER + words * 2);
		if (ret)
			return ret;
		for (i = 0; i < words; i++) {
			value = get_unaligned_be16(fp->rx + FT9362_HEADER + 2 * i);
			if (value > 0xfff)
				return -EBADMSG;
			fp->frame[offset + i] = value;
		}
	}
	ret = ft9362_write(fp, FT9362_REG_ACK, FT9362_SCAN_DONE);
	if (ret)
		return ret;
	return ft9362_idle(fp);
}

/* Find a useful analog offset on the clear surface, once per power cycle. */
static int ft9362_calibrate(struct ft9362 *fp)
{
	int low = 20, high = 120, dac = 57, best = 0, error = 4096;
	int ret, delta, x, y;
	unsigned int sum;

	while (low <= high) {
		if (signal_pending(current))
			return -ERESTARTSYS;
		ret = ft9362_scan(fp, dac);
		if (ret)
			return ret;
		sum = 0;
		for (y = 10; y < FT9362_HEIGHT - 10; y++)
			for (x = 8; x < FT9362_WIDTH - 8; x++)
				sum += fp->frame[y * FT9362_WIDTH + x];
		delta = (int)(sum / ((FT9362_HEIGHT - 20) * (FT9362_WIDTH - 16))) - 2350;
		if (abs(delta) < error) {
			error = abs(delta);
			best = dac;
		}
		if (error <= 240)
			break;
		if (delta < 0)
			low = dac + 1;
		else
			high = dac - 1;
		dac = (low + high) / 2;
	}
	if (error > 1280)
		return -ERANGE;

	fp->dac = best;
	return 0;
}

static int ft9362_stop(struct ft9362 *fp)
{
	int ret, err;

	if (!fp->powered && !fp->cleanup_pending)
		return 0;
	if (fp->irq_wake) {
		disable_irq_wake(fp->spi->irq);
		fp->irq_wake = false;
	}
	if (fp->powered)
		disable_irq(fp->spi->irq);
	WRITE_ONCE(fp->detecting, false);
	fp->down = false;
	fp->powered = false;
	fp->dac = 0;
	ret = gpiod_set_value_cansleep(fp->reset, 1);
	err = gpiod_set_value_cansleep(fp->enable, 0);
	if (!ret)
		ret = err;
	err = pinctrl_select_state(fp->pinctrl, fp->idle);
	if (!ret)
		ret = err;

	fp->cleanup_pending = !!ret;
	if (ret)
		dev_err_ratelimited(fp->misc.parent, "Power down failed: %d\n", ret);
	return ret;
}

static int ft9362_start(struct ft9362 *fp)
{
	int ret;

	if (fp->powered && !fp->detecting)
		return 0;
	ret = ft9362_stop(fp);
	if (ret)
		return ret;
	fp->cleanup_pending = true;
	ret = pinctrl_select_state(fp->pinctrl, fp->active);
	if (ret)
		goto fail;
	ret = gpiod_set_value_cansleep(fp->reset, 0);
	if (ret)
		goto fail;
	ret = gpiod_set_value_cansleep(fp->enable, 1);
	if (ret)
		goto fail;
	usleep_range(1000, 1500);
	ret = gpiod_set_value_cansleep(fp->reset, 1);
	if (ret)
		goto fail;
	usleep_range(10000, 11000);
	ret = gpiod_set_value_cansleep(fp->reset, 0);
	if (ret)
		goto fail;
	msleep(80);
	ret = ft9362_identify(fp);
	if (ret)
		goto fail;
	enable_irq(fp->spi->irq);
	fp->powered = true;
	fp->cleanup_pending = false;
	return 0;

fail:
	ft9362_stop(fp);
	return ret;
}

/*
 * Finger detection uses four aggregate capacitance channels. It shares
 * timing setup with image mode, but never starts a scan or reads the FIFO.
 */
static int ft9362_detector_setup(struct ft9362 *fp)
{
	static const struct {
		u16 reg;
		u16 keep;
		u16 set;
	} settings[] = {
		{ 0x980c, 0, 0 }, /* Calibrate the detector offset first. */
		{ FT9362_REG_SCAN, 0, 0x07fe },
		{ 0x9804, 0, 0x27c8 },
		{ 0x9807, 0, 0x1671 },
		{ 0x9808, 0, 0x0801 },
		{ 0x9887, 0, 5 },
		{ 0x9806, 0xc07f, 0x0980 },
		{ 0x980a, 0xc000, 0x0987 },
		{ 0x980b, 0xc000, 0x0491 },
		{ 0x980d, 0, 0x0384 },
		{ 0x9888, 0xfc03, 0 },
		{ 0x9880, 0, 0x2d32 }, /* Release/press thresholds. */
		{ FT9362_REG_DETECT, 0, 0x0f8e }, /* Manual trigger. */
		{ 0x9884, 0xfff8, 3 },
		{ 0x9a8a, 0, 0x00ff },
		{ FT9362_REG_MASK, 0xff80, FT9362_ADC_DONE },
	};
	static const u16 keep[] = { 0xe000, 0xffc0, 0xffff };
	static const u16 set[] = { 0x0444, 0x0021, 0x00c0 };
	u16 value;
	int i, ret, err;

	ret = ft9362_configure(fp, 27);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(settings); i++) {
		value = 0;
		if (settings[i].keep) {
			ret = ft9362_read_reg(fp, settings[i].reg, &value);
			if (ret)
				return ret;
		}
		value = (value & settings[i].keep) | settings[i].set;
		ret = ft9362_write(fp, settings[i].reg, value);
		if (ret)
			return ret;
	}

	/* Set the channel geometry in the volatile parameter bank. */
	ret = ft9362_sfr_write(fp, FT9362_SFR_BANK, 0x5a);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(keep); i++) {
		ret = ft9362_read_reg(fp, 0x80c0 + i, &value);
		if (ret)
			break;
		ret = ft9362_write(fp, 0x80c0 + i, (value & keep[i]) | set[i]);
		if (ret)
			break;
	}
	err = ft9362_sfr_write(fp, FT9362_SFR_BANK, 0);
	return ret ?: err;
}

static int ft9362_sample(struct ft9362 *fp, u16 bank, u8 dac, u16 *sample)
{
	u16 status;
	int i, ret;

	ret = ft9362_idle(fp);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_DAC, 0xfc80 | dac);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_ACK, FT9362_ADC_DONE);
	if (ret)
		return ret;
	ret = ft9362_command(fp, 0xc2);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_TRIGGER, 1);
	if (ret)
		return ret;
	for (i = 0; i < 5; i++) {
		ret = ft9362_read_reg(fp, FT9362_REG_STATUS, &status);
		if (ret)
			return ret;
		if (status & FT9362_ADC_DONE)
			break;
		usleep_range(1000, 1500);
	}
	if (!(status & FT9362_ADC_DONE))
		return -ETIMEDOUT;

	put_unaligned_be16(bank + 8, fp->tx + 2);
	put_unaligned_be16(FT9362_CHANNELS - 1, fp->tx + 4);
	memset(fp->tx + FT9362_HEADER, 0, 2 * FT9362_CHANNELS);
	ret = ft9362_transfer(fp, 0x04, FT9362_HEADER + 2 * FT9362_CHANNELS);
	if (ret)
		return ret;
	for (i = 0; i < FT9362_CHANNELS; i++) {
		sample[i] = get_unaligned_be16(fp->rx + FT9362_HEADER + 2 * i);
		if (sample[i] > 1023)
			return -ERANGE;
	}
	return 0;
}

static int ft9362_detector_calibrate(struct ft9362 *fp, u16 bank)
{
	u16 sample[FT9362_CHANNELS], prev[FT9362_CHANNELS], ref[FT9362_CHANNELS];
	int low = 0, high = 127, dac = 27, stable = 0;
	int i, j, ret, err, sum;

	/* Find the first DAC setting above the ten-bit converter midpoint. */
	while (low < high) {
		ret = ft9362_sample(fp, bank, dac, sample);
		if (ret)
			return ret;
		sum = 0;
		for (j = 0; j < FT9362_CHANNELS; j++)
			sum += sample[j];
		if (sum / FT9362_CHANNELS > 512)
			high = dac;
		else
			low = dac + 1;
		dac = (low + high) / 2;
	}

	ret = ft9362_write(fp, 0x980c, 0x0600);
	if (ret)
		return ret;
	for (i = 0; i < 10 && stable < 3; i++) {
		ret = ft9362_sample(fp, bank, dac, sample);
		if (ret)
			return ret;
		stable++;
		for (j = 0; j < FT9362_CHANNELS; j++) {
			if (i && abs(sample[j] - prev[j]) > 5)
				stable = 1;
			prev[j] = sample[j];
			if (!i || sample[j] < ref[j])
				ref[j] = sample[j];
		}
	}
	if (stable < 3)
		return -EAGAIN;

	/* Eight slots, only the first four are in use. */
	ret = ft9362_idle(fp);
	if (ret)
		return ret;
	for (j = 0; j < FT9362_CHANNELS; j++)
		if (ref[j] < 300 || ref[j] > 700)
			return -ERANGE;
	ret = ft9362_sfr_write(fp, FT9362_SFR_BANK, 0x5a);
	if (ret)
		return ret;
	put_unaligned_be16(bank, fp->tx + 2);
	put_unaligned_be16(7, fp->tx + 4);
	memset(fp->tx + FT9362_HEADER, 0, 16);
	for (j = 0; j < FT9362_CHANNELS; j++)
		put_unaligned_be16(ref[j] - 30, fp->tx + FT9362_HEADER + 2 * j);
	ret = ft9362_transfer(fp, 0x05, FT9362_HEADER + 16);
	err = ft9362_sfr_write(fp, FT9362_SFR_BANK, 0);
	return ret ?: err;
}

static int ft9362_arm(struct ft9362 *fp)
{
	u16 mask;
	int ret;

	/* One sample every 16 ms. Alternate down and up to avoid repeats. */
	ret = ft9362_write(fp, FT9362_REG_DETECT, fp->down ? 0x0f0c : 0x0f8d);
	if (ret)
		return ret;
	ret = ft9362_read_reg(fp, FT9362_REG_MASK, &mask);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_MASK, (mask & 0xff80) | 0x16);
	if (ret)
		return ret;
	ret = ft9362_write(fp, FT9362_REG_ACK, 0x2f);
	if (ret)
		return ret;
	WRITE_ONCE(fp->detecting, true);
	return ft9362_command(fp, 0xc2);
}

static int ft9362_detect(struct ft9362 *fp)
{
	u8 revision;
	int ret;

	if (fp->detecting)
		return 0;
	ret = ft9362_start(fp);
	if (ret)
		return ret;
	/* Drop the reset indication before enabling detector interrupts. */
	ret = ft9362_write(fp, FT9362_REG_ACK, 0xffff);
	if (!ret)
		ret = ft9362_sfr_read(fp, 0x9b, &revision);
	if (!ret)
		ret = ft9362_detector_setup(fp);
	if (!ret)
		ret = ft9362_detector_calibrate(fp, revision >> 2 == 0x13 ? 0x80e0 : 0x80b0);
	if (!ret)
		ret = ft9362_arm(fp);
	if (ret) {
		dev_warn_ratelimited(fp->misc.parent, "Cannot arm detector: %d\n", ret);
		ft9362_stop(fp);
	}
	return ret;
}

static void ft9362_event(struct ft9362 *fp)
{
	u16 status = 0;
	int ret;

	ret = ft9362_read_reg(fp, FT9362_REG_STATUS, &status);
	if (ret)
		goto fail;
	if (!status)
		return;
	ret = ft9362_write(fp, FT9362_REG_ACK, status);
	if (ret)
		goto fail;
	if (status & FT9362_FAULT) {
		ret = -EIO;
		goto fail;
	}
	if (!fp->down && (status & FT9362_DOWN)) {
		fp->down = true;
		pm_wakeup_event(fp->misc.parent, 2000);
		input_report_key(fp->input, KEY_WAKEUP, 1);
		input_sync(fp->input);
		input_report_key(fp->input, KEY_WAKEUP, 0);
		input_sync(fp->input);
	} else if (fp->down && (status & FT9362_UP)) {
		fp->down = false;
	}
	ret = ft9362_idle(fp);
	if (!ret)
		ret = ft9362_arm(fp);
	if (!ret)
		return;
fail:
	dev_warn_ratelimited(fp->misc.parent, "Detector fault (%#x): %d\n", status, ret);
	ft9362_stop(fp);
}

static void ft9362_work(struct work_struct *work)
{
	struct ft9362 *fp = container_of(work, struct ft9362, work);

	guard(mutex)(&fp->lock);
	if (fp->dead || !fp->detecting)
		return;

	/* The SPI controller may be asleep. Resume consumes the latched IRQ. */
	if (fp->suspended)
		pm_system_wakeup();
	else
		ft9362_event(fp);
}

static int ft9362_input_open(struct input_dev *input)
{
	struct ft9362 *fp = input_get_drvdata(input);
	int ret = 0;

	guard(mutex)(&fp->lock);
	if (fp->dead)
		return -ENODEV;
	if (!fp->powered && !fp->suspended)
		ret = ft9362_detect(fp);
	if (!ret)
		fp->listening = true;
	return ret;
}

static void ft9362_input_close(struct input_dev *input)
{
	struct ft9362 *fp = input_get_drvdata(input);

	guard(mutex)(&fp->lock);
	fp->listening = false;
	if (fp->detecting && !fp->suspended)
		ft9362_stop(fp);
}

static int ft9362_stop_capture(struct ft9362 *fp)
{
	int ret;

	if (fp->detecting)
		return 0;
	ret = ft9362_stop(fp);
	if (!ret && fp->listening && !fp->suspended)
		ft9362_detect(fp);
	return ret;
}

static int ft9362_open(struct inode *inode, struct file *file)
{
	struct ft9362 *fp = container_of(file->private_data, struct ft9362, misc);

	if (!uid_eq(current_euid(), GLOBAL_ROOT_UID))
		return -EPERM;

	guard(mutex)(&fp->lock);
	if (fp->dead)
		return -ENODEV;
	if (fp->opened)
		return -EBUSY;

	kref_get(&fp->ref);
	fp->opened = true;
	file->private_data = fp;
	return stream_open(inode, file);
}

static int ft9362_close(struct inode *inode, struct file *file)
{
	struct ft9362 *fp = file->private_data;

	scoped_guard(mutex, &fp->lock) {
		if (!fp->dead)
			ft9362_stop_capture(fp);
		fp->opened = false;
	}
	ft9362_put(fp);
	return 0;
}

static long ft9362_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ft9362 *fp = file->private_data;
	const struct ft9362_info info = {
		.chip_id = FT9362_ID,
		.width = FT9362_WIDTH,
		.height = FT9362_HEIGHT,
	};

	guard(mutex)(&fp->lock);
	if (fp->dead)
		return -ENODEV;
	switch (cmd) {
	case FT9362_IOC_START:
		if (fp->suspended)
			return -EBUSY;
		return ft9362_start(fp);
	case FT9362_IOC_STOP:
		return ft9362_stop_capture(fp);
	case FT9362_IOC_GET_INFO:
		if (!fp->powered || fp->detecting)
			return -EPIPE;
		return copy_to_user((void __user *)arg, &info, sizeof(info)) ? -EFAULT : 0;
	default:
		return -ENOTTY;
	}
}

static ssize_t ft9362_read(struct file *file, char __user *buf, size_t len, loff_t *pos)
{
	struct ft9362 *fp = file->private_data;
	int ret;

	if (!len)
		return 0;
	if (len < FT9362_FRAME_BYTES)
		return -EINVAL;
	if (file->f_flags & O_NONBLOCK)
		return -EAGAIN;
	if (mutex_lock_interruptible(&fp->lock))
		return -ERESTARTSYS;
	if (fp->dead) {
		ret = -ENODEV;
		goto out;
	}
	if (!fp->powered || fp->detecting) {
		ret = -EPIPE;
		goto out;
	}

	ret = fp->dac ? 0 : ft9362_calibrate(fp);
	if (!ret)
		ret = ft9362_scan(fp, fp->dac);
	if (!ret && copy_to_user(buf, fp->frame, FT9362_FRAME_BYTES))
		ret = -EFAULT;
	memzero_explicit(fp->rx, FT9362_XFER_SIZE);
	memzero_explicit(fp->frame, FT9362_FRAME_BYTES);
	if (ret)
		ft9362_stop(fp);
out:
	mutex_unlock(&fp->lock);
	return ret ?: FT9362_FRAME_BYTES;
}

static const struct file_operations ft9362_fops = {
	.owner = THIS_MODULE,
	.open = ft9362_open,
	.release = ft9362_close,
	.unlocked_ioctl = ft9362_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.read = ft9362_read,
};

static void ft9362_shutdown(struct spi_device *spi)
{
	struct ft9362 *fp = spi_get_drvdata(spi);

	scoped_guard(mutex, &fp->lock) {
		fp->dead = true;
		ft9362_stop(fp);
	}
	cancel_work_sync(&fp->work);
}

static int ft9362_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft9362 *fp;
	int ret;

	/* An open descriptor may outlive driver unbind and its devres. */
	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;
	kref_init(&fp->ref);
	ret = devm_add_action_or_reset(dev, ft9362_put, fp);
	if (ret)
		return ret;
	mutex_init(&fp->lock);
	INIT_WORK(&fp->work, ft9362_work);
	init_completion(&fp->ready);
	spi_set_drvdata(spi, fp);
	fp->misc.minor = MISC_DYNAMIC_MINOR;
	fp->misc.name = "focaltech_fp";
	fp->misc.parent = dev;
	fp->misc.fops = &ft9362_fops;
	fp->misc.mode = 0600;

	fp->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fp->pinctrl))
		return dev_err_probe(dev, PTR_ERR(fp->pinctrl), "Missing pin controller\n");
	fp->idle = pinctrl_lookup_state(fp->pinctrl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(fp->idle))
		return dev_err_probe(dev, PTR_ERR(fp->idle), "Missing idle pins\n");
	fp->active = pinctrl_lookup_state(fp->pinctrl, "active");
	if (IS_ERR(fp->active))
		return dev_err_probe(dev, PTR_ERR(fp->active), "Missing active pins\n");
	fp->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fp->reset))
		return dev_err_probe(dev, PTR_ERR(fp->reset), "Missing reset GPIO\n");
	fp->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(fp->enable))
		return dev_err_probe(dev, PTR_ERR(fp->enable), "Missing enable GPIO\n");
	fp->spi = spi;
	if ((spi->mode & (SPI_MODE_X_MASK | SPI_LSB_FIRST | SPI_3WIRE)) ||
	    spi_max_transfer_size(spi) < FT9362_XFER_SIZE)
		return -EINVAL;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	fp->tx = devm_kzalloc(dev, FT9362_XFER_SIZE, GFP_KERNEL);
	fp->rx = devm_kzalloc(dev, FT9362_XFER_SIZE, GFP_KERNEL);
	fp->frame = devm_kmalloc(dev, FT9362_FRAME_BYTES, GFP_KERNEL);
	if (!fp->tx || !fp->rx || !fp->frame)
		return -ENOMEM;
	if (spi->irq <= 0)
		return -EINVAL;
	ret = devm_request_irq(dev, spi->irq, ft9362_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), fp);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot request sensor IRQ\n");
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	fp->input = devm_input_allocate_device(dev);
	if (!fp->input)
		return -ENOMEM;
	fp->input->name = "FocalTech FT9362 Wakeup";
	fp->input->id.bustype = BUS_SPI;
	fp->input->open = ft9362_input_open;
	fp->input->close = ft9362_input_close;
	input_set_drvdata(fp->input, fp);
	input_set_capability(fp->input, EV_KEY, KEY_WAKEUP);
	ret = input_register_device(fp->input);
	if (ret)
		return ret;
	ret = misc_register(&fp->misc);
	if (ret)
		ft9362_shutdown(spi);
	return ret;
}

static void ft9362_remove(struct spi_device *spi)
{
	struct ft9362 *fp = spi_get_drvdata(spi);

	misc_deregister(&fp->misc);
	ft9362_shutdown(spi);
}

static int ft9362_suspend(struct device *dev)
{
	struct ft9362 *fp = dev_get_drvdata(dev);
	int ret = 0;

	guard(mutex)(&fp->lock);
	/* Image sessions never survive suspend. Do not wake on a release. */
	if (!device_may_wakeup(dev) || fp->down) {
		ret = ft9362_stop(fp);
	} else {
		if (!fp->detecting) {
			ret = ft9362_stop(fp);
			if (ret)
				return ret;
			ret = ft9362_detect(fp);
		}
		if (!ret)
			ret = enable_irq_wake(fp->spi->irq);
		if (ret) {
			dev_warn_ratelimited(dev, "Wake unavailable: %d\n", ret);
			ret = ft9362_stop(fp);
		} else {
			fp->irq_wake = true;
		}
	}
	fp->suspended = !ret;
	return ret;
}

static int ft9362_resume(struct device *dev)
{
	struct ft9362 *fp = dev_get_drvdata(dev);

	guard(mutex)(&fp->lock);
	fp->suspended = false;
	if (fp->irq_wake) {
		disable_irq_wake(fp->spi->irq);
		fp->irq_wake = false;
		ft9362_event(fp);
		if (!fp->listening)
			return ft9362_stop(fp);
	} else if (fp->listening) {
		ft9362_detect(fp);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft9362_pm, ft9362_suspend, ft9362_resume);

static const struct of_device_id ft9362_of_match[] = {
	{ .compatible = "focaltech,ft9362" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft9362_of_match);

static const struct spi_device_id ft9362_spi_ids[] = {
	{ "ft9362" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft9362_spi_ids);

static struct spi_driver ft9362_driver = {
	.probe = ft9362_probe,
	.remove = ft9362_remove,
	.shutdown = ft9362_shutdown,
	.id_table = ft9362_spi_ids,
	.driver = {
		.name = "focaltech-ft9362",
		.of_match_table = ft9362_of_match,
		.pm = pm_sleep_ptr(&ft9362_pm),
	},
};
module_spi_driver(ft9362_driver);

MODULE_DESCRIPTION("FocalTech FT9362 SPI fingerprint sensor");
MODULE_LICENSE("GPL");

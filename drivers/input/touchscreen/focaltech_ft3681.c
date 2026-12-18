// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT3681 SPI touchscreen
 *
 * Protocol and packet layout from Volla's Android FT3681 driver.
 * Copyright (C) 2026 Erik Inkinen
 */

#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define FT3681_REG_CHIP_ID_H	0xa3
#define FT3681_REG_CHIP_ID_L	0x9f
#define FT3681_CHIP_ID		0x5662
#define FT3681_MAX_POINTS	10
#define FT3681_REPORT_SIZE	(FT3681_MAX_POINTS * 8 + 4)
#define FT3681_SPI_SIZE		(7 + FT3681_REPORT_SIZE + 2)

struct ft3681 {
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset;
	struct touchscreen_properties prop;
	u8 tx[FT3681_SPI_SIZE] __aligned(ARCH_DMA_MINALIGN);
	u8 rx[FT3681_SPI_SIZE] __aligned(ARCH_DMA_MINALIGN);
};

static int ft3681_read(struct ft3681 *ts, u8 addr, u8 *data, size_t len)
{
	struct spi_transfer transfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = 7 + len + 2,
	};
	u16 crc;
	int i, ret;

	if (len > FT3681_REPORT_SIZE)
		return -EINVAL;
	memset(ts->tx, 0, transfer.len);
	ts->tx[0] = addr;
	ts->tx[1] = 0xa0;
	ts->tx[2] = len >> 8;
	ts->tx[3] = len;

	for (i = 0; i < 3; i++) {
		ret = spi_sync_transfer(ts->spi, &transfer, 1);
		/* Keep chip select deasserted between commands. */
		usleep_range(150, 200);
		if (ret)
			return ret;
		if (ts->rx[3] & 0xa0) {
			ret = -EIO;
			continue;
		}
		crc = crc_ccitt(0xffff, &ts->rx[7], len);
		if (crc != get_unaligned_le16(&ts->rx[7 + len])) {
			ret = -EBADMSG;
			continue;
		}
		memcpy(data, &ts->rx[7], len);
		return 0;
	}

	return ret;
}

static irqreturn_t ft3681_irq(int irq, void *data)
{
	struct ft3681 *ts = data;
	struct input_dev *input = ts->input;
	u8 report[FT3681_REPORT_SIZE];
	unsigned int count, base, id, flag, x, y;
	unsigned int type;
	int i, ret;

	ret = ft3681_read(ts, 0x01, report, sizeof(report));
	if (ret) {
		dev_err_ratelimited(&ts->spi->dev, "Failed to read touch report: %d\n", ret);
		return IRQ_HANDLED;
	}

	type = report[1] >> 4;
	count = report[1] & 0x0f;
	if ((type != 0 && type != 2) || count > FT3681_MAX_POINTS)
		return IRQ_HANDLED;

	/* Legacy reports count active fingers, but also include releases. */
	if (!type && count)
		count = FT3681_MAX_POINTS;

	for (i = 0; i < count; i++) {
		base = type == 2 ? 4 + 8 * i : 2 + 6 * i;
		id = report[base + 2] >> 4;
		if (id == 0xf)
			break;
		flag = report[base] >> 6;
		if (id >= FT3681_MAX_POINTS || (flag != 0 && flag != 2))
			continue;

		/* Both formats store the integer part in the first four bytes. */
		x = get_unaligned_be16(&report[base]) & 0xfff;
		y = get_unaligned_be16(&report[base + 2]) & 0xfff;
		input_mt_slot(input, id);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(input, &ts->prop, x, y, true);
	}
	input_mt_sync_frame(input);
	input_sync(input);

	return IRQ_HANDLED;
}

static void ft3681_assert_reset(void *data)
{
	gpiod_set_value_cansleep(data, 1);
}

static int ft3681_suspend(struct device *dev)
{
	struct ft3681 *ts = dev_get_drvdata(dev);

	/* Drain the report thread before the SPI controller suspends. */
	disable_irq(ts->spi->irq);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return 0;
}

static int ft3681_resume(struct device *dev)
{
	struct ft3681 *ts = dev_get_drvdata(dev);

	enable_irq(ts->spi->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft3681_pm_ops, ft3681_suspend, ft3681_resume);

static int ft3681_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft3681 *ts;
	u8 id[2];
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset GPIO\n");
	usleep_range(2000, 3000);
	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "enable VDD\n");
	ret = devm_add_action_or_reset(dev, ft3681_assert_reset, ts->reset);
	if (ret)
		return ret;
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(200);

	ret = ft3681_read(ts, FT3681_REG_CHIP_ID_H, &id[0], 1);
	if (ret)
		return dev_err_probe(dev, ret, "read chip ID high byte\n");
	ret = ft3681_read(ts, FT3681_REG_CHIP_ID_L, &id[1], 1);
	if (ret)
		return dev_err_probe(dev, ret, "read chip ID low byte\n");
	if (get_unaligned_be16(id) != FT3681_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected chip ID %02x%02x\n",
				     id[0], id[1]);

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "FocalTech FT3681 Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 2399, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ret = input_mt_init_slots(ts->input, FT3681_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft3681_irq,
					IRQF_ONESHOT, dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "request IRQ\n");

	dev_info(dev, "FT3681 chip ID %02x%02x\n", id[0], id[1]);
	return 0;
}

static const struct of_device_id ft3681_of_match[] = {
	{ .compatible = "focaltech,ft3681" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft3681_of_match);

static const struct spi_device_id ft3681_ids[] = {
	{ "ft3681" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft3681_ids);

static struct spi_driver ft3681_driver = {
	.probe = ft3681_probe,
	.id_table = ft3681_ids,
	.driver = {
		.name = "focaltech-ft3681",
		.of_match_table = ft3681_of_match,
		.pm = pm_sleep_ptr(&ft3681_pm_ops),
	},
};
module_spi_driver(ft3681_driver);

MODULE_DESCRIPTION("FocalTech FT3681 SPI touchscreen");
MODULE_LICENSE("GPL");

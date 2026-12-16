// SPDX-License-Identifier: GPL-2.0
/*
 * Himax HX83122A SPI touchscreen controller
 *
 * Protocol and report layout derived from the GPL-2.0 Himax Android driver.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <drm/drm_panel.h>

#define HX83122A_MAX_POINTS	10
#define HX83122A_REPORT_SIZE	128
#define HX83122A_COORD_SIZE	56
#define HX83122A_ID_REG		0x900000d0

struct hx83122a {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct drm_panel_follower follower;
	struct gpio_desc *reset;
	bool irq_enabled;
	u8 tx[HX83122A_REPORT_SIZE + 3];
	u8 rx[HX83122A_REPORT_SIZE + 3];
};

static int hx83122a_read(struct hx83122a *ts, u8 command, void *data,
			 size_t size)
{
	struct spi_transfer transfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = size + 3,
	};
	int ret;

	ts->tx[0] = 0xf3;
	ts->tx[1] = command;
	ts->tx[2] = 0;
	memset(ts->tx + 3, 0, size);
	ret = spi_sync_transfer(ts->spi, &transfer, 1);
	if (!ret)
		memcpy(data, ts->rx + 3, size);

	return ret;
}

static int hx83122a_write(struct hx83122a *ts, u8 command,
			  const void *data, size_t size)
{
	ts->tx[0] = 0xf2;
	ts->tx[1] = command;
	memcpy(ts->tx + 2, data, size);

	return spi_write(ts->spi, ts->tx, size + 2);
}

static int hx83122a_read_reg(struct hx83122a *ts, u32 address, u8 *value)
{
	u8 addr[] = { address, address >> 8, address >> 16, address >> 24 };
	u8 continuous = 0x31;
	u8 increment = 0x10;
	u8 read_direction = 0;
	int ret;

	ret = hx83122a_write(ts, 0x13, &continuous, 1);
	if (ret)
		return ret;
	ret = hx83122a_write(ts, 0x0d, &increment, 1);
	if (ret)
		return ret;
	ret = hx83122a_write(ts, 0x00, addr, sizeof(addr));
	if (ret)
		return ret;
	ret = hx83122a_write(ts, 0x0c, &read_direction, 1);
	if (ret)
		return ret;

	return hx83122a_read(ts, 0x08, value, 4);
}

static irqreturn_t hx83122a_irq(int irq, void *data)
{
	struct hx83122a *ts = data;
	u8 report[HX83122A_REPORT_SIZE];
	u8 checksum = 0;
	u8 point_count;
	bool all_zero = true;
	bool active;
	u16 x, y;
	int i, ret, seen = 0;

	ret = hx83122a_read(ts, 0x30, report, sizeof(report));
	if (ret)
		return IRQ_HANDLED;
	for (i = 0; i < HX83122A_COORD_SIZE; i++) {
		checksum += report[i];
		if (report[i])
			all_zero = false;
	}
	if (checksum || all_zero)
		return IRQ_HANDLED;
	point_count = report[52] == 0xff ? 0 : report[52] & 0x0f;
	if (point_count > HX83122A_MAX_POINTS)
		return IRQ_HANDLED;

	for (i = 0; i < HX83122A_MAX_POINTS; i++) {
		x = (report[i * 4] << 8) | report[i * 4 + 1];
		y = (report[i * 4 + 2] << 8) | report[i * 4 + 3];
		active = seen < point_count && x <= ts->prop.max_x &&
			 y <= ts->prop.max_y && (x || y || report[40 + i]);

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, active);
		if (active) {
			seen++;
			touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
			input_report_abs(ts->input, ABS_MT_PRESSURE, report[40 + i]);
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static int hx83122a_panel_prepared(struct drm_panel_follower *follower)
{
	struct hx83122a *ts = container_of(follower, struct hx83122a, follower);
	u8 id[4] = { 0 };
	int attempt, ret;

	for (attempt = 0; attempt < 3; attempt++) {
		gpiod_set_value_cansleep(ts->reset, 1);
		msleep(20);
		gpiod_set_value_cansleep(ts->reset, 0);
		msleep(50);
		ret = spi_setup(ts->spi);
		if (ret)
			continue;
		ret = hx83122a_read_reg(ts, HX83122A_ID_REG, id);
		if (!ret && id[3] == 0x83 && id[2] == 0x12 &&
		    id[1] == 0x2a)
			break;
	}
	if (attempt == 3) {
		dev_warn(&ts->spi->dev, "unrecognized chip ID %*ph\n", 4, id);
		return 0;
	}
	dev_info(&ts->spi->dev, "detected HX83122A\n");
	enable_irq(ts->spi->irq);
	ts->irq_enabled = true;

	return 0;
}

static int hx83122a_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct hx83122a *ts = container_of(follower, struct hx83122a, follower);

	if (ts->irq_enabled) {
		disable_irq(ts->spi->irq);
		ts->irq_enabled = false;
	}
	gpiod_set_value_cansleep(ts->reset, 1);

	return 0;
}

static const struct drm_panel_follower_funcs hx83122a_follower_funcs = {
	.panel_prepared = hx83122a_panel_prepared,
	.panel_unpreparing = hx83122a_panel_unpreparing,
};

static int hx83122a_probe(struct spi_device *spi)
{
	struct hx83122a *ts;
	int ret;

	ts = devm_kzalloc(&spi->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	ret = spi_setup(spi);
	if (ret)
		return ret;
	ts->reset = devm_gpiod_get(&spi->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(&spi->dev, PTR_ERR(ts->reset),
				     "failed to get reset GPIO\n");

	ts->input = devm_input_allocate_device(&spi->dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "Himax HX83122A Touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 1599, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 2559, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ret = input_mt_init_slots(ts->input, HX83122A_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(&spi->dev, spi->irq, NULL, hx83122a_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(&spi->dev), ts);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "failed to request IRQ\n");

	ts->follower.funcs = &hx83122a_follower_funcs;
	return devm_drm_panel_add_follower(&spi->dev, &ts->follower);
}

static const struct of_device_id hx83122a_of_match[] = {
	{ .compatible = "himax,hx83122a" },
	{ }
};
MODULE_DEVICE_TABLE(of, hx83122a_of_match);

static const struct spi_device_id hx83122a_spi_ids[] = {
	{ "hx83122a" },
	{ }
};
MODULE_DEVICE_TABLE(spi, hx83122a_spi_ids);

static struct spi_driver hx83122a_driver = {
	.driver = {
		.name = "himax-hx83122a",
		.of_match_table = hx83122a_of_match,
	},
	.probe = hx83122a_probe,
	.id_table = hx83122a_spi_ids,
};
module_spi_driver(hx83122a_driver);

MODULE_DESCRIPTION("Himax HX83122A SPI touchscreen driver");
MODULE_LICENSE("GPL");

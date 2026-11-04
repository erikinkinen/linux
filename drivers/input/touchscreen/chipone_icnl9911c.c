// SPDX-License-Identifier: GPL-2.0-only
/* Chipone ICNL9911C normal-firmware SPI protocol. */

#include <linux/bitmap.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include <drm/drm_panel.h>

#define ICNL9911C_CONTACTS	10
#define ICNL9911C_REPORT_SIZE	(2 + ICNL9911C_CONTACTS * 7)
#define ICNL9911C_REG_ID		0x000a
#define ICNL9911C_REG_REPORT	0x1000
#define ICNL9911C_REG_SIZE	0x8090
#define ICNL9911C_FW_ID		0x9954
#define ICNL9911C_HW_ID		0x991110
#define ICNL9911C_SRAM_SIZE	0x10000
#define ICNL9911C_FW_CONTAINER	0x20000

struct icnl9911c {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset;
	struct drm_panel_follower follower;
	bool follows_panel;
	bool active;
	u16 size_x;
	u16 size_y;
	/* SPI controllers may DMA these buffers. */
	u8 tx[ICNL9911C_REPORT_SIZE + 2] ____cacheline_aligned;
	u8 rx[ICNL9911C_REPORT_SIZE + 2] ____cacheline_aligned;
};

static void icnl9911c_read_header(u8 *header, u16 reg, u16 size)
{
	header[0] = 0xf1;
	put_unaligned_le16(reg, header + 1);
	put_unaligned_le16(size, header + 3);
	put_unaligned_le16(crc32_be(0, header, 5), header + 5);
}

/* The response is a separate CS transaction, at least 100 us after request. */
static int icnl9911c_read(struct icnl9911c *ts, u16 reg, void *data, size_t size)
{
	struct spi_transfer xfer;
	int ret = -EBADMSG;
	int attempt;

	if (!size || size > ICNL9911C_REPORT_SIZE)
		return -EINVAL;

	for (attempt = 0; attempt < 3; attempt++) {
		icnl9911c_read_header(ts->tx, reg, size);
		xfer = (struct spi_transfer) {
			.tx_buf = ts->tx,
			.len = 7,
		};
		ret = spi_sync_transfer(ts->spi, &xfer, 1);
		if (ret)
			continue;

		usleep_range(100, 150);
		memset(ts->tx, 0, size + 2);
		ts->tx[0] = 0xf1;
		xfer = (struct spi_transfer) {
			.tx_buf = ts->tx,
			.rx_buf = ts->rx,
			.len = size + 2,
		};
		ret = spi_sync_transfer(ts->spi, &xfer, 1);
		if (ret)
			continue;
		if (get_unaligned_le16(ts->rx + size) !=
		    (u16)crc32_be(0, ts->rx, size)) {
			ret = -EBADMSG;
			continue;
		}

		memcpy(data, ts->rx, size);
		return 0;
	}

	return ret;
}

static int icnl9911c_program_read(struct icnl9911c *ts, u32 reg,
				  void *data, size_t size)
{
	int attempt, ret;

	if (!size || size > sizeof(ts->rx) - 5 || reg > 0xffffff ||
	    size - 1 > 0xffffff - reg)
		return -EINVAL;

	for (attempt = 0; attempt < 3; attempt++) {
		memset(ts->tx, 0, size + 5);
		ts->tx[0] = 0x61;
		put_unaligned_be24(reg, ts->tx + 1);
		ret = spi_sync_transfer(ts->spi, &(struct spi_transfer) {
			.tx_buf = ts->tx,
			.rx_buf = ts->rx,
			.len = size + 5,
		}, 1);
		if (!ret) {
			memcpy(data, ts->rx + 5, size);
			return 0;
		}
	}

	return ret;
}

/* Program mode has neither normal-mode headers nor normal-mode CRCs. */
static int icnl9911c_identify_rom(struct icnl9911c *ts)
{
	static const u8 entry[] = { 0xcc, 0x33, 0x55, 0x5a };
	u8 value[4];
	int attempt, ret;

	gpiod_set_value_cansleep(ts->reset, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(50);
	for (attempt = 0; attempt < 3; attempt++) {
		memcpy(ts->tx, entry, sizeof(entry));
		ret = spi_write(ts->spi, ts->tx, sizeof(entry));
		if (!ret)
			break;
		usleep_range(10000, 11000);
	}
	if (ret)
		return ret;

	ret = icnl9911c_program_read(ts, 0x30011, value, 1);
	if (ret)
		return ret;
	if ((value[0] & 7) != 5) {
		dev_err(&ts->spi->dev, "Unexpected ROM mode: %#02x\n", value[0]);
		return -ENODEV;
	}
	ret = icnl9911c_program_read(ts, 0x30000, value, sizeof(value));
	if (ret)
		return ret;
	if ((get_unaligned_le32(value) & 0xfffffff0) != ICNL9911C_HW_ID) {
		dev_err(&ts->spi->dev, "Unsupported hardware ID: %#08x\n",
			get_unaligned_le32(value));
		return -ENODEV;
	}

	return 0;
}

static int icnl9911c_program_write(struct icnl9911c *ts, u32 reg,
				   const void *data, size_t size)
{
	int attempt, ret;

	if (!size || size > sizeof(ts->tx) - 4 || reg > 0xffffff ||
	    size - 1 > 0xffffff - reg)
		return -EINVAL;

	for (attempt = 0; attempt < 3; attempt++) {
		ts->tx[0] = 0x60;
		put_unaligned_be24(reg, ts->tx + 1);
		memcpy(ts->tx + 4, data, size);
		ret = spi_write(ts->spi, ts->tx, size + 4);
		if (!ret)
			return 0;
		usleep_range(1000, 1500);
	}

	return ret;
}

static int icnl9911c_write_word(struct icnl9911c *ts, u32 reg, u32 value)
{
	u8 data[4];

	put_unaligned_le32(value, data);
	return icnl9911c_program_write(ts, reg, data, sizeof(data));
}

static int icnl9911c_firmware_info(const u8 *data, size_t size,
				   size_t *length, u32 *crc)
{
	size_t payload;
	u32 checksum;

	if (size == ICNL9911C_FW_CONTAINER)
		payload = get_unaligned_le32(data + 0x17004);
	else
		payload = size;
	if (payload <= 0x102 || payload > ICNL9911C_SRAM_SIZE || payload > size)
		return -EINVAL;
	checksum = crc32_be(0, data, payload);
	if (size == ICNL9911C_FW_CONTAINER &&
	    checksum != get_unaligned_le32(data + 0x17000))
		return -EBADMSG;
	*length = payload;
	*crc = checksum;

	return 0;
}

/* Only SRAM and boot metadata are written; no flash-controller operations. */
static int icnl9911c_upload(struct icnl9911c *ts, const u8 *data,
			    size_t length, u32 crc)
{
	u8 verify[64];
	u32 read_crc = 0;
	size_t offset, count;
	int ret;

	if (length <= 0x102 || length > ICNL9911C_SRAM_SIZE)
		return -EINVAL;

	ret = icnl9911c_write_word(ts, 0x15ff0, 0);
	if (ret)
		return ret;
	ret = icnl9911c_write_word(ts, 0xfffc, crc);
	if (ret)
		return ret;
	ret = icnl9911c_write_word(ts, 0xfff8, length);
	if (ret)
		return ret;
	for (offset = 0; offset < length; offset += count) {
		count = min_t(size_t, sizeof(verify), length - offset);
		ret = icnl9911c_program_write(ts, offset, data + offset, count);
		if (ret)
			return ret;
		ret = icnl9911c_program_read(ts, offset, verify, count);
		if (ret)
			return ret;
		read_crc = crc32_be(read_crc, verify, count);
	}
	if (read_crc != crc)
		return -EBADMSG;
	ret = icnl9911c_write_word(ts, 0x15ff8, crc);
	if (ret)
		return ret;
	ret = icnl9911c_write_word(ts, 0x15ffc, length);
	if (ret)
		return ret;
	ret = icnl9911c_write_word(ts, 0x15ff0, 0xcc33555a);
	if (ret)
		return ret;
	verify[0] = 3;
	ret = icnl9911c_program_write(ts, 0x30010, verify, 1);
	if (ret)
		return ret;
	msleep(30);

	return 0;
}

static int icnl9911c_load_firmware(struct icnl9911c *ts)
{
	const struct firmware *fw;
	const char *name;
	size_t length;
	u32 crc;
	u8 id[2];
	int attempt, ret;

	ret = device_property_read_string(&ts->spi->dev, "firmware-name", &name);
	if (ret)
		return ret;
	ret = request_firmware(&fw, name, &ts->spi->dev);
	if (ret) {
		dev_err(&ts->spi->dev, "Failed to request firmware %s: %d\n", name, ret);
		return ret;
	}
	ret = icnl9911c_firmware_info(fw->data, fw->size, &length, &crc);
	if (ret) {
		dev_err(&ts->spi->dev, "Invalid firmware image (%zu bytes): %d\n",
			fw->size, ret);
	} else {
		ret = icnl9911c_upload(ts, fw->data, length, crc);
		if (ret)
			dev_err(&ts->spi->dev, "Firmware SRAM upload failed: %d\n", ret);
	}
	release_firmware(fw);
	if (ret)
		return ret;

	for (attempt = 0; attempt < 3; attempt++) {
		ret = icnl9911c_read(ts, ICNL9911C_REG_ID, id, sizeof(id));
		if (!ret && get_unaligned_be16(id) == ICNL9911C_FW_ID)
			return 0;
		usleep_range(10000, 11000);
	}

	if (!ret)
		dev_err(&ts->spi->dev, "Unexpected firmware ID after upload: %#04x\n",
			get_unaligned_be16(id));

	return ret ?: -ENODEV;
}

/* Validate the entire frame before changing any input slots. */
static int icnl9911c_validate_report(const u8 *report, u16 size_x, u16 size_y)
{
	unsigned long seen = 0;
	unsigned int i;

	if (report[1] > ICNL9911C_CONTACTS)
		return -EPROTO;

	for (i = 0; i < report[1]; i++) {
		const u8 *contact = report + 2 + i * 7;

		if (contact[0] >= ICNL9911C_CONTACTS ||
		    test_and_set_bit(contact[0], &seen) ||
		    contact[6] < 1 || contact[6] > 4)
			return -EPROTO;
		if (contact[6] != 4 &&
		    (get_unaligned_le16(contact + 1) >= size_x ||
		     get_unaligned_le16(contact + 3) >= size_y))
			return -EPROTO;
	}

	return 0;
}

static void icnl9911c_release_contacts(struct icnl9911c *ts)
{
	unsigned int i;

	for (i = 0; i < ICNL9911C_CONTACTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static irqreturn_t icnl9911c_irq(int irq, void *data)
{
	struct icnl9911c *ts = data;
	u8 report[ICNL9911C_REPORT_SIZE];
	unsigned int i;
	int ret;

	ret = icnl9911c_read(ts, ICNL9911C_REG_REPORT, report, sizeof(report));
	if (!ret)
		ret = icnl9911c_validate_report(report, ts->size_x, ts->size_y);
	if (ret) {
		dev_err_ratelimited(&ts->spi->dev, "Invalid touch report: %d\n", ret);
		icnl9911c_release_contacts(ts);
		return IRQ_HANDLED;
	}

	for (i = 0; i < report[1]; i++) {
		const u8 *contact = report + 2 + i * 7;

		input_mt_slot(ts->input, contact[0]);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, contact[6] != 4);
		if (contact[6] == 4)
			continue;
		touchscreen_report_pos(ts->input, &ts->prop,
				       get_unaligned_le16(contact + 1),
				       get_unaligned_le16(contact + 3), true);
		input_report_abs(ts->input, ABS_MT_PRESSURE, contact[5]);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static int icnl9911c_initialize(struct icnl9911c *ts)
{
	u8 value[2];
	u16 max_x, max_y;
	int ret;

	ret = gpiod_direction_output(ts->reset, 1);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ts->reset, 0);
	msleep(50);

	ret = icnl9911c_read(ts, ICNL9911C_REG_ID, value, 2);
	if (ret || get_unaligned_be16(value) != ICNL9911C_FW_ID) {
		ret = icnl9911c_identify_rom(ts);
		if (ret)
			return ret;
		ret = icnl9911c_load_firmware(ts);
		if (ret)
			return ret;
	}
	ret = icnl9911c_read(ts, ICNL9911C_REG_SIZE, value, sizeof(value));
	if (ret)
		return ret;
	max_x = get_unaligned_le16(value);
	ret = icnl9911c_read(ts, ICNL9911C_REG_SIZE + 2, value, sizeof(value));
	if (ret)
		return ret;
	max_y = get_unaligned_le16(value);
	/* Firmware returns inclusive maxima; DT sizes count coordinates. */
	if (max_x + 1 != ts->size_x || max_y + 1 != ts->size_y) {
		dev_err(&ts->spi->dev, "Unexpected sensor maxima: %u x %u (expected %u x %u)\n",
			max_x, max_y, ts->size_x - 1, ts->size_y - 1);
		return -EINVAL;
	}

	return 0;
}

static int icnl9911c_start(struct icnl9911c *ts)
{
	int ret;

	if (ts->active)
		return 0;
	ret = icnl9911c_initialize(ts);
	if (ret) {
		dev_err(&ts->spi->dev, "Touch initialization failed: %d\n", ret);
		return ret;
	}
	enable_irq(ts->spi->irq);
	ts->active = true;

	return 0;
}

static int icnl9911c_sleep(struct icnl9911c *ts)
{
	/* Normal-mode command register 0x0004, one-byte suspend command 2. */
	ts->tx[0] = 0xf0;
	put_unaligned_le16(4, ts->tx + 1);
	put_unaligned_le16(1, ts->tx + 3);
	put_unaligned_le16(crc32_be(0, ts->tx, 5), ts->tx + 5);
	ts->tx[7] = 2;
	put_unaligned_le16(crc32_be(0, ts->tx + 7, 1), ts->tx + 8);

	return spi_write(ts->spi, ts->tx, 10);
}

static int icnl9911c_stop(struct icnl9911c *ts)
{
	int ret;

	if (!ts->active)
		return 0;
	disable_irq(ts->spi->irq);
	ts->active = false;
	icnl9911c_release_contacts(ts);
	ret = icnl9911c_sleep(ts);
	msleep(20);

	return ret;
}

static int icnl9911c_panel_enabled(struct drm_panel_follower *follower)
{
	struct icnl9911c *ts = container_of(follower, struct icnl9911c, follower);

	return icnl9911c_start(ts);
}

static int icnl9911c_panel_disabling(struct drm_panel_follower *follower)
{
	struct icnl9911c *ts = container_of(follower, struct icnl9911c, follower);

	return icnl9911c_stop(ts);
}

static const struct drm_panel_follower_funcs icnl9911c_panel_funcs = {
	.panel_enabled = icnl9911c_panel_enabled,
	.panel_disabling = icnl9911c_panel_disabling,
};

static void icnl9911c_cleanup(void *data)
{
	struct icnl9911c *ts = data;

	icnl9911c_stop(ts);
}

static int icnl9911c_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct icnl9911c *ts;
	u32 size_x, size_y;
	int ret;

	if (spi->mode & (SPI_CPOL | SPI_CPHA) || !spi->irq)
		return dev_err_probe(dev, -EINVAL, "Mode 0 and an IRQ are required\n");
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;
	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	ts->follows_panel = drm_is_panel_follower(dev);
	if (device_property_present(dev, "panel") && !ts->follows_panel)
		return dev_err_probe(dev, -ENODEV, "Panel support is required\n");
	/* A panel follower must not toggle reset until the panel is enabled. */
	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "Failed to get reset\n");
	ret = device_property_read_u32(dev, "touchscreen-size-x", &size_x);
	if (ret)
		return ret;
	ret = device_property_read_u32(dev, "touchscreen-size-y", &size_y);
	if (ret)
		return ret;
	if (!size_x || !size_y || size_x > 0xffff || size_y > 0xffff)
		return -EINVAL;
	ts->size_x = size_x;
	ts->size_y = size_y;
	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "Chipone ICNL9911C";
	ts->input->id.bustype = BUS_SPI;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, ts->size_x - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, ts->size_y - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ret = input_mt_init_slots(ts->input, ICNL9911C_CONTACTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, icnl9911c_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, icnl9911c_cleanup, ts);
	if (ret)
		return ret;
	if (ts->follows_panel) {
		ts->follower.funcs = &icnl9911c_panel_funcs;
		return devm_drm_panel_add_follower(dev, &ts->follower);
	}

	return icnl9911c_start(ts);
}

static int icnl9911c_suspend(struct device *dev)
{
	struct icnl9911c *ts = dev_get_drvdata(dev);
	int ret;

	if (ts->follows_panel)
		return 0;
	ret = icnl9911c_stop(ts);
	if (ret)
		icnl9911c_start(ts);

	return ret;
}

static int icnl9911c_resume(struct device *dev)
{
	struct icnl9911c *ts = dev_get_drvdata(dev);

	return ts->follows_panel ? 0 : icnl9911c_start(ts);
}

static DEFINE_SIMPLE_DEV_PM_OPS(icnl9911c_pm_ops, icnl9911c_suspend,
			      icnl9911c_resume);

static const struct of_device_id icnl9911c_of_match[] = {
	{ .compatible = "chipone,icnl9911c" },
	{ }
};
MODULE_DEVICE_TABLE(of, icnl9911c_of_match);

static const struct spi_device_id icnl9911c_spi_ids[] = {
	{ "icnl9911c" },
	{ }
};
MODULE_DEVICE_TABLE(spi, icnl9911c_spi_ids);

static struct spi_driver icnl9911c_driver = {
	.driver = {
		.name = "chipone-icnl9911c",
		.of_match_table = icnl9911c_of_match,
		.pm = pm_sleep_ptr(&icnl9911c_pm_ops),
	},
	.probe = icnl9911c_probe,
	.id_table = icnl9911c_spi_ids,
};
module_spi_driver(icnl9911c_driver);

MODULE_DESCRIPTION("Chipone ICNL9911C SPI touchscreen driver");
MODULE_LICENSE("GPL");

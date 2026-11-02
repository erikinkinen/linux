// SPDX-License-Identifier: GPL-2.0-only
/* OmniVision TCM application-firmware protocol over I2C. */
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <drm/drm_panel.h>

#define OVT_MARKER		0xa5
#define OVT_PADDING		0x5a
#define OVT_OK			0x01
#define OVT_CONTINUED		0x03
#define OVT_IDENTIFY		0x10
#define OVT_TOUCH		0x11
#define OVT_MAX_PAYLOAD		4096
#define OVT_MAX_CONTACTS		10
#define OVT_CHUNK		256
#define OVT_APP_INFO		0x20
#define OVT_GET_REPORT_CONFIG	0x25
#define OVT_REPORT_CONFIG	0x26
#define OVT_REZERO		0x27
#define OVT_SLEEP		0x2c
#define OVT_WAKE			0x2d

struct ovt_tcm {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset;
	struct regulator *vdd;
	/* Serializes protocol transfers and input reporting with power changes. */
	struct mutex lock;
	u8 *payload;
	u8 chunk[OVT_CHUNK];
	u16 length;
	u16 max_x;
	u16 max_y;
	u16 write_size;
	u8 code;
	u8 contacts;
	bool input_configured;
	bool irq_disabled;
	bool follows_panel;
	struct drm_panel_follower follower;
};

static int ovt_recv(struct ovt_tcm *tcm, void *buffer, unsigned int length)
{
	int ret = i2c_master_recv(tcm->client, buffer, length);

	return ret < 0 ? ret : ret == length ? 0 : -EIO;
}

/* A continued transaction has its own marker/status, not a second length. */
static int ovt_read(struct ovt_tcm *tcm)
{
	/* Include short replies and their padding in the initial transaction. */
	u8 header[9];
	unsigned int offset = 0, remaining, count;
	int ret;

	ret = ovt_recv(tcm, header, sizeof(header));
	if (ret)
		return ret;
	if (header[0] != OVT_MARKER)
		return -EPROTO;
	tcm->code = header[1];
	/* Idle/busy responses do not carry a meaningful length field. */
	if (tcm->code == 0 || tcm->code == 2 || tcm->code == OVT_CONTINUED) {
		tcm->length = 0;
		return 0;
	}
	tcm->length = get_unaligned_le16(header + 2);
	if (tcm->length > OVT_MAX_PAYLOAD)
		return -EMSGSIZE;
	count = min_t(unsigned int, tcm->length + 1, sizeof(header) - 4);
	memcpy(tcm->payload, header + 4, count);
	offset = count;
	remaining = tcm->length + 1 - count;
	while (remaining) {
		/* Firmware omits a transaction containing only terminal padding. */
		if (remaining == 1) {
			tcm->payload[offset] = OVT_PADDING;
			break;
		}
		count = min_t(unsigned int, remaining, OVT_CHUNK - 2);
		ret = ovt_recv(tcm, tcm->chunk, count + 2);
		if (ret)
			return ret;
		if (tcm->chunk[0] != OVT_MARKER || tcm->chunk[1] != OVT_CONTINUED)
			return -EPROTO;
		memcpy(tcm->payload + offset, tcm->chunk + 2, count);
		offset += count;
		remaining -= count;
	}
	return tcm->payload[tcm->length] == OVT_PADDING ? 0 : -EPROTO;
}

/* Commands run with IRQ disabled, or before it is requested. */
static int ovt_command(struct ovt_tcm *tcm, u8 command, const u8 *data, u16 length)
{
	u8 frame[OVT_CHUNK];
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	unsigned int offset, count, limit = tcm->write_size ?: OVT_CHUNK;
	int ret;

	if (length > sizeof(frame) - 3)
		return -EMSGSIZE;
	frame[0] = command;
	put_unaligned_le16(length, frame + 1);
	if (length)
		memcpy(frame + 3, data, length);
	count = min_t(unsigned int, length + 3, limit);
	ret = i2c_master_send(tcm->client, frame, count);
	if (ret != count)
		return ret < 0 ? ret : -EIO;
	for (offset = count; offset < length + 3; offset += count) {
		usleep_range(500, 1000);
		count = min_t(unsigned int, length + 3 - offset, limit - 1);
		tcm->chunk[0] = 0x01; /* CONTINUE_WRITE */
		memcpy(tcm->chunk + 1, frame + offset, count);
		ret = i2c_master_send(tcm->client, tcm->chunk, count + 1);
		if (ret != count + 1)
			return ret < 0 ? ret : -EIO;
	}
	do {
		usleep_range(5000, 7000);
		ret = ovt_read(tcm);
		if (ret)
			return ret;
		if (tcm->code == OVT_OK)
			return 0;
		if (tcm->code == OVT_IDENTIFY)
			return -ECONNRESET;
		if (tcm->code > OVT_CONTINUED && tcm->code < OVT_IDENTIFY)
			return -EIO;
	} while (time_before(jiffies, deadline));
	dev_err(&tcm->client->dev,
		"command %#02x timed out (last status %#02x, length %u)\n",
		command, tcm->code, tcm->length);
	return -ETIMEDOUT;
}

static int ovt_configure(struct ovt_tcm *tcm)
{
	/* Active objects: index/classification followed by packed 12-bit X/Y. */
	u8 config[OVT_CHUNK - 3] = { 1, 6, 4, 7, 4, 8, 12, 9, 12, 3, 0 };
	u16 max_x, max_y, contacts, config_size;
	int ret;

	ret = ovt_command(tcm, OVT_APP_INFO, NULL, 0);
	if (ret)
		return ret;
	if (tcm->length < 38 || get_unaligned_le16(tcm->payload + 2))
		return -ENODEV;
	max_x = get_unaligned_le16(tcm->payload + 32);
	max_y = get_unaligned_le16(tcm->payload + 34);
	contacts = get_unaligned_le16(tcm->payload + 36);
	config_size = get_unaligned_le16(tcm->payload + 12);
	if (!max_x || !max_y || !contacts || contacts > OVT_MAX_CONTACTS ||
	    max_x > 0xfff || max_y > 0xfff ||
	    config_size < 11 || config_size > sizeof(config))
		return -EINVAL;
	if (tcm->contacts && tcm->contacts != contacts)
		return -EPROTO;
	if (tcm->input_configured &&
	    (tcm->max_x != max_x || tcm->max_y != max_y))
		return -EPROTO;
	tcm->contacts = contacts;
	tcm->max_x = max_x;
	tcm->max_y = max_y;
	if (!tcm->input_configured) {
		input_set_abs_params(tcm->input, ABS_MT_POSITION_X, 0, max_x, 0, 0);
		input_set_abs_params(tcm->input, ABS_MT_POSITION_Y, 0, max_y, 0, 0);
		touchscreen_parse_properties(tcm->input, true, &tcm->prop);
		tcm->input_configured = true;
	}
	/* The firmware ABI expects its entire configuration buffer, zero padded. */
	ret = ovt_command(tcm, OVT_REPORT_CONFIG, config, config_size);
	if (ret)
		return ret;
	ret = ovt_command(tcm, OVT_GET_REPORT_CONFIG, NULL, 0);
	if (ret)
		return ret;
	if (tcm->length < 11 || memcmp(tcm->payload, config, 11))
		return -EPROTO;
	return ovt_command(tcm, 0x05, (const u8[]){ OVT_TOUCH }, 1);
}

static void ovt_report(struct ovt_tcm *tcm)
{
	DECLARE_BITMAP(seen, OVT_MAX_CONTACTS) = { 0 };
	unsigned int i, slot, type, x, y, objects;
	const u8 *object;
	bool active;

	if (tcm->length % 4 || tcm->length / 4 > tcm->contacts)
		return;
	objects = tcm->length / 4;
	/* Validate the complete frame before changing any input slot. */
	for (i = 0; i < objects; i++) {
		object = tcm->payload + i * 4;
		slot = object[0] & 0xf;
		if (slot >= tcm->contacts || test_and_set_bit(slot, seen))
			return;
		type = object[0] >> 4;
		if ((type == 1 || type == 2) &&
		    ((get_unaligned_le16(object + 1) & 0xfff) > tcm->max_x ||
		     (get_unaligned_le16(object + 2) >> 4) > tcm->max_y))
			return;
	}
	for (i = 0; i < objects; i++) {
		object = tcm->payload + i * 4;
		slot = object[0] & 0xf;
		type = object[0] >> 4;
		input_mt_slot(tcm->input, slot);
		active = type == 1 || type == 2;
		if (!input_mt_report_slot_state(tcm->input, MT_TOOL_FINGER, active))
			continue;
		x = get_unaligned_le16(object + 1) & 0xfff;
		y = get_unaligned_le16(object + 2) >> 4;
		touchscreen_report_pos(tcm->input, &tcm->prop, x, y, true);
	}
	input_mt_sync_frame(tcm->input);
	input_sync(tcm->input);
}

static irqreturn_t ovt_irq(int irq, void *data)
{
	struct ovt_tcm *tcm = data;
	int ret;

	mutex_lock(&tcm->lock);
	ret = ovt_read(tcm);
	if (!ret)
		dev_dbg(&tcm->client->dev, "event code=%02x length=%u data=%*ph\n",
			tcm->code, tcm->length, min_t(unsigned int, tcm->length, 16),
			tcm->payload);
	if (!ret && tcm->code == OVT_TOUCH)
		ovt_report(tcm);
	else if (ret)
		dev_err_ratelimited(&tcm->client->dev, "event read failed: %d\n", ret);
	mutex_unlock(&tcm->lock);
	return IRQ_HANDLED;
}

static int ovt_reset(struct ovt_tcm *tcm)
{
	unsigned long deadline;
	int ret;

	gpiod_set_value_cansleep(tcm->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(tcm->reset, 0);
	msleep(200);
	/* Firmware announces its mode before accepting application commands. */
	deadline = jiffies + msecs_to_jiffies(1000);
	do {
		ret = ovt_read(tcm);
		if (ret)
			return ret;
		if (tcm->code == OVT_IDENTIFY) {
			if (tcm->length < 24 || tcm->payload[1] != 1)
				return -ENODEV;
			tcm->write_size = get_unaligned_le16(tcm->payload + 22);
			if (!tcm->write_size || tcm->write_size > OVT_CHUNK)
				tcm->write_size = OVT_CHUNK;
			if (tcm->write_size < 3)
				return -EPROTO;
			return 0;
		}
		usleep_range(5000, 7000);
	} while (time_before(jiffies, deadline));
	return -ETIMEDOUT;
}

static void ovt_power_off(void *data)
{
	struct ovt_tcm *tcm = data;

	gpiod_set_value_cansleep(tcm->reset, 1);
	regulator_disable(tcm->vdd);
}

static int ovt_panel_prepared(struct drm_panel_follower *follower)
{
	struct ovt_tcm *tcm = container_of(follower, struct ovt_tcm, follower);
	int ret;

	mutex_lock(&tcm->lock);
	ret = ovt_command(tcm, OVT_WAKE, NULL, 0);
	/* Panel reset may leave an identification report ahead of the reply. */
	if (ret == -ECONNRESET)
		ret = ovt_command(tcm, OVT_WAKE, NULL, 0);
	if (!ret)
		ret = ovt_command(tcm, OVT_REZERO, NULL, 0);
	if (!ret)
		ret = ovt_configure(tcm);
	mutex_unlock(&tcm->lock);
	if (!ret && tcm->irq_disabled) {
		enable_irq(tcm->client->irq);
		tcm->irq_disabled = false;
	}
	return ret;
}

static int ovt_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ovt_tcm *tcm = container_of(follower, struct ovt_tcm, follower);

	if (!tcm->irq_disabled) {
		disable_irq(tcm->client->irq);
		tcm->irq_disabled = true;
	}
	mutex_lock(&tcm->lock);
	/* Do not issue a separate sleep command during panel power sequencing. */
	input_mt_drop_unused(tcm->input);
	input_sync(tcm->input);
	mutex_unlock(&tcm->lock);
	return 0;
}

static const struct drm_panel_follower_funcs ovt_panel_funcs = {
	.panel_prepared = ovt_panel_prepared,
	.panel_unpreparing = ovt_panel_unpreparing,
};

static int ovt_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	unsigned long irq_flags = IRQF_ONESHOT;
	struct ovt_tcm *tcm;
	int ret;

	if (!client->irq || !i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EINVAL;
	tcm = devm_kzalloc(dev, sizeof(*tcm), GFP_KERNEL);
	if (!tcm)
		return -ENOMEM;
	tcm->payload = devm_kmalloc(dev, OVT_MAX_PAYLOAD + 1, GFP_KERNEL);
	if (!tcm->payload)
		return -ENOMEM;
	tcm->client = client;
	tcm->follows_panel = drm_is_panel_follower(dev);
	mutex_init(&tcm->lock);
	i2c_set_clientdata(client, tcm);
	tcm->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(tcm->reset))
		return dev_err_probe(dev, PTR_ERR(tcm->reset), "reset GPIO unavailable\n");
	tcm->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(tcm->vdd))
		return dev_err_probe(dev, PTR_ERR(tcm->vdd), "touch supply unavailable\n");
	ret = regulator_enable(tcm->vdd);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, ovt_power_off, tcm);
	if (ret)
		return ret;
	msleep(200);
	ret = ovt_reset(tcm);
	if (ret)
		return dev_err_probe(dev, ret, "application firmware not ready\n");
	tcm->input = devm_input_allocate_device(dev);
	if (!tcm->input)
		return -ENOMEM;
	tcm->input->name = "OmniVision TCM touchscreen";
	tcm->input->id.bustype = BUS_I2C;
	ret = ovt_configure(tcm);
	if (ret)
		return dev_err_probe(dev, ret, "application configuration failed\n");
	ret = input_mt_init_slots(tcm->input, tcm->contacts,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ret = input_register_device(tcm->input);
	if (ret)
		return ret;
	if (tcm->follows_panel)
		irq_flags |= IRQF_NO_AUTOEN;
	ret = devm_request_threaded_irq(dev, client->irq, NULL, ovt_irq, irq_flags,
					dev_name(dev), tcm);
	if (ret)
		return ret;
	if (tcm->follows_panel) {
		tcm->irq_disabled = true;
		tcm->follower.funcs = &ovt_panel_funcs;
		return devm_drm_panel_add_follower(dev, &tcm->follower);
	}
	return 0;
}

static int ovt_suspend(struct device *dev)
{
	struct ovt_tcm *tcm = dev_get_drvdata(dev);
	int ret;

	if (tcm->follows_panel)
		return 0;

	if (!tcm->irq_disabled) {
		disable_irq(tcm->client->irq);
		tcm->irq_disabled = true;
	}
	mutex_lock(&tcm->lock);
	ret = ovt_command(tcm, OVT_SLEEP, NULL, 0);
	input_mt_drop_unused(tcm->input);
	input_sync(tcm->input);
	mutex_unlock(&tcm->lock);
	if (ret) {
		enable_irq(tcm->client->irq);
		tcm->irq_disabled = false;
	}
	return ret;
}

static int ovt_resume(struct device *dev)
{
	struct ovt_tcm *tcm = dev_get_drvdata(dev);
	int ret;

	if (tcm->follows_panel)
		return 0;

	mutex_lock(&tcm->lock);
	ret = ovt_command(tcm, OVT_WAKE, NULL, 0);
	if (ret)
		ret = ovt_reset(tcm);
	if (!ret)
		ret = ovt_configure(tcm);
	mutex_unlock(&tcm->lock);
	if (!ret && tcm->irq_disabled) {
		enable_irq(tcm->client->irq);
		tcm->irq_disabled = false;
	}
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ovt_pm_ops, ovt_suspend, ovt_resume);

static const struct of_device_id ovt_of_match[] = {
	{ .compatible = "ovti,tcm-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, ovt_of_match);

static struct i2c_driver ovt_driver = {
	.probe = ovt_probe,
	.driver = {
		.name = "omnivision-tcm",
		.of_match_table = ovt_of_match,
		.pm = pm_sleep_ptr(&ovt_pm_ops),
	},
};
module_i2c_driver(ovt_driver);

MODULE_DESCRIPTION("OmniVision TCM I2C touchscreen");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/* Sensortek STK3332 proximity sensor */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>

#include <linux/iio/iio.h>

#define STK3332_STATE		0x00
#define STK3332_MEASURE		(BIT(2) | BIT(0)) /* Wait and proximity */
#define STK3332_PSCTRL		0x01
#define STK3332_GAIN8_IT200	0x31
#define STK3332_LEDCTRL		0x03
#define STK3332_LED_MIN		0x00
#define STK3332_LED_MIN_UA	3125
#define STK3332_INT		0x04
#define STK3332_WAIT		0x05
#define STK3332_WAIT_50		0x1f
#define STK3332_FLAG		0x10
#define STK3332_PS_READY	BIT(6)
#define STK3332_PS_DATA		0x11
#define STK3332_OFFSET_BASE	0x24
#define STK3332_BGIR_BASE	0x34
#define STK3332_ID		0x3e
#define STK3332_PID_VID		0x5200
#define STK3332_STATUS		0xa7
#define STK3332_PS_INVALID	BIT(5)

struct stk3332_data {
	struct i2c_client *client;
	/* Serialize complete conversions with suspend and shutdown. */
	struct mutex lock;
	u32 near_level;
	bool suspended;
	bool needs_stop;
};

static int stk3332_write_check(struct i2c_client *client, u8 reg, u8 value)
{
	int ret;

	ret = i2c_smbus_write_byte_data(client, reg, value);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_read_byte_data(client, reg);
	if (ret < 0)
		return ret;

	return ret == value ? 0 : -EIO;
}

static int stk3332_stop(struct stk3332_data *data)
{
	int ret;

	ret = stk3332_write_check(data->client, STK3332_STATE, 0);
	/* Retry an uncertain shutdown once, without masking the error. */
	if (ret && stk3332_write_check(data->client, STK3332_STATE, 0)) {
		dev_err_ratelimited(&data->client->dev, "Proximity shutdown unconfirmed\n");
		return ret;
	}

	data->needs_stop = false;
	return ret;
}

static int stk3332_check_idle(struct stk3332_data *data)
{
	struct i2c_client *client = data->client;
	int ret;

	ret = i2c_smbus_read_word_swapped(client, STK3332_ID);
	if (ret < 0)
		return ret;
	if (ret != STK3332_PID_VID)
		return -ENODEV;

	/* Only recover a previously failed conversion of our own. */
	ret = i2c_smbus_read_byte_data(client, STK3332_STATE);
	if (ret < 0)
		return ret;
	if (ret == STK3332_MEASURE && data->needs_stop)
		return stk3332_stop(data);
	if (ret)
		return -EBUSY;

	data->needs_stop = false;
	return 0;
}

static int stk3332_prepare(struct i2c_client *client)
{
	int ret;

	ret = stk3332_write_check(client, STK3332_INT, 0);
	if (ret)
		return ret;

	ret = stk3332_write_check(client, STK3332_PSCTRL, STK3332_GAIN8_IT200);
	if (ret)
		return ret;

	ret = stk3332_write_check(client, STK3332_LEDCTRL, STK3332_LED_MIN);
	if (ret)
		return ret;

	ret = stk3332_write_check(client, STK3332_WAIT, STK3332_WAIT_50);
	if (ret)
		return ret;

	/* Require a new data-ready edge after starting the measurement. */
	ret = i2c_smbus_read_byte_data(client, STK3332_FLAG);
	if (ret < 0)
		return ret;
	if (!(ret & STK3332_PS_READY))
		return 0;

	ret = i2c_smbus_read_word_swapped(client, STK3332_PS_DATA);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_read_byte_data(client, STK3332_FLAG);
	if (ret < 0)
		return ret;

	return ret & STK3332_PS_READY ? -EAGAIN : 0;
}

static int stk3332_sample(struct i2c_client *client)
{
	u8 bgir[4];
	unsigned int i;
	int ret;

	/* Allow the same settling interval as the polling calibration. */
	msleep(60);
	ret = i2c_smbus_read_byte_data(client, STK3332_FLAG);
	if (ret < 0)
		return ret;
	if (!(ret & STK3332_PS_READY))
		return -ETIMEDOUT;

	ret = i2c_smbus_read_byte_data(client, STK3332_STATUS);
	if (ret < 0)
		return ret;
	if (ret & STK3332_PS_INVALID)
		return -EAGAIN;

	/* Reject excessive background IR or offset on any photodiode. */
	ret = i2c_smbus_read_i2c_block_data(client, STK3332_BGIR_BASE,
					    sizeof(bgir), bgir);
	if (ret < 0)
		return ret;
	if (ret != sizeof(bgir))
		return -EIO;

	for (i = 0; i < ARRAY_SIZE(bgir); i++) {
		if ((bgir[i] & 0x7f) >= 3)
			return -EAGAIN;

		ret = i2c_smbus_read_word_swapped(client, STK3332_OFFSET_BASE + 2 * i);
		if (ret < 0)
			return ret;
		if (ret >= 1000)
			return -EAGAIN;
	}

	return i2c_smbus_read_word_swapped(client, STK3332_PS_DATA);
}

static int stk3332_read_raw(struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan,
			    int *val, int *val2, long mask)
{
	struct stk3332_data *data = iio_priv(indio_dev);
	struct i2c_client *client = data->client;
	int ret, stop;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->suspended)
		return -EBUSY;

	ret = stk3332_check_idle(data);
	if (ret)
		return ret;

	ret = stk3332_prepare(client);
	if (ret)
		return ret;

	/* A failed write may still have reached the sensor. */
	data->needs_stop = true;
	ret = stk3332_write_check(client, STK3332_STATE, STK3332_MEASURE);
	if (!ret)
		ret = stk3332_sample(client);

	stop = stk3332_stop(data);
	if (ret < 0)
		return ret;
	if (stop)
		return stop;

	*val = ret;
	return IIO_VAL_INT;
}

static ssize_t stk3332_read_near_level(struct iio_dev *indio_dev, uintptr_t priv,
				       const struct iio_chan_spec *chan, char *buf)
{
	struct stk3332_data *data = iio_priv(indio_dev);

	return sysfs_emit(buf, "%u\n", data->near_level);
}

static const struct iio_chan_spec_ext_info stk3332_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = stk3332_read_near_level,
	},
	{ }
};

static const struct iio_chan_spec stk3332_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.ext_info = stk3332_ext_info,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static const struct iio_info stk3332_info = {
	.read_raw = stk3332_read_raw,
};

static int stk3332_suspend(struct device *dev)
{
	struct stk3332_data *data = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&data->lock);
	ret = data->needs_stop ? stk3332_check_idle(data) : 0;
	if (!ret)
		data->suspended = true;

	return ret;
}

static int stk3332_resume(struct device *dev)
{
	struct stk3332_data *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	data->suspended = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(stk3332_pm_ops, stk3332_suspend, stk3332_resume);

static void stk3332_shutdown(struct i2c_client *client)
{
	struct stk3332_data *data = i2c_get_clientdata(client);
	int ret;

	guard(mutex)(&data->lock);
	data->suspended = true;
	ret = data->needs_stop ? stk3332_check_idle(data) : 0;
	if (ret)
		dev_err(&client->dev, "Failed to stop proximity: %d\n", ret);
}

static int stk3332_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct stk3332_data *data;
	u32 limit;
	int ret;

	if (device_property_string_array_count(dev, "compatible") != 1 ||
	    !device_is_compatible(dev, "sensortek,stk3332") ||
	    client->addr != 0x47 || client->flags & I2C_CLIENT_TEN)
		return -ENODEV;

	/* Require a board limit even for the lowest drive setting. */
	if (device_property_count_u32(dev, "led-max-microamp") != 1)
		return -EINVAL;

	ret = device_property_read_u32(dev, "led-max-microamp", &limit);
	if (ret || limit < STK3332_LED_MIN_UA || limit > 150000)
		return -EINVAL;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA |
				     I2C_FUNC_SMBUS_READ_WORD_DATA |
				     I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		return -EOPNOTSUPP;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	if (device_property_present(dev, "proximity-near-level")) {
		ret = device_property_read_u32(dev, "proximity-near-level", &data->near_level);
		if (ret || !data->near_level || data->near_level > U16_MAX)
			return -EINVAL;
	}

	ret = stk3332_check_idle(data);
	if (ret)
		return dev_err_probe(dev, ret, "Expected an idle STK3332\n");

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	i2c_set_clientdata(client, data);
	indio_dev->name = "stk3332";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &stk3332_info;
	indio_dev->channels = stk3332_channels;
	indio_dev->num_channels = ARRAY_SIZE(stk3332_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id stk3332_of_match[] = {
	{ .compatible = "sensortek,stk3332" },
	{ }
};
MODULE_DEVICE_TABLE(of, stk3332_of_match);

static struct i2c_driver stk3332_driver = {
	.driver = {
		.name = "stk3332",
		.of_match_table = stk3332_of_match,
		.pm = pm_sleep_ptr(&stk3332_pm_ops),
	},
	.probe = stk3332_probe,
	.remove = stk3332_shutdown,
	.shutdown = stk3332_shutdown,
};
module_i2c_driver(stk3332_driver);

MODULE_DESCRIPTION("Sensortek STK3332 proximity sensor");
MODULE_LICENSE("GPL");

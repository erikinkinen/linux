// SPDX-License-Identifier: GPL-2.0-only
/* Sensortek V2000 ambient light sensor */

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

#define V2000_STATE		0x00
#define V2000_STATE_ALS		BIT(1)
#define V2000_ALSCTRL		0x02
#define V2000_ALS_GAIN16_IT100	0x22
#define V2000_ALS_DATA		0x13
#define V2000_ID		0x3e
#define V2000_PID_VID		0x5b00

struct v2000_data {
	struct i2c_client *client;
	/* Serialize complete conversions with suspend and shutdown. */
	struct mutex lock;
	bool suspended;
	bool needs_stop;
};

static int v2000_write_check(struct i2c_client *client, u8 reg, u8 value)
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

static int v2000_stop(struct v2000_data *data)
{
	int ret;

	ret = v2000_write_check(data->client, V2000_STATE, 0);
	/* Retry an uncertain shutdown once, without masking the error. */
	if (ret && v2000_write_check(data->client, V2000_STATE, 0)) {
		dev_err_ratelimited(&data->client->dev, "ALS shutdown unconfirmed\n");
		return ret;
	}

	data->needs_stop = false;
	return ret;
}

static int v2000_check_idle(struct v2000_data *data)
{
	struct i2c_client *client = data->client;
	int ret;

	ret = i2c_smbus_read_word_swapped(client, V2000_ID);
	if (ret < 0)
		return ret;
	if (ret != V2000_PID_VID)
		return -ENODEV;

	/* Only recover a previously failed conversion of our own. */
	ret = i2c_smbus_read_byte_data(client, V2000_STATE);
	if (ret < 0)
		return ret;
	if (ret == V2000_STATE_ALS && data->needs_stop)
		return v2000_stop(data);
	if (ret)
		return -EBUSY;

	data->needs_stop = false;
	return 0;
}

static int v2000_read_raw(struct iio_dev *indio_dev,
			  const struct iio_chan_spec *chan,
			  int *val, int *val2, long mask)
{
	struct v2000_data *data = iio_priv(indio_dev);
	struct i2c_client *client = data->client;
	int ret, stop;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&data->lock);
	if (data->suspended)
		return -EBUSY;

	ret = v2000_check_idle(data);
	if (ret)
		return ret;

	ret = v2000_write_check(client, V2000_ALSCTRL, V2000_ALS_GAIN16_IT100);
	if (ret)
		return ret;

	/* A failed write may still have reached the sensor. */
	data->needs_stop = true;
	ret = v2000_write_check(client, V2000_STATE, V2000_STATE_ALS);
	if (!ret) {
		/* Allow one 100 ms integration plus settling time. */
		msleep(120);
		ret = i2c_smbus_read_word_swapped(client, V2000_ALS_DATA);
	}

	stop = v2000_stop(data);
	if (ret < 0)
		return ret;
	if (stop)
		return stop;

	*val = ret;
	return IIO_VAL_INT;
}

static const struct iio_chan_spec v2000_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
	},
};

static const struct iio_info v2000_info = {
	.read_raw = v2000_read_raw,
};

static int v2000_suspend(struct device *dev)
{
	struct v2000_data *data = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&data->lock);
	ret = data->needs_stop ? v2000_check_idle(data) : 0;
	if (!ret)
		data->suspended = true;

	return ret;
}

static int v2000_resume(struct device *dev)
{
	struct v2000_data *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	data->suspended = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(v2000_pm_ops, v2000_suspend, v2000_resume);

static void v2000_shutdown(struct i2c_client *client)
{
	struct v2000_data *data = i2c_get_clientdata(client);
	int ret;

	guard(mutex)(&data->lock);
	data->suspended = true;
	ret = data->needs_stop ? v2000_check_idle(data) : 0;
	if (ret)
		dev_err(&client->dev, "Failed to stop ALS: %d\n", ret);
}

static int v2000_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct v2000_data *data;
	int ret;

	if (!device_is_compatible(dev, "sensortek,v2000") ||
	    client->addr != 0x57 || client->flags & I2C_CLIENT_TEN)
		return -ENODEV;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA |
				     I2C_FUNC_SMBUS_READ_WORD_DATA))
		return -EOPNOTSUPP;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	ret = v2000_check_idle(data);
	if (ret)
		return dev_err_probe(dev, ret, "Expected an idle V2000\n");

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	i2c_set_clientdata(client, data);
	indio_dev->name = "v2000";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &v2000_info;
	indio_dev->channels = v2000_channels;
	indio_dev->num_channels = ARRAY_SIZE(v2000_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id v2000_of_match[] = {
	{ .compatible = "sensortek,v2000" },
	{ }
};
MODULE_DEVICE_TABLE(of, v2000_of_match);

static struct i2c_driver v2000_driver = {
	.driver = {
		.name = "v2000",
		.of_match_table = v2000_of_match,
		.pm = pm_sleep_ptr(&v2000_pm_ops),
	},
	.probe = v2000_probe,
	.remove = v2000_shutdown,
	.shutdown = v2000_shutdown,
};
module_i2c_driver(v2000_driver);

MODULE_DESCRIPTION("Sensortek V2000 ambient light sensor");
MODULE_LICENSE("GPL");

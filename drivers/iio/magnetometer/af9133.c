// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voltafield AF9133 three-axis magnetometer
 *
 * The measurement sequence and calibration are based on the MediaTek
 * AFX133 driver for this part. The AF8133J has a different transfer function.
 */

#include <linux/array_size.h>
#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define AF9133_REG_PRODUCT	0x00
#define AF9133_PRODUCT		0x60
#define AF9133_REG_DATA		0x03
#define AF9133_REG_MEASURE	0x0a
#define AF9133_IDLE		0x00
#define AF9133_SINGLE		0x01
#define AF9133_REG_I2C_CHECK	0x10
#define AF9133_REG_RESET	0x11
#define AF9133_RESET		0x81
#define AF9133_REG_AVG		0x13
#define AF9133_REG_MODE		0x14
#define AF9133_MODE_SET		0x38
#define AF9133_MODE_SET_RESET	0x3c
#define AF9133_REG_OSR		0x22
#define AF9133_REG_WAITING	0x32
#define AF9133_REG_OTP		0x3c

#define AF9133_OFFSET_SAMPLES	5

struct af9133_data {
	struct regmap *map;
	/* Serialize calibration and single conversions with suspend. */
	struct mutex lock;
	struct iio_mount_matrix orientation;
	s32 offset[3];
	int trim[4];
	bool calibrated;
	bool pending;
	bool suspended;
};

static int af9133_identify(struct regmap *map)
{
	unsigned int id;
	int ret;

	ret = regmap_read(map, AF9133_REG_PRODUCT, &id);
	if (ret)
		return ret;

	return id == AF9133_PRODUCT ? 0 : -ENODEV;
}

static int af9133_idle(struct af9133_data *data)
{
	int ret;

	if (!data->pending)
		return 0;

	ret = regmap_write(data->map, AF9133_REG_MEASURE, AF9133_IDLE);
	if (!ret)
		data->pending = false;

	return ret;
}

static int af9133_convert(struct af9133_data *data, s32 *xyz)
{
	__le16 raw[3];
	int ret, stop;
	unsigned int i;

	/* A failed write can still have started the single conversion. */
	data->pending = true;
	ret = regmap_write(data->map, AF9133_REG_MEASURE, AF9133_SINGLE);
	usleep_range(5000, 6000);
	if (!ret)
		ret = regmap_bulk_read(data->map, AF9133_REG_DATA, raw, sizeof(raw));

	stop = af9133_idle(data);
	if (ret || stop)
		return ret ?: stop;

	for (i = 0; i < ARRAY_SIZE(raw); i++)
		xyz[i] = (s16)le16_to_cpu(raw[i]);

	return 0;
}

static int af9133_read_trim(struct af9133_data *data)
{
	static const u8 gain[] = { 0, 2, 3, 5, 7 };
	int index[4], magnitude, ret;
	unsigned int i;
	u8 otp[3];

	ret = regmap_bulk_read(data->map, AF9133_REG_OTP, otp, sizeof(otp));
	if (ret)
		return ret;

	/*
	 * Keep the AFX133 compensation convention. The low nibble selects
	 * the common magnitude in parts per thousand. Each signed field
	 * supplies the sign and range check for one cross-axis correction.
	 */
	index[0] = sign_extend32(otp[0], 3) / 2;
	index[1] = sign_extend32(otp[0] >> 4, 3) / 2;
	index[2] = (s8)otp[1] / 2;
	index[3] = (s8)otp[2] / 2;
	magnitude = gain[abs(index[0])];

	for (i = 0; i < ARRAY_SIZE(index); i++) {
		if (index[i] <= -15 || index[i] > 15)
			data->trim[i] = 0;
		else
			data->trim[i] = index[i] < 0 ? -magnitude : magnitude;
	}

	return 0;
}

static int af9133_calibrate(struct af9133_data *data)
{
	static const struct reg_sequence settings[] = {
		{ AF9133_REG_I2C_CHECK, 0x55 },
		{ AF9133_REG_MODE, AF9133_MODE_SET },
		{ AF9133_REG_AVG, 0x36 },
		{ AF9133_REG_OSR, 0x15 },
		{ AF9133_REG_WAITING, 0x66 },
	};
	s32 set[3], set_reset[3];
	unsigned int i, j;
	int ret;

	ret = af9133_identify(data->map);
	if (ret)
		return ret;

	ret = regmap_write(data->map, AF9133_REG_RESET, AF9133_RESET);
	usleep_range(15000, 16000);
	if (ret)
		return ret;

	ret = af9133_identify(data->map);
	if (ret)
		return ret;

	ret = regmap_multi_reg_write(data->map, settings, ARRAY_SIZE(settings));
	if (ret)
		return ret;

	/*
	 * SET includes a sensor offset that cancels in SET/RESET mode.
	 * Average their difference, rounding each pair towards zero as
	 * in the reference calibration.
	 */
	memset(data->offset, 0, sizeof(data->offset));
	for (i = 0; i < AF9133_OFFSET_SAMPLES; i++) {
		ret = regmap_write(data->map, AF9133_REG_MODE, AF9133_MODE_SET);
		if (ret)
			return ret;

		ret = af9133_convert(data, set);
		if (ret)
			return ret;

		ret = regmap_write(data->map, AF9133_REG_MODE,
				   AF9133_MODE_SET_RESET);
		if (ret)
			return ret;

		ret = af9133_convert(data, set_reset);
		if (ret)
			return ret;

		for (j = 0; j < ARRAY_SIZE(set); j++)
			data->offset[j] += (set[j] - set_reset[j]) / AF9133_OFFSET_SAMPLES;
	}

	ret = regmap_write(data->map, AF9133_REG_MODE, AF9133_MODE_SET);
	if (ret)
		return ret;

	return af9133_read_trim(data);
}

static int af9133_measure(struct af9133_data *data, s32 *xyz)
{
	s32 raw[3], x, y, z;
	int ret;

	guard(mutex)(&data->lock);

	if (data->suspended)
		return -EBUSY;

	ret = af9133_idle(data);
	if (ret)
		return ret;

	if (!data->calibrated) {
		ret = af9133_calibrate(data);
		if (ret)
			return ret;
	}

	ret = af9133_convert(data, raw);
	data->calibrated = !ret;
	if (ret)
		return ret;

	x = raw[0] - data->offset[0];
	y = raw[1] - data->offset[1];
	z = raw[2] - data->offset[2];
	xyz[0] = x + data->trim[0] * y / 1000;
	xyz[1] = y + data->trim[1] * x / 1000;
	xyz[2] = z + data->trim[2] * x / 1000 + data->trim[3] * y / 1000;

	return 0;
}

static int af9133_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan,
			   int *val, int *val2, long mask)
{
	s32 xyz[3];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		ret = af9133_measure(iio_priv(indio_dev), xyz);
		iio_device_release_direct(indio_dev);
		if (ret)
			return ret;

		*val = xyz[chan->scan_index];
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* 36 nT per count, expressed in gauss. */
		*val = 0;
		*val2 = 360;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static irqreturn_t af9133_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	IIO_DECLARE_BUFFER_WITH_TS(s32, scan, 3) = {};

	if (!af9133_measure(iio_priv(indio_dev), scan))
		iio_push_to_buffers_with_ts(indio_dev, scan, sizeof(scan),
					    iio_get_time_ns(indio_dev));

	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static const struct iio_mount_matrix *
af9133_get_mount_matrix(const struct iio_dev *indio_dev, const struct iio_chan_spec *chan)
{
	struct af9133_data *data = iio_priv(indio_dev);

	return &data->orientation;
}

static const struct iio_chan_spec_ext_info af9133_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, af9133_get_mount_matrix),
	{ }
};

/* Keep offset and cross-axis compensated samples wider than the ADC. */
#define AF9133_CHANNEL(_axis, _index) {					\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = af9133_ext_info,					\
	.scan_index = (_index),						\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 32,						\
		.storagebits = 32,					\
		.endianness = IIO_CPU,					\
	},								\
}

static const struct iio_chan_spec af9133_channels[] = {
	AF9133_CHANNEL(X, 0),
	AF9133_CHANNEL(Y, 1),
	AF9133_CHANNEL(Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const unsigned long af9133_scan_masks[] = { GENMASK(2, 0), 0 };

static const struct iio_info af9133_info = {
	.read_raw = af9133_read_raw,
};

static const struct regmap_config af9133_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AF9133_REG_OTP + 2,
};

static int af9133_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct af9133_data *data;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->map = devm_regmap_init_i2c(client, &af9133_regmap_config);
	if (IS_ERR(data->map))
		return dev_err_probe(dev, PTR_ERR(data->map), "Cannot initialize regmap\n");

	ret = af9133_identify(data->map);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot identify AF9133\n");

	ret = iio_read_mount_matrix(dev, &data->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read mount matrix\n");

	mutex_init(&data->lock);
	i2c_set_clientdata(client, data);
	indio_dev->name = "af9133";
	indio_dev->info = &af9133_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = af9133_channels;
	indio_dev->num_channels = ARRAY_SIZE(af9133_channels);
	indio_dev->available_scan_masks = af9133_scan_masks;

	ret = devm_iio_triggered_buffer_setup(dev, indio_dev, NULL,
					      af9133_trigger_handler, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot set up triggered buffer\n");

	return devm_iio_device_register(dev, indio_dev);
}

static int af9133_suspend(struct device *dev)
{
	struct af9133_data *data = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&data->lock);

	ret = af9133_idle(data);
	if (ret)
		return ret;

	/* The supply may disappear in sleep. Reinitialize on demand. */
	data->calibrated = false;
	data->suspended = true;

	return 0;
}

static int af9133_resume(struct device *dev)
{
	struct af9133_data *data = dev_get_drvdata(dev);

	guard(mutex)(&data->lock);
	data->suspended = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(af9133_pm_ops, af9133_suspend, af9133_resume);

static void af9133_shutdown(struct i2c_client *client)
{
	struct af9133_data *data = i2c_get_clientdata(client);
	int ret;

	guard(mutex)(&data->lock);
	data->suspended = true;
	ret = af9133_idle(data);
	if (ret)
		dev_warn(&client->dev, "Cannot enter standby: %d\n", ret);
}

static const struct of_device_id af9133_of_match[] = {
	{ .compatible = "voltafield,af9133" },
	{ }
};
MODULE_DEVICE_TABLE(of, af9133_of_match);

static const struct i2c_device_id af9133_id[] = {
	{ "af9133" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, af9133_id);

static struct i2c_driver af9133_driver = {
	.driver = {
		.name = "af9133",
		.of_match_table = af9133_of_match,
		.pm = pm_sleep_ptr(&af9133_pm_ops),
	},
	.probe = af9133_probe,
	.remove = af9133_shutdown,
	.shutdown = af9133_shutdown,
	.id_table = af9133_id,
};
module_i2c_driver(af9133_driver);

MODULE_DESCRIPTION("Voltafield AF9133 three-axis magnetometer");
MODULE_LICENSE("GPL");

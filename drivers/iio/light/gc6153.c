// SPDX-License-Identifier: GPL-2.0-only
/*
 * GalaxyCore GC6153 auxiliary camera used as a light sensor.
 *
 * The I2C connection gives access to the automatic exposure controller.
 * Only its shutter count is available here. Longer exposures generally
 * indicate less light, and the response also depends on the internal gain.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

#define GC6153_XCLK_HZ		24000000
#define GC6153_ID		0x6153
#define GC6153_REG_ID_H		0xf0
#define GC6153_REG_ID_L		0xf1
#define GC6153_REG_SHUTTER_H	0x03
#define GC6153_REG_SHUTTER_L	0x04

struct gc6153_data {
	struct regmap *map;
	struct clk *xclk;
	struct regulator *avdd;
	struct regulator *dovdd;
	struct gpio_desc *powerdown;
	struct mutex lock; /* Serializes complete power and measurement cycles. */
};

/*
 * 24 MHz setup from the K6305 Android prize_dual_camera driver,
 * GC6153_Sensor_Init() followed by CameraStreamOn(). Preserve repeated
 * page writes and return to page zero for shutter measurements.
 */
static const struct reg_sequence gc6153_setup[] = {
	/* System reset and clock */
	{ 0xfe, 0xa0 }, { 0xfe, 0xa0 }, { 0xfe, 0xa0 }, { 0xfa, 0x11 },
	{ 0xfc, 0x00 }, { 0xf6, 0x00 }, { 0xfc, 0x12 },
	/* Analog and sensor timing */
	{ 0xfe, 0x00 }, { 0x01, 0x40 }, { 0x02, 0x12 }, { 0x0d, 0x40 },
	{ 0x14, 0x7e }, { 0x16, 0x05 }, { 0x17, 0x18 }, { 0x1c, 0x31 },
	{ 0x1d, 0xb9 }, { 0x1f, 0x1a }, { 0x73, 0x20 }, { 0x74, 0x71 },
	{ 0x77, 0x22 }, { 0x7a, 0x08 }, { 0x11, 0x18 }, { 0x13, 0x48 },
	{ 0x12, 0xc8 }, { 0x70, 0xc8 }, { 0x7b, 0x18 }, { 0x7d, 0x30 },
	{ 0x7e, 0x02 }, { 0xfe, 0x10 }, { 0xfe, 0x00 }, { 0xfe, 0x00 },
	{ 0xfe, 0x00 }, { 0xfe, 0x00 }, { 0xfe, 0x00 }, { 0xfe, 0x10 },
	{ 0xfe, 0x00 }, { 0x49, 0x61 }, { 0x4a, 0x40 }, { 0x4b, 0x58 },
	/* Image processing, black level and gain */
	{ 0xfe, 0x00 }, { 0x39, 0x02 }, { 0x3a, 0x80 }, { 0x20, 0x7e },
	{ 0x26, 0x87 }, { 0x33, 0x10 }, { 0x37, 0x06 }, { 0x2a, 0x21 },
	{ 0x3f, 0x16 }, { 0x52, 0xa6 }, { 0x53, 0x81 }, { 0x54, 0x43 },
	{ 0x56, 0x78 }, { 0x57, 0xaa }, { 0x58, 0xff }, { 0x5b, 0x60 },
	{ 0x5c, 0x50 }, { 0xab, 0x2a }, { 0xac, 0xb5 }, { 0x5e, 0x06 },
	{ 0x5f, 0x06 }, { 0x60, 0x44 }, { 0x61, 0xff }, { 0x62, 0x69 },
	{ 0x63, 0x13 }, { 0x65, 0x13 }, { 0x66, 0x26 }, { 0x67, 0x07 },
	{ 0x68, 0xf5 }, { 0x69, 0xea }, { 0x6a, 0x21 }, { 0x6b, 0x21 },
	{ 0x6c, 0xe4 }, { 0x6d, 0xfb }, { 0x81, 0x3b }, { 0x82, 0x3b },
	{ 0x83, 0x4b }, { 0x84, 0x90 }, { 0x86, 0xf0 }, { 0x87, 0x1d },
	{ 0x88, 0x16 }, { 0x8d, 0x74 }, { 0x8e, 0x25 },
	/* Automatic exposure */
	{ 0x90, 0x36 }, { 0x92, 0x43 }, { 0x9d, 0x32 }, { 0x9e, 0x81 },
	{ 0x9f, 0xf4 }, { 0xa0, 0xa0 }, { 0xa1, 0x04 }, { 0xa3, 0x2d },
	{ 0xa4, 0x01 },
	/* Automatic white balance */
	{ 0xb0, 0xc2 }, { 0xb1, 0x1e }, { 0xb2, 0x10 }, { 0xb3, 0x20 },
	{ 0xb4, 0x2d }, { 0xb5, 0x1b }, { 0xb6, 0x2e }, { 0xb8, 0x13 },
	{ 0xba, 0x60 }, { 0xbb, 0x62 }, { 0xbd, 0x78 }, { 0xbe, 0x55 },
	{ 0xbf, 0xa0 }, { 0xc4, 0xe7 }, { 0xc5, 0x15 }, { 0xc6, 0x16 },
	{ 0xc7, 0xeb }, { 0xc8, 0xe4 }, { 0xc9, 0x16 }, { 0xca, 0x16 },
	{ 0xcb, 0xe9 }, { 0x22, 0xf8 },
	/* Serial output */
	{ 0xfe, 0x02 }, { 0x01, 0x01 }, { 0x02, 0x02 }, { 0x03, 0x20 },
	{ 0x04, 0x20 }, { 0x0a, 0x00 }, { 0x13, 0x10 }, { 0x24, 0x00 },
	{ 0x28, 0x03 }, { 0xfe, 0x00 }, { 0xf2, 0x03 }, { 0xfe, 0x00 },
	/* Start */
	{ 0xfe, 0x03 }, { 0x10, 0x94 }, { 0xfe, 0x00 },
};

static const struct regmap_config gc6153_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

static int gc6153_identify(struct gc6153_data *data)
{
	unsigned int hi, lo;
	int ret;

	ret = regmap_read(data->map, GC6153_REG_ID_H, &hi);
	if (ret)
		return ret;
	if (hi != GC6153_ID >> 8)
		return -ENODEV;

	ret = regmap_read(data->map, GC6153_REG_ID_L, &lo);
	if (ret)
		return ret;

	return (hi << 8 | lo) == GC6153_ID ? 0 : -ENODEV;
}

static int gc6153_measure(struct gc6153_data *data, int *val)
{
	unsigned int hi, lo, check;
	int ret, i;

	ret = regmap_multi_reg_write(data->map, gc6153_setup,
				     ARRAY_SIZE(gc6153_setup));
	if (ret)
		return ret;

	/* Allow the exposure controller to run for several frames. */
	msleep(300);

	/* The exposure can change between the two single-byte transfers. */
	for (i = 0; i < 3; i++) {
		ret = regmap_read(data->map, GC6153_REG_SHUTTER_H, &hi);
		if (ret)
			return ret;
		ret = regmap_read(data->map, GC6153_REG_SHUTTER_L, &lo);
		if (ret)
			return ret;
		ret = regmap_read(data->map, GC6153_REG_SHUTTER_H, &check);
		if (ret)
			return ret;

		if (hi == check) {
			*val = hi << 8 | lo;
			return 0;
		}
	}

	return -EAGAIN;
}

/*
 * A NULL destination requests identification only, with no register writes.
 * Both supplies and the clock can be shared with a separate image sensor.
 * Only drop the references acquired for this sample.
 */
static int gc6153_sample(struct gc6153_data *data, int *val)
{
	int ret, err;

	ret = regulator_enable(data->avdd);
	if (ret)
		return ret;

	ret = clk_prepare_enable(data->xclk);
	if (ret)
		goto disable_avdd;

	usleep_range(1000, 1500);
	ret = regulator_enable(data->dovdd);
	if (ret)
		goto disable_clk;

	usleep_range(9000, 9500);
	ret = gpiod_set_value_cansleep(data->powerdown, 0);
	if (ret)
		goto power_down;

	usleep_range(5000, 5500);
	ret = gc6153_identify(data);
	if (!ret && val)
		ret = gc6153_measure(data, val);

	usleep_range(5000, 5500);
power_down:
	err = gpiod_set_value_cansleep(data->powerdown, 1);
	ret = ret ?: err;
	usleep_range(1000, 1500);
	err = regulator_disable(data->dovdd);
	ret = ret ?: err;
disable_clk:
	clk_disable_unprepare(data->xclk);
disable_avdd:
	err = regulator_disable(data->avdd);

	return ret ?: err;
}

static int gc6153_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan, int *val,
			   int *val2, long mask)
{
	struct gc6153_data *data = iio_priv(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	guard(mutex)(&data->lock);
	ret = gc6153_sample(data, val);

	return ret ?: IIO_VAL_INT;
}

static int gc6153_read_label(struct iio_dev *indio_dev,
			     const struct iio_chan_spec *chan, char *label)
{
	return sysfs_emit(label, "shutter\n");
}

static const struct iio_info gc6153_info = {
	.read_raw = gc6153_read_raw,
	.read_label = gc6153_read_label,
};

static const struct iio_chan_spec gc6153_channel = {
	.type = IIO_INTENSITY,
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
};

static int gc6153_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc6153_data *data;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	mutex_init(&data->lock);

	data->map = devm_regmap_init_i2c(client, &gc6153_regmap_config);
	if (IS_ERR(data->map))
		return dev_err_probe(dev, PTR_ERR(data->map), "failed to initialize regmap\n");

	data->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(data->xclk))
		return dev_err_probe(dev, PTR_ERR(data->xclk), "missing clock\n");
	if (clk_get_rate(data->xclk) != GC6153_XCLK_HZ)
		return dev_err_probe(dev, -EINVAL, "expected 24 MHz clock\n");

	data->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(data->avdd))
		return dev_err_probe(dev, PTR_ERR(data->avdd), "missing AVDD\n");

	data->dovdd = devm_regulator_get(dev, "dovdd");
	if (IS_ERR(data->dovdd))
		return dev_err_probe(dev, PTR_ERR(data->dovdd), "missing DOVDD\n");

	/* Pulse PDN low once before the first power-up. */
	data->powerdown = devm_gpiod_get(dev, "powerdown", GPIOD_OUT_LOW);
	if (IS_ERR(data->powerdown))
		return dev_err_probe(dev, PTR_ERR(data->powerdown), "missing PDN\n");
	usleep_range(5000, 5500);
	ret = gpiod_set_value_cansleep(data->powerdown, 1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert PDN\n");
	usleep_range(10000, 10500);

	ret = gc6153_sample(data, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to identify GC6153\n");

	indio_dev->name = "gc6153";
	indio_dev->info = &gc6153_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = &gc6153_channel;
	indio_dev->num_channels = 1;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id gc6153_of_match[] = {
	{ .compatible = "galaxycore,gc6153" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc6153_of_match);

static struct i2c_driver gc6153_driver = {
	.driver = {
		.name = "gc6153",
		.of_match_table = gc6153_of_match,
	},
	.probe = gc6153_probe,
};
module_i2c_driver(gc6153_driver);

MODULE_DESCRIPTION("GalaxyCore GC6153 auxiliary camera exposure sensor");
MODULE_LICENSE("GPL");

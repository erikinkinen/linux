// SPDX-License-Identifier: GPL-2.0-only
/* Samsung S5K3P9 four-lane CSI-2 image sensor. */

#include <linux/clk.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5K3P9_CHIP_ID			0x3109
#define S5K3P9_FW_NAME			"samsung/s5k3p9-3109.bin"
#define S5K3P9_FW_SIZE			4692
#define S5K3P9_FW_CRC			0x19dfa328
#define S5K3P9_DVDD_UV			1000000
#define S5K3P9_XCLK			24000000

#define S5K3P9_FRAME_COUNT		0x0005
#define S5K3P9_MODE_SELECT		CCI_REG16(0x0100)
#define S5K3P9_EXPOSURE			CCI_REG16(0x0202)
#define S5K3P9_ANALOGUE_GAIN		CCI_REG16(0x0204)
#define S5K3P9_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5K3P9_TEST_PATTERN		CCI_REG16(0x0600)
#define S5K3P9_PAGE			CCI_REG16(0x6028)
#define S5K3P9_OFFSET			CCI_REG16(0x602a)
#define S5K3P9_DATA			CCI_REG16(0x6f12)

/* Full array with 2x2 binning. The sensor itself sends the outer margins. */
#define S5K3P9_WIDTH			2328
#define S5K3P9_HEIGHT			1752
#define S5K3P9_CODE			MEDIA_BUS_FMT_SGRBG10_1X10
#define S5K3P9_HTS			5088
#define S5K3P9_VTS			3668
#define S5K3P9_VTS_MAX			7336
#define S5K3P9_MARGIN			5
#define S5K3P9_PIXEL_RATE		560000000

/* Output PLL = 24 MHz / 4 * 100. Each lane transfers 1.2 Gbit/s DDR. */
static const s64 s5k3p9_link_freqs[] = { 600000000 };
static const char * const s5k3p9_test_patterns[] = { "Disabled", "Colour bars" };

struct s5k3p9 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct kref ref;
	bool disconnected;
	struct regmap *map;
	struct clk *xclk;
	struct regulator *avdd;
	struct regulator *dovdd;
	struct regulator *dvdd;
	struct gpio_desc *reset;
	struct gpio_desc *powerdown;
};

/*
 * S5K3P9 settings for 24 MHz from the MT6763 Android sensor driver.
 * The initial RAM download to 0x2000:0x3f4c is loaded separately.
 */
static const struct cci_reg_sequence s5k3p9_init[] = {
	{ S5K3P9_PAGE, 0x2000 },
	{ S5K3P9_OFFSET, 0x16f0 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_OFFSET, 0x16f2 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_OFFSET, 0x16fa },
	{ S5K3P9_DATA, 0x0029 },
	{ S5K3P9_OFFSET, 0x16fc },
	{ S5K3P9_DATA, 0x0029 },
	{ S5K3P9_OFFSET, 0x1708 },
	{ S5K3P9_DATA, 0x0029 },
	{ S5K3P9_OFFSET, 0x170a },
	{ S5K3P9_DATA, 0x0029 },
	{ S5K3P9_OFFSET, 0x1712 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_OFFSET, 0x1714 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_OFFSET, 0x1716 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_OFFSET, 0x1722 },
	{ S5K3P9_DATA, 0x152a },
	{ S5K3P9_OFFSET, 0x1724 },
	{ S5K3P9_DATA, 0x152a },
	{ S5K3P9_OFFSET, 0x172c },
	{ S5K3P9_DATA, 0x002a },
	{ S5K3P9_OFFSET, 0x172e },
	{ S5K3P9_DATA, 0x002a },
	{ S5K3P9_OFFSET, 0x1736 },
	{ S5K3P9_DATA, 0x1500 },
	{ S5K3P9_OFFSET, 0x1738 },
	{ S5K3P9_DATA, 0x1500 },
	{ S5K3P9_OFFSET, 0x1740 },
	{ S5K3P9_DATA, 0x152a },
	{ S5K3P9_OFFSET, 0x1742 },
	{ S5K3P9_DATA, 0x152a },
	{ S5K3P9_OFFSET, 0x16be },
	{ S5K3P9_DATA, 0x1515 },
	{ S5K3P9_DATA, 0x1515 },
	{ S5K3P9_OFFSET, 0x16c8 },
	{ S5K3P9_DATA, 0x0029 },
	{ S5K3P9_DATA, 0x0029 },
	{ S5K3P9_OFFSET, 0x16d6 },
	{ S5K3P9_DATA, 0x0015 },
	{ S5K3P9_DATA, 0x0015 },
	{ S5K3P9_DATA, 0x16e0 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_DATA, 0x2929 },
	{ S5K3P9_OFFSET, 0x19b8 },
	{ S5K3P9_DATA, 0x0100 },
	{ S5K3P9_OFFSET, 0x51a4 },
	{ S5K3P9_DATA, 0x2f04 },
	{ S5K3P9_DATA, 0x010f },
	{ S5K3P9_OFFSET, 0x2224 },
	{ S5K3P9_DATA, 0x0100 },
	{ S5K3P9_OFFSET, 0x0df8 },
	{ S5K3P9_DATA, 0x1001 },
	{ S5K3P9_OFFSET, 0x1eda },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_OFFSET, 0x16a0 },
	{ S5K3P9_DATA, 0x3d09 },
	{ S5K3P9_OFFSET, 0x10a8 },
	{ S5K3P9_DATA, 0x000e },
	{ S5K3P9_OFFSET, 0x1198 },
	{ S5K3P9_DATA, 0x002b },
	{ S5K3P9_OFFSET, 0x1758 },
	{ S5K3P9_DATA, 0x0020 },
	{ S5K3P9_OFFSET, 0x1002 },
	{ S5K3P9_DATA, 0x0001 },
	{ S5K3P9_OFFSET, 0x0f70 },
	{ S5K3P9_DATA, 0x0100 },
	{ S5K3P9_DATA, 0x002f },
	{ S5K3P9_OFFSET, 0x0f76 },
	{ S5K3P9_DATA, 0x0030 },
	{ S5K3P9_OFFSET, 0x0f7a },
	{ S5K3P9_DATA, 0x000b },
	{ S5K3P9_DATA, 0x0009 },
	{ S5K3P9_DATA, 0xf46e },
	{ S5K3P9_PAGE, 0x4000 },
	{ CCI_REG16(0x0fea), 0x1440 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xf44a), 0x0006 },
	{ CCI_REG16(0xf456), 0x0008 },
	{ CCI_REG16(0xf46a), 0xbfa0 },
	{ S5K3P9_MODE_SELECT, 0x0000 },
};

static const struct cci_reg_sequence s5k3p9_binned[] = {
	{ S5K3P9_PAGE, 0x4000 },
	{ CCI_REG16(0x6214), 0x7970 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ S5K3P9_PAGE, 0x2000 },
	{ S5K3P9_OFFSET, 0x0ed6 },
	{ S5K3P9_DATA, 0x0000 },
	{ S5K3P9_OFFSET, 0x1cf0 },
	{ S5K3P9_DATA, 0x0200 },
	{ S5K3P9_OFFSET, 0x0e58 },
	{ S5K3P9_DATA, 0x0023 },
	{ S5K3P9_OFFSET, 0x1694 },
	{ S5K3P9_DATA, 0x1f0f },
	{ S5K3P9_OFFSET, 0x16aa },
	{ S5K3P9_DATA, 0x009d },
	{ S5K3P9_DATA, 0x000f },
	{ S5K3P9_OFFSET, 0x1098 },
	{ S5K3P9_DATA, 0x0012 },
	{ S5K3P9_OFFSET, 0x2690 },
	{ S5K3P9_DATA, 0x0100 },
	{ S5K3P9_DATA, 0x0000 },
	{ S5K3P9_OFFSET, 0x16a8 },
	{ S5K3P9_DATA, 0x38c0 },
	{ S5K3P9_OFFSET, 0x108c },
	{ S5K3P9_DATA, 0x0002 },
	{ S5K3P9_OFFSET, 0x10cc },
	{ S5K3P9_DATA, 0x0001 },
	{ S5K3P9_OFFSET, 0x10d0 },
	{ S5K3P9_DATA, 0x000f },
	{ S5K3P9_OFFSET, 0x0f50 },
	{ S5K3P9_DATA, 0x0200 },
	{ S5K3P9_PAGE, 0x4000 },
	/* Full array, 2x2 summation. */
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x122f },
	{ CCI_REG16(0x034a), 0x0daf },
	{ CCI_REG16(0x034c), S5K3P9_WIDTH },
	{ CCI_REG16(0x034e), S5K3P9_HEIGHT },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0380), 0x0002 },
	{ CCI_REG16(0x0382), 0x0002 },
	{ CCI_REG16(0x0384), 0x0002 },
	{ CCI_REG16(0x0386), 0x0002 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0400), 0x1010 },
	/* CSI-2 and PLL setup. */
	{ CCI_REG16(0x0114), 0x0300 },
	{ CCI_REG16(0x0110), 0x1002 },
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0007 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00f5 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x0310), 0x0064 },
	{ CCI_REG16(0x0312), 0x0000 },
	/* Frame timing and integration. */
	{ S5K3P9_FRAME_LENGTH, S5K3P9_VTS },
	{ CCI_REG16(0x0342), S5K3P9_HTS },
	{ S5K3P9_EXPOSURE, 0x0100 },
	{ CCI_REG16(0x0200), 0x0100 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0d00), 0x0000 },
	{ CCI_REG16(0x0d02), 0x0001 },
};

static inline struct s5k3p9 *to_s5k3p9(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k3p9, sd);
}

static int s5k3p9_power_on(struct device *dev)
{
	struct s5k3p9 *sensor = to_s5k3p9(dev_get_drvdata(dev));
	int ret;

	/* Another camera may have voted for DVDD before enabling it. */
	ret = regulator_set_voltage(sensor->dvdd, S5K3P9_DVDD_UV, S5K3P9_DVDD_UV);
	if (ret) {
		if (ret == -EINVAL &&
		    regulator_is_supported_voltage(sensor->dvdd, S5K3P9_DVDD_UV,
						   S5K3P9_DVDD_UV) > 0)
			return -EBUSY;
		return ret;
	}

	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto release_dvdd;

	usleep_range(1000, 1500);
	ret = regulator_enable(sensor->avdd);
	if (ret)
		goto disable_clk;

	usleep_range(1000, 1500);
	ret = regulator_enable(sensor->dovdd);
	if (ret)
		goto disable_avdd;

	usleep_range(1000, 1500);
	ret = regulator_enable(sensor->dvdd);
	if (ret)
		goto disable_dovdd;

	usleep_range(1000, 1500);
	ret = regulator_get_voltage(sensor->dvdd);
	if (ret != S5K3P9_DVDD_UV) {
		if (ret >= 0)
			ret = -ERANGE;
		goto disable_dvdd;
	}

	ret = gpiod_set_value_cansleep(sensor->powerdown, 0);
	if (ret)
		goto disable_dvdd;

	usleep_range(1000, 1500);
	ret = gpiod_set_value_cansleep(sensor->reset, 0);
	if (ret)
		goto power_down;

	usleep_range(5000, 5500);
	return 0;

power_down:
	gpiod_set_value_cansleep(sensor->powerdown, 1);
	usleep_range(1000, 1500);
disable_dvdd:
	regulator_disable(sensor->dvdd);
	usleep_range(1000, 1500);
disable_dovdd:
	regulator_disable(sensor->dovdd);
	usleep_range(1000, 1500);
disable_avdd:
	regulator_disable(sensor->avdd);
disable_clk:
	clk_disable_unprepare(sensor->xclk);
release_dvdd:
	regulator_set_voltage(sensor->dvdd, 0, INT_MAX);
	return ret;
}

static int s5k3p9_power_off(struct device *dev)
{
	struct s5k3p9 *sensor = to_s5k3p9(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(sensor->powerdown, 1);
	usleep_range(1000, 1500);
	regulator_disable(sensor->dvdd);
	usleep_range(1000, 1500);
	regulator_disable(sensor->dovdd);
	usleep_range(1000, 1500);
	regulator_disable(sensor->avdd);
	clk_disable_unprepare(sensor->xclk);

	return regulator_set_voltage(sensor->dvdd, 0, INT_MAX);
}

static int s5k3p9_set_vblank(struct s5k3p9 *sensor, int vblank)
{
	struct v4l2_ctrl *exp = sensor->exposure;
	struct device *dev = sensor->sd.dev;
	int vts = S5K3P9_HEIGHT + vblank;
	int limit = vts - S5K3P9_MARGIN;
	int ret;

	/* Shorten integration before reducing the frame period. */
	if (exp->cur.val > limit) {
		ret = __v4l2_ctrl_s_ctrl(exp, limit);
		if (ret)
			return ret;
	}

	if (pm_runtime_get_if_in_use(dev) > 0) {
		ret = cci_write(sensor->map, S5K3P9_FRAME_LENGTH, vts, NULL);
		pm_runtime_put(dev);
		if (ret)
			return ret;
	}

	return __v4l2_ctrl_modify_range(exp, exp->minimum, limit, exp->step,
					exp->default_value);
}

static int s5k3p9_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3p9 *sensor = container_of(ctrl->handler, struct s5k3p9, ctrls);
	struct device *dev = sensor->sd.dev;
	int ret;

	if (sensor->disconnected)
		return -ENODEV;

	if (ctrl->id == V4L2_CID_VBLANK)
		return s5k3p9_set_vblank(sensor, ctrl->val);

	if (pm_runtime_get_if_in_use(dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->map, S5K3P9_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->map, S5K3P9_ANALOGUE_GAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->map, S5K3P9_TEST_PATTERN, ctrl->val ? 2 : 0, NULL);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3p9_ctrl_ops = {
	.s_ctrl = s5k3p9_set_ctrl,
};

static int s5k3p9_init_controls(struct s5k3p9 *sensor)
{
	const struct v4l2_ctrl_ops *ops = &s5k3p9_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	const int hblank = S5K3P9_HTS - S5K3P9_WIDTH;
	const int vblank = S5K3P9_VTS - S5K3P9_HEIGHT;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 9);
	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      s5k3p9_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, S5K3P9_PIXEL_RATE,
			  S5K3P9_PIXEL_RATE, 1, S5K3P9_PIXEL_RATE);
	ctrl = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK, hblank, hblank, 1, hblank);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK, vblank,
					   S5K3P9_VTS_MAX - S5K3P9_HEIGHT, 1, vblank);
	sensor->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE, 4,
					     S5K3P9_VTS - S5K3P9_MARGIN, 1, 0x100);

	/* The gain register encodes multiples of 1/32 from 1x to 16x. */
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN, 32, 512, 1, 32);
	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3p9_test_patterns) - 1, 0, 0,
				     s5k3p9_test_patterns);
	if (hdl->error)
		return hdl->error;

	sensor->sd.ctrl_handler = hdl;
	sensor->sd.state_lock = hdl->lock;

	return v4l2_ctrl_new_fwnode_properties(hdl, NULL, &props);
}

static int s5k3p9_standby(struct regmap *map)
{
	unsigned int frame;
	int ret;

	ret = cci_write(map, S5K3P9_MODE_SELECT, 0, NULL);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(map, S5K3P9_FRAME_COUNT, frame,
					frame == 0xff, 5000, 200000);
}

static int s5k3p9_configure(struct s5k3p9 *sensor, const struct firmware *fw)
{
	struct regmap *map = sensor->map;
	unsigned int i;
	int ret = 0;

	cci_write(map, S5K3P9_PAGE, 0x4000, &ret);
	cci_write(map, CCI_REG16(0x6010), 0x0001, &ret);
	if (ret)
		return ret;

	usleep_range(3000, 3500);
	cci_write(map, CCI_REG16(0x6214), 0x7970, &ret);
	cci_write(map, CCI_REG16(0x6218), 0x7150, &ret);
	cci_write(map, S5K3P9_PAGE, 0x2000, &ret);
	cci_write(map, S5K3P9_OFFSET, 0x3f4c, &ret);
	if (ret)
		return ret;

	/* The indirect data port advances by one word per 16-bit write. */
	for (i = 0; i < fw->size; i += 2) {
		ret = cci_write(map, S5K3P9_DATA, get_unaligned_be16(fw->data + i), NULL);
		if (ret)
			return ret;
	}

	ret = cci_multi_reg_write(map, s5k3p9_init, ARRAY_SIZE(s5k3p9_init), NULL);
	if (ret)
		return ret;

	ret = s5k3p9_standby(map);
	if (ret)
		return ret;

	return cci_multi_reg_write(map, s5k3p9_binned, ARRAY_SIZE(s5k3p9_binned), NULL);
}

static int s5k3p9_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3p9 *sensor = to_s5k3p9(sd);
	const struct firmware *fw;
	int ret;

	/* Check the revision-specific patch before claiming the shared rail. */
	ret = request_firmware(&fw, S5K3P9_FW_NAME, sd->dev);
	if (ret)
		return ret;

	if (fw->size != S5K3P9_FW_SIZE ||
	    ~crc32_le(~0, fw->data, fw->size) != S5K3P9_FW_CRC) {
		dev_err(sd->dev, "invalid S5K3P9 firmware\n");
		ret = -EINVAL;
		goto release_fw;
	}

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret < 0)
		goto release_fw;

	ret = s5k3p9_configure(sensor, fw);
	if (ret)
		goto suspend;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto suspend;

	/* 0x0100 starts the stream, 0x0101 selects normal orientation. */
	ret = cci_write(sensor->map, S5K3P9_MODE_SELECT, 0x0100, NULL);
	if (!ret)
		goto release_fw;

suspend:
	pm_runtime_put_sync_suspend(sd->dev);
release_fw:
	release_firmware(fw);
	return ret;
}

static int s5k3p9_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3p9 *sensor = to_s5k3p9(sd);
	int ret;

	ret = s5k3p9_standby(sensor->map);
	if (ret)
		dev_warn(sd->dev, "standby failed (%d), forcing reset\n", ret);

	/* Power off even if the last I2C transfer failed. */
	ret = pm_runtime_put_sync_suspend(sd->dev);
	if (ret < 0)
		dev_warn(sd->dev, "failed to suspend sensor: %d\n", ret);

	return 0;
}

static int s5k3p9_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	*v4l2_subdev_state_get_format(state, 0) = (struct v4l2_mbus_framefmt) {
		.width = S5K3P9_WIDTH,
		.height = S5K3P9_HEIGHT,
		.code = S5K3P9_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};

	return 0;
}

static int s5k3p9_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = S5K3P9_CODE;
	return 0;
}

static int s5k3p9_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != S5K3P9_CODE)
		return -EINVAL;

	fse->min_width = S5K3P9_WIDTH;
	fse->max_width = S5K3P9_WIDTH;
	fse->min_height = S5K3P9_HEIGHT;
	fse->max_height = S5K3P9_HEIGHT;
	return 0;
}

static int s5k3p9_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	return v4l2_subdev_get_fmt(sd, state, fmt);
}

static int s5k3p9_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = (struct v4l2_rect) {
			.width = S5K3P9_WIDTH * 2,
			.height = S5K3P9_HEIGHT * 2,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k3p9_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct s5k3p9 *sensor = to_s5k3p9(sd);

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	fi->interval.numerator = S5K3P9_HTS * (S5K3P9_HEIGHT + sensor->vblank->cur.val);
	fi->interval.denominator = S5K3P9_PIXEL_RATE;
	return 0;
}

static const struct v4l2_subdev_video_ops s5k3p9_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3p9_pad_ops = {
	.enum_mbus_code = s5k3p9_enum_mbus_code,
	.enum_frame_size = s5k3p9_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3p9_set_fmt,
	.get_selection = s5k3p9_get_selection,
	.get_frame_interval = s5k3p9_get_frame_interval,
	.enable_streams = s5k3p9_enable_streams,
	.disable_streams = s5k3p9_disable_streams,
};

static const struct v4l2_subdev_ops s5k3p9_ops = {
	.video = &s5k3p9_video_ops,
	.pad = &s5k3p9_pad_ops,
};

static void s5k3p9_free(struct kref *ref)
{
	struct s5k3p9 *sensor = container_of(ref, struct s5k3p9, ref);

	v4l2_subdev_cleanup(&sensor->sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	kfree(sensor);
}

static void s5k3p9_put(void *data)
{
	struct s5k3p9 *sensor = data;

	kref_put(&sensor->ref, s5k3p9_free);
}

static int s5k3p9_registered(struct v4l2_subdev *sd)
{
	struct s5k3p9 *sensor = to_s5k3p9(sd);

	/* The previous bridge may have left an open subdevice descriptor. */
	if (kref_read(&sensor->ref) != 1)
		return -EBUSY;

	kref_get(&sensor->ref);
	return 0;
}

static void s5k3p9_release(struct v4l2_subdev *sd)
{
	s5k3p9_put(to_s5k3p9(sd));
}

static const struct v4l2_subdev_internal_ops s5k3p9_internal_ops = {
	.registered = s5k3p9_registered,
	.release = s5k3p9_release,
	.init_state = s5k3p9_init_state,
};

static int s5k3p9_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	unsigned long frequencies;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "missing CSI-2 endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "invalid endpoint\n");

	if (bus.bus.mipi_csi2.num_data_lanes != 4 ||
	    bus.bus.mipi_csi2.flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK)
		ret = dev_err_probe(dev, -EINVAL, "need four lanes and a continuous clock\n");
	else
		ret = v4l2_link_freq_to_bitmap(dev, bus.link_frequencies,
					       bus.nr_of_link_frequencies, s5k3p9_link_freqs,
					       ARRAY_SIZE(s5k3p9_link_freqs), &frequencies);

	v4l2_fwnode_endpoint_free(&bus);
	return ret;
}

static int s5k3p9_identify(struct s5k3p9 *sensor)
{
	u64 high, low;
	int ret = 0;

	cci_read(sensor->map, CCI_REG8(0x0000), &high, &ret);
	cci_read(sensor->map, CCI_REG8(0x0001), &low, &ret);
	if (ret)
		return ret;

	if ((high << 8 | low) != S5K3P9_CHIP_ID)
		return dev_err_probe(sensor->sd.dev, -ENODEV, "unexpected chip ID %#llx\n",
				     high << 8 | low);

	return 0;
}

static int s5k3p9_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3p9 *sensor;
	int ret, err;

	ret = s5k3p9_check_endpoint(dev);
	if (ret)
		return ret;

	sensor = kzalloc_obj(*sensor);
	if (!sensor)
		return -ENOMEM;

	kref_init(&sensor->ref);
	ret = devm_add_action_or_reset(dev, s5k3p9_put, sensor);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k3p9_ops);
	sensor->sd.internal_ops = &s5k3p9_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	sensor->map = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->map))
		return dev_err_probe(dev, PTR_ERR(sensor->map), "CCI init failed\n");

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk), "missing clock\n");
	if (clk_get_rate(sensor->xclk) != S5K3P9_XCLK)
		return dev_err_probe(dev, -EINVAL, "need a 24 MHz clock\n");

	sensor->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(sensor->avdd))
		return dev_err_probe(dev, PTR_ERR(sensor->avdd), "missing AVDD\n");
	sensor->dovdd = devm_regulator_get(dev, "dovdd");
	if (IS_ERR(sensor->dovdd))
		return dev_err_probe(dev, PTR_ERR(sensor->dovdd), "missing DOVDD\n");
	sensor->dvdd = devm_regulator_get(dev, "dvdd");
	if (IS_ERR(sensor->dvdd))
		return dev_err_probe(dev, PTR_ERR(sensor->dvdd), "missing DVDD\n");

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "missing reset GPIO\n");
	sensor->powerdown = devm_gpiod_get(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->powerdown))
		return dev_err_probe(dev, PTR_ERR(sensor->powerdown), "missing standby GPIO\n");

	ret = s5k3p9_init_controls(sensor);
	if (ret)
		return ret;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		return ret;

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		/* A different camera may be probing on the same core rail. */
		if (ret == -EBUSY)
			ret = -EPROBE_DEFER;
		dev_err_probe(dev, ret, "failed to power sensor\n");
		goto disable_pm;
	}

	ret = s5k3p9_identify(sensor);
	err = pm_runtime_put_sync_suspend(dev);
	if (!ret && err < 0)
		ret = err;
	if (ret)
		goto disable_pm;

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (!ret)
		return 0;

disable_pm:
	pm_runtime_disable(dev);
	return ret;
}

static void s5k3p9_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3p9 *sensor = to_s5k3p9(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	mutex_lock(sensor->ctrls.lock);
	sensor->disconnected = true;
	mutex_unlock(sensor->ctrls.lock);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		s5k3p9_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k3p9_pm_ops, s5k3p9_power_off, s5k3p9_power_on, NULL);

static const struct of_device_id s5k3p9_of_match[] = {
	{ .compatible = "samsung,s5k3p9" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3p9_of_match);

static struct i2c_driver s5k3p9_driver = {
	.driver = {
		.name = "s5k3p9",
		.of_match_table = s5k3p9_of_match,
		.pm = pm_ptr(&s5k3p9_pm_ops),
	},
	.probe = s5k3p9_probe,
	.remove = s5k3p9_remove,
};
module_i2c_driver(s5k3p9_driver);

MODULE_FIRMWARE(S5K3P9_FW_NAME);
MODULE_DESCRIPTION("Samsung S5K3P9 image sensor");
MODULE_LICENSE("GPL");

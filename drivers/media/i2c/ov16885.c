// SPDX-License-Identifier: GPL-2.0-only
/* OmniVision OV16885 four-lane CSI-2 image sensor. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define OV16885_XCLK		24000000
#define OV16885_WIDTH		2304
#define OV16885_HEIGHT		1728
#define OV16885_VTS		3808
/* Keep the binned mode at 15 fps or faster, with even frame lengths. */
#define OV16885_VTS_MAX		7618
#define OV16885_MARGIN		12
#define OV16885_CODE		MEDIA_BUS_FMT_SGRBG10_1X10

/* Two pixels per 160 MHz timing tick, or four per 80 MHz at full size. */
#define OV16885_PIXEL_RATE	320000000
#define OV16885_LINE_LENGTH	(1400 * 2)

#define OV16885_STREAM		CCI_REG8(0x0100)
#define OV16885_RESET		CCI_REG8(0x0103)
#define OV16885_CHIP_ID		0x016885
#define OV16885_REG_ID		0x300a
#define OV16885_EXPOSURE	CCI_REG24(0x3500)
#define OV16885_FRAME_LENGTH	CCI_REG16(0x380e)
#define OV16885_GAIN		CCI_REG16(0x3508)
#define OV16885_SHORT_GAIN	CCI_REG16(0x350c)
#define OV16885_ISP_CTRL	CCI_REG8(0x5000)
#define OV16885_TEST_PATTERN	CCI_REG8(0x5081)

#define OV16885_CAL_MAGIC	0x010b00ff
#define OV16885_CAL_AF_VALID	BIT(1)
#define OV16885_CAL_AF_OFFSET	0x11

static const s64 ov16885_link_freqs[] = { 384000000, 360000000, 480000000 };
static const char * const ov16885_test_patterns[] = { "Disabled", "Colour bars" };

struct ov16885_mode {
	u32 width;
	u32 height;
	u32 line_length;
	u32 vts;
	u32 vts_max;
	u32 link_freq_index;
	u8 isp_ctrl;
	struct v4l2_rect crop;
	const struct reg_sequence *regs;
	unsigned int num_regs;
};

struct ov16885 {
	struct ov16885_mode modes[ARRAY_SIZE(ov16885_link_freqs)];
	unsigned int num_modes;
	const struct ov16885_mode *mode;
	unsigned long frequencies;
	struct kref ref;
	bool disconnected;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct regmap *map;
	struct clk *xclk;
	struct regulator *avdd;
	struct regulator *dovdd;
	struct regulator *dvdd;
	struct gpio_desc *reset;
	struct gpio_desc *enable;
	__le16 focus_range[2];
};

/*
 * Register values from the OV16885 rear sensor in the MT6763 Android
 * kernel for a 24 MHz input clock. The two consecutive byte tables cover
 * 0x5900-0x59b5 and 0x59b8-0x5b60. Leave the two intervening bytes alone.
 */
static const struct reg_sequence ov16885_init[] = {
	{ 0x0102, 0x01 }, { 0x0300, 0xf3 }, { 0x0301, 0xa5 }, { 0x0302, 0x10 },
	{ 0x0304, 0x4b }, { 0x0314, 0x02 }, { 0x0316, 0xa0 }, { 0x0319, 0x00 },
	{ 0x031a, 0x01 }, { 0x031e, 0x09 }, { 0x0320, 0x0f }, { 0x300d, 0x11 },
	{ 0x3012, 0x41 }, { 0x3016, 0xf0 }, { 0x3018, 0xf0 }, { 0x3025, 0x03 },
	{ 0x3026, 0x10 }, { 0x3027, 0x08 }, { 0x301e, 0x98 }, { 0x3031, 0x88 },
	{ 0x3400, 0x00 }, { 0x3406, 0x08 }, { 0x3408, 0x03 }, { 0x3410, 0x00 },
	{ 0x3412, 0x00 }, { 0x3413, 0x00 }, { 0x3414, 0x00 }, { 0x3415, 0x00 },
	{ 0x3500, 0x00 }, { 0x3501, 0xec }, { 0x3502, 0x00 }, { 0x3503, 0x08 },
	{ 0x3505, 0x8c }, { 0x3507, 0x00 }, { 0x3508, 0x02 }, { 0x3509, 0x00 },
	{ 0x350c, 0x02 }, { 0x350d, 0x00 }, { 0x3510, 0x00 }, { 0x3511, 0xec },
	{ 0x3512, 0x00 }, { 0x3600, 0x00 }, { 0x3601, 0x00 }, { 0x3602, 0x86 },
	{ 0x3608, 0xc7 }, { 0x3609, 0xd0 }, { 0x360a, 0xff }, { 0x360b, 0x6c },
	{ 0x360c, 0x00 }, { 0x3611, 0x00 }, { 0x3612, 0x00 }, { 0x3613, 0x8e },
	{ 0x3618, 0x00 }, { 0x3619, 0x90 }, { 0x361a, 0x00 }, { 0x361b, 0x01 },
	{ 0x361c, 0xc5 }, { 0x3620, 0x50 }, { 0x3621, 0x88 }, { 0x3622, 0x88 },
	{ 0x3623, 0x88 }, { 0x3624, 0x88 }, { 0x3625, 0x88 }, { 0x3626, 0x03 },
	{ 0x3627, 0x88 }, { 0x3628, 0x1c }, { 0x3629, 0x00 }, { 0x362a, 0x00 },
	{ 0x3632, 0x00 }, { 0x3633, 0x10 }, { 0x3634, 0x10 }, { 0x3635, 0x10 },
	{ 0x3636, 0x10 }, { 0x3637, 0x77 }, { 0x3638, 0x77 }, { 0x3639, 0x66 },
	{ 0x363a, 0x66 }, { 0x3652, 0x00 }, { 0x3653, 0x00 }, { 0x3654, 0x77 },
	{ 0x3655, 0x77 }, { 0x3656, 0x77 }, { 0x3657, 0x77 }, { 0x3658, 0x00 },
	{ 0x3659, 0x84 }, { 0x365a, 0x81 }, { 0x365b, 0x8e }, { 0x365c, 0x1c },
	{ 0x3660, 0x40 }, { 0x3661, 0x0c }, { 0x3662, 0x00 }, { 0x3663, 0x40 },
	{ 0x3664, 0x03 }, { 0x3666, 0xac }, { 0x3668, 0xf0 }, { 0x3669, 0x0e },
	{ 0x366a, 0x10 }, { 0x366b, 0x42 }, { 0x366c, 0x53 }, { 0x366d, 0x05 },
	{ 0x366e, 0x05 }, { 0x3674, 0x00 }, { 0x3675, 0x03 }, { 0x3680, 0x00 },
	{ 0x3681, 0x33 }, { 0x3682, 0x33 }, { 0x3683, 0x33 }, { 0x368a, 0x04 },
	{ 0x368b, 0x04 }, { 0x368c, 0x04 }, { 0x368d, 0x04 }, { 0x368e, 0x04 },
	{ 0x368f, 0x04 }, { 0x3694, 0x10 }, { 0x3696, 0x30 }, { 0x3698, 0x30 },
	{ 0x3699, 0x00 }, { 0x369a, 0x44 }, { 0x369c, 0x28 }, { 0x369e, 0x28 },
	{ 0x36a0, 0x28 }, { 0x36a2, 0x30 }, { 0x36a4, 0x3b }, { 0x36a5, 0x00 },
	{ 0x36a6, 0x43 }, { 0x36a7, 0x00 }, { 0x36a8, 0x48 }, { 0x36a9, 0x00 },
	{ 0x36aa, 0x48 }, { 0x36ab, 0x00 }, { 0x36ac, 0x48 }, { 0x36c1, 0x33 },
	{ 0x36c3, 0x33 }, { 0x36ca, 0x04 }, { 0x36cb, 0x04 }, { 0x36cc, 0x04 },
	{ 0x36cd, 0x04 }, { 0x36ce, 0x04 }, { 0x36cf, 0x04 }, { 0x3700, 0x13 },
	{ 0x3701, 0x0e }, { 0x3702, 0x12 }, { 0x3704, 0x0e }, { 0x3706, 0x23 },
	{ 0x3708, 0x17 }, { 0x3709, 0x30 }, { 0x370b, 0x63 }, { 0x3713, 0x00 },
	{ 0x3714, 0x64 }, { 0x371d, 0x10 }, { 0x371f, 0x05 }, { 0x3726, 0x20 },
	{ 0x3727, 0x27 }, { 0x373b, 0x06 }, { 0x373d, 0x07 }, { 0x374f, 0x0d },
	{ 0x3754, 0x88 }, { 0x375a, 0x08 }, { 0x3764, 0x12 }, { 0x3765, 0x0b },
	{ 0x3767, 0x0c }, { 0x3768, 0x18 }, { 0x3769, 0x08 }, { 0x376a, 0x0c },
	{ 0x376b, 0x80 }, { 0x37a2, 0x04 }, { 0x37b1, 0x40 }, { 0x37d0, 0x06 },
	{ 0x37d9, 0x88 }, { 0x37f4, 0x00 }, { 0x37fc, 0x05 }, { 0x37fd, 0x00 },
	{ 0x37fe, 0x0b }, { 0x37ff, 0x00 }, { 0x3800, 0x00 }, { 0x3801, 0x20 },
	{ 0x3802, 0x00 }, { 0x3803, 0x18 }, { 0x3804, 0x12 }, { 0x3805, 0x3f },
	{ 0x3806, 0x0d }, { 0x3807, 0xb7 }, { 0x3808, 0x12 }, { 0x3809, 0x00 },
	{ 0x380a, 0x0d }, { 0x380b, 0x80 }, { 0x380c, 0x05 }, { 0x380d, 0x78 },
	{ 0x380e, 0x0e }, { 0x380f, 0xe0 }, { 0x3810, 0x00 }, { 0x3811, 0x10 },
	{ 0x3812, 0x00 }, { 0x3813, 0x10 }, { 0x3814, 0x11 }, { 0x3815, 0x11 },
	{ 0x3820, 0x44 }, { 0x3821, 0x00 }, { 0x382b, 0x08 }, { 0x3834, 0xf0 },
	{ 0x3836, 0x28 }, { 0x383d, 0x80 }, { 0x3841, 0x20 }, { 0x3883, 0x02 },
	{ 0x3886, 0x02 }, { 0x3889, 0x02 }, { 0x3891, 0x4f }, { 0x38a0, 0x04 },
	{ 0x38a1, 0x00 }, { 0x38a2, 0x04 }, { 0x38a3, 0x04 }, { 0x38b0, 0x02 },
	{ 0x38b1, 0x02 }, { 0x3b8e, 0x00 }, { 0x3d84, 0x80 }, { 0x3d85, 0x1b },
	{ 0x3d8c, 0x67 }, { 0x3d8d, 0xc0 }, { 0x3f00, 0xca }, { 0x3f03, 0x10 },
	{ 0x3f05, 0x66 }, { 0x4008, 0x00 }, { 0x4009, 0x02 }, { 0x400e, 0x00 },
	{ 0x4010, 0x28 }, { 0x4011, 0x01 }, { 0x4012, 0x6d }, { 0x4013, 0x28 },
	{ 0x4014, 0x10 }, { 0x4015, 0x02 }, { 0x4016, 0x25 }, { 0x4017, 0x00 },
	{ 0x4018, 0x0f }, { 0x4019, 0x00 }, { 0x401a, 0x40 }, { 0x4020, 0x04 },
	{ 0x4021, 0x00 }, { 0x4022, 0x04 }, { 0x4023, 0x00 }, { 0x4024, 0x04 },
	{ 0x4025, 0x00 }, { 0x4026, 0x04 }, { 0x4027, 0x00 }, { 0x4056, 0x05 },
	{ 0x4202, 0x00 }, { 0x4500, 0x80 }, { 0x4501, 0x05 }, { 0x4502, 0x80 },
	{ 0x4503, 0x31 }, { 0x450c, 0x05 }, { 0x450e, 0x16 }, { 0x450f, 0x90 },
	{ 0x4540, 0x99 }, { 0x4541, 0x1b }, { 0x4542, 0x18 }, { 0x4543, 0x1a },
	{ 0x4544, 0x1d }, { 0x4545, 0x1f }, { 0x4546, 0x1c }, { 0x4547, 0x1e },
	{ 0x4548, 0x09 }, { 0x4549, 0x0b }, { 0x454a, 0x08 }, { 0x454b, 0x0a },
	{ 0x454c, 0x0d }, { 0x454d, 0x0f }, { 0x454e, 0x0c }, { 0x454f, 0x0e },
	{ 0x4550, 0x09 }, { 0x4551, 0x0b }, { 0x4552, 0x08 }, { 0x4553, 0x0a },
	{ 0x4554, 0x0d }, { 0x4555, 0x0f }, { 0x4556, 0x0c }, { 0x4557, 0x0e },
	{ 0x4558, 0x19 }, { 0x4559, 0x1b }, { 0x455a, 0x18 }, { 0x455b, 0x1a },
	{ 0x455c, 0x1d }, { 0x455d, 0x1f }, { 0x455e, 0x1c }, { 0x455f, 0x1e },
	{ 0x4640, 0x01 }, { 0x4641, 0x04 }, { 0x4642, 0x02 }, { 0x4643, 0x00 },
	{ 0x4645, 0x03 }, { 0x4800, 0x00 }, { 0x4809, 0x2b }, { 0x480e, 0x02 },
	{ 0x4813, 0x90 }, { 0x4817, 0x00 }, { 0x4837, 0x0b }, { 0x484b, 0x01 },
	{ 0x4850, 0x7c }, { 0x4852, 0x03 }, { 0x4853, 0x12 }, { 0x4856, 0x58 },
	{ 0x4857, 0x02 }, { 0x4d00, 0x04 }, { 0x4d01, 0x5a }, { 0x4d02, 0xb3 },
	{ 0x4d03, 0xf1 }, { 0x4d04, 0xaa }, { 0x4d05, 0xc9 }, { 0x5080, 0x00 },
	{ 0x5084, 0x00 }, { 0x5085, 0x00 }, { 0x5086, 0x00 }, { 0x5087, 0x00 },
	{ 0x5000, 0x83 }, { 0x5001, 0x52 }, { 0x5002, 0x01 }, { 0x5004, 0x00 },
	{ 0x5020, 0x00 }, { 0x5021, 0x10 }, { 0x5022, 0x12 }, { 0x5023, 0x50 },
	{ 0x5024, 0x00 }, { 0x5025, 0x08 }, { 0x5026, 0x0d }, { 0x5027, 0xb8 },
	{ 0x5028, 0x00 }, { 0x5081, 0x00 }, { 0x5180, 0x03 }, { 0x5181, 0xb0 },
	{ 0x5184, 0x03 }, { 0x5185, 0x07 }, { 0x518c, 0x01 }, { 0x518d, 0x01 },
	{ 0x518e, 0x01 }, { 0x518f, 0x01 }, { 0x5190, 0x00 }, { 0x5191, 0x00 },
	{ 0x5192, 0x12 }, { 0x5193, 0x5f }, { 0x5194, 0x00 }, { 0x5195, 0x00 },
	{ 0x5200, 0xbf }, { 0x5201, 0xf3 }, { 0x5202, 0x09 }, { 0x5203, 0x1b },
	{ 0x5204, 0xe0 }, { 0x5205, 0x10 }, { 0x5206, 0x3f }, { 0x5207, 0x3c },
	{ 0x5208, 0x24 }, { 0x5209, 0x0f }, { 0x520a, 0x43 }, { 0x520b, 0x3b },
	{ 0x520c, 0x33 }, { 0x520d, 0x33 }, { 0x520e, 0x63 }, { 0x5210, 0x06 },
	{ 0x5211, 0x03 }, { 0x5212, 0x08 }, { 0x5213, 0x08 }, { 0x5217, 0x04 },
	{ 0x5218, 0x02 }, { 0x5219, 0x01 }, { 0x521a, 0x04 }, { 0x521b, 0x02 },
	{ 0x521c, 0x01 }, { 0x5297, 0x04 }, { 0x5298, 0x02 }, { 0x5299, 0x01 },
	{ 0x529a, 0x04 }, { 0x529b, 0x02 }, { 0x529c, 0x01 }, { 0x5404, 0x00 },
	{ 0x5405, 0x00 }, { 0x5406, 0x01 }, { 0x5407, 0xe1 }, { 0x5408, 0x01 },
	{ 0x5409, 0x41 }, { 0x5410, 0x02 }, { 0x5413, 0xa0 }, { 0x5820, 0x18 },
	{ 0x5821, 0x08 }, { 0x5822, 0x08 }, { 0x5823, 0x18 }, { 0x5824, 0x18 },
	{ 0x5825, 0x08 }, { 0x5826, 0x08 }, { 0x5827, 0x18 }, { 0x582c, 0x08 },
	{ 0x582d, 0x18 }, { 0x582e, 0x00 }, { 0x582f, 0x00 }, { 0x5830, 0x08 },
	{ 0x5831, 0x18 }, { 0x5836, 0x08 }, { 0x5837, 0x18 }, { 0x5838, 0x00 },
	{ 0x5839, 0x00 }, { 0x583a, 0x08 }, { 0x583b, 0x18 }, { 0x583c, 0x55 },
	{ 0x583e, 0x03 }, { 0x5860, 0x02 }, { 0x58a1, 0x04 }, { 0x58a2, 0x00 },
	{ 0x58a3, 0x00 }, { 0x58a4, 0x02 }, { 0x58a5, 0x00 }, { 0x58a6, 0x02 },
	{ 0x58a7, 0x00 }, { 0x58a8, 0x00 }, { 0x58a9, 0x00 }, { 0x58aa, 0x00 },
	{ 0x58ab, 0x00 }, { 0x58ac, 0x14 }, { 0x58ad, 0x60 }, { 0x58ae, 0x0f },
	{ 0x58af, 0x50 }, { 0x58c4, 0x12 }, { 0x58c5, 0x60 }, { 0x58c6, 0x0d },
	{ 0x58c7, 0xd0 },
};

static const u8 ov16885_table_5900[] = {
	[0 ... 44] = 0x3e,
	[45 ... 179] = 0x40,
	[180] = 0x01,
	[181] = 0x02,
};

static const u8 ov16885_table_59b8[] = {
	0x00, 0x7c, 0x00, 0xa8, 0x12, 0x60, 0x0d, 0xd0, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x10, 0x12, 0x50, 0x00, 0x08, 0x0d, 0xb8, 0x01, 0x00, 0x01, 0x00,
	0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x20,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x20, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x20, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x0c, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00,
	0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x0c, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x08, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00,
	0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x08, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00,
};

static const struct reg_sequence ov16885_2304x1728[] = {
	{ 0x0301, 0xa5 }, { 0x0304, 0x28 }, { 0x0316, 0xa0 }, { 0x3501, 0xec },
	{ 0x3511, 0xec }, { 0x3600, 0x40 }, { 0x3602, 0x82 }, { 0x3621, 0x66 },
	{ 0x366c, 0x03 }, { 0x3701, 0x14 }, { 0x3709, 0x38 }, { 0x3726, 0x21 },
	{ 0x3800, 0x00 }, { 0x3801, 0x20 }, { 0x3802, 0x00 }, { 0x3803, 0x18 },
	{ 0x3804, 0x12 }, { 0x3805, 0x3f }, { 0x3806, 0x0d }, { 0x3807, 0xb7 },
	{ 0x3808, 0x09 }, { 0x3809, 0x00 }, { 0x380a, 0x06 }, { 0x380b, 0xc0 },
	{ 0x380c, 0x05 }, { 0x380d, 0x78 }, { 0x380e, 0x0e }, { 0x380f, 0xe0 },
	{ 0x3811, 0x08 }, { 0x3813, 0x08 }, { 0x3815, 0x31 }, { 0x3820, 0x45 },
	{ 0x382b, 0x08 }, { 0x3834, 0xf4 }, { 0x3f03, 0x1a }, { 0x3f05, 0x67 },
	{ 0x4013, 0x14 }, { 0x4014, 0x08 }, { 0x4016, 0x11 }, { 0x4018, 0x07 },
	{ 0x4500, 0xc5 }, { 0x4501, 0x01 }, { 0x4503, 0x31 }, { 0x4837, 0x14 },
	{ 0x5000, 0xa1 }, { 0x5001, 0x46 }, { 0x57ff, 0x90 }, { 0x583e, 0x05 },
};

static const struct reg_sequence ov16885_4608x3456[] = {
	{ 0x0301, 0xe5 }, { 0x0304, 0x4b }, { 0x0316, 0x50 }, { 0x3501, 0xec },
	{ 0x3511, 0xec }, { 0x3600, 0x00 }, { 0x3602, 0x86 }, { 0x3621, 0x88 },
	{ 0x366c, 0x53 }, { 0x3701, 0x0e }, { 0x3709, 0x30 }, { 0x3726, 0x20 },
	{ 0x3800, 0x00 }, { 0x3801, 0x20 }, { 0x3802, 0x00 }, { 0x3803, 0x18 },
	{ 0x3804, 0x12 }, { 0x3805, 0x3f }, { 0x3806, 0x0d }, { 0x3807, 0xb7 },
	{ 0x3808, 0x12 }, { 0x3809, 0x00 }, { 0x380a, 0x0d }, { 0x380b, 0x80 },
	{ 0x380c, 0x05 }, { 0x380d, 0x78 }, { 0x380e, 0x0e }, { 0x380f, 0xe0 },
	{ 0x3811, 0x10 }, { 0x3813, 0x10 }, { 0x3815, 0x11 }, { 0x3820, 0x44 },
	{ 0x382b, 0x08 }, { 0x3834, 0xf0 }, { 0x3f03, 0x10 }, { 0x3f05, 0x66 },
	{ 0x4013, 0x28 }, { 0x4014, 0x10 }, { 0x4016, 0x25 }, { 0x4018, 0x0f },
	{ 0x4500, 0x80 }, { 0x4501, 0x05 }, { 0x4503, 0x31 }, { 0x4837, 0x16 },
	{ 0x5000, 0x83 }, { 0x5001, 0x52 }, { 0x57ff, 0x90 }, { 0x583e, 0x03 },
};

static const struct reg_sequence ov16885_1920x1080[] = {
	{ 0x0301, 0xa5 }, { 0x0304, 0x32 }, { 0x0316, 0xa0 }, { 0x3501, 0x4f },
	{ 0x3511, 0x4f }, { 0x3600, 0x00 }, { 0x3602, 0x82 }, { 0x3621, 0x88 },
	{ 0x366c, 0x03 }, { 0x3701, 0x0e }, { 0x3709, 0x30 }, { 0x3726, 0x21 },
	{ 0x3800, 0x01 }, { 0x3801, 0xa8 }, { 0x3802, 0x02 }, { 0x3803, 0xa8 },
	{ 0x3804, 0x10 }, { 0x3805, 0xb7 }, { 0x3806, 0x0b }, { 0x3807, 0x27 },
	{ 0x3808, 0x07 }, { 0x3809, 0x80 }, { 0x380a, 0x04 }, { 0x380b, 0x38 },
	{ 0x380c, 0x04 }, { 0x380d, 0x10 }, { 0x380e, 0x05 }, { 0x380f, 0x02 },
	{ 0x3811, 0x04 }, { 0x3813, 0x04 }, { 0x3815, 0x31 }, { 0x3820, 0x45 },
	{ 0x3834, 0xf0 }, { 0x3f03, 0x10 }, { 0x3f05, 0x28 }, { 0x4013, 0x14 },
	{ 0x4014, 0x08 }, { 0x4016, 0x11 }, { 0x4018, 0x07 }, { 0x4500, 0xc0 },
	{ 0x4501, 0x01 }, { 0x4503, 0x23 }, { 0x4837, 0x12 }, { 0x5000, 0xa9 },
	{ 0x5001, 0x46 }, { 0x583e, 0x05 },
};

/*
 * The same 4608 x 3456 active area supplies binned preview and stills.
 * Crops are expressed in native array coordinates, before binning.
 */
static const struct ov16885_mode ov16885_modes[] = {
	{
		.width = OV16885_WIDTH,
		.height = OV16885_HEIGHT,
		.line_length = OV16885_LINE_LENGTH,
		.vts = OV16885_VTS,
		.vts_max = OV16885_VTS_MAX,
		.link_freq_index = 0,
		.isp_ctrl = 0xa1,
		.crop = { 48, 40, 4608, 3456 },
		.regs = ov16885_2304x1728,
		.num_regs = ARRAY_SIZE(ov16885_2304x1728),
	}, {
		.width = 4608,
		.height = 3456,
		.line_length = 1400 * 4,
		.vts = OV16885_VTS,
		.vts_max = OV16885_VTS,
		.link_freq_index = 1,
		.isp_ctrl = 0x83,
		.crop = { 48, 40, 4608, 3456 },
		.regs = ov16885_4608x3456,
		.num_regs = ARRAY_SIZE(ov16885_4608x3456),
	}, {
		.width = 1920,
		.height = 1080,
		.line_length = 1040 * 2,
		/* Limit the high-speed crop to 15-30 fps before stream-on. */
		.vts = 1282 * 4,
		.vts_max = 1282 * 8,
		.link_freq_index = 2,
		.isp_ctrl = 0xa9,
		.crop = { 432, 688, 3840, 2160 },
		.regs = ov16885_1920x1080,
		.num_regs = ARRAY_SIZE(ov16885_1920x1080),
	},
};

static inline struct ov16885 *to_ov16885(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov16885, sd);
}

static int ov16885_power_on(struct device *dev)
{
	struct ov16885 *sensor = to_ov16885(dev_get_drvdata(dev));
	int ret;

	/* A lower-voltage camera may have voted for VCAMD before enabling it. */
	ret = regulator_set_voltage(sensor->dvdd, 1200000, 1200000);
	if (ret) {
		if (ret == -EINVAL &&
		    regulator_is_supported_voltage(sensor->dvdd, 1200000, 1200000) > 0)
			return -EBUSY;
		return ret;
	}

	ret = regulator_enable(sensor->avdd);
	if (ret)
		goto release_voltage;

	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto disable_avdd;

	usleep_range(1000, 1500);
	ret = regulator_enable(sensor->dovdd);
	if (ret)
		goto disable_clk;

	/* The module's enable input switches the local analog rail. */
	usleep_range(1000, 1500);
	ret = gpiod_set_value_cansleep(sensor->enable, 1);
	if (ret)
		goto disable_dovdd;

	usleep_range(5000, 5500);
	ret = regulator_enable(sensor->dvdd);
	if (ret)
		goto clear_enable;

	usleep_range(2000, 2500);
	ret = gpiod_set_value_cansleep(sensor->reset, 0);
	if (ret)
		goto disable_dvdd;

	usleep_range(5000, 5500);
	return 0;

disable_dvdd:
	regulator_disable(sensor->dvdd);
clear_enable:
	gpiod_set_value_cansleep(sensor->enable, 0);
disable_dovdd:
	regulator_disable(sensor->dovdd);
disable_clk:
	clk_disable_unprepare(sensor->xclk);
disable_avdd:
	regulator_disable(sensor->avdd);
release_voltage:
	regulator_set_voltage(sensor->dvdd, 0, INT_MAX);
	return ret;
}

static int ov16885_power_off(struct device *dev)
{
	struct ov16885 *sensor = to_ov16885(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(5000, 5500);
	regulator_disable(sensor->dvdd);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(sensor->enable, 0);
	usleep_range(1000, 1500);
	regulator_disable(sensor->dovdd);
	clk_disable_unprepare(sensor->xclk);
	regulator_disable(sensor->avdd);

	return regulator_set_voltage(sensor->dvdd, 0, INT_MAX);
}

static int ov16885_set_vblank(struct ov16885 *sensor, int vblank)
{
	struct v4l2_ctrl *exp = sensor->exposure;
	struct device *dev = sensor->sd.dev;
	int vts = sensor->mode->height + vblank;
	int limit = vts - OV16885_MARGIN;
	int ret;

	/* Shorten the shutter before shortening the frame, even when cached. */
	if (exp->cur.val > limit) {
		ret = __v4l2_ctrl_s_ctrl(exp, limit);
		if (ret)
			return ret;
	}

	if (pm_runtime_get_if_in_use(dev) > 0) {
		ret = cci_write(sensor->map, OV16885_FRAME_LENGTH, vts, NULL);
		pm_runtime_put(dev);
		if (ret)
			return ret;
	}

	/* Do not allow longer exposures if the new frame length was rejected. */
	return __v4l2_ctrl_modify_range(exp, exp->minimum, limit, exp->step,
					exp->default_value);
}

static int ov16885_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov16885 *sensor = container_of(ctrl->handler, struct ov16885, ctrls);
	struct device *dev = sensor->sd.dev;
	int ret = 0;

	if (sensor->disconnected)
		return -ENODEV;
	if (ctrl->id == V4L2_CID_VBLANK)
		return ov16885_set_vblank(sensor, ctrl->val);

	if (pm_runtime_get_if_in_use(dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->map, OV16885_EXPOSURE, ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->map, OV16885_GAIN, ctrl->val, &ret);
		cci_write(sensor->map, OV16885_SHORT_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		/* Restore the mode's ISP settings when leaving colour bars. */
		cci_write(sensor->map, OV16885_TEST_PATTERN, ctrl->val, &ret);
		cci_write(sensor->map, OV16885_ISP_CTRL,
			  sensor->mode->isp_ctrl & (ctrl->val ? 0xa1 : 0xff), &ret);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops ov16885_ctrl_ops = {
	.s_ctrl = ov16885_set_ctrl,
};

static int ov16885_init_controls(struct ov16885 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	const struct v4l2_ctrl_ops *ops = &ov16885_ctrl_ops;
	const struct ov16885_mode *mode = sensor->mode;
	int hblank = mode->line_length - mode->width;
	int vblank = mode->vts - mode->height;
	struct v4l2_fwnode_device_properties props;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 9);
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(ov16885_link_freqs) - 1,
						   mode->link_freq_index, ov16885_link_freqs);
	if (sensor->link_freq) {
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
		sensor->link_freq->menu_skip_mask = ~sensor->frequencies;
	}

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, OV16885_PIXEL_RATE,
			  OV16885_PIXEL_RATE, 1, OV16885_PIXEL_RATE);
	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK, vblank,
					   mode->vts_max - mode->height, 2, vblank);

	/* Shutter must span an even number of lines and leave 12 lines for readout. */
	sensor->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE, 8,
					     mode->vts - OV16885_MARGIN, 2, 0xec0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN, 0x80, 0x7c0, 1, 0x200);
	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov16885_test_patterns) - 1, 0, 0,
				     ov16885_test_patterns);
	if (hdl->error)
		return hdl->error;

	sensor->sd.ctrl_handler = hdl;
	sensor->sd.state_lock = hdl->lock;
	return v4l2_ctrl_new_fwnode_properties(hdl, NULL, &props);
}

static int ov16885_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov16885 *sensor = to_ov16885(sd);
	struct regmap *map = sensor->map;
	unsigned int i;
	int ret;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(map, OV16885_RESET, 1, NULL);
	if (ret)
		goto put_pm;
	usleep_range(5000, 5500);

	ret = regmap_multi_reg_write(map, ov16885_init, ARRAY_SIZE(ov16885_init));
	if (ret)
		goto put_pm;

	for (i = 0; i < ARRAY_SIZE(ov16885_table_5900); i++)
		cci_write(map, CCI_REG8(0x5900 + i), ov16885_table_5900[i], &ret);
	for (i = 0; i < ARRAY_SIZE(ov16885_table_59b8); i++)
		cci_write(map, CCI_REG8(0x59b8 + i), ov16885_table_59b8[i], &ret);
	if (ret)
		goto put_pm;

	ret = regmap_multi_reg_write(map, sensor->mode->regs, sensor->mode->num_regs);
	if (ret)
		goto put_pm;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto put_pm;

	ret = cci_write(map, OV16885_STREAM, 1, NULL);
	if (!ret)
		return 0;
put_pm:
	pm_runtime_put_sync_suspend(sd->dev);
	return ret;
}

static int ov16885_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov16885 *sensor = to_ov16885(sd);
	int ret;

	ret = cci_write(sensor->map, OV16885_STREAM, 0, NULL);
	/* Power down even on an I2C error, before the next sensor starts. */
	pm_runtime_put_sync_suspend(sd->dev);
	if (ret)
		dev_warn(sd->dev, "stream stop failed (%d), powered off\n", ret);

	return 0;
}

static void ov16885_set_state(struct v4l2_subdev_state *state,
			      const struct ov16885_mode *mode)
{
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);

	*fmt = (struct v4l2_mbus_framefmt) {
		.width = mode->width,
		.height = mode->height,
		.code = OV16885_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;
}

static int ov16885_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	ov16885_set_state(state, &to_ov16885(sd)->modes[0]);
	return 0;
}

static int ov16885_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = OV16885_CODE;
	return 0;
}

static int ov16885_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	struct ov16885 *sensor = to_ov16885(sd);
	const struct ov16885_mode *mode;

	if (fse->index >= sensor->num_modes || fse->code != OV16885_CODE)
		return -EINVAL;

	mode = &sensor->modes[fse->index];
	fse->min_width = mode->width;
	fse->max_width = mode->width;
	fse->min_height = mode->height;
	fse->max_height = mode->height;

	return 0;
}

static int ov16885_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	struct ov16885 *sensor = to_ov16885(sd);
	const struct ov16885_mode *mode;
	u32 hblank, vblank;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    (media_entity_is_streaming(&sd->entity) || v4l2_subdev_is_streaming(sd)))
		return -EBUSY;

	mode = v4l2_find_nearest_size(sensor->modes, sensor->num_modes, width, height,
				      fmt->format.width, fmt->format.height);
	ov16885_set_state(state, mode);
	fmt->format = *v4l2_subdev_state_get_format(state, 0);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || mode == sensor->mode)
		return 0;

	sensor->mode = mode;
	hblank = mode->line_length - mode->width;
	vblank = mode->vts - mode->height;

	ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_modify_range(sensor->vblank, vblank, mode->vts_max - mode->height,
				       2, vblank);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	if (ret)
		return ret;

	/* The same blanking value may produce different frame lengths. */
	return __v4l2_ctrl_modify_range(sensor->exposure, 8, mode->vts - OV16885_MARGIN,
					2, 0xec0);
}

static int ov16885_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect) { 0, 0, 4704, 3536 };
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = ov16885_modes[0].crop;
		return 0;
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov16885_get_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval *fi)
{
	struct ov16885 *sensor = to_ov16885(sd);
	const struct ov16885_mode *mode = sensor->mode;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	fi->interval.numerator = mode->line_length * (mode->height + sensor->vblank->cur.val);
	fi->interval.denominator = OV16885_PIXEL_RATE;
	return 0;
}

static const struct v4l2_subdev_video_ops ov16885_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov16885_pad_ops = {
	.enum_mbus_code = ov16885_enum_mbus_code,
	.enum_frame_size = ov16885_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov16885_set_fmt,
	.get_selection = ov16885_get_selection,
	.get_frame_interval = ov16885_get_frame_interval,
	.enable_streams = ov16885_enable_streams,
	.disable_streams = ov16885_disable_streams,
};

static const struct v4l2_subdev_ops ov16885_ops = {
	.video = &ov16885_video_ops,
	.pad = &ov16885_pad_ops,
};

static void ov16885_free(struct kref *ref)
{
	struct ov16885 *sensor = container_of(ref, struct ov16885, ref);

	v4l2_subdev_cleanup(&sensor->sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);
	kfree(sensor);
}

static void ov16885_put(void *data)
{
	struct ov16885 *sensor = data;

	kref_put(&sensor->ref, ov16885_free);
}

static int ov16885_registered(struct v4l2_subdev *sd)
{
	struct ov16885 *sensor = to_ov16885(sd);

	/* An old subdev node can still be open after bridge removal. */
	if (kref_read(&sensor->ref) != 1)
		return -EBUSY;

	kref_get(&sensor->ref);
	return 0;
}

static void ov16885_release(struct v4l2_subdev *sd)
{
	ov16885_put(to_ov16885(sd));
}

static const struct v4l2_subdev_internal_ops ov16885_internal_ops = {
	.registered = ov16885_registered,
	.release = ov16885_release,
	.init_state = ov16885_init_state,
};

static int ov16885_check_endpoint(struct device *dev, struct ov16885 *sensor)
{
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	unsigned int i;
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
					       bus.nr_of_link_frequencies, ov16885_link_freqs,
					       ARRAY_SIZE(ov16885_link_freqs),
					       &sensor->frequencies);

	v4l2_fwnode_endpoint_free(&bus);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(ov16885_modes); i++)
		if (sensor->frequencies & BIT(ov16885_modes[i].link_freq_index))
			sensor->modes[sensor->num_modes++] = ov16885_modes[i];
	sensor->mode = &sensor->modes[0];
	return 0;
}

static int ov16885_identify(struct ov16885 *sensor)
{
	u32 id = 0;
	u64 byte;
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = cci_read(sensor->map, CCI_REG8(OV16885_REG_ID + i), &byte, NULL);
		if (ret)
			return ret;
		id = (id << 8) | byte;
	}
	if (id != OV16885_CHIP_ID)
		return dev_err_probe(sensor->sd.dev, -ENODEV, "unexpected chip ID %#x\n", id);

	return 0;
}

static int ov16885_eeprom_read(struct i2c_client *eeprom, u16 offset,
			       void *data, u16 length)
{
	__be16 addr = cpu_to_be16(offset);
	struct i2c_msg msgs[] = {
		{ .addr = eeprom->addr, .buf = (u8 *)&addr, .len = sizeof(addr) },
		{ .addr = eeprom->addr, .flags = I2C_M_RD, .buf = data, .len = length },
	};
	int ret;

	ret = i2c_transfer(eeprom->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

/* Access the EEPROM only while the whole module is powered at probe. */
static int ov16885_read_focus_range(struct i2c_client *eeprom,
				    struct ov16885 *sensor)
{
	__le32 magic;
	u8 flags;
	int ret;

	ret = ov16885_eeprom_read(eeprom, 1, &magic, sizeof(magic));
	if (ret)
		return ret;
	if (le32_to_cpu(magic) != OV16885_CAL_MAGIC)
		return -ENODATA;

	ret = ov16885_eeprom_read(eeprom, 8, &flags, sizeof(flags));
	if (ret)
		return ret;
	if (!(flags & OV16885_CAL_AF_VALID))
		return -ENODATA;

	return ov16885_eeprom_read(eeprom, OV16885_CAL_AF_OFFSET,
				   sensor->focus_range, sizeof(sensor->focus_range));
}

static int ov16885_nvmem_read(void *priv, unsigned int offset, void *val, size_t count)
{
	const size_t size = sizeof_field(struct ov16885, focus_range);

	if (offset < OV16885_CAL_AF_OFFSET || count > size ||
	    offset - OV16885_CAL_AF_OFFSET > size - count)
		return -EINVAL;
	if (!priv)
		return -ENODATA;

	memcpy(val, priv + (offset - OV16885_CAL_AF_OFFSET), count);
	return 0;
}

static int ov16885_register_calibration(struct i2c_client *client,
					struct ov16885 *sensor)
{
	static const struct nvmem_keepout private_data[] = {
		{ .start = 0, .end = OV16885_CAL_AF_OFFSET },
	};
	struct device *dev = &client->dev;
	struct nvmem_config config = {
		.dev = dev,
		.type = NVMEM_TYPE_EEPROM,
		.read_only = true,
		.root_only = true,
		.reg_read = ov16885_nvmem_read,
		.keepout = private_data,
		.nkeepout = ARRAY_SIZE(private_data),
		.size = OV16885_CAL_AF_OFFSET + sizeof(sensor->focus_range),
	};
	struct nvmem_device *nvmem;
	struct i2c_client *eeprom;
	u32 addr;
	int ret;

	if (!IS_ENABLED(CONFIG_NVMEM) ||
	    !of_device_is_compatible(dev->of_node, "volla,ov16885"))
		return 0;

	if (of_property_match_string(dev->of_node, "reg-names", "calibration") != 1 ||
	    of_property_read_u32_index(dev->of_node, "reg", 1, &addr) ||
	    addr < 0x50 || addr > 0x57)
		return -EINVAL;

	eeprom = devm_i2c_new_dummy_device(dev, client->adapter, addr);
	if (IS_ERR(eeprom))
		return dev_err_probe(dev, PTR_ERR(eeprom), "cannot reserve calibration address\n");

	/* Register the cell even on failure so the lens can use its defaults. */
	ret = ov16885_read_focus_range(eeprom, sensor);
	if (ret)
		dev_warn(dev, "focus calibration unavailable: %d\n", ret);
	else
		config.priv = sensor->focus_range;

	nvmem = devm_nvmem_register(dev, &config);
	return PTR_ERR_OR_ZERO(nvmem);
}

static int ov16885_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov16885 *sensor;
	int ret;

	sensor = kzalloc_obj(*sensor);
	if (!sensor)
		return -ENOMEM;

	kref_init(&sensor->ref);
	ret = devm_add_action_or_reset(dev, ov16885_put, sensor);
	if (ret)
		return ret;

	ret = ov16885_check_endpoint(dev, sensor);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&sensor->sd, client, &ov16885_ops);
	sensor->sd.internal_ops = &ov16885_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	sensor->map = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->map))
		return dev_err_probe(dev, PTR_ERR(sensor->map), "CCI init failed\n");

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk), "missing clock\n");
	if (clk_get_rate(sensor->xclk) != OV16885_XCLK)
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
	sensor->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->enable))
		return dev_err_probe(dev, PTR_ERR(sensor->enable), "invalid enable GPIO\n");

	ret = ov16885_power_on(dev);
	if (ret == -EBUSY)
		return -EPROBE_DEFER;
	if (ret)
		return dev_err_probe(dev, ret, "failed to power sensor\n");

	ret = ov16885_identify(sensor);
	if (ret)
		goto power_off;

	ret = ov16885_register_calibration(client, sensor);
	if (ret)
		goto power_off;

	ret = ov16885_init_controls(sensor);
	if (ret)
		goto power_off;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto power_off;

	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto power_off;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto disable_pm;

	pm_runtime_put_sync_suspend(dev);
	return 0;

disable_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
power_off:
	ov16885_power_off(dev);
	return ret;
}

static void ov16885_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov16885 *sensor = to_ov16885(sd);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	mutex_lock(sensor->ctrls.lock);
	sensor->disconnected = true;
	mutex_unlock(sensor->ctrls.lock);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		ov16885_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov16885_pm_ops, ov16885_power_off, ov16885_power_on, NULL);

static const struct of_device_id ov16885_of_match[] = {
	{ .compatible = "ovti,ov16885" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov16885_of_match);

static struct i2c_driver ov16885_driver = {
	.driver = {
		.name = "ov16885",
		.of_match_table = ov16885_of_match,
		.pm = pm_ptr(&ov16885_pm_ops),
	},
	.probe = ov16885_probe,
	.remove = ov16885_remove,
};
module_i2c_driver(ov16885_driver);

MODULE_AUTHOR("Erik Inkinen <erik.inkinen@erikinkinen.fi>");
MODULE_DESCRIPTION("OmniVision OV16885 16-megapixel image sensor");
MODULE_LICENSE("GPL");

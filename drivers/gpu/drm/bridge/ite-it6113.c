// SPDX-License-Identifier: GPL-2.0-only
/*
 * ITE IT6113 dual-link DSI bridge controller.
 * Bridge register programming adapted from Volla's Android kernel,
 * Copyright (C) 2015 MediaTek Inc.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_graph.h>
#include <linux/printk.h>
#include <linux/slab.h>

#include <drm/bridge/ite-it6113.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

#define DEVICE_NAME "it6113"
#define MIPITX_ADDR 0x56
#define MIPIRX_ADDR 0x5e
#define OUTPUT_AS_RX_INPUT_MODE 0
#define SYNC_PULSE 1
#define DCS_TABLE_SIZE ARRAY_SIZE(dcs_table)
#define LP_CMD_FIFO_SIZE 32
#define ENABLE_MIPI_TX_PATTERN_GENERATOR 0
#define ENABLE_MIPI_TX_EXTERNAL_MCLK 0
#define ENABLE_MIPI_TX_OUTPUT_CLOCK_CONTINUOUS 0
#define MIPI_TX_PATTERN_GENERATOR_FORMAT 0x0f
#define MIPI_TX_PATTERN_GENERATOR_BASE 0xff
#define MIPI_TX_PATTERN_GENERATOR_V_INC 0xff
#define MIPI_TX_PATTERN_GENERATOR_H_INC 0xff
#define MIPI_TX_PATTERN_GENERATOR_COLOR_DEPTH 0x0e
#define EnMBPM 1
#define MPVidType RGB_24b
#define MPLaneSwap 0
#define MPPNSwap 0
#define SkipStg 4
#define HSSetNum 3
#define Reg4laneMode 0
#define InvRxMCLK 1
#define InvTxMCLK 0
#define IT6113_DBG(...) no_printk(__VA_ARGS__)
#define ITE_DEBUG_DRIVER(...) no_printk(__VA_ARGS__)
struct mipi_display_mode {
	int m_hdisplay;
	int m_hfront_porch;
	int m_hsync_width;
	int m_hback_porch;
	int m_htotal;
	int m_vdisplay;
	int m_vfront_porch;
	int m_vsync_width;
	int m_vback_porch;
	int m_vtotal;
};

struct it6113 {
	char enable_mipi_rx_bypass_mode;
	char enable_mipi_rx_lane_swap;
	char enable_mipi_rx_pn_swap;
	char enable_mipi_4_lane_mode;
	char mipi_rx_video_type;
	char enable_mipi_rx_mclk_inverse;
	char enable_mipi_tx_mclk_inverse;
	char mipi_rx_skip_stg;
	char mipi_rx_hs_set_number;
	u8 enable_mipi_tx_output_clock_continuous;
	u8 enable_mipi_tx_h_enter_lps;
	u8 enable_mipi_tx_external_mclk;
	u8 enable_mipi_tx_pattern_generator;
	int mipi_tx_h_lps_time;
	int mipi_tx_v_lps_time;
	u8 mipi_tx_lp_11_time;
	u8 mipi_tx_hs_prepare;
	u8 mipi_tx_lpx_num;
	u8 mipi_tx_pattern_generator_color_depth;
	u8 mipi_tx_pattern_generator_format;
	u8 mipi_tx_pattern_generator_v_inc;
	u8 mipi_tx_pattern_generator_h_inc;
	u8 mipi_tx_pattern_generator_base;
	struct mipi_display_mode mipi_rx_display_mode;
	u8 revision;
	/* kHz */
	int mipi_rx_rclk;
	/* kHz */
	int mipi_rx_mclk;
};

enum MIPI_VIDEO_TYPE {
	RGB_24b = 0x3E,
	RGB_30b = 0x0D,
	RGB_36b = 0x1D,
	RGB_18b = 0x1E,
	RGB_18b_L = 0x2E,
	YCBCR_16b = 0x2C,
	YCBCR_20b = 0x0C,
	YCBCR_24b = 0x1C,
};

enum dcs_cmd_name {
	ENTER_SLEEP_MODE,
	SET_DISPLAY_OFF,
	EXIT_SLEEP_MODE,
	SET_DISPLAY_ON,
	GET_DISPLAY_MODE,
	LONG_WRITE_CMD,
	DELAY,
};

enum mipi_lp_cmd_type {
	LP_CMD_LPDT = 0x87,
	LP_CMD_BTA = 0xFF,
};

enum mipi_packet_size {
	SHORT_PACKET,
	LONG_PACKET,
	UNKNOWN_PACKET,
};

struct mipi_packet_size_data_id_map {
	u8 data_id;
	enum mipi_packet_size packet_size;
};

struct mipi_packet_size_data_id_map packet_size_data_id_map[] = {
	{0x05, SHORT_PACKET},/* dcs short write without parameter */
	{0x15, SHORT_PACKET},/* dcs short write with one parameter */
	{0x23, SHORT_PACKET},/* generic short write, 2 parameters */
	{0x29, LONG_PACKET},/* generic long write */
	{0x39, LONG_PACKET}, /* dcs long write */
};

/*
 * for dcs short packet word_count_l and word_count_h are transfer data[0] and data[1]
 * for dcs long packet word_count_l and word_count_h are word count low byte and high byte
 */

struct mipi_packet {
	u8 data_id;
	u8 word_count_l;
	u8 word_count_h;
	u8 ecc;
};

struct dcs_setting_entry {
	enum dcs_cmd_name cmd_name;
	enum mipi_lp_cmd_type cmd;
	u8 data_id;
	u8 count;
	u8 para_list[LP_CMD_FIFO_SIZE];
};

static struct dcs_setting_entry dcs_table[] = {
	{ENTER_SLEEP_MODE, LP_CMD_LPDT, 0x05, 2, {0x10, 0x00}},
	{SET_DISPLAY_OFF, LP_CMD_LPDT, 0x05, 2, {0x28, 0x00}},
	{EXIT_SLEEP_MODE, LP_CMD_LPDT, 0x05, 2, {0x11, 0x00}},
	{SET_DISPLAY_ON, LP_CMD_LPDT, 0x05, 2, {0x29, 0x00}},
	{GET_DISPLAY_MODE, LP_CMD_LPDT, 0x06, 2, {0x0D, 0x00}},/* checksum: 0x1A */
	/* to add other commands here */
};

static struct i2c_client *it6113_mipirx;
static int it6113_read(u8 dev_addr, u8 reg, u8 *data, u16 data_len)
{
	int ret = 0;
	struct i2c_msg msgs[] = {
		{
		 .addr = dev_addr,
		 .flags = 0,
		 .len = 1,
		 .buf = &reg,
		},
		{
		 .addr = dev_addr,
		 .flags = I2C_M_RD,
		 .len = data_len,
		 .buf = data,
		}
	};

	ret = i2c_transfer(it6113_mipirx->adapter, msgs, 2);

	if (ret == 2)
		return 0;
	if (ret < 0)
		return ret;
	else
		return -EIO;
}

static int it6113_i2c_read_byte(u8 dev_addr, u8 reg, u8 *data)
{
	return it6113_read(dev_addr, reg, data, sizeof(*data));
}

static int it6113_write_bytes(u8 dev_addr, const u8 *data, u16 data_len)
{
	int ret;
	struct i2c_msg msg;

	msg.addr = dev_addr;
	msg.flags = 0;
	msg.len = data_len;
	msg.buf = (u8 *)data;

	ret = i2c_transfer(it6113_mipirx->adapter, &msg, 1);
	if (ret == 1)
		return 0;
	if (ret < 0)
		return ret;
	else
		return -EIO;
}

static int it6113_i2c_write_byte(u8 dev_addr, u8 reg, u8 data)
{
	u8 buf[] = { reg, data };

	return it6113_write_bytes(dev_addr, buf, sizeof(buf));
}

/****************************************************************************
 *******************ITE IT6113 driver Start**********************************
 ****************************************************************************/

static int it6113_mipi_tx_write(char offset, char data)
{
	return it6113_i2c_write_byte(MIPITX_ADDR, offset, data);
}

static int it6113_mipi_tx_read(char offset)
{
	u8 data;
	int ret;

	ret = it6113_i2c_read_byte(MIPITX_ADDR, offset, &data);
	if (ret)
		return ret;

	return data;
}

static int it6113_mipi_tx_set_bits(char offset, char mask, char data)
{
	int temp;

	temp = it6113_mipi_tx_read(offset);
	if (temp < 0)
		return temp;
	temp = (temp & ((~mask) & 0xFF)) + (mask & data);

	return it6113_mipi_tx_write(offset, temp);
}

static int it6113_mipi_rx_write(char offset, char data)
{
	return it6113_i2c_write_byte(MIPIRX_ADDR, offset, data);
}

static int it6113_mipi_rx_read(char offset)
{
	u8 data;
	int ret;

	ret = it6113_i2c_read_byte(MIPIRX_ADDR, offset, &data);
	if (ret)
		return ret;

	return data;
}

static int it6113_mipi_rx_set_bits(char offset, char mask, char data)
{
	int temp;

	temp = it6113_mipi_rx_read(offset);
	if (temp < 0)
		return temp;

	temp = (temp & ((~mask) & 0xFF)) + (mask & data);
	return it6113_mipi_rx_write(offset, temp);
}

static void mipi_tx_reset(struct it6113 *it6113)
{
	it6113_mipi_tx_set_bits(0x05, 0x06, 0x06);
	it6113_mipi_tx_set_bits(0x05, 0x06, 0x00);
}

static inline void mipi_tx_disable_ppi(struct it6113 *it6113)
{
	it6113_mipi_tx_set_bits(0x06, 0x04, 0x04);
}

static inline void mipi_tx_enable_ppi(struct it6113 *it6113)
{
	it6113_mipi_tx_set_bits(0x06, 0x04, 0x00);
}

static void mipi_polling_state(struct it6113 *it6113)
{
	int i, reg0e, reg0d, times = 10;

	for (i = 0; i < times; i++) {
		reg0e = it6113_mipi_tx_read(0x0E);
		reg0d = it6113_mipi_rx_read(0x0D);
		ITE_DEBUG_DRIVER("\n\rpolling tx state reg0x0E;0x%02x, rx state reg0x0D:0x%02x",
				 reg0e, reg0d);

		if ((reg0e & 0x27) != 0x00) {
			mipi_tx_reset(it6113);
		} else {
			mipi_tx_enable_ppi(it6113);
			return;
		}

		mdelay(2);
	}
	mipi_tx_enable_ppi(it6113);
}

static void it6113_calc_rclk(struct it6113 *it6113)
{
	int rddata, i, sum, retry = 1;

	sum = 0;
	for (i = 0; i < retry; i++) {
		/* enable rclk 100ms counter */
		it6113_mipi_rx_set_bits(0x94, 0x80, 0x80);
		mdelay(100);
		it6113_mipi_rx_set_bits(0x94, 0x80, 0x00);

		rddata = it6113_mipi_rx_read(0x95);
		rddata += (it6113_mipi_rx_read(0x96) << 8);
		rddata += (it6113_mipi_rx_read(0x97) << 16);

		sum += rddata;
	}
	sum /= retry;

	it6113->mipi_rx_rclk = sum / 100;

	ITE_DEBUG_DRIVER("\n\rRCLK=%dMHz", it6113->mipi_rx_rclk / 1000);
}

static void it6113_calc_mclk(struct it6113 *it6113)
{
	int i, rddata, sum, retry = 1;

	sum = 0;
	for (i = 0; i < retry; i++) {
		it6113_mipi_rx_set_bits(0x9B, 0x80, 0x80);
		mdelay(2);
		it6113_mipi_rx_set_bits(0x9B, 0x80, 0x00);

		rddata = it6113_mipi_rx_read(0x9A);
		rddata = ((it6113_mipi_rx_read(0x9B) & 0x0F) << 8) + rddata;

		sum += rddata;
	}

	sum /= retry;

	if (!sum)
		return;
	it6113->mipi_rx_mclk = it6113->mipi_rx_rclk * 2048 / sum;
	ITE_DEBUG_DRIVER("\n\rMCLK = %dMHz", it6113->mipi_rx_mclk / 1000);
}

static int it6113_mipi_rx_read_word(unsigned int reg)
{
	int val_0, val_1;

	val_0 = it6113_mipi_rx_read(reg);

	if (val_0 < 0)
		return val_0;

	val_1 = it6113_mipi_rx_read(reg + 1);

	if (val_1 < 0)
		return val_1;

	return (val_1 << 8) | val_0;
}

static void mipi_tx_get_mrec_timing(struct it6113 *it6113)
{
	struct mipi_display_mode *display_mode = &it6113->mipi_rx_display_mode;
	int MHVR2nd, MVFP2nd;

	mdelay(15);
	display_mode->m_hsync_width = it6113_mipi_rx_read_word(0x52) & 0x3FFF;
	display_mode->m_hfront_porch = it6113_mipi_rx_read_word(0x50) & 0x3FFF;
	display_mode->m_hback_porch = it6113_mipi_rx_read_word(0x54) & 0x3FFF;
	display_mode->m_hdisplay = it6113_mipi_rx_read_word(0x56) & 0x3FFF;
	display_mode->m_htotal = display_mode->m_hfront_porch +
				display_mode->m_hsync_width +
				display_mode->m_hback_porch +
				display_mode->m_hdisplay;
	MHVR2nd = it6113_mipi_rx_read_word(0x58) & 0x3FFF;

	display_mode->m_vsync_width = it6113_mipi_rx_read_word(0x5C) & 0x1FFF;
	display_mode->m_vfront_porch = it6113_mipi_rx_read_word(0x5A) & 0x1FFF;
	display_mode->m_vback_porch = it6113_mipi_rx_read_word(0x5E) & 0x1FFF;
	display_mode->m_vdisplay = it6113_mipi_rx_read_word(0x60) & 0x1FFF;
	display_mode->m_vtotal = display_mode->m_vfront_porch +
				display_mode->m_vsync_width +
				display_mode->m_vback_porch +
				display_mode->m_vdisplay;
	MVFP2nd = it6113_mipi_rx_read_word(0x62) & 0x3FFF;

	ITE_DEBUG_DRIVER("\n\rm_hfront_porch    = %d", display_mode->m_hfront_porch);
	ITE_DEBUG_DRIVER("\n\rm_hsync_width    = %d", display_mode->m_hsync_width);
	ITE_DEBUG_DRIVER("\n\rm_hback_porch    = %d", display_mode->m_hback_porch);
	ITE_DEBUG_DRIVER("\n\rm_hdisplay   = %d", display_mode->m_hdisplay);
	ITE_DEBUG_DRIVER("\n\rm_htotal  = %d", display_mode->m_htotal);
	ITE_DEBUG_DRIVER("\n\rMHVR2nd = %d", MHVR2nd);

	ITE_DEBUG_DRIVER("\n\rm_vfront_porch    = %d", display_mode->m_vfront_porch);
	ITE_DEBUG_DRIVER("\n\rm_vsync_width    = %d", display_mode->m_vsync_width);
	ITE_DEBUG_DRIVER("\n\rm_vback_porch   = %d", display_mode->m_vback_porch);
	ITE_DEBUG_DRIVER("\n\rm_vdisplay   = %d", display_mode->m_vdisplay);
	ITE_DEBUG_DRIVER("\n\rm_vtotal = %d", display_mode->m_vtotal);
	ITE_DEBUG_DRIVER("\n\rMVFP2nd   = %d", MVFP2nd);
}

static void it6113_mipi_rx_init(struct it6113 *it6113)
{
	/* Enable MPRX interrupt */
	it6113_mipi_rx_write(0x09, 0xFF);
	it6113_mipi_rx_write(0x0A, 0xFF);
	it6113_mipi_rx_write(0x0B, 0x3F);
	it6113_mipi_rx_write(0x05, 0x03);
	it6113_mipi_rx_write(0x05, 0x00);

	/* Setup INT Pin: Active Low */
	it6113_mipi_rx_set_bits(0x0C, 0x0F,
				(it6113->enable_mipi_rx_lane_swap << 3) |
				(it6113->enable_mipi_rx_pn_swap << 2) | 0x03);
	it6113_mipi_rx_set_bits(0x11, 0x01, it6113->enable_mipi_rx_mclk_inverse);
	it6113_mipi_rx_set_bits(0x18, 0xff, 0x43);
	it6113_mipi_rx_set_bits(0x19, 0xf3, 0x03);
	it6113_mipi_rx_set_bits(0x20, 0xf7, 0x03);
	/* rx auto detect video format */
	it6113_mipi_rx_set_bits(0x21, 0x08, 0x08);
	it6113_mipi_rx_set_bits(0x44, 0x22, 0x22);
	it6113_mipi_rx_write(0x27, it6113->mipi_rx_video_type);
	it6113_mipi_rx_write(0x72, 0x07);
	/* previous setting is 0x03 */
	it6113_mipi_rx_set_bits(0x8A, 0x07, 0x02);
	it6113_mipi_rx_set_bits(0xA0, 0x01, 0x01);
	if (it6113->enable_mipi_4_lane_mode)
		it6113_mipi_rx_set_bits(0x80, 0x3F, 0x03);
	else
		it6113_mipi_rx_set_bits(0x80, 0x3F, 0x07);

	ITE_DEBUG_DRIVER("\n\rMPRX initial done!");
}

static void mipi_tx_setup_lps_time(struct it6113 *it6113)
{
	it6113_mipi_tx_write(0x23, it6113->mipi_tx_v_lps_time & 0xFF);
	it6113_mipi_tx_set_bits(0x24, 0x0F, (it6113->mipi_tx_v_lps_time >> 8) & 0x0F);
	it6113_mipi_tx_write(0x25, it6113->mipi_tx_h_lps_time & 0xFF);
	it6113_mipi_tx_set_bits(0x26, 0x0F, (it6113->mipi_tx_h_lps_time >> 8) & 0x0F);
	ITE_DEBUG_DRIVER("\n\rsetup v_lps_time:0x%04x h_lps_time:0x%04x",
			 it6113->mipi_tx_v_lps_time, it6113->mipi_tx_h_lps_time);
}

static void mipi_tx_setup_lps(struct it6113 *it6113)
{
	/* enable every line enter lps or only enter lps at last line in v blank */
	it6113_mipi_tx_set_bits(0x21, 0x02, it6113->enable_mipi_tx_h_enter_lps ? 0x02 : 0x00);
	mipi_tx_setup_lps_time(it6113);
}

static inline void mipi_tx_setup_lp_11_time(struct it6113 *it6113)
{
	it6113_mipi_tx_set_bits(0x3C, 0x0F, it6113->mipi_tx_lp_11_time);
}

static void it6113_mipi_tx_init(struct it6113 *it6113)
{
	/* software reset all, include RX!! */
	it6113_mipi_tx_write(0x05, 0xfe);
	it6113_mipi_tx_write(0x05, 0x00);
	it6113_mipi_tx_set_bits(0x05, 0x01, 0x01);
	it6113_mipi_tx_set_bits(0x05, 0x20, 0x20);
	it6113_mipi_tx_set_bits(0xD0, 0x04, it6113->enable_mipi_tx_external_mclk << 2);
	it6113_mipi_tx_set_bits(0x8c, 0x0b, 0x00);
	mdelay(2);

	mipi_tx_setup_lps(it6113);
	mipi_tx_setup_lp_11_time(it6113);
	it6113_mipi_tx_set_bits(0x10, 0x20, OUTPUT_AS_RX_INPUT_MODE ? 0x00 : 0x20);
	it6113_mipi_tx_write(0x22, it6113->mipi_tx_hs_prepare);

	if (!it6113->enable_mipi_tx_output_clock_continuous)
		it6113_mipi_tx_set_bits(0x46, 0xF0, 0xF0);

	if (!OUTPUT_AS_RX_INPUT_MODE)
		it6113_mipi_tx_set_bits(0x11, 0x10, SYNC_PULSE ? 0x00 : 0x10);

	it6113_mipi_tx_set_bits(0x10, 0x02, (it6113->enable_mipi_tx_mclk_inverse << 1));
	it6113_mipi_tx_set_bits(0x11, 0x08, (it6113->enable_mipi_4_lane_mode << 3));
	it6113_mipi_tx_set_bits(0x3C, 0x20, 0x20);
	it6113_mipi_tx_set_bits(0x44, 0x04, 0x04);
	/* adjust tx low power state's command time interval */
	it6113_mipi_tx_set_bits(0x45, 0x0f, it6113->mipi_tx_lpx_num);
	it6113_mipi_tx_set_bits(0x47, 0xf0, 0x10);
	it6113_mipi_tx_set_bits(0xB0, 0xFF, 0x27);
	it6113_mipi_tx_write(0x1f, 0x08);
	it6113_mipi_tx_set_bits(0x78, 0x20, 0x20);
	it6113_mipi_tx_write(0xd3, 0x16);
	mdelay(2);

	ITE_DEBUG_DRIVER("\n\rMPTX initial done!");
}

static int get_dcs_ecc(int dcshead)
{
	int q0, q1, q2, q3, q4, q5;

	q0 = ((dcshead >> 0) & (0x01)) ^ ((dcshead >> 1) & (0x01)) ^
		((dcshead >> 2) & (0x01)) ^ ((dcshead >> 4) & (0x01)) ^
		((dcshead >> 5) & (0x01)) ^ ((dcshead >> 7) & (0x01)) ^
		((dcshead >> 10) & (0x01)) ^ ((dcshead >> 11) & (0x01)) ^
		((dcshead >> 13) & (0x01)) ^ ((dcshead >> 16) & (0x01)) ^
		((dcshead >> 20) & (0x01)) ^ ((dcshead >> 21) & (0x01)) ^
		((dcshead >> 22) & (0x01)) ^ ((dcshead >> 23) & (0x01));
	q1 = ((dcshead >> 0) & (0x01)) ^ ((dcshead >> 1) & (0x01)) ^
		((dcshead >> 3) & (0x01)) ^ ((dcshead >> 4) & (0x01)) ^
		((dcshead >> 6) & (0x01)) ^ ((dcshead >> 8) & (0x01)) ^
		((dcshead >> 10) & (0x01)) ^ ((dcshead >> 12) & (0x01)) ^
		((dcshead >> 14) & (0x01)) ^ ((dcshead >> 17) & (0x01)) ^
		((dcshead >> 20) & (0x01)) ^ ((dcshead >> 21) & (0x01)) ^
		((dcshead >> 22) & (0x01)) ^ ((dcshead >> 23) & (0x01));
	q2 = ((dcshead >> 0) & (0x01)) ^ ((dcshead >> 2) & (0x01)) ^
		((dcshead >> 3) & (0x01)) ^ ((dcshead >> 5) & (0x01)) ^
		((dcshead >> 6) & (0x01)) ^ ((dcshead >> 9) & (0x01)) ^
		((dcshead >> 11) & (0x01)) ^ ((dcshead >> 12) & (0x01)) ^
		((dcshead >> 15) & (0x01)) ^ ((dcshead >> 18) & (0x01)) ^
		((dcshead >> 20) & (0x01)) ^ ((dcshead >> 21) & (0x01)) ^
		((dcshead >> 22) & (0x01));
	q3 = ((dcshead >> 1) & (0x01)) ^ ((dcshead >> 2) & (0x01)) ^
		((dcshead >> 3) & (0x01)) ^ ((dcshead >> 7) & (0x01)) ^
		((dcshead >> 8) & (0x01)) ^ ((dcshead >> 9) & (0x01)) ^
		((dcshead >> 13) & (0x01)) ^ ((dcshead >> 14) & (0x01)) ^
		((dcshead >> 15) & (0x01)) ^ ((dcshead >> 19) & (0x01)) ^
		((dcshead >> 20) & (0x01)) ^ ((dcshead >> 21) & (0x01)) ^
		((dcshead >> 23) & (0x01));
	q4 = ((dcshead >> 4) & (0x01)) ^ ((dcshead >> 5) & (0x01)) ^
		((dcshead >> 6) & (0x01)) ^ ((dcshead >> 7) & (0x01)) ^
		((dcshead >> 8) & (0x01)) ^ ((dcshead >> 9) & (0x01)) ^
		((dcshead >> 16) & (0x01)) ^ ((dcshead >> 17) & (0x01)) ^
		((dcshead >> 18) & (0x01)) ^ ((dcshead >> 19) & (0x01)) ^
		((dcshead >> 20) & (0x01)) ^ ((dcshead >> 22) & (0x01)) ^
		((dcshead >> 23) & (0x01));
	q5 = ((dcshead >> 10) & (0x01)) ^ ((dcshead >> 11) & (0x01)) ^
		((dcshead >> 12) & (0x01)) ^ ((dcshead >> 13) & (0x01)) ^
		((dcshead >> 14) & (0x01)) ^ ((dcshead >> 15) & (0x01)) ^
		((dcshead >> 16) & (0x01)) ^ ((dcshead >> 17) & (0x01)) ^
		((dcshead >> 18) & (0x01)) ^ ((dcshead >> 19) & (0x01)) ^
		((dcshead >> 21) & (0x01)) ^ ((dcshead >> 22) & (0x01)) ^
		((dcshead >> 23) & (0x01));

	return (q0 + (q1 << 1) + (q2 << 2) + (q3 << 3) + (q4 << 4) + (q5 << 5));
}

static int dcs_crc8t(int crcq16b, const u8 crc8bin)
{
	int lfsrout = 0, lfsr[16], i;

	lfsr[15] = ((crc8bin >> 7) & 0x01) ^ ((crc8bin >> 3) & 0x01) ^
		   ((crcq16b >> 7) & 0x01) ^ ((crcq16b >> 3) & 0x01);
	lfsr[14] = ((crc8bin >> 6) & 0x01) ^ ((crc8bin >> 2) & 0x01) ^
		   ((crcq16b >> 6) & 0x01) ^ ((crcq16b >> 2) & 0x01);
	lfsr[13] = ((crc8bin >> 5) & 0x01) ^ ((crc8bin >> 1) & 0x01) ^
		   ((crcq16b >> 5) & 0x01) ^ ((crcq16b >> 1) & 0x01);
	lfsr[12] = ((crc8bin >> 4) & 0x01) ^ ((crc8bin >> 0) & 0x01) ^
		   ((crcq16b >> 4) & 0x01) ^ ((crcq16b >> 0) & 0x01);
	lfsr[11] = ((crc8bin >> 3) & 0x01) ^
		   ((crcq16b >> 3) & 0x01);
	lfsr[10] = ((crc8bin >> 7) & 0x01) ^ ((crc8bin >> 3) & 0x01) ^ ((crc8bin >> 2) & 0x01) ^
		   ((crcq16b >> 7) & 0x01) ^ ((crcq16b >> 3) & 0x01) ^ ((crcq16b >> 2) & 0x01);
	lfsr[9] = ((crc8bin >> 6) & 0x01) ^ ((crc8bin >> 2) & 0x01) ^ ((crc8bin >> 1) & 0x01) ^
		  ((crcq16b >> 6) & 0x01) ^ ((crcq16b >> 2) & 0x01) ^ ((crcq16b >> 1) & 0x01);
	lfsr[8] = ((crc8bin >> 5) & 0x01) ^ ((crc8bin >> 1) & 0x01) ^ ((crc8bin >> 0) & 0x01) ^
		  ((crcq16b >> 5) & 0x01) ^ ((crcq16b >> 1) & 0x01) ^ ((crcq16b >> 0) & 0x01);
	lfsr[7] = ((crc8bin >> 4) & 0x01) ^ ((crc8bin >> 0) & 0x01) ^
		  ((crcq16b >> 15) & 0x01) ^ ((crcq16b >> 4) & 0x01) ^ ((crcq16b >> 0) & 0x01);
	lfsr[6] = ((crc8bin >> 3) & 0x01) ^
		  ((crcq16b >> 14) & 0x01) ^ ((crcq16b >> 3) & 0x01);
	lfsr[5] = ((crc8bin >> 2) & 0x01) ^
		  ((crcq16b >> 13) & 0x01) ^ ((crcq16b >> 2) & 0x01);
	lfsr[4] = ((crc8bin >> 1) & 0x01) ^
		  ((crcq16b >> 12) & 0x01) ^ ((crcq16b >> 1) & 0x01);
	lfsr[3] = ((crc8bin >> 7) & 0x01) ^ ((crc8bin >> 3) & 0x01) ^ ((crc8bin >> 0) & 0x01) ^
		  ((crcq16b >> 11) & 0x01) ^ ((crcq16b >> 7) & 0x01) ^
		  ((crcq16b >> 3) & 0x01) ^ ((crcq16b >> 0) & 0x01);
	lfsr[2] = ((crc8bin >> 6) & 0x01) ^ ((crc8bin >> 2) & 0x01) ^
		  ((crcq16b >> 10) & 0x01) ^ ((crcq16b >> 6) & 0x01) ^ ((crcq16b >> 2) & 0x01);
	lfsr[1] = ((crc8bin >> 5) & 0x01) ^ ((crc8bin >> 1) & 0x01) ^
		  ((crcq16b >> 9) & 0x01) ^ ((crcq16b >> 5) & 0x01) ^ ((crcq16b >> 1) & 0x01);
	lfsr[0] = ((crc8bin >> 4) & 0x01) ^ ((crc8bin >> 0) & 0x01) ^
		  ((crcq16b >> 8) & 0x01) ^ ((crcq16b >> 4) & 0x01) ^ ((crcq16b >> 0) & 0x01);

	for (i = 0; i < ARRAY_SIZE(lfsr); i++)
		lfsrout = lfsrout + (lfsr[i] << i);

	return lfsrout;
}

static int get_dcs_crc(int bytenum, const u8 *crcbyte)
{
	int i, crctemp = 0xFFFF;

	for (i = 0; i <= bytenum - 1; i++)
		crctemp = dcs_crc8t(crctemp, crcbyte[i]);

	return crctemp;
}

static void mipi_tx_setup_long_packet_header(struct mipi_packet *pheader, u32 word_count)
{
	int header;

	pheader->word_count_h = word_count >> 8;
	pheader->word_count_l = (u8)word_count;
	header = pheader->data_id | pheader->word_count_h << 16 | pheader->word_count_l << 8;
	pheader->ecc = get_dcs_ecc(header);
}

static enum mipi_packet_size
mipi_tx_get_packet_size(struct dcs_setting_entry *dcs_setting_table, int index)
{
	u8 i, size = ARRAY_SIZE(packet_size_data_id_map);

	for (i = 0; i < size; i++) {
		if (dcs_setting_table[index].data_id == packet_size_data_id_map[i].data_id)
			break;
	}

	if (i == size)
		return UNKNOWN_PACKET;

	if (packet_size_data_id_map[i].packet_size == SHORT_PACKET &&
	    dcs_setting_table[index].count < 3)
		return SHORT_PACKET;

	if (packet_size_data_id_map[i].packet_size == LONG_PACKET &&
	    dcs_setting_table[index].count >= 3)
		return LONG_PACKET;

	return UNKNOWN_PACKET;
}

static void mipi_tx_get_packet_fire_state(void)
{
	u8 lp_cmd_fifo, link0_data_fifo, link1_data_fifo;

	lp_cmd_fifo = it6113_mipi_tx_read(0x7F);
	link0_data_fifo = it6113_mipi_tx_read(0x80);
	link1_data_fifo = it6113_mipi_tx_read(0x81);

	if (lp_cmd_fifo != 0)
		ITE_DEBUG_DRIVER("\n\rerror! low power command failed, reg0x7F:0x%02x",
				 lp_cmd_fifo);
	if (link0_data_fifo != 0)
		ITE_DEBUG_DRIVER("\n\rerror! link0 low power data pending: %d bytes",
				 link0_data_fifo);
	if (link1_data_fifo != 0)
		ITE_DEBUG_DRIVER("\n\rerror! link1 low power data pending: %d bytes",
				 link1_data_fifo);
}

static void mipi_tx_setup_packet(struct mipi_packet *pheader,
				 struct dcs_setting_entry *dcs_setting_table,
				 int index)
{
	int short_cmd;
	enum mipi_packet_size packet_size;

	pheader->data_id = dcs_setting_table[index].data_id;
	packet_size = mipi_tx_get_packet_size(dcs_setting_table, index);

	if (packet_size == UNKNOWN_PACKET) {
		ITE_DEBUG_DRIVER("error! unknown packet size and check dcs table parameter");
		return;
	}

	if (packet_size == SHORT_PACKET) {
		pheader->word_count_l = dcs_setting_table[index].para_list[0];
		pheader->word_count_h = dcs_setting_table[index].para_list[1];
		short_cmd = pheader->data_id | pheader->word_count_l << 8 |
			    pheader->word_count_h << 16;
		pheader->ecc = get_dcs_ecc(short_cmd);
	}

	if (packet_size == LONG_PACKET)
		mipi_tx_setup_long_packet_header(pheader, dcs_setting_table[index].count);
}

static inline void mipi_tx_fire_packet(struct dcs_setting_entry *dcs_setting_table, int index)
{
	it6113_mipi_tx_write(0x75, dcs_setting_table[index].cmd);
}

static void mipi_tx_setup_packet_process(struct dcs_setting_entry *dcs_setting_table, int index)
{
	struct mipi_packet packet;
	enum mipi_packet_size packet_size;
	u32 long_packet_checksum;
	int i;

	mipi_tx_setup_packet(&packet, dcs_setting_table, index);
	packet_size = mipi_tx_get_packet_size(dcs_setting_table, index);

	for (i = 0; i < sizeof(packet); i++)
		it6113_mipi_tx_write(0x73, ((u8 *)(&packet))[i]);

	if (packet_size == LONG_PACKET)
		goto long_packet;

	it6113_mipi_tx_write(0x74, 0x80 | (dcs_setting_table[index].count + 2));
	return;

long_packet:
	long_packet_checksum = get_dcs_crc(dcs_setting_table[index].count,
					   dcs_setting_table[index].para_list);
	for (i = 0; i < dcs_setting_table[index].count; i++)
		it6113_mipi_tx_write(0x73, dcs_setting_table[index].para_list[i]);

	it6113_mipi_tx_write(0x73, (u8)long_packet_checksum);
	it6113_mipi_tx_write(0x73, (u8)(long_packet_checksum >> 8));
	it6113_mipi_tx_write(0x74, 0x80 | (dcs_setting_table[index].count + sizeof(packet) + 2));
}

static void mipi_tx_write_dcs_cmds(struct dcs_setting_entry *dcs_setting_table,
				   int dcs_table_size, int start, int count)
{
	u16 i;
	bool enable_force_lp_mode = !(it6113_mipi_tx_read(0x0e) & 0x10);

	if (enable_force_lp_mode) {
		it6113_mipi_tx_set_bits(0x11, 0x80, 0x80);
		it6113_mipi_tx_set_bits(0x70, 0x04, 0x04);
	}

	it6113_mipi_tx_write(0x3D, 0x00);
	it6113_mipi_tx_write(0x3E, enable_force_lp_mode ? 0x00 : 0x10);
	it6113_mipi_tx_write(0x3F, enable_force_lp_mode ? 0x30 : 0x90);

	for (i = start; i < start + count; i++) {
		if (i >= dcs_table_size)
			goto complete_write_dcs;
		if (dcs_setting_table[i].cmd_name == DELAY) {
			mdelay(dcs_setting_table[i].cmd);
			continue;
		}
		mipi_tx_setup_packet_process(dcs_setting_table, i);
		mipi_tx_fire_packet(dcs_setting_table, i);

		if (enable_force_lp_mode)
			mipi_tx_get_packet_fire_state();
	}
	mdelay(10);

complete_write_dcs:
	if (i >= dcs_table_size && (start + count > dcs_table_size))
		ITE_DEBUG_DRIVER("\n\rerror! exceed maximum dcs setting table index");

	if (enable_force_lp_mode) {
		it6113_mipi_tx_set_bits(0x11, 0x80, 0x00);
		it6113_mipi_tx_set_bits(0x70, 0x04, 0x00);
	}

	mdelay(20);

	if (!enable_force_lp_mode)
		mipi_tx_get_packet_fire_state();
}

static void it6113_mipi_set_output(struct it6113 *it6113,
				   struct dcs_setting_entry *commands, size_t count)
{
	it6113_calc_rclk(it6113);
	it6113_calc_mclk(it6113);
	it6113_mipi_tx_set_bits(0x11, 0x80, 0x80);
	mdelay(2);
	mipi_tx_write_dcs_cmds(commands, count, 0, count);
	mipi_tx_write_dcs_cmds(dcs_table, DCS_TABLE_SIZE, EXIT_SLEEP_MODE, 1);
	mdelay(120);
	mipi_tx_write_dcs_cmds(dcs_table, DCS_TABLE_SIZE, SET_DISPLAY_ON, 1);
	mdelay(20);
	it6113_mipi_tx_set_bits(0x44, 0x01,
				it6113->enable_mipi_tx_output_clock_continuous);
	it6113_mipi_tx_set_bits(0x11, 0x80, 0x00);
	mdelay(2);
	it6113_mipi_tx_write(0x05, 0xfe);
	mipi_tx_disable_ppi(it6113);
	it6113_mipi_tx_write(0x05, 0x00);
	mipi_polling_state(it6113);
}

static unsigned int it6113_revision_identify(struct it6113 *it6113)
{
	if (it6113_mipi_tx_read(0x00) != 0x54 ||
	    it6113_mipi_tx_read(0x01) != 0x49 ||
	    it6113_mipi_tx_read(0x02) != 0x13 ||
	    it6113_mipi_tx_read(0x03) != 0x61) {
		IT6113_DBG("IT6113 identification failed\n");
		return 0;
	}
	it6113->revision = it6113_mipi_tx_read(0x04);

	return 1;
}

static struct it6113 it6113_dev;

static void it6113_mipi_power_off(void)
{
	int dcs_table_size = DCS_TABLE_SIZE;
	struct it6113 *it6113;

	it6113 = &it6113_dev;
	/* Low power commands need a continuous clock on IT6113. */
	it6113->enable_mipi_tx_output_clock_continuous = 1;
	it6113_mipi_tx_set_bits(0x44, 0x01, it6113->enable_mipi_tx_output_clock_continuous);
	mdelay(10);

	mipi_tx_write_dcs_cmds(dcs_table, dcs_table_size, SET_DISPLAY_OFF, 1);
	mdelay(10);
	mipi_tx_write_dcs_cmds(dcs_table, dcs_table_size, ENTER_SLEEP_MODE, 1);
	it6113_mipi_tx_set_bits(0x05, 0xFE, 0xFE);
	it6113_mipi_rx_set_bits(0x05, 0x03, 0x03);
	it6113_mipi_tx_set_bits(0x06, 0x02, 0x02);
	ITE_DEBUG_DRIVER("\n\rit6113 mipi power off");
}

static void it6113_mipi_power_on(void)
{
	/* Video Clock Domain Reset */
	it6113_mipi_tx_set_bits(0x06, 0x02, 0x00);
	mdelay(2);
	it6113_mipi_rx_set_bits(0x05, 0x0F, 0x00);
	/* tx mclk still hold */
	it6113_mipi_tx_set_bits(0x05, 0xCC, 0x00);
	mdelay(2);
	ITE_DEBUG_DRIVER("\n\rit6113 mipi power on");
}

static int it6113_init_panel(struct dcs_setting_entry *commands, size_t count)
{
	struct it6113 *it6113 = &it6113_dev;

	it6113->enable_mipi_rx_bypass_mode = EnMBPM;
	it6113->enable_mipi_rx_lane_swap = MPLaneSwap;
	it6113->enable_mipi_rx_pn_swap = MPPNSwap;
	it6113->enable_mipi_4_lane_mode = Reg4laneMode;
	it6113->mipi_rx_video_type = MPVidType;
	it6113->enable_mipi_rx_mclk_inverse = InvRxMCLK;
	it6113->enable_mipi_tx_mclk_inverse = InvTxMCLK;
	it6113->mipi_rx_skip_stg = SkipStg;
	it6113->mipi_rx_hs_set_number = HSSetNum;
	it6113->enable_mipi_tx_pattern_generator = 0;
	it6113->enable_mipi_tx_external_mclk = 0;
	it6113->mipi_tx_hs_prepare = 0x25;
	it6113->mipi_tx_lpx_num = 0x04;
	it6113->enable_mipi_tx_h_enter_lps = 1;
	it6113->enable_mipi_tx_output_clock_continuous = 1;
	it6113->mipi_tx_h_lps_time = 0x100;
	it6113->mipi_tx_v_lps_time = 0x100;
	it6113->mipi_tx_lp_11_time = 0x03;
	if (!it6113_revision_identify(it6113))
		return -ENODEV;
	it6113_mipi_power_on();
	it6113_mipi_rx_init(it6113);
	it6113_mipi_tx_init(it6113);
	mipi_tx_get_mrec_timing(it6113);
	it6113_mipi_set_output(it6113, commands, count);
	return 0;
}

static DEFINE_MUTEX(it6113_lock);

struct it6113_bridge {
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;
	struct i2c_client *client;
};

static inline struct it6113_bridge *to_it6113_bridge(struct drm_bridge *bridge)
{
	return container_of(bridge, struct it6113_bridge, bridge);
}

static int it6113_bridge_attach(struct drm_bridge *bridge,
				struct drm_encoder *encoder,
				enum drm_bridge_attach_flags flags)
{
	struct it6113_bridge *it = to_it6113_bridge(bridge);

	return drm_bridge_attach(encoder, it->next_bridge, bridge, flags);
}

static const struct drm_bridge_funcs it6113_bridge_funcs = {
	.attach = it6113_bridge_attach,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
};

/**
 * ite_it6113_prepare - initialize the bridge and its downstream panel
 * @client: I2C client of the IT6113 MIPI receiver
 * @init_cmds: panel commands in transmission order
 * @count: number of entries in @init_cmds
 *
 * The caller retains ownership of the command array. Pair a successful
 * call with ite_it6113_unprepare() before removing panel power.
 *
 * Context: Process context. May sleep.
 * Return: Zero on success or a negative error code.
 */
int ite_it6113_prepare(struct i2c_client *client,
		       const struct ite_it6113_cmd *init_cmds, size_t count)
{
	struct dcs_setting_entry *commands;
	int ret = 0;
	size_t i;

	if (!client || !init_cmds || !count)
		return -EINVAL;
	commands = kcalloc(count, sizeof(*commands), GFP_KERNEL);
	if (!commands)
		return -ENOMEM;
	for (i = 0; i < count; i++) {
		if (init_cmds[i].count > LP_CMD_FIFO_SIZE ||
		    (init_cmds[i].data_id != 0x15 &&
		     init_cmds[i].data_id != 0x39)) {
			ret = -EINVAL;
			goto free_commands;
		}
		commands[i].cmd_name = LONG_WRITE_CMD;
		commands[i].cmd = LP_CMD_LPDT;
		commands[i].data_id = init_cmds[i].data_id;
		commands[i].count = init_cmds[i].count;
		memcpy(commands[i].para_list, init_cmds[i].data,
		       init_cmds[i].count);
	}

	mutex_lock(&it6113_lock);
	if (it6113_mipirx != client)
		ret = -ENODEV;
	else
		ret = it6113_init_panel(commands, count);
	mutex_unlock(&it6113_lock);
free_commands:
	kfree(commands);
	return ret;
}
EXPORT_SYMBOL_GPL(ite_it6113_prepare);

/**
 * ite_it6113_unprepare - power down the bridge MIPI interface
 * @client: I2C client used for ite_it6113_prepare()
 *
 * Context: Process context. May sleep.
 */
void ite_it6113_unprepare(struct i2c_client *client)
{
	mutex_lock(&it6113_lock);
	if (it6113_mipirx == client)
		it6113_mipi_power_off();
	mutex_unlock(&it6113_lock);
}
EXPORT_SYMBOL_GPL(ite_it6113_unprepare);

static int it6113_probe(struct i2c_client *client)
{
	const struct mipi_dsi_device_info dsi_info = {
		.type = "it6113",
		.channel = 0,
	};
	struct device *dev = &client->dev;
	struct device_node *host_node;
	struct device_node *input_endpoint;
	struct it6113_bridge *it;
	struct drm_panel *panel = NULL;
	struct mipi_dsi_host *host;
	struct mipi_dsi_device *dsi;
	u64 hs_rate;
	int ret;

	it = devm_drm_bridge_alloc(dev, struct it6113_bridge, bridge,
				   &it6113_bridge_funcs);
	if (IS_ERR(it))
		return PTR_ERR(it);
	it->client = client;

	ret = drm_of_find_panel_or_bridge(dev->of_node, 1, 0,
					  &panel, &it->next_bridge);
	if (ret)
		return dev_err_probe(dev, ret, "failed to find downstream panel\n");
	if (panel) {
		it->next_bridge = devm_drm_panel_bridge_add(dev, panel);
		if (IS_ERR(it->next_bridge))
			return PTR_ERR(it->next_bridge);
	}

	host_node = of_graph_get_remote_node(dev->of_node, 0, 0);
	if (!host_node)
		return dev_err_probe(dev, -ENODEV, "missing DSI input\n");
	host = of_find_mipi_dsi_host_by_node(host_node);
	of_node_put(host_node);
	if (!host)
		return dev_err_probe(dev, -EPROBE_DEFER, "DSI host unavailable\n");
	dsi = devm_mipi_dsi_device_register_full(dev, host, &dsi_info);
	if (IS_ERR(dsi))
		return dev_err_probe(dev, PTR_ERR(dsi), "failed to register DSI device\n");
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST;
	input_endpoint = of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
	if (input_endpoint) {
		if (!of_property_read_u64(input_endpoint, "link-frequencies", &hs_rate))
			dsi->hs_rate = hs_rate;
		of_node_put(input_endpoint);
	}

	it->bridge.of_node = dev->of_node;
	it->bridge.type = DRM_MODE_CONNECTOR_DSI;
	drm_bridge_add(&it->bridge);
	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret) {
		drm_bridge_remove(&it->bridge);
		return dev_err_probe(dev, ret, "failed to attach DSI device\n");
	}

	mutex_lock(&it6113_lock);
	if (it6113_mipirx) {
		mutex_unlock(&it6113_lock);
		drm_bridge_remove(&it->bridge);
		return -EBUSY;
	}
	it6113_mipirx = client;
	i2c_set_clientdata(client, it);
	mutex_unlock(&it6113_lock);
	return 0;
}

static void it6113_remove(struct i2c_client *client)
{
	struct it6113_bridge *it = i2c_get_clientdata(client);

	drm_bridge_remove(&it->bridge);
	mutex_lock(&it6113_lock);
	it6113_mipirx = NULL;
	mutex_unlock(&it6113_lock);
}

static const struct of_device_id it6113_of_match[] = {
	{ .compatible = "ite,it6113" },
	{ }
};
MODULE_DEVICE_TABLE(of, it6113_of_match);

static struct i2c_driver it6113_driver = {
	.probe = it6113_probe,
	.remove = it6113_remove,
	.driver = {
		.name = "ite-it6113",
		.of_match_table = it6113_of_match,
	},
};
module_i2c_driver(it6113_driver);

MODULE_DESCRIPTION("ITE IT6113 dual-link DSI bridge controller");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Visionox HC5622 command-mode OLED panel
 *
 * Based on the initialization sequence in Volla's Android kernel.
 * Copyright (C) 2026 Erik Inkinen
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct hc5622 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset;
	struct gpio_desc *vddi;
	struct gpio_desc *dvdd;
	struct gpio_desc *vci;
	bool prepared;
};

static inline struct hc5622 *to_hc5622(struct drm_panel *panel)
{
	return container_of(panel, struct hc5622, panel);
}

static int hc5622_bl_update_status(struct backlight_device *backlight)
{
	struct hc5622 *ctx = bl_get_data(backlight);
	unsigned int level = backlight_get_brightness(backlight);
	u8 brightness[] = { 0x51, level >> 8, level & 0xff };
	ssize_t ret;

	if (!ctx->prepared)
		return 0;

	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, brightness,
					sizeof(brightness));
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops hc5622_bl_ops = {
	.update_status = hc5622_bl_update_status,
};

static int hc5622_prepare(struct drm_panel *panel)
{
	struct hc5622 *ctx = to_hc5622(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	if (ctx->prepared)
		return 0;

	/* Leave firmware scanout intact until the first modeset. */
	ret = gpiod_direction_output(ctx->reset, 0);
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = gpiod_direction_output(ctx->vddi, 1);
	if (ret)
		return ret;
	usleep_range(5000, 6000);
	ret = gpiod_direction_output(ctx->dvdd, 1);
	if (ret)
		goto disable_vddi;
	usleep_range(10000, 11000);
	ret = gpiod_direction_output(ctx->vci, 1);
	if (ret)
		goto disable_dvdd;
	usleep_range(15000, 16000);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset, 1);
	msleep(50);

	/* Register sequence for the 60 Hz DSC mode in the Android driver. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9c, 0xa5, 0xa5);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfd, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x48, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11);
	mipi_dsi_msleep(&dsi_ctx, 150);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x0f);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xce, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0,
					 0x00, 0x00, 0x00, 0x00, 0x00,
					 0x00, 0x00, 0x00, 0x90);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc7,
					 0x11, 0x00, 0x00, 0xab, 0x30, 0x80, 0x09, 0x60,
					 0x04, 0x38, 0x00, 0x14, 0x02, 0x1c, 0x02, 0x1c,
					 0x02, 0x00, 0x02, 0x25, 0x00, 0x20, 0x01, 0xd5,
					 0x00, 0x07, 0x00, 0x0d, 0x05, 0x7a, 0x05, 0x16);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc8,
					 0x18, 0x00, 0x10, 0xf0, 0x07, 0x10, 0x20, 0x00,
					 0x06, 0x0f, 0x0f, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
					 0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
					 0x7d, 0x7e, 0x02, 0x02, 0x22, 0x00, 0x2a, 0x40);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc9,
					 0x2a, 0xbe, 0x3a, 0xfc, 0x3a, 0xfa, 0x3a, 0xf8,
					 0x3b, 0x38, 0x3b, 0x78, 0x3b, 0xb6, 0x4b, 0xb6,
					 0x4b, 0xf4, 0x4b, 0xf4, 0x6c, 0x34, 0x84, 0x74,
					 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29);
	mipi_dsi_msleep(&dsi_ctx, 50);
	ret = dsi_ctx.accum_err;
	if (ret)
		goto power_off;

	ctx->prepared = true;
	return 0;

power_off:
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->vci, 0);
	usleep_range(5000, 6000);
disable_dvdd:
	gpiod_set_value_cansleep(ctx->dvdd, 0);
	usleep_range(10000, 11000);
disable_vddi:
	gpiod_set_value_cansleep(ctx->vddi, 0);
	usleep_range(5000, 6000);
	return ret;
}

static int hc5622_unprepare(struct drm_panel *panel)
{
	struct hc5622 *ctx = to_hc5622(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->prepared)
		return 0;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x10);
	mipi_dsi_msleep(&dsi_ctx, 50);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->vci, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->dvdd, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->vddi, 0);
	usleep_range(5000, 6000);
	ctx->prepared = false;

	return dsi_ctx.accum_err;
}

static const struct drm_display_mode hc5622_mode = {
	.clock = 364216,
	.hdisplay = 1080,
	.hsync_start = 1220,
	.hsync_end = 1224,
	.htotal = 1248,
	.vdisplay = 2400,
	.vsync_start = 4848,
	.vsync_end = 4852,
	.vtotal = 4864,
	.width_mm = 70,
	.height_mm = 155,
};

static const struct drm_dsc_rc_range_parameters hc5622_rc_ranges[] = {
	{ 0, 8, 2 }, { 4, 8, 0 }, { 5, 9, 0 }, { 5, 10, -2 },
	{ 7, 11, -4 }, { 7, 11, -6 }, { 7, 11, -8 }, { 7, 12, -8 },
	{ 7, 13, -8 }, { 7, 14, -10 }, { 9, 14, -10 }, { 9, 15, -12 },
	{ 9, 15, -12 }, { 13, 16, -12 }, { 16, 17, -12 },
};

static int hc5622_get_modes(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &hc5622_mode);
	if (!mode)
		return -ENOMEM;
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.bpc = 10;
	connector->display_info.width_mm = hc5622_mode.width_mm;
	connector->display_info.height_mm = hc5622_mode.height_mm;
	return 1;
}

static const struct drm_panel_funcs hc5622_funcs = {
	.prepare = hc5622_prepare,
	.unprepare = hc5622_unprepare,
	.get_modes = hc5622_get_modes,
};

static int hc5622_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 3515,
		.max_brightness = 4095,
	};
	struct device *dev = &dsi->dev;
	struct hc5622 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct hc5622, panel, &hc5622_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	ctx->panel.prepare_prev_first = true;
	mipi_dsi_set_drvdata(dsi, ctx);
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "reset GPIO\n");
	ctx->vddi = devm_gpiod_get_index(dev, "bias", 0, GPIOD_ASIS);
	if (IS_ERR(ctx->vddi))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi), "VDDI GPIO\n");
	ctx->dvdd = devm_gpiod_get_index(dev, "bias", 1, GPIOD_ASIS);
	if (IS_ERR(ctx->dvdd))
		return dev_err_probe(dev, PTR_ERR(ctx->dvdd), "DVDD GPIO\n");
	ctx->vci = devm_gpiod_get(dev, "vldo18", GPIOD_ASIS);
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci), "VCI GPIO\n");
	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev),
							      dev, ctx, &hc5622_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return PTR_ERR(ctx->panel.backlight);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->hs_rate = 934000000;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.pic_width = 1080;
	ctx->dsc.pic_height = 2400;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_height = 20;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.line_buf_depth = 11;
	ctx->dsc.block_pred_enable = true;
	ctx->dsc.convert_rgb = true;
	ctx->dsc.slice_chunk_size = 540;
	ctx->dsc.initial_xmit_delay = 512;
	ctx->dsc.initial_dec_delay = 549;
	ctx->dsc.initial_scale_value = 32;
	ctx->dsc.scale_increment_interval = 469;
	ctx->dsc.scale_decrement_interval = 7;
	ctx->dsc.nfl_bpg_offset = 1402;
	ctx->dsc.slice_bpg_offset = 1302;
	ctx->dsc.initial_offset = 6144;
	ctx->dsc.final_offset = 4336;
	ctx->dsc.flatness_min_qp = 7;
	ctx->dsc.flatness_max_qp = 16;
	drm_dsc_set_const_params(&ctx->dsc);
	drm_dsc_set_rc_buf_thresh(&ctx->dsc);
	ret = drm_dsc_setup_rc_params(&ctx->dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;

	/* Override the generic DSC 1.1 pre-SCR values for this panel. */
	for (int i = 0; i < ARRAY_SIZE(hc5622_rc_ranges); i++) {
		ctx->dsc.rc_range_params[i] = hc5622_rc_ranges[i];
		ctx->dsc.rc_range_params[i].range_bpg_offset &= 0x3f;
	}
	ctx->dsc.first_line_bpg_offset = 13;
	ret = drm_dsc_compute_rc_parameters(&ctx->dsc);
	if (ret)
		return ret;

	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void hc5622_remove(struct mipi_dsi_device *dsi)
{
	struct hc5622 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id hc5622_of_match[] = {
	{ .compatible = "visionox,hc5622" },
	{ }
};
MODULE_DEVICE_TABLE(of, hc5622_of_match);

static struct mipi_dsi_driver hc5622_driver = {
	.probe = hc5622_probe,
	.remove = hc5622_remove,
	.driver = {
		.name = "panel-visionox-hc5622",
		.of_match_table = hc5622_of_match,
	},
};
module_mipi_dsi_driver(hc5622_driver);

MODULE_DESCRIPTION("Visionox HC5622 OLED panel");
MODULE_LICENSE("GPL");

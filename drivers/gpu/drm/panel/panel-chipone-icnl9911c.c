// SPDX-License-Identifier: GPL-2.0-only
/* Chipone ICNL9911C panels used by Volla Phone X23. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct icnl9911c_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset;
	struct regulator *vsp;
	struct regulator *vsn;
};

static inline struct icnl9911c_panel *to_icnl9911c(struct drm_panel *panel)
{
	return container_of(panel, struct icnl9911c_panel, panel);
}

static int icnl9911c_init(struct icnl9911c_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* X23 module register values from the downstream panel driver. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a, 0x08);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x59);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf1, 0xa5, 0xa6);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb0, 0x82, 0x81, 0x05, 0x04,
					 0x87, 0x86, 0x84, 0x85, 0x66, 0x66,
					 0x33, 0x33, 0x20, 0x01, 0x01, 0x78,
					 0x01, 0x01, 0x0f, 0x05, 0x04, 0x03,
					 0x02, 0x01, 0x02, 0x03, 0x04, 0x00,
					 0x00, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb1, 0x11, 0x44, 0x86, 0x00,
					 0x01, 0x00, 0x01, 0x7c, 0x01, 0x01,
					 0x04, 0x08, 0x54, 0x00, 0x00, 0x00,
					 0x44, 0x40, 0x02, 0x01, 0x40, 0x02,
					 0x01, 0x40, 0x02, 0x01, 0x40, 0x02,
					 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb2, 0x54, 0xc4, 0x82, 0x05,
					 0x40, 0x02, 0x01, 0x40, 0x02, 0x01,
					 0x05, 0x05, 0x54, 0x0c, 0x0c, 0x0d,
					 0x0b);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb3, 0x02, 0x00, 0x00, 0x00,
					 0x00, 0x26, 0x26, 0x91, 0xa2, 0x33,
					 0x44, 0x00, 0x26, 0x00, 0x18, 0x01,
					 0x02, 0x08, 0x20, 0x30, 0x08, 0x09,
					 0x44, 0x20, 0x40, 0x20, 0x40, 0x08,
					 0x09, 0x22, 0x33);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb4, 0x0a, 0x02, 0xdc, 0x1d,
					 0x00, 0x02, 0x02, 0x02, 0x02, 0x12,
					 0x10, 0x02, 0x02, 0x0e, 0x0c, 0x04,
					 0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
					 0xff, 0xff, 0xfc, 0x00, 0x00, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb5, 0x0b, 0x02, 0xdc, 0x1d,
					 0x00, 0x02, 0x02, 0x02, 0x02, 0x13,
					 0x11, 0x02, 0x02, 0x0f, 0x0d, 0x05,
					 0x03, 0x03);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb8, 0x00, 0x00, 0x00, 0x00,
					 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
					 0x00, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbb, 0x01, 0x05, 0x09, 0x11,
					 0x0d, 0x19, 0x1d, 0x55, 0x25, 0x69,
					 0x00, 0x21, 0x25);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbc, 0x00, 0x00, 0x00, 0x00,
					 0x02, 0x20, 0xff, 0x00, 0x03, 0x33,
					 0x01, 0x73, 0x33, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbd, 0xe9, 0x02, 0x4f, 0xcf,
					 0x72, 0xa4, 0x08, 0x44, 0xae, 0x15);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbe, 0x65, 0x65, 0x50, 0x46,
					 0x0c, 0x77, 0x43, 0x07, 0x0e, 0x0e);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xbf, 0x07, 0x25, 0x07, 0x25,
					 0x7f, 0x00, 0x11, 0x04);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc0, 0x10, 0xff, 0xff, 0xff,
					 0xff, 0xff, 0x00, 0xff, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc1, 0xc0, 0x0c, 0x20, 0x96,
					 0x04, 0x30, 0x30, 0x04, 0x2a, 0x18,
					 0x36, 0x00, 0x07, 0xcf, 0xff, 0xff,
					 0xc0, 0x00, 0xc0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc2, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc3, 0x06, 0x00, 0xff, 0x00,
					 0xff, 0x00, 0x00, 0x81, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc4, 0x84, 0x01, 0x2b, 0x41,
					 0x00, 0x3c, 0x00, 0x03, 0x03, 0x2e);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc5, 0x03, 0x1c, 0xc0, 0xb8,
					 0x50, 0x10, 0x64, 0x44, 0x08, 0x09,
					 0x26);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc6, 0x87, 0x9a, 0x2a, 0x29,
					 0x29, 0x33, 0x7f, 0x04, 0x08, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc7, 0xf7, 0xa8, 0x81, 0x65,
					 0x37, 0x18, 0xea, 0x43, 0x14, 0xf0,
					 0xca, 0x9f, 0xf9, 0xcf, 0xb2, 0x88,
					 0x71, 0x4e, 0x1a, 0x7e, 0xc0, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc8, 0xf7, 0xa8, 0x81, 0x65,
					 0x37, 0x18, 0xea, 0x43, 0x14, 0xf0,
					 0xca, 0x9f, 0xf9, 0xcf, 0xb2, 0x88,
					 0x71, 0x4e, 0x1a, 0x7e, 0xc0, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xcb, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd0, 0x80, 0x0d, 0xff, 0x0f,
					 0x61);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xd2, 0x42);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfe, 0xff, 0xff, 0xff,
					 0x40);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf1, 0x5a, 0x59);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0xff);

	return dsi_ctx.accum_err;
}

static int icnl9911c_prepare(struct drm_panel *panel)
{
	struct icnl9911c_panel *ctx = to_icnl9911c(panel);
	int ret;

	/* LK powers both bias rails before the panel reset sequence. */
	ret = regulator_enable(ctx->vsp);
	if (ret)
		return ret;
	msleep(30);
	ret = regulator_enable(ctx->vsn);
	if (ret)
		goto disable_vsp;

	msleep(50);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset, 0);
	usleep_range(5000, 6000);
	ret = icnl9911c_init(ctx);
	if (!ret)
		return 0;

	gpiod_set_value_cansleep(ctx->reset, 1);
	regulator_disable(ctx->vsn);
	usleep_range(2000, 3000);
disable_vsp:
	regulator_disable(ctx->vsp);
	return ret;
}

static int icnl9911c_unprepare(struct drm_panel *panel)
{
	struct icnl9911c_panel *ctx = to_icnl9911c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x08);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 200);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 150);
	gpiod_set_value_cansleep(ctx->reset, 1);
	regulator_disable(ctx->vsn);
	usleep_range(2000, 3000);
	regulator_disable(ctx->vsp);
	return 0;
}

static const struct drm_display_mode icnl9911c_mode = {
	.clock = 84919,
	.hdisplay = 720,
	.hsync_start = 720 + 48,
	.hsync_end = 720 + 48 + 4,
	.htotal = 720 + 48 + 4 + 48,
	.vdisplay = 1560,
	.vsync_start = 1560 + 150,
	.vsync_end = 1560 + 150 + 4,
	.vtotal = 1560 + 150 + 4 + 12,
	.width_mm = 65,
	.height_mm = 140,
};

static int icnl9911c_get_modes(struct drm_panel *panel,
			       struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &icnl9911c_mode);
	if (!mode)
		return -ENOMEM;
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = icnl9911c_mode.width_mm;
	connector->display_info.height_mm = icnl9911c_mode.height_mm;
	connector->display_info.bpc = 8;
	return 1;
}

static const struct drm_panel_funcs icnl9911c_funcs = {
	.prepare = icnl9911c_prepare,
	.unprepare = icnl9911c_unprepare,
	.get_modes = icnl9911c_get_modes,
};

static int icnl9911c_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct icnl9911c_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct icnl9911c_panel, panel, &icnl9911c_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);
	ctx->vsp = devm_regulator_get(dev, "vsp");
	if (IS_ERR(ctx->vsp))
		return dev_err_probe(dev, PTR_ERR(ctx->vsp),
				     "Failed to get VSP\n");
	ctx->vsn = devm_regulator_get(dev, "vsn");
	if (IS_ERR(ctx->vsn))
		return dev_err_probe(dev, PTR_ERR(ctx->vsn),
				     "Failed to get VSN\n");
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset),
				     "Failed to get reset\n");
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return ret;
	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void icnl9911c_shutdown(struct mipi_dsi_device *dsi)
{
	struct icnl9911c_panel *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_disable(&ctx->panel);
	drm_panel_unprepare(&ctx->panel);
}

static void icnl9911c_remove(struct mipi_dsi_device *dsi)
{
	struct icnl9911c_panel *ctx = mipi_dsi_get_drvdata(dsi);

	icnl9911c_shutdown(dsi);
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id icnl9911c_of_match[] = {
	{ .compatible = "holitech,icnl9911c" },
	{}
};
MODULE_DEVICE_TABLE(of, icnl9911c_of_match);

static struct mipi_dsi_driver icnl9911c_driver = {
	.probe = icnl9911c_probe,
	.remove = icnl9911c_remove,
	.shutdown = icnl9911c_shutdown,
	.driver = {
		.name = "panel-chipone-icnl9911c",
		.of_match_table = icnl9911c_of_match,
	},
};
module_mipi_dsi_driver(icnl9911c_driver);

MODULE_DESCRIPTION("Chipone ICNL9911C panel driver");
MODULE_LICENSE("GPL");

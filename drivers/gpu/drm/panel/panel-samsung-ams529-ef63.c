// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS529 1080p command mode AMOLED panel of the Pantech
 * VEGA Iron 2 (IM-A910, ef63).
 *
 * The init sequence is taken from the vendor device tree
 * (dsi-panel-ams529-1080p-cmd-ef63-tp20.dtsi).
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include "panel-samsung-dsi.h"

struct ams529_ef63 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset_gpio;
};

static inline struct ams529_ef63 *to_ams529_ef63(struct drm_panel *panel)
{
	return container_of(panel, struct ams529_ef63, panel);
}

static void ams529_ef63_reset(struct ams529_ef63 *ctx)
{
	/* vendor: qcom,mdss-dsi-reset-sequence = <1 20>, <0 20>, <1 20> */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);
}

static int ams529_ef63_on(struct ams529_ef63 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	samsung_dsi_test_key_on_lvl2(&dsi_ctx);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbc,
				     0x21, 0x12, 0x60, 0x22, 0x00, 0xd8, 0xd8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x00);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static void ams529_ef63_off(struct ams529_ef63 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
}

static int ams529_ef63_prepare(struct drm_panel *panel)
{
	struct ams529_ef63 *ctx = to_ams529_ef63(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/* vddi, then vci, 10 ms apart (vendor mdss_dsi_panel_power_on) */
	ret = regulator_enable(ctx->supplies[0].consumer);
	if (ret < 0)
		return ret;
	msleep(10);
	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies) - 1,
				    &ctx->supplies[1]);
	if (ret < 0) {
		regulator_disable(ctx->supplies[0].consumer);
		return ret;
	}
	msleep(10);

	ams529_ef63_reset(ctx);

	ret = ams529_ef63_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies),
				       ctx->supplies);
		return ret;
	}

	return 0;
}

static int ams529_ef63_unprepare(struct drm_panel *panel)
{
	struct ams529_ef63 *ctx = to_ams529_ef63(panel);

	ams529_ef63_off(ctx);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies) - 1,
			       &ctx->supplies[1]);
	msleep(10);
	regulator_disable(ctx->supplies[0].consumer);

	return 0;
}

static const struct drm_display_mode ams529_ef63_mode = {
	.clock = (1080 + 32 + 140 + 24) * (1920 + 4 + 2 + 12) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 32,
	.hsync_end = 1080 + 32 + 140,
	.htotal = 1080 + 32 + 140 + 24,
	.vdisplay = 1920,
	.vsync_start = 1920 + 4,
	.vsync_end = 1920 + 4 + 2,
	.vtotal = 1920 + 4 + 2 + 12,
	.width_mm = 75,
	.height_mm = 133,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int ams529_ef63_get_modes(struct drm_panel *panel,
				 struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ams529_ef63_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_panel_funcs ams529_ef63_panel_funcs = {
	.prepare = ams529_ef63_prepare,
	.unprepare = ams529_ef63_unprepare,
	.get_modes = ams529_ef63_get_modes,
};

static int ams529_ef63_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ams529_ef63 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ams529_ef63, panel,
				   &ams529_ef63_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->supplies[0].supply = "vddi";
	ctx->supplies[1].supply = "vci";
	ctx->supplies[2].supply = "iovdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");

	return 0;
}

static const struct of_device_id ams529_ef63_of_match[] = {
	{ .compatible = "pantech,ef63-ams529" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ams529_ef63_of_match);

static struct mipi_dsi_driver ams529_ef63_driver = {
	.probe = ams529_ef63_probe,
	.driver = {
		.name = "panel-samsung-ams529-ef63",
		.of_match_table = ams529_ef63_of_match,
	},
};
module_mipi_dsi_driver(ams529_ef63_driver);

MODULE_AUTHOR("hiru <rlawoehd187@naver.com>");
MODULE_DESCRIPTION("DRM driver for the Samsung AMS529 panel of the Pantech ef63");
MODULE_LICENSE("GPL");

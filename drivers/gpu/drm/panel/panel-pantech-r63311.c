// SPDX-License-Identifier: GPL-2.0-only
/*
 * The Renesas R63311 1080p LCD panels of the Pantech MSM8974 phones, in
 * video mode on DSI0, as in the vendor kernel (dsi-panel-r63311-1080p-video-
 * efXX.dtsi, mdss_dsi.c and mdss_dsi_panel.c).
 *
 * Copyright (c) 2026, hiru <rlawoehd187@naver.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * After its power-on the R63311 drops a brightness written within its first
 * frames: the write goes through, but the panel ends at the level of the
 * init sequence. A level asked for earlier is held and written this many
 * frames after the video has started, with BL_EN still low until then
 * (twice the shortest wait seen to work).
 */
#define R63311_BL_STARTUP_FRAMES	4

/* in the order the vendor kernel turns them on */
enum { R63311_VDDIO_SW, R63311_VDDIO, R63311_VCI, R63311_SUPPLIES };
static const char * const r63311_supply_names[R63311_SUPPLIES] = {
	[R63311_VDDIO_SW] = "vddio-sw",	/* lcd_vddio_ext_reg_switch */
	[R63311_VDDIO] = "vddio",	/* lcd_vddio_ext_reg */
	[R63311_VCI] = "vci",		/* lcd_vcip_ext_reg */
};

struct r63311_desc {
	const struct drm_display_mode *mode;
	int (*init)(struct mipi_dsi_multi_context *dsi_ctx);
	u16 bl_max;		/* qcom,mdss-dsi-bl-max-level */
	u16 bl_default;		/* the level of the init sequence */
};

struct r63311 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct r63311_desc *desc;
	struct regulator_bulk_data supplies[R63311_SUPPLIES];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *bl_en_gpio;
	bool boot_on;		/* as the boot loader left it */
	bool powered;
	bool off_sent;
	ktime_t bl_ready;
	struct delayed_work bl_work;
};

static inline struct r63311 *to_r63311(struct drm_panel *panel)
{
	return container_of(panel, struct r63311, panel);
}

/*
 * The init sequence of the EF59, but for the display control (53h): the
 * vendor value 2Ch also sets DD, and with the panel's own dimming running
 * after the sleep-out the panel drops the first level Android writes. Android
 * dims in software, so BCTRL and BL alone (24h).
 */
static int r63311_ef59_init(struct mipi_dsi_multi_context *dsi_ctx)
{
	/* manufacturer command access */
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00);
	mipi_dsi_dcs_nop_multi(dsi_ctx);
	mipi_dsi_dcs_nop_multi(dsi_ctx);

	/* backlight PWM, then the sharpness and the colour enhancement */
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xce,
					 0x00, 0x38, 0x00, 0xc1, 0xd2, 0x05, 0x01);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb9,
					 0x0f, 0x18, 0x18, 0x18, 0x9f, 0x1f, 0x80);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xba,
					 0x0f, 0x18, 0x04, 0x40, 0x9f, 0x1f, 0xd7);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb8,
					 0x18, 0x80, 0x18, 0x18, 0xcf, 0x1f, 0x00, 0x0c,
					 0x10, 0x5c, 0x10, 0xac, 0x10, 0x0c, 0x10, 0xda,
					 0x6d, 0xff, 0xff, 0x10, 0x67, 0x89, 0xaf, 0xd6,
					 0xff);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xd6, 0x01);

	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x03);
	mipi_dsi_dcs_nop_multi(dsi_ctx);
	mipi_dsi_dcs_nop_multi(dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_CABC_MIN_BRIGHTNESS, 0x00, 0x28);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00, 0x4e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x03);

	return dsi_ctx->accum_err;
}

static const struct drm_display_mode r63311_ef59_mode = {
	.clock = (1080 + 292 + 12 + 56) * (1920 + 4 + 2 + 4) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 292,
	.hsync_end = 1080 + 292 + 12,
	.htotal = 1080 + 292 + 12 + 56,
	.vdisplay = 1920,
	.vsync_start = 1920 + 4,
	.vsync_end = 1920 + 4 + 2,
	.vtotal = 1920 + 4 + 2 + 4,
	.width_mm = 76,		/* 5.9 inch */
	.height_mm = 135,
};

static const struct r63311_desc r63311_ef59 = {
	.mode = &r63311_ef59_mode,
	.init = r63311_ef59_init,
	.bl_max = 194,
	.bl_default = 0x4e,
};

/*
 * The init sequence of the EF60, with the same display control as the EF59:
 * the gamma of the three colours in place of the EF59 sharpness and colour
 * enhancement, and the CABC in its UI mode.
 */
static int r63311_ef60_init(struct mipi_dsi_multi_context *dsi_ctx)
{
	static const u8 gamma[] = {
		0x00, 0x01, 0x0a, 0x16, 0x2a, 0x4d, 0x41, 0x4d, 0x58, 0x63, 0x6c, 0x74,
		0x0d, 0x18, 0x20, 0x2a, 0x37, 0x46, 0x39, 0x51, 0x5c, 0x65, 0x6d, 0x76,
	};
	u8 reg;

	/* manufacturer command access */
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00);
	mipi_dsi_dcs_nop_multi(dsi_ctx);
	mipi_dsi_dcs_nop_multi(dsi_ctx);

	/* the gamma of red, green and blue (C7h to C9h), all alike */
	for (reg = 0xc7; reg <= 0xc9; reg++) {
		u8 buf[1 + sizeof(gamma)] = { reg };

		memcpy(&buf[1], gamma, sizeof(gamma));
		mipi_dsi_generic_write_multi(dsi_ctx, buf, sizeof(buf));
	}

	/* backlight PWM */
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xce,
					 0x00, 0x38, 0x00, 0xc1, 0xd2, 0x05, 0x01);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xd6, 0x01);

	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x03);
	mipi_dsi_dcs_nop_multi(dsi_ctx);
	mipi_dsi_dcs_nop_multi(dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_CABC_MIN_BRIGHTNESS, 0x00, 0x28);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00, 0x6e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x01);

	return dsi_ctx->accum_err;
}

static const struct drm_display_mode r63311_ef60_mode = {
	.clock = (1080 + 100 + 10 + 50) * (1920 + 4 + 2 + 4) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 100,
	.hsync_end = 1080 + 100 + 10,
	.htotal = 1080 + 100 + 10 + 50,
	.vdisplay = 1920,
	.vsync_start = 1920 + 4,
	.vsync_end = 1920 + 4 + 2,
	.vtotal = 1920 + 4 + 2 + 4,
	.width_mm = 69,		/* as the vendor mdss_fb.c */
	.height_mm = 122,
};

static const struct r63311_desc r63311_ef60 = {
	.mode = &r63311_ef60_mode,
	.init = r63311_ef60_init,
	.bl_max = 216,
	.bl_default = 0x6e,
};

/*
 * The vendor order, from mdss_dsi_panel_power_on() and mdss_dsi_panel_reset():
 * the reset goes first and the analog supply before the logic ones.
 */
static void r63311_power_off(struct r63311 *ctx)
{
	gpiod_set_value_cansleep(ctx->bl_en_gpio, 0);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	regulator_disable(ctx->supplies[R63311_VCI].consumer);
	msleep(100);
	regulator_disable(ctx->supplies[R63311_VDDIO].consumer);
	msleep(50);
	regulator_disable(ctx->supplies[R63311_VDDIO_SW].consumer);
}

static int r63311_prepare(struct drm_panel *panel)
{
	struct r63311 *ctx = to_r63311(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	if (ctx->boot_on) {
		ctx->boot_on = false;
		/* still lit with the last picture of the boot loader: go on */
		if (gpiod_get_value_cansleep(ctx->bl_en_gpio) &&
		    !gpiod_get_value_cansleep(ctx->reset_gpio)) {
			gpiod_direction_output(ctx->reset_gpio, 0);
			gpiod_direction_output(ctx->bl_en_gpio, 1);
			ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
			if (!ctx->desc->init(&dsi_ctx)) {
				ctx->powered = true;
				ctx->bl_ready = KTIME_MAX;
				return 0;
			}
			dsi_ctx.accum_err = 0;
		}
		gpiod_direction_output(ctx->bl_en_gpio, 0);
		gpiod_direction_output(ctx->reset_gpio, 1);
		r63311_power_off(ctx);
	}

	/*
	 * The vendor waits, as hrtimer sleeps: msleep() rounds each of them
	 * up by a tick or two, which Android pays on every screen-on.
	 */
	ret = regulator_enable(ctx->supplies[R63311_VDDIO_SW].consumer);
	if (ret)
		return ret;
	usleep_range(50000, 51000);
	ret = regulator_enable(ctx->supplies[R63311_VDDIO].consumer);
	if (ret)
		goto err_sw;
	usleep_range(10000, 11000);
	ret = regulator_enable(ctx->supplies[R63311_VCI].consumer);
	if (ret)
		goto err_vddio;
	usleep_range(25000, 26000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);

	/* qcom,mdss-dsi-on-command-state = "dsi_lp_mode" */
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ctx->desc->init(&dsi_ctx);
	/* the vendor order: display on, then the sleep out */
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (dsi_ctx.accum_err) {
		r63311_power_off(ctx);
		return dsi_ctx.accum_err;
	}

	ctx->powered = true;
	ctx->bl_ready = KTIME_MAX;	/* set when the video runs */
	return 0;

err_vddio:
	regulator_disable(ctx->supplies[R63311_VDDIO].consumer);
	msleep(50);
err_sw:
	regulator_disable(ctx->supplies[R63311_VDDIO_SW].consumer);
	return ret;
}

/* The host has started the video: brightness writes stick from a few frames on */
static int r63311_enable(struct drm_panel *panel)
{
	struct r63311 *ctx = to_r63311(panel);
	const struct drm_display_mode *m = ctx->desc->mode;
	u32 frame_us = DIV_ROUND_UP(m->htotal * m->vtotal, m->clock / 1000);

	ctx->bl_ready = ktime_add_us(ktime_get(), (u64)frame_us * R63311_BL_STARTUP_FRAMES);
	return 0;
}

/*
 * The off commands go out in HS (qcom,mdss-dsi-off-command-state), which the
 * host can send only while the video still runs: here and not in unprepare().
 */
static int r63311_disable(struct drm_panel *panel)
{
	struct r63311 *ctx = to_r63311(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	cancel_delayed_work_sync(&ctx->bl_work);
	gpiod_set_value_cansleep(ctx->bl_en_gpio, 0);

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 80);
	ctx->off_sent = !dsi_ctx.accum_err;
	return 0;
}

static int r63311_unprepare(struct drm_panel *panel)
{
	struct r63311 *ctx = to_r63311(panel);

	cancel_delayed_work_sync(&ctx->bl_work);
	if (!ctx->off_sent)
		dev_warn(&ctx->dsi->dev, "powering off without the sleep-in\n");
	ctx->off_sent = false;
	ctx->powered = false;
	r63311_power_off(ctx);
	return 0;
}

static int r63311_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, to_r63311(panel)->desc->mode);
}

static const struct drm_panel_funcs r63311_panel_funcs = {
	.prepare = r63311_prepare,
	.enable = r63311_enable,
	.disable = r63311_disable,
	.unprepare = r63311_unprepare,
	.get_modes = r63311_get_modes,
};

static int r63311_bl_update_status(struct backlight_device *bl)
{
	struct r63311 *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 level = min_t(int, backlight_get_brightness(bl), ctx->desc->bl_max);
	ktime_t now = ktime_get();
	int ret;

	/* the vendor sends nothing while the panel is off */
	if (!ctx->powered)
		return 0;

	if (!level) {
		gpiod_set_value_cansleep(ctx->bl_en_gpio, 0);
		return 0;
	}

	if (ktime_before(now, ctx->bl_ready)) {
		if (ctx->bl_ready != KTIME_MAX)
			mod_delayed_work(system_dfl_wq, &ctx->bl_work,
					 usecs_to_jiffies(ktime_us_delta(ctx->bl_ready, now)) + 1);
		return 0;
	}

	/*
	 * The level first and BL_EN after it: until the write the panel still
	 * holds the level of the init sequence, which would flash otherwise.
	 */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, level);
	gpiod_set_value_cansleep(ctx->bl_en_gpio, 1);
	return ret;
}

static const struct backlight_ops r63311_bl_ops = {
	.update_status = r63311_bl_update_status,
};

static void r63311_bl_work(struct work_struct *work)
{
	struct r63311 *ctx = container_of(to_delayed_work(work), struct r63311, bl_work);

	backlight_update_status(ctx->panel.backlight);
}

static const struct of_device_id r63311_of_match[] = {
	{ .compatible = "pantech,ef59-r63311", .data = &r63311_ef59 },
	{ .compatible = "pantech,ef60-r63311", .data = &r63311_ef60 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, r63311_of_match);

static int r63311_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = { .type = BACKLIGHT_RAW };
	struct r63311 *ctx;
	int i, ret;

	ctx = devm_drm_panel_alloc(dev, struct r63311, panel, &r63311_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->desc = of_device_get_match_data(dev);
	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);
	INIT_DELAYED_WORK(&ctx->bl_work, r63311_bl_work);

	for (i = 0; i < R63311_SUPPLIES; i++)
		ctx->supplies[i].supply = r63311_supply_names[i];
	ret = devm_regulator_bulk_get(dev, R63311_SUPPLIES, ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get the supplies\n");

	ctx->bl_en_gpio = devm_gpiod_get(dev, "backlight-enable", GPIOD_ASIS);
	if (IS_ERR(ctx->bl_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->bl_en_gpio),
				     "Failed to get backlight-enable-gpios\n");
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	/*
	 * The boot loader leaves the panel lit with its picture, which the
	 * display driver keeps up to its first commit: take the supplies as
	 * they are, for r63311_prepare() to go on from there.
	 */
	ret = regulator_bulk_enable(R63311_SUPPLIES, ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to take the supplies\n");
	ctx->boot_on = true;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * qcom,mdss-dsi-traffic-mode = "non_burst_sync_event" and h-sync-pulse
	 * (HSA_HE). The vendor sends no EoT packet, but the panel counts a
	 * protocol error in every frame without one.
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_HSE |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	props.max_brightness = ctx->desc->bl_max;
	props.brightness = ctx->desc->bl_default;
	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
							      &r63311_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register the backlight\n");

	ctx->panel.prepare_prev_first = true;
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to the DSI host\n");
	}
	return 0;
}

static void r63311_remove(struct mipi_dsi_device *dsi)
{
	struct r63311 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static struct mipi_dsi_driver r63311_driver = {
	.probe = r63311_probe,
	.remove = r63311_remove,
	.driver = {
		.name = "panel-pantech-r63311",
		.of_match_table = r63311_of_match,
	},
};
module_mipi_dsi_driver(r63311_driver);

MODULE_DESCRIPTION("DRM driver for the R63311 panels of the Pantech MSM8974 phones");
MODULE_LICENSE("GPL");

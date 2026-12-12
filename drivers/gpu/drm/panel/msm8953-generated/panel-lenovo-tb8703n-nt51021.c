// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lenovo TB-8703N AUO NT51021 panel.
 *
 * Initialization, shutdown and timings were transcribed byte-for-byte from
 * the stock 4.9 device tree selected by the bootloader on this tablet.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct tb8703n_nt51021 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *panel_enable_gpio;
	struct gpio_desc *backlight_enable_gpio;
	/* TB8703N-M228: consecutive live-DCS failures; sticky fallback at 3 */
	unsigned int dcs_bl_fails;
};

struct tb8703n_nt51021_cmd {
	u8 data[2];
	u8 delay_ms;
};

static const struct tb8703n_nt51021_cmd tb8703n_nt51021_on_cmds[] = {
	{ { 0x8f, 0xa5 }, 5 },
	{ { 0x01, 0x00 }, 20 },
	{ { 0x8f, 0xa5 }, 0 },
	{ { 0x83, 0xaa }, 0 },
	{ { 0x84, 0x11 }, 0 },
	{ { 0xa9, 0x4b }, 0 },
	{ { 0x83, 0xbb }, 0 },
	{ { 0x84, 0x22 }, 0 },
	{ { 0x96, 0x02 }, 0 },
	{ { 0x90, 0x00 }, 0 },
	{ { 0x91, 0x80 }, 0 },
	{ { 0x94, 0x68 }, 0 },
	{ { 0x95, 0x10 }, 0 },
	{ { 0xa1, 0xff }, 0 },
	{ { 0xa2, 0xfa }, 0 },
	{ { 0xa3, 0xf5 }, 0 },
	{ { 0xa4, 0xf0 }, 0 },
	{ { 0xa5, 0xeb }, 0 },
	{ { 0xa6, 0xe6 }, 0 },
	{ { 0xa7, 0xe1 }, 0 },
	{ { 0xa8, 0xdc }, 0 },
	{ { 0xa9, 0xd7 }, 0 },
	{ { 0xaa, 0xd2 }, 0 },
	{ { 0xab, 0xd2 }, 0 },
	{ { 0xac, 0xd2 }, 0 },
	{ { 0x83, 0x00 }, 0 },
	{ { 0x84, 0x00 }, 0 },
	{ { 0x9f, 0x00 }, 0 },
};

static const u8 tb8703n_nt51021_off_cmds[][2] = {
	{ 0x83, 0xbb },
	{ 0x84, 0x22 },
	{ 0x96, 0x00 },
	{ 0x83, 0x00 },
	{ 0x84, 0x00 },
};

static inline struct tb8703n_nt51021 *
to_tb8703n_nt51021(struct drm_panel *panel)
{
	return container_of(panel, struct tb8703n_nt51021, panel);
}

static int tb8703n_nt51021_on(struct tb8703n_nt51021 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb8703n_nt51021_on_cmds); i++) {
		mipi_dsi_generic_write_multi(&dsi_ctx,
					     tb8703n_nt51021_on_cmds[i].data,
					     sizeof(tb8703n_nt51021_on_cmds[i].data));
		if (tb8703n_nt51021_on_cmds[i].delay_ms)
			mipi_dsi_msleep(&dsi_ctx,
					 tb8703n_nt51021_on_cmds[i].delay_ms);
	}

	return dsi_ctx.accum_err;
}

static int tb8703n_nt51021_off(struct tb8703n_nt51021 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tb8703n_nt51021_off_cmds); i++)
		mipi_dsi_generic_write_multi(&dsi_ctx, tb8703n_nt51021_off_cmds[i],
					     sizeof(tb8703n_nt51021_off_cmds[i]));
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int tb8703n_nt51021_prepare(struct drm_panel *panel)
{
	struct tb8703n_nt51021 *ctx = to_tb8703n_nt51021(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	dev_info(dev, "TB8703N-M47: prepare, asserting LCD enable\n");
	gpiod_set_value_cansleep(ctx->panel_enable_gpio, 1);
	msleep(20);

	ret = tb8703n_nt51021_on(ctx);
	if (ret < 0) {
		dev_err(dev, "failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->panel_enable_gpio, 0);
	} else {
		dev_info(dev, "TB8703N-M47: panel initialization complete\n");
	}

	return ret;
}

static int tb8703n_nt51021_unprepare(struct drm_panel *panel)
{
	struct tb8703n_nt51021 *ctx = to_tb8703n_nt51021(panel);
	int ret;

	ret = tb8703n_nt51021_off(ctx);
	gpiod_set_value_cansleep(ctx->panel_enable_gpio, 0);

	return ret;
}

static int tb8703n_nt51021_enable(struct drm_panel *panel)
{
	struct tb8703n_nt51021 *ctx = to_tb8703n_nt51021(panel);

	gpiod_set_value_cansleep(ctx->backlight_enable_gpio, 1);
	backlight_enable(panel->backlight);
	dev_info(&ctx->dsi->dev, "TB8703N-M47: panel backlight enabled\n");

	return 0;
}

static int tb8703n_nt51021_disable(struct drm_panel *panel)
{
	struct tb8703n_nt51021 *ctx = to_tb8703n_nt51021(panel);

	backlight_disable(panel->backlight);
	gpiod_set_value_cansleep(ctx->backlight_enable_gpio, 0);

	return 0;
}

static const struct drm_display_mode tb8703n_nt51021_mode = {
	.clock = (1200 + 60 + 1 + 32) * (1920 + 15 + 1 + 15) * 60 / 1000,
	.hdisplay = 1200,
	.hsync_start = 1200 + 60,
	.hsync_end = 1200 + 60 + 1,
	.htotal = 1200 + 60 + 1 + 32,
	.vdisplay = 1920,
	.vsync_start = 1920 + 15,
	.vsync_end = 1920 + 15 + 1,
	.vtotal = 1920 + 15 + 1 + 15,
	.width_mm = 108,
	.height_mm = 172,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int tb8703n_nt51021_get_modes(struct drm_panel *panel,
					    struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
					    &tb8703n_nt51021_mode);
}

static const struct drm_panel_funcs tb8703n_nt51021_panel_funcs = {
	.prepare = tb8703n_nt51021_prepare,
	.unprepare = tb8703n_nt51021_unprepare,
	.enable = tb8703n_nt51021_enable,
	.disable = tb8703n_nt51021_disable,
	.get_modes = tb8703n_nt51021_get_modes,
};

/*
 * Stock 4.9 mdss_dsi_panel.c (CONFIG_MACH_LENOVO_TB8703) drives brightness
 * with vendor DCS 0x9F + one parameter byte — not MIPI_DCS 0x51.  M228 sent
 * 0x51; the handoff TX path reported success but the panel ignored it.
 */
#define TB8703N_DCS_BRIGHTNESS	0x9f

static u8 tb8703n_panel_brightness_level(u16 brightness)
{
	if (!brightness)
		return 0;
	if (brightness < 1)
		brightness = 1;
	if (brightness != 1)
		brightness = brightness * 6 / 10;
	return brightness & 0xff;
}

static int tb8703n_nt51021_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	u8 lvl = tb8703n_panel_brightness_level(brightness);
	int ret;

	/*
	 * TB8703N-M177: under the TB8703N-M49 simplefb deferral there is
	 * never a modeset, so dsi_host_transfer() rejects every DCS message
	 * with -EINVAL ("Clock calculation relies on mode_set").  M228 added
	 * dsi_host_handoff_transfer() so vendor DCS can ride BLLP on the live
	 * link.  GPIO46 (platform-bklight-en-gpio) remains the physical on/off
	 * gate; dimming is in the panel IC via DCS 0x9F (stock bl_ctrl_dcs).
	 */
	if (strstr(saved_command_line, "lk2nd.pass-simplefb") &&
	    !strstr(saved_command_line, "lk2nd.m102=1")) {
		struct tb8703n_nt51021 *ctx = mipi_dsi_get_drvdata(dsi);

		if (ctx->dcs_bl_fails < 3) {
			dsi->mode_flags |= MIPI_DSI_MODE_LPM;
			ret = mipi_dsi_dcs_write(dsi, TB8703N_DCS_BRIGHTNESS,
						 &lvl, 1);
			if (ret >= 0) {
				ctx->dcs_bl_fails = 0;
				dev_info(&dsi->dev,
					 "TB8703N-M237: DCS 0x9F brightness %u -> panel %u accepted\n",
					 brightness, lvl);
				return gpiod_direction_output(
					ctx->backlight_enable_gpio,
					brightness ? 1 : 0);
			}
			ctx->dcs_bl_fails++;
			dev_warn(&dsi->dev,
				 "TB8703N-M237: live DCS 0x9F failed (%d), fail %u/3\n",
				 ret, ctx->dcs_bl_fails);
		}

		return gpiod_direction_output(ctx->backlight_enable_gpio,
					      brightness ? 1 : 0);
	}

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	return mipi_dsi_dcs_write(dsi, TB8703N_DCS_BRIGHTNESS, &lvl, 1);
}

static const struct backlight_ops tb8703n_nt51021_bl_ops = {
	.update_status = tb8703n_nt51021_bl_update_status,
};

static struct backlight_device *
tb8703n_nt51021_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 255,
		.max_brightness = 255,
	};

	/*
	 * TB8703N-M175: Android's lights HAL only scans for well-known
	 * backlight names ("backlight", "panel0-backlight"); the default
	 * dev_name() would be "1a94000.dsi.0", leaving the panel backlight
	 * stuck at the lk2nd-handoff level (screen-off looks like a lit
	 * black panel, brightness slider inert).
	 */
	return devm_backlight_device_register(dev, "panel0-backlight", dev,
					      dsi, &tb8703n_nt51021_bl_ops,
					      &props);
}

static int tb8703n_nt51021_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct tb8703n_nt51021 *ctx;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	/*
	 * lk2nd hands over a live simplefb scanout. Do not blank its panel rail
	 * while this driver probes: Android's legacy composer path has not yet
	 * issued a DRM modeset. prepare()/disable() retain explicit ownership once
	 * a real KMS client activates the panel.
	 */
	ctx->panel_enable_gpio = devm_gpiod_get(dev, "panel-enable", GPIOD_ASIS);
	if (IS_ERR(ctx->panel_enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->panel_enable_gpio),
				     "failed to get panel-enable-gpios\n");

	ctx->backlight_enable_gpio = devm_gpiod_get(dev, "backlight-enable",
						    GPIOD_ASIS);
	if (IS_ERR(ctx->backlight_enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->backlight_enable_gpio),
				     "failed to get backlight-enable-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_HSE | MIPI_DSI_MODE_LPM;
	dev_info(dev, "TB8703N-M48: preserving lk2nd panel state during probe\n");

	drm_panel_init(&ctx->panel, dev, &tb8703n_nt51021_panel_funcs,
		       DRM_MODE_CONNECTOR_DSI);

	ctx->panel.backlight = tb8703n_nt51021_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	drm_panel_add(&ctx->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}
	dev_info(dev, "TB8703N-M47: attached to DSI host\n");

	return 0;
}

static void tb8703n_nt51021_remove(struct mipi_dsi_device *dsi)
{
	struct tb8703n_nt51021 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id tb8703n_nt51021_of_match[] = {
	{ .compatible = "lenovo,tb8703n-auont51021" },
	{ }
};
MODULE_DEVICE_TABLE(of, tb8703n_nt51021_of_match);

static struct mipi_dsi_driver tb8703n_nt51021_driver = {
	.probe = tb8703n_nt51021_probe,
	.remove = tb8703n_nt51021_remove,
	.driver = {
		.name = "panel-lenovo-tb8703n-nt51021",
		.of_match_table = tb8703n_nt51021_of_match,
	},
};
module_mipi_dsi_driver(tb8703n_nt51021_driver);

MODULE_DESCRIPTION("Lenovo TB-8703N AUO NT51021 DRM panel driver");
MODULE_LICENSE("GPL");

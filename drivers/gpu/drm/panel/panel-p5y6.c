// SPDX-License-Identifier: GPL-2.0-only
/*
 * Teclast P30 (P5Y6) ER88577 800x1280 MIPI-DSI panel driver.
 *
 * Preserves LK display state on initial boot handoff. When p30_real_power=1,
 * disable/unprepare cuts panel rails & GPIOs in stock order and prepare/enable
 * cold-initializes the ER88577 with the stock 25-command DSI sequence.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

static bool p30_real_power;
module_param(p30_real_power, bool, 0644);
MODULE_PARM_DESC(p30_real_power, "Enable real ER88577 power-off and cold re-init");

struct p30_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *power;
	struct regulator *vddldo1;
	struct gpio_desc *avdd;
	struct gpio_desc *avee;
	struct gpio_desc *vddio;
	struct gpio_desc *vsp;
	struct gpio_desc *vsn;
	struct gpio_desc *reset;
	bool handoff_active;
	bool power_enabled;
};

static inline struct p30_panel *to_p30_panel(struct drm_panel *panel)
{
	return container_of(panel, struct p30_panel, panel);
}

static const struct drm_display_mode mode = {
	.clock = 76800,
	.hdisplay = 800, .hsync_start = 880, .hsync_end = 900, .htotal = 980,
	.vdisplay = 1280, .vsync_start = 1300, .vsync_end = 1304, .vtotal = 1316,
	.width_mm = 135,
	.height_mm = 216,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static void p30_er88577_init_seq(struct p30_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0xab, 0xba);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe1, 0xba, 0xab);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x10, 0x01, 0x47, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb2, 0x0c, 0x14, 0x04, 0x50,
				     0x50, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x56, 0x53, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb4, 0x33, 0x30, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb6, 0xb0, 0x00, 0x00, 0x10,
				     0x00, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0x26, 0x12, 0x29, 0x49,
				     0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9,
				     0x7c, 0x68, 0x59, 0x4e, 0x4d, 0x3e, 0x43,
				     0x2d, 0x45, 0x43, 0x41, 0x5d, 0x4a, 0x50,
				     0x42, 0x3d, 0x30, 0x1f, 0x06, 0x7c, 0x68,
				     0x59, 0x4e, 0x4d, 0x3e, 0x43, 0x2d, 0x45,
				     0x43, 0x41, 0x5d, 0x4a, 0x50, 0x42, 0x3d,
				     0x30, 0x1f, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc0,
				     0xcc, 0x76, 0x23, 0x45, 0x44, 0x44, 0x44,
				     0x44, 0x80, 0x04, 0x78, 0x04, 0x0f, 0x00,
				     0x00, 0xc1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc1,
				     0x54, 0x94, 0x02, 0x85, 0x80, 0x04, 0x78,
				     0x04, 0x54, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc2,
				     0x17, 0x09, 0x08, 0x89, 0x08, 0x11, 0x22,
				     0x20, 0x44, 0xda, 0x18, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3,
				     0x87, 0x47, 0x05, 0x05, 0x1c, 0x1c, 0x1d,
				     0x1d, 0x1e, 0x1e, 0x1f, 0x1f, 0x0f, 0x0f,
				     0x0d, 0x0d, 0x13, 0x13, 0x11, 0x11, 0x24,
				     0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc4,
				     0x06, 0x06, 0x04, 0x04, 0x1c, 0x1c, 0x1d,
				     0x1d, 0x1e, 0x1e, 0x1f, 0x1f, 0x0e, 0x0e,
				     0x0c, 0x0c, 0x12, 0x12, 0x10, 0x10, 0x24,
				     0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc6, 0x3a, 0x42);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x21, 0x00, 0x31, 0x42,
				     0x34, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0xcb, 0x43);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcd, 0x0e, 0x41, 0x41, 0x20,
				     0x19, 0x6b, 0x06, 0xb3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0xe3, 0x2b, 0x38, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x00, 0x01, 0x00, 0x0e,
				     0x04, 0x44, 0x08, 0x10, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x00, 0x01, 0xff, 0xff,
				     0xff, 0xff, 0xff, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x12, 0x03, 0x20, 0x00,
				     0xff);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x11);
	mipi_dsi_msleep(&dsi_ctx, 150);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x29);
	mipi_dsi_msleep(&dsi_ctx, 20);
}

static int p30_prepare(struct drm_panel *panel)
{
	struct p30_panel *ctx = to_p30_panel(panel);
	int ret;

	if (ctx->handoff_active || !p30_real_power) {
		ctx->handoff_active = false;
		return 0;
	}

	if (!ctx->power_enabled) {
		if (ctx->power) {
			ret = regulator_enable(ctx->power);
			if (ret)
				dev_err(&ctx->dsi->dev, "power enable failed: %d\n", ret);
		}
		if (ctx->vddldo1) {
			ret = regulator_enable(ctx->vddldo1);
			if (ret)
				dev_err(&ctx->dsi->dev, "vddldo1 enable failed: %d\n", ret);
		}
		ctx->power_enabled = true;
	}

	if (ctx->avdd) {
		gpiod_direction_output(ctx->avdd, 1);
		msleep(5);
	}
	if (ctx->vddio) {
		gpiod_direction_output(ctx->vddio, 1);
		msleep(10);
	}
	if (ctx->avee) {
		gpiod_direction_output(ctx->avee, 1);
		msleep(5);
	}
	if (ctx->vsp) {
		gpiod_direction_output(ctx->vsp, 1);
		msleep(5);
	}
	if (ctx->vsn) {
		gpiod_direction_output(ctx->vsn, 1);
		msleep(5);
	}
	if (ctx->reset) {
		gpiod_direction_output(ctx->reset, 1);
		msleep(15);
		gpiod_direction_output(ctx->reset, 0);
		msleep(15);
		gpiod_direction_output(ctx->reset, 1);
		msleep(20);
	}

	p30_er88577_init_seq(ctx);
	dev_info(&ctx->dsi->dev, "ER88577 cold init complete\n");
	return 0;
}

static int p30_disable(struct drm_panel *panel)
{
	struct p30_panel *ctx = to_p30_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!p30_real_power)
		return 0;

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x28);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x10);
	mipi_dsi_msleep(&dsi_ctx, 120);
	return 0;
}

static int p30_unprepare(struct drm_panel *panel)
{
	struct p30_panel *ctx = to_p30_panel(panel);

	ctx->handoff_active = false;
	if (!p30_real_power)
		return 0;

	if (ctx->avee) {
		gpiod_direction_output(ctx->avee, 0);
		msleep(5);
	}
	if (ctx->vddio) {
		gpiod_direction_output(ctx->vddio, 0);
		msleep(10);
	}
	if (ctx->power_enabled) {
		if (ctx->power)
			regulator_disable(ctx->power);
		if (ctx->vddldo1)
			regulator_disable(ctx->vddldo1);
		ctx->power_enabled = false;
	}
	if (ctx->vsp) {
		gpiod_direction_output(ctx->vsp, 0);
		msleep(5);
	}
	if (ctx->vsn) {
		gpiod_direction_output(ctx->vsn, 0);
		msleep(5);
	}
	if (ctx->avdd) {
		gpiod_direction_output(ctx->avdd, 0);
		msleep(5);
	}
	if (ctx->reset) {
		gpiod_direction_output(ctx->reset, 0);
		msleep(5);
	}
	dev_info(&ctx->dsi->dev, "ER88577 powered off\n");
	return 0;
}

static int p30_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &mode);
}

static const struct drm_panel_funcs p30_funcs = {
	.prepare = p30_prepare,
	.disable = p30_disable,
	.unprepare = p30_unprepare,
	.get_modes = p30_modes,
};

static int p30_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct p30_panel *ctx;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dsi = dsi;
	ctx->handoff_active = true;

	drm_panel_init(&ctx->panel, dev, &p30_funcs, DRM_MODE_CONNECTOR_DSI);
	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get panel backlight\n");

	ctx->power = devm_regulator_get_optional(dev, "power");
	if (IS_ERR(ctx->power)) {
		if (PTR_ERR(ctx->power) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ctx->power = NULL;
	}
	ctx->vddldo1 = devm_regulator_get_optional(dev, "vddldo1");
	if (IS_ERR(ctx->vddldo1)) {
		if (PTR_ERR(ctx->vddldo1) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ctx->vddldo1 = NULL;
	}
	if (ctx->power)
		regulator_enable(ctx->power);
	if (ctx->vddldo1)
		regulator_enable(ctx->vddldo1);
	if (ctx->power || ctx->vddldo1)
		ctx->power_enabled = true;

	ctx->avdd = devm_gpiod_get_optional(dev, "avdd", GPIOD_ASIS);
	if (IS_ERR(ctx->avdd))
		return PTR_ERR(ctx->avdd);
	ctx->avee = devm_gpiod_get_optional(dev, "avee", GPIOD_ASIS);
	if (IS_ERR(ctx->avee))
		return PTR_ERR(ctx->avee);
	ctx->vddio = devm_gpiod_get_optional(dev, "vddio", GPIOD_ASIS);
	if (IS_ERR(ctx->vddio))
		return PTR_ERR(ctx->vddio);
	ctx->vsp = devm_gpiod_get_optional(dev, "vsp", GPIOD_ASIS);
	if (IS_ERR(ctx->vsp))
		return PTR_ERR(ctx->vsp);
	ctx->vsn = devm_gpiod_get_optional(dev, "vsn", GPIOD_ASIS);
	if (IS_ERR(ctx->vsn))
		return PTR_ERR(ctx->vsn);
	ctx->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return PTR_ERR(ctx->reset);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST;
	dsi->hs_rate = 552000000;
	dsi->lp_rate = 20000000;

	ctx->panel.prepare_prev_first = true;
	mipi_dsi_set_drvdata(dsi, ctx);
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&ctx->panel);
	return ret;
}

static void p30_remove(struct mipi_dsi_device *dsi)
{
	struct p30_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id p30_ids[] = {
	{ .compatible = "teclast,p5y6-er88577-handoff" },
	{}
};
MODULE_DEVICE_TABLE(of, p30_ids);

static struct mipi_dsi_driver p30_driver = {
	.probe = p30_probe,
	.remove = p30_remove,
	.driver = {
		.name = "p5y6-er88577",
		.of_match_table = p30_ids,
	},
};
module_mipi_dsi_driver(p30_driver);
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Raydium RM69220 AMOLED panel (Nothing Phone 3a Lite / galaxian)
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/goodix_fp_notify.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

#define RM69220_WIDTH		1080
#define RM69220_HEIGHT		2392
#define RM69220_MAX_BRIGHTNESS	4095

struct rm69220_cmd {
	bool gen;
	u8 len;
	u8 delay_ms;
	u8 data[16];
};

struct rm69220_variant {
	const struct drm_display_mode *mode_60;
	const struct drm_display_mode *mode_120;
	const struct rm69220_cmd *init_cmds;
	size_t num_init_cmds;
	unsigned long hs_rate;
};

struct rm69220 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	struct backlight_device *backlight;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vddi_en_gpio;
	struct gpio_desc *dvdd_en_gpio;
	struct gpio_desc *vci_en_gpio;
	const struct rm69220_variant *variant;
	struct mutex lock;
	u32 refresh_rate;
	bool handoff_done;
	bool prepared;
	bool enabled;
	bool lhbm_en;
	bool fp_status;
	bool lhbm_wanted;
	bool ui_ready;
	u8 ui_status;
	struct delayed_work ui_ready_work;
	u16 current_bl;
	struct kobject *fp_kobj;
	struct platform_device *display_id_pdev;
};

static struct rm69220 *g_rm69220;

static inline struct rm69220 *to_rm69220(struct drm_panel *panel)
{
	return container_of(panel, struct rm69220, panel);
}

static const struct rm69220_cmd rm69220_boe_init_cmds[] = {
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x76 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9a, 0x10 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9b, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x77 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9a, 0x10 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9b, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x78 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9a, 0x10 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9b, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x79 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9a, 0xf0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9b, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x74 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x1a, 0xe0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x1b, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9b, 0x9b } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xa0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x66, 0x06 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x49 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x87, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3f, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xa0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x04, 0x07 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4b, 0x40 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4d, 0x40 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x40 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc0, 0x36 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xbf, 0x87 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xa1 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x58, 0x67 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x75, 0xa7 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0xad, 0x58 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0xae, 0x09 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x2f, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd4 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x61, 0x08 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0xa2, 0x04 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfa, 0x01 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd2 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x97, 0x08 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x36, 0x11 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x39, 0x89 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3a, 0x30 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3b, 0x80 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3d, 0x09 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3f, 0x58 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x40, 0x04 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x41, 0x38 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x42, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x43, 0x0d } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x44, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x45, 0x1c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x46, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x47, 0x1c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x48, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x49, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4a, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4b, 0x0e } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4d, 0x20 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4e, 0x01 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4f, 0x39 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x50, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x51, 0x07 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x53, 0x0c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x54, 0x08 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x55, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x56, 0x07 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x58, 0xd3 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x59, 0x18 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5a, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5b, 0x10 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5c, 0xf0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5d, 0x03 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5e, 0x0c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5f, 0x20 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x60, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x61, 0x06 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x62, 0x0b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x63, 0x0b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x64, 0x33 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x65, 0x0e } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x66, 0x1c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x67, 0x2a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x68, 0x38 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x69, 0x46 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6a, 0x54 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6b, 0x62 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6c, 0x69 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6d, 0x70 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6e, 0x77 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6f, 0x79 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x70, 0x7b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x71, 0x7d } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x72, 0x7e } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x73, 0x01 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x74, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x75, 0x01 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x76, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x77, 0x09 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x78, 0x40 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x79, 0x09 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7a, 0xbe } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7b, 0x19 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7c, 0xfc } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7d, 0x19 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7e, 0xfa } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7f, 0x19 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x80, 0xf8 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x81, 0x1a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x82, 0x38 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x83, 0x1a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x84, 0x78 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x85, 0x1a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x86, 0xb6 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x87, 0x2a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x88, 0xf6 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x89, 0x2b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8a, 0x34 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8b, 0x2b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8c, 0x74 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8d, 0x3b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8e, 0x74 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8f, 0x6b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x90, 0xf4 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x91, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x92, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x93, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x94, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x95, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x96, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xa0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x06, 0x76 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7c, 0x15 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x11, 0x75 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x92, 0x03 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x42 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x17, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd4 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x40, 0x03 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xfd } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x80, 0x04 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x83, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xa1 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x74, 0x70 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc3, 0x83 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc4, 0xff } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc5, 0x7f } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfa, 0x01 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc1, 0x03 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc2, 0x03 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x35, 0x00 } },
	{ .gen = false, .len = 3, .delay_ms = 0, .data = { 0x51, 0x00, 0x03 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x00 } },
	{ .gen = false, .len = 1, .delay_ms = 120, .data = { 0x11 } },
	{ .gen = false, .len = 1, .delay_ms = 0, .data = { 0x29 } },
};

static const struct rm69220_cmd rm69220_vxn_init_cmds[] = {
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x9b, 0x9b } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x2f, 0x07 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0xd2 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x97, 0x08 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x36, 0x11 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x39, 0x89 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3a, 0x30 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3b, 0x80 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3d, 0x09 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x3f, 0x58 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x40, 0x04 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x41, 0x38 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x42, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x43, 0x0d } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x44, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x45, 0x1c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x46, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x47, 0x1c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x48, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x49, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4a, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4b, 0x0e } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4d, 0x20 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4e, 0x01 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x4f, 0x39 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x50, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x51, 0x07 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x53, 0x0c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x54, 0x08 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x55, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x56, 0x07 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x58, 0xd3 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x59, 0x18 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5a, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5b, 0x10 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5c, 0xf0 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5d, 0x03 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5e, 0x0c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x5f, 0x20 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x60, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x61, 0x06 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x62, 0x0b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x63, 0x0b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x64, 0x33 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x65, 0x0e } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x66, 0x1c } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x67, 0x2a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x68, 0x38 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x69, 0x46 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6a, 0x54 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6b, 0x62 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6c, 0x69 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6d, 0x70 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6e, 0x77 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x6f, 0x79 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x70, 0x7b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x71, 0x7d } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x72, 0x7e } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x73, 0x01 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x74, 0x02 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x75, 0x01 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x76, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x77, 0x09 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x78, 0x40 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x79, 0x09 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7a, 0xbe } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7b, 0x19 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7c, 0xfc } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7d, 0x19 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7e, 0xfa } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x7f, 0x19 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x80, 0xf8 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x81, 0x1a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x82, 0x38 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x83, 0x1a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x84, 0x78 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x85, 0x1a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x86, 0xb6 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x87, 0x2a } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x88, 0xf6 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x89, 0x2b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8a, 0x34 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8b, 0x2b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8c, 0x74 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8d, 0x3b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8e, 0x74 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x8f, 0x6b } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x90, 0xf4 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x91, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x92, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x93, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x94, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x95, 0x00 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x96, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfa, 0x01 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xfe, 0x00 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc1, 0x03 } },
	{ .gen = true, .len = 2, .delay_ms = 0, .data = { 0xc2, 0x03 } },
	{ .gen = false, .len = 2, .delay_ms = 0, .data = { 0x35, 0x00 } },
	{ .gen = false, .len = 1, .delay_ms = 120, .data = { 0x11 } },
	{ .gen = false, .len = 1, .delay_ms = 0, .data = { 0x29 } },
};

static const struct drm_display_mode rm69220_boe_mode_60 = {
	.clock = 342874,
	.hdisplay = 1080,
	.hsync_start = 1102,
	.hsync_end = 1106,
	.htotal = 1142,
	.vdisplay = 2392,
	.vsync_start = 4948,
	.vsync_end = 4952,
	.vtotal = 5004,
	.width_mm = 70,
	.height_mm = 155,
};

static const struct drm_display_mode rm69220_boe_mode_120 = {
	.clock = 345340,
	.hdisplay = 1080,
	.hsync_start = 1102,
	.hsync_end = 1106,
	.htotal = 1142,
	.vdisplay = 2392,
	.vsync_start = 2464,
	.vsync_end = 2468,
	.vtotal = 2520,
	.width_mm = 70,
	.height_mm = 155,
};

static const struct drm_display_mode rm69220_vxn_mode_60 = {
	.clock = 367719,
	.hdisplay = 1080,
	.hsync_start = 1188,
	.hsync_end = 1192,
	.htotal = 1216,
	.vdisplay = 2392,
	.vsync_start = 5020,
	.vsync_end = 5024,
	.vtotal = 5040,
	.width_mm = 70,
	.height_mm = 155,
};

static const struct drm_display_mode rm69220_vxn_mode_120 = {
	.clock = 367719,
	.hdisplay = 1080,
	.hsync_start = 1188,
	.hsync_end = 1192,
	.htotal = 1216,
	.vdisplay = 2392,
	.vsync_start = 2500,
	.vsync_end = 2504,
	.vtotal = 2520,
	.width_mm = 70,
	.height_mm = 155,
};

static const struct rm69220_variant rm69220_boe_variant = {
	.mode_60 = &rm69220_boe_mode_60,
	.mode_120 = &rm69220_boe_mode_120,
	.init_cmds = rm69220_boe_init_cmds,
	.num_init_cmds = ARRAY_SIZE(rm69220_boe_init_cmds),
	.hs_rate = 885000000,
};

static const struct rm69220_variant rm69220_vxn_variant = {
	.mode_60 = &rm69220_vxn_mode_60,
	.mode_120 = &rm69220_vxn_mode_120,
	.init_cmds = rm69220_vxn_init_cmds,
	.num_init_cmds = ARRAY_SIZE(rm69220_vxn_init_cmds),
	.hs_rate = 1038000000,
};

static void rm69220_power_off(struct rm69220 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 5000);
	gpiod_set_value_cansleep(ctx->vci_en_gpio, 0);
	usleep_range(1000, 5000);
	gpiod_set_value_cansleep(ctx->dvdd_en_gpio, 0);
	usleep_range(1000, 5000);
	gpiod_set_value_cansleep(ctx->vddi_en_gpio, 0);
}

static void rm69220_reset(struct rm69220 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
}

static int rm69220_set_brightness(struct rm69220 *ctx, u16 brightness)
{
	static const u8 page0[] = { 0xfe, 0x00 };
	u8 cmd[3] = { 0x51, (brightness >> 8) & 0x0f, brightness & 0xff };
	int ret;

	if (brightness > RM69220_MAX_BRIGHTNESS)
		brightness = RM69220_MAX_BRIGHTNESS;
	cmd[1] = (brightness >> 8) & 0x0f;
	cmd[2] = brightness & 0xff;
	mipi_dsi_dcs_write_buffer(ctx->dsi, page0, sizeof(page0));
	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, cmd, sizeof(cmd));
	if (ret >= 0)
		ctx->current_bl = brightness;
	return ret < 0 ? ret : 0;
}

static void rm69220_ui_ready_work(struct work_struct *work)
{
	struct rm69220 *ctx = container_of(to_delayed_work(work), struct rm69220, ui_ready_work);
	bool notify = false;

	mutex_lock(&ctx->lock);
	if (ctx->prepared && ctx->lhbm_en && ctx->ui_status == 2 && !ctx->ui_ready) {
		ctx->ui_ready = true;
		notify = true;
	}
	mutex_unlock(&ctx->lock);
	if (notify)
		goodix_fp_notify_ui(true);
}

static int rm69220_set_lhbm(struct rm69220 *ctx, bool en)
{
	static const u8 page0[] = { 0xfe, 0x00 };
	static const u8 lhbm_on_rate[] = { 0x2f, 0x07 };
	static const u8 lhbm_on_cmd[] = { 0x83, 0x01 };
	static const u8 lhbm_off_cmd[] = { 0x83, 0x00 };
	u8 lhbm_off_rate[2] = { 0x2f, ctx->refresh_rate == 120 ? 0x05 : 0x07 };

	ctx->lhbm_wanted = en;
	if (!ctx->prepared || ctx->lhbm_en == en)
		return 0;

	mipi_dsi_dcs_write_buffer(ctx->dsi, page0, sizeof(page0));
	if (en) {
		mipi_dsi_dcs_write_buffer(ctx->dsi, lhbm_on_rate, sizeof(lhbm_on_rate));
		mipi_dsi_dcs_write_buffer(ctx->dsi, lhbm_on_cmd, sizeof(lhbm_on_cmd));
	} else {
		mipi_dsi_dcs_write_buffer(ctx->dsi, lhbm_off_cmd, sizeof(lhbm_off_cmd));
		mipi_dsi_dcs_write_buffer(ctx->dsi, lhbm_off_rate, sizeof(lhbm_off_rate));
	}
	ctx->lhbm_en = en;
	return 0;
}

void rm69220_lhbm_control(bool en)
{
	struct rm69220 *ctx = g_rm69220;
	bool notify_off = false;

	if (!ctx)
		return;
	mutex_lock(&ctx->lock);
	if (en) {
		ctx->ui_status = 2;
		rm69220_set_lhbm(ctx, true);
		if (!ctx->ui_ready)
			mod_delayed_work(system_dfl_wq, &ctx->ui_ready_work, msecs_to_jiffies(16));
	} else {
		cancel_delayed_work(&ctx->ui_ready_work);
		if (ctx->ui_ready) {
			ctx->ui_ready = false;
			notify_off = true;
		}
		ctx->ui_status = 0;
		rm69220_set_lhbm(ctx, false);
	}
	mutex_unlock(&ctx->lock);
	if (notify_off)
		goodix_fp_notify_ui(false);
}
EXPORT_SYMBOL_GPL(rm69220_lhbm_control);

static ssize_t fp_status_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct rm69220 *ctx = g_rm69220;

	return sysfs_emit(buf, "hbm state: %d\n", ctx ? ctx->lhbm_en : 0);
}

/* Written by Goodix HAL on finger down/up; actual HBM is synchronized via ui_status. */
static ssize_t fp_status_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	struct rm69220 *ctx = g_rm69220;
	unsigned long val;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = kstrtoul(buf, 0, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->fp_status = (val != 0);
	mutex_unlock(&ctx->lock);
	return count;
}

static struct kobj_attribute rm69220_fp_status_attr =
	__ATTR(fp_status, 0664, fp_status_show, fp_status_store);

static ssize_t ui_status_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct rm69220 *ctx = g_rm69220;
	u16 bl = 0;

	if (ctx)
		bl = ctx->backlight ? ctx->backlight->props.brightness : ctx->current_bl;
	return sysfs_emit(buf, "%u\n", bl);
}

/*
 * Written by drm_hwcomposer synchronously with atomic commit:
 *   0 = normal display (HBM off, UI ready off)
 *   1 = UDFPS dim layer visible (HBM on, UI ready off)
 *   2 = UDFPS illumination dot visible (HBM on, UI ready after 1 VSync)
 */
static ssize_t ui_status_store(struct kobject *kobj, struct kobj_attribute *attr,
			       const char *buf, size_t count)
{
	struct rm69220 *ctx = g_rm69220;
	unsigned long val;
	bool notify_off = false;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = kstrtoul(buf, 0, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->ui_status = val > 2 ? 2 : (u8)val;
	if (ctx->ui_status == 0) {
		cancel_delayed_work(&ctx->ui_ready_work);
		if (ctx->ui_ready) {
			ctx->ui_ready = false;
			notify_off = true;
		}
		rm69220_set_lhbm(ctx, false);
	} else if (ctx->ui_status == 1) {
		cancel_delayed_work(&ctx->ui_ready_work);
		if (ctx->ui_ready) {
			ctx->ui_ready = false;
			notify_off = true;
		}
		rm69220_set_lhbm(ctx, true);
	} else {
		rm69220_set_lhbm(ctx, true);
		if (!ctx->ui_ready)
			mod_delayed_work(system_dfl_wq, &ctx->ui_ready_work, msecs_to_jiffies(16));
	}
	mutex_unlock(&ctx->lock);
	if (notify_off)
		goodix_fp_notify_ui(false);
	return count;
}

static struct kobj_attribute rm69220_ui_status_attr =
	__ATTR(ui_status, 0664, ui_status_show, ui_status_store);

static ssize_t brightnessid_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rm69220 *ctx = g_rm69220;

	return sysfs_emit(buf, "%u\n", ctx ? ctx->current_bl : 0);
}

static ssize_t brightnessid_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct rm69220 *ctx = g_rm69220;
	unsigned int val;
	int ret;

	if (!ctx)
		return -ENODEV;

	ret = kstrtouint(buf, 10, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	if (ctx->prepared)
		rm69220_set_brightness(ctx, val);
	mutex_unlock(&ctx->lock);
	return count;
}

static DEVICE_ATTR_RW(brightnessid);

static int rm69220_prepare(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);
	static const u8 page0[] = { 0xfe, 0x00 };
	u8 rate_cmd[2] = { 0x2f, 0x05 };

	mutex_lock(&ctx->lock);
	if (ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	if (ctx->connector && ctx->connector->state &&
	    ctx->connector->state->crtc && ctx->connector->state->crtc->state) {
		int vrefresh = drm_mode_vrefresh(&ctx->connector->state->crtc->state->adjusted_mode);
		if (vrefresh >= 90)
			ctx->refresh_rate = 120;
		else if (vrefresh > 0)
			ctx->refresh_rate = 60;
	}
	rate_cmd[1] = ctx->refresh_rate == 120 ? 0x05 : 0x07;

	if (!ctx->handoff_done) {
		mipi_dsi_dcs_set_display_off(ctx->dsi);
		msleep(20);
		ctx->handoff_done = true;
	}

	mipi_dsi_generic_write(ctx->dsi, page0, sizeof(page0));
	mipi_dsi_dcs_write_buffer(ctx->dsi, rate_cmd, sizeof(rate_cmd));
	mipi_dsi_dcs_exit_sleep_mode(ctx->dsi);
	msleep(120);
	mipi_dsi_dcs_set_display_on(ctx->dsi);
	rm69220_set_brightness(ctx, ctx->backlight->props.brightness);

	ctx->prepared = true;
	ctx->enabled = false;
	ctx->lhbm_en = false;
	if (ctx->lhbm_wanted) {
		rm69220_set_lhbm(ctx, true);
		if (ctx->ui_status == 2 && !ctx->ui_ready)
			mod_delayed_work(system_dfl_wq, &ctx->ui_ready_work, msecs_to_jiffies(16));
	}
	mutex_unlock(&ctx->lock);
	goodix_fp_notify_screen(true);
	return 0;
}

static int rm69220_enable(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);

	if (ctx->enabled)
		return 0;

	ctx->enabled = true;
	return backlight_enable(ctx->backlight);
}

static int rm69220_disable(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);
	int ret;

	if (!ctx->enabled)
		return 0;

	ret = backlight_disable(ctx->backlight);
	ctx->enabled = false;
	return ret;
}

static int rm69220_unprepare(struct drm_panel *panel)
{
	struct rm69220 *ctx = to_rm69220(panel);

	mutex_lock(&ctx->lock);
	if (!ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	cancel_delayed_work(&ctx->ui_ready_work);
	ctx->ui_ready = false;
	ctx->ui_status = 0;
	ctx->lhbm_wanted = false;
	ctx->lhbm_en = false;
	ctx->prepared = false;
	mipi_dsi_dcs_set_display_off(ctx->dsi);
	msleep(20);
	/* Keep lk_a rail and sleep state intact across blank/unprepare */
	mutex_unlock(&ctx->lock);
	goodix_fp_notify_screen(false);
	return 0;
}

static int rm69220_add_mode(struct drm_connector *connector,
			    const struct drm_display_mode *src,
			    bool preferred)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, src);
	if (!mode)
		return 0;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | (preferred ? DRM_MODE_TYPE_PREFERRED : 0);
	drm_mode_probed_add(connector, mode);
	return 1;
}

static int rm69220_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct rm69220 *ctx = to_rm69220(panel);
	int count = 0;

	ctx->connector = connector;
	count += rm69220_add_mode(connector, ctx->variant->mode_120, ctx->refresh_rate == 120);
	count += rm69220_add_mode(connector, ctx->variant->mode_60, ctx->refresh_rate != 120);

	connector->display_info.width_mm = ctx->variant->mode_120->width_mm;
	connector->display_info.height_mm = ctx->variant->mode_120->height_mm;
	return count;
}

static const struct drm_panel_funcs rm69220_panel_funcs = {
	.prepare = rm69220_prepare,
	.enable = rm69220_enable,
	.disable = rm69220_disable,
	.unprepare = rm69220_unprepare,
	.get_modes = rm69220_get_modes,
};

static int rm69220_bl_update_status(struct backlight_device *backlight)
{
	struct rm69220 *ctx = bl_get_data(backlight);
	u16 brightness = backlight_get_brightness(backlight);
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (ctx->prepared)
		ret = rm69220_set_brightness(ctx, brightness);
	mutex_unlock(&ctx->lock);

	return ret;
}

static const struct backlight_ops rm69220_bl_ops = {
	.update_status = rm69220_bl_update_status,
};

static int rm69220_init_dsc(struct rm69220 *ctx)
{
	struct drm_dsc_config *dsc = &ctx->dsc;
	int ret;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 1;
	dsc->line_buf_depth = 9;
	dsc->bits_per_component = 8;
	dsc->convert_rgb = true;
	dsc->slice_count = 2;
	dsc->slice_width = 540;
	dsc->slice_height = 13;
	dsc->pic_width = RM69220_WIDTH;
	dsc->pic_height = RM69220_HEIGHT;
	dsc->bits_per_pixel = 8 << 4;
	dsc->block_pred_enable = true;

	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;

	dsc->initial_xmit_delay = 512;
	dsc->initial_dec_delay = 526;
	dsc->initial_scale_value = 32;
	dsc->scale_increment_interval = 313;
	dsc->scale_decrement_interval = 7;
	dsc->first_line_bpg_offset = 12;
	dsc->nfl_bpg_offset = 2048;
	dsc->slice_bpg_offset = 2003;
	dsc->initial_offset = 6144;
	dsc->final_offset = 4336;
	dsc->slice_chunk_size = 540;

	return 0;
}

static int rm69220_probe(struct mipi_dsi_device *dsi)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_LINEAR,
		.max_brightness = RM69220_MAX_BRIGHTNESS,
		.brightness = 1023,
	};
	struct device *dev = &dsi->dev;
	struct rm69220 *ctx;
	u32 refresh_rate = 60;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct rm69220, panel,
				   &rm69220_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->variant = of_device_get_match_data(dev);
	if (!ctx->variant)
		return -ENODEV;

	ctx->dsi = dsi;
	mutex_init(&ctx->lock);
	INIT_DELAYED_WORK(&ctx->ui_ready_work, rm69220_ui_ready_work);

	of_property_read_u32(dev->of_node, "raydium,refresh-rate", &refresh_rate);
	ctx->refresh_rate = refresh_rate == 120 ? 120 : 60;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio), "Failed to get reset-gpios\n");

	ctx->vddi_en_gpio = devm_gpiod_get(dev, "vddi-en", GPIOD_ASIS);
	if (IS_ERR(ctx->vddi_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi_en_gpio), "Failed to get vddi-en-gpios\n");

	ctx->dvdd_en_gpio = devm_gpiod_get(dev, "dvdd-en", GPIOD_ASIS);
	if (IS_ERR(ctx->dvdd_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->dvdd_en_gpio), "Failed to get dvdd-en-gpios\n");

	ctx->vci_en_gpio = devm_gpiod_get(dev, "vci-en", GPIOD_ASIS);
	if (IS_ERR(ctx->vci_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vci_en_gpio), "Failed to get vci-en-gpios\n");

	ret = rm69220_init_dsc(ctx);
	if (ret)
		return ret;

	ctx->backlight = devm_backlight_device_register(dev, dev_name(dev), dev,
							ctx, &rm69220_bl_ops, &props);
	if (IS_ERR(ctx->backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->backlight), "Failed to register backlight\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET;
	dsi->hs_rate = ctx->variant->hs_rate;
	dsi->dsc = &ctx->dsc;

	mipi_dsi_set_drvdata(dsi, ctx);
	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	g_rm69220 = ctx;
	ctx->fp_kobj = kobject_create_and_add("panel_feature", NULL);
	if (ctx->fp_kobj) {
		if (sysfs_create_file(ctx->fp_kobj, &rm69220_fp_status_attr.attr))
			dev_warn(dev, "failed to create fp_status sysfs\n");
		if (sysfs_create_file(ctx->fp_kobj, &rm69220_ui_status_attr.attr))
			dev_warn(dev, "failed to create ui_status sysfs\n");
	}

	ctx->display_id_pdev = platform_device_register_simple("display_id", -1, NULL, 0);
	if (!IS_ERR(ctx->display_id_pdev)) {
		if (device_create_file(&ctx->display_id_pdev->dev, &dev_attr_brightnessid))
			dev_warn(dev, "failed to create brightnessid sysfs\n");
	} else {
		ctx->display_id_pdev = NULL;
	}

	return 0;
}

static void rm69220_remove(struct mipi_dsi_device *dsi)
{
	struct rm69220 *ctx = mipi_dsi_get_drvdata(dsi);

	if (ctx->display_id_pdev) {
		device_remove_file(&ctx->display_id_pdev->dev, &dev_attr_brightnessid);
		platform_device_unregister(ctx->display_id_pdev);
	}
	if (ctx->fp_kobj) {
		sysfs_remove_file(ctx->fp_kobj, &rm69220_ui_status_attr.attr);
		sysfs_remove_file(ctx->fp_kobj, &rm69220_fp_status_attr.attr);
		kobject_put(ctx->fp_kobj);
	}
	if (g_rm69220 == ctx)
		g_rm69220 = NULL;
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id rm69220_of_match[] = {
	{ .compatible = "raydium,rm69220-boe", .data = &rm69220_boe_variant },
	{ .compatible = "raydium,rm69220-vxn", .data = &rm69220_vxn_variant },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rm69220_of_match);

static struct mipi_dsi_driver rm69220_driver = {
	.probe = rm69220_probe,
	.remove = rm69220_remove,
	.driver = {
		.name = "panel-raydium-rm69220",
		.of_match_table = rm69220_of_match,
	},
};
module_mipi_dsi_driver(rm69220_driver);

MODULE_DESCRIPTION("Raydium RM69220 AMOLED DSI panel driver");
MODULE_LICENSE("GPL");

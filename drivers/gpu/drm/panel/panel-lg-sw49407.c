// SPDX-License-Identifier: GPL-2.0-only
/* LG V20 H918 experimental SW49407 command-mode DSC panel driver.
 * Register sequence derived from LG downstream 3.18 (us_unlocked variant).
 * Experimental: includes DSC and basic GPIO reset only; lab/ibb bias
 * and WLED remain unverified. Disabled in DTS until explicitly selected.
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_panel.h>
#include <drm/drm_modes.h>
#include <drm/drm_probe_helper.h>

struct sw49407_command { const u8 *payload; size_t len; unsigned int delay_ms; };
struct sw49407 {
    struct drm_panel panel;
    struct mipi_dsi_device *dsi;
    struct drm_dsc_config dsc;
    struct gpio_desc *reset, *vddio, *vpnl;
    struct regulator *lab, *ibb;
    struct backlight_device *second_bl;
    bool prepared;
    bool enabled;
    bool preserve;
    bool panel03_tested;
    bool wake_pending;
    bool lab_on, ibb_on;
    /* Preserve bias rails until a verified PMI8994 provider exists. */
};

static inline struct sw49407 *to_sw49407(struct drm_panel *p)
{
    return container_of(p, struct sw49407, panel);
}

static const u8 sw49407_init_00[] = { 0xb0, 0xac };
static const u8 sw49407_init_01[] = { 0xd7, 0x1a, 0x14, 0x01 };
static const u8 sw49407_init_02[] = { 0xe5, 0x1a, 0x0d, 0x0c, 0x0e, 0x1a, 0x1a, 0x01, 0x05, 0x07, 0x09, 0x0b, 0x1a, 0x11 };
static const u8 sw49407_init_03[] = { 0xe6, 0x1a, 0x0d, 0x0c, 0x0e, 0x1a, 0x1a, 0x00, 0x04, 0x06, 0x08, 0x0a, 0x1a, 0x11 };
static const u8 sw49407_init_04[] = { 0xe7, 0x18, 0x17, 0x16, 0x15, 0x14, 0x13 };
static const u8 sw49407_init_05[] = { 0xe8, 0x18, 0x17, 0x16, 0x15, 0x14, 0x13 };
static const u8 sw49407_init_06[] = { 0x2b, 0x00, 0x00, 0x0a, 0x9f };
static const u8 sw49407_init_07[] = { 0x30, 0x00, 0x00, 0x00, 0xa3 };
static const u8 sw49407_init_08[] = { 0x44, 0x00, 0x00 };
static const u8 sw49407_init_09[] = { 0x35, 0x00 };
static const u8 sw49407_init_10[] = { 0x51, 0xff };
static const u8 sw49407_init_11[] = { 0x53, 0x2c };
static const u8 sw49407_init_12[] = { 0x55, 0x81 };
static const u8 sw49407_init_13[] = { 0xb3, 0x0a, 0x07, 0x28, 0xc8, 0x1a, 0x94, 0x02 };
static const u8 sw49407_init_14[] = { 0xb4, 0x93, 0x08, 0x00, 0x0c, 0x0c, 0x0c, 0x0c, 0x18, 0x18, 0x18, 0x18 };
static const u8 sw49407_init_15[] = { 0xb5, 0x28, 0x14, 0x2a, 0xc8, 0x36, 0x08, 0x00, 0x0a, 0x00, 0xc0, 0xd0, 0x50, 0x05, 0x05 };
static const u8 sw49407_init_16[] = { 0xb6, 0x1f, 0x0f, 0x10, 0xc0, 0x00, 0x10, 0xc0, 0x00 };
static const u8 sw49407_init_17[] = { 0xb7, 0x61, 0x75, 0xea, 0xa9 };
static const u8 sw49407_init_18[] = { 0xb8, 0x70, 0x01, 0x04, 0x40, 0xbf, 0xf0, 0x8b, 0x00, 0x00, 0x18, 0x33, 0x04, 0x01, 0x40, 0x01, 0x45, 0xf8, 0xc1, 0x21, 0x00, 0x00, 0x10, 0x01, 0x15, 0x01, 0x0a, 0xa0, 0x0a, 0x0a, 0x00 };
static const u8 sw49407_init_19[] = { 0xb9, 0x64, 0x64, 0x2a, 0x3f, 0xee };
static const u8 sw49407_init_20[] = { 0xba, 0x23, 0x67, 0x70, 0x78, 0x7f, 0x80 };
static const u8 sw49407_init_21[] = { 0xc0, 0x98, 0x08, 0x0f, 0x1d, 0xfd, 0x68, 0x92 };
static const u8 sw49407_init_22[] = { 0xc1, 0x01, 0x00, 0xf0, 0xc2, 0xcf, 0x0c };
static const u8 sw49407_init_23[] = { 0xc2, 0xcc, 0x44, 0x44, 0x40 };
static const u8 sw49407_init_24[] = { 0xc3, 0x35, 0x44, 0x22, 0x26, 0x21, 0x35, 0xdd };
static const u8 sw49407_init_25[] = { 0xc5, 0xa2, 0x38, 0x28, 0x54, 0xd4, 0x12 };
static const u8 sw49407_init_26[] = { 0xc9, 0x05, 0x5d, 0x03, 0x04, 0x01 };
static const u8 sw49407_init_27[] = { 0xca, 0x9f, 0x10 };
static const u8 sw49407_init_28[] = { 0xcb, 0xf3, 0x90, 0x3d, 0x3d, 0xcc };
static const u8 sw49407_init_29[] = { 0xcc, 0x14, 0x50, 0x50, 0x90, 0x41 };
static const u8 sw49407_init_30[] = { 0xcd, 0x86, 0x40, 0x07 };
static const u8 sw49407_init_31[] = { 0xd0, 0x00, 0x12, 0x1e, 0x2c, 0x39, 0x40, 0x4f, 0x45, 0x38, 0x28, 0x15, 0x00, 0x03 };
static const u8 sw49407_init_32[] = { 0xd1, 0x00, 0x12, 0x1e, 0x2c, 0x39, 0x40, 0x4f, 0x45, 0x38, 0x28, 0x15, 0x00, 0x03 };
static const u8 sw49407_init_33[] = { 0xd2, 0x00, 0x12, 0x1d, 0x2b, 0x38, 0x3f, 0x50, 0x48, 0x39, 0x28, 0x15, 0x00, 0x03 };
static const u8 sw49407_init_34[] = { 0xd3, 0x00, 0x12, 0x1d, 0x2b, 0x38, 0x3f, 0x50, 0x48, 0x39, 0x28, 0x15, 0x00, 0x03 };
static const u8 sw49407_init_35[] = { 0xd4, 0x00, 0x12, 0x1e, 0x2c, 0x39, 0x40, 0x4f, 0x45, 0x38, 0x28, 0x15, 0x00, 0x03 };
static const u8 sw49407_init_36[] = { 0xd5, 0x00, 0x12, 0x1e, 0x2c, 0x39, 0x40, 0x4f, 0x45, 0x38, 0x28, 0x15, 0x00, 0x03 };
static const u8 sw49407_init_37[] = { 0xed, 0x61, 0x6a, 0x00, 0x87 };
static const u8 sw49407_init_38[] = { 0xf9, 0x20, 0x40, 0x60, 0x80, 0xa0, 0xc0, 0xe0, 0x0b, 0x1c, 0x20, 0x20, 0x1f, 0x10, 0x18, 0x00, 0xb4, 0xc0, 0xcd, 0xda, 0xe8, 0xf0, 0xf7, 0xff };
static const u8 sw49407_init_39[] = { 0xfa, 0x88, 0x22, 0x22, 0x22, 0x10, 0x42, 0x32, 0x26, 0x02, 0x08, 0x0a, 0xa0, 0x52, 0xd0 };
static const u8 sw49407_init_40[] = { 0xf0, 0x82, 0x00 };
static const u8 sw49407_init_41[] = { 0xf2, 0x01, 0x00, 0x04, 0x00 };
static const u8 sw49407_init_42[] = { 0xf3, 0x00, 0x43, 0x83, 0xc0, 0xff, 0x30, 0x00, 0x40, 0x80, 0xc0, 0xff, 0x50, 0x00, 0x40, 0x80, 0xc0, 0xff, 0x00, 0x00, 0x40, 0x80, 0xc0, 0xff };
static const u8 sw49407_init_43[] = { 0xf4, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const u8 sw49407_init_44[] = { 0xf5, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const u8 sw49407_init_45[] = { 0xf6, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const u8 sw49407_init_46[] = { 0x13 };

static const struct sw49407_command sw49407_init[] = {
    { sw49407_init_00, ARRAY_SIZE(sw49407_init_00), 0 },
    { sw49407_init_01, ARRAY_SIZE(sw49407_init_01), 0 },
    { sw49407_init_02, ARRAY_SIZE(sw49407_init_02), 0 },
    { sw49407_init_03, ARRAY_SIZE(sw49407_init_03), 0 },
    { sw49407_init_04, ARRAY_SIZE(sw49407_init_04), 0 },
    { sw49407_init_05, ARRAY_SIZE(sw49407_init_05), 0 },
    { sw49407_init_06, ARRAY_SIZE(sw49407_init_06), 0 },
    { sw49407_init_07, ARRAY_SIZE(sw49407_init_07), 0 },
    { sw49407_init_08, ARRAY_SIZE(sw49407_init_08), 0 },
    { sw49407_init_09, ARRAY_SIZE(sw49407_init_09), 0 },
    { sw49407_init_10, ARRAY_SIZE(sw49407_init_10), 0 },
    { sw49407_init_11, ARRAY_SIZE(sw49407_init_11), 0 },
    { sw49407_init_12, ARRAY_SIZE(sw49407_init_12), 0 },
    { sw49407_init_13, ARRAY_SIZE(sw49407_init_13), 0 },
    { sw49407_init_14, ARRAY_SIZE(sw49407_init_14), 0 },
    { sw49407_init_15, ARRAY_SIZE(sw49407_init_15), 0 },
    { sw49407_init_16, ARRAY_SIZE(sw49407_init_16), 0 },
    { sw49407_init_17, ARRAY_SIZE(sw49407_init_17), 0 },
    { sw49407_init_18, ARRAY_SIZE(sw49407_init_18), 0 },
    { sw49407_init_19, ARRAY_SIZE(sw49407_init_19), 0 },
    { sw49407_init_20, ARRAY_SIZE(sw49407_init_20), 0 },
    { sw49407_init_21, ARRAY_SIZE(sw49407_init_21), 0 },
    { sw49407_init_22, ARRAY_SIZE(sw49407_init_22), 0 },
    { sw49407_init_23, ARRAY_SIZE(sw49407_init_23), 0 },
    { sw49407_init_24, ARRAY_SIZE(sw49407_init_24), 0 },
    { sw49407_init_25, ARRAY_SIZE(sw49407_init_25), 0 },
    { sw49407_init_26, ARRAY_SIZE(sw49407_init_26), 0 },
    { sw49407_init_27, ARRAY_SIZE(sw49407_init_27), 0 },
    { sw49407_init_28, ARRAY_SIZE(sw49407_init_28), 0 },
    { sw49407_init_29, ARRAY_SIZE(sw49407_init_29), 0 },
    { sw49407_init_30, ARRAY_SIZE(sw49407_init_30), 0 },
    { sw49407_init_31, ARRAY_SIZE(sw49407_init_31), 0 },
    { sw49407_init_32, ARRAY_SIZE(sw49407_init_32), 0 },
    { sw49407_init_33, ARRAY_SIZE(sw49407_init_33), 0 },
    { sw49407_init_34, ARRAY_SIZE(sw49407_init_34), 0 },
    { sw49407_init_35, ARRAY_SIZE(sw49407_init_35), 0 },
    { sw49407_init_36, ARRAY_SIZE(sw49407_init_36), 0 },
    { sw49407_init_37, ARRAY_SIZE(sw49407_init_37), 0 },
    { sw49407_init_38, ARRAY_SIZE(sw49407_init_38), 0 },
    { sw49407_init_39, ARRAY_SIZE(sw49407_init_39), 0 },
    { sw49407_init_40, ARRAY_SIZE(sw49407_init_40), 0 },
    { sw49407_init_41, ARRAY_SIZE(sw49407_init_41), 0 },
    { sw49407_init_42, ARRAY_SIZE(sw49407_init_42), 0 },
    { sw49407_init_43, ARRAY_SIZE(sw49407_init_43), 0 },
    { sw49407_init_44, ARRAY_SIZE(sw49407_init_44), 0 },
    { sw49407_init_45, ARRAY_SIZE(sw49407_init_45), 0 },
    { sw49407_init_46, ARRAY_SIZE(sw49407_init_46), 0 },
};

static struct regulator *sw49407_optional_reg(struct device *dev, const char *name)
{
    struct regulator *r = devm_regulator_get_optional(dev, name);
    if (IS_ERR(r) && PTR_ERR(r) == -ENODEV)
        return NULL;
    return r;
}

static void sw49407_power_off(struct sw49407 *p)
{
    if (p->preserve)
        return; /* Never disturb bootloader-owned panel in preserve mode. */
    gpiod_set_value_cansleep(p->reset, 0);
    if (p->ibb_on) {
        regulator_disable(p->ibb);
        p->ibb_on = false;
    }
    if (p->lab_on) {
        regulator_disable(p->lab);
        p->lab_on = false;
    }
    gpiod_set_value_cansleep(p->vpnl, 0);
    gpiod_set_value_cansleep(p->vddio, 0);
}

static bool panel03_probe = false;
module_param(panel03_probe, bool, 0644);
MODULE_PARM_DESC(panel03_probe, "One read-only DCS power mode test during retained-power prepare");

/* Opt in after boot; retained-power fallback remains the default. */
/* H918-DISPLAY23A: optional retained-power PPS update. */
static bool panel23_send_pps;
module_param(panel23_send_pps, bool, 0644);
MODULE_PARM_DESC(panel23_send_pps,
    "Send calculated SCR1 DSC PPS during retained-power prepare");

static bool panel05_sleep;
module_param(panel05_sleep, bool, 0644);
MODULE_PARM_DESC(panel05_sleep, "Enable experimental retained-bias DCS sleep/wake");

static int sw49407_verify_mode(struct sw49407 *p, bool awake)
{
    u8 mode = 0;
    int ret = mipi_dsi_dcs_get_power_mode(p->dsi, &mode);

    dev_info(&p->dsi->dev, "PANEL05: verify awake=%d ret=%d mode=%#x\n",
             awake, ret, mode);
    if (ret < 0)
        return ret;
    /* DCS sleep-out and display-on bits; avoid assuming other bits. */
    if ((mode & 0x14) != (awake ? 0x14 : 0))
        return -EIO;
    return 0;
}

static int sw49407_wake(struct sw49407 *p)
{
    int ret, sleep_ret;

    /* OEM order: display on, sleep out, then 90 ms. */
    ret = mipi_dsi_dcs_set_display_on(p->dsi);
    sleep_ret = mipi_dsi_dcs_exit_sleep_mode(p->dsi);
    msleep(90);
    dev_info(&p->dsi->dev, "PANEL05: wake on=%d out=%d\n", ret, sleep_ret);
    ret = sw49407_verify_mode(p, true);
    if (!ret)
        p->wake_pending = false;
    return ret;
}

static void sw49407_sleep(struct sw49407 *p)
{
    int ret, sleep_ret = -ECANCELED;

    /* A failed transfer can still have reached the panel. Recover on
     * next prepare even if sleep could not be verified. */
    p->wake_pending = true;
    ret = mipi_dsi_dcs_set_display_off(p->dsi);
    if (ret >= 0)
        sleep_ret = mipi_dsi_dcs_enter_sleep_mode(p->dsi);
    msleep(90);
    dev_info(&p->dsi->dev, "PANEL05: sleep off=%d in=%d\n", ret, sleep_ret);
    ret = sw49407_verify_mode(p, false);
    if (ret)
        dev_warn(&p->dsi->dev, "PANEL05: sleep unverified; wake recovery pending: %d\n", ret);
}

static int sw49407_prepare(struct drm_panel *panel)
{
    struct sw49407 *p = to_sw49407(panel);
    struct drm_dsc_picture_parameter_set pps;
    int ret, i;

    if (p->prepared)
        return 0;
    if (p->preserve) {
        if (p->wake_pending) {
            ret = sw49407_wake(p);
            if (ret)
                return ret;
        }
        if (panel03_probe && !p->panel03_tested) {
            u8 mode = 0;

            p->panel03_tested = true;
            ret = mipi_dsi_dcs_get_power_mode(p->dsi, &mode);
            dev_info(&p->dsi->dev,
                     "PANEL03: DCS power mode ret=%d raw=%#x\n", ret, mode);
        }
        if (panel23_send_pps) {
            if (p->dsc.first_line_bpg_offset != 15) {
                dev_err(&p->dsi->dev,
                        "H918-DISPLAY23A: refusing non-SCR1 PPS\n");
                return -EINVAL;
            }
            drm_dsc_pps_payload_pack(&pps, &p->dsc);
            ret = mipi_dsi_picture_parameter_set(p->dsi, &pps);
            dev_info(&p->dsi->dev,
                     "H918-DISPLAY23A: PPS ret=%d first_bpg=%u dec=%u nfl=%u scale_inc=%u\n",
                     ret, p->dsc.first_line_bpg_offset,
                     p->dsc.initial_dec_delay, p->dsc.nfl_bpg_offset,
                     p->dsc.scale_increment_interval);
            if (ret < 0)
                return ret;
        }
        dev_info(&p->dsi->dev, "PANEL02: prepare; panel awake, bias retained\n");
        p->prepared = true;
        return 0;
    }
    /* Safety: a destructive reset is not permitted without real LAB/IBB.
     * The upstream LAB/IBB driver does not include PMI8994 by default.
     */
    if (!p->lab || !p->ibb) {
        dev_err(&p->dsi->dev, "no supported LAB+IBB regulator pair; refusing reset\n");
        return -ENODEV;
    }
    ret = gpiod_direction_output(p->vddio, 1);
    if (ret)
        return ret;
    msleep(5);
    ret = gpiod_direction_output(p->vpnl, 1);
    if (ret)
        goto err;
    msleep(5);
    if (p->lab) {
        ret = regulator_enable(p->lab);
        if (ret)
            goto err;
        p->lab_on = true;
    }
    if (p->ibb) {
        ret = regulator_enable(p->ibb);
        if (ret)
            goto err;
        p->ibb_on = true;
    }
    msleep(20);
    /* LG stock: physical level 1->0->1, 10ms each. */
    ret = gpiod_direction_output(p->reset, 1);
    if (ret)
        goto err;
    msleep(10);
    gpiod_set_value_cansleep(p->reset, 0);
    msleep(10);
    gpiod_set_value_cansleep(p->reset, 1);
    msleep(10);

    p->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
    ret = mipi_dsi_compression_mode(p->dsi, true);
    if (ret < 0)
        goto err;
    for (i = 0; i < ARRAY_SIZE(sw49407_init); i++) {
        ret = mipi_dsi_dcs_write_buffer(p->dsi,
                sw49407_init[i].payload, sw49407_init[i].len);
        if (ret < 0)
            goto err;
        if (sw49407_init[i].delay_ms)
            msleep(sw49407_init[i].delay_ms);
    }
    drm_dsc_pps_payload_pack(&pps, &p->dsc);
    ret = mipi_dsi_picture_parameter_set(p->dsi, &pps);
    if (ret < 0)
        goto err;
    /* Stock sends DISPLAY_ON (0x29), then SLEEP_OUT (0x11) +90ms. */
    ret = mipi_dsi_dcs_set_display_on(p->dsi);
    if (ret < 0)
        goto err;
    ret = mipi_dsi_dcs_exit_sleep_mode(p->dsi);
    if (ret < 0)
        goto err;
    msleep(90);
    p->prepared = true;
    dev_info(&p->dsi->dev, "SW49407 experimental prepare completed\n");
    return 0;
err:
    dev_err(&p->dsi->dev, "SW49407 prepare failed: %d\n", ret);
    sw49407_power_off(p);
    return ret;
}

static int sw49407_enable(struct drm_panel *panel)
{
    struct sw49407 *p = to_sw49407(panel);
    int ret;

    if (p->enabled)
        return 0;
    if (!p->prepared)
        return -EINVAL;
    /* DRM panel core enables the primary WLED after this callback. */
    ret = backlight_enable(p->second_bl);
    if (ret)
        return ret;
    p->enabled = true;
    dev_info(&p->dsi->dev, "PANEL02: enabled\n");
    return 0;
}

static int sw49407_disable(struct drm_panel *panel)
{
    struct sw49407 *p = to_sw49407(panel);
    int ret;

    if (!p->enabled)
        return 0;
    /* DRM panel core has already blanked the primary WLED. */
    ret = backlight_disable(p->second_bl);
    if (ret)
        return ret;
    p->enabled = false;
    dev_info(&p->dsi->dev, "PANEL02: backlights blanked\n");
    return 0;
}

static int sw49407_unprepare(struct drm_panel *panel)
{
    struct sw49407 *p = to_sw49407(panel);
    int ret, sleep_ret;

    if (!p->prepared)
        return 0;
    /* Do not send sleep commands with the secondary backlight lit. */
    ret = sw49407_disable(panel);
    if (ret)
        return ret;
    if (p->preserve) {
        if (panel05_sleep)
            sw49407_sleep(p);
        else
            dev_info(&p->dsi->dev, "PANEL02: unprepare; no DCS sleep, bias retained\n");
        p->prepared = false;
        return 0;
    }
    ret = mipi_dsi_dcs_set_display_off(p->dsi);
    sleep_ret = mipi_dsi_dcs_enter_sleep_mode(p->dsi);
    msleep(90);
    p->prepared = false;
    if (!p->preserve)
        sw49407_power_off(p);
    dev_info(&p->dsi->dev, "PANEL01: sleep; bias retained=%d off=%d sleep=%d\n",
             p->preserve, ret, sleep_ret);
    return ret < 0 ? ret : sleep_ret < 0 ? sleep_ret : 0;
}

static void sw49407_put_backlight(void *data)
{
    struct backlight_device *bl = data;

    put_device(&bl->dev);
}

static const struct drm_display_mode sw49407_mode = {
    .clock = (1440 + 100 + 16 + 32) * (2720 + 100 + 1 + 7) * 60 / 1000,
    .hdisplay = 1440,
    .hsync_start = 1440 + 100,
    .hsync_end = 1440 + 100 + 16,
    .htotal = 1440 + 100 + 16 + 32,
    .vdisplay = 2720,
    .vsync_start = 2720 + 100,
    .vsync_end = 2720 + 100 + 1,
    .vtotal = 2720 + 100 + 1 + 7,
    .type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int sw49407_get_modes(struct drm_panel *panel,
                             struct drm_connector *connector)
{
    return drm_connector_helper_get_modes_fixed(connector, &sw49407_mode);
}

static const struct drm_panel_funcs sw49407_funcs = {
    .prepare = sw49407_prepare,
    .enable = sw49407_enable,
    .disable = sw49407_disable,
    .unprepare = sw49407_unprepare,
    .get_modes = sw49407_get_modes,
};

static int sw49407_probe(struct mipi_dsi_device *dsi)
{
    struct device *dev = &dsi->dev;
    struct sw49407 *p;
    struct device_node *np;
    int ret;

    p = devm_drm_panel_alloc(dev, struct sw49407, panel,
                            &sw49407_funcs, DRM_MODE_CONNECTOR_DSI);
    if (IS_ERR(p))
        return PTR_ERR(p);
    p->dsi = dsi;
    p->preserve = of_property_read_bool(dev->of_node, "h918,preserve-bootloader-panel");
    /* GPIOD_ASIS is essential: requesting pins must not glitch the panel. */
    p->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
    if (IS_ERR(p->reset))
        return dev_err_probe(dev, PTR_ERR(p->reset), "reset gpio\n");
    p->vddio = devm_gpiod_get(dev, "vddio", GPIOD_ASIS);
    if (IS_ERR(p->vddio))
        return dev_err_probe(dev, PTR_ERR(p->vddio), "vddio gpio\n");
    p->vpnl = devm_gpiod_get(dev, "vpnl", GPIOD_ASIS);
    if (IS_ERR(p->vpnl))
        return dev_err_probe(dev, PTR_ERR(p->vpnl), "vpnl gpio\n");
    p->lab = sw49407_optional_reg(dev, "lab");
    if (IS_ERR(p->lab))
        return dev_err_probe(dev, PTR_ERR(p->lab), "lab bias\n");
    p->ibb = sw49407_optional_reg(dev, "ibb");
    if (IS_ERR(p->ibb))
        return dev_err_probe(dev, PTR_ERR(p->ibb), "ibb bias\n");
    ret = drm_panel_of_backlight(&p->panel);
    if (ret)
        return dev_err_probe(dev, ret, "primary WLED\n");
    np = of_parse_phandle(dev->of_node, "lge,second-backlight", 0);
    if (!np)
        return dev_err_probe(dev, -EINVAL, "missing secondary backlight\n");
    p->second_bl = of_find_backlight_by_node(np);
    of_node_put(np);
    if (!p->second_bl)
        return dev_err_probe(dev, -EPROBE_DEFER, "secondary backlight\n");
    ret = devm_add_action_or_reset(dev, sw49407_put_backlight, p->second_bl);
    if (ret)
        return ret;
    dev_info(dev, "SW49407 panel: %s mode, 1440x2720, DSC 1440x16 @8bpp\n",
             p->preserve ? "preserve" : "cold-reset");
    dsi->lanes = 4;
    dsi->format = MIPI_DSI_FMT_RGB888;
    dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
    p->dsc.dsc_version_major = 1;
    p->dsc.dsc_version_minor = 1;
    p->dsc.pic_width = 1440;
    p->dsc.pic_height = 2720;
    p->dsc.line_buf_depth = 9;
    p->dsc.convert_rgb = true;
    p->dsc.mux_word_size = 48;
    p->dsc.rc_model_size = 8192;
    p->dsc.initial_offset = 6144;
    p->dsc.initial_scale_value = 32;
    p->dsc.rc_edge_factor = 6;
    p->dsc.rc_tgt_offset_high = 3;
    p->dsc.rc_tgt_offset_low = 3;
    p->dsc.slice_height = 16; /* H918 selected config1: 1440x16 */
    p->dsc.slice_width = 1440;
    p->dsc.slice_count = 1;
    p->dsc.bits_per_component = 8;
    p->dsc.bits_per_pixel = 8 << 4;
    p->dsc.block_pred_enable = true;
    /* Generic DSC 1.1 RC defaults are provisional for this LG panel. */
    ret = drm_dsc_setup_rc_params(&p->dsc, DRM_DSC_1_1_PRE_SCR);
    if (ret)
        return dev_err_probe(dev, ret, "DSC RC table setup failed\n");
    ret = drm_dsc_compute_rc_parameters(&p->dsc);
    if (ret)
        return dev_err_probe(dev, ret, "DSC RC calculation failed\n");
    dsi->dsc = &p->dsc;
    p->panel.prepare_prev_first = true;
    mipi_dsi_set_drvdata(dsi, p);
    ret = devm_drm_panel_add(dev, &p->panel);
    if (ret)
        return ret;
    return devm_mipi_dsi_attach(dev, dsi);
}

static const struct of_device_id sw49407_of_match[] = {
    { .compatible = "lg,sw49407-dsc" },
    { }
};
MODULE_DEVICE_TABLE(of, sw49407_of_match);
static struct mipi_dsi_driver sw49407_driver = {
    .probe = sw49407_probe,
    .driver = { .name = "panel-lg-sw49407",
                .of_match_table = sw49407_of_match },
};
module_mipi_dsi_driver(sw49407_driver);
MODULE_DESCRIPTION("LG V20 H918 SW49407 DSC panel");
MODULE_LICENSE("GPL");

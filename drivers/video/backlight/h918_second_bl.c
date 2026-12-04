// SPDX-License-Identifier: GPL-2.0-only
/*
 * LG V20 H918 Second Screen LM3697 backlight, boot-state preserving.
 *
 * Experimental bring-up driver.  The stock H918 DT routes the external
 * backlight through an LM3697 at BLSP1 QUP6 (0x757a000), I2C address 0x36.
 * The existing bootloader has already enabled the chip and its GPIO.  This
 * driver deliberately does NOT reset the chip, switch GPIOs, change current,
 * reassign HVLED strings, or interfere with PMI8994 WLED (main LCD).
 *
 * On this H918, live readings: bank A ISET=0x13, bank B ISET=0x00,
 * bank A brightness=0x7ff.  The Bank A ownership needs physical verification.
 */

#include <linux/backlight.h>
#include <linux/bitops.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#define H918_LM3697_OUTPUT_CFG       0x10
#define H918_LM3697_BANK_A_CURRENT   0x17
#define H918_LM3697_BANK_B_CURRENT   0x18
#define H918_LM3697_A_BRT_LSB        0x20
#define H918_LM3697_A_BRT_MSB        0x21
#define H918_LM3697_BANK_ENABLE      0x24
#define H918_LM3697_BANK_A_ENABLE    BIT(0)
#define H918_LM3697_MAX_BRIGHTNESS   2047

struct h918_second_bl {
	struct regmap *regmap;
	struct mutex lock;
};

static int h918_second_bl_get_brightness(struct backlight_device *bl)
{
	struct h918_second_bl *priv = bl_get_data(bl);
	unsigned int enabled, lsb, msb;
	int ret;

	mutex_lock(&priv->lock);
	ret = regmap_read(priv->regmap, H918_LM3697_BANK_ENABLE, &enabled);
	if (ret)
		goto out;
	if (!(enabled & H918_LM3697_BANK_A_ENABLE)) {
		ret = 0;
		goto out;
	}
	ret = regmap_read(priv->regmap, H918_LM3697_A_BRT_LSB, &lsb);
	if (ret)
		goto out;
	ret = regmap_read(priv->regmap, H918_LM3697_A_BRT_MSB, &msb);
	if (ret)
		goto out;
	ret = ((msb & 0xff) << 3) | (lsb & 0x7);
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int h918_second_bl_update_status(struct backlight_device *bl)
{
	struct h918_second_bl *priv = bl_get_data(bl);
	unsigned int brightness = backlight_get_brightness(bl);
	int ret;

	mutex_lock(&priv->lock);
	if (brightness) {
		/* Preserve the other five bits of the LSB register. */
		ret = regmap_update_bits(priv->regmap, H918_LM3697_A_BRT_LSB,
					GENMASK(2, 0), brightness & 7);
		if (ret)
			goto out;
		ret = regmap_write(priv->regmap, H918_LM3697_A_BRT_MSB,
				   brightness >> 3);
		if (ret)
			goto out;
		ret = regmap_update_bits(priv->regmap,
					 H918_LM3697_BANK_ENABLE,
					 H918_LM3697_BANK_A_ENABLE,
					 H918_LM3697_BANK_A_ENABLE);
	} else {
		/* Disable only A. Bank B is never touched. */
		ret = regmap_update_bits(priv->regmap,
					 H918_LM3697_BANK_ENABLE,
					 H918_LM3697_BANK_A_ENABLE, 0);
	}
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static const struct backlight_ops h918_second_bl_ops = {
	.update_status = h918_second_bl_update_status,
	.get_brightness = h918_second_bl_get_brightness,
};

static const struct regmap_config h918_second_bl_regmap_cfg = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = H918_LM3697_BANK_ENABLE,
	.cache_type = REGCACHE_NONE,
};

static int h918_second_bl_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct h918_second_bl *priv;
	struct backlight_properties props = { 0 };
	struct backlight_device *bl;
	unsigned int cfg, cur_a, cur_b, en, low, high;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	mutex_init(&priv->lock);

	priv->regmap = devm_regmap_init_i2c(client, &h918_second_bl_regmap_cfg);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "could not initialize register map\n");

	/* This entire initial phase is read-only, by design. */
	ret = regmap_read(priv->regmap, H918_LM3697_OUTPUT_CFG, &cfg);
	if (ret)
		return dev_err_probe(dev, ret, "output-config read failed\n");
	ret = regmap_read(priv->regmap, H918_LM3697_BANK_A_CURRENT, &cur_a);
	if (ret)
		return dev_err_probe(dev, ret, "bank-A current read failed\n");
	ret = regmap_read(priv->regmap, H918_LM3697_BANK_B_CURRENT, &cur_b);
	if (ret)
		return dev_err_probe(dev, ret, "bank-B current read failed\n");
	ret = regmap_read(priv->regmap, H918_LM3697_BANK_ENABLE, &en);
	if (ret)
		return dev_err_probe(dev, ret, "enable read failed\n");
	ret = regmap_read(priv->regmap, H918_LM3697_A_BRT_LSB, &low);
	if (ret)
		return dev_err_probe(dev, ret, "brightness LSB read failed\n");
	ret = regmap_read(priv->regmap, H918_LM3697_A_BRT_MSB, &high);
	if (ret)
		return dev_err_probe(dev, ret, "brightness MSB read failed\n");

	props.type = BACKLIGHT_RAW;
	props.max_brightness = H918_LM3697_MAX_BRIGHTNESS;
	props.brightness = (en & H918_LM3697_BANK_A_ENABLE) ?
		((high & 0xff) << 3) | (low & 7) : 0;

	bl = devm_backlight_device_register(dev, "h918-second-screen", dev,
					   priv, &h918_second_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "could not register backlight\n");

	dev_info(dev,
		 "H918-LM3697-2C: preserved state: output=0x%02x ISET_A=0x%02x ISET_B=0x%02x enabled=0x%02x brightnessA=%u/2047\n",
		 cfg, cur_a, cur_b, en, props.brightness);
	return 0;
}

static const struct of_device_id h918_second_bl_of_match[] = {
	{ .compatible = "lge,h918-second-screen-lm3697" },
	{ }
};
MODULE_DEVICE_TABLE(of, h918_second_bl_of_match);

static struct i2c_driver h918_second_bl_driver = {
	.driver = {
		.name = "h918-second-screen",
		.of_match_table = h918_second_bl_of_match,
	},
	.probe = h918_second_bl_probe,
};
module_i2c_driver(h918_second_bl_driver);

MODULE_DESCRIPTION("LG H918 second screen LM3697 backlight (preserve boot state)");
MODULE_LICENSE("GPL");

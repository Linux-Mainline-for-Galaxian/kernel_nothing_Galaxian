// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI LM3644 / SGM37864 / OCP81375 Dual Flash/Torch LED driver
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>

#define LM3644_REG_ENABLE		0x01
#define LM3644_REG_IVFM			0x02
#define LM3644_REG_LED1_FLASH_BR	0x03
#define LM3644_REG_LED2_FLASH_BR	0x04
#define LM3644_REG_LED1_TORCH_BR	0x05
#define LM3644_REG_LED2_TORCH_BR	0x06
#define LM3644_REG_BOOST_CONF		0x07
#define LM3644_REG_TIMING		0x08
#define LM3644_REG_TEMP			0x09
#define LM3644_REG_FLAGS1		0x0a
#define LM3644_REG_FLAGS2		0x0b
#define LM3644_REG_DEVICE_ID		0x0c

#define LM3644_LED1_EN			BIT(0)
#define LM3644_LED2_EN			BIT(1)
#define LM3644_MODE_STANDBY		0x00
#define LM3644_MODE_TORCH		0x08
#define LM3644_MAX_TORCH_BR		127

struct lm3644_chip {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *hwen_gpio;
	struct led_classdev cdev;
	struct mutex lock;
	bool hwen_on;
};

static const struct regmap_config lm3644_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = LM3644_REG_DEVICE_ID,
};

static void lm3644_set_hwen(struct lm3644_chip *chip, bool on)
{
	if (!chip->hwen_gpio || chip->hwen_on == on)
		return;

	gpiod_set_value_cansleep(chip->hwen_gpio, on ? 1 : 0);
	chip->hwen_on = on;
	if (on)
		usleep_range(2000, 3000);
}

static int lm3644_brightness_set(struct led_classdev *cdev,
				 enum led_brightness brightness)
{
	struct lm3644_chip *chip = container_of(cdev, struct lm3644_chip, cdev);
	unsigned int val, flags;
	int ret = 0;

	mutex_lock(&chip->lock);

	if (brightness == LED_OFF) {
		if (chip->hwen_on || !chip->hwen_gpio) {
			ret = regmap_write(chip->regmap, LM3644_REG_ENABLE,
					   LM3644_MODE_STANDBY);
		}
		lm3644_set_hwen(chip, false);
		goto out;
	}

	lm3644_set_hwen(chip, true);

	/* Clear any latched fault flags before enabling */
	regmap_read(chip->regmap, LM3644_REG_FLAGS1, &flags);
	regmap_read(chip->regmap, LM3644_REG_FLAGS2, &flags);

	val = clamp_t(unsigned int, brightness, 1, LM3644_MAX_TORCH_BR);
	ret = regmap_write(chip->regmap, LM3644_REG_LED1_TORCH_BR, val);
	if (ret)
		goto out;

	ret = regmap_write(chip->regmap, LM3644_REG_LED2_TORCH_BR, val);
	if (ret)
		goto out;

	ret = regmap_write(chip->regmap, LM3644_REG_ENABLE,
			   LM3644_MODE_TORCH | LM3644_LED1_EN | LM3644_LED2_EN);
out:
	mutex_unlock(&chip->lock);
	return ret;
}

static int lm3644_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lm3644_chip *chip;
	struct led_init_data init_data = {};
	struct fwnode_handle *child;
	unsigned int dev_id = 0;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;

	chip->regmap = devm_regmap_init_i2c(client, &lm3644_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "Failed to init regmap\n");

	chip->hwen_gpio = devm_gpiod_get_optional(dev, "hwen", GPIOD_OUT_LOW);
	if (IS_ERR(chip->hwen_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->hwen_gpio),
				     "Failed to get hwen gpio\n");

	lm3644_set_hwen(chip, true);
	ret = regmap_read(chip->regmap, LM3644_REG_DEVICE_ID, &dev_id);
	if (ret) {
		lm3644_set_hwen(chip, false);
		return dev_err_probe(dev, ret, "Failed to read device ID\n");
	}
	dev_info(dev, "LM3644/SGM37864 flash controller detected (id=0x%02x)\n",
		 dev_id);

	regmap_write(chip->regmap, LM3644_REG_ENABLE, LM3644_MODE_STANDBY);
	lm3644_set_hwen(chip, false);

	chip->cdev.max_brightness = LM3644_MAX_TORCH_BR;
	chip->cdev.brightness_set_blocking = lm3644_brightness_set;

	child = device_get_next_child_node(dev, NULL);
	if (child) {
		init_data.fwnode = child;
	} else {
		chip->cdev.name = "white:flash";
	}

	ret = devm_led_classdev_register_ext(dev, &chip->cdev,
					     child ? &init_data : NULL);
	fwnode_handle_put(child);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register LED\n");

	i2c_set_clientdata(client, chip);
	return 0;
}

static void lm3644_remove(struct i2c_client *client)
{
	struct lm3644_chip *chip = i2c_get_clientdata(client);

	mutex_lock(&chip->lock);
	if (chip->hwen_on || !chip->hwen_gpio)
		regmap_write(chip->regmap, LM3644_REG_ENABLE,
			     LM3644_MODE_STANDBY);
	lm3644_set_hwen(chip, false);
	mutex_unlock(&chip->lock);
}

static const struct of_device_id lm3644_of_match[] = {
	{ .compatible = "ti,lm3644" },
	{ .compatible = "sgmicro,sgm37864" },
	{ .compatible = "ocs,ocp81375" },
	{ }
};
MODULE_DEVICE_TABLE(of, lm3644_of_match);

static struct i2c_driver lm3644_driver = {
	.driver = {
		.name = "leds-lm3644",
		.of_match_table = lm3644_of_match,
	},
	.probe = lm3644_probe,
	.remove = lm3644_remove,
};
module_i2c_driver(lm3644_driver);

MODULE_DESCRIPTION("TI LM3644 / SGM37864 / OCP81375 Flash LED Driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * Nothing Phone 3a Lite (Galaxian) single-zone Glyph LED driver
 * Controls the regulator-backed breathing light exposed at
 * /sys/class/leds/noth_leds/state (0=off, 1=on, >1=blink period in ms).
 */

#include <linux/hrtimer.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define NOTH_LED_UV	3300000

struct noth_led {
	struct regulator *vdd;
	struct led_classdev cdev;
	struct hrtimer timer;
	struct work_struct work;
	struct mutex lock;
	int period_ms;
	bool timer_enabled;
	bool blink_on;
	bool powered;
};

static int noth_led_set_power(struct noth_led *led, bool on)
{
	int ret;

	if (on == led->powered)
		return 0;

	ret = on ? regulator_enable(led->vdd) : regulator_disable(led->vdd);
	if (!ret)
		led->powered = on;
	return ret;
}

static void noth_led_work_fn(struct work_struct *work)
{
	struct noth_led *led = container_of(work, struct noth_led, work);

	mutex_lock(&led->lock);
	if (led->timer_enabled) {
		led->blink_on = !led->blink_on;
		noth_led_set_power(led, led->blink_on);
	}
	mutex_unlock(&led->lock);
}

static enum hrtimer_restart noth_led_timer_cb(struct hrtimer *timer)
{
	struct noth_led *led = container_of(timer, struct noth_led, timer);

	if (!READ_ONCE(led->timer_enabled))
		return HRTIMER_NORESTART;

	schedule_work(&led->work);
	hrtimer_forward_now(timer, ms_to_ktime(READ_ONCE(led->period_ms)));
	return HRTIMER_RESTART;
}

static int noth_led_brightness_set(struct led_classdev *cdev,
				   enum led_brightness val)
{
	struct noth_led *led = container_of(cdev, struct noth_led, cdev);
	int ret;

	WRITE_ONCE(led->timer_enabled, false);
	hrtimer_cancel(&led->timer);
	cancel_work_sync(&led->work);

	mutex_lock(&led->lock);
	led->period_ms = val ? 1 : 0;
	ret = noth_led_set_power(led, val != LED_OFF);
	mutex_unlock(&led->lock);
	return ret;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct noth_led *led = container_of(cdev, struct noth_led, cdev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(led->period_ms));
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct noth_led *led = container_of(cdev, struct noth_led, cdev);
	int val;

	if (kstrtoint(buf, 10, &val))
		return -EINVAL;

	if (val <= 1) {
		WRITE_ONCE(led->timer_enabled, false);
		hrtimer_cancel(&led->timer);
		cancel_work_sync(&led->work);

		mutex_lock(&led->lock);
		led->period_ms = val > 0 ? 1 : 0;
		noth_led_set_power(led, val > 0);
		mutex_unlock(&led->lock);
	} else {
		mutex_lock(&led->lock);
		WRITE_ONCE(led->period_ms, val);
		led->blink_on = false;
		WRITE_ONCE(led->timer_enabled, true);
		hrtimer_start(&led->timer, ms_to_ktime(val), HRTIMER_MODE_REL);
		mutex_unlock(&led->lock);
	}

	return count;
}

static DEVICE_ATTR_RW(state);

static struct attribute *noth_led_attrs[] = {
	&dev_attr_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(noth_led);

static int noth_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct noth_led *led;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	mutex_init(&led->lock);
	INIT_WORK(&led->work, noth_led_work_fn);
	hrtimer_setup(&led->timer, noth_led_timer_cb, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	led->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(led->vdd))
		return dev_err_probe(dev, PTR_ERR(led->vdd),
				     "failed to get vdd regulator\n");

	if (regulator_count_voltages(led->vdd) > 0) {
		ret = regulator_set_voltage(led->vdd, NOTH_LED_UV, NOTH_LED_UV);
		if (ret)
			dev_warn(dev, "failed to set vdd voltage: %d\n", ret);
	}

	led->cdev.name = "noth_leds";
	led->cdev.max_brightness = LED_ON;
	led->cdev.brightness_set_blocking = noth_led_brightness_set;
	led->cdev.groups = noth_led_groups;

	ret = devm_led_classdev_register(dev, &led->cdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register noth_leds classdev\n");

	platform_set_drvdata(pdev, led);
	return 0;
}

static void noth_led_remove(struct platform_device *pdev)
{
	struct noth_led *led = platform_get_drvdata(pdev);

	WRITE_ONCE(led->timer_enabled, false);
	hrtimer_cancel(&led->timer);
	cancel_work_sync(&led->work);

	mutex_lock(&led->lock);
	noth_led_set_power(led, false);
	mutex_unlock(&led->lock);
}

static const struct of_device_id noth_led_of_match[] = {
	{ .compatible = "breathing,lights" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, noth_led_of_match);

static struct platform_driver noth_led_driver = {
	.probe = noth_led_probe,
	.remove = noth_led_remove,
	.driver = {
		.name = "noth_leds",
		.of_match_table = noth_led_of_match,
	},
};
module_platform_driver(noth_led_driver);

MODULE_DESCRIPTION("Nothing Galaxian Glyph LED driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0
/*
 * Puya PD9302A 10-bit VCM (Voice Coil Motor) lens driver
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define PD9302A_NAME			"pd9302a"
#define PD9302A_MAX_FOCUS_POS		1023
#define PD9302A_DEFAULT_FOCUS_POS	512
#define PD9302A_PARK_STEP		100

#define PD9302A_REG_HW_VER		0x00
#define PD9302A_REG_CONTROL		0x02
#define PD9302A_REG_VCM_MSB		0x03
#define PD9302A_REG_SAC_MODE		0x06
#define PD9302A_REG_SAC_TIME		0x07

#define PD9302A_CTRL_ACTIVE		0x00
#define PD9302A_CTRL_RESET		0x01
#define PD9302A_CTRL_RING_EN		0x02
#define PD9302A_CTRL_STANDBY		0x20

struct pd9302a_device {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct regulator *vdd;
	struct regulator *vin;
	struct mutex lock;
	u16 current_val;
	int open_cnt;
	bool powered;
};

static inline struct pd9302a_device *sd_to_pd9302a(struct v4l2_subdev *sd)
{
	return container_of(sd, struct pd9302a_device, sd);
}

static int pd9302a_set_dac(struct pd9302a_device *dev, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dev->sd);
	int ret;

	if (pos > PD9302A_MAX_FOCUS_POS)
		pos = PD9302A_MAX_FOCUS_POS;

	ret = i2c_smbus_write_word_data(client, PD9302A_REG_VCM_MSB,
					cpu_to_be16(pos));
	if (ret < 0) {
		dev_err(&client->dev, "failed to set pos %u: %d\n", pos, ret);
		return ret;
	}

	dev->current_val = pos;
	return 0;
}

static int pd9302a_power_on(struct pd9302a_device *dev)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dev->sd);
	int ret, hw_ver;
	u8 reg6, reg7;

	if (dev->powered)
		return 0;

	if (dev->vdd) {
		ret = regulator_enable(dev->vdd);
		if (ret)
			return ret;
	}
	if (dev->vin) {
		ret = regulator_enable(dev->vin);
		if (ret)
			goto err_vdd;
	}

	usleep_range(10000, 10100);

	hw_ver = i2c_smbus_read_byte_data(client, PD9302A_REG_HW_VER);
	if (hw_ver < 0) {
		dev_err(&client->dev, "failed to read hw_ver: %d\n", hw_ver);
		ret = hw_ver;
		goto err_vin;
	}

	if (hw_ver == 0xf0) {
		reg6 = 0x10;
		reg7 = 0x6f;
	} else {
		reg6 = 0x80;
		reg7 = 0x39;
	}

	ret = i2c_smbus_write_byte_data(client, PD9302A_REG_CONTROL,
					PD9302A_CTRL_RESET);
	if (ret < 0)
		goto err_vin;

	ret = i2c_smbus_write_byte_data(client, PD9302A_REG_CONTROL,
					PD9302A_CTRL_ACTIVE);
	if (ret < 0)
		goto err_vin;

	usleep_range(100, 200);

	ret = i2c_smbus_write_byte_data(client, PD9302A_REG_CONTROL,
					PD9302A_CTRL_RING_EN);
	if (ret < 0)
		goto err_vin;

	ret = i2c_smbus_write_byte_data(client, PD9302A_REG_SAC_MODE, reg6);
	if (ret < 0)
		goto err_vin;

	ret = i2c_smbus_write_byte_data(client, PD9302A_REG_SAC_TIME, reg7);
	if (ret < 0)
		goto err_vin;

	usleep_range(100, 200);

	dev->powered = true;
	dev_info_once(&client->dev, "PD9302A VCM initialized (hw_ver=0x%02x)\n",
		      hw_ver);

	return pd9302a_set_dac(dev, dev->current_val);

err_vin:
	if (dev->vin)
		regulator_disable(dev->vin);
err_vdd:
	if (dev->vdd)
		regulator_disable(dev->vdd);
	return ret;
}

static int pd9302a_power_off(struct pd9302a_device *dev)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dev->sd);
	int cur, target = PD9302A_DEFAULT_FOCUS_POS;
	int step;

	if (!dev->powered)
		return 0;

	cur = dev->current_val;
	if (abs(target - cur) >= PD9302A_PARK_STEP) {
		step = (target > cur) ? PD9302A_PARK_STEP : -PD9302A_PARK_STEP;
		while (abs(target - cur) >= PD9302A_PARK_STEP) {
			cur += step;
			if (pd9302a_set_dac(dev, cur) < 0)
				break;
			usleep_range(5000, 6000);
		}
	}

	pd9302a_set_dac(dev, target);
	i2c_smbus_write_byte_data(client, PD9302A_REG_CONTROL,
				  PD9302A_CTRL_STANDBY);

	if (dev->vin)
		regulator_disable(dev->vin);
	if (dev->vdd)
		regulator_disable(dev->vdd);

	dev->powered = false;
	return 0;
}

static int pd9302a_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct pd9302a_device *dev = sd_to_pd9302a(sd);
	int ret = 0;

	mutex_lock(&dev->lock);
	if (dev->open_cnt == 0)
		ret = pd9302a_power_on(dev);
	if (!ret)
		dev->open_cnt++;
	mutex_unlock(&dev->lock);

	return ret;
}

static int pd9302a_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct pd9302a_device *dev = sd_to_pd9302a(sd);
	int ret = 0;

	mutex_lock(&dev->lock);
	if (dev->open_cnt > 0 && --dev->open_cnt == 0)
		ret = pd9302a_power_off(dev);
	mutex_unlock(&dev->lock);

	return ret;
}

static int pd9302a_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct pd9302a_device *dev = container_of(ctrl->handler,
						  struct pd9302a_device, ctrls);
	int ret = 0;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	mutex_lock(&dev->lock);
	if (dev->powered)
		ret = pd9302a_set_dac(dev, ctrl->val);
	else
		dev->current_val = ctrl->val;
	mutex_unlock(&dev->lock);

	return ret;
}

static const struct v4l2_ctrl_ops pd9302a_ctrl_ops = {
	.s_ctrl = pd9302a_set_ctrl,
};

static const struct v4l2_subdev_internal_ops pd9302a_int_ops = {
	.open = pd9302a_open,
	.close = pd9302a_close,
};

static const struct v4l2_subdev_ops pd9302a_ops = { };

static int pd9302a_probe(struct i2c_client *client)
{
	struct pd9302a_device *dev;
	int ret;

	dev = devm_kzalloc(&client->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	mutex_init(&dev->lock);
	dev->current_val = PD9302A_DEFAULT_FOCUS_POS;

	dev->vdd = devm_regulator_get_optional(&client->dev, "vdd");
	if (IS_ERR(dev->vdd)) {
		if (PTR_ERR(dev->vdd) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev->vdd = NULL;
	}

	dev->vin = devm_regulator_get_optional(&client->dev, "vin");
	if (IS_ERR(dev->vin)) {
		if (PTR_ERR(dev->vin) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev->vin = NULL;
	}

	v4l2_i2c_subdev_init(&dev->sd, client, &pd9302a_ops);
	dev->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	dev->sd.internal_ops = &pd9302a_int_ops;

	v4l2_ctrl_handler_init(&dev->ctrls, 1);
	dev->focus = v4l2_ctrl_new_std(&dev->ctrls, &pd9302a_ctrl_ops,
				       V4L2_CID_FOCUS_ABSOLUTE, 0,
				       PD9302A_MAX_FOCUS_POS, 1,
				       PD9302A_DEFAULT_FOCUS_POS);
	if (dev->ctrls.error) {
		ret = dev->ctrls.error;
		goto err_ctrl;
	}
	dev->sd.ctrl_handler = &dev->ctrls;

	ret = media_entity_pads_init(&dev->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_ctrl;

	dev->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&dev->sd);
	if (ret < 0)
		goto err_entity;

	dev_info(&client->dev, "PD9302A VCM registered\n");
	return 0;

err_entity:
	media_entity_cleanup(&dev->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&dev->ctrls);
	return ret;
}

static void pd9302a_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct pd9302a_device *dev = sd_to_pd9302a(sd);

	v4l2_async_unregister_subdev(&dev->sd);
	v4l2_ctrl_handler_free(&dev->ctrls);
	media_entity_cleanup(&dev->sd.entity);
	mutex_lock(&dev->lock);
	pd9302a_power_off(dev);
	mutex_unlock(&dev->lock);
}

static const struct of_device_id pd9302a_of_table[] = {
	{ .compatible = "mediatek,pd9302a" },
	{ .compatible = "puya,pd9302a" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pd9302a_of_table);

static const struct i2c_device_id pd9302a_id_table[] = {
	{ PD9302A_NAME, 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, pd9302a_id_table);

static struct i2c_driver pd9302a_i2c_driver = {
	.driver = {
		.name = PD9302A_NAME,
		.of_match_table = pd9302a_of_table,
	},
	.probe = pd9302a_probe,
	.remove = pd9302a_remove,
	.id_table = pd9302a_id_table,
};

module_i2c_driver(pd9302a_i2c_driver);

MODULE_DESCRIPTION("Puya PD9302A VCM lens driver");
MODULE_LICENSE("GPL");

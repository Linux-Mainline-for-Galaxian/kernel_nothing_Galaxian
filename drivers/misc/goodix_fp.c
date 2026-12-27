// SPDX-License-Identifier: GPL-2.0
/*
 * Goodix optical under-display fingerprint driver (TEE mode) for MT6878 Galaxian
 *
 * Provides /dev/goodix_fp ioctls, netlink (protocol 29) notifications,
 * VFP 3.3V regulator, reset GPIO, IRQ GPIO, and SPI1 clock gating for
 * Trustonic TEE goodix_fp trustlet.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/goodix_fp_notify.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/sock.h>

#define GF_DEV_NAME		"goodix_fp"
#define GF_NETLINK_ROUTE	29
#define MAX_NL_MSG_LEN		16

#define GF_IOC_MAGIC		0x67

enum gf_nav_event {
	GF_NAV_NONE = 0,
	GF_NAV_FINGER_UP,
	GF_NAV_FINGER_DOWN,
	GF_NAV_UP,
	GF_NAV_DOWN,
	GF_NAV_LEFT,
	GF_NAV_RIGHT,
	GF_NAV_CLICK,
	GF_NAV_HEAVY,
	GF_NAV_LONG_PRESS,
	GF_NAV_DOUBLE_CLICK,
};

enum gf_key_event {
	GF_KEY_NONE = 0,
	GF_KEY_HOME,
	GF_KEY_POWER,
	GF_KEY_MENU,
	GF_KEY_BACK,
	GF_KEY_CAMERA,
};

struct gf_key {
	enum gf_key_event key;
	u32 value;
};

struct gf_ioc_chip_info {
	u8 vendor_id;
	u8 mode;
	u8 operation;
	u8 reserved[5];
};

enum gf_netlink_cmd {
	GF_NETLINK_TEST = 0,
	GF_NETLINK_IRQ = 1,
	GF_NETLINK_SCREEN_OFF = 2,
	GF_NETLINK_SCREEN_ON = 3,
	GF_NETLINK_FINGER_DOWN = 7,
	GF_NETLINK_FINGER_UP = 8,
	GF_NETLINK_UI_READY = 9,
	GF_NETLINK_UI_DISAPPEAR = 10,
	GF_NETLINK_SCREEN_AOD = 11,
};

struct gf_fp_notify_event {
	int hbm_status;
	int ui_status;
};

struct gf_tp_coord {
	int x;
	int y;
};

#define GF_IOC_INIT		_IOR(GF_IOC_MAGIC, 0, u8)
#define GF_IOC_EXIT		_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET		_IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK	_IOW(GF_IOC_MAGIC, 5, u32)
#define GF_IOC_DISABLE_SPI_CLK	_IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER	_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER	_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_INPUT_KEY_EVENT	_IOW(GF_IOC_MAGIC, 9, struct gf_key)
#define GF_IOC_ENTER_SLEEP_MODE	_IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO	_IOR(GF_IOC_MAGIC, 11, u8)
#define GF_IOC_REMOVE		_IO(GF_IOC_MAGIC, 12)
#define GF_IOC_CHIP_INFO	_IOW(GF_IOC_MAGIC, 13, struct gf_ioc_chip_info)
#define GF_IOC_NAV_EVENT	_IOW(GF_IOC_MAGIC, 14, enum gf_nav_event)

struct gf_dev {
	struct device *dev;
	struct miscdevice miscdev;
	struct input_dev *input;
	struct regulator *vfp;
	struct gpio_desc *reset_gpio;
	struct clk *parent_clk;
	struct clk *sel_clk;
	struct clk *spi_clk;
	int irq;

	struct sock *nl_sk;
	u32 nl_pid;

	struct mutex lock;
	bool power_on;
	bool spi_clk_on;
	bool irq_enabled;
	bool irq_requested;
	bool system_status;
};

static struct gf_dev *g_gf;

static void gf_netlink_send(struct gf_dev *gf, u8 cmd, const void *extra, size_t extra_len)
{
	struct nlmsghdr *nlh;
	struct sk_buff *skb;
	size_t msg_size = MAX_NL_MSG_LEN + extra_len;
	u8 *msg;

	if (!gf || !gf->nl_sk || !gf->nl_pid)
		return;

	skb = nlmsg_new(msg_size, GFP_ATOMIC);
	if (!skb)
		return;

	nlh = nlmsg_put(skb, 0, 0, 0, msg_size, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}

	NETLINK_CB(skb).portid = 0;
	NETLINK_CB(skb).dst_group = 0;

	msg = nlmsg_data(nlh);
	memset(msg, 0, msg_size);
	msg[0] = cmd;
	if (extra && extra_len)
		memcpy(msg + 1, extra, extra_len);

	netlink_unicast(gf->nl_sk, skb, gf->nl_pid, MSG_DONTWAIT);
}

static void gf_netlink_recv(struct sk_buff *skb)
{
	struct nlmsghdr *nlh;

	if (!g_gf || !skb)
		return;

	if (skb->len >= nlmsg_total_size(0)) {
		nlh = nlmsg_hdr(skb);
		g_gf->nl_pid = nlh->nlmsg_pid;
		dev_dbg(g_gf->dev, "netlink pid registered: %u\n", g_gf->nl_pid);
	}
}

void goodix_fp_notify_screen(bool on)
{
	if (!g_gf)
		return;
	gf_netlink_send(g_gf, on ? GF_NETLINK_SCREEN_ON : GF_NETLINK_SCREEN_OFF, NULL, 0);
}
EXPORT_SYMBOL_GPL(goodix_fp_notify_screen);

void goodix_fp_notify_ui(bool lhbm_on)
{
	struct gf_fp_notify_event ev = {
		.hbm_status = lhbm_on ? 1 : 0,
		.ui_status = lhbm_on ? 1 : 0,
	};

	if (!g_gf)
		return;
	gf_netlink_send(g_gf, lhbm_on ? GF_NETLINK_UI_READY : GF_NETLINK_UI_DISAPPEAR,
			&ev, sizeof(ev));
}
EXPORT_SYMBOL_GPL(goodix_fp_notify_ui);

void goodix_fp_notify_finger(bool down, int x, int y)
{
	struct gf_tp_coord coord = { .x = x, .y = y };

	if (!g_gf)
		return;
	gf_netlink_send(g_gf, down ? GF_NETLINK_FINGER_DOWN : GF_NETLINK_FINGER_UP,
			&coord, sizeof(coord));
}
EXPORT_SYMBOL_GPL(goodix_fp_notify_finger);

static void gf_set_power(struct gf_dev *gf, bool on)
{
	int ret;

	if (on == gf->power_on)
		return;

	if (on) {
		gpiod_set_value_cansleep(gf->reset_gpio, 0);
		if (gf->vfp) {
			ret = regulator_enable(gf->vfp);
			if (ret) {
				dev_err(gf->dev, "VFP enable failed: %d\n", ret);
				return;
			}
		}
		usleep_range(10000, 12000);
		gpiod_set_value_cansleep(gf->reset_gpio, 1);
		gf->power_on = true;
	} else {
		gpiod_set_value_cansleep(gf->reset_gpio, 0);
		if (gf->vfp)
			regulator_disable(gf->vfp);
		gf->power_on = false;
	}
}

static void gf_set_spi_clk(struct gf_dev *gf, bool on)
{
	int ret;

	if (!gf->spi_clk || on == gf->spi_clk_on)
		return;

	if (on) {
		ret = clk_prepare_enable(gf->spi_clk);
		if (ret) {
			dev_err(gf->dev, "spi_clk enable failed: %d\n", ret);
			return;
		}
		gf->spi_clk_on = true;
	} else {
		clk_disable_unprepare(gf->spi_clk);
		gf->spi_clk_on = false;
	}
}

static void gf_hw_reset(struct gf_dev *gf, unsigned int delay_ms)
{
	gpiod_set_value_cansleep(gf->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(gf->reset_gpio, 1);
	if (delay_ms)
		msleep(delay_ms);
}

static void gf_enable_irq(struct gf_dev *gf)
{
	if (gf->irq_requested && !gf->irq_enabled) {
		enable_irq(gf->irq);
		gf->irq_enabled = true;
	}
}

static void gf_disable_irq(struct gf_dev *gf)
{
	if (gf->irq_requested && gf->irq_enabled) {
		disable_irq_nosync(gf->irq);
		gf->irq_enabled = false;
	}
}

static irqreturn_t gf_irq_thread(int irq, void *data)
{
	struct gf_dev *gf = data;

	gf_netlink_send(gf, GF_NETLINK_IRQ, NULL, 0);
	return IRQ_HANDLED;
}

static int gf_open(struct inode *inode, struct file *filp)
{
	filp->private_data = g_gf;
	return 0;
}

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gf_dev *gf = filp->private_data;
	u8 nl_route = GF_NETLINK_ROUTE;
	u8 fw_info = 0;
	struct gf_key gf_key;
	struct gf_ioc_chip_info info;
	int ret = 0;

	if (!gf)
		return -EINVAL;

	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENOTTY;

	mutex_lock(&gf->lock);
	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &nl_route, sizeof(nl_route))) {
			ret = -EFAULT;
			break;
		}
		if (!gf->system_status) {
			if (gf->irq > 0 && !gf->irq_requested) {
				ret = request_threaded_irq(gf->irq, NULL, gf_irq_thread,
							   IRQF_TRIGGER_RISING | IRQF_ONESHOT,
							   "goodix_fp_irq", gf);
				if (!ret) {
					gf->irq_requested = true;
					gf->irq_enabled = true;
					gf_disable_irq(gf);
				} else {
					dev_err(gf->dev, "request_irq(%d) failed: %d\n",
						gf->irq, ret);
				}
			}
			gf->system_status = true;
		}
		break;

	case GF_IOC_EXIT:
		gf_disable_irq(gf);
		if (gf->irq_requested) {
			free_irq(gf->irq, gf);
			gf->irq_requested = false;
		}
		gf->system_status = false;
		break;

	case GF_IOC_RESET:
		gf_hw_reset(gf, 60);
		break;

	case GF_IOC_ENABLE_IRQ:
		gf_enable_irq(gf);
		break;

	case GF_IOC_DISABLE_IRQ:
		gf_disable_irq(gf);
		break;

	case GF_IOC_ENABLE_SPI_CLK:
		gf_set_spi_clk(gf, true);
		break;

	case GF_IOC_DISABLE_SPI_CLK:
		gf_set_spi_clk(gf, false);
		break;

	case GF_IOC_ENABLE_POWER:
		gf_set_power(gf, true);
		break;

	case GF_IOC_DISABLE_POWER:
		gf_set_power(gf, false);
		break;

	case GF_IOC_INPUT_KEY_EVENT:
		if (copy_from_user(&gf_key, (void __user *)arg, sizeof(gf_key))) {
			ret = -EFAULT;
			break;
		}
		if (gf->input && gf_key.key == GF_KEY_HOME) {
			input_report_key(gf->input, KEY_HOMEPAGE, gf_key.value);
			input_sync(gf->input);
		}
		break;

	case GF_IOC_GET_FW_INFO:
		if (copy_to_user((void __user *)arg, &fw_info, sizeof(fw_info)))
			ret = -EFAULT;
		break;

	case GF_IOC_CHIP_INFO:
		if (copy_from_user(&info, (void __user *)arg, sizeof(info)))
			ret = -EFAULT;
		break;

	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_REMOVE:
	case GF_IOC_NAV_EVENT:
		break;

	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&gf->lock);
	return ret;
}

static const struct file_operations gf_fops = {
	.owner = THIS_MODULE,
	.open = gf_open,
	.unlocked_ioctl = gf_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int gf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gf_dev *gf;
	struct netlink_kernel_cfg nl_cfg = {
		.input = gf_netlink_recv,
	};
	int ret;

	gf = devm_kzalloc(dev, sizeof(*gf), GFP_KERNEL);
	if (!gf)
		return -ENOMEM;

	gf->dev = dev;
	mutex_init(&gf->lock);

	gf->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(gf->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gf->reset_gpio), "failed to get reset gpio\n");

	gf->vfp = devm_regulator_get_optional(dev, "vfp");
	if (IS_ERR(gf->vfp)) {
		if (PTR_ERR(gf->vfp) == -ENODEV)
			gf->vfp = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(gf->vfp), "failed to get vfp regulator\n");
	}
	if (gf->vfp)
		regulator_set_voltage(gf->vfp, 3300000, 3300000);

	gf->parent_clk = devm_clk_get_optional(dev, "parent-clk");
	gf->sel_clk = devm_clk_get_optional(dev, "sel-clk");
	gf->spi_clk = devm_clk_get_optional(dev, "spi-clk");
	if (IS_ERR(gf->parent_clk) || IS_ERR(gf->sel_clk) || IS_ERR(gf->spi_clk))
		return dev_err_probe(dev, -EPROBE_DEFER, "failed to get spi1 clocks\n");

	if (gf->sel_clk && gf->parent_clk)
		clk_set_parent(gf->sel_clk, gf->parent_clk);

	gf->irq = platform_get_irq_optional(pdev, 0);

	gf->input = devm_input_allocate_device(dev);
	if (gf->input) {
		gf->input->name = "gf-keys";
		__set_bit(EV_KEY, gf->input->evbit);
		__set_bit(KEY_HOMEPAGE, gf->input->keybit);
		ret = input_register_device(gf->input);
		if (ret)
			gf->input = NULL;
	}

	gf->nl_sk = netlink_kernel_create(&init_net, GF_NETLINK_ROUTE, &nl_cfg);
	if (!gf->nl_sk) {
		dev_err(dev, "failed to create netlink socket %d\n", GF_NETLINK_ROUTE);
		return -ENOMEM;
	}

	gf->miscdev.minor = MISC_DYNAMIC_MINOR;
	gf->miscdev.name = GF_DEV_NAME;
	gf->miscdev.fops = &gf_fops;
	ret = misc_register(&gf->miscdev);
	if (ret) {
		netlink_kernel_release(gf->nl_sk);
		return ret;
	}

	g_gf = gf;
	platform_set_drvdata(pdev, gf);
	gf_set_power(gf, true);
	dev_info(dev, "Goodix FP TEE driver probed (irq=%d)\n", gf->irq);
	return 0;
}

static void gf_remove(struct platform_device *pdev)
{
	struct gf_dev *gf = platform_get_drvdata(pdev);

	g_gf = NULL;
	misc_deregister(&gf->miscdev);
	if (gf->irq_requested)
		free_irq(gf->irq, gf);
	gf_set_spi_clk(gf, false);
	gf_set_power(gf, false);
	if (gf->nl_sk)
		netlink_kernel_release(gf->nl_sk);
}

static const struct of_device_id gf_of_match[] = {
	{ .compatible = "goodix,goodix-fp" },
	{ .compatible = "mediatek,goodix-fp" },
	{ }
};
MODULE_DEVICE_TABLE(of, gf_of_match);

static struct platform_driver gf_driver = {
	.probe = gf_probe,
	.remove = gf_remove,
	.driver = {
		.name = GF_DEV_NAME,
		.of_match_table = gf_of_match,
	},
};
module_platform_driver(gf_driver);

MODULE_DESCRIPTION("Goodix Fingerprint TEE Driver for MT6878 Galaxian");
MODULE_LICENSE("GPL");

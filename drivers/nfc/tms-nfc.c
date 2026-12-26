// SPDX-License-Identifier: GPL-2.0
/*
 * Mainline I2C NCI char driver for TsingTeng (TMS) THN31 NFC controller
 * Adapted for Nothing Phone (3a) Lite (MT6878) on Linux 7.4
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define TMS_NFC_MAX_BUF		4096
#define TMS_NFC_RETRY_TIMES	3

#define NFC_MAGIC		0xE9
#define NFC_SET_STATE		_IOW(NFC_MAGIC, 0x01, long)
#define NFC_SET_ESE_STATE	_IOW(NFC_MAGIC, 0x02, long)
#define NFC_GET_ESE_STATE	_IOR(NFC_MAGIC, 0x03, long)
#define NFC_IRQ_STATE		_IOW(NFC_MAGIC, 0x0C, long)

enum {
	NFCC_POWER_OFF		= 0,
	NFCC_POWER_ON		= 1,
	NFCC_FW_DWNLD_ON	= 4,
	NFCC_HARD_RESET		= 5,
	NFCC_FW_DWNLD_OFF	= 6,
	NFC_DLD_PWR_VEN_ON	= 10,
	NFC_DLD_PWR_VEN_OFF	= 11,
	NFC_DLD_PWR_DL_ON	= 12,
	NFC_DLD_PWR_DL_OFF	= 13,
	NFC_DLD_FLUSH		= 14,
};

struct tms_nfc {
	struct i2c_client *client;
	struct miscdevice miscdev;
	struct gpio_desc *irq_gpiod;
	struct gpio_desc *ven_gpiod;
	struct gpio_desc *dwnld_gpiod;
	struct mutex read_mutex;
	struct mutex write_mutex;
	spinlock_t irq_lock;
	wait_queue_head_t read_wq;
	int irq;
	bool irq_enabled;
	bool release_read;
	size_t last_read_count;
	u8 *rx_buf;
	u8 *tx_buf;
};

static void tms_nfc_enable_irq(struct tms_nfc *nfc)
{
	unsigned long flags;

	spin_lock_irqsave(&nfc->irq_lock, flags);
	if (!nfc->irq_enabled) {
		nfc->irq_enabled = true;
		enable_irq(nfc->irq);
	}
	spin_unlock_irqrestore(&nfc->irq_lock, flags);
}

static void tms_nfc_disable_irq_nosync(struct tms_nfc *nfc)
{
	unsigned long flags;

	spin_lock_irqsave(&nfc->irq_lock, flags);
	if (nfc->irq_enabled) {
		disable_irq_nosync(nfc->irq);
		nfc->irq_enabled = false;
	}
	spin_unlock_irqrestore(&nfc->irq_lock, flags);
}

static irqreturn_t tms_nfc_irq_handler(int irq, void *dev_id)
{
	struct tms_nfc *nfc = dev_id;

	tms_nfc_disable_irq_nosync(nfc);
	wake_up_interruptible(&nfc->read_wq);
	return IRQ_HANDLED;
}

static int tms_nfc_open(struct inode *inode, struct file *filp)
{
	struct tms_nfc *nfc = container_of(filp->private_data,
					   struct tms_nfc, miscdev);

	filp->private_data = nfc;
	nfc->release_read = false;
	nfc->last_read_count = 0;
	return 0;
}

static int tms_nfc_release(struct inode *inode, struct file *filp)
{
	struct tms_nfc *nfc = filp->private_data;

	tms_nfc_disable_irq_nosync(nfc);
	return 0;
}

static ssize_t tms_nfc_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *offset)
{
	struct tms_nfc *nfc = filp->private_data;
	int ret;

	if (count > TMS_NFC_MAX_BUF)
		count = TMS_NFC_MAX_BUF;
	if (!count)
		return 0;

	mutex_lock(&nfc->read_mutex);

	if (!gpiod_get_value_cansleep(nfc->irq_gpiod)) {
		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}
		nfc->release_read = false;
		tms_nfc_enable_irq(nfc);
		ret = wait_event_interruptible(nfc->read_wq,
			gpiod_get_value_cansleep(nfc->irq_gpiod) ||
			nfc->release_read);
		if (ret)
			goto out;
		if (nfc->release_read) {
			nfc->release_read = false;
			ret = -EIO;
			goto out;
		}
	}

	{
		bool extra = (count == 1 && nfc->last_read_count == 3);
		size_t xfer_len = extra ? 2 : count;

		ret = i2c_master_recv(nfc->client, nfc->rx_buf, xfer_len);
		if (ret < 0) {
			dev_err(&nfc->client->dev, "i2c_master_recv failed: %d\n", ret);
			goto out;
		}
		nfc->last_read_count = count;
		if (extra && ret == 2)
			ret = 1;
	}

	if (copy_to_user(buf, nfc->rx_buf, ret)) {
		ret = -EFAULT;
		goto out;
	}

out:
	mutex_unlock(&nfc->read_mutex);
	return ret;
}

static ssize_t tms_nfc_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *offset)
{
	struct tms_nfc *nfc = filp->private_data;
	int ret = 0, retry;

	if (count > TMS_NFC_MAX_BUF)
		count = TMS_NFC_MAX_BUF;
	if (!count)
		return 0;

	mutex_lock(&nfc->write_mutex);

	if (copy_from_user(nfc->tx_buf, buf, count)) {
		ret = -EFAULT;
		goto out;
	}

	for (retry = 0; retry < TMS_NFC_RETRY_TIMES; retry++) {
		ret = i2c_master_send(nfc->client, nfc->tx_buf, count);
		if (ret == (int)count)
			break;
		usleep_range(5000, 5100);
	}

	if (ret < 0)
		dev_err(&nfc->client->dev, "i2c_master_send failed: %d\n", ret);

out:
	mutex_unlock(&nfc->write_mutex);
	return ret;
}

static __poll_t tms_nfc_poll(struct file *filp, poll_table *wait)
{
	struct tms_nfc *nfc = filp->private_data;

	poll_wait(filp, &nfc->read_wq, wait);

	if (gpiod_get_value_cansleep(nfc->irq_gpiod))
		return EPOLLIN | EPOLLRDNORM;

	tms_nfc_enable_irq(nfc);
	return 0;
}

static long tms_nfc_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct tms_nfc *nfc = filp->private_data;

	switch (cmd) {
	case NFC_SET_STATE:
		switch (arg) {
		case NFCC_POWER_OFF:
		case NFC_DLD_PWR_VEN_OFF:
			tms_nfc_disable_irq_nosync(nfc);
			gpiod_set_value_cansleep(nfc->ven_gpiod, 0);
			msleep(10);
			break;
		case NFCC_POWER_ON:
		case NFC_DLD_PWR_VEN_ON:
			gpiod_set_value_cansleep(nfc->ven_gpiod, 1);
			msleep(10);
			break;
		case NFCC_HARD_RESET:
			tms_nfc_disable_irq_nosync(nfc);
			gpiod_set_value_cansleep(nfc->ven_gpiod, 0);
			msleep(10);
			gpiod_set_value_cansleep(nfc->ven_gpiod, 1);
			msleep(10);
			break;
		case NFCC_FW_DWNLD_ON:
		case NFC_DLD_PWR_DL_ON:
			if (nfc->dwnld_gpiod)
				gpiod_set_value_cansleep(nfc->dwnld_gpiod, 1);
			break;
		case NFCC_FW_DWNLD_OFF:
		case NFC_DLD_PWR_DL_OFF:
			if (nfc->dwnld_gpiod)
				gpiod_set_value_cansleep(nfc->dwnld_gpiod, 0);
			break;
		case NFC_DLD_FLUSH:
			nfc->release_read = true;
			wake_up_interruptible(&nfc->read_wq);
			break;
		default:
			return -EINVAL;
		}
		return 0;
	case NFC_IRQ_STATE:
		if (arg)
			tms_nfc_enable_irq(nfc);
		else
			tms_nfc_disable_irq_nosync(nfc);
		return 0;
	case NFC_SET_ESE_STATE:
	case NFC_GET_ESE_STATE:
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations tms_nfc_fops = {
	.owner		= THIS_MODULE,
	.open		= tms_nfc_open,
	.release	= tms_nfc_release,
	.read		= tms_nfc_read,
	.write		= tms_nfc_write,
	.poll		= tms_nfc_poll,
	.unlocked_ioctl	= tms_nfc_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static int tms_nfc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tms_nfc *nfc;
	int ret;

	nfc = devm_kzalloc(dev, sizeof(*nfc), GFP_KERNEL);
	if (!nfc)
		return -ENOMEM;

	nfc->rx_buf = devm_kmalloc(dev, TMS_NFC_MAX_BUF, GFP_KERNEL);
	nfc->tx_buf = devm_kmalloc(dev, TMS_NFC_MAX_BUF, GFP_KERNEL);
	if (!nfc->rx_buf || !nfc->tx_buf)
		return -ENOMEM;

	nfc->client = client;
	mutex_init(&nfc->read_mutex);
	mutex_init(&nfc->write_mutex);
	spin_lock_init(&nfc->irq_lock);
	init_waitqueue_head(&nfc->read_wq);

	nfc->irq_gpiod = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(nfc->irq_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->irq_gpiod),
				     "failed to get irq gpio\n");

	nfc->ven_gpiod = devm_gpiod_get(dev, "ven", GPIOD_OUT_HIGH);
	if (IS_ERR(nfc->ven_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->ven_gpiod),
				     "failed to get ven gpio\n");

	nfc->dwnld_gpiod = devm_gpiod_get_optional(dev, "download", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->dwnld_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->dwnld_gpiod),
				     "failed to get download gpio\n");

	nfc->irq = gpiod_to_irq(nfc->irq_gpiod);
	if (nfc->irq < 0)
		return dev_err_probe(dev, nfc->irq, "failed to map irq gpio\n");

	nfc->irq_enabled = true;
	ret = devm_request_irq(dev, nfc->irq, tms_nfc_irq_handler,
			       IRQF_TRIGGER_HIGH, "tms_nfc", nfc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");
	tms_nfc_disable_irq_nosync(nfc);

	nfc->miscdev.minor = MISC_DYNAMIC_MINOR;
	nfc->miscdev.name = "tms_nfc";
	nfc->miscdev.fops = &tms_nfc_fops;
	ret = misc_register(&nfc->miscdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register /dev/tms_nfc\n");

	i2c_set_clientdata(client, nfc);
	dev_info(dev, "TMS THN31 NFC registered (/dev/tms_nfc, irq=%d)\n", nfc->irq);
	return 0;
}

static void tms_nfc_remove(struct i2c_client *client)
{
	struct tms_nfc *nfc = i2c_get_clientdata(client);

	tms_nfc_disable_irq_nosync(nfc);
	misc_deregister(&nfc->miscdev);
	gpiod_set_value_cansleep(nfc->ven_gpiod, 0);
}

static const struct of_device_id tms_nfc_of_match[] = {
	{ .compatible = "tms,nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, tms_nfc_of_match);

static const struct i2c_device_id tms_nfc_id[] = {
	{ "tms_nfc" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tms_nfc_id);

static struct i2c_driver tms_nfc_driver = {
	.driver = {
		.name = "tms_nfc",
		.of_match_table = tms_nfc_of_match,
	},
	.probe = tms_nfc_probe,
	.remove = tms_nfc_remove,
	.id_table = tms_nfc_id,
};
module_i2c_driver(tms_nfc_driver);

MODULE_DESCRIPTION("TMS THN31 NFC I2C char driver");
MODULE_LICENSE("GPL");

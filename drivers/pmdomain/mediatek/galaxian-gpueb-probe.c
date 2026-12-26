// SPDX-License-Identifier: GPL-2.0-only
#include <linux/completion.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mailbox_client.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/workqueue.h>

#define GPUEB_GPR_PA		0x13c3fd1cULL
#define GPUEB_GPR_SIZE		0x64
#define GPUEB_GPR13_OFF		0x34

#define GPUEB_SHARED_PA		0x7fe70000ULL
#define GPUEB_SHARED_SIZE	0x4000
#define GPUEB_POWER_COUNT_OFF	0x1c
#define GPUEB_POWER_CTL_OFF	0xc4

#define GPUEB_WORDS		8

struct galaxian_gpueb_pd {
	struct device *dev;
	struct generic_pm_domain genpd;
	struct mbox_client client;
	struct mbox_chan *chan;
	struct completion rx_done;
	struct mutex lock;
	void __iomem *gpr;
	void __iomem *shared;
	u32 magic;
	u32 rx[GPUEB_WORDS];
	bool powered;
	bool suspended;
	bool was_powered;
	struct delayed_work boost_work;
	int boost_retries;
};

static void gpueb_rx_cb(struct mbox_client *cl, void *mssg)
{
	struct galaxian_gpueb_pd *gp =
		container_of(cl, struct galaxian_gpueb_pd, client);
	if (mssg)
		memcpy(gp->rx, mssg, sizeof(gp->rx));
	complete(&gp->rx_done);
}

static int gpueb_xfer_locked(struct galaxian_gpueb_pd *gp, const u32 *tx,
			     const char *tag)
{
	int ret;

	reinit_completion(&gp->rx_done);
	memset(gp->rx, 0, sizeof(gp->rx));
	ret = mbox_send_message(gp->chan, (void *)tx);
	if (ret < 0) {
		dev_err(gp->dev, "%s: mbox_send_message failed: %d\n", tag, ret);
		return ret;
	}
	if (!wait_for_completion_timeout(&gp->rx_done, msecs_to_jiffies(3000))) {
		dev_err(gp->dev, "%s: RX timeout\n", tag);
		return -ETIMEDOUT;
	}
	dev_info(gp->dev, "%s reply: %08x %08x %08x %08x %08x\n",
		 tag, gp->rx[0], gp->rx[1], gp->rx[2], gp->rx[3], gp->rx[4]);
	return 0;
}

static int gpueb_pd_set_locked(struct galaxian_gpueb_pd *gp, bool on)
{
	u32 tx[GPUEB_WORDS] = {};
	int ret = 0;

	if (gp->powered == on)
		return 0;

	tx[0] = gp->magic;
	tx[1] = 6; /* POWER_CONTROL */
	tx[4] = on ? 1 : 0;
	ret = gpueb_xfer_locked(gp, tx, on ? "POWER_CONTROL(1)" : "POWER_CONTROL(0)");
	if (!ret) {
		gp->powered = on;
		if (on) {
			u32 opp = readl(gp->shared + 0x04);
			u32 opp_num = readl(gp->shared + 0x0c);
			u32 fgpu = readl(gp->shared + 0x44);
			u32 fstack = readl(gp->shared + 0x48);
			u32 vgpu = readl(gp->shared + 0x5c);
			u32 tx_opp[GPUEB_WORDS] = {};

			dev_info(gp->dev, "GPUEB before commit: opp=%u/%u fgpu=%ukHz fstack=%ukHz vgpu=%u\n",
				 opp, opp_num, fgpu, fstack, vgpu);
			tx_opp[0] = gp->magic;
			tx_opp[1] = 8; /* CMD_COMMIT */
			tx_opp[2] = 0; /* TARGET_DEFAULT */
			tx_opp[4] = 0; /* OPP 0 (max freq) */
			gpueb_xfer_locked(gp, tx_opp, "CMD_COMMIT(0)");
			dev_info(gp->dev, "GPUEB after commit: opp=%u/%u fgpu=%ukHz fstack=%ukHz vgpu=%u\n",
				 readl(gp->shared + 0x04), readl(gp->shared + 0x0c),
				 readl(gp->shared + 0x44), readl(gp->shared + 0x48),
				 readl(gp->shared + 0x5c));
			if (readl(gp->shared + 0x04) != 0) {
				gp->boost_retries = 0;
				schedule_delayed_work(&gp->boost_work, msecs_to_jiffies(100));
			}
		}
	}
	return ret;
}

static int gpueb_pd_set(struct generic_pm_domain *domain, bool on)
{
	struct galaxian_gpueb_pd *gp =
		container_of(domain, struct galaxian_gpueb_pd, genpd);
	int ret = 0;

	mutex_lock(&gp->lock);
	if (!gp->suspended)
		ret = gpueb_pd_set_locked(gp, on);
	mutex_unlock(&gp->lock);
	return ret;
}

static int gpueb_pd_power_on(struct generic_pm_domain *domain)
{
	return gpueb_pd_set(domain, true);
}

static int gpueb_pd_power_off(struct generic_pm_domain *domain)
{
	return gpueb_pd_set(domain, false);
}



static void gpueb_boost_work_fn(struct work_struct *work)
{
	struct galaxian_gpueb_pd *gp =
		container_of(to_delayed_work(work), struct galaxian_gpueb_pd, boost_work);
	u32 tx_opp[GPUEB_WORDS] = {};
	u32 opp;

	mutex_lock(&gp->lock);
	if (!gp->powered || gp->suspended) {
		mutex_unlock(&gp->lock);
		return;
	}
	opp = readl(gp->shared + 0x04);
	if (opp != 0) {
		tx_opp[0] = gp->magic;
		tx_opp[1] = 8; /* CMD_COMMIT */
		tx_opp[2] = 0; /* TARGET_DEFAULT */
		tx_opp[4] = 0; /* OPP 0 (max freq) */
		gpueb_xfer_locked(gp, tx_opp, "CMD_COMMIT_RETRY(0)");
		opp = readl(gp->shared + 0x04);
		dev_info(gp->dev, "GPUEB retry %d: opp=%u/%u fgpu=%ukHz vgpu=%u\n",
			 gp->boost_retries, opp, readl(gp->shared + 0x0c),
			 readl(gp->shared + 0x44), readl(gp->shared + 0x5c));
		if (opp != 0 && gp->boost_retries < 8) {
			gp->boost_retries++;
			schedule_delayed_work(&gp->boost_work, msecs_to_jiffies(500));
		}
	}
	mutex_unlock(&gp->lock);
}

static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct galaxian_gpueb_pd *gp = dev_get_drvdata(dev);
	int len = 0, i;

	len += sysfs_emit_at(buf, len, "powered=%d opp=%u/%u fgpu=%ukHz fstack=%ukHz vgpu=%u\n",
			     gp->powered, readl(gp->shared + 0x04), readl(gp->shared + 0x0c),
			     readl(gp->shared + 0x44), readl(gp->shared + 0x48),
			     readl(gp->shared + 0x5c));
	for (i = 0; i < 64; i += 8) {
		len += sysfs_emit_at(buf, len, "%02x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
				     i * 4,
				     readl(gp->shared + (i + 0) * 4), readl(gp->shared + (i + 1) * 4),
				     readl(gp->shared + (i + 2) * 4), readl(gp->shared + (i + 3) * 4),
				     readl(gp->shared + (i + 4) * 4), readl(gp->shared + (i + 5) * 4),
				     readl(gp->shared + (i + 6) * 4), readl(gp->shared + (i + 7) * 4));
	}
	return len;
}
static DEVICE_ATTR_RO(status);

static ssize_t cmd_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct galaxian_gpueb_pd *gp = dev_get_drvdata(dev);
	u32 tx[GPUEB_WORDS] = {};
	u32 c1 = 0, c2 = 0, c3 = 0, c4 = 0, c5 = 0;
	int n, ret;

	n = sscanf(buf, "%u %u %u %u %u", &c1, &c2, &c3, &c4, &c5);
	if (n < 1)
		return -EINVAL;
	tx[0] = gp->magic;
	tx[1] = c1;
	tx[2] = c2;
	tx[3] = c3;
	tx[4] = c4;
	tx[5] = c5;
	mutex_lock(&gp->lock);
	ret = gpueb_xfer_locked(gp, tx, "SYSFS_CMD");
	mutex_unlock(&gp->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(cmd);

static int gpueb_probe_drv(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct galaxian_gpueb_pd *gp;
	u32 tx[GPUEB_WORDS] = {};
	u32 gpr13, pctl;
	int ret;

	gp = devm_kzalloc(dev, sizeof(*gp), GFP_KERNEL);
	if (!gp)
		return -ENOMEM;

	gp->dev = dev;
	mutex_init(&gp->lock);
	init_completion(&gp->rx_done);
	INIT_DELAYED_WORK(&gp->boost_work, gpueb_boost_work_fn);
	gp->client.dev = dev;
	gp->client.rx_callback = gpueb_rx_cb;
	gp->client.tx_block = true;
	gp->client.tx_tout = 2000;

	gp->gpr = devm_ioremap(dev, GPUEB_GPR_PA, GPUEB_GPR_SIZE);
	gp->shared = devm_ioremap_wc(dev, GPUEB_SHARED_PA, GPUEB_SHARED_SIZE);
	if (!gp->gpr || !gp->shared)
		return -ENOMEM;

	gp->chan = mbox_request_channel_byname(&gp->client, "gpufreq");
	if (IS_ERR(gp->chan))
		return dev_err_probe(dev, PTR_ERR(gp->chan),
				     "mbox_request_channel_byname failed\n");

	gpr13 = readl(gp->gpr + GPUEB_GPR13_OFF);
	if (!gpr13) {
		dev_err(dev, "GPUEB GPR13=0 (handshake not armed)\n");
		mbox_free_channel(gp->chan);
		return -ENODEV;
	}
	gp->magic = gpr13;

	memset_io(gp->shared, 0, GPUEB_SHARED_SIZE);
	wmb();
	writel(0, gp->gpr + GPUEB_GPR13_OFF);
	wmb();

	tx[0] = gp->magic;
	tx[4] = lower_32_bits(GPUEB_SHARED_PA);
	tx[5] = upper_32_bits(GPUEB_SHARED_PA);
	tx[6] = GPUEB_SHARED_SIZE;
	ret = gpueb_xfer_locked(gp, tx, "INIT_SHARED_MEM");
	if (ret) {
		mbox_free_channel(gp->chan);
		return ret;
	}

	pctl = readl(gp->shared + GPUEB_POWER_CTL_OFF);
	dev_info(dev, "GPUEB ready: magic=0x%08x power_control=0x%08x\n",
		 gp->magic, pctl);
	if (!pctl) {
		mbox_free_channel(gp->chan);
		return -EACCES;
	}

	gp->genpd.name = "gpueb-mfg";
	gp->genpd.power_on = gpueb_pd_power_on;
	gp->genpd.power_off = gpueb_pd_power_off;
	ret = pm_genpd_init(&gp->genpd, NULL, true);
	if (ret) {
		mbox_free_channel(gp->chan);
		return ret;
	}

	ret = of_genpd_add_provider_simple(dev->of_node, &gp->genpd);
	if (ret) {
		pm_genpd_remove(&gp->genpd);
		mbox_free_channel(gp->chan);
		return ret;
	}

	platform_set_drvdata(pdev, gp);
	device_create_file(dev, &dev_attr_status);
	device_create_file(dev, &dev_attr_cmd);
	return 0;
}

static int gpueb_probe_suspend(struct device *dev)
{
	struct galaxian_gpueb_pd *gp = dev_get_drvdata(dev);
	int ret = 0;

	cancel_delayed_work_sync(&gp->boost_work);
	mutex_lock(&gp->lock);
	gp->was_powered = gp->powered;
	gp->suspended = true;
	if (gp->powered)
		ret = gpueb_pd_set_locked(gp, false);
	mutex_unlock(&gp->lock);
	return ret;
}

static int gpueb_probe_resume(struct device *dev)
{
	struct galaxian_gpueb_pd *gp = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&gp->lock);
	gp->suspended = false;
	if (gp->was_powered)
		ret = gpueb_pd_set_locked(gp, true);
	mutex_unlock(&gp->lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gpueb_probe_pm_ops,
				gpueb_probe_suspend, gpueb_probe_resume);

static const struct of_device_id gpueb_probe_of_ids[] = {
	{ .compatible = "nothing,galaxian-gpueb-probe" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpueb_probe_of_ids);

static struct platform_driver gpueb_probe_driver = {
	.probe = gpueb_probe_drv,
	.driver = {
		.name = "galaxian-gpueb-probe",
		.of_match_table = gpueb_probe_of_ids,
		.pm = pm_sleep_ptr(&gpueb_probe_pm_ops),
	},
};
builtin_platform_driver(gpueb_probe_driver);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Galaxian GPUEB genpd power-domain provider");

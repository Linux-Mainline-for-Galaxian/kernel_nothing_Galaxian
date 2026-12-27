// SPDX-License-Identifier: GPL-2.0
/*
 * Minimal MediaTek SCP RV (RISC-V) driver for MT6878 mainline port.
 * Handles mailbox/IPI registration, scp_share reserved memory layout,
 * awake lock/unlock, and ATF secure reset release.
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-mbox.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/soc/mediatek/mtk_tinysys_ipi.h>
#include <linux/spinlock.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "include/scp.h"

#define MTK_TINYSYS_SCP_KERNEL_OP_RESET_SET		2
#define MTK_TINYSYS_SCP_KERNEL_OP_RESET_RELEASE		3

#define SCP_TO_SPM_REG_OFF		0x0094
#define SCP_CFGREG_AP_SPM_CLR_OFF	0x0018
#define INFRA_IRQ_SET_OFF		0x0B14
#define INFRA_IRQ_CLEAR_OFF		0x0B18
#define AP_AWAKE_LOCK			0
#define AP_AWAKE_UNLOCK			1
#define MEMORY_TBL_ELEM_NUM		3

struct scp_reserve_mblock {
	enum scp_reserve_mem_id_t num;
	u64 start_phys;
	u64 start_virt;
	u64 size;
	u32 alignment;
};

static struct scp_reserve_mblock scp_reserve_mblock[NUMS_MEM_ID];

static void __iomem *scp_sram_base;
static void __iomem *scp_cfg_base;
static void __iomem *scp_cfgreg_ap_base;
static void __iomem *scp_infracfg_base;
static bool scp_cfgreg_ap_en;
static bool scp_secure_dump;
static u32 scp_awake_timeout = 30000;

static phys_addr_t scp_mem_base_phys;
static phys_addr_t scp_mem_base_virt;
static phys_addr_t scp_mem_size;

static unsigned int scp_ready[SCP_CORE_TOTAL];
static int scp_awake_counts[SCP_CORE_TOTAL];
static DEFINE_SPINLOCK(scp_awake_spinlock);
static DEFINE_MUTEX(scp_A_notify_mutex);
static BLOCKING_NOTIFIER_HEAD(scp_A_notify_list);
static struct work_struct scp_ready_work;

static u32 msg_scp_ready0;
static u32 msg_scp_ready1;

struct mtk_mbox_info *scp_mbox_info;
struct mtk_mbox_pin_send *scp_mbox_pin_send;
EXPORT_SYMBOL(scp_mbox_pin_send);
struct mtk_mbox_pin_recv *scp_mbox_pin_recv;
EXPORT_SYMBOL(scp_mbox_pin_recv);

static int scp_clr_spm_reg(void *unused)
{
	if (scp_cfgreg_ap_en && scp_cfgreg_ap_base)
		writel(0x1, scp_cfgreg_ap_base + SCP_CFGREG_AP_SPM_CLR_OFF);
	else if (scp_cfg_base)
		writel(0x1, scp_cfg_base + SCP_TO_SPM_REG_OFF);
	return 0;
}

int scp_awake_lock(void *_scp_id)
{
	enum scp_core_id scp_id = (enum scp_core_id)(uintptr_t)_scp_id;
	unsigned long flags;
	u32 count = 0, tmp;
	int ret = -1;

	if (scp_id >= SCP_CORE_TOTAL || !scp_ready[scp_id])
		return -1;
	if (!scp_infracfg_base)
		return 0;

	spin_lock_irqsave(&scp_awake_spinlock, flags);
	if (scp_awake_counts[scp_id] > 0) {
		scp_awake_counts[scp_id]++;
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return 0;
	}

	writel(0xA0 | (1 << AP_AWAKE_LOCK), scp_infracfg_base + INFRA_IRQ_SET_OFF);
	while (++count != scp_awake_timeout) {
		tmp = readl(scp_infracfg_base + INFRA_IRQ_SET_OFF);
		if ((tmp & 0xA0) != 0xA0)
			break;
		if (!((tmp & 0x0f) & (1 << AP_AWAKE_LOCK))) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	writel(0xA0 | (1 << AP_AWAKE_LOCK), scp_infracfg_base + INFRA_IRQ_CLEAR_OFF);

	if (ret == 0)
		scp_awake_counts[scp_id]++;
	spin_unlock_irqrestore(&scp_awake_spinlock, flags);

	if (ret != 0)
		pr_notice("[SCP] awake lock timeout (%uus)\n", count * 10);
	return ret;
}
EXPORT_SYMBOL_GPL(scp_awake_lock);

int scp_awake_unlock(void *_scp_id)
{
	enum scp_core_id scp_id = (enum scp_core_id)(uintptr_t)_scp_id;
	unsigned long flags;
	u32 count = 0, tmp;
	int ret = -1;

	if (scp_id >= SCP_CORE_TOTAL || !scp_ready[scp_id])
		return -1;
	if (!scp_infracfg_base)
		return 0;

	spin_lock_irqsave(&scp_awake_spinlock, flags);
	if (scp_awake_counts[scp_id] > 1) {
		scp_awake_counts[scp_id]--;
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return 0;
	}
	if (scp_awake_counts[scp_id] <= 0) {
		spin_unlock_irqrestore(&scp_awake_spinlock, flags);
		return 0;
	}

	writel(0xA0 | (1 << AP_AWAKE_UNLOCK), scp_infracfg_base + INFRA_IRQ_SET_OFF);
	while (++count != scp_awake_timeout) {
		tmp = readl(scp_infracfg_base + INFRA_IRQ_SET_OFF);
		if ((tmp & 0xA0) != 0xA0)
			break;
		if (!((tmp & 0x0f) & (1 << AP_AWAKE_UNLOCK))) {
			ret = 0;
			break;
		}
		udelay(10);
	}
	writel(0xA0 | (1 << AP_AWAKE_UNLOCK), scp_infracfg_base + INFRA_IRQ_CLEAR_OFF);

	scp_awake_counts[scp_id] = 0;
	spin_unlock_irqrestore(&scp_awake_spinlock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(scp_awake_unlock);

struct mtk_mbox_device scp_mboxdev = {
	.name = "scp_mboxdev",
	.post_cb = (mbox_rx_cb_t)scp_clr_spm_reg,
};
EXPORT_SYMBOL(scp_mboxdev);

struct mtk_ipi_device scp_ipidev = {
	.name = "scp_ipidev",
	.id = IPI_DEV_SCP,
	.mbdev = &scp_mboxdev,
	.pre_cb = (ipi_tx_cb_t)scp_awake_lock,
	.post_cb = (ipi_tx_cb_t)scp_awake_unlock,
	.prdata = 0,
};
EXPORT_SYMBOL(scp_ipidev);

unsigned int is_scp_ready(enum scp_core_id id)
{
	if (id >= SCP_CORE_TOTAL)
		return 0;
	return scp_ready[id];
}
EXPORT_SYMBOL_GPL(is_scp_ready);

void scp_A_register_notify(struct notifier_block *nb)
{
	mutex_lock(&scp_A_notify_mutex);
	blocking_notifier_chain_register(&scp_A_notify_list, nb);
	if (scp_ready[SCP_A_ID])
		nb->notifier_call(nb, SCP_EVENT_READY, NULL);
	mutex_unlock(&scp_A_notify_mutex);
}
EXPORT_SYMBOL_GPL(scp_A_register_notify);

void scp_A_unregister_notify(struct notifier_block *nb)
{
	mutex_lock(&scp_A_notify_mutex);
	blocking_notifier_chain_unregister(&scp_A_notify_list, nb);
	mutex_unlock(&scp_A_notify_mutex);
}
EXPORT_SYMBOL_GPL(scp_A_unregister_notify);

phys_addr_t scp_get_reserve_mem_phys(enum scp_reserve_mem_id_t id)
{
	if (id >= NUMS_MEM_ID)
		return 0;
	return scp_reserve_mblock[id].start_phys;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_phys);

phys_addr_t scp_get_reserve_mem_virt(enum scp_reserve_mem_id_t id)
{
	if (id >= NUMS_MEM_ID)
		return 0;
	return scp_reserve_mblock[id].start_virt;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_virt);

phys_addr_t scp_get_reserve_mem_size(enum scp_reserve_mem_id_t id)
{
	if (id >= NUMS_MEM_ID)
		return 0;
	return scp_reserve_mblock[id].size;
}
EXPORT_SYMBOL_GPL(scp_get_reserve_mem_size);

void scp_register_feature(enum feature_id id) {}
EXPORT_SYMBOL_GPL(scp_register_feature);
void scp_deregister_feature(enum feature_id id) {}
EXPORT_SYMBOL_GPL(scp_deregister_feature);
int sensor_control_scp(enum feature_id id, int freq) { return 0; }
EXPORT_SYMBOL_GPL(sensor_control_scp);

void scp_wdt_reset(int cpu_id)
{
	struct arm_smccc_res res;

	pr_notice("[SCP] wdt reset requested (cpu=%d)\n", cpu_id);
	arm_smccc_smc(MTK_SIP_TINYSYS_SCP_CONTROL,
		      MTK_TINYSYS_SCP_KERNEL_OP_RESET_SET,
		      0, 0, 0, 0, 0, 0, &res);
	mdelay(5);
	arm_smccc_smc(MTK_SIP_TINYSYS_SCP_CONTROL,
		      MTK_TINYSYS_SCP_KERNEL_OP_RESET_RELEASE,
		      0, 0, 0, 0, 0, 0, &res);
}
EXPORT_SYMBOL_GPL(scp_wdt_reset);

static void scp_ready_work_fn(struct work_struct *work)
{
	mutex_lock(&scp_A_notify_mutex);
	scp_ready[SCP_A_ID] = 1;
	pr_info("[SCP] SCP A is READY, notifying clients\n");
	blocking_notifier_call_chain(&scp_A_notify_list, SCP_EVENT_READY, NULL);
	mutex_unlock(&scp_A_notify_mutex);
}

static int scp_A_ready_ipi_handler(unsigned int id, void *prdata,
				   void *data, unsigned int len)
{
	u32 tcm_sz = data ? *(u32 *)data : 0;

	pr_info("[SCP] ready IPI id=%u tcm_sz=0x%x\n", id, tcm_sz);
	if (!scp_ready[SCP_A_ID])
		schedule_work(&scp_ready_work);
	return 0;
}

static bool mbox_check_recv_table(u32 id)
{
	int i;

	for (i = 0; i < scp_mboxdev.recv_count; i++) {
		if (scp_mbox_pin_recv[i].chan_id == id)
			return true;
	}
	return false;
}

static void mbox_setup_pin_table(unsigned int mbox)
{
	int i, last_ofs = 0, last_idx = 0, last_slot = 0, last_sz = 0;

	for (i = 0; i < scp_mboxdev.send_count; i++) {
		if (mbox == scp_mbox_pin_send[i].mbox) {
			scp_mbox_pin_send[i].offset = last_ofs + last_slot;
			scp_mbox_pin_send[i].pin_index = last_idx + last_sz;
			last_idx = scp_mbox_pin_send[i].pin_index;
			if (scp_mbox_info[mbox].is64d == 1) {
				last_sz = DIV_ROUND_UP(scp_mbox_pin_send[i].msg_size, 2);
				last_ofs = last_sz * 2;
				last_slot = last_idx * 2;
			} else {
				last_sz = scp_mbox_pin_send[i].msg_size;
				last_ofs = last_sz;
				last_slot = last_idx;
			}
		} else if (mbox < scp_mbox_pin_send[i].mbox) {
			break;
		}
	}

	for (i = 0; i < scp_mboxdev.recv_count; i++) {
		if (mbox == scp_mbox_pin_recv[i].mbox) {
			scp_mbox_pin_recv[i].offset = last_ofs + last_slot;
			scp_mbox_pin_recv[i].pin_index = last_idx + last_sz;
			last_idx = scp_mbox_pin_recv[i].pin_index;
			if (scp_mbox_info[mbox].is64d == 1) {
				last_sz = DIV_ROUND_UP(scp_mbox_pin_recv[i].msg_size, 2);
				last_ofs = last_sz * 2;
				last_slot = last_idx * 2;
			} else {
				last_sz = scp_mbox_pin_recv[i].msg_size;
				last_ofs = last_sz;
				last_slot = last_idx;
			}
		} else if (mbox < scp_mbox_pin_recv[i].mbox) {
			break;
		}
	}
}

static bool scp_ipi_table_init(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	u32 i, mbox_id, recv_opt, recv_cells_mode = 0, recv_cells_num = 4;
	u32 lock, buf_full_opt, cb_ctx_opt;
	int ret;

	if (of_property_read_u32(np, "mbox-count", &scp_mboxdev.count) ||
	    !scp_mboxdev.count)
		return false;

	if (!of_property_read_u32(np, "#recv-cells-mode", &recv_cells_mode) &&
	    recv_cells_mode == 1)
		recv_cells_num = 7;

	scp_mboxdev.send_count = of_property_count_u32_elems(np, "send-table") / 3;
	scp_mboxdev.recv_count = of_property_count_u32_elems(np, "recv-table") / recv_cells_num;
	if (scp_mboxdev.send_count <= 0 || scp_mboxdev.recv_count <= 0)
		return false;

	scp_mboxdev.info_table = vzalloc(sizeof(*scp_mbox_info) * scp_mboxdev.count);
	scp_mboxdev.pin_send_table = vzalloc(sizeof(*scp_mbox_pin_send) * scp_mboxdev.send_count);
	scp_mboxdev.pin_recv_table = vzalloc(sizeof(*scp_mbox_pin_recv) * scp_mboxdev.recv_count);
	if (!scp_mboxdev.info_table || !scp_mboxdev.pin_send_table || !scp_mboxdev.pin_recv_table)
		return false;

	scp_mbox_info = scp_mboxdev.info_table;
	scp_mbox_pin_send = scp_mboxdev.pin_send_table;
	scp_mbox_pin_recv = scp_mboxdev.pin_recv_table;

	for (i = 0; i < scp_mboxdev.count; i++) {
		scp_mbox_info[i].id = i;
		scp_mbox_info[i].slot = 64;
		scp_mbox_info[i].enable = 1;
		scp_mbox_info[i].is64d = 1;
	}

	for (i = 0; i < scp_mboxdev.send_count; i++) {
		ret = of_property_read_u32_index(np, "send-table", i * 3, &scp_mbox_pin_send[i].chan_id);
		ret |= of_property_read_u32_index(np, "send-table", i * 3 + 1, &mbox_id);
		ret |= of_property_read_u32_index(np, "send-table", i * 3 + 2, &scp_mbox_pin_send[i].msg_size);
		if (ret)
			return false;
		scp_mbox_pin_send[i].mbox = mbox_id;
	}

	for (i = 0; i < scp_mboxdev.recv_count; i++) {
		u32 base = i * recv_cells_num;

		ret = of_property_read_u32_index(np, "recv-table", base, &scp_mbox_pin_recv[i].chan_id);
		ret |= of_property_read_u32_index(np, "recv-table", base + 1, &mbox_id);
		ret |= of_property_read_u32_index(np, "recv-table", base + 2, &scp_mbox_pin_recv[i].msg_size);
		ret |= of_property_read_u32_index(np, "recv-table", base + 3, &recv_opt);
		if (ret)
			return false;
		scp_mbox_pin_recv[i].mbox = mbox_id;
		scp_mbox_pin_recv[i].recv_opt = recv_opt;
		if (recv_cells_mode == 1) {
			ret = of_property_read_u32_index(np, "recv-table", base + 4, &lock);
			ret |= of_property_read_u32_index(np, "recv-table", base + 5, &buf_full_opt);
			ret |= of_property_read_u32_index(np, "recv-table", base + 6, &cb_ctx_opt);
			if (ret)
				return false;
			scp_mbox_pin_recv[i].lock = lock;
			scp_mbox_pin_recv[i].buf_full_opt = buf_full_opt;
			scp_mbox_pin_recv[i].cb_ctx_opt = cb_ctx_opt;
		}
	}
	return true;
}

static int scp_reserve_memory_init(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node, *rmem_node;
	struct reserved_mem *rmem;
	const char *mem_key = NULL;
	int mem_num, i, id, ret;
	u32 m_idx, m_size, m_align;
	u64 acc = 0;

	ret = of_property_read_string(np, "scp-mem-key", &mem_key);
	if (ret)
		return ret;

	rmem_node = of_find_compatible_node(NULL, NULL, mem_key);
	if (!rmem_node)
		return -ENODEV;

	rmem = of_reserved_mem_lookup(rmem_node);
	of_node_put(rmem_node);
	if (!rmem)
		return -ENODEV;

	scp_mem_base_phys = rmem->base;
	scp_mem_size = rmem->size;
	scp_mem_base_virt = (phys_addr_t)(uintptr_t)ioremap_wc(scp_mem_base_phys, scp_mem_size);
	if (!scp_mem_base_virt)
		return -ENOMEM;

	mem_num = of_property_count_u32_elems(np, "scp-mem-tbl") / MEMORY_TBL_ELEM_NUM;
	for (i = 0; i < mem_num; i++) {
		if (of_property_read_u32_index(np, "scp-mem-tbl", i * 3, &m_idx))
			return -EINVAL;
		if (m_idx >= NUMS_MEM_ID)
			continue;
		if (i == 0 && scp_secure_dump) {
			if (of_property_read_u32(np, "secure-dump-size", &m_size))
				return -EINVAL;
		} else {
			if (of_property_read_u32_index(np, "scp-mem-tbl", i * 3 + 1, &m_size))
				return -EINVAL;
		}
		if (of_property_read_u32_index(np, "scp-mem-tbl", i * 3 + 2, &m_align))
			return -EINVAL;
		scp_reserve_mblock[m_idx].num = m_idx;
		scp_reserve_mblock[m_idx].size = m_size;
		scp_reserve_mblock[m_idx].alignment = m_align;
	}

	for (id = 0; id < NUMS_MEM_ID; id++) {
		if (scp_reserve_mblock[id].alignment)
			acc = ALIGN(acc, scp_reserve_mblock[id].alignment);
		scp_reserve_mblock[id].start_phys = scp_mem_base_phys + acc;
		scp_reserve_mblock[id].start_virt = scp_mem_base_virt + acc;
		acc += scp_reserve_mblock[id].size;
	}

	pr_info("[SCP] scp_share phys=0x%llx size=0x%llx used=0x%llx\n",
		(u64)scp_mem_base_phys, (u64)scp_mem_size, acc);
	return 0;
}

static int scp_device_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *infra_np;
	struct resource *res;
	struct arm_smccc_res smc_res;
	const char *str = NULL;
	int ret, i;

	INIT_WORK(&scp_ready_work, scp_ready_work_fn);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "scp_sram_base");
	scp_sram_base = devm_ioremap_resource(dev, res);
	if (IS_ERR(scp_sram_base))
		return PTR_ERR(scp_sram_base);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "scp_cfgreg");
	scp_cfg_base = devm_ioremap_resource(dev, res);
	if (IS_ERR(scp_cfg_base))
		return PTR_ERR(scp_cfg_base);

	if (!of_property_read_string(np, "secure-dump", &str) &&
	    !strcmp(str, "enable"))
		scp_secure_dump = true;

	if (!of_property_read_string(np, "scp-cfgreg-ap-en", &str) &&
	    !strcmp(str, "enable")) {
		scp_cfgreg_ap_en = true;
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "scp_cfgreg_ap");
		if (res)
			scp_cfgreg_ap_base = devm_ioremap_resource(dev, res);
	}

	of_property_read_u32(np, "awake-timeout", &scp_awake_timeout);

	infra_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6878-infracfg-ao");
	if (!infra_np)
		infra_np = of_find_compatible_node(NULL, NULL, "mediatek,mt6878-infracfg_ao");
	if (!infra_np)
		infra_np = of_find_compatible_node(NULL, NULL, "mediatek,infracfg_ao");
	if (infra_np) {
		scp_infracfg_base = of_iomap(infra_np, 0);
		of_node_put(infra_np);
	} else {
		scp_infracfg_base = ioremap(0x10001000, 0x1000);
	}

	if (!scp_ipi_table_init(pdev)) {
		dev_err(dev, "scp_ipi_table_init failed\n");
		return -ENODEV;
	}

	for (i = 0; i < scp_mboxdev.count; i++) {
		scp_mbox_info[i].mbdev = &scp_mboxdev;
		mbox_setup_pin_table(i);
		ret = mtk_mbox_probe(pdev, &scp_mboxdev, i);
		if (ret < 0 || scp_mboxdev.info_table[i].irq_num < 0) {
			dev_err(dev, "mbox%d probe failed (%d)\n", i, ret);
			continue;
		}
		enable_irq_wake(scp_mboxdev.info_table[i].irq_num);
	}

	ret = mtk_ipi_device_register(&scp_ipidev, pdev, &scp_mboxdev, SCP_IPI_COUNT);
	if (ret) {
		dev_err(dev, "mtk_ipi_device_register failed (%d)\n", ret);
		return ret;
	}

	ret = scp_reserve_memory_init(pdev);
	if (ret) {
		dev_err(dev, "scp_reserve_memory_init failed (%d)\n", ret);
		return ret;
	}

	if (mbox_check_recv_table(IPI_IN_SCP_READY_0))
		mtk_ipi_register(&scp_ipidev, IPI_IN_SCP_READY_0,
				 scp_A_ready_ipi_handler, NULL, &msg_scp_ready0);
	if (mbox_check_recv_table(IPI_IN_SCP_READY_1))
		mtk_ipi_register(&scp_ipidev, IPI_IN_SCP_READY_1,
				 scp_A_ready_ipi_handler, NULL, &msg_scp_ready1);

	dev_info(dev, "releasing SCP reset via ATF SMC (secure_dump=%d)\n",
		 scp_secure_dump);
	arm_smccc_smc(MTK_SIP_TINYSYS_SCP_CONTROL,
		      MTK_TINYSYS_SCP_KERNEL_OP_RESET_RELEASE,
		      0, 0, 0, 0, 0, 0, &smc_res);
	dev_info(dev, "SCP reset release SMC ret=0x%lx\n", smc_res.a0);

	return 0;
}

static const struct of_device_id scp_of_ids[] = {
	{ .compatible = "mediatek,scp" },
	{}
};
MODULE_DEVICE_TABLE(of, scp_of_ids);

static struct platform_driver mtk_scp_rv_driver = {
	.probe = scp_device_probe,
	.driver = {
		.name = "mtk-scp-rv",
		.of_match_table = scp_of_ids,
	},
};

module_platform_driver(mtk_scp_rv_driver);
MODULE_DESCRIPTION("Minimal MediaTek SCP RV driver for MT6878");
MODULE_LICENSE("GPL");

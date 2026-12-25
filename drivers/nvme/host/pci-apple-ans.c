// SPDX-License-Identifier: GPL-2.0
/*
 * Apple ANS PCI NVMe glue for H8 and H9 SoCs.
 *
 * Copyright (C) 2020 Corellium LLC
 * Copyright (C) 2026 Paul Praschl <praschlpaul@g-p.at>
 */

#include <linux/apple-ans.h>
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mempool.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pagemap.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/slab.h>
#include <linux/srcu.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <uapi/linux/apple-ans.h>

#include "pci-internal.h"

#define NVME_CMD_APPLE_ANS_FLATDMA	BIT(5)

#define APPLE_ANS_REG_INIT		0x1800
#define APPLE_ANS_REG_INIT_REGULAR	0
#define APPLE_ANS_REG_HMB_SIZE_REQ	0x1808
#define APPLE_ANS_REG_HMB_ALIGN_REQ	0x180c
#define APPLE_ANS_REG_HMB_BASE_LO	0x1810
#define APPLE_ANS_REG_HMB_BASE_HI	0x1814
#define APPLE_ANS_REG_HMB_SIZE		0x1818
#define APPLE_ANS_REG_CORE_MASK		0x1824
#define APPLE_ANS_REG_LOG_SIZE		0x1828
/*
 * S3E configuration space: the LTR maximum latencies (Apple device tree
 * "pci-max-latency") and the L1 PM substates control 1 ("pci-l1pm-control"
 * with its enable bits cleared), which differs per SoC.
 */
#define APPLE_ANS_LTR_MAX_LATENCY	0x10081008
#define APPLE_ANS_L1SS_CTL1_S8003	0x40440000
#define APPLE_ANS_L1SS_CTL1_T8010	0x40550000
#define APPLE_ANS_NVME_MAX_SECTORS \
	(APPLE_ANS_NVMMU_MAX_PAGES * APPLE_ANS_NVMMU_PAGE_SIZE >> SECTOR_SHIFT)

/* Keyed reads have their own FlatDMA slots after the normal ones */
#define APPLE_ANS_CRYPT_REQS \
	(IS_ENABLED(CONFIG_NVME_APPLE_ANS_KEYED_READ) ? \
	 APPLE_ANS_NVMMU_CRYPT_TAGS : 0)
#define APPLE_ANS_KEYED_READ_TIMEOUT	(5 * HZ)

struct apple_ans_nvme_req {
	u64 pages[APPLE_ANS_NVMMU_MAX_PAGES];
};

/*
 * Per-SoC host data.
 *
 * @l1ss_ctl1: L1 PM substates control 1 of the controller
 * @enable_settle_ms: time between setting CC.EN and the first CSTS read
 * @rdy_timeout_ms: give up on a CSTS.RDY transition after this long, rather
 *                  than after CAP.TO (0: CAP.TO only)
 * @late_bus_master: let the controller master the bus only after the
 *                   preinit has stopped it and reset the NVMMU slots
 * @sleep_stop: the controller's port loses power in system sleep: stop the
 *              controller first, as iOS (AppleEmbeddedNVMeController) does,
 *              and bring it up from reset on resume
 * @l1ss_enable: allow PCIe L1 PM Substates (L1.1/L1.2) on links whose root
 *               port has hardware CLKREQ# pinmux and REFCLK gating
 * @read_only: diagnostic host rejects media changes and optional feature setup
 * @primary_ns_writes: diagnostic exception for namespace 1 Write and Flush
 * @protect_system_ns: namespaces other than 1 hold LLB/iBoot, syscfg, NVRAM
 *                     and the effaceable storage: keep them read-only and
 *                     refuse commands that can reach them
 */
struct apple_ans_host {
	u32 l1ss_ctl1;
	unsigned int enable_settle_ms;
	unsigned int rdy_timeout_ms;
	bool late_bus_master;
	bool sleep_stop;
	bool l1ss_enable;
	bool read_only;
	bool primary_ns_writes;
	bool protect_system_ns;
};

/*
 * S8000/S8001/S8003 keep REFCLK ungated (S8003_RC_PORT_PWR_REFCLK_NOGATE), so
 * leave l1ss_enable false.
 */
static const struct apple_ans_host apple_ans_host_s8003 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_S8003,
	/*
	 * The validated A9 bring-up reads CSTS only 100 ms after CC.EN, and
	 * gives up on RDY after 5 s instead of CAP.TO (minutes).
	 */
	.enable_settle_ms = 100,
	.rdy_timeout_ms = 5000,
	.late_bus_master = true,
	.sleep_stop = true,
	/* j71t: 2 LLB/iBoot, 3 syscfg, 4 iPCB, 5 NVRAM, 6 effaceable storage */
	.protect_system_ns = true,
};

/*
 * T8010 keeps port 0 CLKREQ# in software GPIO input mode (clkreq-gpios)
 * rather than hardware PCIe pinmux, so leave l1ss_enable false.
 */
static const struct apple_ans_host apple_ans_host_t8010 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_T8010,
	.sleep_stop = true,
};

/*
 * T8011 pinmuxes port 0 CLKREQ# to the PCIe controller and allows REFCLK
 * gating, so ASPM L1.1/L1.2 work on the ANS link.
 */
static const struct apple_ans_host apple_ans_host_t8011 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_T8010,
	.sleep_stop = true,
	.l1ss_enable = true,
};

/* J120 is a T8011 board with the same hardware CLKREQ# pinmux and L1SS support. */
static const struct apple_ans_host apple_ans_host_j120 = {
	.l1ss_ctl1 = APPLE_ANS_L1SS_CTL1_T8010,
	.sleep_stop = true,
	.l1ss_enable = true,
	/* Namespace writes and their recovery path are not yet qualified. */
	.read_only = true,
	/* Isolated write-qualification candidate; never enable auxiliary writes. */
	.primary_ns_writes = true,
};

struct apple_ans_nvme {
	const struct apple_ans_host *host;
	/* Last CC written through the register hook, and when */
	u32 cc;
	unsigned long cc_jiffies;
	bool cc_written;
	dma_addr_t hmb_dma;
	u32 hmb_size;
	struct apple_ans_nvme_req req[APPLE_ANS_NVMMU_MAX_REQS +
				      APPLE_ANS_CRYPT_REQS];
	DECLARE_BITMAP(used_req, APPLE_ANS_NVMMU_MAX_REQS);
	unsigned int last_req;
	/* Protects the FlatDMA request-slot bitmap. */
	spinlock_t req_lock;
	/* Keyed requests, one at a time: the slot of the last one */
	unsigned int crypt_slot;
	/* A keyed request failed or a slot is lost: none until the next boot */
	bool crypt_disabled;
};

static void nvme_pci_apple_ans_crypt_add(struct nvme_dev *dev);
static void nvme_pci_apple_ans_crypt_del(struct nvme_dev *dev);

static const struct apple_ans_crypt *
nvme_pci_apple_ans_iod_crypt(struct nvme_iod *iod)
{
#ifdef CONFIG_NVME_APPLE_ANS_KEYED_READ
	return iod->crypt;
#else
	return NULL;
#endif
}

static struct apple_ans_nvme *nvme_pci_apple_ans(struct nvme_dev *dev)
{
	return dev->dma_data;
}

static const struct of_device_id nvme_pci_apple_ans_hosts[] = {
	{ .compatible = "apple,j120-pcie", .data = &apple_ans_host_j120 },
	{ .compatible = "apple,s8000-pcie", .data = &apple_ans_host_s8003 },
	/* The A9X carries the A9's S3E controller (ADT pci-l1pm-control 0x4044000f). */
	{ .compatible = "apple,s8001-pcie", .data = &apple_ans_host_s8003 },
	{ .compatible = "apple,s8003-pcie", .data = &apple_ans_host_s8003 },
	{ .compatible = "apple,t8010-pcie", .data = &apple_ans_host_t8010 },
	{ .compatible = "apple,t8011-pcie", .data = &apple_ans_host_t8011 },
	{ }
};

static struct device_node *nvme_pci_apple_ans_host_np(struct pci_dev *pdev)
{
	struct pci_host_bridge *bridge = pci_find_host_bridge(pdev->bus);

	if (!bridge)
		return NULL;
	if (bridge->dev.parent && bridge->dev.parent->of_node)
		return bridge->dev.parent->of_node;
	return bridge->dev.of_node;
}

static const struct of_device_id *
nvme_pci_apple_ans_host_match(struct pci_dev *pdev)
{
	struct device_node *np = nvme_pci_apple_ans_host_np(pdev);

	return np ? of_match_node(nvme_pci_apple_ans_hosts, np) : NULL;
}

/*
 * The ANS storage controller behind an H8P/H9P root complex needs this glue.
 * Select it by the host bridge rather than by the device ID alone.
 */
bool nvme_pci_apple_ans_match(struct pci_dev *pdev)
{
	return pdev->vendor == PCI_VENDOR_ID_APPLE &&
	       nvme_pci_apple_ans_host_match(pdev);
}

static bool apple_ans_unlock_system_namespaces;
module_param(apple_ans_unlock_system_namespaces, bool, 0444);
MODULE_PARM_DESC(apple_ans_unlock_system_namespaces,
	"Apple ANS: DANGEROUS. Allow commands that can change namespaces other than NSID 1 (LLB/iBoot, syscfg, NVRAM, effaceable storage) or the whole controller. Default N; boot-time only.");

unsigned long nvme_pci_apple_ans_quirks(struct pci_dev *pdev)
{
	const struct of_device_id *match = nvme_pci_apple_ans_host_match(pdev);
	const struct apple_ans_host *host = match ? match->data : NULL;
	unsigned long quirks = 0;

	if (!host)
		return 0;
	if (host->protect_system_ns) {
		if (apple_ans_unlock_system_namespaces)
			dev_warn(&pdev->dev,
				 "Apple ANS: system namespaces UNLOCKED (nvme.apple_ans_unlock_system_namespaces=1)\n");
		else
			quirks |= NVME_QUIRK_SYSTEM_NS_RO;
	}
	/* Avoid automatic power-state programming during read-only bring-up. */
	if (!host->read_only)
		return quirks;
	return quirks | NVME_QUIRK_READ_ONLY | NVME_QUIRK_NO_APST |
		(host->primary_ns_writes ? NVME_QUIRK_PRIMARY_NS_WRITES : 0);
}

static int nvme_pci_apple_ans_init(struct nvme_dev *dev, int node)
{
	struct pci_dev *pdev = to_pci_dev(dev->dev);
	const struct of_device_id *match;
	struct apple_ans_nvme *ans;

	match = nvme_pci_apple_ans_host_match(pdev);
	if (!match)
		return -ENODEV;

	ans = kzalloc_node(sizeof(*ans), GFP_KERNEL, node);
	if (!ans)
		return -ENOMEM;

	ans->host = match->data;
	dev->late_bus_master = ans->host->late_bus_master;
	dev->sleep_stop = ans->host->sleep_stop;
	spin_lock_init(&ans->req_lock);
	dev->dma_data = ans;

	/*
	 * Configure L1 PM Substates once during probe, before reset_work is
	 * queued (avoiding pci_bus_sem recursion under AER recovery) and
	 * before pci_enable_device_mem() applies ASPM policy.
	 */
	if (ans->host->l1ss_enable) {
		pci_set_power_state(pdev, PCI_D0);
		pci_enable_link_state(pdev,
				      PCIE_LINK_STATE_L1 |
				      PCIE_LINK_STATE_L1_1 |
				      PCIE_LINK_STATE_L1_2 |
				      PCIE_LINK_STATE_L1_1_PCIPM |
				      PCIE_LINK_STATE_L1_2_PCIPM);
	} else {
		pci_disable_link_state(pdev,
				       PCIE_LINK_STATE_L1_1 |
				       PCIE_LINK_STATE_L1_2 |
				       PCIE_LINK_STATE_L1_1_PCIPM |
				       PCIE_LINK_STATE_L1_2_PCIPM);
	}
	nvme_pci_apple_ans_crypt_add(dev);
	return 0;
}

static void nvme_pci_apple_ans_exit(struct nvme_dev *dev)
{
	nvme_pci_apple_ans_crypt_del(dev);
	kfree(dev->dma_data);
	dev->dma_data = NULL;
}

static int nvme_pci_apple_ans_find_hmb(struct nvme_dev *dev, u32 size_req,
				       u32 align_req)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	struct pci_dev *pdev = to_pci_dev(dev->dev);
	struct device_node *pcie_np;
	struct device_node *mem_np;
	struct resource res;
	resource_size_t size;
	u32 iova;
	int ret;

	pcie_np = nvme_pci_apple_ans_host_np(pdev);
	if (!pcie_np)
		return -ENODEV;

	mem_np = of_parse_phandle(pcie_np, "apple,nvme-hmb", 0);
	if (!mem_np)
		return -ENODEV;

	ret = of_address_to_resource(mem_np, 0, &res);
	if (ret)
		goto out_put_mem;

	ret = of_property_read_u32(pcie_np, "apple,nvmmu-iova", &iova);
	if (ret)
		goto out_put_mem;

	if (!size_req || size_req == U32_MAX) {
		ret = -EINVAL;
		goto out_put_mem;
	}
	if (!align_req || align_req == U32_MAX)
		align_req = 1;

	size = resource_size(&res);
	if (size < size_req || size > U32_MAX) {
		ret = -ENOSPC;
		goto out_put_mem;
	}
	if (!IS_ALIGNED(res.start, align_req) || !IS_ALIGNED(iova, align_req)) {
		ret = -EINVAL;
		goto out_put_mem;
	}

	ans->hmb_dma = iova;
	ans->hmb_size = size;
	dev_dbg(dev->dev, "Apple ANS HMB %#x@%pa as DMA %#llx\n",
		ans->hmb_size, &res.start, (u64)ans->hmb_dma);

out_put_mem:
	of_node_put(mem_np);
	return ret;
}

static int nvme_pci_apple_ans_reset_dma(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long flags;
	unsigned int tag;
	int ret;

	for (tag = 0; tag < APPLE_ANS_NVMMU_MAX_REQS; tag++) {
		ret = apple_ans_nvmmu_map(dev->dev, tag, NULL, 0, false, NULL);
		if (ret)
			return ret;
	}
	for (; tag < ARRAY_SIZE(ans->req); tag++) {
		ret = apple_ans_nvmmu_map_crypt(dev->dev, tag, NULL, 0, false,
						NULL, NULL);
		if (ret)
			return ret;
	}

	spin_lock_irqsave(&ans->req_lock, flags);
	bitmap_zero(ans->used_req, APPLE_ANS_NVMMU_MAX_REQS);
	ans->last_req = 0;
	spin_unlock_irqrestore(&ans->req_lock, flags);
	return 0;
}

static int nvme_pci_apple_ans_config(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	struct pci_dev *pdev = to_pci_dev(dev->dev);
	u16 ltr;

	if (pci_write_config_byte(pdev, PCI_LATENCY_TIMER, 0x40))
		return -EIO;

	ltr = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_LTR);
	if (ltr && pci_write_config_dword(pdev, ltr + PCI_LTR_MAX_SNOOP_LAT,
					  APPLE_ANS_LTR_MAX_LATENCY))
		return -EIO;

	if (!ans->host->l1ss_enable) {
		u16 l1ss = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_L1SS);

		if (l1ss &&
		    (pci_write_config_dword(pdev, l1ss + PCI_L1SS_CTL2, 0) ||
		     pci_write_config_dword(pdev, l1ss + PCI_L1SS_CTL1,
					    ans->host->l1ss_ctl1)))
			return -EIO;
	}

	return 0;
}

static int nvme_pci_apple_ans_preinit(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	u32 csts, core_mask, log_size;
	u32 hmb_size, hmb_align;
	int ret;

	if (!ans)
		return 0;

	core_mask = readl(dev->bar + APPLE_ANS_REG_CORE_MASK);
	log_size = readl(dev->bar + APPLE_ANS_REG_LOG_SIZE);
	hmb_size = readl(dev->bar + APPLE_ANS_REG_HMB_SIZE_REQ);
	hmb_align = readl(dev->bar + APPLE_ANS_REG_HMB_ALIGN_REQ);

	/*
	 * Check what the controller needs from the boot loader before writing
	 * anything to it: without a usable HMB, leave it as the loader left it.
	 */
	if (!ans->hmb_size) {
		ret = nvme_pci_apple_ans_find_hmb(dev, hmb_size, hmb_align);
		if (ret)
			return dev_err_probe(dev->dev, ret,
					     "no usable ANS host memory buffer\n");
	}

	ret = nvme_pci_apple_ans_config(dev);
	if (ret)
		return ret;

	writel(0, dev->bar + NVME_REG_CC);
	ret = readl_poll_timeout(dev->bar + NVME_REG_CSTS, csts,
				 !(csts & (NVME_CSTS_RDY | NVME_CSTS_CFS)),
				 1000, 2000000);
	if (ret)
		return ret;

	ret = nvme_pci_apple_ans_reset_dma(dev);
	if (ret)
		return dev_err_probe(dev->dev, ret,
				     "failed to reset ANS DMA slots\n");

	dev_dbg(dev->dev,
		"Apple ANS core_mask=%#x log_size=%#x hmb_req=%#x align=%#x\n",
		core_mask, log_size, hmb_size, hmb_align);
	return 0;
}

static int nvme_pci_apple_ans_prepare_enable(struct nvme_dev *dev)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);

	if (!ans)
		return 0;
	if (!ans->hmb_size)
		return -EINVAL;

	writel(APPLE_ANS_REG_INIT_REGULAR, dev->bar + APPLE_ANS_REG_INIT);
	writel(lower_32_bits(ans->hmb_dma),
	       dev->bar + APPLE_ANS_REG_HMB_BASE_LO);
	writel(upper_32_bits(ans->hmb_dma),
	       dev->bar + APPLE_ANS_REG_HMB_BASE_HI);
	writel(ans->hmb_size, dev->bar + APPLE_ANS_REG_HMB_SIZE);
	readl(dev->bar + APPLE_ANS_REG_HMB_SIZE);

	return 0;
}

static int nvme_pci_apple_ans_write_cc(struct nvme_dev *dev, u32 cc)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);

	writel(cc, dev->bar + NVME_REG_CC);
	if (!ans)
		return 0;

	ans->cc = cc;
	ans->cc_jiffies = jiffies;
	ans->cc_written = true;
	if ((cc & NVME_CC_ENABLE) && !(cc & NVME_CC_SHN_MASK) &&
	    ans->host->enable_settle_ms)
		msleep(ans->host->enable_settle_ms);

	return 0;
}

static int nvme_pci_apple_ans_read_csts(struct nvme_dev *dev, u32 *csts)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long deadline;

	*csts = readl(dev->bar + NVME_REG_CSTS);
	if (!ans || !ans->cc_written || !ans->host->rdy_timeout_ms ||
	    (ans->cc & NVME_CC_SHN_MASK))
		return 0;

	deadline = ans->cc_jiffies +
		   msecs_to_jiffies(ans->host->rdy_timeout_ms);
	if (!!(*csts & NVME_CSTS_RDY) != !!(ans->cc & NVME_CC_ENABLE) &&
	    time_after(jiffies, deadline)) {
		dev_err(dev->dev, "ANS RDY timeout (CC %#x, CSTS %#x)\n",
			ans->cc, *csts);
		return -ETIMEDOUT;
	}

	return 0;
}

static blk_status_t nvme_pci_apple_ans_alloc_req(struct nvme_dev *dev,
						 struct apple_ans_nvme_req **req,
						 unsigned int *tag)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long flags;
	unsigned int idx;

	spin_lock_irqsave(&ans->req_lock, flags);
	idx = find_next_zero_bit(ans->used_req, APPLE_ANS_NVMMU_MAX_REQS,
				 (ans->last_req + 1) %
				 APPLE_ANS_NVMMU_MAX_REQS);
	if (idx >= APPLE_ANS_NVMMU_MAX_REQS)
		idx = find_first_zero_bit(ans->used_req,
					  APPLE_ANS_NVMMU_MAX_REQS);
	if (idx >= APPLE_ANS_NVMMU_MAX_REQS) {
		spin_unlock_irqrestore(&ans->req_lock, flags);
		dev_dbg_ratelimited(dev->dev,
				    "Apple ANS NVMe FlatDMA slots exhausted\n");
		return BLK_STS_RESOURCE;
	}

	ans->last_req = idx;
	__set_bit(idx, ans->used_req);
	spin_unlock_irqrestore(&ans->req_lock, flags);

	*req = &ans->req[idx];
	*tag = idx;
	memset((*req)->pages, 0, sizeof((*req)->pages));
	return BLK_STS_OK;
}

static int nvme_pci_apple_ans_free_req(struct nvme_dev *dev,
				       struct apple_ans_nvme_req *req)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);
	unsigned long flags;
	unsigned int tag;
	int ret;

	if (!ans || !req)
		return -EINVAL;

	tag = req - ans->req;
	if (tag >= ARRAY_SIZE(ans->req))
		return -EINVAL;

	if (tag >= APPLE_ANS_NVMMU_MAX_REQS) {
		/* A keyed-read slot: not in the bitmap */
		ret = apple_ans_nvmmu_map_crypt(dev->dev, tag, NULL, 0, false,
						NULL, NULL);
		if (ret) {
			ans->crypt_disabled = true;
			dev_err(dev->dev,
				"failed to release ANS keyed-read slot %u: %d\n",
				tag, ret);
		}
		return ret;
	}

	ret = apple_ans_nvmmu_map(dev->dev, tag, NULL, 0, false, NULL);
	if (ret) {
		/* The controller may still hold this slot: never reuse it. */
		dev_err_ratelimited(dev->dev,
				    "failed to release ANS DMA slot %u: %d\n",
				    tag, ret);
		return ret;
	}

	spin_lock_irqsave(&ans->req_lock, flags);
	__clear_bit(tag, ans->used_req);
	spin_unlock_irqrestore(&ans->req_lock, flags);
	return 0;
}

static blk_status_t nvme_pci_apple_ans_map_bvec(struct nvme_dev *dev,
						struct request *req,
						struct nvme_iod *iod,
						struct apple_ans_nvme_req *areq,
						const struct bio_vec *bv,
						unsigned int total,
						unsigned int *npages,
						unsigned int *consumed,
						u64 *offs)
{
	dma_addr_t dma_addr;
	u64 phys;
	unsigned int len = bv->bv_len;

	if (!len)
		return BLK_STS_OK;

	if (WARN_ON_ONCE(iod->nr_dma_vecs >= dev->ctrl.max_segments))
		return BLK_STS_IOERR;

	dma_addr = dma_map_bvec(dev->dev, bv, rq_dma_dir(req), 0);
	if (dma_mapping_error(dev->dev, dma_addr))
		return BLK_STS_RESOURCE;

	iod->dma_vecs[iod->nr_dma_vecs].addr = dma_addr;
	iod->dma_vecs[iod->nr_dma_vecs].len = len;
	iod->nr_dma_vecs++;

	phys = page_to_phys(bv->bv_page) + bv->bv_offset;
	if (!*consumed) {
		*offs = phys & (APPLE_ANS_NVMMU_PAGE_SIZE - 1);
		phys -= *offs;
		len += *offs;
	} else if (phys & (APPLE_ANS_NVMMU_PAGE_SIZE - 1)) {
		dev_err_ratelimited(dev->dev,
				    "Apple ANS FlatDMA segment is not page-aligned: phys=%#llx\n",
				    phys);
		return BLK_STS_IOERR;
	}

	if (*consumed + bv->bv_len != total &&
	    (len & (APPLE_ANS_NVMMU_PAGE_SIZE - 1))) {
		dev_err_ratelimited(dev->dev,
				    "Apple ANS FlatDMA segment length is not page-aligned: len=%#x\n",
				    len);
		return BLK_STS_IOERR;
	}

	while (len) {
		if (*npages >= APPLE_ANS_NVMMU_MAX_PAGES)
			return BLK_STS_IOERR;

		areq->pages[(*npages)++] = phys;
		phys += APPLE_ANS_NVMMU_PAGE_SIZE;
		len = len > APPLE_ANS_NVMMU_PAGE_SIZE ?
			len - APPLE_ANS_NVMMU_PAGE_SIZE : 0;
	}

	*consumed += bv->bv_len;
	return BLK_STS_OK;
}

/*
 * A keyed request takes the keyed-read slot that the last one did not use,
 * as iOS never has two keyed requests in a row on one NVMMU tag. The caller
 * serializes keyed requests. The only write is one that carries a key.
 */
static blk_status_t nvme_pci_apple_ans_crypt_req(struct nvme_dev *dev,
						 struct request *req,
						 const struct apple_ans_crypt *crypt,
						 struct apple_ans_nvme_req **areq,
						 unsigned int *tag)
{
	struct apple_ans_nvme *ans = nvme_pci_apple_ans(dev);

	if (!APPLE_ANS_CRYPT_REQS || ans->crypt_disabled ||
	    !IS_ALIGNED(blk_rq_payload_bytes(req), APPLE_ANS_NVMMU_PAGE_SIZE))
		return BLK_STS_IOERR;
	if (crypt->write) {
		if (!IS_ENABLED(CONFIG_NVME_APPLE_ANS_KEYED_WRITE) ||
		    !crypt->key_len || rq_dma_dir(req) != DMA_TO_DEVICE)
			return BLK_STS_IOERR;
	} else if (rq_dma_dir(req) != DMA_FROM_DEVICE) {
		return BLK_STS_IOERR;
	}

	ans->crypt_slot = (ans->crypt_slot + 1) % APPLE_ANS_NVMMU_CRYPT_TAGS;
	*tag = APPLE_ANS_NVMMU_MAX_REQS + ans->crypt_slot;
	*areq = &ans->req[*tag];
	memset((*areq)->pages, 0, sizeof((*areq)->pages));
	return BLK_STS_OK;
}

static bool nvme_pci_apple_ans_unmap_data(struct request *req)
{
	struct nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_queue *nvmeq = req->mq_hctx->driver_data;
	struct nvme_dev *dev = nvmeq->dev;
	unsigned int i;

	if (!iod->dma_private)
		return false;

	/* Detach the controller from the pages before unmapping them. */
	nvme_pci_apple_ans_free_req(dev, iod->dma_private);
	for (i = 0; i < iod->nr_dma_vecs; i++)
		dma_unmap_page(dev->dev, iod->dma_vecs[i].addr,
			       iod->dma_vecs[i].len, rq_dma_dir(req));
	if (iod->dma_vecs) {
		mempool_free(iod->dma_vecs, dev->dmavec_mempool);
		iod->dma_vecs = NULL;
	}
	iod->nr_dma_vecs = 0;

	iod->dma_private = NULL;
	iod->cmd.common.flags &= ~NVME_CMD_APPLE_ANS_FLATDMA;
	return true;
}

static blk_status_t nvme_pci_apple_ans_map_data(struct request *req)
{
	struct nvme_iod *iod = blk_mq_rq_to_pdu(req);
	struct nvme_queue *nvmeq = req->mq_hctx->driver_data;
	struct nvme_dev *dev = nvmeq->dev;
	const struct apple_ans_crypt *crypt = nvme_pci_apple_ans_iod_crypt(iod);
	struct apple_ans_nvme_req *areq;
	struct req_iterator iter;
	struct bio_vec bv;
	dma_addr_t flatdma;
	u64 offs = 0;
	unsigned int tag, npages = 0, consumed = 0;
	unsigned int total = blk_rq_payload_bytes(req);
	blk_status_t status;
	int ret;

	if (!nvme_pci_apple_ans(dev))
		return BLK_STS_NOTSUPP;
	if (total > APPLE_ANS_NVMMU_MAX_PAGES * APPLE_ANS_NVMMU_PAGE_SIZE)
		return BLK_STS_IOERR;

	if (crypt)
		status = nvme_pci_apple_ans_crypt_req(dev, req, crypt, &areq,
						      &tag);
	else
		status = nvme_pci_apple_ans_alloc_req(dev, &areq, &tag);
	if (status)
		return status;

	iod->dma_private = areq;
	iod->dma_vecs = mempool_alloc(dev->dmavec_mempool, GFP_ATOMIC);
	if (!iod->dma_vecs) {
		status = BLK_STS_RESOURCE;
		goto out_unmap;
	}

	if (req->rq_flags & RQF_SPECIAL_PAYLOAD) {
		bv = req_bvec(req);
		status = nvme_pci_apple_ans_map_bvec(dev, req, iod, areq, &bv,
						     total, &npages, &consumed,
						     &offs);
		if (status)
			goto out_unmap;
	} else {
		rq_for_each_bvec(bv, req, iter) {
			status = nvme_pci_apple_ans_map_bvec(dev, req, iod,
							     areq, &bv, total,
							     &npages, &consumed,
							     &offs);
			if (status)
				goto out_unmap;
		}
	}

	if (consumed != total) {
		dev_err_ratelimited(dev->dev,
				    "Apple ANS FlatDMA payload length mismatch: consumed=%#x total=%#x\n",
				    consumed, total);
		status = BLK_STS_IOERR;
		goto out_unmap;
	}

	if (crypt && offs) {
		status = BLK_STS_IOERR;
		goto out_unmap;
	}

	/* A keyed-read slot without a key is a plain read through it */
	if (crypt)
		ret = apple_ans_nvmmu_map_crypt(dev->dev, tag, areq->pages,
						npages, !crypt->write,
						crypt->key_len ? crypt : NULL,
						&flatdma);
	else
		ret = apple_ans_nvmmu_map(dev->dev, tag, areq->pages, npages,
					  rq_dma_dir(req) == DMA_FROM_DEVICE,
					  &flatdma);
	if (ret) {
		status = errno_to_blk_status(ret);
		if (status == BLK_STS_NOTSUPP)
			status = BLK_STS_IOERR;
		goto out_unmap;
	}

	iod->total_len = total;
	iod->cmd.common.flags |= NVME_CMD_APPLE_ANS_FLATDMA;
	iod->cmd.common.dptr.prp1 = cpu_to_le64(flatdma + offs);
	iod->cmd.common.dptr.prp2 = 0;
	return BLK_STS_OK;

out_unmap:
	nvme_pci_apple_ans_unmap_data(req);
	return status;
}

#ifdef CONFIG_NVME_APPLE_ANS_KEYED_READ
static bool apple_ans_keyed_read;
module_param(apple_ans_keyed_read, bool, 0600);
MODULE_PARM_DESC(apple_ans_keyed_read,
		 "Apple ANS: let root read blocks that the NVMMU decrypts with a given key (default: off)");

/*
 * Serializes keyed requests, which keeps them to one keyed-read slot at a
 * time, and protects apple_ans_crypt_dev and what a file is bound to.
 */
static DEFINE_MUTEX(apple_ans_crypt_lock);
static struct nvme_dev *apple_ans_crypt_dev;

/* The live namespace @nsid, under the controller's SRCU read lock */
static struct nvme_ns *nvme_pci_apple_ans_crypt_ns(struct nvme_ctrl *ctrl,
						   u32 nsid)
{
	struct nvme_ns *ns;

	list_for_each_entry_srcu(ns, &ctrl->namespaces, list,
				 srcu_read_lock_held(&ctrl->srcu)) {
		if (ns->head->ns_id != nsid)
			continue;
		if (!ns->disk || !test_bit(NVME_NS_READY, &ns->flags) ||
		    test_bit(NVME_NS_REMOVING, &ns->flags))
			return NULL;
		return ns;
	}
	return NULL;
}

/*
 * Read @nblocks 4 KiB blocks of @ns from block @slba into the page-aligned
 * @buf through a keyed-read slot, or with @crypt->write write them from it.
 * An NVMe Read or Write as any other: what makes the NVMMU decrypt or encrypt
 * is in @crypt, which goes into the slot's TCB.
 */
static int nvme_pci_apple_ans_keyed_rw(struct nvme_dev *dev,
				       struct nvme_ns *ns, u64 slba,
				       u32 nblocks,
				       const struct apple_ans_crypt *crypt,
				       void *buf)
{
	unsigned int shift = ilog2(APPLE_ANS_NVMMU_PAGE_SIZE) -
			     ns->head->lba_shift;
	struct nvme_command c = { };
	struct nvme_iod *iod;
	struct request *req;
	blk_status_t status;
	int ret;

	c.rw.opcode = crypt->write ? nvme_cmd_write : nvme_cmd_read;
	c.rw.nsid = cpu_to_le32(ns->head->ns_id);
	c.rw.slba = cpu_to_le64(slba << shift);
	c.rw.length = cpu_to_le16((nblocks << shift) - 1);
	if (crypt->write)
		c.rw.control = cpu_to_le16(NVME_RW_FUA);

	req = blk_mq_alloc_request(ns->queue, nvme_req_op(&c), 0);
	if (IS_ERR(req))
		return PTR_ERR(req);
	nvme_init_request(req, &c);
	req->timeout = APPLE_ANS_KEYED_READ_TIMEOUT;

	ret = blk_rq_map_kern(req, buf, nblocks * APPLE_ANS_NVMMU_PAGE_SIZE,
			      GFP_KERNEL);
	if (ret)
		goto out_free;

	iod = blk_mq_rq_to_pdu(req);
	/* The NVMMU's keyed slots write nothing without a key: an ordinary write */
	iod->crypt = crypt->write && !crypt->key_len ? NULL : crypt;
	status = blk_execute_rq(req, false);
	iod->crypt = NULL;

	if (nvme_req(req)->flags & NVME_REQ_CANCELLED)
		ret = -ETIMEDOUT;
	else if (nvme_req(req)->status)
		ret = -EIO;
	else
		ret = blk_status_to_errno(status);
	/* The NVMMU reports its errors by interrupt, not in the completion */
	if (!ret && apple_ans_nvmmu_crypt_status(dev->dev) == -EIO)
		ret = -EIO;
	if (ret) {
		/*
		 * iOS panics on every NVMMU error, so what the NVMMU does
		 * with the next key after one is unknown: don't find out.
		 */
		nvme_pci_apple_ans(dev)->crypt_disabled = true;
		dev_err(dev->dev,
			"ANS keyed %s of %u blocks at %llu failed (%d, NVMe status %#x): keyed %s are off until the next boot\n",
			crypt->write ? "write" : "read", nblocks, slba, ret,
			nvme_req(req)->status,
			crypt->write ? "reads and writes" : "reads");
	}

out_free:
	blk_mq_free_request(req);
	return ret;
}

/* What a keyed request runs on, from _begin() to _end() */
struct apple_ans_crypt_io {
	struct nvme_dev *dev;
	struct nvme_ns *ns;
	int srcu_idx;
};

/*
 * Take the one turn that keyed requests have and look up the namespace of
 * @nblocks 4 KiB blocks from @slba. @enabled is the parameter of the caller's
 * kind of request.
 */
static int nvme_pci_apple_ans_crypt_begin(struct apple_ans_crypt_io *io,
					  const bool *enabled, u32 nsid,
					  u64 slba, u32 nblocks)
{
	struct apple_ans_nvme *ans;
	struct nvme_dev *dev;
	u64 blocks;
	int ret;

	/* More keyed requests than the one the slots are kept for: refuse */
	if (!mutex_trylock(&apple_ans_crypt_lock))
		return -EBUSY;

	dev = apple_ans_crypt_dev;
	if (!dev || nvme_ctrl_state(&dev->ctrl) != NVME_CTRL_LIVE) {
		ret = -ENODEV;
		goto out_unlock;
	}
	ans = nvme_pci_apple_ans(dev);
	if (!READ_ONCE(*enabled)) {
		ret = -EOPNOTSUPP;
		goto out_unlock;
	}
	if (ans->crypt_disabled ||
	    apple_ans_nvmmu_crypt_status(dev->dev)) {
		ret = -EIO;
		goto out_unlock;
	}

	io->dev = dev;
	io->srcu_idx = srcu_read_lock(&dev->ctrl.srcu);
	io->ns = nvme_pci_apple_ans_crypt_ns(&dev->ctrl, nsid);
	if (!io->ns) {
		ret = -ENODEV;
		goto out_srcu;
	}
	if (io->ns->head->lba_shift > ilog2(APPLE_ANS_NVMMU_PAGE_SIZE) ||
	    io->ns->head->lba_shift < SECTOR_SHIFT) {
		ret = -EINVAL;
		goto out_srcu;
	}
	blocks = get_capacity(io->ns->disk) >>
		 (ilog2(APPLE_ANS_NVMMU_PAGE_SIZE) - SECTOR_SHIFT);
	if (slba >= blocks || nblocks > blocks - slba) {
		ret = -ERANGE;
		goto out_srcu;
	}
	return 0;

out_srcu:
	srcu_read_unlock(&dev->ctrl.srcu, io->srcu_idx);
out_unlock:
	mutex_unlock(&apple_ans_crypt_lock);
	return ret;
}

static void nvme_pci_apple_ans_crypt_end(struct apple_ans_crypt_io *io)
{
	srcu_read_unlock(&io->dev->ctrl.srcu, io->srcu_idx);
	mutex_unlock(&apple_ans_crypt_lock);
}

static int nvme_pci_apple_ans_crypt_read(const struct apple_ans_keyed_read *kr,
					 const struct apple_ans_crypt *crypt,
					 void *buf)
{
	struct apple_ans_crypt_io io;
	int ret;

	ret = nvme_pci_apple_ans_crypt_begin(&io, &apple_ans_keyed_read,
					     kr->nsid, kr->slba, kr->nblocks);
	if (ret)
		return ret;
	ret = nvme_pci_apple_ans_keyed_rw(io.dev, io.ns, kr->slba, kr->nblocks,
					  crypt, buf);
	nvme_pci_apple_ans_crypt_end(&io);
	return ret;
}

static long nvme_pci_apple_ans_ioctl_read(unsigned long arg)
{
	struct apple_ans_keyed_read kr;
	struct apple_ans_crypt *crypt;
	size_t len;
	void *buf;
	int ret;

	if (copy_from_user(&kr, (void __user *)arg, sizeof(kr)))
		return -EFAULT;

	ret = -EINVAL;
	if (kr.flags & ~(APPLE_ANS_KEYED_READ_RAW_KEY |
			 APPLE_ANS_KEYED_READ_NO_KEY))
		goto out_kr;
	if (kr.flags & APPLE_ANS_KEYED_READ_NO_KEY) {
		if (kr.flags & APPLE_ANS_KEYED_READ_RAW_KEY || kr.key_len)
			goto out_kr;
	} else if (kr.key_len !=
		   (kr.flags & APPLE_ANS_KEYED_READ_RAW_KEY ? 32 : 64)) {
		goto out_kr;
	}
	if (!kr.nblocks || kr.nblocks > APPLE_ANS_KEYED_READ_MAX_BLOCKS)
		goto out_kr;

	crypt = kzalloc(sizeof(*crypt), GFP_KERNEL);
	if (!crypt) {
		ret = -ENOMEM;
		goto out_kr;
	}
	crypt->iv = kr.iv;
	crypt->key_len = kr.key_len;
	crypt->wrapped = kr.key_len == 64;
	memcpy(crypt->key, kr.key, kr.key_len);

	len = kr.nblocks * APPLE_ANS_NVMMU_PAGE_SIZE;
	buf = alloc_pages_exact(len, GFP_KERNEL | __GFP_ZERO);
	if (!buf) {
		ret = -ENOMEM;
		goto out_crypt;
	}

	ret = nvme_pci_apple_ans_crypt_read(&kr, crypt, buf);
	if (!ret && copy_to_user(u64_to_user_ptr(kr.data), buf, len))
		ret = -EFAULT;

	memzero_explicit(buf, len);
	free_pages_exact(buf, len);
out_crypt:
	kfree_sensitive(crypt);
out_kr:
	memzero_explicit(&kr, sizeof(kr));
	return ret;
}

#ifdef CONFIG_NVME_APPLE_ANS_KEYED_WRITE
static bool apple_ans_keyed_write;
module_param(apple_ans_keyed_write, bool, 0600);
MODULE_PARM_DESC(apple_ans_keyed_write,
		 "Apple ANS: let root rewrite blocks that the NVMMU encrypts with a given key (default: off)");

static bool apple_ans_keyed_meta;
module_param(apple_ans_keyed_meta, bool, 0600);
MODULE_PARM_DESC(apple_ans_keyed_meta,
		 "Apple ANS: let root also rewrite APFS metadata blocks and blocks of a file after its first (default: off)");

static_assert(sizeof(struct apple_ans_keyed_bind) == 24);
static_assert(sizeof(struct apple_ans_keyed_rewrite) == 128);

#define APPLE_ANS_KEYED_WRITE_KINDS \
	(APPLE_ANS_KEYED_WRITE_META | APPLE_ANS_KEYED_WRITE_TAIL | \
	 APPLE_ANS_KEYED_WRITE_PLAIN)

/* An APFS object: its header, and what a B-tree node has right after it */
#define APPLE_ANS_APFS_OID		0x08
#define APPLE_ANS_APFS_TYPE		0x18
#define APPLE_ANS_APFS_SUBTYPE		0x1c
#define APPLE_ANS_APFS_BTN_FLAGS	0x20
#define APPLE_ANS_APFS_BTN_END		0x24
#define APPLE_ANS_APFS_TYPE_MASK	0xffff
#define APPLE_ANS_APFS_PHYSICAL		0x40000000
#define APPLE_ANS_APFS_BTREE		2
#define APPLE_ANS_APFS_BTREE_NODE	3
#define APPLE_ANS_APFS_SPACEMAN		5
#define APPLE_ANS_APFS_SPACEMAN_CIB	7
#define APPLE_ANS_APFS_FS		0xd
#define APPLE_ANS_APFS_FSTREE		0xe
#define APPLE_ANS_APFS_BLOCKREFTREE	0xf

/*
 * What a file of the misc device may rewrite: @nblocks 4 KiB blocks from
 * block @first of the partition behind @bdev_file. Set once per file.
 */
struct apple_ans_crypt_bind {
	struct file *bdev_file;
	u64 first;
	u64 nblocks;
	bool scratch;
};

/* The partition as 4 KiB blocks of its namespace, -EINVAL if it isn't any */
static int nvme_pci_apple_ans_part_blocks(struct block_device *bdev,
					  u64 *start, u64 *blocks)
{
	unsigned int per_block = APPLE_ANS_NVMMU_PAGE_SIZE >> SECTOR_SHIFT;
	sector_t sect = bdev->bd_start_sect;

	if (!bdev_is_partition(bdev) || !IS_ALIGNED(sect, per_block))
		return -EINVAL;
	*start = sect / per_block;
	*blocks = bdev_nr_sectors(bdev) / per_block;
	return 0;
}

static long nvme_pci_apple_ans_ioctl_bind(struct file *file, unsigned long arg)
{
	struct apple_ans_crypt_bind *bind;
	struct apple_ans_keyed_bind kb;
	struct block_device *bdev;
	struct nvme_dev *dev;
	struct nvme_ns *ns;
	u64 start, blocks;
	bool found = false;
	int srcu_idx;
	int ret;

	if (copy_from_user(&kb, (void __user *)arg, sizeof(kb)))
		return -EFAULT;
	if (kb.flags & ~APPLE_ANS_KEYED_BIND_SCRATCH || !kb.nblocks)
		return -EINVAL;
	if (kb.flags & APPLE_ANS_KEYED_BIND_SCRATCH &&
	    kb.nblocks > APPLE_ANS_KEYED_BIND_SCRATCH_MAX_BLOCKS)
		return -EINVAL;

	bind = kzalloc(sizeof(*bind), GFP_KERNEL);
	if (!bind)
		return -ENOMEM;
	bind->first = kb.first;
	bind->nblocks = kb.nblocks;
	bind->scratch = kb.flags & APPLE_ANS_KEYED_BIND_SCRATCH;
	/* Not an O_PATH file: this one came from the block device's open */
	bind->bdev_file = fget(kb.fd);
	if (!bind->bdev_file) {
		ret = -EBADF;
		goto out_free;
	}
	ret = -ENOTBLK;
	if (!S_ISBLK(file_inode(bind->bdev_file)->i_mode))
		goto out_put;
	/* The caller could have written there without us */
	ret = -EBADF;
	if (!(bind->bdev_file->f_mode & FMODE_WRITE))
		goto out_put;
	bdev = file_bdev(bind->bdev_file);
	ret = nvme_pci_apple_ans_part_blocks(bdev, &start, &blocks);
	if (ret)
		goto out_put;
	ret = -ERANGE;
	if (kb.first >= blocks || kb.nblocks > blocks - kb.first)
		goto out_put;
	ret = -EROFS;
	if (bdev_read_only(bdev))
		goto out_put;
	/*
	 * The first partition of this controller's disk is the iOS container
	 * on every device that has one: nothing there has a raw key.
	 */
	ret = -EACCES;
	if (bind->scratch && bdev_partno(bdev) == 1)
		goto out_put;

	mutex_lock(&apple_ans_crypt_lock);
	dev = apple_ans_crypt_dev;
	if (!dev) {
		ret = -ENODEV;
	} else if (!READ_ONCE(apple_ans_keyed_write)) {
		ret = -EOPNOTSUPP;
	} else if (nvme_pci_apple_ans(dev)->host->read_only) {
		ret = -EROFS;
	} else if (file->private_data) {
		ret = -EBUSY;
	} else {
		srcu_idx = srcu_read_lock(&dev->ctrl.srcu);
		list_for_each_entry_srcu(ns, &dev->ctrl.namespaces, list,
					 srcu_read_lock_held(&dev->ctrl.srcu))
			found |= ns->disk == bdev->bd_disk;
		srcu_read_unlock(&dev->ctrl.srcu, srcu_idx);
		ret = found ? 0 : -EXDEV;
	}
	if (!ret) {
		file->private_data = bind;
		dev_info(dev->dev,
			 "ANS keyed writes: %s[%d] bound a file to %pg blocks %llu to %llu%s\n",
			 current->comm, task_pid_nr(current), bdev, kb.first,
			 kb.first + kb.nblocks - 1,
			 bind->scratch ? " (scratch, raw key)" : "");
	}
	mutex_unlock(&apple_ans_crypt_lock);
	if (!ret)
		return 0;

out_put:
	fput(bind->bdev_file);
out_free:
	kfree(bind);
	return ret;
}

/*
 * The fence of a rewrite, under apple_ans_crypt_lock: the blocks lie in what
 * the file was bound to, as that partition is now, and the kind of key is the
 * one the binding is for. @part gets the first block of the partition.
 */
static int nvme_pci_apple_ans_bound(const struct apple_ans_crypt_bind *bind,
				    const struct apple_ans_crypt_io *io,
				    const struct apple_ans_keyed_rewrite *rw,
				    u64 *part)
{
	struct block_device *bdev;
	u64 start, blocks;
	int ret;

	if (!bind)
		return -EBADFD;
	bdev = file_bdev(bind->bdev_file);
	if (bdev->bd_disk != io->ns->disk)
		return -EXDEV;
	if (bdev_read_only(bdev) ||
	    nvme_pci_apple_ans(io->dev)->host->read_only)
		return -EROFS;
	ret = nvme_pci_apple_ans_part_blocks(bdev, &start, &blocks);
	if (ret)
		return ret;
	/* The partition may have shrunk since */
	if (bind->first >= blocks || bind->nblocks > blocks - bind->first)
		return -EXDEV;
	*part = start;
	start += bind->first;
	if (rw->slba < start || rw->slba - start >= bind->nblocks ||
	    rw->nblocks > bind->nblocks - (rw->slba - start))
		return -EXDEV;
	if (bind->scratch != !!(rw->flags & APPLE_ANS_KEYED_WRITE_RAW_KEY))
		return -EACCES;
	return 0;
}

/* Drop what the page cache has of the rewritten blocks; nothing is written */
static void nvme_pci_apple_ans_invalidate(struct block_device *bdev, u64 slba,
					  u32 nblocks)
{
	loff_t pos = (loff_t)slba * APPLE_ANS_NVMMU_PAGE_SIZE -
		     ((loff_t)bdev->bd_start_sect << SECTOR_SHIFT);
	loff_t end = pos + (loff_t)nblocks * APPLE_ANS_NVMMU_PAGE_SIZE - 1;

	invalidate_inode_pages2_range(bdev->bd_mapping, pos >> PAGE_SHIFT,
				      end >> PAGE_SHIFT);
}

/* The Fletcher-64 checksum of a 4 KiB APFS object is the one in its header */
static bool nvme_pci_apple_ans_apfs_valid(const u8 *block)
{
	u64 sum1 = 0, sum2 = 0, c1, c2;
	unsigned int i;
	u32 rem;

	/* 1022 words: neither sum can leave 64 bits before it is reduced */
	for (i = sizeof(u64); i < APPLE_ANS_NVMMU_PAGE_SIZE; i += sizeof(u32)) {
		sum1 += get_unaligned_le32(block + i);
		sum2 += sum1;
	}
	div_u64_rem(sum1, U32_MAX, &rem);
	sum1 = rem;
	div_u64_rem(sum2, U32_MAX, &rem);
	sum2 = rem;
	div_u64_rem(sum1 + sum2, U32_MAX, &rem);
	c1 = U32_MAX - rem;
	div_u64_rem(sum1 + c1, U32_MAX, &rem);
	c2 = U32_MAX - rem;
	return get_unaligned_le64(block) == (c2 << 32 | c1);
}

/*
 * Why the object @old at block @addr of its partition may not become @new, or
 * NULL. Both are plaintext. @plain: the block is not encrypted on the disk,
 * which a node of the file-system tree always is.
 */
static const char *nvme_pci_apple_ans_apfs_refuses(const u8 *old,
						   const u8 *new, u64 addr,
						   bool plain)
{
	u32 type = get_unaligned_le32(old + APPLE_ANS_APFS_TYPE);
	u32 subtype = get_unaligned_le32(old + APPLE_ANS_APFS_SUBTYPE);
	bool node;

	if (!nvme_pci_apple_ans_apfs_valid(old))
		return "the block is no valid object";
	if (!nvme_pci_apple_ans_apfs_valid(new))
		return "the new block is no valid object";
	switch (type & APPLE_ANS_APFS_TYPE_MASK) {
	case APPLE_ANS_APFS_BTREE:
	case APPLE_ANS_APFS_BTREE_NODE:
		if (subtype != APPLE_ANS_APFS_BLOCKREFTREE &&
		    (plain || subtype != APPLE_ANS_APFS_FSTREE))
			return "the block is a node of another tree";
		node = true;
		break;
	case APPLE_ANS_APFS_SPACEMAN:
	case APPLE_ANS_APFS_SPACEMAN_CIB:
	case APPLE_ANS_APFS_FS:
		if (!plain)
			return "the block is no node of a tree";
		node = false;
		break;
	default:
		return "the block is an object of another type";
	}
	/* Identifier, transaction, type and subtype */
	if (memcmp(old + APPLE_ANS_APFS_OID, new + APPLE_ANS_APFS_OID,
		   APPLE_ANS_APFS_BTN_FLAGS - APPLE_ANS_APFS_OID))
		return "the new block is another object";
	if (node && memcmp(old + APPLE_ANS_APFS_BTN_FLAGS,
			   new + APPLE_ANS_APFS_BTN_FLAGS,
			   APPLE_ANS_APFS_BTN_END - APPLE_ANS_APFS_BTN_FLAGS))
		return "the new block is another kind of node";
	if (type & APPLE_ANS_APFS_PHYSICAL &&
	    get_unaligned_le64(old + APPLE_ANS_APFS_OID) != addr)
		return "the object belongs at another address";
	return NULL;
}

/* An allocation bitmap only gains bits, and few at a time */
static const char *nvme_pci_apple_ans_bitmap_refuses(const u8 *old,
						     const u8 *new)
{
	unsigned int i, bits = 0;

	for (i = 0; i < APPLE_ANS_NVMMU_PAGE_SIZE; i += sizeof(u64)) {
		u64 was = get_unaligned_le64(old + i);
		u64 is = get_unaligned_le64(new + i);

		if (was & ~is)
			return "the new bitmap frees a block";
		bits += hweight64(was ^ is);
	}
	if (bits > APPLE_ANS_KEYED_WRITE_BITMAP_MAX_BITS)
		return "the new bitmap takes too many blocks";
	return NULL;
}

/*
 * What a rewrite with one of APPLE_ANS_KEYED_WRITE_KINDS must pass before it
 * writes, after the disk was found to hold what the caller expects: @tmp has
 * that as a plain read and is scratch. @part is the first block of the
 * partition and @head the block that APPLE_ANS_KEYED_WRITE_TAIL names.
 */
static int nvme_pci_apple_ans_kind_fence(const struct apple_ans_crypt_io *io,
					 struct apple_ans_keyed_rewrite *rw,
					 struct apple_ans_crypt *crypt,
					 const void *new, void *tmp, u64 part,
					 u64 head)
{
	static const char magic[8] = "bplist00";
	u64 addr = rw->slba - part;
	const char *why;
	u64 iv;
	int ret;

	switch (rw->flags & APPLE_ANS_KEYED_WRITE_KINDS) {
	case APPLE_ANS_KEYED_WRITE_META:
		/* A node is encrypted with its address in the container */
		if (rw->iv != addr)
			return -EXDEV;
		ret = nvme_pci_apple_ans_keyed_rw(io->dev, io->ns, rw->slba, 1,
						  crypt, tmp);
		if (ret)
			return ret;
		why = nvme_pci_apple_ans_apfs_refuses(tmp, new, addr, false);
		break;
	case APPLE_ANS_KEYED_WRITE_TAIL:
		/* The key is that of a property list, as it is for its head */
		iv = crypt->iv;
		crypt->iv = 0;
		ret = nvme_pci_apple_ans_keyed_rw(io->dev, io->ns, head, 1,
						  crypt, tmp);
		crypt->iv = iv;
		if (ret)
			return ret;
		why = memcmp(tmp, magic, sizeof(magic)) ?
		      "the head block is no property list under this key" :
		      NULL;
		break;
	default:
		if (rw->flags & APPLE_ANS_KEYED_WRITE_BITMAP)
			why = nvme_pci_apple_ans_bitmap_refuses(tmp, new);
		else
			why = nvme_pci_apple_ans_apfs_refuses(tmp, new, addr,
							      true);
		break;
	}
	if (!why)
		return 0;
	dev_warn(io->dev->dev,
		 "ANS keyed write refused: %u blocks at %llu, flags %#x: %s\n",
		 rw->nblocks, rw->slba, rw->flags, why);
	rw->result = APPLE_ANS_REWRITE_REFUSED;
	return -EBADMSG;
}

/*
 * Compare and rewrite: @cur comes in as the ciphertext the caller expects on
 * the disk and goes out as the ciphertext that is there after the write.
 * Nothing is written unless the disk has what the caller expects and, with a
 * wrapped key, both the old and the new plaintext begin a binary property
 * list, or what the kind of the rewrite asks for holds. @tmp is scratch.
 * Every step that can fail sets rw->result first.
 */
static int nvme_pci_apple_ans_rewrite(struct file *file,
				      struct apple_ans_keyed_rewrite *rw,
				      struct apple_ans_crypt *crypt,
				      void *new, void *cur, void *tmp)
{
	static const char magic[8] = "bplist00";
	static const struct apple_ans_crypt plain;
	size_t len = rw->nblocks * APPLE_ANS_NVMMU_PAGE_SIZE;
	struct nvme_command flush = { };
	struct apple_ans_crypt_io io;
	u64 part, head = 0;
	int ret;

	ret = nvme_pci_apple_ans_crypt_begin(&io, &apple_ans_keyed_write,
					     rw->nsid, rw->slba, rw->nblocks);
	if (ret)
		return ret;
	ret = nvme_pci_apple_ans_bound(file->private_data, &io, rw, &part);
	if (ret)
		goto out;
	if (rw->flags & APPLE_ANS_KEYED_WRITE_TAIL) {
		const struct apple_ans_crypt_bind *bind = file->private_data;

		/* In the binding, and not one of the blocks to write */
		head = part + bind->first + rw->head;
		if (rw->head >= bind->nblocks ||
		    (head >= rw->slba && head - rw->slba < rw->nblocks)) {
			ret = -EXDEV;
			goto out;
		}
	}

	rw->result = APPLE_ANS_REWRITE_FAILED;
	ret = nvme_pci_apple_ans_keyed_rw(io.dev, io.ns, rw->slba, rw->nblocks,
					  &plain, tmp);
	if (ret)
		goto out;
	if (memcmp(tmp, cur, len)) {
		rw->result = APPLE_ANS_REWRITE_STALE;
		ret = -ESTALE;
		goto out;
	}
	if (rw->flags & APPLE_ANS_KEYED_WRITE_KINDS) {
		ret = nvme_pci_apple_ans_kind_fence(&io, rw, crypt, new, tmp,
						    part, head);
		if (ret)
			goto out;
	} else if (crypt->wrapped) {
		ret = nvme_pci_apple_ans_keyed_rw(io.dev, io.ns, rw->slba,
						  rw->nblocks, crypt, tmp);
		if (ret)
			goto out;
		if (memcmp(tmp, magic, sizeof(magic)) ||
		    memcmp(new, magic, sizeof(magic))) {
			rw->result = APPLE_ANS_REWRITE_REFUSED;
			ret = -EBADMSG;
			goto out;
		}
	}

	/* From here on the blocks may hold anything until the last compare */
	rw->result = APPLE_ANS_REWRITE_UNKNOWN;
	crypt->write = true;
	ret = nvme_pci_apple_ans_keyed_rw(io.dev, io.ns, rw->slba, rw->nblocks,
					  crypt, new);
	crypt->write = false;
	if (ret)
		goto out;
	/* A command of its own: the block layer drops a flush it thinks idle */
	flush.common.opcode = nvme_cmd_flush;
	flush.common.nsid = cpu_to_le32(io.ns->head->ns_id);
	ret = nvme_submit_sync_cmd(io.ns->queue, &flush, NULL, 0);
	if (ret) {
		dev_err(io.dev->dev,
			"ANS flush after a keyed write failed (%d): keyed reads and writes are off until the next boot\n",
			ret);
		ret = ret < 0 ? ret : -EIO;
		goto out_disable;
	}
	nvme_pci_apple_ans_invalidate(file_bdev(((struct apple_ans_crypt_bind *)
						 file->private_data)->bdev_file),
				      rw->slba, rw->nblocks);
	nvme_pci_apple_ans_invalidate(io.ns->disk->part0, rw->slba,
				      rw->nblocks);

	ret = nvme_pci_apple_ans_keyed_rw(io.dev, io.ns, rw->slba, rw->nblocks,
					  &plain, cur);
	if (ret)
		goto out;
	ret = nvme_pci_apple_ans_keyed_rw(io.dev, io.ns, rw->slba, rw->nblocks,
					  crypt, tmp);
	if (ret)
		goto out;
	if (memcmp(tmp, new, len)) {
		rw->result = APPLE_ANS_REWRITE_MISMATCH;
		dev_err(io.dev->dev,
			"ANS keyed write of %u blocks at %llu does not read back: keyed reads and writes are off until the next boot\n",
			rw->nblocks, rw->slba);
		ret = -EIO;
		goto out_disable;
	}
	rw->result = APPLE_ANS_REWRITE_DONE;
	goto out;

out_disable:
	nvme_pci_apple_ans(io.dev)->crypt_disabled = true;
out:
	nvme_pci_apple_ans_crypt_end(&io);
	return ret;
}

/* The arguments of a rewrite with one of APPLE_ANS_KEYED_WRITE_KINDS */
static int nvme_pci_apple_ans_kind_args(const struct apple_ans_keyed_rewrite *rw)
{
	u32 kind = rw->flags & APPLE_ANS_KEYED_WRITE_KINDS;

	if (!READ_ONCE(apple_ans_keyed_meta))
		return -EOPNOTSUPP;
	if (rw->flags & ~(APPLE_ANS_KEYED_WRITE_KINDS |
			  APPLE_ANS_KEYED_WRITE_BITMAP) ||
	    !rw->nblocks || rw->nblocks > APPLE_ANS_KEYED_READ_MAX_BLOCKS)
		return -EINVAL;
	if (rw->flags & APPLE_ANS_KEYED_WRITE_BITMAP &&
	    kind != APPLE_ANS_KEYED_WRITE_PLAIN)
		return -EINVAL;
	switch (kind) {
	case APPLE_ANS_KEYED_WRITE_META:
		if (rw->key_len != 64 || rw->nblocks != 1 || rw->reserved)
			return -EINVAL;
		return 0;
	case APPLE_ANS_KEYED_WRITE_TAIL:
		if (rw->key_len != 64 || !rw->iv)
			return -EINVAL;
		return 0;
	case APPLE_ANS_KEYED_WRITE_PLAIN:
		if (rw->key_len || rw->iv || rw->nblocks != 1 || rw->reserved)
			return -EINVAL;
		return 0;
	default:
		/* None, or more than one */
		return -EINVAL;
	}
}

static long nvme_pci_apple_ans_ioctl_rewrite(struct file *file,
					     unsigned long arg)
{
	struct apple_ans_keyed_rewrite __user *urw = (void __user *)arg;
	struct apple_ans_keyed_rewrite rw;
	struct apple_ans_crypt *crypt;
	void *new, *cur, *tmp;
	bool raw, have_cur;
	size_t len;
	int ret;

	if (copy_from_user(&rw, urw, sizeof(rw)))
		return -EFAULT;

	raw = rw.flags & APPLE_ANS_KEYED_WRITE_RAW_KEY;
	if (rw.flags & (APPLE_ANS_KEYED_WRITE_KINDS |
			APPLE_ANS_KEYED_WRITE_BITMAP)) {
		ret = nvme_pci_apple_ans_kind_args(&rw);
		if (ret)
			goto out_rw;
		goto checked;
	}
	ret = -EINVAL;
	if (rw.flags & ~APPLE_ANS_KEYED_WRITE_RAW_KEY || rw.reserved ||
	    rw.key_len != (raw ? 32 : 64) ||
	    !rw.nblocks || rw.nblocks > APPLE_ANS_KEYED_READ_MAX_BLOCKS)
		goto out_rw;
	/* A wrapped key is the key of a file, rewritten from its first block */
	if (!raw && rw.iv)
		goto out_rw;
checked:

	len = rw.nblocks * APPLE_ANS_NVMMU_PAGE_SIZE;
	ret = -ENOMEM;
	crypt = kzalloc(sizeof(*crypt), GFP_KERNEL);
	new = alloc_pages_exact(len, GFP_KERNEL | __GFP_ZERO);
	cur = alloc_pages_exact(len, GFP_KERNEL | __GFP_ZERO);
	tmp = alloc_pages_exact(len, GFP_KERNEL | __GFP_ZERO);
	if (!crypt || !new || !cur || !tmp)
		goto out_free;
	crypt->iv = rw.iv;
	crypt->key_len = rw.key_len;
	crypt->wrapped = !raw && rw.key_len;
	memcpy(crypt->key, rw.key, rw.key_len);

	ret = -EFAULT;
	if (copy_from_user(new, u64_to_user_ptr(rw.data), len) ||
	    copy_from_user(cur, u64_to_user_ptr(rw.expect), len))
		goto out_free;

	rw.result = APPLE_ANS_REWRITE_FAILED;
	ret = nvme_pci_apple_ans_rewrite(file, &rw, crypt, new, cur, tmp);
	/* @cur is the disk's ciphertext once the write and its flush are past */
	have_cur = !ret || rw.result == APPLE_ANS_REWRITE_MISMATCH;
	if (have_cur && rw.readback &&
	    copy_to_user(u64_to_user_ptr(rw.readback), cur, len))
		ret = ret ?: -EFAULT;
	if (put_user(rw.result, &urw->result))
		ret = ret ?: -EFAULT;

out_free:
	if (tmp) {
		memzero_explicit(tmp, len);
		free_pages_exact(tmp, len);
	}
	if (cur)
		free_pages_exact(cur, len);
	if (new) {
		memzero_explicit(new, len);
		free_pages_exact(new, len);
	}
	kfree_sensitive(crypt);
out_rw:
	memzero_explicit(&rw, sizeof(rw));
	return ret;
}

static void nvme_pci_apple_ans_unbind(struct file *file)
{
	struct apple_ans_crypt_bind *bind;

	mutex_lock(&apple_ans_crypt_lock);
	bind = file->private_data;
	file->private_data = NULL;
	mutex_unlock(&apple_ans_crypt_lock);
	if (bind) {
		fput(bind->bdev_file);
		kfree(bind);
	}
}
#else
static long nvme_pci_apple_ans_ioctl_bind(struct file *file, unsigned long arg)
{
	return -ENOTTY;
}

static long nvme_pci_apple_ans_ioctl_rewrite(struct file *file,
					     unsigned long arg)
{
	return -ENOTTY;
}

static void nvme_pci_apple_ans_unbind(struct file *file)
{
}
#endif

static long nvme_pci_apple_ans_crypt_ioctl(struct file *file,
					   unsigned int cmd, unsigned long arg)
{
	if (cmd != APPLE_ANS_IOC_KEYED_READ &&
	    (!IS_ENABLED(CONFIG_NVME_APPLE_ANS_KEYED_WRITE) ||
	     (cmd != APPLE_ANS_IOC_KEYED_BIND &&
	      cmd != APPLE_ANS_IOC_KEYED_REWRITE)))
		return -ENOTTY;
	if (!capable(CAP_SYS_ADMIN) || !capable(CAP_SYS_RAWIO))
		return -EPERM;

	switch (cmd) {
	case APPLE_ANS_IOC_KEYED_BIND:
		return nvme_pci_apple_ans_ioctl_bind(file, arg);
	case APPLE_ANS_IOC_KEYED_REWRITE:
		return nvme_pci_apple_ans_ioctl_rewrite(file, arg);
	default:
		return nvme_pci_apple_ans_ioctl_read(arg);
	}
}

static int nvme_pci_apple_ans_crypt_open(struct inode *inode,
					 struct file *file)
{
	if (!capable(CAP_SYS_ADMIN) || !capable(CAP_SYS_RAWIO))
		return -EPERM;
	/* What the file is bound to; the misc core left its device here */
	file->private_data = NULL;
	return nonseekable_open(inode, file);
}

static int nvme_pci_apple_ans_crypt_release(struct inode *inode,
					    struct file *file)
{
	nvme_pci_apple_ans_unbind(file);
	return 0;
}

static const struct file_operations nvme_pci_apple_ans_crypt_fops = {
	.owner		= THIS_MODULE,
	.open		= nvme_pci_apple_ans_crypt_open,
	.release	= nvme_pci_apple_ans_crypt_release,
	.unlocked_ioctl	= nvme_pci_apple_ans_crypt_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static struct miscdevice nvme_pci_apple_ans_crypt_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "apple-ans-crypt",
	.mode	= 0600,
	.fops	= &nvme_pci_apple_ans_crypt_fops,
};

/* The first ANS controller gets the keyed-read device */
static void nvme_pci_apple_ans_crypt_add(struct nvme_dev *dev)
{
	mutex_lock(&apple_ans_crypt_lock);
	if (!apple_ans_crypt_dev) {
		if (misc_register(&nvme_pci_apple_ans_crypt_misc))
			dev_warn(dev->dev, "no ANS keyed-read device\n");
		else
			apple_ans_crypt_dev = dev;
	}
	mutex_unlock(&apple_ans_crypt_lock);
}

static void nvme_pci_apple_ans_crypt_del(struct nvme_dev *dev)
{
	mutex_lock(&apple_ans_crypt_lock);
	if (apple_ans_crypt_dev == dev) {
		misc_deregister(&nvme_pci_apple_ans_crypt_misc);
		apple_ans_crypt_dev = NULL;
	}
	mutex_unlock(&apple_ans_crypt_lock);
}
#else
static void nvme_pci_apple_ans_crypt_add(struct nvme_dev *dev)
{
}

static void nvme_pci_apple_ans_crypt_del(struct nvme_dev *dev)
{
}
#endif

static int nvme_pci_apple_ans_drain(struct nvme_dev *dev)
{
	return apple_ans_nvmmu_drain(dev->dev);
}

/* Retire every translation, then let the host power the port off */
static int nvme_pci_apple_ans_stopped(struct nvme_dev *dev)
{
	int ret;

	ret = nvme_pci_apple_ans_reset_dma(dev);
	if (ret)
		return ret;

	return apple_ans_stopped(dev->dev);
}

static u32 nvme_pci_apple_ans_queue_depth(struct nvme_dev *dev, u32 depth)
{
	return min_t(u32, depth, APPLE_ANS_NVMMU_MAX_REQS);
}

static u32 nvme_pci_apple_ans_max_hw_sectors(struct nvme_dev *dev,
					     u32 max_hw_sectors)
{
	return min_t(u32, max_hw_sectors, APPLE_ANS_NVME_MAX_SECTORS);
}

const struct nvme_pci_dma_ops nvme_pci_apple_ans_ops = {
	.init		= nvme_pci_apple_ans_init,
	.exit		= nvme_pci_apple_ans_exit,
	.preinit	= nvme_pci_apple_ans_preinit,
	.prepare_enable = nvme_pci_apple_ans_prepare_enable,
	.write_cc	= nvme_pci_apple_ans_write_cc,
	.read_csts	= nvme_pci_apple_ans_read_csts,
	.drain		= nvme_pci_apple_ans_drain,
	.stopped	= nvme_pci_apple_ans_stopped,
	.map_data	= nvme_pci_apple_ans_map_data,
	.unmap_data	= nvme_pci_apple_ans_unmap_data,
	.queue_depth	= nvme_pci_apple_ans_queue_depth,
	.max_hw_sectors = nvme_pci_apple_ans_max_hw_sectors,
	/*
	 * Admin and I/O commands share one tag space here (shared tags), and
	 * the FlatDMA slots cap both queues together at 36 commands. A
	 * 32-entry admin queue left the I/O queue 3 tags, so every read and
	 * write waited for a slot. Like the M1 driver (apple.c), keep the admin
	 * queue small: 2 tags plus the async event command, and 31 I/O tags.
	 */
	.admin_queue_depth = 4,
};

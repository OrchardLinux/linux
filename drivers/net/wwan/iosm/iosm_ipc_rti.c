// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple RTI boot-page support for the iPhone XMM7360.
 *
 * The PSI secure exchange runs over the Intel IOSM flash channel.  After the
 * 0x0EC1 close the PSI switches to Apple's RTI boot interface: a host-DMA
 * buffer holding a 128-entry message ring of 24-byte pipe descriptors and a
 * 0x150-byte control page with per-pipe TD producer/consumer indices.
 *
 * The layout was recovered from AppleBasebandPCIRTIDevice:
 *   setupDeviceParams 0x67ad8d0
 *   allocateDeviceMemory 0x67ad464
 *   pool setup 0x67b68f4 / 0x67b6c5c
 *   boot descriptor 0x67ab168
 *   TD builder 0x67aa8b4
 *   pool submit 0x67b81a0 and doorbell 0x67b7624
 *
 * This is a bring-up probe.  It builds the page, hands the two boot pipes to
 * the baseband, sends the EBL start packet and reports the first reply.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/slab.h>

#include "iosm_ipc_hbi.h"
#include "iosm_ipc_pcie.h"
#include "iosm_ipc_protocol.h"
#include "iosm_ipc_rti.h"

#define RTI_MSG_COUNT		128
#define RTI_MSG_ENTRY_SIZE	0x18
#define RTI_MSG_RING_SIZE	(RTI_MSG_COUNT * RTI_MSG_ENTRY_SIZE)

#define RTI_CP_OFFSET		RTI_MSG_RING_SIZE		/* 0xC00 */
#define RTI_CP_SIZE		0x150
#define RTI_BUF_SIZE		(RTI_CP_OFFSET + RTI_CP_SIZE)	/* 0xD50 */

#define RTI_TD_COUNT		128
#define RTI_TD_SIZE		0x10
#define RTI_TD_RING_SIZE	(RTI_TD_COUNT * RTI_TD_SIZE)

#define RTI_RX_TDS		4
#define RTI_BUF_PAGE_SIZE	0x1000

/* Under IOSM context-info semantics (review 2 F1) the message consumer
 * (msg_tail) lives at cp+0x10, which is where desc[4] points.  cp+0x00 is
 * the device_info execution-stage slot, not the message consumer.
 */
#define RTI_CP_MSG_CONSUMER	0x10
#define RTI_CP_STATE		0x04
#define RTI_CP_TD_CONSUMER	0x14
#define RTI_CP_MSG_PRODUCER	0x94
#define RTI_CP_TD_PRODUCER	0x98
#define RTI_CP_DESC		0x118

#define RTI_PIPE_FLAGS		0x5061	/* reliable|sync|msi, threshold 0x50 */
#define RTI_DESC_TYPE1		0x01000000

#define RTI_TIMEOUT_MS		1500
#define RTI_POLL_MS		10

#define RTI_DOORBELL_TD		0x2
#define RTI_DOORBELL_MSG	0x4

/* 0x18-byte message-ring entry (0x67ab168 type 1). */
struct rti_msg {
	__le64 ring;
	__le32 info;
	__le32 flags;
	__le32 unk0;
	__le32 unk1;
} __packed;

/* 0x10-byte TD entry (0x67aa8b4). */
struct rti_td {
	__le64 addr;
	__le32 len;
	u8 flags;
	u8 pad[3];
} __packed;

struct iosm_rti {
	void *buf;
	dma_addr_t buf_phys;
	void *td_ring[2];
	dma_addr_t td_ring_phys[2];
	void *tx_buf[2];
	dma_addr_t tx_buf_phys[2];
	void *rx_buf[RTI_RX_TDS];
	dma_addr_t rx_buf_phys[RTI_RX_TDS];
	u32 seq;
	bool ready;
	bool irq_disabled;
};

static void *rti_cp(struct iosm_rti *rti)
{
	return rti->buf + RTI_CP_OFFSET;
}

static struct rti_td *rti_td(struct iosm_rti *rti, u32 ring)
{
	return rti->td_ring[ring];
}

static void *rti_msg(struct iosm_rti *rti, u32 index)
{
	return rti->buf + index * RTI_MSG_ENTRY_SIZE;
}

static void rti_doorbell(struct iosm_pcie *pcie, struct iosm_rti *rti,
			 u32 pending)
{
	u32 value = (rti->seq++ << 16) | pending;

	iowrite32(value, pcie->ipc_regs + IOSM_HBI_BAR0_DOORBELL);
}

static int rti_wait_mode(struct iosm_pcie *pcie, u32 want,
			 unsigned int timeout_ms)
{
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		if (ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE) == want)
			return 0;
		msleep(RTI_POLL_MS);
		waited += RTI_POLL_MS;
	}
	return -ETIMEDOUT;
}

static void rti_fill_pipe_msg(struct iosm_rti *rti, u32 entry, u32 pipe,
			      u32 ring)
{
	struct rti_msg *msg = rti_msg(rti, entry);

	msg->ring = cpu_to_le64(rti->td_ring_phys[ring]);
	msg->info = cpu_to_le32(RTI_TD_COUNT | (pipe << 16) |
				RTI_DESC_TYPE1);
	msg->flags = cpu_to_le32(RTI_PIPE_FLAGS);
	msg->unk0 = 0;
	msg->unk1 = 0;
}

static int rti_alloc_buffer(struct device *dev, void **buf, dma_addr_t *phys,
			    size_t size, bool zero)
{
	*buf = dma_alloc_coherent(dev, size, phys, GFP_KERNEL);
	if (!*buf)
		return -ENOMEM;
	if (zero)
		memset(*buf, 0, size);
	return 0;
}

static int rti_build_page(struct iosm_imem *ipc_imem)
{
	struct iosm_pcie *pcie = ipc_imem->pcie;
	struct device *dev = &pcie->pci->dev;
	struct iosm_rti *rti;
	u8 *cp;
	u64 *desc;
	dma_addr_t page;
	int i, ret;

	rti = kzalloc_obj(*rti);
	if (!rti)
		return -ENOMEM;
	ipc_imem->rti = rti;

	/* The old IOSM handler must not interpret the RTI page as its
	 * context-info structure.  The boot rings are polled.
	 */
	if (pcie->pci->irq > 0) {
		disable_irq(pcie->pci->irq);
		rti->irq_disabled = true;
	}

	ret = rti_alloc_buffer(dev, &rti->buf, &rti->buf_phys, PAGE_SIZE,
			       true);
	if (ret)
		goto err_free;

	for (i = 0; i < 2; i++) {
		ret = rti_alloc_buffer(dev, &rti->td_ring[i],
				       &rti->td_ring_phys[i],
				       RTI_TD_RING_SIZE, true);
		if (ret)
			goto err_free;
		ret = rti_alloc_buffer(dev, &rti->tx_buf[i],
				       &rti->tx_buf_phys[i],
				       RTI_BUF_PAGE_SIZE, false);
		if (ret)
			goto err_free;
	}

	for (i = 0; i < RTI_RX_TDS; i++) {
		ret = rti_alloc_buffer(dev, &rti->rx_buf[i],
				       &rti->rx_buf_phys[i],
				       RTI_BUF_PAGE_SIZE, false);
		if (ret)
			goto err_free;
	}

	/* Boot pipes 0 (UL) and 1 (DL). */
	rti_fill_pipe_msg(rti, 0, 0, 0);
	rti_fill_pipe_msg(rti, 1, 1, 1);

	cp = rti_cp(rti);
	writel(1, cp + RTI_CP_STATE);
	writel(2, cp + RTI_CP_MSG_PRODUCER);

	/* 0x38-byte control-page descriptor (device addresses). */
	page = rti->buf_phys + RTI_CP_OFFSET;
	desc = (u64 *)(cp + RTI_CP_DESC);
	desc[0] = cpu_to_le64(page);
	desc[1] = cpu_to_le64(page + RTI_CP_TD_PRODUCER);
	desc[2] = cpu_to_le64(page + RTI_CP_TD_CONSUMER);
	desc[3] = cpu_to_le64(page + RTI_CP_MSG_PRODUCER);
	desc[4] = cpu_to_le64(page + 0x10);
	desc[5] = cpu_to_le64(rti->buf_phys);
	desc[6] = cpu_to_le64(RTI_MSG_COUNT);

	dma_wmb();

	dev_info(ipc_imem->dev,
		 "RTI: page %pad desc %pad td0 %pad td1 %pad\n",
		 &rti->buf_phys, &page,
		 &rti->td_ring_phys[0], &rti->td_ring_phys[1]);

	/* Point the PSI at the descriptor and expose the whole buffer. */
	iowrite32(lower_32_bits(page + RTI_CP_DESC),
		  pcie->scratchpad + IOSM_HBI_BAR2_CONTROL);
	iowrite32(upper_32_bits(page + RTI_CP_DESC),
		  pcie->scratchpad + IOSM_HBI_BAR2_CONTROLH);

	/* Full AP window: zero means "do not check" on the modem side, as in
	 * ipc_mmio_config().  Restricting it to this buffer makes the CP
	 * reject the descriptor's IOVAs.
	 */
	iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_BASE);
	iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_BASE + 4);
	iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_END);
	iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_END + 4);
	iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_END + 8);
	iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_END + 12);

	/* Apple's RTI start writes state 2 directly; the mode-1 handshake is
	 * the Intel HBI protocol and is not used here.
	 */
	iowrite32(2, pcie->ipc_regs + IOSM_HBI_BAR0_MODE);
	if (rti_wait_mode(pcie, 2, RTI_TIMEOUT_MS))
		dev_warn(ipc_imem->dev, "RTI: mode 2 timeout (BAR2 %#x)\n",
			 ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE));

	/* Tell the CP the two boot-pipe descriptors are ready.  The earlier
	 * probe only rang the TD doorbell, so this message doorbell was
	 * never tested.
	 */
	rti_doorbell(pcie, rti, RTI_DOORBELL_MSG);
	dev_info(ipc_imem->dev, "RTI: message doorbell\n");

	dev_info(ipc_imem->dev,
		 "RTI: control page %pad mode %#x stage %#x\n",
		 &rti->buf_phys,
		 ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE),
		 ipc_mmio_get_exec_stage(ipc_imem->mmio));

	rti->ready = true;
	return 0;

err_free:
	iosm_rti_deinit(ipc_imem);
	return ret;
}

static int rti_send(struct iosm_imem *ipc_imem, u32 pipe, const void *data,
		    u32 len)
{
	struct iosm_rti *rti = ipc_imem->rti;
	struct rti_td *td;

	if (len > RTI_BUF_PAGE_SIZE)
		return -EINVAL;
	if (pipe > 1)
		return -EINVAL;

	memcpy(rti->tx_buf[pipe], data, len);
	td = rti_td(rti, pipe);
	td[0].addr = cpu_to_le64(rti->tx_buf_phys[pipe]);
	td[0].len = cpu_to_le32(len);
	td[0].flags = 1;

	dma_wmb();
	writel(1, rti_cp(rti) + RTI_CP_TD_PRODUCER + pipe * 4);
	rti_doorbell(ipc_imem->pcie, rti, RTI_DOORBELL_TD);
	return 0;
}

static int rti_wait_msg_consumed(struct iosm_imem *ipc_imem, u32 want,
				 unsigned int timeout_ms)
{
	struct iosm_rti *rti = ipc_imem->rti;
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		if (readl(rti_cp(rti) + RTI_CP_MSG_CONSUMER) >= want)
			return 0;
		msleep(RTI_POLL_MS);
		waited += RTI_POLL_MS;
	}
	return -ETIMEDOUT;
}

static int rti_wait_td(struct iosm_imem *ipc_imem, unsigned int timeout_ms)
{
	struct iosm_rti *rti = ipc_imem->rti;
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		u32 ul = readl(rti_cp(rti) + RTI_CP_TD_CONSUMER);
		u32 dl = readl(rti_cp(rti) + RTI_CP_TD_CONSUMER + 4);

		if (ul || dl)
			return 0;
		msleep(RTI_POLL_MS);
		waited += RTI_POLL_MS;
	}
	return -ETIMEDOUT;
}

static int rti_wait_consumer(struct iosm_imem *ipc_imem, u32 reg,
			     u32 want, unsigned int timeout_ms)
{
	struct iosm_rti *rti = ipc_imem->rti;
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		if (readl(rti_cp(rti) + reg) >= want)
			return 0;
		msleep(RTI_POLL_MS);
		waited += RTI_POLL_MS;
	}
	return -ETIMEDOUT;
}

static int rti_send_seq(struct iosm_imem *ipc_imem, u32 pipe, const void *data,
			u32 len, u32 seq)
{
	struct iosm_rti *rti = ipc_imem->rti;
	struct rti_td *td;

	if (pipe > 1 || !seq || seq > RTI_TD_COUNT)
		return -EINVAL;
	if (len > RTI_BUF_PAGE_SIZE)
		return -EINVAL;

	memcpy(rti->tx_buf[pipe], data, len);
	td = rti_td(rti, pipe) + (seq - 1);
	td->addr = cpu_to_le64(rti->tx_buf_phys[pipe]);
	td->len = cpu_to_le32(len);
	td->flags = 1;
	dma_wmb();
	writel(seq, rti_cp(rti) + RTI_CP_TD_PRODUCER + pipe * 4);
	rti_doorbell(ipc_imem->pcie, rti, RTI_DOORBELL_TD);
	return 0;
}

int iosm_rti_preclose_test(struct iosm_imem *ipc_imem)
{
	u8 close[2] = { 0xC1, 0x0E };
	u8 cmd[8] = { 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00 };
	struct iosm_rti *rti;
	struct rti_td *td;
	u32 len;
	int ret;
	int i;

	ret = rti_build_page(ipc_imem);
	if (ret)
		return ret;
	rti = ipc_imem->rti;

	ret = rti_wait_msg_consumed(ipc_imem, 2, RTI_TIMEOUT_MS);
	dev_info(ipc_imem->dev,
		 "RTI-pre: msg consumer(+0x10) %u stage-slot(+0x00) %#x msg cs0 %u cs1 %u ret %d\n",
		 readl(rti_cp(rti) + RTI_CP_MSG_CONSUMER),
		 readl(rti_cp(rti) + 0x00),
		 readl(rti->buf + 0x14), readl(rti->buf + 0x2c), ret);
	if (ret)
		return ret;

	td = rti_td(rti, 1);
	for (i = 0; i < RTI_RX_TDS; i++) {
		td[i].addr = cpu_to_le64(rti->rx_buf_phys[i]);
		td[i].len = cpu_to_le32(RTI_BUF_PAGE_SIZE);
		td[i].flags = 0;
	}
	dma_wmb();
	writel(RTI_RX_TDS, rti_cp(rti) + RTI_CP_TD_PRODUCER + 4);
	rti_doorbell(ipc_imem->pcie, rti, RTI_DOORBELL_TD);

	ret = rti_send_seq(ipc_imem, 0, close, sizeof(close), 1);
	dev_info(ipc_imem->dev, "RTI-pre: close send %d\n", ret);
	if (ret)
		return ret;

	ret = rti_wait_consumer(ipc_imem, RTI_CP_TD_CONSUMER, 1,
				RTI_TIMEOUT_MS);
	dev_info(ipc_imem->dev, "RTI-pre: UL consumer %u ret %d\n",
		 readl(rti_cp(rti) + RTI_CP_TD_CONSUMER), ret);
	if (ret)
		return ret;

	ret = rti_send_seq(ipc_imem, 0, cmd, sizeof(cmd), 2);
	dev_info(ipc_imem->dev, "RTI-pre: cmd2 send %d\n", ret);
	if (ret)
		return ret;

	ret = rti_wait_consumer(ipc_imem, RTI_CP_TD_CONSUMER + 4, 1,
				RTI_TIMEOUT_MS);
	len = le32_to_cpu(rti_td(rti, 1)[0].len);
	dev_info(ipc_imem->dev,
		 "RTI-pre: DL consumer %u ret %d len %u data %*phN\n",
		 readl(rti_cp(rti) + RTI_CP_TD_CONSUMER + 4), ret, len,
		 (int)min_t(u32, len, 64), rti->rx_buf[0]);
	return ret;
}

int iosm_rti_boot_ebl(struct iosm_imem *ipc_imem,
		      const struct firmware *ebl)
{
	u8 cmd[8] = { 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00 };
	struct iosm_rti *rti = ipc_imem->rti;
	struct rti_td *td;
	u32 consumer;
	int ret;
	int i;

	if (!rti) {
		ret = rti_build_page(ipc_imem);
		if (ret)
			return ret;
		rti = ipc_imem->rti;
	}

	dev_info(ipc_imem->dev, "RTI: waiting for message ring\n");
	ret = rti_wait_msg_consumed(ipc_imem, 2, RTI_TIMEOUT_MS);
	dev_info(ipc_imem->dev, "RTI: message consumer %u ret %d\n",
		 readl(rti_cp(rti) + RTI_CP_MSG_CONSUMER), ret);
	if (ret)
		return ret;

	/* Prime the downlink ring with receive buffers. */
	td = rti_td(rti, 1);
	for (i = 0; i < RTI_RX_TDS; i++) {
		td[i].addr = cpu_to_le64(rti->rx_buf_phys[i]);
		td[i].len = cpu_to_le32(RTI_BUF_PAGE_SIZE);
		td[i].flags = 0;
	}
	dma_wmb();
	writel(RTI_RX_TDS, rti_cp(rti) + RTI_CP_TD_PRODUCER + 4);
	rti_doorbell(ipc_imem->pcie, rti, RTI_DOORBELL_TD);

	ret = rti_send(ipc_imem, 0, cmd, sizeof(cmd));
	if (ret)
		return ret;

	ret = rti_wait_td(ipc_imem, RTI_TIMEOUT_MS);
	consumer = readl(rti_cp(rti) + RTI_CP_TD_CONSUMER + 4);
	dev_info(ipc_imem->dev,
		 "RTI: td producers %u/%u consumers %u/%u state %u ret %d\n",
		 readl(rti_cp(rti) + RTI_CP_TD_PRODUCER),
		 readl(rti_cp(rti) + RTI_CP_TD_PRODUCER + 4),
		 readl(rti_cp(rti) + RTI_CP_TD_CONSUMER),
		 consumer, readl(rti_cp(rti) + RTI_CP_STATE), ret);

	if (consumer && rti_td(rti, 1)->len) {
		u32 len = le32_to_cpu(rti_td(rti, 1)->len);

		if (len > RTI_BUF_PAGE_SIZE)
			len = RTI_BUF_PAGE_SIZE;
		dev_info(ipc_imem->dev, "RTI: boot reply len %u: %*phN\n",
			 len, (int)min_t(u32, len, 64), rti->rx_buf[0]);
	}

	dev_info(ipc_imem->dev, "RTI: EBL image %zu bytes, start queued\n",
		 ebl->size);
	return ret;
}

void iosm_rti_deinit(struct iosm_imem *ipc_imem)
{
	struct iosm_rti *rti = ipc_imem->rti;
	struct device *dev;
	int i;

	if (!rti)
		return;

	dev = &ipc_imem->pcie->pci->dev;

	/*
	 * Put the IOSM context-info page back before freeing the RTI page.
	 * This is a direct BAR2 write; skip it when the link is down (the
	 * endpoint may already be power-cycled, e.g. the baseband recover
	 * path) or it faults the SoC. See iosm_hbi_restore_context().
	 */
	if (ipc_imem->ipc_protocol && ipc_imem->ipc_protocol->phy_ap_shm &&
	    ipc_pcie_check_data_link_active(ipc_imem->pcie)) {
		iowrite32(lower_32_bits(ipc_imem->ipc_protocol->phy_ap_shm),
			  ipc_imem->pcie->scratchpad + IOSM_HBI_BAR2_CONTROL);
		iowrite32(upper_32_bits(ipc_imem->ipc_protocol->phy_ap_shm),
			  ipc_imem->pcie->scratchpad + IOSM_HBI_BAR2_CONTROLH);
	}

	for (i = 0; i < RTI_RX_TDS; i++)
		if (rti->rx_buf[i])
			dma_free_coherent(dev, RTI_BUF_PAGE_SIZE, rti->rx_buf[i],
					  rti->rx_buf_phys[i]);
	for (i = 0; i < 2; i++) {
		if (rti->tx_buf[i])
			dma_free_coherent(dev, RTI_BUF_PAGE_SIZE,
					  rti->tx_buf[i],
					  rti->tx_buf_phys[i]);
		if (rti->td_ring[i])
			dma_free_coherent(dev, RTI_TD_RING_SIZE,
					  rti->td_ring[i],
					  rti->td_ring_phys[i]);
	}
	if (rti->buf)
		dma_free_coherent(dev, PAGE_SIZE, rti->buf, rti->buf_phys);
	if (rti->irq_disabled && ipc_imem->pcie->pci->irq > 0)
		enable_irq(ipc_imem->pcie->pci->irq);
	kfree(rti);
	ipc_imem->rti = NULL;
}

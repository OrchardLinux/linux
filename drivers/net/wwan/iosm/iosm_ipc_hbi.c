// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple/HBI boot ring support for the iPhone XMM7360.
 *
 * The PSI secure-mode exchange uses the IOSM context-info layout.  After the
 * 0x0EC1 close the PSI expects the older Apple/HBI control page instead.
 * This file builds that page, opens the two boot TD rings and speaks the
 * PSI's 2-byte EBL handshake over them.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/slab.h>

#include "iosm_ipc_hbi.h"
#include "iosm_ipc_pcie.h"
#include "iosm_ipc_protocol.h"

#define IOSM_HBI_TIMEOUT_MS		1000
#define IOSM_HBI_POLL_MS		10

static bool hbi_window_page;
module_param_named(probe_hbi_window_page, hbi_window_page, bool, 0644);
MODULE_PARM_DESC(probe_hbi_window_page,
		 "Set the BAR2 window to the HBI page range instead of 0 (bring-up)");

static void iosm_hbi_restore_context(struct iosm_imem *ipc_imem)
{
	struct iosm_protocol *proto = ipc_imem->ipc_protocol;

	if (!proto || !proto->phy_ap_shm)
		return;

	/*
	 * This writes the endpoint's BAR2 directly (iosm's own ioremap, not
	 * routed through the host bridge's config accessors). If the port was
	 * taken down before this teardown ran - as on the baseband recover
	 * path, where the endpoint is power-cycled while iosm is still bound -
	 * the BAR is dead and the write faults the SoC. Skip it when the link
	 * is down, mirroring ipc_imem_device_ipc_uninit().
	 */
	if (!ipc_pcie_check_data_link_active(ipc_imem->pcie))
		return;

	iowrite32(lower_32_bits(proto->phy_ap_shm),
		  ipc_imem->pcie->scratchpad + IOSM_HBI_BAR2_CONTROL);
	iowrite32(upper_32_bits(proto->phy_ap_shm),
		  ipc_imem->pcie->scratchpad + IOSM_HBI_BAR2_CONTROLH);
}

static void iosm_hbi_doorbell(struct iosm_pcie *pcie, u32 bell)
{
	iowrite32(bell, pcie->ipc_regs + IOSM_HBI_BAR0_DOORBELL);
}

static int iosm_hbi_wait_mode(struct iosm_pcie *pcie, u32 want,
			      unsigned int timeout_ms)
{
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		if (ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE) == want)
			return 0;
		msleep(IOSM_HBI_POLL_MS);
		waited += IOSM_HBI_POLL_MS;
	}
	return -ETIMEDOUT;
}

static int iosm_hbi_wait_mode_nonzero(struct iosm_pcie *pcie,
				      unsigned int timeout_ms)
{
	unsigned int waited = 0;

	while (waited < timeout_ms) {
		if (ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE) != 0)
			return 0;
		msleep(IOSM_HBI_POLL_MS);
		waited += IOSM_HBI_POLL_MS;
	}
	return -ETIMEDOUT;
}

static int iosm_hbi_cmd(struct iosm_imem *ipc_imem, u8 cmd, u8 parm, u16 len,
			dma_addr_t ptr, u32 extra)
{
	struct iosm_pcie *pcie = ipc_imem->pcie;
	struct iosm_hbi *hbi = ipc_imem->hbi;
	struct iosm_hbi_control_page *cp = hbi->cp;
	u32 wptr, rptr, next, waited = 0;
	struct iosm_hbi_cmd_entry *e;

	wptr = le32_to_cpu(cp->c_wptr) % IOSM_HBI_CMD_RING_SIZE;
	rptr = le32_to_cpu(cp->c_rptr) % IOSM_HBI_CMD_RING_SIZE;
	next = (wptr + 1) % IOSM_HBI_CMD_RING_SIZE;
	if (next == rptr) {
		dev_err(ipc_imem->dev, "HBI: command ring full\n");
		return -EAGAIN;
	}

	e = &cp->c_ring[wptr];
	e->ptr = cpu_to_le64(ptr);
	e->len = cpu_to_le16(len);
	e->parm = parm;
	e->cmd = cmd;
	e->extra = cpu_to_le32(extra);
	e->unk = 0;
	e->flags = cpu_to_le32(IOSM_HBI_CMD_FLAG_READY);

	cp->c_wptr = cpu_to_le32(next);
	iosm_hbi_doorbell(pcie, IOSM_HBI_DOORBELL_CMD);

	while (waited < IOSM_HBI_TIMEOUT_MS) {
		if (le32_to_cpu(cp->c_rptr) % IOSM_HBI_CMD_RING_SIZE == next)
			return 0;
		msleep(IOSM_HBI_POLL_MS);
		waited += IOSM_HBI_POLL_MS;
	}

	dev_err(ipc_imem->dev,
		"HBI: command %u timeout (wptr %u rptr %u)\n",
		cmd, next, le32_to_cpu(cp->c_rptr));
	return -ETIMEDOUT;
}

static int iosm_hbi_td_send(struct iosm_imem *ipc_imem, u32 ring,
			    const void *data, u32 len)
{
	struct iosm_pcie *pcie = ipc_imem->pcie;
	struct iosm_hbi *hbi = ipc_imem->hbi;
	struct iosm_hbi_control_page *cp = hbi->cp;
	struct iosm_hbi_pipe *pipe = &hbi->pipe[ring];
	struct iosm_hbi_td_entry *td;
	u32 wptr, rptr, next;

	if (len > pipe->page_size)
		return -EINVAL;

	wptr = le32_to_cpu(cp->s_wptr[ring]) % pipe->depth;
	rptr = le32_to_cpu(cp->s_rptr[ring]) % pipe->depth;
	next = (wptr + 1) % pipe->depth;
	if (next == rptr) {
		dev_err(ipc_imem->dev, "HBI: TD ring %u full\n", ring);
		return -EAGAIN;
	}

	memcpy(pipe->pages[wptr], data, len);
	td = &pipe->tds[wptr];
	td->addr = cpu_to_le64(pipe->pages_phys[wptr]);
	td->length = cpu_to_le16(len);
	td->flags = 0;
	td->unk = 0;

	cp->s_wptr[ring] = cpu_to_le32(next);
	iosm_hbi_doorbell(pcie, IOSM_HBI_DOORBELL_TD);
	return next;
}

static void iosm_hbi_td_post(struct iosm_imem *ipc_imem, u32 ring)
{
	struct iosm_hbi *hbi = ipc_imem->hbi;
	struct iosm_hbi_control_page *cp = hbi->cp;
	struct iosm_hbi_pipe *pipe = &hbi->pipe[ring];
	struct iosm_hbi_td_entry *td;
	u32 wptr, next, rptr;

	wptr = le32_to_cpu(cp->s_wptr[ring]) % pipe->depth;
	rptr = le32_to_cpu(cp->s_rptr[ring]) % pipe->depth;
	next = (wptr + 1) % pipe->depth;
	if (next == rptr)
		return;

	td = &pipe->tds[wptr];
	td->addr = cpu_to_le64(pipe->pages_phys[wptr]);
	td->length = cpu_to_le16(pipe->page_size);
	td->flags = 0;
	td->unk = 0;

	cp->s_wptr[ring] = cpu_to_le32(next);
	iosm_hbi_doorbell(ipc_imem->pcie, IOSM_HBI_DOORBELL_TD);
}

static int iosm_hbi_td_recv(struct iosm_imem *ipc_imem, u32 ring, void *buf,
			    u32 buflen, unsigned int timeout_ms)
{
	struct iosm_hbi *hbi = ipc_imem->hbi;
	struct iosm_hbi_pipe *pipe = &hbi->pipe[ring];
	struct iosm_hbi_td_entry *td;
	u32 idx, len, waited = 0;

	while (waited < timeout_ms) {
		idx = pipe->last_handled % pipe->depth;
		if (le32_to_cpu(hbi->cp->s_rptr[ring]) % pipe->depth != idx)
			break;
		msleep(IOSM_HBI_POLL_MS);
		waited += IOSM_HBI_POLL_MS;
	}
	if (waited >= timeout_ms)
		return -ETIMEDOUT;

	td = &pipe->tds[idx];
	len = le16_to_cpu(td->length);
	if (len > buflen)
		len = buflen;
	memcpy(buf, pipe->pages[idx], len);
	pipe->last_handled = (idx + 1) % pipe->depth;

	iosm_hbi_td_post(ipc_imem, ring);
	return len;
}

static int iosm_hbi_setup_pipe(struct iosm_imem *ipc_imem, u32 ring)
{
	struct iosm_hbi *hbi = ipc_imem->hbi;
	struct iosm_hbi_pipe *pipe = &hbi->pipe[ring];
	struct device *dev = &ipc_imem->pcie->pci->dev;
	size_t td_size = IOSM_HBI_TD_RING_SIZE * sizeof(*pipe->tds);
	int i, ret;

	pipe->depth = IOSM_HBI_TD_RING_SIZE;
	pipe->page_size = IOSM_HBI_TD_PAGE_SIZE;
	pipe->last_handled = 0;

	pipe->tds = dma_alloc_coherent(dev, td_size, &pipe->tds_phys,
				       GFP_KERNEL);
	if (!pipe->tds)
		return -ENOMEM;

	pipe->pages = kcalloc(pipe->depth, sizeof(*pipe->pages), GFP_KERNEL);
	pipe->pages_phys = kcalloc(pipe->depth, sizeof(*pipe->pages_phys),
				   GFP_KERNEL);
	if (!pipe->pages || !pipe->pages_phys) {
		ret = -ENOMEM;
		goto err_free;
	}

	for (i = 0; i < pipe->depth; i++) {
		pipe->pages[i] = dma_alloc_coherent(dev, pipe->page_size,
						    &pipe->pages_phys[i],
						    GFP_KERNEL);
		if (!pipe->pages[i]) {
			ret = -ENOMEM;
			goto err_pages;
		}
		pipe->tds[i].addr = cpu_to_le64(pipe->pages_phys[i]);
		pipe->tds[i].length = 0;
		pipe->tds[i].flags = 0;
		pipe->tds[i].unk = 0;
	}

	return 0;

err_pages:
	while (i--)
		dma_free_coherent(dev, pipe->page_size, pipe->pages[i],
				  pipe->pages_phys[i]);
	kfree(pipe->pages_phys);
	kfree(pipe->pages);
	pipe->pages = NULL;
	pipe->pages_phys = NULL;
err_free:
	dma_free_coherent(dev, td_size, pipe->tds, pipe->tds_phys);
	pipe->tds = NULL;
	return ret;
}

static void iosm_hbi_free_pipe(struct iosm_imem *ipc_imem, u32 ring)
{
	struct iosm_hbi_pipe *pipe = &ipc_imem->hbi->pipe[ring];
	struct device *dev = &ipc_imem->pcie->pci->dev;
	int i;

	if (!pipe->tds)
		return;

	for (i = 0; i < pipe->depth; i++) {
		if (pipe->pages && pipe->pages[i])
			dma_free_coherent(dev, pipe->page_size, pipe->pages[i],
					  pipe->pages_phys[i]);
	}
	kfree(pipe->pages_phys);
	kfree(pipe->pages);
	dma_free_coherent(dev, pipe->depth * sizeof(*pipe->tds), pipe->tds,
			  pipe->tds_phys);
	pipe->tds = NULL;
	pipe->pages = NULL;
	pipe->pages_phys = NULL;
}

int iosm_hbi_prepare_page(struct iosm_imem *ipc_imem)
{
	struct iosm_pcie *pcie = ipc_imem->pcie;
	struct device *dev = &pcie->pci->dev;
	struct iosm_hbi *hbi = ipc_imem->hbi;
	int ret;

	BUILD_BUG_ON(sizeof(struct iosm_hbi_cmd_entry) != 24);
	BUILD_BUG_ON(sizeof(struct iosm_hbi_td_entry) != 16);
	BUILD_BUG_ON(offsetof(struct iosm_hbi_control_page, c_ring) != 208);

	if (hbi)
		return 0;

	hbi = kzalloc(sizeof(*hbi), GFP_KERNEL);
	if (!hbi)
		return -ENOMEM;
	ipc_imem->hbi = hbi;

	hbi->cp = dma_alloc_coherent(dev, sizeof(*hbi->cp), &hbi->cp_phys,
				     GFP_KERNEL);
	if (!hbi->cp) {
		ret = -ENOMEM;
		goto err_hbi;
	}
	memset(hbi->cp, 0, sizeof(*hbi->cp));

	hbi->cp->ctl.status = hbi->cp_phys +
		offsetof(struct iosm_hbi_control_page, status);
	hbi->cp->ctl.s_wptr = hbi->cp_phys +
		offsetof(struct iosm_hbi_control_page, s_wptr);
	hbi->cp->ctl.s_rptr = hbi->cp_phys +
		offsetof(struct iosm_hbi_control_page, s_rptr);
	hbi->cp->ctl.c_wptr = hbi->cp_phys +
		offsetof(struct iosm_hbi_control_page, c_wptr);
	hbi->cp->ctl.c_rptr = hbi->cp_phys +
		offsetof(struct iosm_hbi_control_page, c_rptr);
	hbi->cp->ctl.c_ring = hbi->cp_phys +
		offsetof(struct iosm_hbi_control_page, c_ring);
	hbi->cp->ctl.c_ring_size = IOSM_HBI_CMD_RING_SIZE;

	ret = iosm_hbi_setup_pipe(ipc_imem, 0);
	if (ret)
		goto err_cp;
	ret = iosm_hbi_setup_pipe(ipc_imem, 1);
	if (ret)
		goto err_pipe0;

	return 0;

err_pipe0:
	iosm_hbi_free_pipe(ipc_imem, 0);
err_cp:
	dma_free_coherent(dev, sizeof(*hbi->cp), hbi->cp, hbi->cp_phys);
	hbi->cp = NULL;
err_hbi:
	kfree(hbi);
	ipc_imem->hbi = NULL;
	return ret;
}

void iosm_hbi_install_page(struct iosm_imem *ipc_imem)
{
	struct iosm_pcie *pcie = ipc_imem->pcie;
	struct iosm_hbi *hbi = ipc_imem->hbi;

	if (!hbi || !hbi->cp)
		return;

	/* Switch the PSI from the IOSM context info to the HBI page.  This is
	 * done only after the secure close has been consumed: writing this
	 * register earlier makes the PSI stop servicing channel 7 and the
	 * close itself is never read.
	 */
	iowrite32(lower_32_bits(hbi->cp_phys),
		  pcie->scratchpad + IOSM_HBI_BAR2_CONTROL);
	iowrite32(upper_32_bits(hbi->cp_phys),
		  pcie->scratchpad + IOSM_HBI_BAR2_CONTROLH);
	hbi->installed = true;
	dev_info(ipc_imem->dev, "HBI: page %pad installed\n", &hbi->cp_phys);
}

int iosm_hbi_build_page(struct iosm_imem *ipc_imem, bool init_mode)
{
	struct iosm_pcie *pcie = ipc_imem->pcie;
	struct iosm_hbi *hbi;
	int ret;

	ret = iosm_hbi_prepare_page(ipc_imem);
	if (ret)
		return ret;

	hbi = ipc_imem->hbi;
	if (!hbi->installed)
		iosm_hbi_install_page(ipc_imem);

	if (!init_mode)
		return 0;

	iowrite32(1, pcie->ipc_regs + IOSM_HBI_BAR0_MODE);
	ret = iosm_hbi_wait_mode_nonzero(pcie, IOSM_HBI_TIMEOUT_MS);
	if (ret) {
		dev_err(ipc_imem->dev,
			"HBI: mode 1 timeout (BAR2 mode %#x)\n",
			ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE));
		return ret;
	}

	if (hbi_window_page) {
		u64 base = hbi->cp_phys;
		u64 end = hbi->cp_phys + sizeof(*hbi->cp) - 1;

		iowrite32(lower_32_bits(base),
			  pcie->scratchpad + IOSM_HBI_BAR2_WIN_BASE);
		iowrite32(upper_32_bits(base),
			  pcie->scratchpad + IOSM_HBI_BAR2_WIN_BASE + 4);
		iowrite32(lower_32_bits(end),
			  pcie->scratchpad + IOSM_HBI_BAR2_WIN_END);
		iowrite32(upper_32_bits(end),
			  pcie->scratchpad + IOSM_HBI_BAR2_WIN_END + 4);
	} else {
		iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_BASE);
		iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_BASE + 4);
		iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_END);
		iowrite32(0, pcie->scratchpad + IOSM_HBI_BAR2_WIN_END + 4);
	}

	iowrite32(2, pcie->ipc_regs + IOSM_HBI_BAR0_MODE);
	ret = iosm_hbi_wait_mode(pcie, 2, IOSM_HBI_TIMEOUT_MS);
	if (ret) {
		dev_err(ipc_imem->dev,
			"HBI: mode 2 timeout (BAR2 mode %#x)\n",
			ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE));
		return ret;
	}

	dev_info(ipc_imem->dev,
		 "HBI: control page %pad mode %#x stage %#x\n",
		 &hbi->cp_phys,
		 ioread32(pcie->scratchpad + IOSM_HBI_BAR2_MODE),
		 hbi->cp->status.code);

	return 0;
}

int iosm_hbi_start_rings(struct iosm_imem *ipc_imem)
{
	struct iosm_hbi *hbi = ipc_imem->hbi;
	int ret0, ret1;

	if (!hbi || !hbi->cp)
		return -ENODEV;
	if (hbi->rings_started)
		return 0;

	/* Open the two boot TD rings.  A timeout here is not fatal for the
	 * early test: the caller logs it and falls back to the IOSM path.
	 */
	ret0 = iosm_hbi_cmd(ipc_imem, IOSM_HBI_CMD_OPEN, 0,
			    IOSM_HBI_TD_RING_SIZE,
			    hbi->pipe[0].tds_phys, 0x60);
	dev_info(ipc_imem->dev, "HBI: open ring 0 ret %d\n", ret0);

	ret1 = 0;
	if (!ret0) {
		ret1 = iosm_hbi_cmd(ipc_imem, IOSM_HBI_CMD_OPEN, 1,
				    IOSM_HBI_TD_RING_SIZE,
				    hbi->pipe[1].tds_phys, 0x60);
		dev_info(ipc_imem->dev, "HBI: open ring 1 ret %d\n", ret1);
	}

	if (!ret0 && !ret1) {
		int i;

		/* Wakeup is advisory; the TD rings are already usable. */
		dev_info(ipc_imem->dev, "HBI: wakeup ret %d\n",
			 iosm_hbi_cmd(ipc_imem, IOSM_HBI_CMD_WAKEUP, 0, 1,
				      0, 0));

		/* Prime the downlink ring, keeping one slot free. */
		for (i = 0; i < IOSM_HBI_TD_RING_SIZE - 1; i++)
			iosm_hbi_td_post(ipc_imem, 1);

		hbi->rings_started = true;
		hbi->active = true;
	}

	return ret0 ? ret0 : ret1;
}

int iosm_hbi_early_test(struct iosm_imem *ipc_imem)
{
	u8 cmd[8] = { 0x00, 0x00, 0x00, 0x00, 0xEE, 0x00, 0xEE, 0x00 };
	u8 rsp[128];
	int ret, n;

	dev_info(ipc_imem->dev,
		 "HBI early: page status %#x bar2 mode %#x\n",
		 ipc_imem->hbi->cp->status.code,
		 ioread32(ipc_imem->pcie->scratchpad + IOSM_HBI_BAR2_MODE));

	ret = iosm_hbi_start_rings(ipc_imem);
	dev_info(ipc_imem->dev, "HBI early: start rings ret %d\n", ret);
	if (ret)
		return ret;

	ret = iosm_hbi_td_send(ipc_imem, 0, cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	n = iosm_hbi_td_recv(ipc_imem, 1, rsp, sizeof(rsp), 1500);
	dev_info(ipc_imem->dev, "HBI early: 0xEE response len %d: %*phN\n",
		 n, n > 0 ? n : 0, rsp);
	if (n >= 0x48 && rsp[0] == 0xC1 && rsp[1] == 0x0E)
		dev_info(ipc_imem->dev,
			 "HBI early: serial %*phN nonce %*phN\n",
			 12, rsp + 0x08, 20, rsp + 0x14);
	return n < 0 ? n : 0;
}

int iosm_hbi_boot_ebl(struct iosm_imem *ipc_imem,
		      const struct firmware *ebl)
{
	u8 cmd[8] = { 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00 };
	u8 lenbuf[4];
	u8 ack[8];
	u8 xor = 0;
	u32 off, chunk;
	bool irq_disabled = false;
	int ret, n;

	if (!ipc_imem->hbi) {
		/* The old IOSM handler must not interpret the HBI page as its
		 * context-info structure.  The boot rings are polled.
		 */
		if (ipc_imem->pcie->pci->irq > 0) {
			disable_irq(ipc_imem->pcie->pci->irq);
			irq_disabled = true;
		}
		ret = iosm_hbi_build_page(ipc_imem, false);
		if (ret) {
			if (irq_disabled)
				enable_irq(ipc_imem->pcie->pci->irq);
			return ret;
		}
		ipc_imem->hbi->irq_disabled = irq_disabled;
	}

	/* Arm the page after the PSI has left secure mode. */
	ret = iosm_hbi_build_page(ipc_imem, true);
	if (ret) {
		dev_err(ipc_imem->dev, "HBI: page arm ret %d\n", ret);
		return ret;
	}

	if (!ipc_imem->hbi->rings_started) {
		ret = iosm_hbi_start_rings(ipc_imem);
		if (ret) {
			dev_err(ipc_imem->dev, "HBI: boot rings not started\n");
			return ret;
		}
	}

	ret = iosm_hbi_td_send(ipc_imem, 0, cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	n = iosm_hbi_td_recv(ipc_imem, 1, ack, sizeof(ack), 1500);
	dev_info(ipc_imem->dev, "HBI: cmd ack len %d %*phN\n", n,
		 n > 0 ? n : 0, ack);
	if (n < 2 || ack[0] != 0xAA || ack[1] != 0x00) {
		dev_err(ipc_imem->dev, "HBI: no 0xAA00 ack\n");
		return -EIO;
	}

	lenbuf[0] = ebl->size & 0xff;
	lenbuf[1] = (ebl->size >> 8) & 0xff;
	lenbuf[2] = (ebl->size >> 16) & 0xff;
	lenbuf[3] = (ebl->size >> 24) & 0xff;
	ret = iosm_hbi_td_send(ipc_imem, 0, lenbuf, sizeof(lenbuf));
	if (ret < 0)
		return ret;

	n = iosm_hbi_td_recv(ipc_imem, 1, ack, sizeof(ack), 1500);
	dev_info(ipc_imem->dev, "HBI: length ack len %d %*phN\n", n,
		 n > 0 ? n : 0, ack);
	if (n < 2 || ack[0] != 0xCC || ack[1] != 0xCC) {
		dev_err(ipc_imem->dev, "HBI: no 0xCCCC ack\n");
		return -EIO;
	}

	for (off = 0; off < ebl->size; off += chunk) {
		chunk = min_t(u32, IOSM_HBI_TD_PAGE_SIZE, ebl->size - off);
		ret = iosm_hbi_td_send(ipc_imem, 0, ebl->data + off, chunk);
		if (ret < 0)
			return ret;
		dev_info(ipc_imem->dev,
			 "HBI: image chunk %u/%zu sent\n",
			 off + chunk, ebl->size);
	}

	for (off = 0; off < ebl->size; off++)
		xor ^= ebl->data[off];

	ret = iosm_hbi_td_send(ipc_imem, 0, &xor, 1);
	if (ret < 0)
		return ret;

	n = iosm_hbi_td_recv(ipc_imem, 1, ack, sizeof(ack), 3000);
	dev_info(ipc_imem->dev, "HBI: download ack len %d %*phN\n", n,
		 n > 0 ? n : 0, ack);
	if (n < 2 || ack[1] != 0xA5) {
		dev_err(ipc_imem->dev, "HBI: no 0xA5 download ack\n");
		return -EIO;
	}

	dev_info(ipc_imem->dev, "HBI: EBL image accepted, stage %#x\n",
		 ioread32(ipc_imem->pcie->scratchpad + IOSM_HBI_BAR2_MODE));

	{
		u8 sbuf[128];
		int sn = iosm_hbi_td_recv(ipc_imem, 1, sbuf, sizeof(sbuf), 3000);

		dev_info(ipc_imem->dev,
			 "HBI: EBL start packet ret %d len %d: %*phN\n",
			 sn, sn, sn > 0 ? sn : 0, sbuf);
	}
	return 0;
}

void iosm_hbi_deinit(struct iosm_imem *ipc_imem)
{
	struct iosm_hbi *hbi = ipc_imem->hbi;
	struct iosm_pcie *pcie = ipc_imem->pcie;

	if (!hbi)
		return;

	iosm_hbi_free_pipe(ipc_imem, 1);
	iosm_hbi_free_pipe(ipc_imem, 0);

	iosm_hbi_restore_context(ipc_imem);
	if (hbi->cp)
		dma_free_coherent(&pcie->pci->dev, sizeof(*hbi->cp), hbi->cp,
				  hbi->cp_phys);
	if (hbi->irq_disabled && pcie->pci->irq > 0)
		enable_irq(pcie->pci->irq);
	kfree(hbi);
	ipc_imem->hbi = NULL;
}

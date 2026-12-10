/* SPDX-License-Identifier: GPL-2.0-only
 *
 * Apple/HBI boot ring support for the iPhone XMM7360.
 *
 * The PSI secure-mode exchange uses the IOSM context-info layout.  After the
 * 0x0EC1 close the PSI expects the older Apple/HBI control page instead:
 * one command ring, sixteen TD rings, and a 128-entry ring size.  The layout
 * below is the same one used by the public xmm7360-pci driver; the BAR2
 * registers are the same (BAR2_CONTROL is word index 0x19, i.e. byte 0x64).
 */

#ifndef _IOSM_IPC_HBI_H
#define _IOSM_IPC_HBI_H

#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/types.h>

#include "iosm_ipc_imem.h"

#define IOSM_HBI_CMD_RING_SIZE		128
#define IOSM_HBI_TD_RING_SIZE		128
#define IOSM_HBI_TD_PAGE_SIZE		16384
#define IOSM_HBI_MAX_PIPES		16

/* BAR2 register byte offsets (the public driver uses u32 indices). */
#define IOSM_HBI_BAR2_MODE		0x60
#define IOSM_HBI_BAR2_CONTROL		0x64
#define IOSM_HBI_BAR2_CONTROLH		0x68
#define IOSM_HBI_BAR2_WIN_BASE		0x6c
#define IOSM_HBI_BAR2_WIN_END		0x74

/* BAR0 register byte offsets. */
#define IOSM_HBI_BAR0_DOORBELL		0x10
#define IOSM_HBI_BAR0_MODE		0x30
#define IOSM_HBI_BAR0_WAKEUP		0x50

#define IOSM_HBI_DOORBELL_TD		0
#define IOSM_HBI_DOORBELL_CMD		1

#define IOSM_HBI_CMD_OPEN		1
#define IOSM_HBI_CMD_CLOSE		2
#define IOSM_HBI_CMD_FLUSH		3
#define IOSM_HBI_CMD_WAKEUP		4
#define IOSM_HBI_CMD_FLAG_READY		2

struct iosm_hbi_cmd_entry {
	dma_addr_t ptr;
	u16 len;
	u8 parm;
	u8 cmd;
	u32 extra;
	u32 unk;
	u32 flags;
};

struct iosm_hbi_td_entry {
	dma_addr_t addr;
	u16 length;
	u16 flags;
	u32 unk;
};

struct iosm_hbi_status {
	u32 code;
	u32 mode;
	u32 asleep;
	u32 pad;
};

struct iosm_hbi_control {
	dma_addr_t status;
	dma_addr_t s_wptr;
	dma_addr_t s_rptr;
	dma_addr_t c_wptr;
	dma_addr_t c_rptr;
	dma_addr_t c_ring;
	u16 c_ring_size;
	u16 unk;
};

struct iosm_hbi_control_page {
	struct iosm_hbi_control ctl;
	struct iosm_hbi_status status;
	u32 s_wptr[IOSM_HBI_MAX_PIPES];
	u32 s_rptr[IOSM_HBI_MAX_PIPES];
	u32 c_wptr;
	u32 c_rptr;
	struct iosm_hbi_cmd_entry c_ring[IOSM_HBI_CMD_RING_SIZE];
};

struct iosm_hbi_pipe {
	struct iosm_hbi_td_entry *tds;
	dma_addr_t tds_phys;
	void **pages;
	dma_addr_t *pages_phys;
	u32 depth;
	u32 page_size;
	u32 last_handled;
};

struct iosm_hbi {
	struct iosm_hbi_control_page *cp;
	dma_addr_t cp_phys;
	struct iosm_hbi_pipe pipe[2];
	bool active;
	bool rings_started;
	bool irq_disabled;
	bool installed;
};

int iosm_hbi_prepare_page(struct iosm_imem *ipc_imem);
void iosm_hbi_install_page(struct iosm_imem *ipc_imem);
int iosm_hbi_build_page(struct iosm_imem *ipc_imem, bool init_mode);
int iosm_hbi_start_rings(struct iosm_imem *ipc_imem);
int iosm_hbi_early_test(struct iosm_imem *ipc_imem);
int iosm_hbi_boot_ebl(struct iosm_imem *ipc_imem,
		      const struct firmware *ebl);
void iosm_hbi_deinit(struct iosm_imem *ipc_imem);

#endif /* _IOSM_IPC_HBI_H */

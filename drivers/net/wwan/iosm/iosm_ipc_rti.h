/* SPDX-License-Identifier: GPL-2.0-only
 *
 * Apple RTI boot-page support for the iPhone XMM7360.
 *
 * After the PSI secure close the baseband expects Apple's RTI control page,
 * not the Intel HBI page: a 128-entry message ring followed by a 0x150-byte
 * control page, with the boot-pipe TD rings described by 24-byte messages.
 */

#ifndef _IOSM_IPC_RTI_H
#define _IOSM_IPC_RTI_H

#include <linux/firmware.h>

#include "iosm_ipc_imem.h"

int iosm_rti_boot_ebl(struct iosm_imem *ipc_imem,
		      const struct firmware *ebl);
int iosm_rti_preclose_test(struct iosm_imem *ipc_imem);
void iosm_rti_deinit(struct iosm_imem *ipc_imem);

#endif /* _IOSM_IPC_RTI_H */

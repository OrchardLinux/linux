// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020-2021 Intel Corporation.
 */

#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/wwan.h>

#include "iosm_ipc_hbi.h"
#include "iosm_ipc_imem.h"
#include "iosm_ipc_trace.h"
#include "iosm_ipc_debugfs.h"

static ssize_t ipc_hbi_write(struct file *filp, const char __user *buffer,
			     size_t count, loff_t *ppos)
{
	struct iosm_imem *ipc_imem = filp->private_data;
	const struct firmware *ebl;
	int ret;

	ret = request_firmware(&ebl, "intel/xmm7360/ebl.img", ipc_imem->dev);
	if (ret)
		return ret;

	ret = iosm_hbi_boot_ebl(ipc_imem, ebl);
	release_firmware(ebl);
	return ret ? ret : count;
}

static const struct file_operations ipc_hbi_fops = {
	.open = simple_open,
	.write = ipc_hbi_write,
	.llseek = noop_llseek,
};

void ipc_debugfs_init(struct iosm_imem *ipc_imem)
{
	ipc_imem->debugfs_wwan_dir = wwan_get_debugfs_dir(ipc_imem->dev);

	ipc_imem->debugfs_dir = debugfs_create_dir(KBUILD_MODNAME,
						   ipc_imem->debugfs_wwan_dir);

	debugfs_create_file("hbi_ebl", 0200, ipc_imem->debugfs_dir, ipc_imem,
			    &ipc_hbi_fops);

	ipc_imem->trace = ipc_trace_init(ipc_imem);
	if (!ipc_imem->trace)
		dev_warn(ipc_imem->dev, "trace channel init failed");
}

void ipc_debugfs_deinit(struct iosm_imem *ipc_imem)
{
	ipc_trace_deinit(ipc_imem->trace);
	debugfs_remove_recursive(ipc_imem->debugfs_dir);
	wwan_put_debugfs_dir(ipc_imem->debugfs_wwan_dir);
}

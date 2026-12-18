/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MTD_APPLE_PPN_H
#define _LINUX_MTD_APPLE_PPN_H

#include <linux/types.h>

struct device;
struct apple_ppn_access;

#define APPLE_PPN_PAGE_SIZE 16384
#define APPLE_PPN_OOB_SIZE 64

/* One normal-view page of a read_pages call, and its result as read_page gives it. */
struct apple_ppn_read {
	unsigned int bus, cau, block, page;
	u8 *data, *oob;
	u8 status;
	int ret;
};

/* All buffers have canonical data/OOB layout, including context reads. */
struct apple_ppn_ops {
	/* Success means the complete page and metadata passed exact readback. */
	int (*program_page)(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page,
			    const u8 *data, const u8 *oob);
	int (*read_page)(void *priv, unsigned int bus, unsigned int cau,
			 unsigned int block, unsigned int page, bool context,
			 u8 *data, u8 *oob, u8 *status);
	/* Optional. Read each of @reads as read_page reads a normal page, into
	 * its own buffers, with its own status and return value (ret). Pages
	 * on different buses may be read at the same time; the pages of one
	 * bus are read in their order. After a page fails, pages not yet
	 * started are not read and end with -ECANCELED.
	 */
	void (*read_pages)(void *priv, struct apple_ppn_read *reads, unsigned int n);
	/* Optional. Caller owns the complete physical erase extent in all views.
	 * Success means one normal-view CAU/block was erased and every byte
	 * of data and OOB read back blank. On failure the extent may have
	 * changed and must not be returned to the allocator.
	 */
	int (*erase_block)(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block);
};

struct apple_ppn {
	struct device *dev;
	const struct apple_ppn_ops *ops;
	void *priv;
	u16 buses;
	u16 caus;
	u16 blocks;
	u16 pages;
	/* Data and OOB bytes per page; 0 means 16384 and 64 (the P105 layouts). */
	u16 page_size;
	u16 oob_size;
	/* read_page may run for one bus while another thread reads another
	 * bus: the provider keeps each bus to one operation by itself.
	 */
	bool parallel_buses;
	/* Shared by all raw writers on media also exposed through SFTL. */
	struct apple_ppn_access *access;
};

#endif

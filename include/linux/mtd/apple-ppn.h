/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MTD_APPLE_PPN_H
#define _LINUX_MTD_APPLE_PPN_H

#include <linux/types.h>

struct device;
struct page;
struct apple_ppn_access;

#define APPLE_PPN_PAGE_SIZE 16384
#define APPLE_PPN_OOB_SIZE 64

/* N42 FIL has 128 records per bus, with independent commands on two buses. */
#define APPLE_PPN_READ_MAX_PER_BUS 128

struct apple_ppn_read {
	unsigned int bus, cau, block, page;
	u8 *data, *oob;
	struct page *target[4]; /* optional direct 4 KiB destinations */
	u8 status;	/* raw PPN status, including refresh, retirement and clean */
	int ret;
};

/* One page of a program_pages call. ret is set by the provider. */
struct apple_ppn_program {
	unsigned int bus, cau, block, page;
	const u8 *data, *oob;
	int ret;
};

/* All buffers have canonical data/OOB layout, including context reads. */
struct apple_ppn_ops {
	/* Success means the complete page and metadata passed exact readback,
	 * or, while status_only() is true, that the package reported the
	 * program good (as iOS's PPNVFL judges it).
	 */
	int (*program_page)(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block, unsigned int page,
			    const u8 *data, const u8 *oob);
	int (*read_page)(void *priv, unsigned int bus, unsigned int cau,
			 unsigned int block, unsigned int page, bool context,
			 u8 *data, u8 *oob, u8 *status);
	/* Optional normal-view reads, grouped by ascending bus. Each data
	 * buffer is a separate DMA-mappable full page. Zero means transport
	 * completed; inspect ret and status for every row. -EOPNOTSUPP
	 * means no command ran and the caller can use the single-page path.
	 */
	/* Optional live capability check for providers with a runtime switch. */
	bool (*read_pages_enabled)(void *priv);
	int (*read_pages)(void *priv, struct apple_ppn_read *pages, unsigned int n);
	/* N42 direct read. After submit, the issuing thread can scatter a
	 * previous, completed command while this command owns its DMA pages.
	 */
	int (*read_pages_overlap)(void *priv, struct apple_ppn_read *pages, unsigned int n,
				  void (*scatter)(void *), void *ctx);
	/* Normal-view scan with canonical single-page status/error semantics. */
	int (*read_scan_pages)(void *priv, struct apple_ppn_read *pages, unsigned int n);
	/* Optional. Caller owns the complete physical erase extent in all views.
	 * Success means one normal-view CAU/block was erased and every byte
	 * of data and OOB read back blank. On failure the extent may have
	 * changed and must not be returned to the allocator.
	 */
	int (*erase_block)(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block);
	/* Optional N42 normal-view erase, serial per bus and parallel across buses. */
	int (*erase_lanes)(void *priv, unsigned int block, u16 lanes, unsigned long deadline);
	/* Optional, read at every use. True: program and erase are judged by
	 * the package's status alone, with no read-back (the provider's
	 * verify switch is off). The caller then also skips its own blank
	 * check after an erase. NULL: false.
	 */
	bool (*status_only)(void *priv);
	/* Optional. @n pages, each programmed as program_page would, with
	 * the same meaning of success. Pages on one bus go in array order;
	 * the buses may run at the same time. Every page's ret is set; after a
	 * failure on a bus its later pages are not attempted (-ECANCELED).
	 * Returns 0, or the error of the first failed page in array order.
	 */
	/* As program_pages, with an optional CPU-only preparation callback
	 * between hardware submit and wait. It can be omitted on fallback.
	 */
	int (*program_pages_prepare)(void *priv, struct apple_ppn_program *pages,
				     unsigned int n, void (*prepare)(void *), void *ctx);
	int (*program_pages)(void *priv, struct apple_ppn_program *pages,
			     unsigned int n);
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
	/* Shared by all raw writers on media also exposed through SFTL. */
	struct apple_ppn_access *access;
};

#endif

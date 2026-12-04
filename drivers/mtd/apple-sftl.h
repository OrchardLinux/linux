/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SFTL_H
#define _APPLE_SFTL_H

#include <linux/types.h>
#include <linux/mtd/apple-ppn.h>

#include "apple-sftl-reclaim.h"
#include "apple-sftl-vfl.h"

struct apple_sftl;
struct mutex;

enum apple_sftl_retired_phase {
	APPLE_SFTL_PREPARE_RETIRED,
	APPLE_SFTL_FINISH_RETIRED,
};

/*
 * The native policy completes a planned accounting image in memory. The
 * core owns all I/O, verification and retirement of the old generation.
 * A compact-format backend can provide its own atomic reserve/install pair.
 * install returns independently read, caller-owned bytes. On an ambiguous
 * mutation the writer stops until a fresh recovery.
 */
struct apple_sftl_checkpoint_ops {
	/* Alongside reserve and read_native_stats this stages a new native
	 * context group. The old active site is discovered from durable pages.
	 */
	apple_sftl_prepare_accounting prepare_native;
	/* Read the live native statistics after the base page has committed.
	 * ID 255 is 88 bytes and ID 254 is 464. Return bytes copied or errno.
	 */
	int (*read_native_stats)(void *priv, u32 id, u8 *data, size_t bytes);
	/* Reconcile the observed releases with the policy's runtime state
	 * before the donor can be reused. The image is borrowed for this call.
	 */
	int (*finish_native)(void *priv, const struct apple_sftl_checkpoint *runtime,
			     u32 old_context, u32 unused_context, u32 donor);
	/* Direct reuse of an already dirty-free native donor. PREPARE verifies
	 * current ownership without changing media. FINISH reconciles the
	 * verified erase and wear in the runtime ledger before the first write.
	 */
	int (*account_retired)(void *priv, u32 block, u16 old_wear, u16 new_wear,
			       enum apple_sftl_retired_phase phase);
	/* Pure reservation proposal. On native media return two fresh sites
	 * from the runtime allocation policy, or an error before any mutation.
	 */
	int (*reserve)(void *priv, u32 *blocks, u32 *nr_blocks);
	int (*install)(void *priv, const struct apple_sftl_checkpoint *image,
		       struct apple_sftl_checkpoint **readback);
};

void apple_sftl_set_checkpoint_ops(struct apple_sftl *sftl,
				   const struct apple_sftl_checkpoint_ops *ops, void *priv);

struct apple_sftl_info {
	bool n42_install;
	bool read_only;
	bool tolerated;		/* diag_journal loaded past an anomaly: no checkpoint */
	u32 logical_pages;
	u32 disk_pages;
	u32 nr_runs;
	u64 checkpoint_sequence;
	u64 sequence;
	u64 journal_sequence;
};

int apple_sftl_load_disk(struct apple_ppn *provider, struct apple_sftl **out);
void apple_sftl_start_gc(struct apple_sftl *sftl, struct mutex *disk_io_lock);
struct apple_sftl_btoc_audit {
	u32 listed, closed, flagged;
};

int apple_sftl_btoc_audit(struct apple_sftl *sftl, struct apple_sftl_btoc_audit *audit);
int apple_sftl_load(struct apple_ppn *provider, struct apple_sftl **out);
void apple_sftl_free(struct apple_sftl *sftl);
int apple_sftl_read(struct apple_sftl *sftl, u32 logical_page, u8 *data);
/* Scatter a completed 4 KiB chunk to request slot @index. NULL means zeros. */
typedef void (*apple_sftl_copy_chunk)(void *priv, unsigned int index, const u8 *data);
typedef struct page *(*apple_sftl_read_target)(void *priv, unsigned int index);
int apple_sftl_read_targets(struct apple_sftl *sftl, const u32 *logical, unsigned int count,
			    apple_sftl_copy_chunk copy, apple_sftl_read_target target, void *priv);
int apple_sftl_read_multi(struct apple_sftl *sftl, const u32 *logical, unsigned int count,
			  apple_sftl_copy_chunk copy, void *priv);
int apple_sftl_write(struct apple_sftl *sftl, u32 logical_page,
		     const u8 *data, unsigned int count);
#define APPLE_SFTL_WRITE_MAX 1024	/* 4 MiB of 4 KiB logical pages */
int apple_sftl_write_multi(struct apple_sftl *sftl, u32 logical_page,
			   const u8 *data, unsigned int count);
int apple_sftl_trim(struct apple_sftl *sftl, u32 logical_page, unsigned int count);
int apple_sftl_flush(struct apple_sftl *sftl);
void apple_sftl_set_write_fence(struct apple_sftl *sftl, u32 start, u32 end);
int apple_sftl_set_write_fences(struct apple_sftl *sftl, const u32 (*ranges)[2], u32 nr);
u32 apple_sftl_get_write_fences(struct apple_sftl *sftl, u32 (*ranges)[2]);
void apple_sftl_get_info(struct apple_sftl *sftl, struct apple_sftl_info *info);

struct apple_sftl_inspect {
	struct apple_sftl_vfl_source vfl_source;
	u16 buses, caus, lanes;
	u16 blocks, pages, subblocks;
	u16 vfl_pages, vfl_first, map_batch;
	u32 stride, disk_pages, lpages;
	u32 nr_equal, nr_torn;
	u32 append_block, append_position;
	u64 checkpoint_start;
	bool vfl_degraded, context_degraded, native_context;
	bool torn_in_place;	/* torn blocks are left as they are, never evacuated */
	u16 block_lanes[2088];
	u8 roles[2086];
	u8 block_flags[2086];
	u16 wear[2086];
	u32 context_blocks[16];
	u32 nr_context_blocks;
};

int apple_sftl_inspect(struct apple_sftl *sftl, size_t max_bytes,
		       struct apple_sftl_inspect *info,
		       struct apple_sftl_snapshot **snapshot_out);


#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || \
    IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
struct apple_sftl_checkpoint_report {
	u32 old_ctx;
	u32 new_ctx;
	u32 nr_records;
	u32 nr_pages;
	u32 nr_runs;
	u32 reconciled_closed;
	u32 reconciled_open;
	u64 old_ckpt_seq;
	u64 new_ckpt_seq;
	u64 seq_before;
	u64 seq_after;
};

int apple_sftl_pad_open_block(struct apple_sftl *sftl, u32 lba, u8 *page, u32 *pages);
int apple_sftl_write_checkpoint(struct apple_sftl *sftl,
				struct apple_sftl_checkpoint_report *report);
#endif

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || \
    IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
int apple_sftl_set_reuse_dirty(struct apple_sftl *sftl, bool enable);
#endif

#if IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
void apple_sftl_test_enable_writer(struct apple_sftl *sftl);
#endif

#endif

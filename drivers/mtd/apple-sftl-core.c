// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple VFL/SwissPPNFTL recovery for the measured 16 GB and 64 GB PPN layouts,
 * and append for the 64 GB layout.
 *
 * Format and replay rules are ported from Orchard's P105 Python reference
 * (ftl_map.py, ftl_load.py, ftl_log.py and ftl_append.py). It was checked
 * against native iOS logical reads. This code contains no captured firmware
 * or device data. Unsupported formats fail before a block device is created.
 */
#include <linux/bitops.h>
#include <linux/crc32.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/kthread.h>
#include <linux/sched/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/overflow.h>
#include <linux/rbtree.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl.h"
#include "apple-sftl-provider.h"
#include "apple-sftl-vfl.h"
#include "apple-sftl-reclaim.h"
#include "apple-sftl-account.h"

/* Array bounds: the largest supported package. */
#define SFTL_MAX_BLOCKS	2088U
#define SFTL_MAX_SUBBLOCKS 2086U
#define SFTL_MAX_LANES	16U
#define SFTL_MAX_VFL_PAGES 128U
#define SFTL_MAX_PROVIDER (SFTL_MAX_SUBBLOCKS * 8192U)
#define SFTL_UNMAPPED	U32_MAX
#define SFTL_SEQUENCE	GENMASK_ULL(47, 0)
#define SFTL_MAX_CONTEXTS 16U
#define SFTL_META	16U
#define SFTL_CHUNK	4096U
#define SFTL_PAD	0xffff0000U
#define SFTL_TRIM	0xffff0001U
/* cxtSaveSB serializes the role in byte zero of each 8-byte block entry. */
enum sftl_block_role {
	SFTL_CLEAN_FREE = 1,
	SFTL_ERASE_PENDING = 2,
	SFTL_CLOSED_DATA = 3,
	SFTL_OPEN_DATA = 4,
	SFTL_ABANDONED_DATA = 6,
	SFTL_CONTEXT = 7,
	SFTL_DIRTY_FREE = 9,
};

#define SFTL_FOOTER_CHUNKS 32U
#define SFTL_FAIL_MAX 8U	/* program failures per session before the writer stops */
#define SFTL_RETRY 1		/* the block was given up: offer the page again */
#define SFTL_CLAIM_TIMEOUT (500U * HZ)
#define SFTL_FOOTER_BYTES (SFTL_FOOTER_CHUNKS * SFTL_CHUNK)
#define SFTL_GC_MAP_BYTES (8U * 1024 * 1024) /* per map, on the measured 512 MiB P105 */

/*
 * One measured package and the storage format on it. A lane is one CAU of
 * one bus, lane = cau * 2 + bus. A superblock is the same physical block in
 * every lane that the VFL lists for the FTL; its addresses step through the
 * lanes in order, four logical pages per physical page.
 */
struct sftl_geometry {
	bool n42_install;	/* N42 16 GB installation layout */
	u16 buses, caus, lanes;
	u16 blocks;		/* physical blocks per CAU */
	u16 pages;		/* MLC pages per block */
	u16 subblocks;		/* FTL superblocks, VFL header +12 and +14 */
	u16 vfl_pages;		/* SLC pages in one VFL bank member */
	u16 vfl_first;		/* lowest physical block of a VFL member */
	u16 bootstrap[2];	/* blocks whose page zero can seed the member list */
	u16 nr_bootstrap;
	u16 map_batch;		/* native map records are a multiple of this */
	u8 opaque_records;	/* native non-map records in a context generation */
	u8 context_names;	/* context sites named in a native base record */
	u8 footer_max;		/* maximum BTOC footer width in 4 KiB chunks */
	u32 disk_pages;		/* logical pages exported as the disk */
	u32 lpages;		/* logical pages including the hidden tail */
	bool writer;		/* append, reclamation and checkpoints are modelled */
	bool summary_sequences;	/* a summary may consume one sequence per chunk */
	bool degrade_remnants;	/* a context block with an unknown base only blocks writes */
	bool hidden_tail_type2;	/* iOS 9 writes the hidden tail as type 2, flag 1 */
	u8 lpp;			/* 4 KiB logical pages per physical page: 4 (16 KiB), 2 (8 KiB) */
	bool reused_names;	/* a named older context block may hold newer user data */
	bool moved_epochs;	/* GC-moved (flag 1) data after a checkpoint keeps its user epoch */
	bool older_epoch_subtype1;	/* type 1, flag 1 after the checkpoint may keep an
					 * older user epoch. 16 GB only until confirmed on
					 * the device: it is read-only, while a 64 GB
					 * checkpoint would persist a wrong acceptance.
					 */
	bool equal_sequences;	/* replay a record that repeats the previous sequence */
	/*
	 * A torn page iOS left in an open block stays where it is: 12H321's
	 * replay (s_cxt_replay_streams, 0x80dcf8c8) keeps the records before
	 * it, types the block 6 (never appended to) and moves nothing; the
	 * block is reclaimed once it holds no valid page (0x80dd65e4).
	 */
	bool torn_in_place;
	/*
	 * A block the selected table saves as context may hold user data:
	 * 12H321 types superblocks from their own pages (0x80dd010c), erases
	 * stale context sites at boot and reuses them for data.
	 */
	bool stale_context_role;
	/*
	 * Replay the journal as 12H321 does (sftl_journal_ios): blocks in
	 * order of their first sequence, four streams merged by sequence,
	 * gaps accepted, record validity from type and LBA alone.
	 */
	bool ios_replay;
};

/* 64 GB Hynix PPN with 13G36 (iOS 9.3.5) on the media. */
static const struct sftl_geometry sftl_64gb = {
	.buses = 2, .caus = 8, .lanes = 16, .blocks = 2088, .pages = 128,
	.subblocks = 2086, .vfl_pages = 64, .vfl_first = 2056,
	.bootstrap = { 2087 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_NATIVE_MAP_BATCH,
	.opaque_records = APPLE_SFTL_ACCOUNT_RECORDS,
	.context_names = 2, .footer_max = 32,
	.disk_pages = 15625000, .lpages = 15625016, .writer = true, .lpp = 4,
};

/*
 * 16 GB Hynix PPN with 12H321 (iOS 8.4.1) on the media, as Cascadia
 * measured it: two CAUs per bus, 1064 blocks of 256 pages, banks in the
 * order (bus 0, cau 0), (bus 1, cau 0), (bus 0, cau 1), (bus 1, cau 1),
 * 1055 superblocks of 4096 slots, the VFL in blocks 1062 and 1063 of every
 * bank, 3906250 exported and 16 hidden logical pages. A context has at
 * least 32 range records, rounded up to a multiple of 16, and a summary of
 * 4 or 8 chunks may count its own chunks in its sequence span.
 */
static const struct sftl_geometry sftl_16gb = {
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 1064, .pages = 256,
	.subblocks = 1055, .vfl_pages = 128, .vfl_first = 1062,
	.bootstrap = { 1063, 1062 }, .nr_bootstrap = 2,
	.map_batch = APPLE_SFTL_16GB_MAP_BATCH,
	.opaque_records = APPLE_SFTL_16GB_ACCOUNT_RECORDS,
	.context_names = 1, .footer_max = 16,
	.disk_pages = 3906250, .lpages = 3906266, .summary_sequences = true,
	.degrade_remnants = true, .hidden_tail_type2 = true, .lpp = 4,
	.older_epoch_subtype1 = true,
};

/*
 * 32 GB Hynix PPN 1.6 with 13G37 (iOS 9.3.6) on the media, an iPad3,3, as
 * measured read-only on 2026-12-02: four packages of two CAUs, eight lanes
 * (lane = bus + 2 * (2 * CE + CAU)), 2048 blocks of 256 pages of 8 KiB, so two
 * logical pages per physical page. 2032 superblocks; the VFL in block 2041 of
 * every lane (group 0 lanes 0-3, group 1 lanes 4-7); the native context
 * sections round to whole 2-record pages; 64-record map batches; 7812500
 * exported and 16 hidden logical pages; footers of 2-10 chunks. iOS names the
 * previous context block after a checkpoint and may already have reused it for
 * user data. Its garbage collector also moves user data after a checkpoint
 * (kind 1, flag 1) and the moved pages keep their original user epoch, as a
 * relocation does: seen on 2026-12-02 after a 2.8 GB write (block 1747, epoch
 * 0x15ec at sequence 0x18bc7362). Reads only: no writer, reclamation or VFL
 * rotation.
 */
static const struct sftl_geometry sftl_32gb = {
	.buses = 2, .caus = 4, .lanes = 8, .blocks = 2048, .pages = 256,
	.subblocks = 2032, .vfl_pages = 128, .vfl_first = 2032,
	.bootstrap = { 2041 }, .nr_bootstrap = 1,
	.map_batch = APPLE_SFTL_NATIVE_MAP_BATCH,
	.disk_pages = 7812500, .lpages = 7812516, .hidden_tail_type2 = true,
	.footer_max = 32, .degrade_remnants = true, .lpp = 2, .reused_names = true, .moved_epochs = true,
};

/*
 * iPhone 5 (N42) 16 GB SanDisk PPN, 12H321 on the media: 2 buses x 2 CAUs
 * (4 lanes), 1056 blocks of 256 MLC / 128 SLC pages, 1046 superblocks of
 * 4096 slots, 8-block BFN tail (1046..1053), VFL in blocks 1054..1055,
 * 3906250 exported + 16 hidden logical pages, 24 opaque context records
 * naming 1 context block, 45-TLV stats identical to 13G36, map batch 16
 * (min 32), BTOC footers 4/8/12/16 chunks. Writing requires the fenced N42 configuration.
 */
static const struct sftl_geometry sftl_16gb_n42 = {
	.n42_install = true,
	.lpp = 4,
	.buses = 2, .caus = 2, .lanes = 4, .blocks = 1056, .pages = 256,
	.subblocks = 1046, .vfl_pages = 128, .vfl_first = 1054,
	.bootstrap = { 1055, 1054 }, .nr_bootstrap = 2,
	.map_batch = APPLE_SFTL_16GB_MAP_BATCH,
	.opaque_records = APPLE_SFTL_16GB_ACCOUNT_RECORDS,
	.context_names = 1, .footer_max = 16,
	.disk_pages = 3906250, .lpages = 3906266,
	.writer = IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE),
	.summary_sequences = true,
	.equal_sequences = true,
	.torn_in_place = true, .stale_context_role = true, .ios_replay = true,
};

static const struct sftl_geometry *const sftl_geometries[] = {
	&sftl_64gb,
	&sftl_16gb,
	&sftl_32gb,
	&sftl_16gb_n42,
};

struct sftl_run {
	struct rb_node node;
	u32 start, end, provider;
};

/* stamp packs the native 48-bit sequence with its flags and record type. */
struct sftl_record {
	u64 stamp;
	u32 key, address;
};

struct sftl_records {
	struct sftl_record *items;
	u32 count, capacity;
};

#define SFTL_STRIPE_MAX 64	/* up to 32 program rows on each N42 bus */

#define SFTL_GC_BATCH 32U
#define SFTL_GC_TIMEOUT (15U * HZ)
#define SFTL_GC_SAVE_TIMEOUT (45U * HZ)
/* Explicit (shutdown, install) checkpoints per boot. Collection saves are
 * not counted: 12H321 collects for as long as a write needs space.
 */
#define SFTL_N42_SAVES 8U

/* Each reason has its own rate limit. Selection guards count once per block
 * per recovered state; media checks count failed attempts.
 */
#define SFTL_GC_REFUSAL(reason) \
	static ulong gc_refused_##reason; \
	module_param(gc_refused_##reason, ulong, 0444); \
	static inline int gc_refuse_##reason(u32 block, int err) \
	{ \
		gc_refused_##reason++; \
		pr_info_ratelimited("apple-sftl: gc refused " #reason " block=%u ret=%d\n", \
				    block, err); \
		return err; \
	}

SFTL_GC_REFUSAL(footer_header)
SFTL_GC_REFUSAL(footer_replica)
SFTL_GC_REFUSAL(footer_runs)
SFTL_GC_REFUSAL(record_kind)
SFTL_GC_REFUSAL(fallback)
SFTL_GC_REFUSAL(replay)
SFTL_GC_REFUSAL(lanes)
SFTL_GC_REFUSAL(quarantine)
SFTL_GC_REFUSAL(owner)
SFTL_GC_REFUSAL(vfl)
SFTL_GC_REFUSAL(wear)
SFTL_GC_REFUSAL(source_read)
SFTL_GC_REFUSAL(map)
SFTL_GC_REFUSAL(source_lba)
SFTL_GC_REFUSAL(landing)
SFTL_GC_REFUSAL(checkpoint)

static int sftl_gc_read_error(u32 block, int err)
{
	if (err == -ERANGE)
		return gc_refuse_lanes(block, err);
	if (err == -EBADMSG || err == -EOPNOTSUPP)
		return gc_refuse_source_read(block, err);
	return err;
}

enum sftl_media_kind {
	SFTL_MEDIA_NONE,
	SFTL_MEDIA_OPEN,
	SFTL_MEDIA_CLOSED,
	SFTL_MEDIA_DATA_FOOTER,	/* closed with a readable type-1 or type-2 head */
};

/* Media certification belongs to one cold scan and its selected generation. */
struct sftl_reclaim_pool {
	DECLARE_BITMAP(gc_pending, SFTL_MAX_SUBBLOCKS); /* pinned until verified save */
	DECLARE_BITMAP(gc_excluded, SFTL_MAX_SUBBLOCKS); /* selection guard already counted */
	DECLARE_BITMAP(gc_landings, SFTL_MAX_SUBBLOCKS); /* protected for the batch */
	DECLARE_BITMAP(gc_unsupported, SFTL_MAX_SUBBLOCKS); /* current donor state */
	u32 gc_site, gc_landing, gc_count; /* batch checkpoint and current copy destination */
	u64 oldest_base;
	/* Complete, exclusive one-site fallbacks, newest first. */
	u16 fallback_sites[SFTL_MAX_CONTEXTS];
	u16 nr_fallback_sites;
	/* Cold-scan evidence for the next checkpoint. Writes invalidate it. */
	u64 media_high[SFTL_MAX_SUBBLOCKS];
	u8 media_kind[SFTL_MAX_SUBBLOCKS];
	DECLARE_BITMAP(media_changed, SFTL_MAX_SUBBLOCKS);
	u16 lanes[SFTL_MAX_SUBBLOCKS];
	DECLARE_BITMAP(unchecked, SFTL_MAX_SUBBLOCKS); /* proposed lanes until media proof */
	u32 valid[SFTL_MAX_SUBBLOCKS];	/* mapped 4 KiB pages, including replay */
	DECLARE_BITMAP(runtime_data, SFTL_MAX_SUBBLOCKS); /* closed, data-only provenance */
	DECLARE_BITMAP(runtime_retired, SFTL_MAX_SUBBLOCKS);
	bool maps_complete;	/* selected and every retained fallback decoded */
	DECLARE_BITMAP(boot_retired, SFTL_MAX_SUBBLOCKS);
	DECLARE_BITMAP(saved_live, SFTL_MAX_SUBBLOCKS);
	u32 context_site;	/* zero until a suitable site is held */
	bool context_claimed, gc_claimed;
};

enum sftl_claim_owner {
	SFTL_CLAIM_DATA,
	SFTL_CLAIM_CONTEXT,
	SFTL_CLAIM_GC_CONTEXT,
	SFTL_CLAIM_LANDING,
};

/* On by default: without it an iPhone 5 install runs out of blank blocks (2026-11-30). */
static bool reclaim = true;
module_param(reclaim, bool, 0444);
MODULE_PARM_DESC(reclaim, "Reserve checkpoint space and reclaim certified N42 data blocks");

static ulong reclaim_runtime_retired, reclaim_runtime_claimed;
module_param(reclaim_runtime_retired, ulong, 0444);
module_param(reclaim_runtime_claimed, ulong, 0444);
MODULE_PARM_DESC(reclaim_runtime_retired, "Closed N42 data blocks retired during writes");
MODULE_PARM_DESC(reclaim_runtime_claimed, "Runtime-retired N42 blocks successfully erased for reuse");

static ulong gc_fallback_retired;
module_param(gc_fallback_retired, ulong, 0444);
MODULE_PARM_DESC(gc_fallback_retired, "Obsolete historical N42 context sites verified blank");

static ulong gc_victims, gc_pages_moved, gc_retired;
static ulong gc_unsupported_marked, gc_skipped_unsupported;
module_param(gc_unsupported_marked, ulong, 0444);
module_param(gc_skipped_unsupported, ulong, 0444);
MODULE_PARM_DESC(gc_unsupported_marked, "Donors marked after a block-specific collection failure");
MODULE_PARM_DESC(gc_skipped_unsupported, "Victim selections that skipped at least one marked donor");
module_param(gc_victims, ulong, 0444);
module_param(gc_pages_moved, ulong, 0444);
module_param(gc_retired, ulong, 0444);
MODULE_PARM_DESC(gc_victims, "N42 partial-block collection attempts");
MODULE_PARM_DESC(gc_pages_moved, "Live 4 KiB pages relocated and verified");
MODULE_PARM_DESC(gc_retired, "Collected donors released after checkpoint verification");

static ulong gc_saves;
module_param(gc_saves, ulong, 0444);
MODULE_PARM_DESC(gc_saves, "Verified collection checkpoints saved this boot");

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || \
    IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
/* Shared by cold reopens in this boot, under the save lock. */
static DEFINE_MUTEX(sftl_save_lock);
static unsigned int n42_saves;
#endif

#define SFTL_SCAN_DEPTH 32
struct sftl_scan_window {
	unsigned int count;
	struct apple_ppn_read rows[2 * SFTL_SCAN_DEPTH];
	u8 meta[2 * SFTL_SCAN_DEPTH][APPLE_PPN_OOB_SIZE];
};

struct sftl_next_stripe {
	u64 base;
	u32 first, count, rows;
	bool ready;
	u8 oob[SFTL_STRIPE_MAX][APPLE_PPN_OOB_SIZE];
};

struct apple_sftl {
	bool btoc_read_only;
	DECLARE_BITMAP(btoc_bad_first, SFTL_MAX_SUBBLOCKS);
	struct sftl_next_stripe *next_stripe;
	/* Separate windows for sparse block heads/tails and walks inside a block. */
	struct sftl_scan_window *window[2];
	struct task_struct *gc_task;
	struct mutex *disk_io_lock; /* excludes compound block/debugfs operations */
	wait_queue_head_t gc_wait;
	atomic_t gc_wake;
	unsigned long last_io;
	unsigned long load_deadline; /* bounded GC verification reload only */
	struct apple_ppn *ppn;
	const struct sftl_geometry *geo;
	struct apple_sftl_vfl_source vfl_source;
	bool vfl_degraded, context_degraded, native_context;
	u8 roles[SFTL_MAX_SUBBLOCKS], block_flags[SFTL_MAX_SUBBLOCKS];
	u16 wear[SFTL_MAX_SUBBLOCKS];
	struct rb_root runs;
	struct sftl_records context;
	struct apple_sftl_user_seq *closed_user_seq;
	u32 nr_runs;
	u16 lanes[SFTL_MAX_BLOCKS];
	DECLARE_BITMAP(reserved, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(vfl_reserved, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(unknown_lane_flags, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(checkpoint_used, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(old_closed, SFTL_MAX_BLOCKS);
	u64 checkpoint_start;
	u64 checkpoint_sequence, sequence, journal_sequence;
	DECLARE_BITMAP(candidates, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(fallback_occupied, SFTL_MAX_SUBBLOCKS);
	DECLARE_BITMAP(used, SFTL_MAX_BLOCKS);
	u32 next_candidate, append_block, append_position, append_capacity, spare;
	const struct apple_sftl_checkpoint_ops *checkpoint_ops;
	void *checkpoint_priv;
	u32 footer_runs;
	u64 append_base;
	bool append_has_trim;
	u8 *footer;
	bool writer_prepared, reuse_scan_pending, prune_requested;
	bool tolerated;
	u8 *page;
	u8 oob[APPLE_PPN_OOB_SIZE];
	u32 lpp, psize, osize;	/* from the geometry: chunks, data and OOB bytes per page */
	/* Blocks given up after a failed program in this session. Their live
	 * data moves to the append point; they are never programmed again.
	 */
	DECLARE_BITMAP(abandoned, SFTL_MAX_BLOCKS);
	/* Open blocks whose last programmed page did not read back at load.
	 * torn_after holds the sequence before each such page; its four
	 * sequences may be missing from the journal.
	 */
	DECLARE_BITMAP(torn, SFTL_MAX_BLOCKS);
	u64 torn_after[SFTL_FAIL_MAX];
	u32 nr_torn;
	u32 failures;
	bool evacuate;
	/* apple_sftl_read's copy of the last NAND page it read (read_cache):
	 * rcache_addr is its page-aligned provider address, U32_MAX when
	 * empty. A programmed page only changes through an erase, which
	 * empties it; so does a program at that address.
	 */
	u8 *rcache;
	/* Two disjoint banks of DMA bounce buffers for overlapped reads. */
	u8 *read_data[4 * APPLE_PPN_READ_MAX_PER_BUS];
	u8 rcache_oob[APPLE_PPN_OOB_SIZE];
	u32 rcache_addr;
	struct apple_ppn_program stripe_prog[SFTL_STRIPE_MAX];
	u8 stripe_oob[SFTL_STRIPE_MAX][APPLE_PPN_OOB_SIZE];
	u8 *stage, *move;	/* the page being appended, a page being moved */
	u8 stage_oob[APPLE_PPN_OOB_SIZE], move_oob[APPLE_PPN_OOB_SIZE];
	struct mutex lock; /* serializes reads and the shared page buffer */
	bool failed;
	u32 nr_equal;	/* journal records that repeated the previous sequence */
	bool write_fenced;
	u32 write_fence_start;
	u32 write_fence_end;
	/* Further allowed ranges (apple_sftl_set_write_fences), after the first. */
	u32 write_fence_more[3][2];
	u32 nr_write_fence_more;
#if IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
	bool test_writer;
#endif
	/*
	 * 12H321 blank dirty-free reuse (see sftl_reuse_blank_dirty): data and
	 * context sites come only from blocks erased here, never from the
	 * native clean pool. linux_erased marks them for the next save.
	 */
	struct sftl_reclaim_pool *pool;
	bool reuse_dirty;
	u32 reused;
	/* sftl_journal_ios: blocks whose first page did not read (12H321
	 * types them 2 or 9 unless their last page is a summary).
	 */
	DECLARE_BITMAP(head_unread, SFTL_MAX_BLOCKS);
	DECLARE_BITMAP(linux_erased, SFTL_MAX_SUBBLOCKS);
	/* Context sites a collection save retired and returned to the pool. */
	DECLARE_BITMAP(returned_sites, SFTL_MAX_SUBBLOCKS);
	DECLARE_BITMAP(fallback_live, SFTL_MAX_SUBBLOCKS);
};

static void sftl_set_role(struct apple_sftl *sftl, u32 block, u8 role)
{
	if (sftl->pool && sftl->roles[block] != role)
		__clear_bit(block, sftl->pool->gc_unsupported);
	sftl->roles[block] = role;
}

static bool sftl_writer_enabled(const struct apple_sftl *sftl)
{
	if (sftl->btoc_read_only || sftl->lpp != 4)
		return false;
#if IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
	if (sftl->test_writer)
		return true;
#endif
	return sftl->geo->writer && sftl->ppn->ops->program_page;
}

/* Exclusive upper bound on superblocks eligible for FTL data/context writes. */
static u32 sftl_data_limit(const struct apple_sftl *sftl)
{
	return min_t(u32, sftl->geo->subblocks, sftl->geo->vfl_first);
}

static u32 sftl_stride(const struct apple_sftl *sftl)
{
	return sftl->geo->lanes * sftl->geo->pages * sftl->lpp;
}

static u32 sftl_provider(const struct apple_sftl *sftl)
{
	return sftl->geo->subblocks * sftl_stride(sftl);
}

/* Logical page slots in a block written on the given lanes. */
static u32 sftl_slots(const struct apple_sftl *sftl, u16 lanes)
{
	return hweight16(lanes) * sftl->geo->pages * sftl->lpp;
}

static u64 sftl_sequence(const u8 *meta)
{
	return get_unaligned_le64(meta) >> 16;
}

static u64 sftl_stamp(const u8 *meta)
{
	return sftl_sequence(meta) | (u64)meta[1] << 48 | (u64)meta[0] << 56;
}

static unsigned int sftl_kind(const struct sftl_record *record)
{
	return record->stamp >> 56;
}

static unsigned int sftl_flags(const struct sftl_record *record)
{
	return (record->stamp >> 48) & 0xff;
}

static bool sftl_erased(const void *data, size_t size)
{
	return !memchr_inv(data, 0xff, size);
}

static int sftl_scan_read(struct apple_sftl *sftl, unsigned int bus, unsigned int cau,
			  unsigned int block, unsigned int page, bool context, bool replay,
			  u8 *data, u8 *oob, u8 *status)
{
	unsigned int w, i;

	for (w = 0; !context && w < ARRAY_SIZE(sftl->window); w++) {
		struct sftl_scan_window *win = sftl->window[w];

		for (i = 0; win && i < win->count; i++) {
			struct apple_ppn_read *p = &win->rows[i];

			if (p->block != block || p->bus != bus || p->cau != cau || p->page != page)
				continue;
			p->block = U32_MAX; /* a retry must go back to media */
			if (!replay && p->ret == -EBADMSG &&
			    (p->status == 0x43 || p->status == 0x45 || p->status == 0xc1))
				goto single; /* preserve the strict reader's refusal policy */
			memcpy(data, p->data, APPLE_PPN_PAGE_SIZE);
			memcpy(oob, p->oob, APPLE_PPN_OOB_SIZE);
			*status = p->status;
			return p->ret;
		}
	}
single:
	return sftl->ppn->ops->read_page(sftl->ppn->priv, bus, cau, block, page,
					 context, data, oob, status);
}

static int sftl_read_page(struct apple_sftl *sftl, unsigned int bus,
			  unsigned int cau, unsigned int block,
			  unsigned int page, bool context, u8 *data, u8 *oob)
{
	u8 status;
	int ret;

	if (sftl->load_deadline && time_after_eq(jiffies, sftl->load_deadline))
		return -ETIMEDOUT;
	status = 0;
	ret = sftl_scan_read(sftl, bus, cau, block, page, context, false, data, oob, &status);
	if (ret)
		return ret;
	/* Refresh requires a writer. A reader must not hide that requirement. */
	if (status != 0x40 && status != 0x49)
		return -EIO;
	if (status == 0x49 && (!sftl_erased(data, sftl->psize) ||
			       !sftl_erased(oob, sftl->osize)))
		return -EBADMSG;
	return 0;
}

static int sftl_translate(struct apple_sftl *sftl, u32 address,
			  unsigned int *bus, unsigned int *cau,
			  unsigned int *block, unsigned int *page,
			  unsigned int *chunk)
{
	u32 offset;
	unsigned int lane, wanted, count;
	u16 bitmap;

	if (address >= sftl_provider(sftl))
		return -ERANGE;
	*chunk = address % sftl->lpp;
	*block = address / sftl_stride(sftl);
	offset = (address % sftl_stride(sftl)) / sftl->lpp;
	bitmap = sftl->lanes[*block];
	count = hweight16(bitmap);
	if (!count || offset / count >= sftl->geo->pages)
		return -ERANGE;
	*page = offset / count;
	wanted = offset % count;
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		if (!(bitmap & BIT(lane)))
			continue;
		if (!wanted--)
			break;
	}
	*bus = lane & 1;
	*cau = lane >> 1;
	return 0;
}

static bool sftl_can_prefetch(struct apple_sftl *sftl)
{
	return sftl->geo->n42_install && sftl->ppn->ops->read_scan_pages &&
	       apple_sftl_provider_can_batch(sftl->ppn);
}

/* Caller owns a read-only recovery pass. A missing buffer or transport
 * failure leaves the original checked single-page path in control.
 */
static void sftl_prefetch(struct apple_sftl *sftl, unsigned int w, const u32 *addresses,
			  unsigned int n)
{
	struct sftl_scan_window *win = sftl->window[w];
	unsigned int bus, i, count = 0;

	if (!n || !sftl_can_prefetch(sftl))
		return;
	if (!win) {
		win = kvzalloc(sizeof(*win), GFP_NOIO);
		if (!win)
			return;
		sftl->window[w] = win;
	}
	win->count = 0;
	for (bus = 0; bus < 2; bus++) {
		unsigned int rows = 0;

		for (i = 0; i < n && rows < SFTL_SCAN_DEPTH; i++) {
			unsigned int b, cau, block, page, chunk;
			struct apple_ppn_read *p = &win->rows[count];

			if (sftl_translate(sftl, addresses[i], &b, &cau, &block, &page, &chunk) ||
			    b != bus)
				continue;
			if (!p->data) {
				p->data = kzalloc(APPLE_PPN_PAGE_SIZE, GFP_NOIO);
				if (!p->data)
					return;
			}
			p->bus = b;
			p->cau = cau;
			p->block = block;
			p->page = page;
			p->oob = win->meta[count++];
			rows++;
		}
	}
	if (count && !sftl->ppn->ops->read_scan_pages(sftl->ppn->priv, win->rows, count))
		win->count = count;
}

static void sftl_prefetch_linear(struct apple_sftl *sftl, u32 start, unsigned int pages)
{
	u32 addresses[2 * SFTL_SCAN_DEPTH];
	unsigned int i;

	if (!sftl_can_prefetch(sftl))
		return;
	pages = min_t(unsigned int, pages, ARRAY_SIZE(addresses));
	for (i = 0; i < pages; i++)
		addresses[i] = start + i * 4;
	sftl_prefetch(sftl, 1, addresses, pages);
}

/* Queue heads or tails in block order. Preserve the two independent
 * 32-row bus limits when sparse lane tables put most heads on one bus.
 */
static u32 sftl_prefetch_blocks(struct apple_sftl *sftl, u32 block, const u8 *heads)
{
	u32 addresses[2 * SFTL_SCAN_DEPTH], n = 0;
	unsigned int used[2] = {};

	for (; block < sftl->geo->subblocks && n < ARRAY_SIZE(addresses); block++) {
		u16 lanes = sftl->lanes[block];
		u32 addr = block * sftl_stride(sftl);
		unsigned int bus;

		if (!lanes)
			continue;
		if (heads) {
			u8 kind = heads[block * SFTL_META];

			if (kind != 1 && kind != 2 && !test_bit(block, sftl->head_unread))
				continue;
			addr += (hweight16(lanes) * sftl->geo->pages - 1) * 4;
			bus = (fls(lanes) - 1) & 1;
		} else {
			bus = __ffs(lanes) & 1;
		}
		if (used[bus] == SFTL_SCAN_DEPTH)
			break;
		used[bus]++;
		addresses[n++] = addr;
	}
	sftl_prefetch(sftl, 0, addresses, n);
	return block;
}

static void sftl_free_windows(struct apple_sftl *sftl)
{
	unsigned int w, i;

	for (w = 0; w < ARRAY_SIZE(sftl->window); w++) {
		struct sftl_scan_window *win = sftl->window[w];

		if (!win)
			continue;
		for (i = 0; i < ARRAY_SIZE(win->rows); i++)
			kfree(win->rows[i].data);
		kvfree(win);
		sftl->window[w] = NULL;
	}
}

static int sftl_read_address(struct apple_sftl *sftl, u32 address,
			     unsigned int *chunk)
{
	unsigned int bus, cau, block, page;
	int ret;

	ret = sftl_translate(sftl, address, &bus, &cau, &block, &page, chunk);
	if (ret)
		return ret;
	return sftl_read_page(sftl, bus, cau, block, page, false,
			      sftl->page, sftl->oob);
}

/* The caller owns page/oob throughout a sequential record walk. */
static int sftl_read_record(struct apple_sftl *sftl, u32 address, u32 *page,
			    unsigned int *chunk)
{
	if (round_down(address, sftl->lpp) == *page) {
		*chunk = address % sftl->lpp;
		return 0;
	}
	*page = round_down(address, sftl->lpp);
	return sftl_read_address(sftl, address, chunk);
}

static struct sftl_run *sftl_find(struct apple_sftl *sftl, u32 logical)
{
	struct rb_node *node = sftl->runs.rb_node;

	while (node) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		if (logical < run->start)
			node = node->rb_left;
		else if (logical >= run->end)
			node = node->rb_right;
		else
			return run;
	}
	return NULL;
}

static void sftl_insert(struct apple_sftl *sftl, struct sftl_run *run)
{
	struct rb_node **link = &sftl->runs.rb_node, *parent = NULL;

	while (*link) {
		struct sftl_run *entry = rb_entry(*link, struct sftl_run, node);

		parent = *link;
		link = run->start < entry->start ? &parent->rb_left :
						  &parent->rb_right;
	}
	rb_link_node(&run->node, parent, link);
	rb_insert_color(&run->node, &sftl->runs);
	sftl->nr_runs++;
}

static int sftl_add_run(struct apple_sftl *sftl, u32 start, u32 end, u32 provider,
			unsigned long *fallback_refs)
{
	struct sftl_run *run;

	if (start >= end || end > sftl->geo->lpages ||
	    (provider != SFTL_UNMAPPED &&
	     (provider >= sftl_provider(sftl) || end - start > sftl_provider(sftl) - provider)))
		return -EBADMSG;
	/* Validate fallback ranges identically, without replacing the selected tree. */
	if (fallback_refs) {
		if (provider != SFTL_UNMAPPED) {
			u32 first = provider / sftl_stride(sftl);
			u32 last = (provider + end - start - 1) / sftl_stride(sftl);

			bitmap_set(fallback_refs, first, last - first + 1);
		}
		return 0;
	}
	run = kmalloc(sizeof(*run), GFP_KERNEL);
	if (!run)
		return -ENOMEM;
	run->start = start;
	run->end = end;
	run->provider = provider;
	sftl_insert(sftl, run);
	return 0;
}

static int sftl_split(struct apple_sftl *sftl, u32 point)
{
	struct sftl_run *left = sftl_find(sftl, point), *right;

	if (!left)
		return -EBADMSG;
	if (left->start == point)
		return 0;
	right = kmalloc(sizeof(*right), GFP_KERNEL);
	if (!right)
		return -ENOMEM;
	right->start = point;
	right->end = left->end;
	right->provider = left->provider == SFTL_UNMAPPED ? SFTL_UNMAPPED :
			  left->provider + point - left->start;
	left->end = point;
	sftl_insert(sftl, right);
	return 0;
}

static bool sftl_contiguous(struct sftl_run *left, struct sftl_run *right)
{
	return left->end == right->start &&
		((left->provider == SFTL_UNMAPPED && right->provider == SFTL_UNMAPPED) ||
		 (left->provider != SFTL_UNMAPPED && right->provider != SFTL_UNMAPPED &&
		  left->provider + left->end - left->start == right->provider));
}

static void sftl_merge(struct apple_sftl *sftl, struct sftl_run *run)
{
	struct rb_node *node = rb_prev(&run->node);
	struct sftl_run *neighbor;

	if (node) {
		neighbor = rb_entry(node, struct sftl_run, node);
		if (sftl_contiguous(neighbor, run)) {
			neighbor->end = run->end;
			rb_erase(&run->node, &sftl->runs);
			kfree(run);
			sftl->nr_runs--;
			run = neighbor;
		}
	}
	node = rb_next(&run->node);
	if (!node)
		return;
	neighbor = rb_entry(node, struct sftl_run, node);
	if (sftl_contiguous(run, neighbor)) {
		run->end = neighbor->end;
		rb_erase(node, &sftl->runs);
		kfree(neighbor);
		sftl->nr_runs--;
	}
}

static void sftl_retire_runtime(struct apple_sftl *sftl, u32 block);

static void sftl_count_range(struct apple_sftl *sftl, u32 address, u32 length, bool add)
{
	u32 stride = sftl_stride(sftl);

	if (address == SFTL_UNMAPPED)
		return;
	while (length) {
		u32 block = address / stride, count = min(length, stride - address % stride);

		__clear_bit(block, sftl->pool->gc_unsupported);
		if (add) {
			sftl->pool->valid[block] += count;
		} else {
			sftl->pool->valid[block] -= count;
			if (!sftl->pool->valid[block] && sftl->writer_prepared)
				sftl_retire_runtime(sftl, block);
		}
		address += count;
		length -= count;
	}
}

static int sftl_replace(struct apple_sftl *sftl, u32 start, u32 length, u32 address)
{
	struct sftl_run *run, *new;
	struct rb_node *node, *next;
	u32 end;
	int ret;

	if (!length || start >= sftl->geo->lpages || length > sftl->geo->lpages - start ||
	    (address != SFTL_UNMAPPED &&
	     (address >= sftl_provider(sftl) || length > sftl_provider(sftl) - address)))
		return -EBADMSG;
	end = start + length;
	ret = sftl_split(sftl, start);
	if (ret)
		return ret;
	if (end < sftl->geo->lpages) {
		ret = sftl_split(sftl, end);
		if (ret)
			return ret;
	}
	new = kmalloc(sizeof(*new), GFP_KERNEL);
	if (!new)
		return -ENOMEM;
	/* From here the map update cannot fail. Credit first when both spans
	 * touch the same block so it never transiently reaches zero.
	 */
	if (sftl->pool)
		sftl_count_range(sftl, address, length, true);
	run = sftl_find(sftl, start);
	for (node = &run->node; node; node = next) {
		run = rb_entry(node, struct sftl_run, node);
		if (run->start >= end)
			break;
		next = rb_next(node);
		if (sftl->pool)
			sftl_count_range(sftl, run->provider, run->end - run->start, false);
		rb_erase(node, &sftl->runs);
		kfree(run);
		sftl->nr_runs--;
	}
	new->start = start;
	new->end = end;
	new->provider = address;
	sftl_insert(sftl, new);
	sftl_merge(sftl, new);
	return 0;
}

static int sftl_record_add(struct sftl_records *records, u64 stamp,
			   u32 key, u32 address)
{
	struct sftl_record *new;
	u32 capacity;

	if (records->count == SFTL_MAX_PROVIDER)
		return -E2BIG;
	if (records->count == records->capacity) {
		capacity = min_t(u32, max(records->capacity * 2, 256U), SFTL_MAX_PROVIDER);
		new = kvrealloc(records->items, array_size(capacity, sizeof(*new)),
				GFP_KERNEL);
		if (!new)
			return -ENOMEM;
		records->items = new;
		records->capacity = capacity;
	}
	records->items[records->count++] = (struct sftl_record) {
		.stamp = stamp, .key = key, .address = address,
	};
	return 0;
}

static int sftl_record_compare(const void *a, const void *b)
{
	u64 left = ((const struct sftl_record *)a)->stamp & SFTL_SEQUENCE;
	u64 right = ((const struct sftl_record *)b)->stamp & SFTL_SEQUENCE;

	return left < right ? -1 : left > right;
}

#define SFTL_VFL_COPIES 4
#define SFTL_VFL_HEADER 0xff

struct sftl_vfl_slot {
	u32 age;
	u8 tag, copies;
};

struct sftl_vfl_scan {
	struct sftl_vfl_slot slots[2][SFTL_MAX_VFL_PAGES];
	u8 sample[APPLE_PPN_PAGE_SIZE + APPLE_PPN_OOB_SIZE];
	u8 reference_data[APPLE_PPN_PAGE_SIZE];
};

static int sftl_vfl_members(struct apple_sftl *sftl)
{
	struct apple_sftl_vfl_member *members = sftl->vfl_source.members;
	unsigned int lane = 0, i, j, seed;
	u16 block = 0;
	u8 status;
	int ret;

	/* An interrupted erase can remove the usual lane-zero seed. Search only
	 * page zero in the measured bootstrap blocks for a surviving member list.
	 * Where both VFL banks are bootstrap blocks, the older one may be erased.
	 */
	for (seed = 0; seed < sftl->geo->nr_bootstrap; seed++) {
		block = sftl->geo->bootstrap[seed];
		for (lane = 0; lane < sftl->geo->lanes; lane++) {
			status = 0;
			ret = sftl->ppn->ops->read_page(sftl->ppn->priv, lane & 1, lane >> 1,
							block, 0, true, sftl->page,
							sftl->oob, &status);

			if (ret)
				return ret;
			/* Some nonmembers report 45 at the bootstrap coordinate. Once
			 * discovered, every actual member is reread with strict status.
			 */
			if (status == 0x45)
				continue;
			if (status != 0x40 && status != 0x49)
				return -EIO;
			if (status == 0x40 && get_unaligned_le32(sftl->oob) == 0x00ffff20)
				break;
			if (!sftl_erased(sftl->page, sftl->psize) ||
			    !sftl_erased(sftl->oob, sftl->osize))
				return -EBADMSG;
		}
		if (lane < sftl->geo->lanes)
			break;
	}
	if (seed == sftl->geo->nr_bootstrap)
		return -EBADMSG;
	for (i = 0; i < 8; i++) {
		const u8 *row = sftl->page + 0x100 + 4 * i;

		members[i].block = get_unaligned_le16(row);
		members[i].lane = row[2];
		if (members[i].block < sftl->geo->vfl_first ||
		    members[i].block >= sftl->geo->blocks ||
		    members[i].lane >= sftl->geo->lanes || row[3]) {

			return -EBADMSG;
		}
		for (j = 0; j < i; j++)
			if (members[j].block == members[i].block && members[j].lane == members[i].lane)
				return -EBADMSG;
		__set_bit(members[i].block, sftl->vfl_reserved);
	}
	if (lane || seed) {
		for (i = 0; i < 8; i++)
			if (members[i].lane == lane && members[i].block == block)
				return 0;
		return -EBADMSG;
	}
	return 0;
}

static int sftl_vfl_read(struct apple_sftl *sftl, unsigned int group, unsigned int copy,
			 unsigned int page)
{
	const struct apple_sftl_vfl_member *member = &sftl->vfl_source.members[group * 4 + copy];

	return sftl_read_page(sftl, member->lane & 1, member->lane >> 1, member->block,
			      page, true, sftl->page, sftl->oob);
}

static int sftl_vfl_read_slot(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			      unsigned int group, unsigned int page, struct sftl_vfl_slot *slot)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	unsigned int copy, i;
	int ret;

	for (copy = 0; copy < SFTL_VFL_COPIES; copy++) {
		ret = sftl_vfl_read(sftl, group, copy, page);
		if (ret)
			return ret;
		if (sftl_erased(sftl->oob, sftl->osize)) {
			if (!sftl_erased(sftl->page, sftl->psize))
				return -EBADMSG;
			continue;
		}
		if (slot->copies) {
			if (memcmp(scan->sample, sftl->page, sftl->psize) ||
			    memcmp(scan->sample + sftl->psize, sftl->oob,
				   sftl->osize))
				return -EBADMSG;
		} else {
			if (sftl->oob[0] != 0x20 || sftl->oob[3])
				return -EBADMSG;
			slot->tag = sftl->oob[1];
			slot->age = get_unaligned_le32(sftl->oob + 4);
			if (slot->age < BIT(31))
				return -EOPNOTSUPP;
			if (slot->tag == SFTL_VFL_HEADER) {
				if (sftl->oob[2] != 0xff)
					return -EBADMSG;
				for (i = 0; i < 8; i++) {
					const u8 *row = sftl->page + 0x100 + 4 * i;
					const struct apple_sftl_vfl_member *m = &source->members[i];

					if (get_unaligned_le16(row) != m->block ||
					    row[2] != m->lane || row[3])
						return -EBADMSG;
				}
			} else if (!page || slot->tag >= sftl->geo->lanes || sftl->oob[2]) {
				return -EBADMSG;
			}
			memcpy(scan->sample, sftl->page, sftl->psize);
			memcpy(scan->sample + sftl->psize, sftl->oob,
			       sftl->osize);
		}
		slot->copies |= BIT(copy);
	}
	return 0;
}

/* Verify the replica set again when a checkpoint or table is consumed.
 * sample then contains the complete first programmed page and its tag.
 */
static int sftl_vfl_reread(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			   unsigned int group, unsigned int page)
{
	const struct sftl_vfl_slot *expected = &scan->slots[group][page];
	struct sftl_vfl_slot actual = {};
	int ret = sftl_vfl_read_slot(sftl, scan, group, page, &actual);

	if (ret)
		return ret;
	if (!actual.copies || actual.copies != expected->copies ||
	    actual.age != expected->age || actual.tag != expected->tag)
		return -EBADMSG;
	return 0;
}

static int sftl_vfl_index(struct apple_sftl *sftl, struct sftl_vfl_scan *scan)
{
	struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	unsigned int group, page;
	bool have_checkpoint = false;
	int ret;

	for (group = 0; group < 2; group++) {
		bool group_populated = false;

		for (page = 0; page < sftl->geo->vfl_pages; page++) {
			struct sftl_vfl_slot *slot = &scan->slots[group][page];

			ret = sftl_vfl_read_slot(sftl, scan, group, page, slot);
			if (ret)
				return ret;
			if (!slot->copies)
				continue;
			group_populated = true;
			if (!scan->slots[group][0].copies ||
			    (u64)slot->age + page != scan->slots[group][0].age)
				return -EBADMSG;
			if (group && scan->slots[0][0].copies &&
			    slot->age <= scan->slots[0][0].age) {
				u32 other = scan->slots[0][0].age - slot->age;

				if (other < sftl->geo->vfl_pages && scan->slots[0][other].copies)
					return -EBADMSG;
			}
			if (slot->copies != 0xf) {
				sftl->vfl_degraded = true;
				continue;
			}
			if (slot->tag == SFTL_VFL_HEADER &&
			    (!have_checkpoint || slot->age < source->age)) {
				have_checkpoint = true;
				source->age = slot->age;
				source->group = group;
				source->page = page;
			}
		}
		/* On 12H321 profiles (nr_bootstrap == 2), a completely erased
		 * standby VFL bank is healthy; only partial copies degrade VFL.
		 */
		if (scan->slots[group][0].copies != 0xf &&
		    (group_populated || sftl->geo->nr_bootstrap < 2))
			sftl->vfl_degraded = true;
	}
	return have_checkpoint ? 0 :
		-EBADMSG;
}

static int sftl_vfl_load_refs(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			      unsigned int group, unsigned int page, u16 *refs)
{
	const struct sftl_vfl_slot *header = &scan->slots[group][page];
	unsigned int lane;
	int ret;

	ret = sftl_vfl_reread(sftl, scan, group, page);
	if (ret)
		return ret;
	/* The 13G36 loader compares FTLSuBlks (+12) with VFLSuBlks
	 * (+14). An older, smaller FTL is a different address space.
	 */
	if (get_unaligned_le16(scan->sample + 10) != 16 ||
	    get_unaligned_le16(scan->sample + 12) != sftl->geo->subblocks ||
	    get_unaligned_le16(scan->sample + 14) != sftl->geo->subblocks) {

		return -EOPNOTSUPP;
	}
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		const struct sftl_vfl_slot *table;
		u16 ref = get_unaligned_le16(scan->sample + 0x200 + 32 * lane);
		u16 row = ref & 0x7fff;

		if (row >= sftl->geo->vfl_pages)
			return -EBADMSG;
		table = &scan->slots[ref >> 15][row];
		/* A stale reference can point at the same lane in a later bank cycle. */
		if (table->copies != 0xf || table->tag != lane || table->age <= header->age)
			return -EBADMSG;
		refs[lane] = ref;
	}
	return 0;
}

static int sftl_vfl_same_table(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			       u16 ref, unsigned int group, unsigned int page)
{
	unsigned int block, subblocks = sftl->geo->subblocks, blocks = sftl->geo->blocks;
	int ret;

	ret = sftl_vfl_reread(sftl, scan, ref >> 15, ref & 0x7fff);
	if (ret)
		return ret;
	memcpy(scan->reference_data, scan->sample, sftl->psize);
	ret = sftl_vfl_reread(sftl, scan, group, page);
	if (ret)
		return ret;
	if (memcmp(scan->reference_data, scan->sample, 2 * subblocks) ||
	    memcmp(scan->reference_data + 2 * blocks, scan->sample + 2 * blocks,
		   sftl->psize - 2 * blocks))
		return -EBADMSG;
	/* Two trailing physical indices are outside every supported FTL
	 * address. Older inactive marker flags can differ during rotation.
	 */
	for (block = subblocks; block < blocks; block++) {
		u16 old = get_unaligned_le16(scan->reference_data + 2 * block);
		u16 new = get_unaligned_le16(scan->sample + 2 * block);

		if (old != new && !(old & new & BIT(15)))
			return -EBADMSG;
	}
	return 0;
}

/* During healthy rotation, unpublished table copies reproduce the source
 * payload. An updated table that the selected checkpoint does not name can
 * change ownership: a previous map alone is then insufficient for recovery.
 */
static int sftl_vfl_check_tail(struct apple_sftl *sftl, struct sftl_vfl_scan *scan,
			       const u16 *refs)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	u16 other[SFTL_MAX_LANES];
	unsigned int group, page, lane;
	int ret;

	for (group = 0; group < 2; group++)
		for (page = 0; page < sftl->geo->vfl_pages; page++) {
			const struct sftl_vfl_slot *slot = &scan->slots[group][page];

			if (!slot->copies || slot->age > source->age ||
			    (group == source->group && page == source->page))
				continue;
			if (slot->age == source->age)
				return -EBADMSG;
			sftl->vfl_degraded = true;
			if (slot->tag != SFTL_VFL_HEADER) {
				ret = sftl_vfl_same_table(sftl, scan, refs[slot->tag], group, page);
				if (ret)
					return ret;
				continue;
			}
			ret = sftl_vfl_load_refs(sftl, scan, group, page, other);
			if (ret)
				return ret;
			for (lane = 0; lane < sftl->geo->lanes; lane++) {
				if (other[lane] == refs[lane])
					continue;
				ret = sftl_vfl_same_table(sftl, scan, refs[lane],
							  other[lane] >> 15, other[lane] & 0x7fff);
				if (ret)
					return ret;
			}
		}
	return 0;
}

static int sftl_vfl(struct apple_sftl *sftl)
{
	const struct apple_sftl_vfl_source *source = &sftl->vfl_source;
	struct sftl_vfl_scan *scan;
	u16 refs[SFTL_MAX_LANES];
	unsigned int lane, block;
	int ret;

	ret = sftl_vfl_members(sftl);
	if (ret)
		return ret;
	scan = kvzalloc(sizeof(*scan), GFP_KERNEL);
	if (!scan)
		return -ENOMEM;
	ret = sftl_vfl_index(sftl, scan);
	if (ret)
		goto out;
	ret = sftl_vfl_load_refs(sftl, scan, source->group, source->page, refs);
	if (ret)
		goto out;
	ret = sftl_vfl_check_tail(sftl, scan, refs);
	if (ret)
		goto out;
	for (lane = 0; lane < sftl->geo->lanes; lane++) {
		u16 ref = refs[lane];

		if (!source->page && (ref >> 15) != source->group)
			sftl->vfl_degraded = true;
		ret = sftl_vfl_reread(sftl, scan, ref >> 15, ref & 0x7fff);
		if (ret)
			goto out;
		for (block = 0; block < sftl->geo->blocks; block++) {
			u16 value = get_unaligned_le16(scan->sample + block * 2);

			if (!(value & BIT(15))) {
				sftl->lanes[block] |= BIT(lane);
				if (value)
					__set_bit(block, sftl->unknown_lane_flags);
			}
		}
	}
out:
	kvfree(scan);
	return ret;
}

int apple_sftl_vfl_source(struct apple_sftl *sftl, struct apple_sftl_vfl_source *out)
{
	int ret = 0;

	if (!sftl || !out)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (sftl->vfl_degraded || sftl->context_degraded || sftl->failed)
		ret = -EROFS;
	else
		*out = sftl->vfl_source;
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_vfl_source);

/* Qualified SLC operations also exclude writes through raw MTD. The mount's
 * mutex keeps foreground writes, checkpoints and bank rotation serialized.
 */
int apple_sftl_rotate_vfl(struct apple_sftl *sftl, const struct apple_sftl_vfl_ops *ops,
			 void *priv)
{
	struct apple_sftl *cold;
	bool started = false;
	int ret;

	if (!sftl || !ops || !ops->erase || !ops->program || !sftl_writer_enabled(sftl))
		return -EOPNOTSUPP;
	cold = kvzalloc(sizeof(*cold), GFP_NOIO);
	if (!cold)
		return -ENOMEM;
	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	if (sftl->vfl_degraded || sftl->context_degraded) {
		ret = -EROFS;
		goto out;
	}
	ret = apple_sftl_vfl_rotate_checked(sftl->ppn, &sftl->vfl_source, ops, priv, &started);
	if (ret)
		goto out;
	cold->ppn = sftl->ppn;
	cold->geo = sftl->geo;
	cold->lpp = sftl->lpp;
	cold->psize = sftl->psize;
	cold->osize = sftl->osize;
	cold->page = sftl->page;
	ret = sftl_vfl(cold);
	if (ret)
		goto out;
	if (cold->vfl_degraded || cold->vfl_source.group == sftl->vfl_source.group ||
	    cold->vfl_source.page != sftl->geo->lanes + 1 ||
	    cold->vfl_source.age >= sftl->vfl_source.age ||
	    memcmp(cold->vfl_source.members, sftl->vfl_source.members, sizeof(sftl->vfl_source.members)) ||
	    memcmp(cold->lanes, sftl->lanes, sizeof(sftl->lanes)) ||
	    memcmp(cold->vfl_reserved, sftl->vfl_reserved, sizeof(sftl->vfl_reserved)) ||
	    memcmp(cold->unknown_lane_flags, sftl->unknown_lane_flags, sizeof(sftl->unknown_lane_flags))) {
		ret = -EBADMSG;
		goto out;
	}
	sftl->vfl_source = cold->vfl_source;
out:
	if (ret && started)
		sftl->failed = true;
	mutex_unlock(&sftl->lock);
	kvfree(cold);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_rotate_vfl);


static int sftl_context_names(struct apple_sftl *sftl, const u8 *payload,
			      u16 *pending, u32 *count)
{
	u32 names = get_unaligned_le32(payload), i;

	if (!names || names > SFTL_MAX_CONTEXTS)
		return -EBADMSG;
	for (i = 0; i < names; i++) {
		u32 name = get_unaligned_le32(payload + 4 + i * 4);

		if (!name || name >= sftl->geo->subblocks)
			return -EBADMSG;
		if (test_bit(name, sftl->reserved))
			continue;
		if (*count == SFTL_MAX_CONTEXTS)
			return -E2BIG;
		__set_bit(name, sftl->reserved);
		pending[(*count)++] = name;
	}
	return 0;
}

static void sftl_clear_runs(struct apple_sftl *sftl)
{
	struct rb_node *node;

	while ((node = rb_first(&sftl->runs))) {
		rb_erase(node, &sftl->runs);
		kfree(rb_entry(node, struct sftl_run, node));
	}
	sftl->nr_runs = 0;
}

static int sftl_load_ranges(struct apple_sftl *sftl, const u8 *payload, u32 *cursor,
			    bool *short_range, unsigned long *fallback_refs)
{
	u32 value = get_unaligned_le32(payload + 4), offset, lpages = sftl->geo->lpages;

	if (value == U32_MAX)
		return *cursor == lpages && get_unaligned_le32(payload) == U32_MAX ?
			0 :
			-EBADMSG;
	if (value != 0xfffffff0 || get_unaligned_le32(payload) != *cursor ||
	    *cursor == lpages)
		return -EBADMSG;

	for (offset = 8; offset < SFTL_CHUNK; offset += 8) {
		u32 length = get_unaligned_le32(payload + offset + 4);
		int ret;

		value = get_unaligned_le32(payload + offset);
		if (value == U32_MAX)
			break;
		if (!length || length > lpages - *cursor)
			return -EBADMSG;
		if (value == BIT(fls(sftl_provider(sftl) * 2 - 1) - 1) - 1)
			value = SFTL_UNMAPPED;
		ret = sftl_add_run(sftl, *cursor, *cursor + length, value, fallback_refs);
		if (ret)
			return ret;
		*cursor += length;
	}
	/* A save interrupted between programs can end only after complete
	 * 511-pair fragments until the whole logical address space is covered.
	 */
	if (offset != SFTL_CHUNK && *cursor < lpages)
		*short_range = true;
	return offset == 8 ?
		-EBADMSG : 0;
}

/* Native initial allocation takes an erased free block. A blank head alone
 * can also describe an unnamed context spare, a reserved block or a stream.
 * An older saved role can veto a new allocation while that fallback exists.
 */
static int sftl_load_block_roles(struct apple_sftl *sftl, const u8 *meta, const u8 *payload,
				 bool selected)
{
	u32 block = get_unaligned_le16(meta + 8), count = get_unaligned_le16(meta + 10);

	while (count--) {
		u8 role = payload[0];
		u16 live = get_unaligned_le16(payload + 2);

		if (selected) {
			if (sftl->pool)
				__assign_bit(block, sftl->pool->saved_live, live != 0);
			/* 12H321 saves a former context site it has since filled
			 * with data as context (its scan types it from its pages);
			 * live pages then make it data, as for a free role.
			 */
			if (role == SFTL_CONTEXT && live && sftl->geo->stale_context_role) {
				role = 0;
			}
			if (role == SFTL_CONTEXT && live)
				return -EBADMSG;
			if ((role == SFTL_CLEAN_FREE || role == SFTL_DIRTY_FREE) && live)
				role = 0;
			sftl_set_role(sftl, block, role);
			sftl->block_flags[block] = payload[1];
			sftl->wear[block] = get_unaligned_le16(payload + 6);
		} else {
			if (role != SFTL_CLEAN_FREE || live)
				__set_bit(block, sftl->fallback_occupied);
			/* Dirty-free reuse may take a block the fallback also has blank. */
			if ((role != SFTL_CLEAN_FREE && role != SFTL_DIRTY_FREE) || live)
				__set_bit(block, sftl->fallback_live);
		}
		block++;
		payload += 8;
	}
	return 0;
}

/* The native format has no stored per-page CRC. Compute it from the image
 * being committed and retain an exact byte comparison for the erase proof.
 */
static bool sftl_record_matches(const struct apple_sftl_context_record *want,
				const u8 *meta, const u8 *data)
{
	return !memcmp(meta, want->meta, SFTL_META) &&
		crc32_le(~0U, data, SFTL_CHUNK) == crc32_le(~0U, want->data, SFTL_CHUNK) &&
		!memcmp(data, want->data, SFTL_CHUNK);
}

/* -ENODATA distinguishes a valid prefix from malformed records or a read error. */
static int sftl_decode_generation(struct apple_sftl *sftl, const struct sftl_records *records,
				  u32 first, u32 end, unsigned long *named,
				  unsigned long *fallback_refs,
				  const struct apple_sftl_checkpoint *expected)
{
	u32 cursor = 0, map_records = 0, i, previous_order = 0, stride = sftl_stride(sftl);
	u32 subblocks = sftl->geo->subblocks, page = U32_MAX;
	u64 first_sequence = records->items[first].stamp & SFTL_SEQUENCE;
	bool base_tags = true, at_base = false, native = false, short_range = false;

	for (i = first; i < end; i++) {
		const struct sftl_record *record = &records->items[i];
		u32 index = i - first, subtype = sftl_flags(record), chunk;
		u32 order = subtype == 4 ? 7 : subtype;
		const u8 *meta, *payload;
		int ret;

		if (!first_sequence || (record->stamp & SFTL_SEQUENCE) != first_sequence + index ||
		    order < previous_order || record->address % sftl->lpp != index % sftl->lpp)
			return -EBADMSG;
		previous_order = order;
		if (!(index % (4 * 2 * SFTL_SCAN_DEPTH)) && !(record->address & 3) &&
		    sftl_can_prefetch(sftl)) {
			u32 k = 1;

			while (k < 2 * SFTL_SCAN_DEPTH && k * 4 < end - i &&
			       records->items[i + 4 * k].address == record->address + 4 * k)
				k++;
			sftl_prefetch_linear(sftl, record->address, k);
		}
		ret = sftl_read_record(sftl, record->address, &page, &chunk);
		if (ret)
			return ret;
		meta = sftl->oob + chunk * SFTL_META;
		payload = sftl->page + chunk * SFTL_CHUNK;
		if (expected && !sftl_record_matches(&expected->records[index], meta, payload))
			return -EBADMSG;
		if (sftl_stamp(meta) != record->stamp)
			return -EBADMSG;
		if (!index) {
			u32 names = get_unaligned_le32(payload), k;

			if (subtype != 1 || !names || names > SFTL_MAX_CONTEXTS)
				return -EBADMSG;
			at_base = !(record->address % stride) &&
				  get_unaligned_le32(payload + 4) == record->address / stride;
			for (k = 0; k < names; k++) {
				u32 block = get_unaligned_le32(payload + 4 + k * 4);

				if (!block || block >= subblocks ||
				    !test_bit(block, sftl->reserved) || test_bit(block, named))
					return -EBADMSG;
				__set_bit(block, named);
			}
		}
		if (!test_bit(record->address / stride, named))
			return -EBADMSG;
		if (index < sftl->lpp && subtype == 1) {
			base_tags &= apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp, index, meta);
			if (index == sftl->lpp - 1) {
				if (!at_base || !base_tags ||
				    get_unaligned_le32(payload + SFTL_CHUNK - 4) != subblocks)
					return -EBADMSG;
				native = true;
			}
		}
		if (native && !apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp, index, meta))
			return -EBADMSG;
		if (native && subtype == 3 && !fallback_refs) {
			ret = sftl_load_block_roles(sftl, meta, payload, true);
			if (ret)
				return ret;
		}
		if (subtype == 4) {
			ret = sftl_load_ranges(sftl, payload, &cursor, &short_range, fallback_refs);
			if (ret)
				return ret;
			map_records++;
		}
	}

	/* cxtNextBatch pads the measured native map in groups of 64. Coverage
	 * alone can become complete many pages before the final batch does.
	 */
	if (cursor != sftl->geo->lpages || !map_records ||
	    (native && map_records % sftl->geo->map_batch)) {

		if (short_range)
			return -EBADMSG;
		/* A partial program or a native aggregate that lost its tail does
		 * not establish the next safe write sequence. Recover for reads.
		 */
		if (!fallback_refs && (native || records->items[end - 1].address % sftl->lpp != sftl->lpp - 1))
			sftl->context_degraded = true;
		return -ENODATA;
	}
	if (fallback_refs)
		return native ? 0 : -EOPNOTSUPP;
	sftl->native_context = native;
	return 0;
}

/* Losing the first lane while retiring an old context also loses its base
 * header. The selected checkpoint can still identify the physical block as
 * reserved. Accept only older native records at their original page offsets,
 * with whole-lane erasure or an erased tail on each surviving lane.
 */
static bool sftl_journal_meta(const struct apple_sftl *sftl, const u8 *meta);

static int sftl_check_context_remnant(struct apple_sftl *sftl, u32 block, u64 selected, u64 checkpoint)
{
	u32 streams = hweight16(sftl->lanes[block]), pos, j;
	u16 ended = 0;
	u64 base = 0;
	bool reused, other;

	if (!streams)
		return -EBADMSG;
	for (pos = 0; pos < streams * sftl->geo->pages; pos++) {
		u16 lane = BIT(pos % streams);
		unsigned int chunk;
		int ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos * sftl->lpp, &chunk);

		if (ret) {
			if (ret == -EBADMSG)
				return ret;
			/* This site's unread contents cannot establish a writable
			 * medium. The complete checkpoint still serves reads.
			 */
			sftl->context_degraded = true;
			return 0;
		}
		if (sftl_erased(sftl->oob, sftl->osize)) {
			if (!sftl_erased(sftl->page, sftl->psize))
				return -EBADMSG;
			ended |= lane;
			continue;
		}
		if (ended & lane)
			return -EBADMSG;
		/*
		 * 12H321 types every superblock from its own pages
		 * (s_cxt_scan_diff, 0x80dd010c), not from the saved table: a
		 * former context site that iOS erased at boot (it erases every
		 * type-7 block the loaded base does not name) and then filled
		 * with user data is a data block, and the journal replays it.
		 * Only the saved role still says context.
		 */
		if (!pos && sftl->geo->stale_context_role &&
		    (sftl->oob[0] == 1 || sftl->oob[0] == 2)) {
			return 0;
		}
		if (!pos && (!get_unaligned_le32(sftl->page) ||
		    get_unaligned_le32(sftl->page) > SFTL_MAX_CONTEXTS ||
		    get_unaligned_le32(sftl->page + 4) != block ||
		    get_unaligned_le32(sftl->page + sftl->psize - 4) != sftl->geo->subblocks)) {
			if (!sftl->geo->degrade_remnants)
				return -EBADMSG;
			/* A block that holds journal data newer than the checkpoint
			 * was erased and reused after it: the role table is older
			 * than the journal, and replay already owns the block. Any
			 * other page that is not older than the selected generation,
			 * a newer context above all, could hold a save this loader
			 * cannot see.
			 */
			reused = other = false;
			for (j = 0; j < sftl->lpp; j++) {
				const u8 *meta = sftl->oob + SFTL_META * j;
				u64 sequence = sftl_sequence(meta);

				if (sftl_erased(meta, SFTL_META))
					continue;
				if ((meta[0] == 1 || meta[0] == 2) && sequence > checkpoint &&
				    sftl_journal_meta(sftl, meta)) {
					reused = true;
					continue;
				}
				if (sequence >= selected)
					return -EBADMSG;
				other = true;
			}
			if (reused && other)
				return -EBADMSG;
			if (reused)
				return 0;
			/* A 16 GB unit that ran iOS 9.3.5 can keep a context block
			 * of an earlier format, that the selected checkpoint does
			 * not use. Reads need nothing from it, but nothing proves
			 * that it is safe to reuse or erase.
			 */
			sftl->context_degraded = true;
			return 0;
		}
		for (j = 0; j < sftl->lpp; j++) {
			const u8 *meta = sftl->oob + SFTL_META * j;
			u32 offset = sftl->lpp * pos + j;
			u64 sequence = sftl_sequence(meta);

			if (!apple_sftl_native_context_tag_lpp(sftl->geo->subblocks, sftl->lpp, offset, meta) ||
			    sequence <= offset ||
			    sequence >= selected || (base && sequence - offset != base))
				return -EBADMSG;
			base = sequence - offset;
		}
	}
	if (base)
		sftl->context_degraded = true;
	return 0;
}

static void sftl_mark_mapped(struct apple_sftl *sftl, unsigned long *blocks);

/* The context scan read all pages (including the erased tail). The base
 * must name only this site and every record must occupy its native offset.
 * Distinct groups passing this test cannot share a physical site.
 */
static bool sftl_one_site(const struct apple_sftl *sftl, const struct sftl_records *records,
			  u32 first, u32 end, const unsigned long *named)
{
	u32 start = records->items[first].address, stride = sftl_stride(sftl), i;

	if (start % stride || bitmap_weight(named, SFTL_MAX_SUBBLOCKS) != 1 ||
	    !test_bit(start / stride, named) || end - first > stride)
		return false;
	for (i = first; i < end; i++)
		if (records->items[i].address != start + i - first)
			return false;
	return true;
}

static int sftl_context(struct apple_sftl *sftl, const u8 *heads, struct sftl_records *journal)
{
	struct sftl_records records = {};
	DECLARE_BITMAP(gapped, SFTL_MAX_SUBBLOCKS) = {};
	DECLARE_BITMAP(named, SFTL_MAX_SUBBLOCKS);
	u16 pending[SFTL_MAX_CONTEXTS];
	u32 count = 0, block, at, i, first = 0, end, chunk, oldest;
	u32 stride = sftl_stride(sftl), subblocks = sftl->geo->subblocks;
	int ret = -EBADMSG;

	for (block = 1; block < subblocks; block++) {
		if (heads[block * SFTL_META] != 0x1f)
			continue;
		if (count == SFTL_MAX_CONTEXTS) {
			goto out;
		}
		pending[count++] = block;
		__set_bit(block, sftl->reserved);
	}
	for (at = 0; at < count; at++) {
		u16 blank_lanes = 0, populated = 0;
		u32 position, pages, lanes;
		bool gap = false;

		block = pending[at];
		/* iOS 9 on 8 KiB media names the previous context block after a
		 * checkpoint, and can already have erased it and written newer user
		 * data there. That block holds no context; the journal replays it.
		 * It stays reserved so the name check below still holds.
		 */
		if (sftl->geo->reused_names &&
		    (heads[block * SFTL_META] == 1 || heads[block * SFTL_META] == 2))
			continue;
		lanes = hweight16(sftl->lanes[block]);
		pages = lanes * sftl->geo->pages;
		if (!pages) {
			ret = -EBADMSG;
			goto out;
		}
		for (position = 0; position < pages; position++) {
			u16 lane = BIT(position % lanes);
			bool empty = false;

			if (!(position % (2 * SFTL_SCAN_DEPTH)))
				sftl_prefetch_linear(sftl, block * stride + position * sftl->lpp, pages - position);
			ret = sftl_read_address(sftl, block * stride + position * sftl->lpp, &chunk);
			if (ret)
				goto out;
			if (sftl_erased(sftl->oob, sftl->osize)) {
				ret = sftl_erased(sftl->page, sftl->psize) ? 0 : -EBADMSG;
				if (ret)
					goto out;
				gap = true;
				blank_lanes |= lane;
				continue;
			}
			if (blank_lanes & lane) {
				ret = -EBADMSG;
				goto out;
			}
			populated |= lane;
			if (gap)
				__set_bit(block, gapped);
			for (chunk = 0; chunk < sftl->lpp; chunk++) {
				const u8 *meta = sftl->oob + chunk * SFTL_META;
				const u8 *payload = sftl->page + chunk * SFTL_CHUNK;

				if (sftl_erased(meta, SFTL_META)) {
					if (!sftl_erased(payload, SFTL_CHUNK)) {
						ret = -EBADMSG;
						goto out;
					}
					empty = true;
					continue;
				}
				if (empty || meta[0] != 0x1f || !meta[1] || meta[1] > 6) {
					ret = -EBADMSG;
					goto out;
				}
				if (meta[1] == 1 && !chunk) {
					ret = sftl_context_names(sftl, payload, pending, &count);
					if (ret)
						goto out;
				}
				ret = sftl_record_add(&records, sftl_stamp(meta), 0,
						      block * stride + position * sftl->lpp + chunk);
				if (ret)
					goto out;
			}
		}
		if (test_bit(block, gapped) && hweight16(populated) == lanes) {
			ret = -EBADMSG;
			goto out;
		}
	}
	ret = -EBADMSG;
	if (!records.count) {
		goto out;
	}
	sort(records.items, records.count, sizeof(*records.items), sftl_record_compare, NULL);
	/* An interrupted lane-by-lane retirement can leave older fragments
	 * without their base. They cannot provide a recovery root.
	 */
	for (oldest = 0; oldest < records.count; oldest++) {
		const struct sftl_record *r = &records.items[oldest];

		if (sftl_flags(r) == 1 && !(r->address % sftl->lpp))
			break;
		if (!test_bit(r->address / stride, gapped)) {
			goto out;
		}
	}
	if (oldest == records.count) {
		goto out;
	}
	for (i = 1; i < records.count; i++)
		if (!sftl_record_compare(&records.items[i - 1], &records.items[i])) {
			goto out;
		}
	for (end = records.count; end > oldest; end = first) {
		first = end - 1;
		while (first > oldest && (sftl_flags(&records.items[first]) != 1 ||
				 records.items[first].address % sftl->lpp))
			first--;
		memset(named, 0, sizeof(named));
		ret = sftl_decode_generation(sftl, &records, first, end, named, NULL, NULL);
		if (!ret)
			break;
		if (ret != -ENODATA)
			goto out;
		sftl_clear_runs(sftl);
	}
	if (end == oldest) {
		ret = -EBADMSG;
		goto out;
	}
	sftl_mark_mapped(sftl, sftl->checkpoint_used);
	/* A native base names this save's capacity, not the previous
	 * generation. The old base may have disappeared with its first lane.
	 */
	if (sftl->native_context) {
		u32 checked = 0;
		u64 selected = records.items[first].stamp & SFTL_SEQUENCE;

		for (block = 0; block < subblocks; block++) {
			if (sftl->roles[block] != SFTL_CONTEXT)
				continue;
			if (test_bit(block, sftl->checkpoint_used) || test_bit(block, sftl->vfl_reserved)) {
				ret = -EBADMSG;
				goto out;
			}
			if (test_bit(block, sftl->unknown_lane_flags))
				sftl->context_degraded = true;
			if (test_bit(block, sftl->reserved) && !test_bit(block, gapped))
				continue;
			__set_bit(block, sftl->reserved);
			/* Bound additional full-block checks on unfamiliar media. */
			if (++checked > SFTL_MAX_CONTEXTS) {
				sftl->context_degraded = true;
				continue;
			}
			ret = sftl_check_context_remnant(sftl, block, selected,
							 records.items[end - 1].stamp & SFTL_SEQUENCE);
			if (ret)
				goto out;
		}
	}
	for (i = 0; i < records.count; i++) {
		block = records.items[i].address / stride;
		if (test_bit(block, gapped)) {
			if (i >= first || (sftl->native_context ?
			    sftl->roles[block] != SFTL_CONTEXT : !test_bit(block, named))) {
				ret = -EBADMSG;
				goto out;
			}
			sftl->context_degraded = true;
		}
	}
	/* Only the selected generation can establish a data role. Canonical
	 * block tables from an older fallback can still veto initial allocation.
	 */
	for (i = 0; sftl->native_context && !sftl->context_degraded && i < first; i++) {
		const struct sftl_record *r = &records.items[i];
		const u8 *meta;
		u32 start;

		if (sftl_flags(r) != 3)
			continue;
		ret = sftl_read_address(sftl, r->address, &chunk);
		if (ret)
			goto out;
		meta = sftl->oob + chunk * SFTL_META;
		if (sftl_stamp(meta) != r->stamp) {
			ret = -EBADMSG;
			goto out;
		}
		start = get_unaligned_le16(meta + 8);
		if (start < subblocks && !(start % (SFTL_CHUNK / 8)) &&
		    apple_sftl_native_context_tag_lpp(subblocks, sftl->lpp,
						      2 * sftl->lpp + start / (SFTL_CHUNK / 8), meta))
			sftl_load_block_roles(sftl, meta, sftl->page + chunk * SFTL_CHUNK, false);
	}
	/* Runtime retirement can cross the replay cutoff only with complete
	 * fallback maps. A short or unfamiliar generation withholds that path.
	 */
	if (sftl->pool && sftl->native_context && !sftl->context_degraded &&
	    !oldest && end == records.count) {
		unsigned long *refs = gapped; /* gap checks are complete */
		struct sftl_reclaim_pool *pool = sftl->pool;
		bool exclusive = sftl_one_site(sftl, &records, first, end, named);
		u32 stop = first;

		bitmap_zero(refs, SFTL_MAX_SUBBLOCKS);
		while (stop) {
			u32 base = stop - 1;

			while (base && (sftl_flags(&records.items[base]) != 1 ||
					(records.items[base].address & 3)))
				base--;
			bitmap_zero(named, SFTL_MAX_SUBBLOCKS);
			if (sftl_decode_generation(sftl, &records, base, stop, named,
						   refs, NULL))
				break;
			if (exclusive && sftl_one_site(sftl, &records, base, stop, named) &&
			    pool->nr_fallback_sites < ARRAY_SIZE(pool->fallback_sites))
				pool->fallback_sites[pool->nr_fallback_sites++] =
					records.items[base].address / stride;
			else
				exclusive = false;
			bitmap_or(sftl->fallback_live, sftl->fallback_live, named, SFTL_MAX_SUBBLOCKS);
			stop = base;
		}
		bitmap_or(sftl->fallback_live, sftl->fallback_live, refs, SFTL_MAX_SUBBLOCKS);
		for (i = 0; i < pool->nr_fallback_sites; i++)
			if (test_bit(pool->fallback_sites[i], refs))
				exclusive = false;
		if (stop || !exclusive)
			pool->nr_fallback_sites = 0;
		sftl->pool->maps_complete = !stop;
		if (!stop)
			sftl->pool->oldest_base = records.items[0].stamp & SFTL_SEQUENCE;
	}
	/* Retain the selected generation's opaque records for later snapshots. */
	for (i = first; i < end; i++) {
		const struct sftl_record *record = &records.items[i];

		if (sftl_flags(record) == 4)
			continue;
		ret = sftl_record_add(&sftl->context, record->stamp, record->key, record->address);
		if (ret)
			goto out;
	}
	/* Keep every possible fallback out of the erase path. */
	if (!first && end == records.count)
		sftl->checkpoint_start = records.items[0].stamp & SFTL_SEQUENCE;
	sftl->checkpoint_sequence = records.items[end - 1].stamp & SFTL_SEQUENCE;
	sftl->sequence = sftl->checkpoint_sequence;
	if (end < records.count) {
		/* Account for observed context sequences in normal journal order.
		 * Only their own IDs may bridge a gap between two data records.
		 */
		records.count -= end;
		memmove(records.items, records.items + end, records.count * sizeof(*records.items));
		*journal = records;
		records.items = NULL;
	}
	ret = 0;
out:
	kvfree(records.items);
	return ret;
}

static bool sftl_user_epoch_valid(const struct apple_sftl *sftl, const u8 *meta, u64 sequence)
{
	u32 user_epoch = get_unaligned_le32(meta + 12);

	/* Relocation restamps the weave sequence and retains the original user epoch. */
	if (meta[0] == 1 && !meta[1] && get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return user_epoch <= sequence >> 16;
	/* So does a garbage-collection move on the 32 GB layout (sftl_32gb). */
	if (sftl->geo->moved_epochs && meta[0] == 1 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return user_epoch <= sequence >> 16;
	return user_epoch == sequence >> 16;
}

static bool sftl_journal_meta(const struct apple_sftl *sftl, const u8 *meta)
{
	u64 sequence = sftl_sequence(meta);

	/* Native subtype-1 data covered by the checkpoint can retain an
	 * earlier user epoch. On 16 GB media allow the same shape in replay:
	 * a move has a new sequence but can retain the original user epoch.
	 */
	if (meta[0] == 1 && meta[1] == 1 &&
	    (sequence <= sftl->checkpoint_sequence || sftl->geo->older_epoch_subtype1) &&
	    get_unaligned_le32(meta + 8) < sftl->geo->disk_pages)
		return get_unaligned_le32(meta + 12) <= sequence >> 16;

	/* iOS 9 writes its hidden tail pages (past the exported disk) as type 2
	 * with flag 1, seen on a 16 GB P105 after a large write. They map nothing
	 * the disk shows; replay maps them out of sight like any hidden page.
	 */
	if (sftl->geo->hidden_tail_type2 && meta[0] == 2 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) >= sftl->geo->disk_pages &&
	    get_unaligned_le32(meta + 8) < sftl->geo->lpages)
		return sftl_user_epoch_valid(sftl, meta, sequence);

	/* iOS 9 also writes a TRIM record as type 2 with flag 1 (a 16 GB P105
	 * showed the tag three times, each 79 or 95 sequences below its
	 * checkpoint and followed by ordinary records in the same open block).
	 * The epoch must equal the sequence's, as for every type-2 record.
	 * If replay encounters one above the checkpoint, it consumes the
	 * sequence without applying the unverified payload.
	 */
	if (sftl->geo->hidden_tail_type2 && meta[0] == 2 && meta[1] == 1 &&
	    get_unaligned_le32(meta + 8) == SFTL_TRIM)
		return get_unaligned_le32(meta + 12) == sequence >> 16;

	return sftl_erased(meta, SFTL_META) ||
		((meta[0] == 1 || meta[0] == 2) &&
		 sftl_user_epoch_valid(sftl, meta, sequence) &&
		 (meta[0] == 1 ? meta[1] <= 1 : meta[1] == 0));
}

static int sftl_add_journal(const struct apple_sftl *sftl, struct sftl_records *journal,
			    const u8 *meta, u32 address, u64 checkpoint)
{
	u64 sequence = sftl_sequence(meta);

	if (sequence <= checkpoint || sftl_erased(meta, SFTL_META))
		return 0;
	if (!sftl_journal_meta(sftl, meta))
		return -EBADMSG;
	return sftl_record_add(journal, sftl_stamp(meta), get_unaligned_le32(meta + 8), address);
}

/*
 * Cascadia's give_up_torn, at load: a program that failed or was cut off
 * can leave a page whose metadata is not a record, or an erased status
 * over programmed bytes. Only the last programmed page of an open block
 * may be such a page; what it held was never acknowledged or was written
 * again elsewhere with higher sequences. Remember where its sequences
 * began. Read errors, refresh and unknown statuses still stop recovery.
 */
static int sftl_note_torn(struct apple_sftl *sftl, u32 block, u64 after)
{
	if (test_bit(block, sftl->torn) || sftl->nr_torn == SFTL_FAIL_MAX)
		return -EBADMSG;
	__set_bit(block, sftl->torn);
	sftl->torn_after[sftl->nr_torn++] = after;
	return 0;
}

/*
 * A torn page's four sequences may be missing after the given sequence. On a
 * profile that leaves torn blocks in place, one whose records end before the
 * loaded checkpoint (a newer save was made since) hides nothing and reserves
 * nothing.
 */
static bool sftl_take_torn(struct apple_sftl *sftl, u64 last)
{
	u32 i;

	for (i = 0; i < sftl->nr_torn; i++)
		if (sftl->torn_after[i] <= last &&
		    !(sftl->geo->torn_in_place && sftl->torn_after[i] &&
		      sftl->torn_after[i] < sftl->checkpoint_sequence)) {
			sftl->torn_after[i] = U64_MAX;
			return true;
		}
	return false;
}

/* Read a page of an open block; one retry after a provider error. */
static int sftl_read_open(struct apple_sftl *sftl, u32 address, unsigned int *chunk)
{
	int ret = sftl_read_address(sftl, address, chunk);

	if (ret && ret != -ENOMEM && ret != -ERANGE)
		ret = sftl_read_address(sftl, address, chunk);
	return ret;
}

#include "apple-sftl-btoc-audit.h"

static int sftl_remember_user_seq(struct apple_sftl *sftl, u32 block, const u8 *footer, u32 runs)
{
	/* Four base chunks identify the layout validated by sftl_decode_generation. */
	if (sftl->lpp != 4 || sftl->context.count != sftl->geo->opaque_records ||
	    sftl_flags(&sftl->context.items[3]) != 1)
		return 0;
	if (!sftl->closed_user_seq) {
		sftl->closed_user_seq = kvzalloc(SFTL_MAX_SUBBLOCKS * sizeof(*sftl->closed_user_seq),
						  GFP_NOIO);
		if (!sftl->closed_user_seq)
			return -ENOMEM;
	}
	apple_sftl_summarize_user_seq(&sftl->closed_user_seq[block], footer, runs);
	return 0;
}

/*
 * 12H321 journal replay (sftl_journal_ios). The records of one block, as
 * its block TOC lists them (s_btoc_read, 0x80dcf0f8): a closed block's
 * summary entries, or runs built from an open block's chunk metadata.
 * A run is one LBA (or token) range with consecutive sequences; seq is
 * absolute. Tokens: SFTL_TOK_UECC for a chunk the scan could not use,
 * SFTL_TOK_BLANK for an erased chunk.
 */
#define SFTL_TOK_UECC	0xffffff00U
#define SFTL_TOK_BLANK	0xffffffffU
#define SFTL_IOS_STREAMS 4U	/* min(4, S+0xebc = 6) in s_cxt_replay_streams */
#define SFTL_IOS_BATCH	256U	/* chunks per metadata batch in s_btoc_read */
#define SFTL_IOS_BATCH_BLANKS 64U

struct sftl_ios_run {
	u64 seq;
	u32 key, address, count;
};

struct sftl_ios_block {
	u64 base, end;		/* first sequence; base + span, or U64_MAX if open */
	u32 block, first, nr;	/* runs[first .. first + nr) */
	bool closed;
	bool runtime_data;
	u8 flags;
};

struct sftl_ios_scan {
	struct sftl_ios_run *runs;
	u32 nr_runs, capacity;
	struct sftl_ios_block *blocks;
	u32 nr_blocks;
	u64 threshold;		/* the loaded context's base sequence */
	u64 high;		/* highest sequence of a usable record */
	u64 block_high;		/* includes tokens that can stop replay */
};

static int sftl_ios_add(struct sftl_ios_scan *ios, u64 seq, u32 key, u32 address, u32 count)
{
	struct sftl_ios_run *new;
	u32 capacity;

	if (ios->nr_runs == SFTL_MAX_PROVIDER)
		return -E2BIG;
	if (ios->nr_runs == ios->capacity) {
		capacity = min_t(u32, max(ios->capacity * 2, 1024U), SFTL_MAX_PROVIDER);
		new = kvrealloc(ios->runs, array_size(capacity, sizeof(*new)), GFP_KERNEL);
		if (!new)
			return -ENOMEM;
		ios->runs = new;
		ios->capacity = capacity;
	}
	ios->runs[ios->nr_runs++] = (struct sftl_ios_run) {
		.seq = seq, .key = key, .address = address, .count = count,
	};
	ios->block_high = max(ios->block_high, key < SFTL_TOK_UECC ? seq + count - 1 : seq);
	if (key < SFTL_TOK_UECC)
		ios->high = max(ios->high, seq + count - 1);
	return 0;
}

/*
 * With ios set (12H321 replay), the summary's entries become the block's
 * runs as they stand: s_btoc_read reads no chunk metadata of a closed
 * block, so trim chunks are not checked here, and the summary's own
 * sequences are no records. A block whose summary ends below the loaded
 * context's base sequence is skipped, as s_cxt_replay_streams skips its
 * diff entry.
 */
static int sftl_footer(struct apple_sftl *sftl, const u8 *head, u32 block,
		       u32 pages, struct sftl_records *journal, u64 *floor,
		       struct sftl_ios_scan *ios, bool tail_checked)
{
	bool covered = false;
	u8 footer_meta[16];
	u8 *footer;
	u32 chunks, span, index, position = 0, relative_end = 0;
	u64 base;
	unsigned int chunk;
	bool terminated = false;
	int ret;

	memcpy(footer_meta, sftl->oob, sizeof(footer_meta));
	base = sftl_sequence(footer_meta);
	chunks = get_unaligned_le16(footer_meta + 12);
	if (ios && chunks == 0xffff)
		chunks = footer_meta[1] >> 1;
	span = get_unaligned_le32(footer_meta + 8);
	/* 12H321 takes the base from the published footer. */
	if (chunks < sftl->lpp || chunks > 32 || chunks % sftl->lpp || footer_meta[1] >> 1 != chunks ||
	    get_unaligned_le16(footer_meta + 14) != 0xffff ||
	    (!ios && base != sftl_sequence(head)) || !span || base + span > SFTL_SEQUENCE + 1)
		return -EBADMSG;
	if (ios && sftl->pool) {
		sftl->pool->media_kind[block] = (head[0] == 1 || head[0] == 2) && base ?
			SFTL_MEDIA_DATA_FOOTER : SFTL_MEDIA_CLOSED;
		ios->block_high = base + span - 1;
	}
	*floor = max(*floor, base + span - 1);
	if (base + span - 1 <= sftl->checkpoint_sequence) {
		if (head[0] == 1 && base && base + span - 1 <
		    (sftl->pool ? sftl->pool->oldest_base : sftl->checkpoint_start))
			__set_bit(block, sftl->old_closed);
		if (!ios || base + span < ios->threshold)
			return 0;
		covered = true;
	}
	footer = kmalloc(chunks * SFTL_CHUNK, GFP_KERNEL);
	if (!footer)
		return -ENOMEM;
	/* A strict successful tail read already checked this physical page.
	 * The iOS scan also accepts refresh status; reread those tails with
	 * the original strict footer policy before consuming their contents.
	 */
	sftl_prefetch_linear(sftl, block * sftl_stride(sftl) + (pages - chunks / sftl->lpp) * sftl->lpp,
			     chunks / sftl->lpp - tail_checked);
	for (index = chunks / sftl->lpp; index-- > 0;) {
		if (!tail_checked || index != chunks / sftl->lpp - 1) {
			ret = sftl_read_address(sftl, block * sftl_stride(sftl) +
						(pages - chunks / sftl->lpp + index) * sftl->lpp, &chunk);
			if (ret)
				goto out;
		}
		for (chunk = 0; chunk < sftl->lpp; chunk++)
			if (memcmp(footer_meta, sftl->oob + chunk * SFTL_META, SFTL_META)) {
				ret = -EBADMSG;
				goto out;
			}
		memcpy(footer + index * sftl->psize, sftl->page, sftl->psize);
	}
	if (ios)
		ios->blocks[ios->nr_blocks++] = (struct sftl_ios_block) {
			.base = base, .end = base + span, .block = block,
			.first = ios->nr_runs, .closed = true, .flags = footer_meta[1],
			.runtime_data = sftl->pool && head[0] == 1 && head[1] <= 1 &&
					chunks <= sftl->geo->footer_max && base > ios->threshold,
		};
	for (index = 0; index < chunks * SFTL_CHUNK; index += 16) {
		u32 relative = get_unaligned_le32(footer + index);
		u32 key = get_unaligned_le32(footer + index + 8);
		u32 length = get_unaligned_le32(footer + index + 12), offset;

		if (!length) {
			terminated = true;
			break;
		}
		if (relative < relative_end || length > U32_MAX - relative ||
		    base + relative + length > SFTL_SEQUENCE + 1 ||
		    length > pages * sftl->lpp - chunks - position) {
			ret = -EBADMSG;
			goto out;
		}
		relative_end = relative + length;
		if (ios) {
			u32 address = block * sftl_stride(sftl) + position;

			/* s_btoc_read: "0 == btoc->weaveSeqAdd" (panic). */
			if ((!index && relative && !(test_bit(block, sftl->btoc_bad_first) &&
			      (head[0] == 1 || head[0] == 2) && sftl_sequence(head) == base + relative)) ||
			    (key < 0xffff0000 && key + (length - 1) < key)) {
				ret = -EBADMSG;
				goto out;
			}
			/* A trim or token can affect recovery without owning a mapping. */
			if (key >= sftl->geo->lpages || relative_end > span)
				ios->blocks[ios->nr_blocks - 1].runtime_data = false;
			ret = sftl_ios_add(ios, base + relative, key, address, length);
			if (ret)
				goto out;
			ios->blocks[ios->nr_blocks - 1].nr++;
			position += length;
			continue;
		}
		for (offset = 0; offset < length; offset++, position++) {
			u64 sequence = base + relative + offset;
			u32 actual_key = key >= 0xffff0000 ? key : key + offset;
			u32 address = block * sftl_stride(sftl) + position;
			u8 meta[16];

			if (sequence <= sftl->checkpoint_sequence)
				continue;
			if (key < 0xffff0000 && actual_key < key) {
				ret = -EBADMSG;
				goto out;
			}
			if (actual_key == SFTL_TRIM) {
				ret = sftl_read_address(sftl, address, &chunk);
				if (ret)
					goto out;
				memcpy(meta, sftl->oob + chunk * SFTL_META, sizeof(meta));
				/* sftl_add_journal() checks the flag and epoch. */
				if (meta[0] != 2 || sftl_sequence(meta) != sequence ||
				    get_unaligned_le32(meta + 8) != SFTL_TRIM) {
					ret = -EBADMSG;
					goto out;
				}
			} else {
				meta[0] = 1;
				meta[1] = head[1];
				put_unaligned_le64(sequence << 16 | get_unaligned_le16(meta), meta);
				put_unaligned_le32(actual_key, meta + 8);
				if (!meta[1] && actual_key < sftl->geo->lpages)
					memcpy(meta + 12, footer + index + 4, sizeof(u32));
				else
					put_unaligned_le32(sequence >> 16, meta + 12);
			}
			ret = sftl_add_journal(sftl, journal, meta, address, sftl->checkpoint_sequence);
			if (ret)
				goto out;
		}
	}
	if (!terminated || position != pages * sftl->lpp - chunks) {
		ret = -EBADMSG;
		goto out;
	}
	if (ios && span != relative_end && span - relative_end != chunks)
		ios->blocks[ios->nr_blocks - 1].runtime_data = false;
	/* 12H321 summaries can count their own chunks after the last run. The
	 * sequences belong to the summary and to no record of another block.
	 */
	if (!ios && sftl->geo->summary_sequences && !sftl->native_context &&
	    span == relative_end + chunks) {
		u32 address = block * sftl_stride(sftl) + pages * sftl->lpp - chunks, k;

		for (k = 0; k < chunks; k++) {
			u64 sequence = base + relative_end + k;

			if (sequence <= sftl->checkpoint_sequence)
				continue;
			ret = sftl_record_add(journal, (u64)0x1c << 56 | sequence, U32_MAX,
					      address + k);
			if (ret)
				goto out;
		}
	}
	ret = covered ? 0 : sftl_remember_user_seq(sftl, block, footer, index / SFTL_META);
out:
	kfree(footer);
	return ret;
}

static bool sftl_partial_footer(struct apple_sftl *sftl, const u8 *head,
				u32 position, u32 pages, u64 span)
{
	const u8 *meta = sftl->oob;
	u16 chunks = get_unaligned_le16(meta + 12);
	unsigned int chunk;

	if (chunks < sftl->lpp || chunks > sftl->geo->footer_max || chunks % sftl->lpp ||
	    (!sftl->geo->summary_sequences && chunks != SFTL_FOOTER_CHUNKS) ||
	    position < pages - chunks / sftl->lpp ||
	    meta[0] != 0x1c || meta[1] != chunks * 2 ||
	    sftl_sequence(meta) != sftl_sequence(head) ||
	    get_unaligned_le32(meta + 8) != span ||
	    get_unaligned_le16(meta + 14) != 0xffff)
		return false;
	for (chunk = 1; chunk < sftl->lpp; chunk++)
		if (memcmp(meta, sftl->oob + chunk * SFTL_META, SFTL_META))
			return false;
	return true;
}

/* A Linux block may close across an observed checkpoint save. For a torn
 * suffix, admit only the exact sequence IDs actually read from context OOB.
 * The leading portion of journal is sorted until all data has been gathered.
 */
static bool sftl_context_gap(const struct apple_sftl *sftl, const struct sftl_records *journal,
			     u32 nr_context, u64 first, u64 next)
{
	u32 low = 0, high = nr_context;
	u64 count = next - first;

	if (first == (sftl->context.items[0].stamp & SFTL_SEQUENCE) &&
	    next == sftl->checkpoint_sequence + 1)
		return true;
	if (count > nr_context)
		return false;
	while (low < high) {
		u32 mid = low + (high - low) / 2;

		if ((journal->items[mid].stamp & SFTL_SEQUENCE) < first)
			low = mid + 1;
		else
			high = mid;
	}
	return count && count <= nr_context - low &&
		(journal->items[low].stamp & SFTL_SEQUENCE) == first &&
		(journal->items[low + count - 1].stamp & SFTL_SEQUENCE) == next - 1;
}

/* The first sequence of the block that holds a record: the order iOS
 * replays blocks in.
 */
static u64 sftl_record_head(const struct apple_sftl *sftl, const u8 *heads,
			    const struct sftl_record *record)
{
	return sftl_sequence(heads + record->address / sftl_stride(sftl) * SFTL_META);
}

static bool sftl_record_after(const struct apple_sftl *sftl, const u8 *heads,
			      const struct sftl_record *a, const struct sftl_record *b)
{
	u64 head_a = sftl_record_head(sftl, heads, a), head_b = sftl_record_head(sftl, heads, b);

	return head_a > head_b || (head_a == head_b && a->address > b->address);
}

/*
 * Records that share a sequence are put in the order iOS replays them:
 * by the first sequence of their block, then by position in it, so the
 * later block's record is applied last. sort() is not stable; the runs
 * are short, so an insertion pass over the sorted array is enough.
 */
static void sftl_order_equal(const struct apple_sftl *sftl, const u8 *heads,
			     struct sftl_records *journal)
{
	u32 i, j;

	for (i = 1; i < journal->count; i++) {
		struct sftl_record record = journal->items[i];
		u64 sequence = record.stamp & SFTL_SEQUENCE;

		for (j = i; j && (journal->items[j - 1].stamp & SFTL_SEQUENCE) == sequence &&
			    sftl_record_after(sftl, heads, &journal->items[j - 1], &record); j--)
			journal->items[j] = journal->items[j - 1];
		journal->items[j] = record;
	}
}


/*
 * One NAND page holds four 4 KiB logical pages. A sequential reader asks for
 * them one by one; with read_cache the page is read once and the other three
 * are served from the copy (counted in read_cache_hits / read_cache_misses).
 */
static bool read_cache = true;
module_param(read_cache, bool, 0644);
MODULE_PARM_DESC(read_cache, "Serve the four 4 KiB pages of a NAND page from one read");
static ulong read_cache_hits, read_cache_misses;
module_param(read_cache_hits, ulong, 0644);
module_param(read_cache_misses, ulong, 0644);

/* Up to two N42 package queues per write to the open block. */
static unsigned int program_batch = SFTL_STRIPE_MAX;
module_param(program_batch, uint, 0644);
MODULE_PARM_DESC(program_batch,
		 "Maximum physical pages per user program batch (1..64)");
static ulong stripes, stripe_pages, stripe_failures;
module_param(stripes, ulong, 0644);
module_param(stripe_pages, ulong, 0644);
module_param(stripe_failures, ulong, 0644);

enum sftl_ios_page { SFTL_IOS_META, SFTL_IOS_BLANK, SFTL_IOS_UECC };

/*
 * Read one page as 12H321's block scan sees it (s_btoc_scan_status_cb,
 * 0x80dcf06c): an erased status makes every chunk blank and its bytes are
 * not looked at; a page that does not decode makes every chunk a "uECC"
 * token ("S_TOK_UECC vba:... status:..."); a good page, refresh requested
 * or not, hands its metadata on. A provider that fails twice stops the
 * load: that is a Linux read path problem, not a flash state.
 */
static int sftl_ios_read(struct apple_sftl *sftl, u32 address, enum sftl_ios_page *state,
			 unsigned int *chunk, bool *strict)
{
	unsigned int bus, cau, block, page, tries;
	u8 status = 0;
	int ret;

	ret = sftl_translate(sftl, address, &bus, &cau, &block, &page, chunk);
	if (ret)
		return ret;
	for (tries = 0; tries < 2; tries++) {
		if (sftl->load_deadline && time_after_eq(jiffies, sftl->load_deadline))
			return -ETIMEDOUT;
		status = 0;
		ret = sftl_scan_read(sftl, bus, cau, block, page, false, true, sftl->page, sftl->oob, &status);
		if (status == 0x49) {
			*state = SFTL_IOS_BLANK;
			return 0;
		}
		if (ret == -EBADMSG) {
			*state = SFTL_IOS_UECC;
			return 0;
		}
		if (!ret) {
			if (status == 0x40 || status == 0x42) {
				*state = SFTL_IOS_META;
				if (strict)
					*strict = status == 0x40;
				return 0;
			}
			*state = SFTL_IOS_UECC;
			return 0;
		}
		if (ret == -ENOMEM || ret == -ERANGE || ret == -EINVAL)
			break;
	}
	return ret;
}

/*
 * An open block's runs, as s_btoc_read builds them from chunk metadata
 * read in batches of 256 chunks:
 *   - an erased chunk is SFTL_TOK_BLANK;
 *   - a chunk whose type is not 1 or 2, or whose LBA is at or past the
 *     logical page count and below 0xffff0000, is SFTL_TOK_UECC
 *     ("BTOC stomping lba"). The subtype (meta[1]) and the user word
 *     (meta[12..15]) are not looked at; the user word only feeds the
 *     block's user sequence statistics (0x80dce85c);
 *   - a run goes on while the LBA (or the same token) and the sequence go
 *     on; blanks join regardless of sequence; every uECC token is a run of
 *     its own. Token runs carry the block's first sequence;
 *   - the block's very last chunk starts a run that is never emitted, and a
 *     batch with exactly 64 blank chunks ends the scan, dropping the run
 *     still open.
 * Nothing stops at a bad chunk: what follows is listed too.
 */
static int sftl_ios_open(struct apple_sftl *sftl, struct sftl_ios_scan *ios, const u8 *head,
			 u32 block, u32 pages)
{
	u32 stride = sftl_stride(sftl), slots = pages * 4, index, blanks = 0;
	u64 base = sftl_sequence(head);
	struct sftl_ios_block *entry = &ios->blocks[ios->nr_blocks++];
	struct { u64 start; u32 key, address, count; } run = {};
	enum sftl_ios_page state = SFTL_IOS_UECC;
	unsigned int chunk;
	int ret;

	*entry = (struct sftl_ios_block) {
		.base = base, .end = U64_MAX, .block = block, .first = ios->nr_runs,
	};
	for (index = 0; index < slots; index++) {
		const u8 *meta = sftl->oob + (index % 4) * SFTL_META;
		u64 seq = sftl_sequence(meta);
		u32 key;
		bool split;

		if (!(index % 4)) {
			if (!(index % (4 * 2 * SFTL_SCAN_DEPTH)))
				sftl_prefetch_linear(sftl, block * stride + index, (slots - index) / 4);
			ret = sftl_ios_read(sftl, block * stride + index, &state, &chunk, NULL);
			if (ret)
				return ret;
			seq = sftl_sequence(meta);
		}
		if (state == SFTL_IOS_BLANK) {
			key = SFTL_TOK_BLANK;
		} else if (state == SFTL_IOS_UECC) {
			key = SFTL_TOK_UECC;
		} else {
			key = get_unaligned_le32(meta + 8);
			if ((key >= sftl->geo->lpages && key < 0xffff0000) ||
			    ((u8)(meta[0] - 1) > 1 && key != SFTL_TOK_BLANK))
				key = SFTL_TOK_UECC;
		}
		blanks += key == SFTL_TOK_BLANK;
		split = index == slots - 1 || !run.count ||
			(run.key < 0xffff0000 && run.key + run.count != key) ||
			(run.key >= 0xffff0000 && run.key != key) ||
			(((run.start + run.count) & SFTL_SEQUENCE) != seq && run.key != SFTL_TOK_BLANK) ||
			run.key == SFTL_TOK_UECC;
		if (split) {
			if (run.count) {
				u32 rel = run.key >= SFTL_TOK_UECC ? 0 : (u32)run.start - (u32)base;

				ret = sftl_ios_add(ios, base + rel, run.key, run.address, run.count);
				if (ret)
					return ret;
				entry->nr++;
			}
			run.start = seq;
			run.key = key;
			run.address = block * stride + index;
			run.count = 1;
		} else {
			run.count++;
		}
		if ((index + 1) % SFTL_IOS_BATCH == 0) {
			if (blanks == SFTL_IOS_BATCH_BLANKS)
				break;
			blanks = 0;
		}
	}
	return 0;
}

static int sftl_ios_block_compare(const void *a, const void *b)
{
	const struct sftl_ios_block *left = a, *right = b;

	if (left->base != right->base)
		return left->base < right->base ? -1 : 1;
	return left->block < right->block ? -1 : left->block > right->block;
}

static int sftl_apply_trim(struct apple_sftl *sftl, const u8 *payload, u32 address)
{
	u32 count, offset;
	int ret;

	count = get_unaligned_le32(payload);
	if (count > (SFTL_CHUNK - 4) / 8)
		return -EBADMSG;
	for (offset = 0; offset < count; offset++) {
		u32 start = get_unaligned_le32(payload + 4 + offset * 8);
		u32 length = get_unaligned_le32(payload + 8 + offset * 8);

		if (!length)
			continue;
		ret = sftl_replace(sftl, start, length, SFTL_UNMAPPED);
		if (ret)
			return ret;
	}
	return 0;
}

/* A trim chunk: s_cxt_replay_streams reads only the run's first chunk and
 * skips it when the read does not decode.
 */
static int sftl_ios_trim(struct apple_sftl *sftl, u32 address)
{
	enum sftl_ios_page state;
	unsigned int chunk;
	int ret;

	ret = sftl_ios_read(sftl, address, &state, &chunk, NULL);
	if (ret)
		return ret;
	if (state != SFTL_IOS_META) {
		return 0;
	}
	return sftl_apply_trim(sftl, sftl->page + chunk * SFTL_CHUNK, address);
}

/*
 * s_cxt_replay_streams (0x80dcf8c8). The blocks (the diff list, sorted by
 * first sequence in s_cxt_scan_diff 0x80dd010c) feed four streams; the run
 * with the lowest sequence among the streams' current runs goes next.
 * A stream takes the next block in list order when its block runs out;
 * blocks whose summary ends below the context's base sequence are passed
 * over. Per run:
 *   - data below the highest data end so far ("weaveSeq non-monotonic"):
 *     in an open block it becomes a uECC token ("treating as media
 *     error"), in a closed block it is applied ("ignoring the fact"); the
 *     panic there needs PE_i_can_has_debugger;
 *   - a sequence at or past a closed block's end panics ("weaveSeq exceeds
 *     block maximum");
 *   - at or below the context's base sequence nothing is applied; a data,
 *     pad or trim run there after data was applied panics;
 *   - data is mapped, trims unmap, pads do nothing; once replay stopped,
 *     nothing more is applied;
 *   - a uECC token types its block 6 and, when no block is left to enter a
 *     stream, stops replay ("uECC in stream ...; exiting early to be
 *     coherent!"); a blank token only types its block 6.
 * There is no check that sequences are contiguous: gaps replay as they
 * are. The next write sequence is the highest of the context's and the
 * highest data end.
 */
static int sftl_ios_replay(struct apple_sftl *sftl, struct sftl_ios_scan *ios)
{
	struct { struct sftl_ios_block *blk; u32 cursor, left; } slot[SFTL_IOS_STREAMS] = {};
	u32 next = 0, filled = 0, applied = 0, mono = 0, i;
	u64 max_end = 0;
	bool stopped = false;
	int ret;

	sort(ios->blocks, ios->nr_blocks, sizeof(*ios->blocks), sftl_ios_block_compare, NULL);
	while (filled < min(ios->nr_blocks, SFTL_IOS_STREAMS) && next < ios->nr_blocks) {
		struct sftl_ios_block *blk = &ios->blocks[next++];

		if (blk->end < ios->threshold)
			continue;
		slot[filled].blk = blk;
		slot[filled].cursor = blk->first;
		slot[filled++].left = blk->nr;
	}
	for (;;) {
		const struct sftl_ios_run *run;
		struct sftl_ios_block *blk;
		u64 best = U64_MAX;
		int pick = -1;
		u32 key;

		for (i = 0; i < SFTL_IOS_STREAMS; i++)
			if (slot[i].left && ios->runs[slot[i].cursor].seq < best) {
				best = ios->runs[slot[i].cursor].seq;
				pick = i;
			}
		if (pick < 0)
			break;
		run = &ios->runs[slot[pick].cursor];
		blk = slot[pick].blk;
		key = run->key;
		if (key < 0xffff0000 && run->seq < max_end) {
			mono++;
			if (!blk->closed)
				key = SFTL_TOK_UECC;
		}
		if (run->seq >= blk->end) {
			ret = -EBADMSG;
			return ret;
		} else if (run->seq <= ios->threshold) {
			if (key != SFTL_TOK_UECC && key != SFTL_TOK_BLANK && applied) {
				ret = -EBADMSG;
				return ret;
			}
		} else if (key < 0xffff0000) {
			if (!stopped) {
				ret = sftl_replace(sftl, key, run->count, run->address);
				if (ret)
					return ret;
				applied++;
			}
		} else if (key == SFTL_TOK_UECC) {
			if (!test_bit(blk->block, sftl->torn)) {
				__set_bit(blk->block, sftl->torn);
				sftl->nr_torn++;
			}
			if (!stopped && next >= ios->nr_blocks) {
				stopped = true;
			}
		} else if (key == SFTL_TRIM) {
			if (!stopped) {
				ret = sftl_ios_trim(sftl, run->address);
				if (ret)
					return ret;
			}
		}
		if (key < 0xffff0000)
			max_end = max(max_end, run->seq + run->count);
		slot[pick].cursor++;
		if (--slot[pick].left)
			continue;
		if (blk->runtime_data && !stopped) {
			u32 block = blk->block;
			u8 role = sftl->roles[block];

			/* The BTOC closed a block that the older table may still
			 * describe as free. Every data run was applied above.
			 */
			if (role <= SFTL_OPEN_DATA || role == SFTL_DIRTY_FREE) {
				__set_bit(block, sftl->pool->runtime_data);
				sftl_set_role(sftl, block, SFTL_CLOSED_DATA);
				sftl->block_flags[block] = blk->flags;
			}
		}
		if (next >= ios->nr_blocks)
			continue;
		while (next < ios->nr_blocks && ios->blocks[next].end < ios->threshold)
			next++;
		if (next < ios->nr_blocks) {
			slot[pick].blk = &ios->blocks[next];
			slot[pick].cursor = ios->blocks[next].first;
			slot[pick].left = ios->blocks[next++].nr;
		}
	}
	sftl->nr_equal = mono;
	return 0;
}

/* 0x80dd65e4: remove every still-mapped block from the scanned type-3/6
 * set after replay of both data and trims, including cross-superblock runs.
 */
static void sftl_retire_boot_data(struct apple_sftl *sftl)
{
	u32 block;

	for_each_set_bit(block, sftl->pool->boot_retired, sftl_data_limit(sftl)) {
		u8 role = sftl->roles[block];

		if (sftl->pool->valid[block] || sftl->tolerated || test_bit(block, sftl->reserved) ||
		    test_bit(block, sftl->vfl_reserved) || role == 5 ||
		    role == SFTL_CONTEXT || role == 8 || role > SFTL_DIRTY_FREE) {
			__clear_bit(block, sftl->pool->boot_retired);
			continue;
		}
		sftl_set_role(sftl, block, SFTL_DIRTY_FREE);
		/* A verified old BTOC supplies the effective flags during certification. */
		sftl->block_flags[block] = 0;
	}
}

static int sftl_ios_scan_block(struct apple_sftl *sftl, struct sftl_ios_scan *ios,
			       const u8 *head, u32 block, u64 *floor)
{
	u32 pages, stride = sftl_stride(sftl);
	bool unread = test_bit(block, sftl->head_unread), tail_checked = false;
	enum sftl_ios_page state;
	unsigned int chunk;
	u8 summary[SFTL_META];
	int ret;

	ios->block_high = 0;
	if (!sftl->lanes[block] || (!unread && head[0] != 1 && head[0] != 2))
		return 0;
	pages = hweight16(sftl->lanes[block]) * sftl->geo->pages;
	/* s_cxt_scan_diff: a good last chunk of type 0x1c closes the block. */
	ret = sftl_ios_read(sftl, block * stride + (pages - 1) * 4, &state, &chunk, &tail_checked);
	if (ret)
		return ret;
	if (state == SFTL_IOS_META && sftl->oob[3 * SFTL_META] == 0x1c &&
	    get_unaligned_le32(sftl->oob + 3 * SFTL_META + 8) < 0xfffffffe) {
		if (unread) {
			memcpy(summary, sftl->oob, sizeof(summary));
			head = summary;
		}
		ret = sftl_footer(sftl, head, block, pages, NULL, floor, ios, tail_checked);
		if (ret)
			return ret;
		if (sftl->pool) {
			sftl->pool->media_high[block] = ios->block_high;
			__set_bit(block, sftl->pool->boot_retired);
		}
		return 0;
	}
	/* A first page that did not read: type 2 or 9, not replayed. */
	if (unread)
		return 0;
	ret = sftl_ios_open(sftl, ios, head, block, pages);
	if (ret)
		return ret;
	/* An unclosed saved stream keeps its owner. The other open-scan
	 * entries are type 6 and will never be appended to.
	 */
	if (sftl->pool) {
		sftl->pool->media_high[block] = ios->block_high;
		sftl->pool->media_kind[block] = SFTL_MEDIA_OPEN;
		if (sftl->roles[block] != SFTL_OPEN_DATA)
			__set_bit(block, sftl->pool->boot_retired);
	}
	return 0;
}

/* The journal on profiles that replay as 12H321 does (ios_replay). */
static int sftl_journal_ios(struct apple_sftl *sftl, const u8 *heads)
{
	struct sftl_ios_scan ios = {};
	u64 floor = sftl->checkpoint_sequence;
	u32 block, next = 1;
	int ret;

	ios.threshold = sftl->context.count ?
		sftl->context.items[0].stamp & SFTL_SEQUENCE : sftl->checkpoint_sequence;
	ios.blocks = kvzalloc(array_size(sftl->geo->subblocks, sizeof(*ios.blocks)), GFP_KERNEL);
	if (!ios.blocks)
		return -ENOMEM;
	for (block = 1; block < sftl->geo->subblocks; block++) {
		if (block >= next && sftl_can_prefetch(sftl))
			next = sftl_prefetch_blocks(sftl, block, heads);
		ret = sftl_ios_scan_block(sftl, &ios, heads + block * SFTL_META, block,
					  &floor);
		if (ret)
			goto out;
	}
	ret = sftl_ios_replay(sftl, &ios);
	if (ret)
		goto out;
	if (sftl->pool)
		sftl_retire_boot_data(sftl);
	/* Every sequence on the medium stays used; iOS accepts the gaps. */
	sftl->journal_sequence = max(floor, ios.high);
	sftl->sequence = sftl->journal_sequence;
out:
	kvfree(ios.runs);
	kvfree(ios.blocks);
	return ret;
}

static int sftl_journal(struct apple_sftl *sftl, const u8 *heads, struct sftl_records *journal)
{
	u64 floor = sftl->checkpoint_sequence, expected = floor + 1;
	u32 nr_context = journal->count;
	u32 block, position, i, pages, stride = sftl_stride(sftl);
	unsigned int chunk;
	int ret;

	if (sftl->geo->ios_replay)
		return sftl_journal_ios(sftl, heads);

	for (block = 1; block < sftl->geo->subblocks; block++) {
		const u8 *head = heads + block * SFTL_META;
		bool complete_prefix = true, partial_footer = false, torn = false;
		u64 base = sftl_sequence(head), next = base, last = 0;

		if (head[0] != 1 && head[0] != 2)
			continue;
		pages = hweight16(sftl->lanes[block]) * sftl->geo->pages;
		ret = sftl_read_open(sftl, block * stride + (pages - 1) * sftl->lpp, &chunk);
		if (ret && ret != -EBADMSG) {
			goto out;
		}
		if (!ret && sftl->oob[0] == 0x1c) {
			ret = sftl_footer(sftl, head, block, pages, journal, &floor, NULL, true);
			if (ret)
				goto out;
			continue;
		}
		/* A full block of records needs a summary. A last page that is
		 * torn is found by the scan below.
		 */
		if (!ret && !sftl_erased(sftl->oob, sftl->osize)) {
			for (chunk = 0; chunk < sftl->lpp; chunk++)
				if (!sftl_journal_meta(sftl, sftl->oob + chunk * SFTL_META))
					break;
			if (chunk == sftl->lpp) {
				ret = -EBADMSG;
				goto out;
			}
		}
		for (position = 0; position < pages; position++) {
			bool erased, records;

			ret = sftl_read_open(sftl, block * stride + position * sftl->lpp, &chunk);
			if (ret && ret != -EBADMSG)
				goto out;
			erased = !ret && sftl_erased(sftl->oob, sftl->osize);
			if (erased && !sftl_erased(sftl->page, sftl->psize))
				ret = -EBADMSG;
			records = !ret && !erased && sftl->oob[0] != 0x1c;
			for (chunk = 0; records && chunk < sftl->lpp; chunk++)
				if (!sftl_journal_meta(sftl, sftl->oob + chunk * SFTL_META))
					ret = -EBADMSG;
			/* Nothing may follow a torn page in its block. */
			if (torn && (ret || !erased)) {
				ret = -EBADMSG;
				goto out;
			}
			if (ret) {

				ret = sftl_note_torn(sftl, block, last);
				if (ret) {
					goto out;
				}
				torn = true;
				complete_prefix = false;
				continue;
			}
			for (chunk = 0; records && chunk < sftl->lpp; chunk++)
				last = max(last, sftl_sequence(sftl->oob + chunk * SFTL_META));
			if (erased && !partial_footer)
				complete_prefix = false;
			if (records && (sftl->geo->summary_sequences ||
					position < pages - SFTL_FOOTER_CHUNKS / sftl->lpp)) {
				for (chunk = 0; chunk < sftl->lpp; chunk++) {
					const u8 *meta = sftl->oob + chunk * SFTL_META;
					u64 sequence = sftl_sequence(meta);

					if (meta[0] != 1 || meta[1] || sequence < next ||
					    !sftl_user_epoch_valid(sftl, meta, sequence))
						complete_prefix = false;
					/* A checkpoint occupies its own sequence numbers between pages. */
					if (complete_prefix && sequence > next &&
					    (!position || chunk || !sftl_context_gap(sftl, journal,
										   nr_context, next, sequence)))
						complete_prefix = false;
					next = sequence + 1;
				}
			}
			/* A closing footer may follow a checkpoint that consumed
			 * sequences between two data pages in the same block. Match
			 * its span to the observed data, including that interval.
			 */
			if (sftl->oob[0] == 0x1c) {
				if (!complete_prefix ||
				    !sftl_partial_footer(sftl, head, position, pages,
							 next - base)) {
					ret = -EBADMSG;
					goto out;
				}
				partial_footer = true;
				continue;
			}
			if (partial_footer && !sftl_erased(sftl->oob, sftl->osize)) {
				ret = -EBADMSG;
				goto out;
			}
			for (chunk = 0; chunk < sftl->lpp; chunk++) {
				ret = sftl_add_journal(sftl, journal, sftl->oob + chunk * SFTL_META,
						       block * stride + position * sftl->lpp + chunk,
						       sftl->checkpoint_sequence);
				if (ret)
					goto out;
			}
		}
	}
	sort(journal->items, journal->count, sizeof(*journal->items), sftl_record_compare, NULL);
	if (sftl->geo->equal_sequences)
		sftl_order_equal(sftl, heads, journal);
	for (i = 0; i < journal->count; i++) {
		const struct sftl_record *record = &journal->items[i];
		const struct sftl_record *prev = i ? &journal->items[i - 1] : NULL;
		u64 sequence = record->stamp & SFTL_SEQUENCE;

		ret = -EBADMSG;
		if (sequence == expected + sftl->lpp && sftl_take_torn(sftl, expected - 1))
			expected = sequence;
		/*
		 * 12H321 on the iPhone 5 can repeat a sequence: the first boot
		 * after iOS had written for hours met two records with the same
		 * one. iOS replays block by block, so the record of the later
		 * block (sftl_order_equal) is applied last. Only on profiles that
		 * say so; the P105 profiles still refuse a repeat.
		 */
		if (sftl->geo->equal_sequences && prev &&
		    sequence == (prev->stamp & SFTL_SEQUENCE)) {
			sftl->nr_equal++;
		} else if (sequence != expected++) {
			goto out;
		}
		/* Context and summary chunks, and padding, map nothing. */
		if (sftl_kind(record) == 0x1f || sftl_kind(record) == 0x1c ||
		    record->key == SFTL_PAD)
			continue;
		if (sftl_kind(record) == 2 && record->key == SFTL_TRIM) {
			const u8 *payload;
			u32 count, offset;

			/* Flag 1 may mark a relocated TRIM. Applying its
			 * unverified payload could discard newer data; a
			 * missed TRIM leaves data in filesystem-free LBAs.
			 */
			if (sftl_flags(record) == 1)
				continue;
			ret = sftl_read_address(sftl, record->address, &chunk);
			if (ret)
				goto out;
			ret = -EBADMSG;
			if (sftl_stamp(sftl->oob + chunk * SFTL_META) != record->stamp ||
			    get_unaligned_le32(sftl->oob + chunk * SFTL_META + 8) != record->key) {
				goto out;
			}
			payload = sftl->page + chunk * SFTL_CHUNK;
			count = get_unaligned_le32(payload);
			if (count > (SFTL_CHUNK - 4) / 8) {
				goto out;
			}
			for (offset = 0; offset < count; offset++) {
				u32 start = get_unaligned_le32(payload + 4 + offset * 8);
				u32 length = get_unaligned_le32(payload + 8 + offset * 8);

				if (!length)
					continue;
				ret = sftl_replace(sftl, start, length, SFTL_UNMAPPED);
				if (ret)
					goto out;
			}
		} else {
			ret = sftl_replace(sftl, record->key, 1, record->address);
			if (ret)
				goto out;
		}
		sftl->sequence = sequence;
	}
	sftl->journal_sequence = expected - 1;
	/* A torn page after the last record keeps its sequences reserved. */
	if (sftl_take_torn(sftl, sftl->journal_sequence) && floor <= sftl->journal_sequence + sftl->lpp)
		sftl->journal_sequence += sftl->lpp;
	sftl->sequence = max(sftl->journal_sequence, floor);
	ret = 0;
out:
	return ret;
}

static void sftl_mark_mapped(struct apple_sftl *sftl, unsigned long *blocks)
{
	struct rb_node *node;
	u32 block;

	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);
		u32 end;

		if (run->provider == SFTL_UNMAPPED)
			continue;
		end = (run->provider + run->end - run->start - 1) / sftl_stride(sftl);
		for (block = run->provider / sftl_stride(sftl); block <= end; block++)
			__set_bit(block, blocks);
	}
}

static void sftl_scan_reuse(struct apple_sftl *sftl);

/* Revisit every possible root, changed or unread head, and block whose
 * exclusive journal end could reach the selected generation's base. Open
 * blocks have an unbounded end in the iOS four-stream merge.
 */
static bool sftl_prune_needs_head(const struct apple_sftl *prior, u32 block)
{
	return prior->pool->media_kind[block] == SFTL_MEDIA_OPEN ||
	       test_bit(block, prior->reserved) || test_bit(block, prior->head_unread) ||
	       test_bit(block, prior->pool->media_changed) ||
	       prior->pool->media_high[block] + 1 >=
		       (prior->context.items[0].stamp & SFTL_SEQUENCE);
}

static int sftl_load(struct apple_ppn *provider, struct apple_sftl **out, unsigned long deadline,
		     const struct apple_sftl *prior, bool defer_reclaim, u8 **prune_heads)
{
	struct apple_sftl *sftl;
	const struct sftl_geometry *geo = NULL;
	struct sftl_records journal = {};
	ktime_t start = ktime_get(), vfl, heads_done, context, replay, end;
	u8 *heads;
	u32 block, next = 1;
	unsigned int chunk;
	int ret;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!provider || !provider->ops || !provider->ops->read_page)
		return -EOPNOTSUPP;
	for (block = 0; block < ARRAY_SIZE(sftl_geometries); block++) {
		const struct sftl_geometry *g = sftl_geometries[block];

		if (provider->buses == g->buses && provider->caus == g->caus &&
		    provider->blocks == g->blocks && provider->pages == g->pages &&
		    (provider->page_size ? provider->page_size : APPLE_PPN_PAGE_SIZE) ==
		    g->lpp * SFTL_CHUNK)
			geo = g;
	}
	if (!geo)
		return -EOPNOTSUPP;
	sftl = kzalloc(sizeof(*sftl), GFP_KERNEL);
	if (!sftl)
		return -ENOMEM;
	sftl->load_deadline = deadline;
	sftl->ppn = provider;
	sftl->geo = geo;
	sftl->lpp = geo->lpp;
	sftl->psize = geo->lpp * SFTL_CHUNK;
	sftl->osize = geo->lpp * SFTL_META;
	sftl->runs = RB_ROOT;
	sftl->append_block = U32_MAX;
	sftl->next_candidate = 1;
	sftl->spare = U32_MAX;
	sftl->rcache_addr = U32_MAX;
	mutex_init(&sftl->lock);
	init_waitqueue_head(&sftl->gc_wait);
	sftl->page = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	heads = kcalloc(geo->blocks, SFTL_META, GFP_KERNEL);
	if (!sftl->page || !heads) {
		ret = -ENOMEM;
		goto failed;
	}
	memset(heads, 0xff, geo->blocks * SFTL_META);
	ret = sftl_vfl(sftl);
	if (ret) {
		goto failed;
	}
	/* For the pre-erase prune comparison the last complete load supplies
	 * sequence bounds. Re-read all possible roots, changed blocks and
	 * anything that could participate in replay. This temporary map is
	 * never adopted. A full reopen discovers all owners afresh.
	 */
	vfl = ktime_get();
	for (block = 1; block < geo->subblocks; block++) {
		if (!sftl->lanes[block])
			continue;
		if (!prior && block >= next && sftl_can_prefetch(sftl))
			next = sftl_prefetch_blocks(sftl, block, NULL);
		if (prior && !sftl_prune_needs_head(prior, block))
			continue;
		ret = sftl_read_open(sftl, block * sftl_stride(sftl), &chunk);
		if (ret && ret != -EBADMSG) {
			goto failed;
		}
		/* A torn first page is scanned as an open block with no records. */
		if (ret || (sftl_erased(sftl->oob, sftl->osize) &&
			    !sftl_erased(sftl->page, sftl->psize))) {
			/* 12H321 types it 2 (uECC) or 9 (blank status); only a
			 * summary in its last page brings it into replay.
			 */
			if (geo->ios_replay) {
				__set_bit(block, sftl->head_unread);
				continue;
			}
			memset(heads + block * SFTL_META, 0, SFTL_META);
			heads[block * SFTL_META] = 1;
			continue;
		}
		if (sftl_erased(sftl->oob, sftl->osize)) {
			__set_bit(block, sftl->candidates);
		} else if (sftl->oob[0] == 0x1f || sftl->oob[0] == 1 || sftl->oob[0] == 2) {
			memcpy(heads + block * SFTL_META, sftl->oob, SFTL_META);
		} else if (geo->ios_replay) {
			/* s_cxt_scan_diff logs the type and makes the block type 2. */
			__set_bit(block, sftl->head_unread);
		} else {
			ret = -EOPNOTSUPP;
			goto failed;
		}
	}
	heads_done = ktime_get();
	if (!deadline && geo->n42_install) {
		struct apple_sftl_btoc_audit audit;

		sftl_btoc_audit_locked(sftl, &audit);
	}
	if (reclaim && geo->n42_install && sftl_writer_enabled(sftl) &&
	    !sftl->vfl_degraded && provider->ops->erase_block) {
		sftl->pool = kvzalloc(sizeof(*sftl->pool), GFP_KERNEL);
		if (!sftl->pool) {
			ret = -ENOMEM;
			goto failed;
		}
	}
	ret = sftl_context(sftl, heads, &journal);
	if (ret) {
		goto failed;
	}
	if (sftl->pool && (!sftl->native_context || sftl->context_degraded)) {
		kvfree(sftl->pool);
		sftl->pool = NULL;
	}
	/* Pruning needs an independent selection and the complete list of
	 * exclusive fallback sites. The GC decoder checks the live map and
	 * journal separately before the first erase.
	 */
	if (prune_heads) {
		kvfree(journal.items);
		*prune_heads = heads;
		sftl_free_windows(sftl);
		*out = sftl;
		return 0;
	}
	if (sftl->pool) {
		struct rb_node *node;

		for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
			struct sftl_run *run = rb_entry(node, struct sftl_run, node);

			sftl_count_range(sftl, run->provider, run->end - run->start, true);
		}
	}
	/* A map entry superseded by journal replay still belongs to the saved map. */
	context = ktime_get();
	ret = sftl_journal(sftl, heads, &journal);
	if (ret) {
		goto failed;
	}
	/*
	 * Keep writes fenced until the block layer validates the LwVM entries.
	 */
	if (sftl->geo->n42_install && sftl_writer_enabled(sftl)) {
		sftl->write_fenced = true;
		sftl->write_fence_start = 0;
		sftl->write_fence_end = 0;
		sftl->nr_write_fence_more = 0;
	}
	replay = ktime_get();
	if (defer_reclaim && sftl->pool) {
		sftl->reuse_scan_pending = true;
	} else if (!deadline && sftl->pool) {
		mutex_lock(&sftl->lock);
		sftl_scan_reuse(sftl);
		mutex_unlock(&sftl->lock);
	}
	kvfree(journal.items);
	kfree(heads);
	sftl_free_windows(sftl);
	end = ktime_get();
	pr_info("apple-sftl: load ms vfl=%lld heads=%lld context=%lld replay=%lld reclaim=%lld total=%lld\n",
		ktime_ms_delta(vfl, start), ktime_ms_delta(heads_done, vfl),
		ktime_ms_delta(context, heads_done), ktime_ms_delta(replay, context),
		ktime_ms_delta(end, replay), ktime_ms_delta(end, start));
	*out = sftl;
	return 0;
failed:
	kvfree(journal.items);
	kfree(heads);
	apple_sftl_free(sftl);
	return ret;
}

int apple_sftl_load(struct apple_ppn *provider, struct apple_sftl **out)
{
	return sftl_load(provider, out, 0, NULL, false, NULL);
}
EXPORT_SYMBOL_GPL(apple_sftl_load);

int apple_sftl_load_disk(struct apple_ppn *provider, struct apple_sftl **out)
{
	return sftl_load(provider, out, 0, NULL, true, NULL);
}

void apple_sftl_free(struct apple_sftl *sftl)
{
	unsigned int i;

	if (!sftl)
		return;
	if (sftl->gc_task)
		kthread_stop(sftl->gc_task);
	sftl_free_windows(sftl);
	sftl_clear_runs(sftl);
	kvfree(sftl->footer);
	kfree(sftl->next_stripe);
	kvfree(sftl->stage);
	kvfree(sftl->rcache);
	for (i = 0; i < ARRAY_SIZE(sftl->read_data); i++)
		kfree(sftl->read_data[i]);
	kvfree(sftl->move);
	kvfree(sftl->context.items);
	kvfree(sftl->closed_user_seq);
	kvfree(sftl->pool);
	kfree(sftl->page);
	kfree(sftl);
}
EXPORT_SYMBOL_GPL(apple_sftl_free);

/* Caller holds sftl->lock. The page at @address into the read cache. */
static int sftl_read_cached(struct apple_sftl *sftl, u32 address, unsigned int *chunk,
			    const u8 **page, const u8 **oob)
{
	unsigned int bus, cau, block, pg;
	u32 base = round_down(address, sftl->lpp);
	int ret;

	if (!READ_ONCE(read_cache)) {
		ret = sftl_read_address(sftl, address, chunk);
		*page = sftl->page;
		*oob = sftl->oob;
		return ret;
	}
	if (!sftl->rcache) {
		sftl->rcache = kvmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
		if (!sftl->rcache) {
			ret = sftl_read_address(sftl, address, chunk);
			*page = sftl->page;
			*oob = sftl->oob;
			return ret;
		}
		sftl->rcache_addr = U32_MAX;
	}
	*page = sftl->rcache;
	*oob = sftl->rcache_oob;
	if (sftl->rcache_addr == base) {
		*chunk = address % sftl->lpp;
		read_cache_hits++;
		return 0;
	}
	sftl->rcache_addr = U32_MAX;
	ret = sftl_translate(sftl, address, &bus, &cau, &block, &pg, chunk);
	if (!ret)
		ret = sftl_read_page(sftl, bus, cau, block, pg, false,
				     sftl->rcache, sftl->rcache_oob);
	if (ret)
		return ret;
	sftl->rcache_addr = base;
	read_cache_misses++;
	return 0;
}

int apple_sftl_read(struct apple_sftl *sftl, u32 logical_page, u8 *data)
{
	struct sftl_run *run;
	unsigned int chunk;
	u32 address;
	const u8 *meta, *page, *oob;
	int ret = 0;

	if (!sftl || !data || logical_page >= sftl->geo->lpages)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	sftl->last_io = jiffies;
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	run = sftl_find(sftl, logical_page);
	if (!run) {
		ret = -EBADMSG;
		goto failed;
	}
	if (run->provider == SFTL_UNMAPPED) {
		memset(data, 0, SFTL_CHUNK);
		goto out;
	}
	address = run->provider + logical_page - run->start;
	ret = sftl_read_cached(sftl, address, &chunk, &page, &oob);
	if (ret) {
		goto failed;
	}
	meta = oob + chunk * SFTL_META;
	if ((meta[0] != 1 && meta[0] != 2) || get_unaligned_le32(meta + 8) != logical_page) {
		ret = -EBADMSG;
		goto failed;
	}
	memcpy(data, page + chunk * SFTL_CHUNK, SFTL_CHUNK);
	goto out;
failed:
	sftl->rcache_addr = U32_MAX;
	sftl->failed = true;
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_read);

/* Adjacent logical destinations in a single mapped row. The physical key sorts by bus, then by
 * block and page, alternating CAUs for the same page index. N42 has one CE per bus and no host plane field.
 */
struct sftl_read_ref {
	u16 bus, cau, block, page;
	unsigned int index;
	u16 chunk, chunks;
};

static int sftl_cmp_read_ref(const void *a, const void *b)
{
	const struct sftl_read_ref *x = a, *y = b;

	if (x->bus != y->bus)
		return (int)x->bus - y->bus;
	if (x->block != y->block)
		return (int)x->block - y->block;
	if (x->page != y->page)
		return (int)x->page - y->page;
	return (int)x->cau - y->cau;
}

struct sftl_read_slot {
	unsigned int first, end;
	u8 oob[APPLE_PPN_OOB_SIZE];
};

struct sftl_read_range {
	unsigned int next, end;
};

/* Fill one bus's part of a command. All chunks referencing a row share
 * its data and OOB, including chunks far apart in the original request.
 */
static int sftl_collect_rows(struct sftl_read_range *range, const struct sftl_read_ref *refs,
			     struct apple_ppn_read *pages, struct sftl_read_slot *slots, u8 **buffers,
			     unsigned int *nr_buffers, apple_sftl_read_target target, void *priv)
{
	unsigned int n = 0;

	while (range->next < range->end && n < APPLE_PPN_READ_MAX_PER_BUS) {
		const struct sftl_read_ref *r = &refs[range->next];
		struct apple_ppn_read *p = &pages[n];
		struct sftl_read_slot *slot = &slots[n];

		slot->first = range->next++;
		while (range->next < range->end && !sftl_cmp_read_ref(r, &refs[range->next]))
			range->next++;
		slot->end = range->next;
		p->bus = r->bus;
		p->cau = r->cau;
		p->block = r->block;
		p->page = r->page;
		p->oob = slot->oob;
		memset(p->target, 0, sizeof(p->target));
		if (target) {
			unsigned int seen = 0, k, c;

			for (k = slot->first; k < slot->end; k++)
				for (c = 0; c < refs[k].chunks; c++) {
					unsigned int piece = refs[k].chunk + c;

					p->target[piece] = seen & BIT(piece) ? NULL :
							   target(priv, refs[k].index + c);
					seen |= BIT(piece);
				}
		}
		p->data = NULL;
		if (!p->target[0] || !p->target[1] || !p->target[2] || !p->target[3]) {
			/* A direct row consumes no slot. Retain only as many
			 * buffers as one command has needed at the same time.
			 */
			u8 **buf = &buffers[(*nr_buffers)++];

			if (!*buf) {
				*buf = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_NOIO);
				if (!*buf)
					return -ENOMEM;
			}
			p->data = *buf;
		}
		n++;
	}
	return n;
}

static int sftl_scatter_rows(struct apple_sftl *sftl, const struct sftl_read_ref *refs,
			     const struct apple_ppn_read *pages, const struct sftl_read_slot *slots,
			     unsigned int n, const u32 *logical, apple_sftl_copy_chunk copy,
			     void *priv)
{
	unsigned int i, k;

	for (i = 0; i < n; i++) {
		const struct apple_ppn_read *p = &pages[i];

		/* 42 and 44 still carry valid data. A clean or uECC result
		 * for a mapped user page cannot satisfy this request.
		 */
		if (p->ret || (p->status != 0x40 && p->status != 0x42 && p->status != 0x44))
			return p->ret ?: -EBADMSG;
		for (k = slots[i].first; k < slots[i].end; k++) {
			const struct sftl_read_ref *r = &refs[k];
			unsigned int c;

			for (c = 0; c < r->chunks; c++) {
				unsigned int chunk = r->chunk + c, index = r->index + c;
				const u8 *meta = p->oob + chunk * SFTL_META;

				if ((meta[0] != 1 && meta[0] != 2) ||
				    get_unaligned_le32(meta + 8) != logical[index])
					return -EBADMSG;
				if (!p->target[chunk])
					copy(priv, index, p->data + chunk * SFTL_CHUNK);
			}
		}
	}
	return 0;
}

struct sftl_completed_read {
	struct apple_sftl *sftl;
	struct sftl_read_ref *refs;
	struct apple_ppn_read *pages;
	struct sftl_read_slot *slots;
	const u32 *logical;
	apple_sftl_copy_chunk copy;
	void *priv;
	unsigned int n;
	int ret;
};

static void sftl_scatter_completed(void *priv)
{
	struct sftl_completed_read *done = priv;

	if (!done->n)
		return;
	done->ret = sftl_scatter_rows(done->sftl, done->refs, done->pages, done->slots,
				      done->n, done->logical, done->copy, done->priv);
	done->n = 0;
}

int apple_sftl_read_targets(struct apple_sftl *sftl, const u32 *logical, unsigned int count,
			    apple_sftl_copy_chunk copy, apple_sftl_read_target target, void *priv)
{
	struct sftl_completed_read done = { .sftl = sftl, .logical = logical, .copy = copy, .priv = priv };
	unsigned int banks, bank = 0;
	struct sftl_read_range bus[2] = {};
	struct apple_ppn_read *pages = NULL;
	struct sftl_read_slot *slots = NULL;
	struct sftl_read_ref *refs;
	struct sftl_run *run = NULL;
	unsigned int i, used = 0, cap = 0;
	int ret = 0;

	if (!sftl || !logical || !count || !copy)
		return -EINVAL;
	if (count == 1 || !sftl->ppn->ops->read_pages)
		return -EOPNOTSUPP;
	refs = kvmalloc_array(count, sizeof(*refs), GFP_NOIO);
	if (!refs)
		return -ENOMEM;
	mutex_lock(&sftl->lock);
	sftl->last_io = jiffies;
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < count; ) {
		unsigned int b, cau, block, page, chunk, chunks = 1;

		if (logical[i] >= sftl->geo->lpages) {
			ret = -EINVAL;
			goto out;
		}
		if (!run || logical[i] < run->start || logical[i] >= run->end)
			run = sftl_find(sftl, logical[i]);
		if (!run) {
			ret = -EBADMSG;
			goto out;
		}
		if (run->provider == SFTL_UNMAPPED) {
			copy(priv, i++, NULL);
			continue;
		}
		ret = sftl_translate(sftl, run->provider + logical[i] - run->start,
				     &b, &cau, &block, &page, &chunk);
		if (ret)
			goto out;
		/* A run maps linearly. Translate and sort the normal four
		 * consecutive chunks once, preserving fragmented destinations.
		 */
		while (chunks < 4 - chunk && chunks < count - i &&
		       logical[i + chunks] == logical[i] + chunks &&
		       logical[i + chunks] < run->end && logical[i + chunks] < sftl->geo->lpages)
			chunks++;
		refs[used++] = (struct sftl_read_ref) {
			.bus = b, .cau = cau, .block = block, .page = page,
			.index = i, .chunk = chunk, .chunks = chunks,
		};
		bus[b].end++;
		i += chunks;
	}
	if (!used)
		goto out;
	sort(refs, used, sizeof(*refs), sftl_cmp_read_ref, NULL);
	if (!sftl_cmp_read_ref(&refs[0], &refs[used - 1])) {
		ret = -EOPNOTSUPP;	/* Let the caller use the K7 cache. */
		goto out;
	}
	bus[1].next = bus[0].end;
	bus[1].end = used;
	cap = min(used, 2U * APPLE_PPN_READ_MAX_PER_BUS);
	banks = sftl->ppn->ops->read_pages_overlap &&
		max(bus[0].end, bus[1].end - bus[1].next) > APPLE_PPN_READ_MAX_PER_BUS ? 2 : 1;
	if (!sftl->ppn->ops->read_pages_overlap)
		target = NULL;
	done.refs = refs;
	pages = kvcalloc(cap * banks, sizeof(*pages), GFP_NOIO);
	slots = kvmalloc_array(cap * banks, sizeof(*slots), GFP_NOIO);
	if (!pages || !slots) {
		ret = -ENOMEM;
		goto out;
	}
	while (bus[0].next < bus[0].end || bus[1].next < bus[1].end) {
		unsigned int off = bank * cap;
		u8 **buffers = &sftl->read_data[bank * 2 * APPLE_PPN_READ_MAX_PER_BUS];
		unsigned int nr_buffers = 0;
		int n0, n1;

		n0 = sftl_collect_rows(&bus[0], refs, pages + off, slots + off,
				       buffers, &nr_buffers, target, priv);
		if (n0 < 0) {
			ret = n0;
			break;
		}
		n1 = sftl_collect_rows(&bus[1], refs, pages + off + n0, slots + off + n0,
				       buffers, &nr_buffers, target, priv);
		if (n1 < 0) {
			ret = n1;
			break;
		}
		if (sftl->ppn->ops->read_pages_overlap)
			ret = sftl->ppn->ops->read_pages_overlap(sftl->ppn->priv, pages + off, n0 + n1,
								 done.n ? sftl_scatter_completed : NULL, &done);
		else
			ret = apple_sftl_provider_read_pages(sftl->ppn, pages + off, n0 + n1);
		sftl_scatter_completed(&done); /* early provider failure can skip the callback */
		if (ret || done.ret)
			break;
		done.pages = pages + off;
		done.slots = slots + off;
		done.n = n0 + n1;
		if (banks == 1) {
			sftl_scatter_completed(&done);
			if (done.ret)
				break;
		} else {
			bank ^= 1;
		}
	}
	sftl_scatter_completed(&done);
	ret = done.ret ?: ret;
out:
	mutex_unlock(&sftl->lock);
	kvfree(slots);
	kvfree(pages);
	kvfree(refs);
	return ret;
}
int apple_sftl_read_multi(struct apple_sftl *sftl, const u32 *logical, unsigned int count,
			  apple_sftl_copy_chunk copy, void *priv)
{
	return apple_sftl_read_targets(sftl, logical, count, copy, NULL, priv);
}
EXPORT_SYMBOL_GPL(apple_sftl_read_multi);

/* Caller holds sftl->lock. Every candidate is checked in full before use. */
static int sftl_hold_context(struct apple_sftl *sftl, bool certify);

static void sftl_gc_wake(struct apple_sftl *sftl)
{
	atomic_set(&sftl->gc_wake, 1);
	wake_up(&sftl->gc_wait);
}

/* Leave cold fallback generations pinned until a writer needs capacity. */
static void sftl_request_prune(struct apple_sftl *sftl)
{
	if (sftl->gc_task && sftl->pool->nr_fallback_sites && !sftl->prune_requested) {
		sftl->prune_requested = true;
		sftl_gc_wake(sftl);
	}
}

static int sftl_prune_fallbacks(struct apple_sftl *sftl);

static bool sftl_prune_ready(struct apple_sftl *sftl)
{
	return sftl->prune_requested && sftl->append_block == U32_MAX &&
	       !sftl->pool->gc_count && sftl->pool->nr_fallback_sites;
}

/* The host owns both I/O locks. Service pressure here before failing its
 * write. A verified reopen replaces the pool, including the context site.
 */
static int sftl_prune_for_write(struct apple_sftl *sftl)
{
	int ret;

	sftl->prune_requested = false;
	ret = sftl_prune_fallbacks(sftl);
	return ret ?: sftl_hold_context(sftl, true);
}

static int sftl_writer_prepare(struct apple_sftl *sftl, bool host_write)
{
	u32 block;
	int ret;

	if (sftl->vfl_degraded || sftl->context_degraded || !sftl_writer_enabled(sftl) ||
	    !sftl->ppn->ops->program_page)
		return -EROFS;
	if (!sftl->writer_prepared && sftl->journal_sequence != sftl->sequence)
		return -EOPNOTSUPP;
	if (sftl->reuse_scan_pending)
		sftl_scan_reuse(sftl);
	if (sftl->pool) {
		ret = sftl_hold_context(sftl, true);
		if (ret == -ENOSPC) {
			sftl_request_prune(sftl);
			/* Checkpoint preparation already holds sftl_save_lock. */
			if (host_write && sftl_prune_ready(sftl))
				ret = sftl_prune_for_write(sftl);
		}
		if (ret)
			return ret;
	}
	if (sftl->writer_prepared)
		return 0;
	sftl->footer = kvzalloc(SFTL_FOOTER_BYTES, GFP_KERNEL);
	sftl->stage = kvmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	sftl->move = kvmalloc(APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	if (!sftl->footer || !sftl->stage || !sftl->move)
		return -ENOMEM;
	for (block = 0; block < sftl->geo->blocks; block++)
		if (test_bit(block, sftl->reserved) || test_bit(block, sftl->vfl_reserved) ||
		    block >= sftl->geo->subblocks)
			__set_bit(block, sftl->used);
	__set_bit(0, sftl->used);
	sftl_mark_mapped(sftl, sftl->used);
	/* Move live data out of torn blocks before the first new write, or,
	 * where the native FTL leaves them in place, never write to them.
	 */
	for_each_set_bit(block, sftl->torn, sftl->geo->blocks) {
		__set_bit(block, sftl->used);
		__set_bit(block, sftl->abandoned);
		if (!sftl->geo->torn_in_place)
			sftl->evacuate = true;
	}
	sftl->writer_prepared = true;
	return 0;
}

/* Caller holds the live map lock or owns an unpublished cold loader. */
static void sftl_copy_map(struct apple_sftl *sftl, struct apple_sftl_snapshot *snapshot)
{
	struct rb_node *node;
	u32 i = 0;

	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		const struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		snapshot->runs[i++] = (struct apple_sftl_extent) {
			.logical = run->start, .length = run->end - run->start,
			.provider = run->provider,
		};
	}
	snapshot->nr_runs = sftl->nr_runs;
	snapshot->sequence = sftl->sequence;
	snapshot->journal_sequence = sftl->journal_sequence;
	snapshot->checkpoint_sequence = sftl->checkpoint_sequence;
	snapshot->subblocks = sftl->geo->subblocks;
	snapshot->stride = sftl_stride(sftl);
	snapshot->logical_pages = sftl->geo->lpages;
}

/* Every counted slot has a unique physical position in this BTOC. Equal
 * totals prove it accounts for every map reference, including the hidden tail.
 */
static u32 sftl_gc_mapped_run(struct apple_sftl *sftl, u32 key, u32 address, u32 length)
{
	u32 matched = 0;

	while (length) {
		const struct sftl_run *run = sftl_find(sftl, key);
		u32 n;

		if (!run)
			break;
		n = min(length, run->end - key);
		if (run->provider != SFTL_UNMAPPED && run->provider + key - run->start == address)
			matched += n;
		key += n;
		address += n;
		length -= n;
	}
	return matched;
}

/* The N42 transactional collector checks the BTOC against the map, then
 * reads the mapped chunks. Immediate erase still needs the old per-chunk
 * and replay-cutoff proof.
 */
static int sftl_verify_closed(struct apple_sftl *sftl, struct apple_sftl_gc_block *victim,
			      unsigned long deadline, bool relocate, u8 *footer,
			      u8 *media_flags)
{
	u32 first = victim->block * sftl_stride(sftl), capacity = sftl_slots(sftl, victim->lanes);
	u32 chunks, span, i, position = 0, previous_end = 0;
	unsigned int chunk;
	u8 trailer[SFTL_META];
	bool gc = relocate && media_flags && sftl->pool;
	u64 cutoff = sftl->checkpoint_start;
	u32 matched = 0;
	u64 base;
	int ret;

	ret = sftl_read_address(sftl, first + capacity - 4, &chunk);
	if (ret)
		return gc ? sftl_gc_read_error(victim->block, ret) : ret;
	memcpy(trailer, sftl->oob, SFTL_META);
	chunks = get_unaligned_le16(trailer + 12);
	if (media_flags && chunks == 0xffff)
		chunks = trailer[1] >> 1;
	span = get_unaligned_le32(trailer + 8);
	base = sftl_sequence(trailer);
	if (trailer[0] != 0x1c || chunks < 4 || chunks > sftl->geo->footer_max ||
	    chunks % 4 || trailer[1] >> 1 != chunks ||
	    (sftl->native_context && !media_flags &&
	     ((trailer[1] & 1) || sftl->block_flags[victim->block] != trailer[1])) ||
	    get_unaligned_le16(trailer + 14) != 0xffff || !base || !span ||
	    base + span > SFTL_SEQUENCE + 1)
		return gc ? gc_refuse_footer_header(victim->block, -EOPNOTSUPP) : -EOPNOTSUPP;
	if (!gc && base + span - 1 >= cutoff)
		return -EOPNOTSUPP;
	/* A replacement supersedes the selected map and its replay together.
	 * A retained older base may still replay even an unmapped trim.
	 */
	if (gc && ((!cutoff && base + span >= sftl->pool->oldest_base) ||
		   base + span - 1 > sftl->sequence))
		return gc_refuse_replay(victim->block, -EOPNOTSUPP);
	/* 12H321 skips only an exclusive end strictly below the replay base. */
	if (!gc && media_flags && base + span >= cutoff)
		return -EOPNOTSUPP;
	for (i = 0; i < chunks; i += 4) {
		ret = sftl_read_address(sftl, first + capacity - chunks + i, &chunk);
		if (ret)
			return gc ? sftl_gc_read_error(victim->block, ret) : ret;
		for (chunk = 0; chunk < 4; chunk++)
			if (memcmp(sftl->oob + chunk * SFTL_META, trailer, SFTL_META))
				return gc ? gc_refuse_footer_replica(victim->block, -EBADMSG) : -EBADMSG;
		memcpy(footer + i * SFTL_CHUNK, sftl->page, APPLE_PPN_PAGE_SIZE);
	}
	for (i = 0; i < chunks * SFTL_CHUNK; i += SFTL_META) {
		const u8 *entry = footer + i;
		u32 relative = get_unaligned_le32(entry), high = get_unaligned_le32(entry + 4);
		u32 key = get_unaligned_le32(entry + 8), length = get_unaligned_le32(entry + 12);
		u32 j;

		if (!length) {
			if (position != capacity - chunks)
				return gc ? gc_refuse_footer_runs(victim->block, -EBADMSG) : -EBADMSG;
			if (gc && matched != sftl->pool->valid[victim->block])
				return gc_refuse_map(victim->block, -EBADMSG);
			if (media_flags) {
				if (!gc && span != previous_end && span - previous_end != chunks)
					return -EBADMSG;
				*media_flags = (chunks << 1) | (trailer[1] & 1);
			}
			victim->last_sequence = base + span - 1;
			victim->footer_chunks = chunks;
			return 0;
		}
		if ((!position && relative) || relative < previous_end || relative >= span ||
		    length > span - relative || length > capacity - chunks - position)
			return gc ? gc_refuse_footer_runs(victim->block, -EBADMSG) : -EBADMSG;
		if (gc) {
			/* 0x80dd2ed0 walks the BTOC, reading payload only for
			 * still-mapped data. Pads and trims have no mapped LBA;
			 * their replay effect survives until the verified save.
			 */
			if (key < sftl->geo->lpages && length <= sftl->geo->lpages - key)
				matched += sftl_gc_mapped_run(sftl, key, first + position, length);
			else if (key == SFTL_TOK_UECC)
				return gc_refuse_quarantine(victim->block, -EBADMSG);
			else if (key != SFTL_PAD && key != SFTL_TRIM && key != SFTL_TOK_BLANK)
				return gc_refuse_record_kind(victim->block, -EOPNOTSUPP);
			position += length;
			previous_end = relative + length;
			continue;
		}
		if (key >= sftl->geo->lpages || length > sftl->geo->lpages - key)
			return -EOPNOTSUPP;
		for (j = 0; j < length; j++, position++) {
			u64 seq = base + relative + j;
			const u8 *meta;

			if (!(position % 4)) {
				if (time_after_eq(jiffies, deadline))
					return -ETIMEDOUT;
				ret = sftl_read_address(sftl, first + position, &chunk);
				if (ret)
					return ret;
			}
			meta = sftl->oob + (position % 4) * SFTL_META;
			/* Recognized native classes outside this operation are ineligible. */
			if ((meta[0] == 2 && !meta[1]) ||
			    (relocate && meta[0] == 1 && meta[1] == 1))
				return -EOPNOTSUPP;
			if (meta[0] != 1 || meta[1] > 1 ||
			    sftl_sequence(meta) != seq ||
			    !sftl_user_epoch_valid(sftl, meta, seq) ||
			    get_unaligned_le32(meta + 8) != key + j || high > seq >> 16)
				return -EBADMSG;
			/* A move preserves the individual verified OOB epoch. Other
			 * users of this proof require agreement with the summary.
			 */
			if (get_unaligned_le32(meta + 12) != high)
				return -EOPNOTSUPP;
		}
		previous_end = relative + length;
	}
	return gc ? gc_refuse_footer_runs(victim->block, -EBADMSG) : -EBADMSG;
}

static int sftl_block_blank(struct apple_sftl *sftl, u32 block, unsigned long deadline,
			    bool *blank)
{
	u32 capacity = sftl_slots(sftl, sftl->lanes[block]), pos;
	unsigned int chunk;
	int ret;

	*blank = false;
	for (pos = 0; pos < capacity; pos += 4) {
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		ret = sftl_read_address(sftl, block * sftl_stride(sftl) + pos, &chunk);
		if (ret)
			return ret;
		if (!sftl_erased(sftl->page, APPLE_PPN_PAGE_SIZE) ||
		    !sftl_erased(sftl->oob, APPLE_PPN_OOB_SIZE))
			return 0;
	}
	*blank = true;
	return 0;
}

static bool sftl_closed_candidate(struct apple_sftl *sftl, u32 block)
{
	return sftl->checkpoint_start && test_bit(block, sftl->old_closed) &&
		(!sftl->native_context || sftl->roles[block] == SFTL_CLOSED_DATA ||
		 sftl->roles[block] == SFTL_DIRTY_FREE) &&
		!test_bit(block, sftl->reserved) && !test_bit(block, sftl->vfl_reserved) &&
		!test_bit(block, sftl->unknown_lane_flags);
}

static bool sftl_retired_candidate(struct apple_sftl *sftl, u32 block)
{
	return !sftl->vfl_degraded && !sftl->context_degraded &&
		(!sftl->native_context || sftl->roles[block] == SFTL_DIRTY_FREE) &&
		sftl_closed_candidate(sftl, block) && !test_bit(block, sftl->checkpoint_used);
}

static bool sftl_status_only(const struct apple_sftl *sftl)
{
	return sftl->ppn->ops->status_only && sftl->ppn->ops->status_only(sftl->ppn->priv);
}

static int sftl_erase_verified(struct apple_sftl *sftl, u32 block, u16 lanes,
			       unsigned long deadline)
{
	unsigned int lane;
	bool blank;
	int ret;

	if (!block || block >= sftl_data_limit(sftl) || !lanes ||
	    lanes != sftl->lanes[block] ||
	    (sftl->native_context && test_bit(block, sftl->unknown_lane_flags)))
		return -EPERM;
	if (sftl->pool) {
		__clear_bit(block, sftl->pool->gc_unsupported);
		__set_bit(block, sftl->pool->media_changed);
	}
	if (sftl->ppn->ops->erase_lanes) {
		sftl->rcache_addr = U32_MAX;
		ret = sftl->ppn->ops->erase_lanes(sftl->ppn->priv, block, lanes, deadline);
		if (ret)
			return ret;
	} else {
		for (lane = 0; lane < sftl->geo->lanes; lane++) {
			if (!(lanes & BIT(lane)))
				continue;
			if (time_after_eq(jiffies, deadline))
				return -ETIMEDOUT;
			sftl->rcache_addr = U32_MAX;
			ret = sftl->ppn->ops->erase_block(sftl->ppn->priv, lane & 1, lane >> 1, block);
			if (ret)
				return ret;
		}
	}
	/* A provider that judges erases by status alone (verify=0) makes the
	 * read-back iOS's PPNVFL does not do either: the status decides. The
	 * two-page probe in sftl_reuse_blank_dirty still runs before this.
	 */
	if (sftl_status_only(sftl))
		return 0;
	ret = sftl_block_blank(sftl, block, deadline, &blank);
	return ret ? ret : (blank ? 0 : -EBADMSG);
}

static int sftl_reclaim_retired(struct apple_sftl *sftl, u32 *claimed,
				unsigned long deadline)
{
	struct apple_sftl_snapshot active = {}, saved = {};
	struct apple_sftl *cold = NULL;
	size_t active_bytes, cold_bytes;
	u32 block;
	int ret = -ENOSPC;

	if (!sftl->ppn->ops->erase_block ||
	    (sftl->native_context &&
	     (!sftl->checkpoint_ops || !sftl->checkpoint_ops->account_retired)))
		return -ENOSPC;
	/* The top physical blocks can contain native bootstrap or BFN members. */
	for (block = 1; block < sftl_data_limit(sftl); block++) {
		struct apple_sftl_gc_block victim = {
			.block = block, .lanes = sftl->lanes[block], .closed = true,
		};

		if (test_bit(block, sftl->used) || !sftl_retired_candidate(sftl, block))
			continue;
		if (sftl->native_context && sftl->wear[block] == 0xffff)
			continue;
		if (!cold) {
			ret = apple_sftl_load(sftl->ppn, &cold);
			if (ret)
				break;
			active_bytes = array_size(sftl->nr_runs, sizeof(*active.runs));
			cold_bytes = array_size(cold->nr_runs, sizeof(*saved.runs));
			if (active_bytes > SFTL_GC_MAP_BYTES || cold_bytes > SFTL_GC_MAP_BYTES) {
				ret = -ENOMEM;
				break;
			}
			active.runs = kvzalloc(active_bytes, GFP_KERNEL);
			saved.runs = kvzalloc(cold_bytes, GFP_KERNEL);
			if (!active.runs || !saved.runs) {
				ret = -ENOMEM;
				break;
			}
			sftl_copy_map(sftl, &active);
			sftl_copy_map(cold, &saved);
		}
		if (!sftl_retired_candidate(cold, block) ||
		    cold->checkpoint_start != sftl->checkpoint_start ||
		    cold->native_context != sftl->native_context ||
		    (sftl->native_context && (cold->wear[block] != sftl->wear[block] ||
					      cold->block_flags[block] != sftl->block_flags[block])) ||
		    cold->lanes[block] != victim.lanes) {
			ret = -EBADMSG;
			break;
		}
		ret = sftl_verify_closed(sftl, &victim, deadline, false, sftl->footer, NULL);
		if (!ret)
			ret = apple_sftl_gc_plan_retired(&active, &saved, &victim,
							  cold->checkpoint_start);
		if (!ret && sftl->native_context)
			ret = sftl->checkpoint_ops->account_retired(sftl->checkpoint_priv, block,
					sftl->wear[block], sftl->wear[block] + 1, APPLE_SFTL_PREPARE_RETIRED);
		if (ret == -EOPNOTSUPP) {
			ret = -ENOSPC;
			continue;
		}
		if (ret)
			break;
		__set_bit(block, sftl->used);
		ret = sftl_erase_verified(sftl, block, victim.lanes, deadline);
		if (!ret && sftl->native_context)
			ret = sftl->checkpoint_ops->account_retired(sftl->checkpoint_priv, block,
					sftl->wear[block], sftl->wear[block] + 1, APPLE_SFTL_FINISH_RETIRED);
		if (ret) {
			/* A partial erase or failed accounting leaves reuse unproved. */
			sftl->failed = true;
			break;
		}
		if (sftl->native_context) {
			sftl_set_role(sftl, block, SFTL_CLEAN_FREE);
			sftl->wear[block]++;
		}
		*claimed = block;
		break;
	}
	kvfree(saved.runs);
	kvfree(active.runs);
	apple_sftl_free(cold);
	return ret;
}

static bool sftl_native_data_site(struct apple_sftl *sftl, u32 block)
{
	return !sftl->native_context || (block < sftl_data_limit(sftl) &&
					 !test_bit(block, sftl->unknown_lane_flags));
}

static int sftl_check_landing(struct apple_sftl *sftl, u32 block, unsigned long deadline)
{
	bool blank;
	int ret;

	/* A cached spare was either positively free or was erased and checked
	 * in this transaction after verifying an ordinary closed donor.
	 */
	if (!block || block >= sftl->geo->subblocks || !sftl->lanes[block] ||
	    !sftl_native_data_site(sftl, block) ||
	    (sftl->native_context && sftl->roles[block] != SFTL_CLEAN_FREE &&
	     sftl->roles[block] != SFTL_CLOSED_DATA && sftl->roles[block] != SFTL_DIRTY_FREE) ||
	    test_bit(block, sftl->reserved) || test_bit(block, sftl->vfl_reserved) ||
	    test_bit(block, sftl->checkpoint_used))
		return -EBADMSG;
	ret = sftl_block_blank(sftl, block, deadline, &blank);
	return ret ? ret : (blank ? 0 : -EBADMSG);
}

static int sftl_take_blank(struct apple_sftl *sftl, u32 *out, unsigned long deadline)
{
	u32 block;
	bool blank;
	int ret;

	while (sftl->next_candidate < sftl->geo->subblocks) {
		block = sftl->next_candidate++;
		if (!test_bit(block, sftl->candidates) || test_bit(block, sftl->used) ||
		    !sftl_native_data_site(sftl, block) ||
		    (sftl->native_context && (sftl->roles[block] != SFTL_CLEAN_FREE ||
					      test_bit(block, sftl->fallback_occupied))) ||
		    (sftl->checkpoint_ops && test_bit(block, sftl->checkpoint_used)) ||
		    !sftl->lanes[block])
			continue;
		__set_bit(block, sftl->used);
		ret = sftl_block_blank(sftl, block, deadline, &blank);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
		if (blank) {
			*out = block;
			return 0;
		}
	}
	return -ENOSPC;
}

/* True when any live mapping points into @block. */
static bool sftl_block_mapped(struct apple_sftl *sftl, u32 block)
{
	u32 first = block * sftl_stride(sftl), last = first + sftl_stride(sftl);
	struct rb_node *node;

	for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
		const struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		if (run->provider != SFTL_UNMAPPED && run->provider < last &&
		    run->provider + (run->end - run->start) > first)
			return true;
	}
	return false;
}

static bool sftl_reuse_permitted(struct apple_sftl *sftl, u32 block)
{
	return sftl->lanes[block] && sftl_native_data_site(sftl, block) &&
		sftl->wear[block] < 0xfffe && !test_bit(block, sftl->reserved) &&
		!test_bit(block, sftl->vfl_reserved) && !test_bit(block, sftl->checkpoint_used) &&
		!test_bit(block, sftl->fallback_live) && !test_bit(block, sftl->abandoned) &&
		!test_bit(block, sftl->torn) &&
		(!sftl->pool || !test_bit(block, sftl->pool->saved_live));
}

static bool sftl_reuse_available(struct apple_sftl *sftl, u32 block)
{
	return (sftl->roles[block] == SFTL_DIRTY_FREE ||
		(sftl->pool && sftl->roles[block] == SFTL_ERASE_PENDING &&
		 test_bit(block, sftl->pool->runtime_retired)) ||
		(sftl->pool && sftl->roles[block] == SFTL_CLEAN_FREE &&
		 test_bit(block, sftl->returned_sites))) &&
		!test_bit(block, sftl->used) && sftl_reuse_permitted(sftl, block);
}

/* 0x80dd670c. Between checkpoints the RAM map is authoritative. A closed,
 * data-only block published here or fully replayed has no independent trim
 * or context record to preserve. Its final debit proves the payload obsolete
 * once all saved maps also exclude it. The next checkpoint records the new
 * owner and wear; until claim the old payload stays in place.
 */
static void sftl_retire_runtime(struct apple_sftl *sftl, u32 block)
{
	struct sftl_reclaim_pool *pool = sftl->pool;

	if (!pool->maps_complete || sftl->tolerated || !block ||
	    block >= sftl_data_limit(sftl) || test_bit(block, pool->gc_pending) || !test_bit(block, pool->runtime_data) ||
	    sftl->roles[block] != SFTL_CLOSED_DATA || pool->valid[block] ||
	    block == sftl->append_block || block == sftl->spare || block == pool->context_site ||
	    !sftl_reuse_permitted(sftl, block))
		return;
	sftl_set_role(sftl, block, sftl->block_flags[block] > 1 ? SFTL_DIRTY_FREE : SFTL_ERASE_PENDING);
	__clear_bit(block, sftl->used);
	__set_bit(block, pool->runtime_retired);
	pool->lanes[block] = sftl->lanes[block];
	__clear_bit(block, pool->unchecked);
	if (!(++reclaim_runtime_retired % 16))
		pr_info("apple-sftl: reclaim_runtime_retired=%lu reclaim_runtime_claimed=%lu\n",
			reclaim_runtime_retired, reclaim_runtime_claimed);
}

static int sftl_blank_ends(struct apple_sftl *sftl, u32 block, bool *blank)
{
	u32 first = block * sftl_stride(sftl), slots = sftl_slots(sftl, sftl->lanes[block]);
	unsigned int chunk;
	int ret;

	ret = sftl_read_address(sftl, first, &chunk);
	*blank = !ret && sftl_erased(sftl->page, APPLE_PPN_PAGE_SIZE) &&
		 sftl_erased(sftl->oob, APPLE_PPN_OOB_SIZE);
	if (!*blank)
		return ret;
	ret = sftl_read_address(sftl, first + slots - 4, &chunk);
	*blank = !ret && sftl_erased(sftl->page, APPLE_PPN_PAGE_SIZE) &&
		 sftl_erased(sftl->oob, APPLE_PPN_OOB_SIZE);
	return ret;
}

/* Bound all maps the snapshotter accepts, including native batch and page padding. */
static u32 sftl_max_save_slots(const struct apple_sftl *sftl)
{
	u32 runs = SFTL_GC_MAP_BYTES / sizeof(struct apple_sftl_extent);
	u32 records = DIV_ROUND_UP(runs, (SFTL_CHUNK - 8) / 8);

	return round_up(sftl->geo->opaque_records +
			round_up(max(records, 32U), (u32)sftl->geo->map_batch), 4U);
}

/* A lane proposal is never an erase certificate. The lock covers validation,
 * the reservation and the eventual ownership recheck. An unsupported site
 * drops out of this generation's candidate list without consuming a claim.
 */
static bool sftl_certify_reuse(struct apple_sftl *sftl, u32 block, unsigned long deadline)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	struct apple_sftl_gc_block victim = {
		.block = block, .lanes = pool->lanes[block], .closed = true,
	};
	bool blank;
	u8 flags, *footer;
	int ret;

	if (!victim.lanes || victim.lanes != sftl->lanes[block] ||
	    !sftl_reuse_available(sftl, block) || pool->valid[block] ||
	    sftl_block_mapped(sftl, block))
		goto reject;
	if (!test_bit(block, pool->unchecked))
		return true;

	ret = sftl_blank_ends(sftl, block, &blank);
	if (!ret && blank && !test_bit(block, pool->boot_retired))
		goto certified;
	if (!ret && !blank && sftl->checkpoint_start && !sftl->tolerated &&
	    test_bit(block, sftl->old_closed)) {
		footer = kvmalloc(sftl->geo->footer_max * SFTL_CHUNK, GFP_NOIO);
		if (!footer)
			goto reject;
		ret = sftl_verify_closed(sftl, &victim, deadline, false, footer, &flags);
		kvfree(footer);
		if (!ret) {
			sftl->block_flags[block] = flags;
			goto certified;
		}
	}
reject:
	pool->lanes[block] = 0;
	__clear_bit(block, pool->unchecked);
	return false;
certified:
	__clear_bit(block, pool->unchecked);
	return true;
}

static int sftl_hold_context(struct apple_sftl *sftl, bool certify)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	u32 block, best, best_slots, need = sftl_max_save_slots(sftl);
	unsigned long deadline = jiffies + SFTL_CLAIM_TIMEOUT;

	for (;;) {
		if (!pool->context_site) {
			best = best_slots = 0;
			for (block = 1; block < sftl_data_limit(sftl); block++) {
				u32 slots = sftl_slots(sftl, pool->lanes[block]);

				if (slots < need || slots < best_slots ||
				    (slots == best_slots && sftl->wear[block] >= sftl->wear[best]) ||
				    !sftl_reuse_available(sftl, block) || pool->valid[block])
					continue;
				best = block;
				best_slots = slots;
			}
			if (!best)
				return -ENOSPC;
			pool->context_site = best;
		}
		block = pool->context_site;
		if (!certify || !test_bit(block, pool->unchecked) ||
		    sftl_certify_reuse(sftl, block, deadline))
			return 0;
		pool->context_site = 0;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
	}
}

static void sftl_scan_reuse(struct apple_sftl *sftl)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	u32 block, candidates = 0;

	sftl->reuse_scan_pending = false;
	for (block = 1; block < sftl_data_limit(sftl); block++) {
		if (!sftl_reuse_available(sftl, block) || pool->valid[block])
			continue;
		if (!((test_bit(block, sftl->candidates) || test_bit(block, sftl->head_unread)) &&
		      !test_bit(block, pool->boot_retired)) &&
		    !(sftl->checkpoint_start && !sftl->tolerated && test_bit(block, sftl->old_closed)))
			continue;
		pool->lanes[block] = sftl->lanes[block];
		__set_bit(block, pool->unchecked);
		candidates++;
	}
	sftl_hold_context(sftl, false);
	pr_info("apple-sftl: reclaim candidates=%u provisional_context=%u\n",
		candidates, pool->context_site);
}

/*
 * 12H321's boot scan types every superblock from its first and last pages
 * (s_cxt_scan_diff, 0x80dd010c): a blank first page gives type 9, and a
 * type-9 block is erased again before reuse (s_sb erase 0x80dd650c:
 * type 1, wear + 1). On the iPhone 5 the dirty-free pool is such erased
 * blocks, not blocks holding a closed footer, so it is the free space a
 * writer that leaves the native clean pool alone can take. With reclaim
 * enabled, the claim also certifies obsolete data against its BTOC,
 * and sftl_retire_runtime certifies newly obsolete data between saves.
 * The lowest wear among eligible sites wins, as in the native allocator.
 */
static int sftl_reuse_pick(struct apple_sftl *sftl, u32 min_slots, u32 *out)
{
	u32 block, best = U32_MAX;

	if (!sftl->native_context || sftl->vfl_degraded || sftl->context_degraded ||
	    !sftl->ppn->ops->erase_block)
		return -EOPNOTSUPP;
	for (block = 1; block < sftl_data_limit(sftl); block++) {
		if (!sftl_reuse_available(sftl, block) || sftl_slots(sftl, sftl->lanes[block]) < min_slots ||
		    (sftl->pool && (!sftl->pool->lanes[block] ||
				    block == sftl->pool->context_site || block == sftl->pool->gc_site)))
			continue;
		if (best != U32_MAX && sftl->wear[block] >= sftl->wear[best])
			continue;
		if (sftl_block_mapped(sftl, block))
			continue;
		best = block;
	}
	if (best == U32_MAX)
		return -ENOSPC;
	*out = best;
	return 0;
}

/*
 * Claim a certified site (or probe its ends in blank-only mode), erase the
 * selected lanes, and account wear exactly once after successful verification.
 */
static int sftl_reuse_blank_dirty(struct apple_sftl *sftl, u32 *claimed,
				  unsigned long deadline, enum sftl_claim_owner owner)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	u32 block;
	bool blank;
	int ret;

	for (;;) {
		if (pool && owner == SFTL_CLAIM_LANDING) {
			block = *claimed;
			if (!block || block >= sftl_data_limit(sftl) ||
			    block == pool->context_site || block == pool->gc_site)
				return -ESTALE;
		} else if (pool && owner != SFTL_CLAIM_DATA) {
			block = owner == SFTL_CLAIM_CONTEXT ? pool->context_site : pool->gc_site;
			if (!block)
				return -ENOSPC;
			if (owner == SFTL_CLAIM_CONTEXT ? pool->context_claimed : pool->gc_claimed) {
				if (!test_bit(block, sftl->used) ||
				    !test_bit(block, sftl->linux_erased) ||
				    sftl->roles[block] != SFTL_CONTEXT ||
				    pool->lanes[block] != sftl->lanes[block] ||
				    sftl_block_mapped(sftl, block))
					return -ESTALE;
				*claimed = block;
				return 0;
			}
		} else {
			ret = sftl_reuse_pick(sftl, 0, &block);
			if (ret)
				return ret;
		}
		if (pool && (!sftl_reuse_available(sftl, block) ||
			     pool->lanes[block] != sftl->lanes[block] ||
			     sftl_block_mapped(sftl, block)))
			return -ESTALE;
		if (pool && !sftl_certify_reuse(sftl, block, deadline)) {
			if (owner != SFTL_CLAIM_DATA || time_after_eq(jiffies, deadline))
				return -ESTALE;
			continue;
		}
		__set_bit(block, sftl->used);
		if (pool)
			break;
		ret = sftl_blank_ends(sftl, block, &blank);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
		if (!blank) {
			continue;
		}
		break;
	}
	ret = sftl_erase_verified(sftl, block, pool ? pool->lanes[block] : sftl->lanes[block],
				  deadline);
	if (ret) {
		/* A partial or unverified erase leaves reuse unproved. */
		sftl->failed = true;
		return ret;
	}
	sftl_set_role(sftl, block, SFTL_CLEAN_FREE);
	sftl->wear[block]++;
	__set_bit(block, sftl->linux_erased);
	if (pool) {
		pool->media_kind[block] = SFTL_MEDIA_NONE;
		pool->media_high[block] = 0;
		sftl->block_flags[block] = 0;
		__clear_bit(block, sftl->old_closed);
		__clear_bit(block, sftl->candidates);
		if (sftl->closed_user_seq)
			memset(&sftl->closed_user_seq[block], 0, sizeof(*sftl->closed_user_seq));
		if (owner == SFTL_CLAIM_CONTEXT || owner == SFTL_CLAIM_GC_CONTEXT) {
			if (owner == SFTL_CLAIM_CONTEXT)
				pool->context_claimed = true;
			else
				pool->gc_claimed = true;
			sftl_set_role(sftl, block, SFTL_CONTEXT);
		} else {
			sftl_set_role(sftl, block, SFTL_OPEN_DATA);
		}
		__clear_bit(block, pool->runtime_data);
		if (test_and_clear_bit(block, pool->runtime_retired))
			reclaim_runtime_claimed++;
		else
			pr_debug("apple-sftl: reclaimed block=%u wear=%u\n", block, sftl->wear[block]);
	}
	sftl->reused++;
	*claimed = block;
	return 0;
}

static u32 sftl_footer_chunks_for(u32 runs)
{
	u32 chunks = round_up(DIV_ROUND_UP(runs + 1, SFTL_CHUNK / SFTL_META), 4);

	return clamp_t(u32, chunks, 4U, 16U);
}

static void sftl_open_block(struct apple_sftl *sftl, u32 block)
{
	u32 reserve = sftl->geo->summary_sequences ? 4 : SFTL_FOOTER_CHUNKS;

	sftl->append_block = block;
	sftl->append_capacity = sftl_slots(sftl, sftl->lanes[block]) - reserve;
	sftl->append_position = 0;
	sftl->append_base = 0; /* The first programmed record establishes the base. */
	sftl->append_has_trim = false;
	sftl->footer_runs = 0;
	memset(sftl->footer, 0, SFTL_FOOTER_BYTES);
}

/* Where a program at @address goes, if the medium allows one there. */
static int sftl_program_target(struct apple_sftl *sftl, u32 address,
			       struct apple_ppn_program *to)
{
	unsigned int bus, cau, block, page, chunk;
	int ret;

	ret = sftl_translate(sftl, address, &bus, &cau, &block, &page, &chunk);
	if (ret)
		return ret;
	if (chunk)
		return -EINVAL;
	if (!block || block >= sftl->geo->subblocks ||
	    test_bit(block, sftl->vfl_reserved) ||
	    !(sftl->lanes[block] & BIT(cau * 2 + bus)) ||
	    (sftl->native_context && (block >= sftl->geo->vfl_first ||
				      test_bit(block, sftl->unknown_lane_flags))))
		return -EPERM;
	if (sftl->pool)
		__set_bit(block, sftl->pool->media_changed);
	if (sftl->rcache_addr == round_down(address, sftl->lpp))
		sftl->rcache_addr = U32_MAX;
	*to = (struct apple_ppn_program) {
		.bus = bus, .cau = cau, .block = block, .page = page,
	};
	return 0;
}

static int sftl_program_address(struct apple_sftl *sftl, u32 address,
				const u8 *data, const u8 *oob)
{
	struct apple_ppn_program to;
	int ret;

	ret = sftl_program_target(sftl, address, &to);
	if (ret)
		return ret;
	return sftl->ppn->ops->program_page(sftl->ppn->priv, to.bus, to.cau,
					    to.block, to.page, data, oob);
}

/* A short request repeats its final logical page to fill the program unit. */
static void sftl_data_meta(u8 *meta, u64 sequence, u32 logical_page)
{
	put_unaligned_le64(sequence << 16 | 1, meta);
	put_unaligned_le32(logical_page, meta + 8);
	put_unaligned_le32(sequence >> 16, meta + 12);
}

static void sftl_append_summary(struct apple_sftl *sftl, const u8 *meta)
{
	u32 relative;
	u32 high = get_unaligned_le32(meta + 12), key = get_unaligned_le32(meta + 8);
	u8 *entry;

	if (!sftl->footer_runs)
		sftl->append_base = sftl_sequence(meta);
	relative = sftl_sequence(meta) - sftl->append_base;
	if (sftl->footer_runs) {
		u32 length;

		entry = sftl->footer + (sftl->footer_runs - 1) * SFTL_META;
		length = get_unaligned_le32(entry + 12);
		if (key < 0xffff0000 && get_unaligned_le32(entry + 4) == high &&
		    get_unaligned_le32(entry) + length == relative &&
		    get_unaligned_le32(entry + 8) + length == key) {
			put_unaligned_le32(length + 1, entry + 12);
			return;
		}
	}
	entry = sftl->footer + sftl->footer_runs++ * SFTL_META;
	put_unaligned_le32(relative, entry);
	put_unaligned_le32(high, entry + 4);
	put_unaligned_le32(key, entry + 8);
	put_unaligned_le32(1, entry + 12);
}

static int sftl_snapshot_locked(struct apple_sftl *sftl, size_t max_bytes,
				struct apple_sftl_snapshot **out);

struct sftl_move {
	struct apple_sftl *sftl;
	unsigned long deadline;
	u32 context_pages_programmed;
};

static int sftl_move_read(void *priv, u32 address, struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;
	unsigned int chunk;
	int ret;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	ret = sftl_read_address(sftl, address, &chunk);
	if (ret)
		return ret;
	memcpy(page->data, sftl->page, sizeof(page->data));
	memcpy(page->oob, sftl->oob, sizeof(page->oob));
	return 0;
}

static int sftl_move_program(void *priv, u32 address, const struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;
	unsigned int chunk;
	int ret;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	if (address != sftl->append_block * sftl_stride(sftl) + sftl->append_position ||
	    sftl->append_position + 4 > sftl->append_capacity)
		return -ERANGE;
	ret = sftl_program_address(sftl, address, page->data, page->oob);
	if (ret)
		return ret;
	for (chunk = 0; chunk < 4; chunk++)
		sftl_append_summary(sftl, page->oob + chunk * SFTL_META);
	sftl->append_position += 4;
	return 0;
}

static const struct apple_sftl_gc_io sftl_move_ops = {
	.read = sftl_move_read,
	.program = sftl_move_program,
};

/* Adopt the state independently decoded from media; keep the landing block's
 * verified summary and cursor so subsequent writes can use its free tail.
 */
static void sftl_adopt_checkpoint(struct apple_sftl *sftl, struct apple_sftl *cold)
{
	struct rb_root old_runs = sftl->runs;
	struct sftl_records old_context = sftl->context;
	u32 block;

	sftl->runs = cold->runs;
	cold->runs = old_runs;
	sftl->nr_runs = cold->nr_runs;
	sftl->context = cold->context;
	cold->context = old_context;
	kvfree(sftl->closed_user_seq);
	sftl->closed_user_seq = cold->closed_user_seq;
	cold->closed_user_seq = NULL;
	sftl->sequence = cold->sequence;
	sftl->journal_sequence = cold->journal_sequence;
	sftl->checkpoint_sequence = cold->checkpoint_sequence;
	sftl->checkpoint_start = cold->checkpoint_start;
	sftl->vfl_source = cold->vfl_source;
	sftl->vfl_degraded = cold->vfl_degraded;
	sftl->context_degraded = cold->context_degraded;
	sftl->native_context = cold->native_context;
	memcpy(sftl->roles, cold->roles, sizeof(sftl->roles));
	memcpy(sftl->block_flags, cold->block_flags, sizeof(sftl->block_flags));
	memcpy(sftl->wear, cold->wear, sizeof(sftl->wear));
	for (block = 0; block < ARRAY_SIZE(sftl->candidates); block++)
		sftl->candidates[block] &= cold->candidates[block];
	memcpy(sftl->fallback_occupied, cold->fallback_occupied, sizeof(sftl->fallback_occupied));
	memcpy(sftl->fallback_live, cold->fallback_live, sizeof(sftl->fallback_live));
	memcpy(sftl->reserved, cold->reserved, sizeof(sftl->reserved));
	memcpy(sftl->vfl_reserved, cold->vfl_reserved, sizeof(sftl->vfl_reserved));
	memcpy(sftl->checkpoint_used, cold->checkpoint_used, sizeof(sftl->checkpoint_used));
	memcpy(sftl->old_closed, cold->old_closed, sizeof(sftl->old_closed));
	memcpy(sftl->unknown_lane_flags, cold->unknown_lane_flags, sizeof(sftl->unknown_lane_flags));
	for (block = 0; block < sftl->geo->blocks; block++)
		if (test_bit(block, sftl->reserved) || test_bit(block, sftl->vfl_reserved) ||
		    test_bit(block, sftl->checkpoint_used))
			__set_bit(block, sftl->used);
	if (sftl->pool && cold->pool) {
		*sftl->pool = *cold->pool;
		sftl->tolerated |= cold->tolerated;
		sftl->pool->context_site = 0;
		sftl_hold_context(sftl, false);
	}
	if (sftl->pool)
		bitmap_zero(sftl->pool->gc_unsupported, SFTL_MAX_SUBBLOCKS);
}

/* The native base lists capacity allocated to this generation. Retirement
 * operates on the previous generation's occupied sites independently.
 */
static bool sftl_owns_context_block(struct apple_sftl *sftl, u32 block)
{
	return !sftl->vfl_degraded && !sftl->context_degraded &&
		block && block < sftl_data_limit(sftl) && sftl->lanes[block] &&
		test_bit(block, sftl->reserved) && !test_bit(block, sftl->vfl_reserved) &&
		!test_bit(block, sftl->unknown_lane_flags) && !test_bit(block, sftl->checkpoint_used);
}

static int sftl_native_sites(struct apple_sftl *sftl, const struct apple_sftl_snapshot *saved,
			     const u32 *fresh, u32 *retiring, unsigned long deadline)
{
	const u8 *base = saved->opaque[0].data;
	u64 length, start = sftl->pool ? sftl_sequence(saved->opaque[0].meta) :
					sftl->checkpoint_start;
	u32 prior[2] = {}, nr = sftl->geo->context_names, slots, i, j;
	unsigned int chunk;
	bool blank;
	int ret;

	if (!nr || nr > 2 || get_unaligned_le32(base) != nr || !start ||
	    (!sftl->checkpoint_start && (!sftl->pool || !sftl->pool->maps_complete)))
		return -EOPNOTSUPP;
	for (i = 0; i < nr; i++)
		prior[i] = get_unaligned_le32(base + 4 + i * 4);
	if (!apple_sftl_account_context_sites(saved, prior, nr) ||
	    sftl->context.items[0].address != prior[0] * sftl_stride(sftl))
		return -EOPNOTSUPP;
	for (i = 0; i < nr; i++)
		if (!sftl_owns_context_block(sftl, prior[i]) ||
		    (sftl->pool && (test_bit(prior[i], sftl->fallback_live) ||
				    sftl->wear[prior[i]] >= 0xfffe)))
			return -EOPNOTSUPP;
	for (i = 0; i < saved->nr_runs; i++) {
		const struct apple_sftl_extent *r = &saved->runs[i];
		u32 end;

		if (r->provider == SFTL_UNMAPPED)
			continue;
		end = (r->provider + r->length - 1) / sftl_stride(sftl);
		for (j = 0; j < nr; j++)
			if ((r->provider / sftl_stride(sftl) <= fresh[j] && fresh[j] <= end) ||
			    (r->provider / sftl_stride(sftl) <= prior[j] && prior[j] <= end))
				return -EBADMSG;
	}
	length = sftl->checkpoint_sequence - start + 1;
	slots = sftl_slots(sftl, sftl->lanes[prior[0]]);
	if (!length || length % 4 || length > slots)
		return -EOPNOTSUPP;
	for (i = 0; i < slots; i += 4) {
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		ret = sftl_read_address(sftl, prior[0] * sftl_stride(sftl) + i, &chunk);
		if (ret)
			return ret;
		if (i >= length) {
			if (!sftl_erased(sftl->page, APPLE_PPN_PAGE_SIZE) ||
			    !sftl_erased(sftl->oob, APPLE_PPN_OOB_SIZE))
				return -EOPNOTSUPP;
			continue;
		}
		for (j = 0; j < 4; j++) {
			const u8 *meta = sftl->oob + j * SFTL_META;

			if (meta[0] != 0x1f || !meta[1] || meta[1] > 6 ||
			    sftl_sequence(meta) != start + i + j)
				return -EOPNOTSUPP;
		}
	}
	/* Require a single occupied old site and check all the fresh capacity
	 * before the first data copy. Any unused old reservation is left alone.
	 */
	if (nr == 2) {
		ret = sftl_block_blank(sftl, prior[1], deadline, &blank);
		if (ret || !blank)
			return ret ? ret : -EOPNOTSUPP;
	}
	for (i = 0; i < nr; i++) {
		ret = sftl_block_blank(sftl, fresh[i], deadline, &blank);
		if (ret || !blank)
			return ret ? ret : -EOPNOTSUPP;
	}
	*retiring = prior[0];
	return 0;
}

static int sftl_context_program(void *priv, u32 address, const struct apple_sftl_gc_page *page)
{
	struct sftl_move *move = priv;
	int ret;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	ret = sftl_program_address(move->sftl, address, page->data, page->oob);
	if (!ret)
		move->context_pages_programmed++;
	return ret;
}

static int sftl_context_stats(void *priv, u32 id, u8 *data, size_t bytes)
{
	struct sftl_move *move = priv;
	struct apple_sftl *sftl = move->sftl;

	if (time_after_eq(jiffies, move->deadline))
		return -ETIMEDOUT;
	return sftl->checkpoint_ops->read_native_stats(sftl->checkpoint_priv, id, data, bytes);
}

static const struct apple_sftl_gc_io sftl_context_io = {
	.read = sftl_move_read,
	.program = sftl_context_program,
	.read_native_stats = sftl_context_stats,
};

static int sftl_reload_plan(struct apple_sftl *sftl, struct apple_sftl_gc *gc,
			    struct apple_sftl **out)
{
	struct apple_sftl_snapshot *snapshot = NULL;
	int ret;

	apple_sftl_free(*out);
	*out = NULL;
	ret = apple_sftl_load(sftl->ppn, out);
	if (ret)
		return ret;
	ret = sftl_snapshot_locked(*out, SFTL_GC_MAP_BYTES, &snapshot);
	if (!ret)
		ret = apple_sftl_gc_recovered(gc, snapshot);
	apple_sftl_snapshot_free(snapshot);
	if (!ret && memcmp(sftl->lanes, (*out)->lanes, sizeof(sftl->lanes)))
		return -EBADMSG;
	return ret;
}

static int sftl_compact(struct apple_sftl *sftl, u32 landing, unsigned long deadline,
			const u32 *fresh)
{
	struct apple_sftl_gc_block destination = {
		.block = landing, .lanes = sftl->lanes[landing], .blank = true,
	};
	struct sftl_move move = { .sftl = sftl, .deadline = deadline };
	struct apple_sftl_checkpoint *image = NULL, *readback = NULL;
	struct apple_sftl_snapshot *before = NULL;
	struct apple_sftl_gc *gc = NULL;
	struct apple_sftl *cold = NULL;
	u32 blocks[SFTL_MAX_CONTEXTS], nr = ARRAY_SIZE(blocks), block, slots, i, retiring = 0;
	int ret = -ENOSPC;

	for (block = 1; block < sftl_data_limit(sftl); block++) {
		struct apple_sftl_gc_block victim = {
			.block = block, .lanes = sftl->lanes[block], .closed = true,
		};

		if (!sftl_closed_candidate(sftl, block) || !test_bit(block, sftl->checkpoint_used) ||
		    (sftl->native_context && sftl->roles[block] != SFTL_CLOSED_DATA))
			continue;
		if (!before) {
			ret = sftl_snapshot_locked(sftl, SFTL_GC_MAP_BYTES, &before);
			if (ret)
				goto out;
		}
		ret = sftl_verify_closed(sftl, &victim, deadline, true, sftl->footer, NULL);
		if (ret == -EOPNOTSUPP) {
			ret = -ENOSPC;
			continue;
		}
		if (ret)
			goto out;
		ret = apple_sftl_gc_plan(before, &victim, &destination,
					 SFTL_MAX_CONTEXTS * sftl_stride(sftl),
					 SFTL_GC_MAP_BYTES, &gc);
		if (ret == -ENOSPC || ret == -EOVERFLOW) {
			ret = -ENOSPC;
			continue;
		}
		if (ret)
			goto out;
		slots = apple_sftl_gc_copy_chunks(gc);
		/* Keep at least a page for this request, and gain usable capacity. */
		if (!slots || !apple_sftl_gc_has_sequence_room(gc, 4) ||
		    slots + 4 > sftl_slots(sftl, destination.lanes) - sftl->geo->footer_max ||
		    slots >= sftl_slots(sftl, victim.lanes) - sftl->geo->footer_max) {
			apple_sftl_gc_free(gc);
			gc = NULL;
			ret = -ENOSPC;
			continue;
		}
		if (sftl->checkpoint_ops->prepare_native) {
			nr = sftl->geo->context_names;
			blocks[0] = fresh[0];
			blocks[1] = nr > 1 ? fresh[1] : 0;
			ret = sftl_native_sites(sftl, before, blocks, &retiring, deadline);
			if (!ret)
				ret = apple_sftl_gc_prepare_native(gc, sftl->checkpoint_ops->prepare_native,
						sftl->checkpoint_priv, blocks,
						sftl_slots(sftl, sftl->lanes[blocks[0]]));
		} else {
			ret = sftl->checkpoint_ops->reserve(sftl->checkpoint_priv, blocks, &nr);
		}
		if (ret)
			goto out;
		if (!nr || nr > ARRAY_SIZE(blocks)) {
			ret = -EINVAL;
			goto out;
		}
		for (i = 0; i < nr; i++) {
			u32 k;

			if (!blocks[i] || blocks[i] >= sftl->geo->subblocks || blocks[i] == block ||
			    blocks[i] == landing || (!fresh && !test_bit(blocks[i], sftl->reserved))) {
				ret = -EINVAL;
				goto out;
			}
			for (k = 0; k < i; k++)
				if (blocks[k] == blocks[i]) {
					ret = -EINVAL;
					goto out;
				}
		}
		ret = sftl_check_landing(sftl, landing, deadline);
		if (ret)
			goto failed;
		sftl_open_block(sftl, landing);
		ret = apple_sftl_gc_relocate(gc, &sftl_move_ops, &move);
		if (ret) {
			if (apple_sftl_gc_stage(gc) == APPLE_SFTL_GC_COPY) {
				/* The executor could not start. No page was programmed. */
				sftl->append_block = U32_MAX;
				goto out;
			}
			goto failed;
		}
		if (sftl->checkpoint_ops->prepare_native) {
			ret = apple_sftl_gc_stage_native(gc, blocks[0], sftl->lanes[blocks[0]],
							 &sftl_context_io, &move, &readback);
		} else {
			ret = apple_sftl_gc_checkpoint(gc, blocks, nr, &image);
			if (ret)
				goto failed;
			ret = sftl->checkpoint_ops->install(sftl->checkpoint_priv, image, &readback);
			if (readback == image) {
				readback = NULL;
				ret = -EBADMSG;
			} else if (readback && readback->records == image->records) {
				readback->records = NULL;
				ret = -EBADMSG;
			}
		}
		if (ret)
			goto failed;
		ret = apple_sftl_gc_checkpoint_done(gc, readback);
		if (ret)
			goto failed;
		ret = sftl_reload_plan(sftl, gc, &cold);
		if (ret)
			goto failed;
		if (sftl->checkpoint_ops->prepare_native) {
			/* The new map has now been recovered with the fallback intact.
			 * Verify its physical location and reservations before retiring
			 * the old context. Reload again before releasing data.
			 */
			if (!cold->native_context || cold->roles[landing] != SFTL_OPEN_DATA ||
			    cold->roles[block] != SFTL_DIRTY_FREE ||
			    cold->context.items[0].address != blocks[0] * sftl_stride(sftl) ||
			    cold->roles[retiring] != SFTL_CONTEXT || !sftl_owns_context_block(cold, retiring) ||
			    !sftl_owns_context_block(cold, blocks[0]) ||
			    (nr > 1 && !sftl_owns_context_block(cold, blocks[1]))) {
				ret = -EBADMSG;
				goto failed;
			}
			ret = sftl_erase_verified(sftl, retiring, sftl->lanes[retiring], deadline);
			if (ret)
				goto failed;
			/* The persisted table precedes retirement. Reconcile only
			 * the private runtime copy after the old erase succeeds.
			 * Any unused tail of the new group needs no physical erase.
			 */
			ret = apple_sftl_account_release(readback, retiring,
							 APPLE_SFTL_RELEASED_CONTEXT);
			if (!ret && nr > 1)
				ret = apple_sftl_account_release(readback, blocks[1],
								 APPLE_SFTL_RELEASED_CONTEXT);
			if (ret)
				goto failed;
			ret = sftl_reload_plan(sftl, gc, &cold);
			if (ret)
				goto failed;
		}
		if (!sftl_retired_candidate(cold, block) || test_bit(landing, cold->unknown_lane_flags) ||
		    test_bit(landing, cold->reserved) || test_bit(landing, cold->vfl_reserved) ||
		    (cold->native_context && (cold->roles[landing] != SFTL_OPEN_DATA ||
					      cold->roles[block] != SFTL_DIRTY_FREE))) {
			ret = -EBADMSG;
			goto failed;
		}
		ret = sftl_erase_verified(sftl, block, victim.lanes, deadline);
		if (ret)
			goto failed;
		if (sftl->native_context) {
			ret = apple_sftl_account_release(readback, block, APPLE_SFTL_ERASED_DONOR);
			if (!ret)
				ret = sftl->checkpoint_ops->finish_native(sftl->checkpoint_priv,
								readback, retiring,
								nr > 1 ? blocks[1] : 0, block);
			if (ret)
				goto failed;
		}
		sftl_adopt_checkpoint(sftl, cold);
		sftl->spare = block;
		goto out;
	}
	goto out;
failed:
	sftl->failed = true;
out:
	apple_sftl_free(cold);
	apple_sftl_snapshot_free(before);
	apple_sftl_checkpoint_free(readback);
	apple_sftl_checkpoint_free(image);
	apple_sftl_gc_free(gc);
	return ret;
}

static bool sftl_can_compact(struct apple_sftl *sftl)
{
	u32 block;

	if (!sftl->checkpoint_ops || !sftl->ppn->ops->erase_block ||
	    (!sftl->checkpoint_ops->prepare_native && !sftl->checkpoint_ops->install))
		return false;
	for (block = 1; block < sftl_data_limit(sftl); block++)
		if (sftl_closed_candidate(sftl, block) && test_bit(block, sftl->checkpoint_used))
			return true;
	return false;
}

static int sftl_gc_claim(struct apple_sftl *sftl, unsigned long deadline);

static int sftl_claim_data_block(struct apple_sftl *sftl, bool compact, const u32 *fresh,
				 unsigned long deadline)
{
	u32 block, spare;
	int ret;

	if (sftl->spare != U32_MAX) {
		block = sftl->spare;
		sftl->spare = U32_MAX;
		ret = sftl_check_landing(sftl, block, deadline);
		if (ret) {
			sftl->failed = true;
			return ret;
		}
	} else if (sftl->pool) {
		return sftl_gc_claim(sftl, deadline);
	} else if (sftl->reuse_dirty) {
		ret = sftl_reuse_blank_dirty(sftl, &block, deadline, SFTL_CLAIM_DATA);
		if (ret)
			return ret;
	} else {
		ret = sftl_take_blank(sftl, &block, deadline);
		if (ret == -ENOSPC && !sftl->failed)
			ret = sftl_reclaim_retired(sftl, &block, deadline);
		if (ret)
			return ret;
	}
	/* Only reserve landing space when a complete commit backend exists. */
	if (!test_bit(block, sftl->unknown_lane_flags) && compact) {
		ret = sftl_take_blank(sftl, &spare, deadline);
		if (!ret)
			sftl->spare = spare;
		else if (ret == -ENOSPC && !sftl->failed) {
			/* Use already-retired space ahead of copying live records.
			 * Keep the checked landing available for a later transaction.
			 */
			ret = sftl_reclaim_retired(sftl, &spare, deadline);
			if (!ret) {
				sftl->spare = block;
				sftl_open_block(sftl, spare);
				return 0;
			}
			if (ret != -ENOSPC || sftl->failed) {
				if (!sftl->failed)
					sftl->spare = block;
				return ret;
			}
			ret = sftl_compact(sftl, block, deadline, fresh);
			if (!ret || sftl->failed)
				return ret;
			if (ret != -ENOSPC && ret != -EOPNOTSUPP) {
				sftl->spare = block;
				return ret;
			}
		} else {
			if (!sftl->failed)
				sftl->spare = block;
			return ret;
		}
	}
	sftl_open_block(sftl, block);
	return 0;
}

static int sftl_claim_block(struct apple_sftl *sftl)
{
	unsigned long deadline = jiffies + SFTL_CLAIM_TIMEOUT;
	bool compact = sftl_can_compact(sftl);
	u32 fresh[2] = {}, nr = sftl->geo->context_names, count = nr, i;
	int ret;

	/* The one-site writer manages its own landing and checkpoint capacity. */
	if (sftl->pool) {
		ret = sftl_claim_data_block(sftl, false, NULL, deadline);
		if (ret != -ENOSPC || !sftl_prune_ready(sftl))
			return ret;
		ret = sftl_prune_for_write(sftl);
		if (ret)
			return ret;
		return sftl_claim_data_block(sftl, false, NULL, deadline);
	}
	if (!compact || !sftl->native_context)
		return sftl_claim_data_block(sftl, compact, NULL, deadline);
	/* A healthy compacting writer needs space for both user data and a
	 * distinct new context group. Reserve in memory before choosing data
	 * space so a blank context site cannot also become the landing block.
	 */
	ret = sftl->checkpoint_ops->reserve(sftl->checkpoint_priv, fresh, &count);
	if (ret == -ENOSPC || ret == -EOPNOTSUPP)
		return sftl_claim_data_block(sftl, false, NULL, deadline);
	if (ret)
		return ret;
	if (!nr || nr > ARRAY_SIZE(fresh) || count != nr ||
	    (nr > 1 && fresh[0] == fresh[1]))
		return -EBADMSG;
	for (i = 0; i < count; i++) {
		u32 b = fresh[i];

		if (!b || b >= sftl_data_limit(sftl) || !sftl->lanes[b] ||
		    sftl->roles[b] != SFTL_CLEAN_FREE || !test_bit(b, sftl->candidates) ||
		    test_bit(b, sftl->used) || test_bit(b, sftl->checkpoint_used) ||
		    test_bit(b, sftl->reserved) || test_bit(b, sftl->vfl_reserved) ||
		    test_bit(b, sftl->unknown_lane_flags) || test_bit(b, sftl->fallback_occupied))
			return -EBADMSG;
	}
	for (i = 0; i < count; i++)
		__set_bit(fresh[i], sftl->used);
	ret = sftl_claim_data_block(sftl, true, fresh, deadline);
	for (i = 0; i < count; i++) {
		if (test_bit(fresh[i], sftl->reserved))
			continue;
		__clear_bit(fresh[i], sftl->used);
		sftl->next_candidate = min(sftl->next_candidate, fresh[i]);
	}
	if (ret == -ENOSPC && !sftl->failed)
		return sftl_claim_data_block(sftl, false, NULL, deadline);
	return ret;
}

void apple_sftl_set_checkpoint_ops(struct apple_sftl *sftl,
				   const struct apple_sftl_checkpoint_ops *ops, void *priv)
{
	mutex_lock(&sftl->lock);
	sftl->checkpoint_ops = NULL;
	if (ops) {
		bool mixed = ops->prepare_native || ops->read_native_stats || ops->finish_native;

		if (sftl->native_context && !ops->install) {
			if ((ops->prepare_native && ops->read_native_stats && ops->finish_native && ops->reserve) ||
			    (ops->account_retired && !mixed && !ops->reserve))
				sftl->checkpoint_ops = ops;
		} else if (!sftl->native_context && !mixed && !ops->account_retired && ops->reserve && ops->install) {
			sftl->checkpoint_ops = ops;
		}
	}
	sftl->checkpoint_priv = priv;
	mutex_unlock(&sftl->lock);
}
EXPORT_SYMBOL_GPL(apple_sftl_set_checkpoint_ops);

static int sftl_give_up(struct apple_sftl *sftl, u32 address, const u8 *data,
			const u8 *oob, int err);

static bool sftl_block_full(const struct apple_sftl *sftl)
{
	if (!sftl->geo->summary_sequences)
		return sftl->append_position == sftl->append_capacity;
	return sftl->append_position + sftl_footer_chunks_for(sftl->footer_runs + 4) >=
	       sftl_slots(sftl, sftl->lanes[sftl->append_block]);
}

/* Check the complete serialized run list before programming even the first
 * summary page. A checkpoint may introduce sequence gaps inside a block.
 */
static bool sftl_summary_valid(struct apple_sftl *sftl, u32 chunks, u64 span)
{
	u32 i, end = 0, position = 0;
	const u8 *entry = sftl->footer;

	if (!sftl->append_base || !span || span > U32_MAX ||
	    sftl->sequence > SFTL_SEQUENCE || !sftl->footer_runs ||
	    sftl->footer_runs >= chunks * (SFTL_CHUNK / SFTL_META) ||
	    get_unaligned_le32(entry))
		return false;
	for (i = 0; i < sftl->footer_runs; i++, entry += SFTL_META) {
		u32 rel = get_unaligned_le32(entry);
		u32 key = get_unaligned_le32(entry + 8);
		u32 length = get_unaligned_le32(entry + 12);

		if (!length || rel < end || rel >= span || length > span - rel ||
		    length > sftl->append_position - position)
			return false;
		if (key != SFTL_TRIM && key != SFTL_PAD &&
		    (key >= sftl->geo->lpages || length > sftl->geo->lpages - key))
			return false;
		position += length;
		end = rel + length;
	}
	return position == sftl->append_position && !get_unaligned_le32(entry + 12);
}

static int sftl_close_block(struct apple_sftl *sftl)
{
	u64 span = sftl->sequence - sftl->append_base + 1;
	u32 slots = sftl_slots(sftl, sftl->lanes[sftl->append_block]);
	u16 footer_chunks = slots - sftl->append_position;
	u32 block = sftl->append_block;
	u8 meta[SFTL_META];
	unsigned int chunk, index;
	int ret;

	if (footer_chunks < 4 || footer_chunks > sftl->geo->footer_max || footer_chunks % 4)
		return -EINVAL;
	if (!sftl_summary_valid(sftl, footer_chunks, span)) {
		pr_err("apple-sftl: refusing BTOC block=%u base=%llu span=%llu runs=%u position=%u\n",
		       block, sftl->append_base, span, sftl->footer_runs, sftl->append_position);
		return -EBADMSG;
	}
	put_unaligned_le64(sftl->append_base << 16 | (u16)(footer_chunks << 1) << 8 | 0x1c, meta);
	put_unaligned_le32(span, meta + 8);
	put_unaligned_le16(footer_chunks, meta + 12);
	put_unaligned_le16(0xffff, meta + 14);
	for (chunk = 0; chunk < 4; chunk++)
		memcpy(sftl->stage_oob + chunk * SFTL_META, meta, SFTL_META);
	/* The last physical page publishes the BTOC at boot. Finish the
	 * prefix before allowing that page onto either bus.
	 */
	for (index = 0; index < footer_chunks / 4; index++) {
		u32 address = sftl->append_block * sftl_stride(sftl) +
			      sftl->append_position + index * 4;
		const u8 *data = sftl->footer + index * APPLE_PPN_PAGE_SIZE;

		if (sftl->geo->n42_install && sftl->ppn->ops->program_pages) {
			struct apple_ppn_program footer[4];
			unsigned int k, n = max_t(int, 1, footer_chunks / 4 - index - 1);

			if (n > ARRAY_SIZE(footer))
				return -EINVAL;
			for (k = 0; k < n; k++) {
				ret = sftl_program_target(sftl, address + 4 * k, &footer[k]);
				if (ret)
					return ret;
				footer[k].data = data + k * APPLE_PPN_PAGE_SIZE;
				footer[k].oob = sftl->stage_oob;
			}
			ret = sftl->ppn->ops->program_pages(sftl->ppn->priv, footer, n);
			if (ret) {
				for (k = 0; k < n && !footer[k].ret; k++)
					;
				if (k < n) {
					address += 4 * k;
					data = footer[k].data;
				}
			}
			index += n - 1;
		} else {
			ret = sftl_program_address(sftl, address, data, sftl->stage_oob);
		}
		/* A summary consumes no sequence. A given-up block moves its data. */
		if (ret)
			return sftl_give_up(sftl, address, data, sftl->stage_oob, ret) == SFTL_RETRY ?
			       0 : -EIO;
	}
	ret = sftl_remember_user_seq(sftl, sftl->append_block, sftl->footer, sftl->footer_runs);
	if (ret)
		return ret;
	sftl->append_block = U32_MAX;
	if (sftl->pool) {
		if (sftl->prune_requested)
			sftl_gc_wake(sftl);
		sftl_set_role(sftl, block, SFTL_CLOSED_DATA);
		sftl->block_flags[block] = meta[1];
		if (sftl->append_has_trim) {
			/* Zero valid data pages cannot retire a replayable trim.
			 * GC can collect it through a verified replacement context.
			 */
			sftl->pool->media_kind[block] = SFTL_MEDIA_DATA_FOOTER;
			__clear_bit(block, sftl->pool->runtime_data);
		} else {
			__set_bit(block, sftl->pool->runtime_data);
			sftl_retire_runtime(sftl, block);
		}
	}
	return 0;
}

/*
 * Program failures (Cascadia's specification, section 4.9): program nothing
 * more into the block in this session and do not close it. Every live page
 * the map places there moves to the append point with a new sequence,
 * keeping its type and, for relocated user data, its user epoch, as
 * reclamation does. The VFL is never touched; a really bad block meets its
 * next failure under iOS, which retires it.
 *
 * A failed page that reads back erased consumed nothing, so its sequences
 * are offered again. One that reads back exactly as programmed holds valid
 * records, and a torn one is skipped by a fresh load; their sequences stay
 * used. A torn summary page stops the writer.
 */
static int sftl_give_up(struct apple_sftl *sftl, u32 address, const u8 *data,
			const u8 *oob, int err)
{
	u32 block = sftl->append_block;
	unsigned int chunk;
	bool blank, landed;
	int ret;

	if (err == -EINVAL || err == -ERANGE || ++sftl->failures > SFTL_FAIL_MAX)
		goto stop;
	ret = sftl_read_address(sftl, address, &chunk);
	blank = !ret && sftl_erased(sftl->oob, sizeof(sftl->oob)) &&
		sftl_erased(sftl->page, APPLE_PPN_PAGE_SIZE);
	landed = !ret && !memcmp(sftl->oob, oob, sizeof(sftl->oob)) &&
		 !memcmp(sftl->page, data, APPLE_PPN_PAGE_SIZE);
	/* A torn summary is not recognised at load. */
	if (!blank && !landed && oob[0] == 0x1c)
		goto stop;
	/* A torn data page is the block's last programmed page: a fresh load
	 * skips it and accounts its four sequences, which are not reused.
	 */
	if (!blank && oob[0] != 0x1c) {
		sftl->sequence += 4;
		sftl->journal_sequence = sftl->sequence;
	}
	dev_warn(sftl->ppn->dev, "program at %#x failed (%d): block %u given up\n",
		 address, err, block);
	__set_bit(block, sftl->abandoned);
	if (sftl->pool)
		sftl_set_role(sftl, block, SFTL_ABANDONED_DATA);
	sftl->append_block = U32_MAX;
	sftl->evacuate = true;
	return SFTL_RETRY;
stop:
	sftl->failed = true;
	return err;
}

/* Stamp a page for the append point. A relocated type-1 user page keeps
 * the user epoch it was first written with; every other record carries the
 * epoch of its new sequence.
 */
static void sftl_stamp_page_at(struct apple_sftl *sftl, u8 *oob, bool relocated, bool gc, u64 base)
{
	unsigned int chunk;

	for (chunk = 0; chunk < 4; chunk++) {
		u8 *meta = oob + chunk * SFTL_META;
		u64 sequence = base + 1 + chunk;
		bool keep = relocated && meta[0] == 1 && (!meta[1] || (sftl->pool && meta[1] == 1)) &&
			    get_unaligned_le32(meta + 8) < sftl->geo->lpages;

		put_unaligned_le64(sequence << 16 | get_unaligned_le16(meta), meta);
		if (!gc && !keep)
			put_unaligned_le32(sequence >> 16, meta + 12);
	}
}

/* A page programmed at the append point (@address) goes into the map and
 * the block's summary; the block closes when it is full.
 */
static int sftl_publish_page(struct apple_sftl *sftl, u32 address, const u8 *oob,
			     const u8 *page)
{
	unsigned int chunk;
	int ret = 0;

	if (get_unaligned_le32(oob + 8) == SFTL_TRIM) {
		/* The writer follows the trim chunk with three pads. */
		sftl->append_has_trim = true;
		ret = sftl_apply_trim(sftl, page, address);
	} else {
		for (chunk = 0; chunk < 4; chunk++) {
			ret = sftl_replace(sftl, get_unaligned_le32(oob + chunk * SFTL_META + 8),
					   1, address + chunk);
			if (ret)
				break;
		}
	}
	if (ret) {
		sftl->failed = true;
		return ret;
	}
	for (chunk = 0; chunk < 4; chunk++)
		sftl_append_summary(sftl, oob + chunk * SFTL_META);
	sftl->sequence += 4;
	sftl->journal_sequence = sftl->sequence;
	sftl->append_position += 4;
	if (sftl_block_full(sftl)) {
		ret = sftl_close_block(sftl);
		if (ret)
			sftl->failed = true;
	}
	return ret;
}

static int sftl_check_move(struct apple_sftl *sftl, u32 address, const u8 *page,
			   const u8 *oob, u32 victim)
{
	unsigned int i, chunk;
	int ret = 0;

	if (!sftl_status_only(sftl)) {
		ret = sftl_read_address(sftl, address, &chunk);
		if (ret || memcmp(page, sftl->page, APPLE_PPN_PAGE_SIZE) ||
		    memcmp(oob, sftl->oob, APPLE_PPN_OOB_SIZE))
			goto failed;
	}
	/* verify=0 trusts program status for the destination. Both modes
	 * recheck the source mapping under the lock before publication.
	 */
	for (i = 0; i < 4; i++) {
		u32 key = get_unaligned_le32(oob + i * SFTL_META + 8);
		struct sftl_run *r = sftl_find(sftl, key);

		if (!r || r->provider == SFTL_UNMAPPED ||
		    (r->provider + key - r->start) / sftl_stride(sftl) != victim)
			goto failed;
	}
	return 0;
failed:
	sftl->failed = true;
	return ret ?: -EBADMSG;
}

/*
 * Program one page at the append point and publish it. SFTL_RETRY means the
 * block was given up and the page must be offered again after evacuation.
 */
static int sftl_append_once(struct apple_sftl *sftl, const u8 *page, u8 *oob,
			    bool relocated, u32 victim)
{
	u32 address;
	int ret;

	if (sftl->append_block == U32_MAX) {
		if (relocated && sftl->pool) {
			u32 landing;

			/* Evacuation already owns move/move_oob. Do not start
			 * foreground GC inside that page's append.
			 */
			ret = sftl_reuse_blank_dirty(sftl, &landing, jiffies + SFTL_CLAIM_TIMEOUT,
						    SFTL_CLAIM_DATA);
			if (!ret)
				sftl_open_block(sftl, landing);
		} else {
			ret = sftl_claim_block(sftl);
		}
		if (ret)
			return ret;
	}
	if (sftl->sequence > SFTL_SEQUENCE - 4)
		return -EOVERFLOW;
	sftl_stamp_page_at(sftl, oob, relocated, victim != 0, sftl->sequence);
	address = sftl->append_block * sftl_stride(sftl) + sftl->append_position;
	if (!relocated && sftl->geo->n42_install && sftl->ppn->ops->program_pages &&
	    READ_ONCE(program_batch) > 1) {
		struct apple_ppn_program row;

		ret = sftl_program_target(sftl, address, &row);
		if (!ret) {
			row.data = page;
			row.oob = oob;
			ret = sftl->ppn->ops->program_pages(sftl->ppn->priv, &row, 1);
		}
	} else {
		ret = sftl_program_address(sftl, address, page, oob);
	}
	if (ret)
		return sftl_give_up(sftl, address, page, oob, ret);
	if (victim) {
		ret = sftl_check_move(sftl, address, page, oob, victim);
		if (ret)
			return ret;
	}
	return sftl_publish_page(sftl, address, oob, page);
}

/* Gather live LBAs of a single GC victim or all given-up blocks, in logical order. */
static int sftl_collect_keys(struct apple_sftl *sftl, u32 victim, u32 **out, u32 *count)
{
	u32 stride = sftl_stride(sftl), n = 0, pass, *keys = NULL;
	struct rb_node *node;

	for (pass = 0; pass < 2; pass++) {
		for (node = rb_first(&sftl->runs); node; node = rb_next(node)) {
			const struct sftl_run *run = rb_entry(node, struct sftl_run, node);
			u32 first, last, block;

			if (run->provider == SFTL_UNMAPPED)
				continue;
			first = run->provider;
			last = run->provider + run->end - run->start - 1;
			for (block = first / stride; block <= last / stride; block++) {
				u32 from = max(first, block * stride);
				u32 to = min(last, block * stride + stride - 1), a;

				if (victim ? block != victim : !test_bit(block, sftl->abandoned))
					continue;
				for (a = from; a <= to; a++) {
					if (keys)
						keys[n] = run->start + a - first;
					n++;
				}
			}
		}
		if (pass || !n)
			break;
		keys = kvmalloc_array(n, sizeof(*keys), GFP_NOIO);
		if (!keys)
			return -ENOMEM;
		n = 0;
	}
	*out = keys;
	*count = n;
	return 0;
}

/* Read up to four live pages for relocation; a short tail repeats the last. */
static int sftl_load_move(struct apple_sftl *sftl, const u32 *keys, u32 count, u32 first, u32 victim)
{
	unsigned int c, chunk;
	int ret;

	for (c = 0; c < 4; c++) {
		u32 key = keys[min(first + c, count - 1)];
		const struct sftl_run *run = sftl_find(sftl, key);
		const u8 *meta;

		if (!run || run->provider == SFTL_UNMAPPED ||
		    (victim && (run->provider + key - run->start) / sftl_stride(sftl) != victim))
			return victim ? gc_refuse_map(victim, -EBADMSG) : -EBADMSG;
		ret = sftl_read_address(sftl, run->provider + key - run->start, &chunk);
		if (ret)
			return victim ? sftl_gc_read_error(victim, ret) : ret;
		meta = sftl->oob + chunk * SFTL_META;
		if (meta[0] != 1 && meta[0] != 2)
			return victim ? gc_refuse_record_kind(victim, -EBADMSG) : -EBADMSG;
		if (get_unaligned_le32(meta + 8) != key)
			return victim ? gc_refuse_source_lba(victim, -EBADMSG) : -EBADMSG;
		memcpy(sftl->move + c * SFTL_CHUNK, sftl->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
		memcpy(sftl->move_oob + c * SFTL_META, meta, SFTL_META);
		/* s_write_stamp_relocated_meta (12H321): keep the subtype,
		 * LBA and user word; type 2 denotes the final internal LBA.
		 */
		if (victim)
			sftl->move_oob[c * SFTL_META] = key == sftl->geo->lpages - 1 ? 2 : 1;
	}
	return 0;
}

/* Move everything out of the given-up blocks. Another failure gives up the
 * new block as well and starts over from the map.
 */
static int sftl_evacuate(struct apple_sftl *sftl)
{
	u32 *keys = NULL, count = 0, i;
	int ret = 0;

	while (sftl->evacuate && !ret) {
		sftl->evacuate = false;
		kvfree(keys);
		ret = sftl_collect_keys(sftl, 0, &keys, &count);
		for (i = 0; !ret && i < count && !sftl->evacuate; i += 4) {
			ret = sftl_load_move(sftl, keys, count, i, 0);
			if (ret) {
				sftl->failed = true;
				break;
			}
			ret = sftl_append_once(sftl, sftl->move, sftl->move_oob, true, 0);
			if (ret == SFTL_RETRY)
				ret = 0;
		}
	}
	/* Leave unfinished work for the next request unless the writer stopped. */
	if (ret && !sftl->failed)
		sftl->evacuate = true;
	kvfree(keys);
	return ret;
}

static int sftl_append(struct apple_sftl *sftl, const u8 *page, u8 *oob, bool relocated)
{
	int ret;

	do {
		ret = sftl_evacuate(sftl);
		if (!ret)
			ret = sftl_append_once(sftl, page, oob, relocated, 0);
	} while (ret == SFTL_RETRY);
	if (!ret)
		ret = sftl_evacuate(sftl);
	return ret;
}

/* The existing evacuation mover packs four live LBAs into a NAND page.
 * Pack multiple donors into the same append stream. Its summary and the
 * caller's staged host page remain private to their respective buffers.
 */
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || \
    IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
static int sftl_gc_save(struct apple_sftl *sftl);

/* A native data header and closed footer can supersede an old saved data
 * role. Physical ownership, read failures and older recovery roots still win.
 */
static bool sftl_gc_excluded(struct apple_sftl *sftl, u32 block)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	bool counted = test_bit(block, pool->gc_excluded);
	u8 role = sftl->roles[block];

	if (!sftl->lanes[block] || test_bit(block, sftl->unknown_lane_flags)) {
		if (!counted)
			gc_refuse_lanes(block, -ERANGE);
	} else if (test_bit(block, sftl->abandoned) || test_bit(block, sftl->head_unread) ||
		   test_bit(block, sftl->torn)) {
		if (!counted)
			gc_refuse_quarantine(block, -EOPNOTSUPP);
	} else if (sftl->wear[block] >= 0xfffe) {
		if (!counted)
			gc_refuse_wear(block, -EOPNOTSUPP);
	} else if (test_bit(block, sftl->vfl_reserved)) {
		if (!counted)
			gc_refuse_vfl(block, -EOPNOTSUPP);
	} else if (test_bit(block, sftl->reserved) || role == 5 || role == SFTL_CONTEXT || role == 8 || role > SFTL_DIRTY_FREE ||
		   (!test_bit(block, pool->runtime_data) &&
		    pool->media_kind[block] != SFTL_MEDIA_DATA_FOOTER)) {
		if (!counted)
			gc_refuse_owner(block, -EOPNOTSUPP);
	} else if (test_bit(block, sftl->fallback_live)) {
		if (!counted)
			gc_refuse_fallback(block, -EOPNOTSUPP);
	} else {
		return false;
	}
	__set_bit(block, pool->gc_excluded);
	return true;
}

static u32 sftl_gc_pick(struct apple_sftl *sftl, u32 room)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	u32 block, best = 0, min_score = U32_MAX;
	bool skipped = false;

	for (block = 1; block < sftl_data_limit(sftl); block++) {
		u32 capacity = sftl_slots(sftl, sftl->lanes[block]);
		u32 valid = pool->valid[block], score;

		if (!test_bit(block, pool->runtime_data) &&
		    pool->media_kind[block] != SFTL_MEDIA_DATA_FOOTER &&
		    sftl->roles[block] != SFTL_CLOSED_DATA)
			continue;
		if (test_bit(block, pool->gc_pending) || test_bit(block, pool->gc_landings) ||
		    block == sftl->append_block || block == pool->gc_site ||
		    block == pool->context_site || block == sftl->spare ||
		    sftl_gc_excluded(sftl, block))
			continue;
		if (round_up(valid, 4U) > room ||
		    valid >= capacity ||
		    (!valid && pool->lanes[block] && sftl_reuse_available(sftl, block)))
			continue;
		if (test_bit(block, pool->gc_unsupported)) {
			skipped = true;
			continue;
		}
		score = valid * sftl_stride(sftl) / capacity;
		if (score < min_score || (score == min_score && sftl->wear[block] < sftl->wear[best])) {
			best = block;
			min_score = score;
		}
	}
	if (skipped)
		gc_skipped_unsupported++;
	return best;
}

static unsigned int sftl_stripe_room(struct apple_sftl *sftl, unsigned int want);
static int sftl_append_stripe(struct apple_sftl *sftl, u32 logical_page, const u8 *data,
			      unsigned int count, unsigned int m, unsigned int *written,
			      u32 victim);

static int sftl_gc_move_victim(struct apple_sftl *sftl, u32 block, unsigned long deadline)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	struct apple_sftl_gc_block donor = {
		.block = block, .lanes = sftl->lanes[block], .closed = true,
	};
	unsigned long started = jiffies;
	u32 before = pool->valid[block], moved = 0, count, *keys = NULL;
	u8 *batch = NULL, *footer, flags = sftl->block_flags[block];
	int ret = 0;

	gc_victims++;
	if (!sftl->checkpoint_start || !test_bit(block, pool->runtime_data) ||
	    !test_bit(block, sftl->linux_erased)) {
		footer = kvmalloc(sftl->geo->footer_max * SFTL_CHUNK, GFP_NOIO);
		if (!footer) {
			ret = -ENOMEM;
			goto out;
		}
		ret = sftl_verify_closed(sftl, &donor, deadline, true, footer, &flags);
		kvfree(footer);
		if (ret)
			goto check_donor;
	}
	ret = sftl_collect_keys(sftl, block, &keys, &count);
	if (ret)
		goto out;
	if (count != before) {
		ret = gc_refuse_map(block, -EBADMSG);
		goto check_donor;
	}
	/* Suppress runtime retirement even for replay-only donors until their
	 * last replacement and the batched context have both been verified.
	 */
	__set_bit(block, pool->gc_pending);
	while (moved < count) {
		unsigned int m = sftl_stripe_room(sftl, min(DIV_ROUND_UP(count - moved, 4U),
							  READ_ONCE(program_batch)));
		unsigned int k, written = 0;

		if (time_after_eq(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		if (m && !batch)
			batch = kvmalloc_array(min_t(u32, SFTL_STRIPE_MAX, DIV_ROUND_UP(count, 4U)),
					       APPLE_PPN_PAGE_SIZE, GFP_NOIO);
		if (m && batch) {
			for (k = 0; k < m; k++) {
				ret = sftl_load_move(sftl, keys, count, moved + 4 * k, block);
				if (ret)
					break;
				memcpy(batch + k * APPLE_PPN_PAGE_SIZE, sftl->move, APPLE_PPN_PAGE_SIZE);
				memcpy(sftl->stripe_oob[k], sftl->move_oob, APPLE_PPN_OOB_SIZE);
			}
			if (ret)
				break;
			ret = sftl_append_stripe(sftl, 0, batch, count - moved, m, &written, block);
			if (ret)
				goto landing_error;
			if (written) {
				moved += written;
				continue;
			}
		}
		ret = sftl_load_move(sftl, keys, count, moved, block);
		if (ret)
			break;
		ret = sftl_append_once(sftl, sftl->move, sftl->move_oob, true, block);
		if (ret) {
landing_error:
			if (ret == -EBADMSG || ret == -ERANGE || ret == -EOPNOTSUPP)
				gc_refuse_landing(block, ret);
			goto unpin;
		}
		moved += min(4U, count - moved);
	}
	if (!ret && (pool->valid[block] || sftl_block_mapped(sftl, block)))
		ret = gc_refuse_map(block, -EBADMSG);
	if (!ret) {
		sftl->block_flags[block] = flags;
		pool->gc_count++;
		goto out;
	}
check_donor:
	/* Only the donor's format, metadata or mapped address rules it out.
	 * Resource, transport and landing failures say nothing about it.
	 */
	if (ret == -EOPNOTSUPP || ret == -EBADMSG || ret == -ERANGE) {
		__set_bit(block, pool->gc_unsupported);
		gc_unsupported_marked++;
	}
unpin:
	__clear_bit(block, pool->gc_pending);
out:
	kvfree(batch);
	kvfree(keys);
	gc_pages_moved += moved;
	if (!(gc_victims % 64))
		pr_debug("apple-sftl: gc block=%u valid=%u moved=%u ms=%u ret=%d\n",
			 block, before, moved, jiffies_to_msecs(jiffies - started), ret);
	return ret;
}

/* At most one completed victim per service, with a deadline across rejected
 * candidates as well. The append mutex protects the shared page and footer.
 */
static int sftl_gc_service(struct apple_sftl *sftl, unsigned long deadline)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	u32 capacity, room, block;
	int ret;

	if (sftl->btoc_read_only)
		return -EROFS;
	if (!pool || !pool->gc_landing || pool->gc_landing != sftl->append_block ||
	    pool->gc_count >= SFTL_GC_BATCH || sftl->failed || sftl->evacuate)
		return 0;
	capacity = sftl_slots(sftl, sftl->lanes[pool->gc_landing]);
	room = capacity - sftl->append_position;
	if (room < sftl->geo->footer_max + 4)
		goto done;
	room -= sftl->geo->footer_max + 4;
	while ((block = sftl_gc_pick(sftl, room))) {
		ret = sftl_gc_move_victim(sftl, block, deadline);
		if (!ret)
			return 0;
		if (ret == SFTL_RETRY)
			return -EIO;
		if (sftl->failed)
			return ret;
		/* A deadline after some copies leaves the donor intact and
		 * smaller. Its next pass gathers keys from the current map.
		 */
		if (ret == -ETIMEDOUT)
			return 0;
		if (!test_bit(block, pool->gc_unsupported))
			return ret;
		if (time_after_eq(jiffies, deadline))
			return 0;
	}
done:
	pool->gc_landing = 0;
	return 0;
}

struct sftl_gc_space {
	u32 proposed, certified, next, context;
};

/* Include the final context, exclude the GC reservation. A proposal only
 * contributes to the upper bound. Only certified slots can admit a write.
 */
static struct sftl_gc_space sftl_gc_space(struct apple_sftl *sftl)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	struct sftl_gc_space space = {};
	u32 block, free = 0, site = 0, site_slots = 0;

	for (block = 1; block < sftl_data_limit(sftl); block++) {
		u32 slots = sftl_slots(sftl, pool->lanes[block]);

		if (block == pool->gc_site || !slots ||
		    pool->lanes[block] != sftl->lanes[block] ||
		    !sftl_reuse_available(sftl, block) || pool->valid[block])
			continue;
		space.proposed += slots;
		if (!test_bit(block, pool->unchecked))
			space.certified += slots;
		else if (!space.next || sftl->wear[block] < sftl->wear[space.next])
			space.next = block;
		if (block == pool->context_site)
			continue;
		free++;
		if (slots >= sftl_max_save_slots(sftl) &&
		    (slots > site_slots || (slots == site_slots && sftl->wear[block] < sftl->wear[site]))) {
			site = block;
			site_slots = slots;
		}
	}
	space.context = free >= 2 ? site : 0;
	return space;
}

/* Validate only as much media as this admission decision depends on. */
static bool sftl_gc_has_space(struct apple_sftl *sftl, u32 need, unsigned long deadline)
{
	struct sftl_gc_space space;

	for (;;) {
		space = sftl_gc_space(sftl);
		if (space.certified >= need)
			return true;
		if (space.proposed < need || !space.next || time_after_eq(jiffies, deadline))
			return false;
		sftl_certify_reuse(sftl, space.next, deadline);
	}
}

static bool sftl_gc_allowed(struct apple_sftl *sftl)
{
	return sftl->pool->maps_complete && !sftl->tolerated;
}

/* Only the seven-block floor is certified in a host claim. Work toward
 * the four-block margin one candidate per lock hold, then reserve a save
 * site and use the open Linux landing for relocation under pressure.
 */
static void sftl_gc_prepare_landing(struct apple_sftl *sftl)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	unsigned long deadline = jiffies + SFTL_CLAIM_TIMEOUT;
	struct sftl_gc_space space;
	u32 block = sftl->append_block, nominal = sftl_stride(sftl), site;

	if (!sftl->writer_prepared || block == U32_MAX || !sftl_gc_allowed(sftl) ||
	    test_bit(block, pool->gc_landings) || !test_bit(block, sftl->linux_erased))
		return;
	space = sftl_gc_space(sftl);
	if (space.certified >= 11 * nominal)
		return;
	if (space.proposed >= 11 * nominal && space.next) {
		sftl_certify_reuse(sftl, space.next, deadline);
		sftl_gc_wake(sftl);
		return;
	}
	/* This writer has consumed the four-block margin above the floor. */
	sftl_request_prune(sftl);
	if (!pool->gc_site) {
		site = space.context;
		if (!site)
			return;
		if (space.proposed >= 7 * nominal + sftl_slots(sftl, pool->lanes[site]) &&
		    space.certified < 7 * nominal + sftl_slots(sftl, pool->lanes[site]) && space.next) {
			sftl_certify_reuse(sftl, space.next, deadline);
			sftl_gc_wake(sftl);
			return;
		}
		if (!sftl_certify_reuse(sftl, site, deadline)) {
			sftl_gc_wake(sftl);
			return;
		}
		pool->gc_site = site;
		if (sftl_gc_space(sftl).certified < 7 * nominal) {
			pool->gc_site = 0;
			return;
		}
	}
	pool->gc_landing = block;
	__set_bit(block, pool->gc_landings);
	sftl_gc_wake(sftl);
}

static int sftl_gc_thread(void *arg)
{
	struct apple_sftl *sftl = arg;
	unsigned int noio = memalloc_noio_save();

	while (!kthread_should_stop()) {
		struct sftl_reclaim_pool *pool;
		bool wake;
		int ret = 0;

		wait_event_interruptible_timeout(sftl->gc_wait,
			kthread_should_stop() || atomic_read(&sftl->gc_wake), 2 * HZ);
		if (kthread_should_stop())
			break;
		mutex_lock(sftl->disk_io_lock);
		mutex_lock(&sftl->lock);
		wake = atomic_xchg(&sftl->gc_wake, 0);
		pool = sftl->pool;
		if (sftl->btoc_read_only || sftl->failed || sftl->evacuate ||
		    (sftl->write_fenced && !sftl->nr_write_fence_more &&
		     sftl->write_fence_start >= sftl->write_fence_end) ||
		    (!wake && time_before(jiffies, sftl->last_io + 2 * HZ)))
			goto unlock;
		if (sftl->reuse_scan_pending) {
			sftl_scan_reuse(sftl);
			sftl_gc_wake(sftl);
		} else if (sftl->prune_requested && sftl->append_block == U32_MAX &&
			   !pool->gc_count) {
			sftl->prune_requested = false;
			if (pool->nr_fallback_sites)
				ret = sftl_prune_fallbacks(sftl);
		} else if (pool->gc_count >= SFTL_GC_BATCH) {
			ret = sftl_gc_save(sftl);
		} else if (pool->gc_landing && pool->gc_landing == sftl->append_block) {
			u32 before = pool->gc_count;

			ret = sftl_gc_service(sftl, jiffies + SFTL_GC_TIMEOUT);
			if (!ret && pool->gc_count != before)
				sftl_gc_wake(sftl);
		} else {
			sftl_gc_prepare_landing(sftl);
		}
		if (ret)
			pr_warn_ratelimited("apple-sftl: background maintenance failed (%d)\n", ret);
unlock:
		mutex_unlock(&sftl->lock);
		mutex_unlock(sftl->disk_io_lock);
		cond_resched();
	}
	memalloc_noio_restore(noio);
	return 0;
}

static int sftl_gc_claim(struct apple_sftl *sftl, unsigned long deadline)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	u32 block, slots, site, credit = 0, nominal = sftl_stride(sftl);
	u32 floor = 7 * nominal, landing, previous, need, victim;
	unsigned long copy_deadline;
	bool pressure, mandatory, stalled = false;
	int ret;

again:
	if (time_after_eq(jiffies, deadline))
		return -ETIMEDOUT;
	if (sftl->gc_task) {
		ret = sftl_reuse_pick(sftl, 0, &landing);
		if (!ret) {
			slots = sftl_slots(sftl, sftl->lanes[landing]);
			if (!sftl_certify_reuse(sftl, landing, deadline))
				goto again;
			if (sftl_gc_has_space(sftl, slots + floor, deadline)) {
				ret = sftl_reuse_blank_dirty(sftl, &landing, deadline, SFTL_CLAIM_LANDING);
				if (!ret) {
					sftl_open_block(sftl, landing);
					if (sftl_gc_space(sftl).certified < 11 * nominal)
						sftl_gc_wake(sftl);
				}
				return ret;
			}
		} else if (ret != -ENOSPC) {
			return ret;
		}
		/* Normal admission could not preserve the seven-block floor. */
		sftl_request_prune(sftl);
	}
	pressure = sftl_gc_allowed(sftl) &&
		   (sftl->gc_task || !sftl_gc_has_space(sftl, 4 + 17 * nominal, deadline));
	site = pressure && !pool->gc_site ? sftl_gc_space(sftl).context : 0;
	if (site) {
		if (!sftl_certify_reuse(sftl, site, deadline))
			goto again;
		pool->gc_site = site;
	}
	ret = sftl_reuse_pick(sftl, 0, &landing);
	if (ret && ret != -ENOSPC)
		return ret;
	slots = ret ? 0 : sftl_slots(sftl, sftl->lanes[landing]);
	if (!ret && pressure && pool->gc_site) {
		victim = sftl_gc_pick(sftl, nominal - sftl->geo->footer_max - 4);
		need = victim ? round_up(pool->valid[victim], 4U) + sftl->geo->footer_max + 4 : 0;
		if (slots < need && !sftl_reuse_pick(sftl, need, &landing))
			slots = sftl_slots(sftl, sftl->lanes[landing]);
	}
	/* Charge the whole new landing at admission. Even the last host page
	 * in its tail must leave seven nominal blocks, including final_site.
	 */
	if (!ret && !sftl_certify_reuse(sftl, landing, deadline)) {
		if (site)
			pool->gc_site = 0;
		goto again;
	}
	mandatory = !sftl_gc_has_space(sftl, slots + floor, deadline);
	if (pool->gc_count && (ret == -ENOSPC || mandatory || (!sftl->gc_task && pool->gc_count >= SFTL_GC_BATCH))) {
		previous = sftl_gc_space(sftl).certified;
		ret = sftl_gc_save(sftl);
		if (ret)
			return ret;
		/* 0x80dd381c steps while below the floor; each step frees its
		 * victim. Stop only when a released batch freed nothing.
		 */
		stalled = sftl_gc_space(sftl).certified <= previous;
		deadline = jiffies + SFTL_CLAIM_TIMEOUT;
		goto again;
	}
	if (ret)
		return ret;
	if (mandatory && (stalled || !pressure || !pool->gc_site ||
	    !sftl_gc_pick(sftl, slots - sftl->geo->footer_max - 4)))
		return -ENOSPC;

	ret = sftl_reuse_blank_dirty(sftl, &landing, deadline, SFTL_CLAIM_LANDING);
	if (ret)
		return ret;
	sftl_open_block(sftl, landing);
	if (!pressure || !pool->gc_site)
		return 0;
	pool->gc_landing = landing;
	__set_bit(landing, pool->gc_landings);
	copy_deadline = jiffies + SFTL_GC_TIMEOUT;
	if (!mandatory) {
		if (!sftl->gc_task)
			return sftl_gc_service(sftl, copy_deadline);
		sftl_gc_wake(sftl);
		return 0;
	}

	/* A cold start can already be below the floor. Copy into a distinct
	 * landing while the host waits. Only verified, released capacity can
	 * admit its write. As in sftl_compact, the verified stream keeps its
	 * cursor and BTOC across the save; later runs have new weave sequences.
	 * A batch that cannot restore the floor parks and fails this claim;
	 * a later claim collects again while saves keep releasing capacity.
	 */
	do {
		previous = pool->gc_count;
		ret = sftl_gc_service(sftl, copy_deadline);
		if (ret)
			goto park;
	} while (pool->gc_count != previous && pool->gc_count < SFTL_GC_BATCH &&
		 !time_after_eq(jiffies, copy_deadline));
	for_each_set_bit(block, pool->gc_pending, sftl_data_limit(sftl))
		credit += sftl_slots(sftl, sftl->lanes[block]);
	if (!pool->gc_count || !sftl_gc_has_space(sftl, floor - min(floor, credit), deadline)) {
		ret = -ENOSPC;
		goto park;
	}
	ret = sftl_gc_save(sftl);
	if (!ret && sftl_gc_has_space(sftl, floor, deadline))
		return 0;
	if (!ret)
		ret = -ENOSPC;
park:
	/* No host record was staged here. A partly filled GC stream remains
	 * readable/replayable; relinquish its tail so the final save can run.
	 */
	if (sftl->append_block == landing) {
		sftl->append_block = U32_MAX;
		if (sftl->append_position)
			sftl_set_role(sftl, landing, SFTL_ABANDONED_DATA);
		else
			sftl_set_role(sftl, landing, SFTL_CLEAN_FREE);
	}
	return ret;
}
#else
static int sftl_prune_fallbacks(struct apple_sftl *sftl)
{
	return 0;
}

static int sftl_gc_service(struct apple_sftl *sftl, unsigned long deadline)
{
	return 0;
}

static int sftl_gc_claim(struct apple_sftl *sftl, unsigned long deadline)
{
	u32 block;
	int ret = sftl_reuse_blank_dirty(sftl, &block, deadline, SFTL_CLAIM_DATA);

	if (!ret)
		sftl_open_block(sftl, block);
	return ret;
}
#endif

void apple_sftl_start_gc(struct apple_sftl *sftl, struct mutex *disk_io_lock)
{
#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
	struct task_struct *task;

	mutex_lock(&sftl->lock);
	if (sftl->pool) {
		sftl->disk_io_lock = disk_io_lock;
		atomic_set(&sftl->gc_wake, 1);
		task = kthread_run(sftl_gc_thread, sftl, "apple-sftl-gc");
		if (!IS_ERR(task))
			sftl->gc_task = task;
		else
			pr_warn("apple-sftl: GC thread unavailable (%ld)\n", PTR_ERR(task));
	}
	mutex_unlock(&sftl->lock);
#endif
}

static bool sftl_fence_range_allows(u32 start, u32 end, u32 logical_page, unsigned int count)
{
	return start < end && logical_page >= start && logical_page < end &&
	       count <= end - logical_page;
}

static bool sftl_fence_allows(struct apple_sftl *sftl, u32 logical_page, unsigned int count)
{
	u32 i;

	if (sftl_fence_range_allows(sftl->write_fence_start, sftl->write_fence_end,
				    logical_page, count))
		return true;
	for (i = 0; i < sftl->nr_write_fence_more; i++)
		if (sftl_fence_range_allows(sftl->write_fence_more[i][0],
					    sftl->write_fence_more[i][1], logical_page, count))
			return true;
	return false;
}

/* Caller holds sftl->lock and checked the fence. One NAND page, 1..4 logical pages. */
static int sftl_write_page(struct apple_sftl *sftl, u32 logical_page,
			   const u8 *data, unsigned int count)
{
	unsigned int chunk;
	int ret;

	if (sftl->failed)
		return -EIO;
	if (sftl->sequence > SFTL_SEQUENCE - 4)
		return -EOVERFLOW;
	ret = sftl_writer_prepare(sftl, true);
	if (ret)
		return ret;
	for (chunk = 0; chunk < 4; chunk++) {
		unsigned int index = min(chunk, count - 1);

		memcpy(sftl->stage + chunk * SFTL_CHUNK, data + index * SFTL_CHUNK, SFTL_CHUNK);
		sftl_data_meta(sftl->stage_oob + chunk * SFTL_META, 0, logical_page + index);
	}
	return sftl_append(sftl, sftl->stage, sftl->stage_oob, false);
}

/*
 * How many whole pages a stripe may take at the append point: at most
 * @want, in lane order in the open block, none of them past the point where
 * the block must close (the last one may close it), and nothing pending.
 * 0 or 1: write page by page.
 */
static unsigned int sftl_stripe_room(struct apple_sftl *sftl, unsigned int want)
{
	u32 block = sftl->append_block, slots;
	unsigned int m;

	if (sftl->btoc_read_only || want < 2 || !sftl->ppn->ops->program_pages || block == U32_MAX ||
	    sftl->evacuate || sftl->failed || !sftl->writer_prepared)
		return 0;
	m = min_t(unsigned int, want, SFTL_STRIPE_MAX);
	if (!sftl->geo->n42_install)
		m = min3(m, 4U, (unsigned int)hweight16(sftl->lanes[block]));
	if (sftl->sequence > SFTL_SEQUENCE - 4ULL * m - 4)
		return 0;
	slots = sftl_slots(sftl, sftl->lanes[block]);
	for (; m >= 2; m--) {
		u32 before_last = sftl->append_position + 4 * (m - 1);

		/* After m - 1 pages the block must still be open. */
		if (!sftl->geo->summary_sequences) {
			if (before_last < sftl->append_capacity)
				break;
		} else if (before_last + sftl_footer_chunks_for(sftl->footer_runs + 4 * m) < slots) {
			break;
		}
	}
	return m >= 2 ? m : 0;
}

static void sftl_pack_next_stripe(void *priv)
{
	struct sftl_next_stripe *next = priv;
	unsigned int i, c;

	for (i = 0; i < next->rows; i++) {
		for (c = 0; c < 4; c++) {
			u64 seq = next->base + 4 * i + c + 1;
			u32 key = next->first + min(4 * i + c, next->count - 1);

			sftl_data_meta(next->oob[i] + c * SFTL_META, seq, key);
		}
	}
	next->ready = true;
}

/*
 * Program @m pages of user data at the append point at once. On success
 * they are published in order, exactly as m single appends would be.
 * If any fails, a later page may still have landed: every sequence of the
 * stripe is spent, nothing of it is published, the block is given up as
 * for a single failed page, and *written stays 0 so the caller writes all
 * of it again page by page (after the evacuation). iOS replays a blank
 * page in an open block as a blank token and a torn one as uECC, and the
 * new copies carry higher sequences.
 */
static int sftl_append_stripe(struct apple_sftl *sftl, u32 logical_page, const u8 *data,
			      unsigned int count, unsigned int m, unsigned int *written,
			      u32 victim)
{
	struct apple_ppn_program *prog = sftl->stripe_prog;
	u32 first = sftl->append_block * sftl_stride(sftl) + sftl->append_position;
	u64 base = sftl->sequence;
	struct sftl_next_stripe *next = sftl->next_stripe;
	bool packed = !victim && next && next->ready && next->first == logical_page &&
		      next->base == base && next->count == count && next->rows >= m;
	unsigned int k, chunk, failed;
	int ret, rr;

	*written = 0;
	for (k = 0; k < m; k++) {
		unsigned int left = count - 4 * k, n = min(left, 4U);
		u8 *oob = sftl->stripe_oob[k];
		const u8 *page = data + 4 * k * SFTL_CHUNK;

		ret = sftl_program_target(sftl, first + 4 * k, &prog[k]);
		if (ret) {
			m = k;
			break;
		}
		if (!victim && n < 4) {
			/* The last page of a short write repeats its last logical page. */
			for (chunk = 0; chunk < 4; chunk++)
				memcpy(sftl->stage + chunk * SFTL_CHUNK,
				       page + min(chunk, n - 1) * SFTL_CHUNK, SFTL_CHUNK);
			page = sftl->stage;
		}
		if (packed) {
			memcpy(oob, next->oob[k], APPLE_PPN_OOB_SIZE);
		} else {
			for (chunk = 0; !victim && chunk < 4; chunk++)
				sftl_data_meta(oob + chunk * SFTL_META, 0,
					       logical_page + 4 * k + min(chunk, n - 1));
			sftl_stamp_page_at(sftl, oob, !!victim, !!victim, base + 4 * k);
		}
		prog[k].data = page;
		prog[k].oob = oob;
		prog[k].ret = 0;
	}
	if (m < 2)
		return 0;	/* page by page from here */
	if (!victim && count > 4 * m && sftl->ppn->ops->program_pages_prepare) {
		if (!next)
			next = sftl->next_stripe = kzalloc(sizeof(*next), GFP_NOIO);
		if (next) {
			next->base = base + 4 * m;
			next->first = logical_page + 4 * m;
			next->count = count - 4 * m;
			next->rows = min_t(unsigned int, SFTL_STRIPE_MAX, DIV_ROUND_UP(next->count, 4));
			/* The callback is optional when hardware selects singles. */
			next->ready = false;
			ret = sftl->ppn->ops->program_pages_prepare(sftl->ppn->priv, prog, m,
								    sftl_pack_next_stripe, next);
			goto completed;
		}
	}
	ret = sftl->ppn->ops->program_pages(sftl->ppn->priv, prog, m);
completed:
	if (!ret) {
		stripes++;
		stripe_pages += m;
		for (k = 0; victim && k < m; k++) {
			ret = sftl_check_move(sftl, first + 4 * k, prog[k].data, prog[k].oob, victim);
			if (ret) {
				sftl->sequence = sftl->journal_sequence = base + 4ULL * m;
				return ret;
			}
		}
		for (k = 0; k < m; k++) {
			ret = sftl_publish_page(sftl, first + 4 * k, sftl->stripe_oob[k], prog[k].data);
			if (ret) {
				sftl->sequence = sftl->journal_sequence = base + 4ULL * m;
				return ret;
			}
		}
		*written = min(count, 4 * m);
		return 0;
	}
	stripe_failures++;
	for (failed = 0; failed < m && !prog[failed].ret; failed++)
		;
	if (failed == m)
		failed = 0;
	rr = sftl_give_up(sftl, first + 4 * failed, prog[failed].data, prog[failed].oob,
			  prog[failed].ret ? prog[failed].ret : ret);
	if (sftl->sequence < base + 4ULL * m) {
		sftl->sequence = base + 4ULL * m;
		sftl->journal_sequence = sftl->sequence;
	}
	return !victim && rr == SFTL_RETRY ? 0 : rr;
}

int apple_sftl_write(struct apple_sftl *sftl, u32 logical_page,
		     const u8 *data, unsigned int count)
{
	int ret;

	if (!sftl || !data || !count || count > 4 || logical_page >= sftl->geo->disk_pages ||
	    count > sftl->geo->disk_pages - logical_page)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	sftl->last_io = jiffies;
	if (sftl->write_fenced && !sftl_fence_allows(sftl, logical_page, count))
		ret = -EPERM;
	else {
		ret = sftl->gc_task ? 0 : sftl_gc_service(sftl, jiffies + SFTL_GC_TIMEOUT);
		if (!ret)
			ret = sftl_write_page(sftl, logical_page, data, count);
	}
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_write);

/*
 * Up to APPLE_SFTL_WRITE_MAX consecutive logical pages, four to a NAND page
 * from @logical_page on, as that many apple_sftl_write calls would write
 * them. With program_batch > 1 whole runs of pages go out as stripes.
 */
int apple_sftl_write_multi(struct apple_sftl *sftl, u32 logical_page,
			   const u8 *data, unsigned int count)
{
	unsigned int done = 0, written, n, m;
	int ret = 0;

	if (!sftl || !data || !count || count > APPLE_SFTL_WRITE_MAX ||
	    logical_page >= sftl->geo->disk_pages ||
	    count > sftl->geo->disk_pages - logical_page)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	sftl->last_io = jiffies;
	if (sftl->write_fenced && !sftl_fence_allows(sftl, logical_page, count)) {
		ret = -EPERM;
		goto out;
	}
	ret = sftl->gc_task ? 0 : sftl_gc_service(sftl, jiffies + SFTL_GC_TIMEOUT);
	while (!ret && done < count) {
		n = min(count - done, 4U);
		m = sftl_stripe_room(sftl, min(DIV_ROUND_UP(count - done, 4U),
					       READ_ONCE(program_batch)));
		written = 0;
		if (m)
			ret = sftl_append_stripe(sftl, logical_page + done,
						 data + done * SFTL_CHUNK, count - done, m,
						 &written, 0);
		if (!ret && !written) {
			ret = sftl_write_page(sftl, logical_page + done,
					      data + done * SFTL_CHUNK, n);
			written = n;
		}
		done += written;
	}
out:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_write_multi);

int apple_sftl_trim(struct apple_sftl *sftl, u32 logical_page, unsigned int count)
{
	u8 oob[APPLE_PPN_OOB_SIZE];
	struct sftl_run *run;
	unsigned int i;
	int ret;

	if (!sftl || !count || logical_page >= sftl->geo->disk_pages ||
	    count > sftl->geo->disk_pages - logical_page)
		return -EINVAL;
	if (!sftl->geo->n42_install)
		return -EOPNOTSUPP;
	mutex_lock(&sftl->lock);
	sftl->last_io = jiffies;
	if (!sftl->write_fenced || !sftl_fence_allows(sftl, logical_page, count)) {
		ret = -EPERM;
		goto out;
	}
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	run = sftl_find(sftl, logical_page);
	if (run && run->provider == SFTL_UNMAPPED && count <= run->end - logical_page) {
		ret = 0;
		goto out;
	}
	ret = sftl_writer_prepare(sftl, true);
	if (ret)
		goto out;
	/* 12H321 0x80dd79ac: count followed by (start, length) in 4 KiB
	 * LBAs. Use a single range and pad the remaining program unit: an
	 * open-block replay reads only the first chunk of adjacent trims.
	 */
	memset(sftl->stage, 0, APPLE_PPN_PAGE_SIZE);
	put_unaligned_le32(1, sftl->stage);
	put_unaligned_le32(logical_page, sftl->stage + 4);
	put_unaligned_le32(count, sftl->stage + 8);
	for (i = 0; i < 4; i++)
		sftl_data_meta(oob + i * SFTL_META, 0, i ? SFTL_PAD : SFTL_TRIM);
	oob[0] = 2;
	ret = sftl_append(sftl, sftl->stage, oob, false);
out:
	mutex_unlock(&sftl->lock);
	return ret;
}

int apple_sftl_flush(struct apple_sftl *sftl)
{
	int ret;

	if (!sftl)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	/* Each program is complete and verified before apple_sftl_write returns. */
	ret = sftl->failed ? -EIO : 0;
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_flush);

/*
 * Restrict logical writes on this SFTL instance strictly to [start, end).
 * Passing start >= end (e.g. 0, 0) sets an empty fence that refuses every
 * write with -EPERM. Once fenced, the fence stays active for the lifetime
 * of the instance.
 */
void apple_sftl_set_write_fence(struct apple_sftl *sftl, u32 start, u32 end)
{
	if (!sftl)
		return;
	mutex_lock(&sftl->lock);
	sftl->write_fenced = true;
	sftl->write_fence_start = start;
	sftl->write_fence_end = end;
	sftl->nr_write_fence_more = 0;
	mutex_unlock(&sftl->lock);
}
EXPORT_SYMBOL_GPL(apple_sftl_set_write_fence);

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || \
    IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
/*
 * Rung 3: a program-only native checkpoint (12H321 1-site profile).
 *
 * The live map and the loaded context prefix become one new generation in a
 * verified blank clean-free block; the previous context block is not erased.
 * This is the state iOS itself is in between cxtSaveBase and the erase of the
 * old sites (0x80dd10e0 -> 0x80dd1864). At boot, 12H321 picks the base with
 * the highest sequence and erases every context block it does not name
 * (0x80dd07ac), so the old block is reclaimed by iOS (docs/a6/n42-cxt-lifecycle-re.md).
 *
 * The saved table follows the media: a clean-free or open-data entry whose
 * block now holds data (written after the old checkpoint, by iOS or by
 * Linux) becomes closed data, with the summary flags when it has one, and
 * an open-data entry that is still open keeps its stream. Valid counts and
 * stat 9 come from the map (apple_sftl_account_map); other cached statistics,
 * wear and read counts are kept, as iOS keeps them across a save.
 *
 * A block erased here (dirty-free reuse) saves its new wear, and if it is
 * still blank it is saved clean, as 0x80dd650c leaves it after an erase; the
 * boot scan keeps a blank block whose saved role is 1 clean (s_cxt_boot).
 */
static int sftl_ckpt_reconcile(struct apple_sftl *sftl, struct apple_sftl_snapshot *snap,
			       const struct apple_sftl_layout *layout, u32 skip,
			       struct apple_sftl_checkpoint_report *rep)
{
	u32 stride = sftl_stride(sftl), per_record = SFTL_CHUNK / 8, block;
	unsigned int chunk;
	int ret;

	for (block = 1; block < layout->subblocks; block++) {
		u8 *e = snap->opaque[layout->sb_start + block / per_record].data +
			(block % per_record) * 8;
		u32 slots, tail;
		bool fresh;

		if (sftl->pool && test_bit(block, sftl->pool->gc_pending)) {
			u32 per = SFTL_CHUNK / sizeof(u32);
			u8 *reads = snap->opaque[layout->read_count_start + block / per].data;

			if (sftl->pool->valid[block] || sftl_block_mapped(sftl, block))
				return -EBADMSG;
			put_unaligned_le32(0, reads + (block % per) * sizeof(u32));
			e[0] = SFTL_DIRTY_FREE;
			e[1] = sftl->block_flags[block];
			put_unaligned_le16(sftl->wear[block], e + 6);
			continue;
		}
		if (sftl->pool && test_bit(block, sftl->linux_erased)) {
			u32 per = SFTL_CHUNK / sizeof(u32);
			u8 *reads = snap->opaque[layout->read_count_start + block / per].data;
			u32 seq_per = SFTL_CHUNK / sizeof(struct apple_sftl_user_seq);
			u8 *seq = snap->opaque[layout->user_seq_start + block / seq_per].data;

			e[0] = sftl->roles[block];
			e[1] = sftl->block_flags[block];
			put_unaligned_le16(sftl->wear[block], e + 6);
			put_unaligned_le32(0, reads + (block % per) * sizeof(u32));
			/* A closed block has a fresh summary from sftl_close_block. */
			if (e[0] == SFTL_CLOSED_DATA)
				rep->reconciled_closed++;
			else
				memset(seq + (block % seq_per) * sizeof(struct apple_sftl_user_seq),
				       0, sizeof(struct apple_sftl_user_seq));
			/* checkpoint_build derives all valid counts from the live map. */
			continue;
		}

		if (sftl->pool && (test_bit(block, sftl->pool->boot_retired) ||
				   test_bit(block, sftl->pool->runtime_retired))) {
			e[0] = sftl->roles[block];
			e[1] = sftl->block_flags[block];
			continue;
		}

		/*
		 * A block the old table saves as context that starts with a data
		 * record is a former context site iOS refilled with data; its
		 * boot scan types it closed data, so save it that way.
		 */
		if (e[0] == SFTL_CONTEXT && sftl->geo->stale_context_role && block != skip &&
		    sftl->lanes[block] && block < sftl_data_limit(sftl)) {
			ret = sftl_read_address(sftl, block * stride, &chunk);
			if (ret)
				return ret;
			if (sftl->oob[0] == 1 || sftl->oob[0] == 2) {
				slots = sftl_slots(sftl, sftl->lanes[block]);
				ret = sftl_read_address(sftl, block * stride + slots - 4, &chunk);
				if (ret)
					return ret;
				e[0] = SFTL_CLOSED_DATA;
				e[1] = sftl->oob[0] == 0x1c ? sftl->oob[1] : 0;
				rep->reconciled_closed++;
			}
			continue;
		}
		if ((e[0] != SFTL_CLEAN_FREE && e[0] != SFTL_OPEN_DATA &&
		     e[0] != SFTL_DIRTY_FREE && e[0] != 2) || block == skip ||
		    !sftl->lanes[block] || block >= sftl_data_limit(sftl))
			continue;
		if (test_bit(block, sftl->linux_erased))
			put_unaligned_le16(sftl->wear[block], e + 6);
		ret = sftl_read_address(sftl, block * stride, &chunk);
		if (ret)
			return ret;
		if (sftl_erased(sftl->page, APPLE_PPN_PAGE_SIZE) &&
		    sftl_erased(sftl->oob, APPLE_PPN_OOB_SIZE)) {
			if (e[0] == SFTL_OPEN_DATA)
				return -EBADMSG;	/* a saved stream must have data */
			if (test_bit(block, sftl->linux_erased) && e[0] == SFTL_DIRTY_FREE) {
				e[0] = SFTL_CLEAN_FREE;
				e[1] = 0;
			}
			continue;
		}
		/* Data written after the old checkpoint starts past its sequence;
		 * a dirty block's obsolete data starts before it.
		 */
		fresh = sftl_sequence(sftl->oob) > sftl->checkpoint_sequence;
		if (e[0] != SFTL_OPEN_DATA && !fresh) {
			if (e[0] == SFTL_CLEAN_FREE)
				return -EBADMSG;	/* a clean block with old data */
			continue;
		}
		if (sftl->oob[0] != 1 && sftl->oob[0] != 2)
			return -EBADMSG;	/* only data may start a data block */
		slots = sftl_slots(sftl, sftl->lanes[block]);
		tail = block * stride + slots - 4;
		ret = sftl_read_address(sftl, tail, &chunk);
		if (ret)
			return ret;
		if (sftl->oob[0] == 0x1c) {
			e[0] = SFTL_CLOSED_DATA;
			e[1] = sftl->oob[1];
			rep->reconciled_closed++;
		} else if (e[0] != SFTL_OPEN_DATA) {
			/* Open after the old checkpoint, as 12H321's boot scan types it. */
			e[0] = SFTL_CLOSED_DATA;
			e[1] = 0;
			rep->reconciled_open++;
		}
	}
	return 0;
}

/*
 * A single writer holds the map lock from relocation through retirement.
 * The cold scan recorded a sequence bound for every journal block. Recheck
 * the media of any block programmed or erased since that scan (status-only
 * programs need not have had readback). If every bound precedes the new
 * base, boot replay cannot apply a data run, trim or stop token. Thus the
 * independently decoded checkpoint IS the recovered map, including every
 * relocated LBA. Unknown bounds or changed VFL ownership need cold recovery.
 */
static int sftl_gc_check_journal(struct apple_sftl *live, struct apple_sftl *cold,
				 u32 old_site, u32 new_site, u64 base)
{
	struct sftl_ios_block entry;
	struct sftl_ios_scan scan = { .threshold = base, .blocks = &entry };
	struct sftl_reclaim_pool *pool = cold->pool;
	u64 floor = cold->checkpoint_sequence;
	u32 block, next = 0;
	int ret = 0;

	for (block = 1; block < cold->geo->subblocks; block++) {
		u8 head[SFTL_META], kind;
		unsigned int chunk;

		if (block == old_site || block == new_site)
			continue;
		if (test_bit(block, live->pool->media_changed)) {
			if (block >= next && sftl_can_prefetch(cold)) {
				u32 heads[2 * SFTL_SCAN_DEPTH], n = 0;

				for (next = block; next < cold->geo->subblocks && n < ARRAY_SIZE(heads); next++)
					if (next != old_site && next != new_site &&
					    test_bit(next, live->pool->media_changed))
						heads[n++] = next * sftl_stride(cold);
				sftl_prefetch(cold, 0, heads, n);
			}
			ret = sftl_read_open(cold, block * sftl_stride(cold), &chunk);
			if (ret)
				break;
			memcpy(head, cold->oob, sizeof(head));
			if (head[0] == 1 || head[0] == 2) {
				scan.nr_blocks = scan.nr_runs = 0;
				ret = sftl_ios_scan_block(cold, &scan, head, block, &floor);
				if (ret)
					break;
			} else if (!sftl_erased(cold->oob, sizeof(cold->oob)) ||
				   !sftl_erased(cold->page, APPLE_PPN_PAGE_SIZE)) {
				ret = -EBADMSG;
				break;
			}
		} else {
			pool->media_high[block] = live->pool->media_high[block];
			pool->media_kind[block] = live->pool->media_kind[block];
		}
		if (pool->media_high[block] >= base) {
			ret = -EBADMSG;
			break;
		}
		kind = pool->media_kind[block];
		if (kind == SFTL_MEDIA_DATA_FOOTER && pool->media_high[block] < pool->oldest_base)
			__set_bit(block, cold->old_closed);
		if (kind != SFTL_MEDIA_NONE &&
		    (kind != SFTL_MEDIA_OPEN || cold->roles[block] != SFTL_OPEN_DATA))
			__set_bit(block, pool->boot_retired);
	}
	kvfree(scan.runs);
	if (!ret)
		sftl_retire_boot_data(cold);
	return ret;
}

static bool sftl_vfl_matches(const struct apple_sftl *live, const struct apple_sftl *cold)
{
	return !cold->vfl_degraded && !memcmp(cold->lanes, live->lanes, sizeof(live->lanes)) &&
	       bitmap_equal(cold->vfl_reserved, live->vfl_reserved, SFTL_MAX_BLOCKS) &&
	       bitmap_equal(cold->unknown_lane_flags, live->unknown_lane_flags, SFTL_MAX_BLOCKS);
}

static int sftl_gc_check_vfl(struct apple_sftl *live, struct apple_sftl *cold)
{
	int ret;

	memset(cold->lanes, 0, sizeof(cold->lanes));
	bitmap_zero(cold->vfl_reserved, SFTL_MAX_BLOCKS);
	bitmap_zero(cold->unknown_lane_flags, SFTL_MAX_BLOCKS);
	ret = sftl_vfl(cold);
	if (ret)
		return ret;
	return sftl_vfl_matches(live, cold) ? 0 : -ESTALE;
}

struct sftl_prune_scan {
	struct apple_sftl *roots;
	u8 *heads;
};

/* The root scan also read every block that could replay. Restore the cold
 * scan's evidence for untouched blocks below the base, then replay the
 * rest normally. Removing older roots changes the cutoff for old_closed.
 */
static int sftl_prune_replay(struct apple_sftl *live, struct apple_sftl *cold,
			     const struct sftl_prune_scan *scan)
{
	struct sftl_reclaim_pool *pool = cold->pool;
	u32 block;

	if (!bitmap_equal(cold->reserved, scan->roots->reserved, SFTL_MAX_BLOCKS))
		return -ESTALE;
	bitmap_copy(cold->head_unread, scan->roots->head_unread, SFTL_MAX_BLOCKS);
	for (block = 1; block < cold->geo->subblocks; block++) {
		u8 kind;

		if (sftl_prune_needs_head(live, block)) {
			__assign_bit(block, cold->candidates, test_bit(block, scan->roots->candidates));
			continue;
		}
		pool->media_high[block] = live->pool->media_high[block];
		kind = pool->media_kind[block] = live->pool->media_kind[block];
		if (kind == SFTL_MEDIA_DATA_FOOTER) {
			unsigned int chunk;
			int ret;

			/* Only a type-1 head earns this bit in cold recovery. */
			if (test_bit(block, live->old_closed)) {
				__set_bit(block, cold->old_closed);
			} else {
				ret = sftl_read_address(cold, block * sftl_stride(cold), &chunk);
				if (ret)
					return ret;
				if (cold->oob[0] != 1 && cold->oob[0] != 2)
					return -ESTALE;
				__assign_bit(block, cold->old_closed, cold->oob[0] == 1);
			}
		}
		if (kind != SFTL_MEDIA_NONE &&
		    (kind != SFTL_MEDIA_OPEN || cold->roles[block] != SFTL_OPEN_DATA))
			__set_bit(block, pool->boot_retired);
	}
	return sftl_journal_ios(cold, scan->heads);
}

/* Prepare the post-retirement state privately. GC keeps older fallbacks
 * pinned. Pruning verified every exclusive fallback and will erase them all.
 * Publish this state only after the erases and post-erase checks succeed.
 */
static int sftl_gc_load_new(struct apple_sftl *live, const struct apple_sftl_checkpoint *image,
			    u32 old_site, u32 new_site, unsigned long deadline,
			    const struct sftl_prune_scan *prune, struct apple_sftl **out)
{
	DECLARE_BITMAP(named, SFTL_MAX_SUBBLOCKS) = {};
	struct sftl_records records = {};
	struct apple_sftl *cold;
	struct rb_node *node;
	u32 i, first = new_site * sftl_stride(live);
	int ret = -ENOMEM;

	if (!live->pool->maps_complete || live->tolerated || live->failures ||
	    !live->pool->oldest_base || get_unaligned_le32(image->records[0].data) != 1)
		return -EOPNOTSUPP;
	cold = kzalloc(sizeof(*cold), GFP_NOIO);
	if (!cold)
		return -ENOMEM;
	cold->ppn = live->ppn;
	cold->geo = live->geo;
	cold->lpp = live->lpp;
	cold->psize = live->psize;
	cold->osize = live->osize;
	cold->load_deadline = deadline ?: 1;
	cold->append_block = cold->spare = U32_MAX;
	cold->page = kmalloc(APPLE_PPN_PAGE_SIZE, GFP_NOIO);
	cold->pool = kvzalloc(sizeof(*cold->pool), GFP_NOIO);
	if (!cold->page || !cold->pool)
		goto out;
	ret = sftl_gc_check_vfl(live, cold);
	if (ret)
		goto out;
	__set_bit(new_site, cold->reserved);
	for (i = 0; i < image->count; i++) {
		u64 stamp = sftl_stamp(image->records[i].meta);

		ret = sftl_record_add(&records, stamp, 0, first + i);
		if (ret)
			goto out;
		if (i < live->geo->opaque_records) {
			ret = sftl_record_add(&cold->context, stamp, 0, first + i);
			if (ret)
				goto out;
		}
	}
	ret = sftl_decode_generation(cold, &records, 0, records.count, named, NULL, image);
	if (ret)
		goto out;
	sftl_mark_mapped(cold, cold->checkpoint_used);
	for (node = rb_first(&cold->runs); node; node = rb_next(node)) {
		struct sftl_run *run = rb_entry(node, struct sftl_run, node);

		sftl_count_range(cold, run->provider, run->end - run->start, true);
	}
	bitmap_copy(cold->candidates, live->candidates, SFTL_MAX_BLOCKS);
	if (!prune) {
		bitmap_copy(cold->fallback_live, live->fallback_live, SFTL_MAX_SUBBLOCKS);
		bitmap_copy(cold->fallback_occupied, live->fallback_occupied, SFTL_MAX_SUBBLOCKS);
	}
	for (i = 0; i < cold->geo->subblocks; i++) {
		if (cold->roles[i] == SFTL_CONTEXT) {
			if ((i != new_site && !test_bit(i, live->reserved)) ||
			    test_bit(i, cold->checkpoint_used) || test_bit(i, cold->vfl_reserved) ||
			    test_bit(i, cold->unknown_lane_flags)) {
				ret = -ESTALE;
				goto out;
			}
			__set_bit(i, cold->reserved);
		} else if (!prune && test_bit(i, live->reserved) && test_bit(i, live->fallback_live)) {
			__set_bit(i, cold->reserved);
		}
	}
	cold->sequence = cold->journal_sequence = cold->checkpoint_sequence = image->sequence;
	cold->checkpoint_start = (prune || live->checkpoint_start) ? image->first_sequence : 0;
	cold->pool->maps_complete = true;
	cold->pool->oldest_base = cold->checkpoint_start ?: live->pool->oldest_base;
	if (prune)
		ret = sftl_prune_replay(live, cold, prune);
	else
		ret = sftl_gc_check_journal(live, cold, old_site, new_site, image->first_sequence);
	sftl_free_windows(cold);
	if (!ret) {
		*out = cold;
		cold = NULL;
	}
out:
	kvfree(records.items);
	apple_sftl_free(cold);
	return ret;
}

/* A later erase must not have disturbed any page of the replacement. */
static int sftl_gc_check_image(struct apple_sftl *cold, const struct apple_sftl_checkpoint *image,
			       u32 site)
{
	u32 i, page = U32_MAX, start = site * sftl_stride(cold);
	unsigned int chunk;
	int ret;

	for (i = 0; i < image->count; i++) {
		ret = sftl_read_record(cold, start + i, &page, &chunk);
		if (ret)
			return ret;
		if (!sftl_record_matches(&image->records[i], cold->oob + chunk * SFTL_META,
					 cold->page + chunk * SFTL_CHUNK))
			return -EBADMSG;
	}
	return 0;
}

static bool sftl_gc_map_matches(const struct apple_sftl *cold,
				const struct apple_sftl_snapshot *expected)
{
	struct rb_node *node;
	u32 i = 0;

	if (cold->nr_runs != expected->nr_runs)
		return false;
	for (node = rb_first(&cold->runs); node; node = rb_next(node)) {
		const struct sftl_run *run = rb_entry(node, struct sftl_run, node);
		const struct apple_sftl_extent *want = &expected->runs[i++];

		if (run->start != want->logical || run->end - run->start != want->length ||
		    run->provider != want->provider)
			return false;
	}
	return true;
}

static int sftl_snapshot_raw(struct apple_sftl *sftl, size_t max_bytes,
			     struct apple_sftl_snapshot **out);

static int sftl_prune_compare(struct apple_sftl *live, struct apple_sftl *cold,
			      const struct apple_sftl_snapshot *snap)
{
	u32 i, page = U32_MAX;
	unsigned int chunk;
	int ret;

	if (!cold->pool || !cold->pool->maps_complete || cold->tolerated ||
	    cold->context_degraded || !sftl_vfl_matches(live, cold) ||
	    cold->checkpoint_sequence != snap->checkpoint_sequence ||
	    cold->sequence != snap->sequence || cold->journal_sequence != snap->journal_sequence ||
	    cold->context.count != snap->nr_opaque || !sftl_gc_map_matches(cold, snap))
		return -ESTALE;
	for (i = 0; i < cold->context.count; i++) {
		u32 address = cold->context.items[i].address;

		if (address != live->context.items[i].address)
			return -ESTALE;
		ret = sftl_read_record(cold, address, &page, &chunk);
		if (ret)
			return ret;
		if (!sftl_record_matches(&snap->opaque[i], cold->oob + chunk * SFTL_META,
					 cold->page + chunk * SFTL_CHUNK))
			return -EBADMSG;
	}
	return 0;
}

static int sftl_prune_reopen(struct apple_sftl *live, const struct apple_sftl_snapshot *snap,
			     unsigned long deadline, bool before_erase, struct apple_sftl **out)
{
	int ret = sftl_load(live->ppn, out, deadline ?: 1, before_erase ? live : NULL,
			    false, NULL);

	return ret ?: sftl_prune_compare(live, *out, snap);
}

/* 0x80dd10e0: retire obsolete context sites only after a newer verified
 * generation exists. Never clear a fallback bit to manufacture free space.
 * A fresh load or ordinary checkpoint adoption supplies this one-shot list.
 */
static int sftl_prune_fallbacks(struct apple_sftl *sftl)
{
	struct sftl_reclaim_pool *pool = sftl->pool;
	struct apple_sftl_snapshot *snap = NULL;
	struct apple_sftl *cold = NULL;
	struct apple_sftl_checkpoint image = {};
	u32 active, cached = U32_MAX;
	unsigned int chunk;
	u16 sites[SFTL_MAX_CONTEXTS], nr = pool->nr_fallback_sites;
	unsigned long deadline = jiffies + SFTL_CLAIM_TIMEOUT;
	u32 i, block;
	struct sftl_prune_scan scan = {};
	bool blank, pinned = false, targeted = true;
	int ret = 0;

	memcpy(sites, pool->fallback_sites, nr * sizeof(*sites));
	pool->nr_fallback_sites = 0;
	if (!pool->maps_complete || sftl->failed || sftl->tolerated || sftl->failures ||
	    sftl->append_block != U32_MAX || pool->gc_count ||
	    sftl->journal_sequence != sftl->sequence)
		return 0;
	for_each_set_bit(block, sftl->fallback_live, sftl_data_limit(sftl))
		if (pool->media_kind[block] == SFTL_MEDIA_DATA_FOOTER) {
			pinned = true;
			break;
		}
	if (!pinned)
		return 0;
	for (i = 0; i < nr; i++) {
		block = sites[i];
		if (!sftl_owns_context_block(sftl, block) || sftl->roles[block] != SFTL_CONTEXT ||
		    sftl->wear[block] >= 0xfffe || pool->valid[block] ||
		    test_bit(block, sftl->abandoned) || test_bit(block, sftl->torn) ||
		    test_bit(block, pool->saved_live))
			return 0;
	}
	mutex_lock(&sftl_save_lock);
	ret = sftl_snapshot_raw(sftl, SFTL_GC_MAP_BYTES, &snap);
	if (ret)
		goto out;
retry_before:
	if (targeted)
		ret = sftl_load(sftl->ppn, &cold, deadline ?: 1, sftl, false, &scan.heads);
	else
		ret = sftl_prune_reopen(sftl, snap, deadline, true, &cold);
	if (ret)
		goto before_error;
	if (!cold->pool || !cold->pool->maps_complete || cold->context_degraded ||
	    !sftl_vfl_matches(sftl, cold) || !cold->native_context || !cold->context.count ||
	    cold->context.items[0].stamp != sftl->context.items[0].stamp ||
	    cold->checkpoint_sequence != snap->checkpoint_sequence ||
	    cold->pool->nr_fallback_sites != nr ||
	    memcmp(sites, cold->pool->fallback_sites, nr * sizeof(*sites))) {
		ret = -ESTALE;
		goto before_error;
	}
	/* The independently selected one-site generation is contiguous.
	 * Preserve the actual encoded map, including its batching/padding, for
	 * the same exact post-erase comparison as a newly staged GC image.
	 */
	active = cold->context.items[0].address / sftl_stride(cold);
	image.first_sequence = cold->context.items[0].stamp & SFTL_SEQUENCE;
	image.sequence = cold->checkpoint_sequence;
	if (image.sequence < image.first_sequence ||
	    image.sequence - image.first_sequence >= sftl_slots(cold, cold->lanes[active])) {
		ret = -ESTALE;
		goto before_error;
	}
	image.count = image.sequence - image.first_sequence + 1;
	image.records = kvmalloc_array(image.count, sizeof(*image.records), GFP_NOIO);
	if (!image.records) {
		ret = -ENOMEM;
		goto before_error;
	}
	for (i = 0; i < image.count; i++) {
		ret = sftl_read_record(cold, active * sftl_stride(cold) + i, &cached, &chunk);
		if (ret)
			goto before_error;
		memcpy(image.records[i].data, cold->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
		memcpy(image.records[i].meta, cold->oob + chunk * SFTL_META, SFTL_META);
	}
	if (targeted) {
		/* All obsolete sites are still intact. Build the private state
		 * for their removal, then compare it with the original snapshot.
		 */
		/* Keep the head classification, release the duplicate map. */
		sftl_clear_runs(cold);
		scan.roots = cold;
		cold = NULL;
		ret = sftl_gc_load_new(sftl, &image, 0, active, deadline, &scan, &cold);
		apple_sftl_free(scan.roots);
		kfree(scan.heads);
		scan.heads = NULL;
		if (!ret)
			ret = sftl_prune_compare(sftl, cold, snap);
		if (ret)
			goto before_error;
	} else {
		apple_sftl_free(cold);
		cold = NULL;
	}
	for (i = nr; i; i--) {
		block = sites[i - 1];
		ret = sftl_erase_verified(sftl, block, sftl->lanes[block], deadline);
		if (!ret)
			ret = sftl_block_blank(sftl, block, deadline, &blank);
		if (ret || !blank) {
			ret = ret ?: -EBADMSG;
			goto fail_stop;
		}
	}
	if (targeted) {
		ret = sftl_gc_check_vfl(sftl, cold);
		if (!ret)
			ret = sftl_gc_check_image(cold, &image, active);
		if (ret) {
			pr_warn("apple-sftl: prune targeted check failed after erase (%d), reopening\n", ret);
			apple_sftl_free(cold);
			cold = NULL;
			targeted = false;
		}
	}
	if (!targeted) {
		ret = sftl_prune_reopen(sftl, snap, deadline, false, &cold);
		if (!ret)
			ret = sftl_gc_check_image(cold, &image, active);
	}
	if (ret || cold->checkpoint_start != (cold->context.items[0].stamp & SFTL_SEQUENCE)) {
		ret = ret ?: -ESTALE;
		goto fail_stop;
	}
	sftl_scan_reuse(cold);
	sftl_adopt_checkpoint(sftl, cold);
	for (i = 0; i < nr; i++) {
		block = sites[i];
		sftl_set_role(sftl, block, SFTL_CLEAN_FREE);
		sftl->wear[block]++;
		sftl->block_flags[block] = 0;
		__set_bit(block, sftl->linux_erased);
	}
	gc_fallback_retired += nr;
	pr_info("apple-sftl: prune verify=%s retired=%u\n", targeted ? "targeted" : "full", nr);
	goto out;
before_error:
	if (targeted) {
		pr_warn("apple-sftl: prune targeted check failed before erase (%d), reopening\n", ret);
		apple_sftl_free(cold);
		cold = NULL;
		kvfree(image.records);
		image.records = NULL;
		cached = U32_MAX;
		kfree(scan.heads);
		scan.heads = NULL;
		targeted = false;
		goto retry_before;
	}
	goto out;
fail_stop:
	sftl->failed = true;
out:
	mutex_unlock(&sftl_save_lock);
	kvfree(image.records);
	apple_sftl_free(cold);
	apple_sftl_snapshot_free(snap);
	return ret;
}

static int sftl_write_checkpoint_locked(struct apple_sftl *sftl,
				struct apple_sftl_checkpoint_report *rep, bool gc)
{
	struct sftl_move move = {
		.sftl = sftl, .deadline = jiffies + (gc ? SFTL_GC_SAVE_TIMEOUT : SFTL_CLAIM_TIMEOUT),
	};
	struct apple_sftl_checkpoint *image = NULL, *readback = NULL;
	struct apple_sftl_snapshot *snap = NULL, *cold_snap = NULL;
	struct apple_sftl_layout layout;
	struct apple_sftl *cold = NULL;
	u32 stride, new_ctx = U32_MAX;
	u32 old_site, block, pass, final_site;
	u8 *e;
	bool targeted = gc;
	ktime_t verify_start = 0;
	s64 before_erase_ms = 0;
	int ret;

	memset(rep, 0, sizeof(*rep));
	rep->old_ctx = U32_MAX;
	rep->new_ctx = U32_MAX;
	if (sftl->pool && !gc && n42_saves >= SFTL_N42_SAVES)
		return -ENOSPC;
	stride = sftl_stride(sftl);
	if (sftl->failed) {
		ret = -EIO;
		goto out;
	}
	if (!sftl->native_context || sftl->geo->context_names != 1 ||
	    (sftl->nr_torn && !sftl->geo->torn_in_place) ||
	    sftl->evacuate || (!gc && sftl->append_block != U32_MAX) ||
	    sftl->journal_sequence != sftl->sequence || !sftl->context.count ||
	    !apple_sftl_layout_for_subblocks(sftl->geo->subblocks, &layout)) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	ret = sftl_writer_prepare(sftl, false);
	if (ret)
		goto out;
	final_site = sftl->pool ? sftl->pool->context_site : 0;
	rep->old_ctx = sftl->context.items[0].address / stride;
	rep->old_ckpt_seq = sftl->checkpoint_sequence;
	rep->seq_before = sftl->sequence;
	ret = sftl_snapshot_locked(sftl, SFTL_GC_MAP_BYTES, &snap);
	if (ret)
		goto out;
	if (snap->nr_opaque != layout.opaque_records ||
	    get_unaligned_le32(snap->opaque[0].data) != 1 ||
	    get_unaligned_le32(snap->opaque[0].data + 4) != rep->old_ctx) {
		ret = -EBADMSG;
		goto out;
	}
	/*
	 * A verified blank clean-free block (every page checked), or with
	 * dirty-free reuse a block erased here, so the native clean pool is
	 * left to iOS.
	 */
	if (sftl->pool || sftl->reuse_dirty)
		ret = sftl_reuse_blank_dirty(sftl, &new_ctx, move.deadline,
					    gc ? SFTL_CLAIM_GC_CONTEXT : SFTL_CLAIM_CONTEXT);
	else
		ret = sftl_take_blank(sftl, &new_ctx, move.deadline);
	if (ret)
		goto out;
	rep->new_ctx = new_ctx;
	e = snap->opaque[layout.sb_start + new_ctx / (SFTL_CHUNK / 8)].data +
	    (new_ctx % (SFTL_CHUNK / 8)) * 8;
	if ((e[0] != SFTL_CLEAN_FREE &&
	     !(e[0] == SFTL_DIRTY_FREE && test_bit(new_ctx, sftl->linux_erased)) &&
	     !(sftl->pool && sftl->roles[new_ctx] == SFTL_CONTEXT &&
	       (gc ? new_ctx == sftl->pool->gc_site :
		sftl->pool->context_claimed && new_ctx == final_site))) ||
	    new_ctx == rep->old_ctx) {
		ret = -EBADMSG;
		goto out;
	}
	if (gc) {
		ret = sftl_native_sites(sftl, snap, &new_ctx, &old_site, move.deadline);
		if (ret || old_site != rep->old_ctx) {
			ret = ret ?: -EBADMSG;
			goto out;
		}
	}
	ret = sftl_ckpt_reconcile(sftl, snap, &layout, new_ctx, rep);
	if (ret)
		goto out;
	e[0] = SFTL_CONTEXT;
	e[1] = 0;
	if (test_bit(new_ctx, sftl->linux_erased))
		put_unaligned_le16(sftl->wear[new_ctx], e + 6);
	ret = apple_sftl_checkpoint_build(snap, &new_ctx, 1,
					  sftl_slots(sftl, sftl->lanes[new_ctx]), &image);
	if (ret)
		goto out;
	rep->nr_records = image->count;
	rep->nr_pages = image->count / 4;
	rep->nr_runs = snap->nr_runs;
	if (sftl->pool) {
		if (gc)
			gc_saves++;
		else
			n42_saves++;
	}
	ret = apple_sftl_checkpoint_stage(image, new_ctx, sftl->lanes[new_ctx],
					  &sftl_context_io, &move, &readback);
	if (!ret && (readback->count != image->count ||
		     memcmp(readback->records, image->records,
			    array_size(image->count, sizeof(*image->records)))))
		ret = -EBADMSG;
	if (ret) {
		/* No recovery path may accept a partial program. A failed
		 * readback after the last program can be checked independently.
		 */
		if (!gc || move.context_pages_programmed != rep->nr_pages)
			goto failed;
		pr_warn("apple-sftl: GC checkpoint stage readback failed (%d), verifying by full recovery\n",
			ret);
		targeted = false;
	}
	/* The new records consumed their sequences. */
	sftl->sequence = image->sequence;
	sftl->journal_sequence = image->sequence;

	/* The next load must select the new generation with the identical map. */
	verify_start = ktime_get();
	for (pass = 0; ; pass++) {
retry_verify:
		if (targeted && pass) {
			ret = sftl_gc_check_vfl(sftl, cold);
			if (!ret)
				ret = sftl_gc_check_image(cold, image, new_ctx);
			if (!ret)
				break;
		} else if (targeted) {
			ret = sftl_gc_load_new(sftl, image, old_site, new_ctx, move.deadline,
					       NULL, &cold);
		} else {
			ret = sftl_load(sftl->ppn, &cold, gc ? (move.deadline ?: 1) : 0, NULL,
					false, NULL);
			if (!ret && gc)
				ret = sftl_gc_check_image(cold, image, new_ctx);
		}
		if (!ret && !gc)
			ret = sftl_snapshot_locked(cold, SFTL_GC_MAP_BYTES, &cold_snap);
		if (ret)
			goto verify_error;
		if (!cold->native_context || cold->vfl_degraded || cold->context_degraded ||
		    (sftl->pool && (!cold->pool ||
				   memcmp(sftl->lanes, cold->lanes, sizeof(sftl->lanes)))) ||
		    (gc && (memcmp(sftl->vfl_reserved, cold->vfl_reserved, sizeof(sftl->vfl_reserved)) ||
			    memcmp(sftl->unknown_lane_flags, cold->unknown_lane_flags,
				   sizeof(sftl->unknown_lane_flags)))) ||
		    (gc && (!cold->pool->maps_complete || cold->tolerated ||
			    (sftl->append_block != U32_MAX &&
			     cold->roles[sftl->append_block] != SFTL_OPEN_DATA))) ||
		    cold->checkpoint_sequence != image->sequence ||
		    cold->sequence != image->sequence || cold->journal_sequence != image->sequence ||
		    cold->context.items[0].address != new_ctx * stride ||
		    cold->roles[new_ctx] != SFTL_CONTEXT || cold->roles[rep->old_ctx] != SFTL_CONTEXT ||
		    (gc ? !sftl_gc_map_matches(cold, snap) :
		     (cold_snap->nr_runs != snap->nr_runs ||
		      memcmp(cold_snap->runs, snap->runs, array_size(snap->nr_runs, sizeof(*snap->runs)))))) {
			ret = -EBADMSG;
			goto verify_error;
		}
		if (!gc || pass)
			break;
		/* Recover the replacement with the old base intact. Only its
		 * exclusive one-site generation was proved by native_sites.
		 */
		if (!sftl_owns_context_block(cold, old_site) ||
		    !sftl_owns_context_block(cold, new_ctx)) {
			ret = -EBADMSG;
			goto verify_error;
		}
		before_erase_ms = ktime_ms_delta(ktime_get(), verify_start);
		ret = sftl_erase_verified(sftl, old_site, cold->lanes[old_site], move.deadline);
		if (ret)
			goto failed;
		verify_start = ktime_get();
		if (!targeted) {
			apple_sftl_free(cold);
			cold = NULL;
		}
		continue;
verify_error:
		if (!targeted)
			goto failed;
		pr_warn("apple-sftl: GC checkpoint check failed (%d, pass %u), verifying by full recovery\n",
			ret, pass + 1);
		apple_sftl_snapshot_free(cold_snap);
		cold_snap = NULL;
		apple_sftl_free(cold);
		cold = NULL;
		targeted = false;
		goto retry_verify;
	}
	if (gc) {
		bool blank;

		/* sftl_erase_verified checked every lane's erase status before
		 * the second verification pass. Probe both ends of the old site
		 * before publishing the replacement checkpoint.
		 */
		ret = sftl_blank_ends(sftl, old_site, &blank);
		if (ret)
			goto failed;
		if (!blank)
			goto bad;
		for_each_set_bit(block, sftl->pool->gc_pending, sftl_data_limit(sftl))
			if (cold->pool->valid[block] || cold->roles[block] != SFTL_DIRTY_FREE ||
			    !sftl_reuse_permitted(cold, block))
				goto bad;
		/* Same media under the write lock, same lanes, verified replacement.
		 * Carry untouched erase certificates, rechecking all new owners.
		 */
		for (block = 1; block < sftl_data_limit(sftl); block++) {
			if (sftl->pool->lanes[block] != cold->lanes[block] ||
			    cold->pool->valid[block] || !sftl_reuse_available(sftl, block) ||
			    !sftl_reuse_permitted(cold, block))
				continue;
			if (test_bit(block, sftl->pool->runtime_retired) &&
			    cold->roles[block] == sftl->roles[block])
				__set_bit(block, cold->pool->runtime_retired);
			if (sftl_reuse_available(cold, block)) {
				cold->pool->lanes[block] = cold->lanes[block];
				__assign_bit(block, cold->pool->unchecked,
					     test_bit(block, sftl->pool->unchecked));
			}
		}
		if (!cold->pool->lanes[final_site])
			goto bad;
		for_each_set_bit(block, sftl->pool->gc_pending, sftl_data_limit(sftl)) {
			sftl_set_role(cold, block, SFTL_CLOSED_DATA);
			cold->block_flags[block] = sftl->block_flags[block];
			__set_bit(block, cold->pool->runtime_data);
			__clear_bit(block, cold->pool->boot_retired);
			sftl_retire_runtime(cold, block);
			if (!test_bit(block, cold->pool->runtime_retired))
				goto bad;
		}
	}
	rep->new_ckpt_seq = cold->checkpoint_sequence;
	rep->seq_after = cold->sequence;
	if (gc) {
		for_each_set_bit(block, sftl->pool->gc_pending, sftl_data_limit(sftl))
			__clear_bit(block, sftl->used);
		gc_retired += sftl->pool->gc_count;
		pr_info("apple-sftl: GC checkpoint verify=%s before_erase_ms=%lld after_erase_ms=%lld donors=%u\n",
			targeted ? "targeted" : "full", before_erase_ms,
			ktime_ms_delta(ktime_get(), verify_start), sftl->pool->gc_count);
	}
	sftl_adopt_checkpoint(sftl, cold);
	if (sftl->pool)
		bitmap_zero(sftl->linux_erased, SFTL_MAX_SUBBLOCKS);
	if (gc) {
		sftl->pool->context_site = final_site;
		/* The replacement table preceded retirement of the old site.
		 * Carry its successful erase into the next ordinary checkpoint.
		 * 12H321 retires a context site as clean free (type 1, wear + 1)
		 * and counts it as free space at once (0x80dd07ac, 0x80dd6370).
		 * The dirty-free writer leaves type 1 to iOS, so without
		 * returned_sites every collection save would shrink the reusable
		 * pool by one block.
		 */
		sftl_set_role(sftl, old_site, SFTL_CLEAN_FREE);
		sftl->block_flags[old_site] = 0;
		sftl->wear[old_site]++;
		__set_bit(old_site, sftl->linux_erased);
		__set_bit(old_site, sftl->returned_sites);
		/* The adopted pool proposes only boot candidates. Arm returned
		 * sites from the save after their retirement on, once no saved
		 * table names them context; reuse certifies and erases them.
		 */
		for_each_set_bit(block, sftl->returned_sites, sftl_data_limit(sftl)) {
			if (sftl->roles[block] != SFTL_CLEAN_FREE || sftl->pool->valid[block]) {
				__clear_bit(block, sftl->returned_sites);
				continue;
			}
			if (block == old_site || sftl->pool->lanes[block] ||
			    !sftl_reuse_permitted(sftl, block))
				continue;
			__clear_bit(block, sftl->used);
			sftl->pool->lanes[block] = sftl->lanes[block];
			__set_bit(block, sftl->pool->unchecked);
		}
	}
	__set_bit(new_ctx, sftl->used);
	ret = 0;
	goto out;
bad:
	ret = -EBADMSG;
failed:
	/* A partly written or unverified generation: no more writes this session. */
	sftl->failed = true;
out:
	apple_sftl_snapshot_free(cold_snap);
	apple_sftl_free(cold);
	apple_sftl_checkpoint_free(readback);
	apple_sftl_checkpoint_free(image);
	apple_sftl_snapshot_free(snap);

	return ret;
}

static int sftl_gc_save(struct apple_sftl *sftl)
{
	struct apple_sftl_checkpoint_report report;
	int ret;

	mutex_lock(&sftl_save_lock);
	ret = sftl_write_checkpoint_locked(sftl, &report, true);
	if (ret == -EOPNOTSUPP || ret == -EBADMSG || ret == -ERANGE)
		gc_refuse_checkpoint(report.new_ctx == U32_MAX ? sftl->pool->gc_site : report.new_ctx, ret);
	mutex_unlock(&sftl_save_lock);
	return ret;
}

/* Caller holds the disk I/O lock, also taken by background GC. Use only
 * ordinary fenced writes, rewriting each logical page with its own bytes.
 */
int apple_sftl_pad_open_block(struct apple_sftl *sftl, u32 lba, u8 *page, u32 *pages)
{
	bool open;
	int ret;

	*pages = 0;
	for (;;) {
		mutex_lock(&sftl->lock);
		open = sftl->append_block != U32_MAX;
		mutex_unlock(&sftl->lock);
		if (!open)
			return *pages ? 0 : -EALREADY;
		if (*pages >= 4096)
			return -ENOSPC;
		ret = apple_sftl_read(sftl, lba, page);
		if (!ret)
			ret = apple_sftl_write(sftl, lba, page, 1);
		if (ret)
			return ret;
		(*pages)++;
		lba++;
	}
}
EXPORT_SYMBOL_GPL(apple_sftl_pad_open_block);

int apple_sftl_write_checkpoint(struct apple_sftl *sftl,
				struct apple_sftl_checkpoint_report *rep)
{
	int ret;

	if (!sftl || !rep)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (sftl->pool)
		mutex_lock(&sftl_save_lock);
	ret = sftl_write_checkpoint_locked(sftl, rep, false);
	if (sftl->pool)
		mutex_unlock(&sftl_save_lock);
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_write_checkpoint);
#endif

void apple_sftl_get_info(struct apple_sftl *sftl, struct apple_sftl_info *info)
{
	info->read_only = sftl->vfl_degraded || sftl->context_degraded || !sftl_writer_enabled(sftl);
	info->tolerated = sftl->tolerated;
	info->n42_install = sftl->geo->n42_install;
	info->logical_pages = sftl->geo->lpages;
	info->disk_pages = sftl->geo->disk_pages;
	info->nr_runs = sftl->nr_runs;
	info->checkpoint_sequence = sftl->checkpoint_sequence;
	info->sequence = sftl->sequence;
	info->journal_sequence = sftl->journal_sequence;
}
EXPORT_SYMBOL_GPL(apple_sftl_get_info);

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_N42_WRITE) || \
    IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
/*
 * Turn on 12H321 blank dirty-free reuse for this instance (iPhone 5 rung 5):
 * new data blocks and checkpoint sites come only from saved dirty-free
 * blocks that read blank, are erased here and verified. The separate
 * reclaim parameter enables certified reuse and transactional collection.
 */
int apple_sftl_set_reuse_dirty(struct apple_sftl *sftl, bool enable)
{
	int ret = 0;

	if (!sftl)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	if (enable && (!sftl->native_context || sftl->geo->context_names != 1 ||
		       !sftl->geo->summary_sequences || !sftl->ppn->ops->erase_block ||
		       sftl->checkpoint_ops))
		ret = -EOPNOTSUPP;
	else
		sftl->reuse_dirty = enable;
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_set_reuse_dirty);

/* Up to four allowed ranges; a request must lie inside one of them. */
int apple_sftl_set_write_fences(struct apple_sftl *sftl, const u32 (*ranges)[2], u32 nr)
{
	u32 i;

	if (!sftl || nr > 4)
		return -EINVAL;
	mutex_lock(&sftl->lock);
	sftl->write_fenced = true;
	sftl->write_fence_start = nr ? ranges[0][0] : 0;
	sftl->write_fence_end = nr ? ranges[0][1] : 0;
	sftl->nr_write_fence_more = nr ? nr - 1 : 0;
	for (i = 1; i < nr; i++) {
		sftl->write_fence_more[i - 1][0] = ranges[i][0];
		sftl->write_fence_more[i - 1][1] = ranges[i][1];
	}
	mutex_unlock(&sftl->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_sftl_set_write_fences);

u32 apple_sftl_get_write_fences(struct apple_sftl *sftl, u32 (*ranges)[2])
{
	u32 i, nr;

	mutex_lock(&sftl->lock);
	ranges[0][0] = sftl->write_fence_start;
	ranges[0][1] = sftl->write_fence_end;
	for (i = 0; i < sftl->nr_write_fence_more; i++) {
		ranges[i + 1][0] = sftl->write_fence_more[i][0];
		ranges[i + 1][1] = sftl->write_fence_more[i][1];
	}
	nr = 1 + sftl->nr_write_fence_more;
	mutex_unlock(&sftl->lock);
	return nr;
}
EXPORT_SYMBOL_GPL(apple_sftl_get_write_fences);

#endif

#if IS_ENABLED(CONFIG_KUNIT) || defined(APPLE_SFTL_HOST_TEST)
void apple_sftl_test_enable_writer(struct apple_sftl *sftl)
{
	if (sftl)
		sftl->test_writer = true;
}
EXPORT_SYMBOL_GPL(apple_sftl_test_enable_writer);
#endif

static int sftl_snapshot_raw(struct apple_sftl *sftl, size_t max_bytes,
			struct apple_sftl_snapshot **out)
{
	struct apple_sftl_snapshot *snapshot;
	size_t map_bytes, context_bytes;
	u32 i = 0, page = U32_MAX;
	unsigned int chunk;
	int ret = 0;

	if (!out)
		return -EINVAL;
	*out = NULL;
	if (!sftl)
		return -EINVAL;
	if (sftl->failed) {
		ret = -EIO;
		goto unlock;
	}
	map_bytes = array_size(sftl->nr_runs, sizeof(*snapshot->runs));
	context_bytes = array_size(sftl->context.count, sizeof(*snapshot->opaque));
	if (map_bytes > max_bytes || context_bytes > max_bytes - map_bytes) {
		ret = -ENOSPC;
		goto unlock;
	}
	snapshot = kzalloc(sizeof(*snapshot), GFP_KERNEL);
	if (!snapshot) {
		ret = -ENOMEM;
		goto unlock;
	}
	snapshot->runs = kvzalloc(map_bytes, GFP_KERNEL);
	snapshot->opaque = kvzalloc(context_bytes, GFP_KERNEL);
	if (!snapshot->runs || !snapshot->opaque) {
		ret = -ENOMEM;
		goto failed;
	}
	sftl_copy_map(sftl, snapshot);
	for (i = 0; i < sftl->context.count; i++) {
		const struct sftl_record *reference = &sftl->context.items[i];
		struct apple_sftl_context_record *record = &snapshot->opaque[i];

		ret = sftl_read_record(sftl, reference->address, &page, &chunk);
		if (ret) {
			sftl->failed = true;
			goto failed;
		}
		if (sftl_stamp(sftl->oob + chunk * SFTL_META) != reference->stamp) {
			ret = -EBADMSG;
			sftl->failed = true;
			goto failed;
		}
		memcpy(record->meta, sftl->oob + chunk * SFTL_META, SFTL_META);
		memcpy(record->data, sftl->page + chunk * SFTL_CHUNK, SFTL_CHUNK);
	}
	snapshot->nr_opaque = sftl->context.count;
	*out = snapshot;
	goto unlock;
failed:
	apple_sftl_snapshot_free(snapshot);
unlock:
	return ret;
}

static int sftl_snapshot_locked(struct apple_sftl *sftl, size_t max_bytes,
				struct apple_sftl_snapshot **out)
{
	int ret = sftl_snapshot_raw(sftl, max_bytes, out);

	if (!ret && sftl->closed_user_seq) {
		ret = apple_sftl_account_user_seq(*out, sftl->closed_user_seq);
		if (ret) {
			apple_sftl_snapshot_free(*out);
			*out = NULL;
		}
	}
	return ret;
}

int apple_sftl_snapshot(struct apple_sftl *sftl, size_t max_bytes,
			struct apple_sftl_snapshot **out)
{
	int ret;

	if (!sftl || !out) {
		if (out)
			*out = NULL;
		return -EINVAL;
	}
	/* Snapshot extents use the modelled 64 GB or 16 GB address layouts. */
	if (!sftl->geo->writer && !sftl->geo->summary_sequences) {
		*out = NULL;
		return -EOPNOTSUPP;
	}
	mutex_lock(&sftl->lock);
	ret = sftl_snapshot_locked(sftl, max_bytes, out);
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_snapshot);

/*
 * Read-only diagnostic inspection of any loaded geometry, including profiles
 * whose writer is not modelled yet (16 GB 12H321) and degraded VFL states
 * where the second VFL bank is erased. Never modifies media or writer state.
 */
int apple_sftl_inspect(struct apple_sftl *sftl, size_t max_bytes,
		       struct apple_sftl_inspect *info,
		       struct apple_sftl_snapshot **snapshot_out)
{
	u32 block;
	int ret = 0;

	if (!sftl || !info)
		return -EINVAL;
	if (snapshot_out)
		*snapshot_out = NULL;
	memset(info, 0, sizeof(*info));

	mutex_lock(&sftl->lock);
	if (sftl->failed) {
		ret = -EIO;
		goto unlock;
	}
	info->vfl_source = sftl->vfl_source;
	info->buses = sftl->geo->buses;
	info->caus = sftl->geo->caus;
	info->lanes = sftl->geo->lanes;
	info->blocks = sftl->geo->blocks;
	info->pages = sftl->geo->pages;
	info->subblocks = sftl->geo->subblocks;
	info->vfl_pages = sftl->geo->vfl_pages;
	info->vfl_first = sftl->geo->vfl_first;
	info->map_batch = sftl->geo->map_batch;
	info->stride = sftl_stride(sftl);
	info->disk_pages = sftl->geo->disk_pages;
	info->lpages = sftl->geo->lpages;
	info->nr_equal = sftl->nr_equal;
	info->nr_torn = sftl->nr_torn;
	info->torn_in_place = sftl->geo->torn_in_place;
	info->append_block = sftl->append_block;
	info->append_position = sftl->append_position;
	info->checkpoint_start = sftl->checkpoint_start;
	info->vfl_degraded = sftl->vfl_degraded;
	info->context_degraded = sftl->context_degraded;
	info->native_context = sftl->native_context;
	memcpy(info->block_lanes, sftl->lanes,
	       sftl->geo->blocks * sizeof(info->block_lanes[0]));
	memcpy(info->roles, sftl->roles, sftl->geo->subblocks);
	memcpy(info->block_flags, sftl->block_flags, sftl->geo->subblocks);
	memcpy(info->wear, sftl->wear,
	       sftl->geo->subblocks * sizeof(info->wear[0]));
	for (block = 1; block < sftl->geo->subblocks; block++) {
		if (!test_bit(block, sftl->reserved) &&
		    sftl->roles[block] != SFTL_CONTEXT)
			continue;
		if (info->nr_context_blocks < ARRAY_SIZE(info->context_blocks))
			info->context_blocks[info->nr_context_blocks++] = block;
	}
	if (snapshot_out)
		ret = sftl_snapshot_locked(sftl, max_bytes, snapshot_out);
unlock:
	mutex_unlock(&sftl->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sftl_inspect);

#if IS_ENABLED(CONFIG_MTD_APPLE_SFTL_KUNIT_TEST) && !defined(APPLE_SFTL_HOST_TEST)
#include "apple-sftl-btoc-test.h"
#endif

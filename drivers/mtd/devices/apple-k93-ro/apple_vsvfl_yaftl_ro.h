/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef APPLE_VSVFL_YAFTL_RO_H
#define APPLE_VSVFL_YAFTL_RO_H

#include "apple_h2fmi_raw_ro.h"

#define K93_UNMAPPED ((k93_u32)~0U)
#define K93_LWVM_HEADER_BYTES 4096
#define K93_LWVM_CHUNKS 1024
#define K93_VSVFL_CXT_BYTES 2048
#define K93_VSVFL_VENDOR_TOSHIBA_2BANK 0x00150011U

struct k93_vsvfl_cxt_summary {
	k93_u32 usn_inc, usn_dec, ftl_type, vendor_type, version;
	k93_u16 vfl_cxt_blks[4];
	k93_u16 usable_blks, rsvd_pool_start;
	k93_u16 control_blks[3];
};

int k93_vsvfl_parse_context(const k93_u8 raw[K93_VSVFL_CXT_BYTES],
			    struct k93_vsvfl_cxt_summary *out);
int k93_vsvfl_v2p_150011(k93_u32 vbank, k93_u32 vpage, k93_u32 *pce,
			 k93_u32 *ppage);

/*
 * VSVFLCxt.rsvd_map (u16[820] at 0x026), applied by iBEC VSVFL_Init
 * (0x9ff2f124..0x9ff2f190) to every active entry (below blocks_per_ce),
 * regardless of the DEVICEINFOBBT bit of the original block. iBEC
 * (0x9ff2f176..0x9ff2f1ea) treats 0xfff0..0xffff as inactive sentinels.
 * Entry idx maps to spare block 2 * (rsvd_start + idx % per_bank) +
 * ((idx / per_bank) & 1), with per_bank = blocks_per_ce / 2 - rsvd_start.
 * iBEC's lookup (0x9ff2e768..0x9ff2e790) is a forward first-match scan.
 * Loading refuses, with -EINVAL, an entry in blocks_per_ce..0xffef, and,
 * with -EBADMSG, a duplicate original: rejecting duplicates keeps the scan
 * and the LUT in agreement whatever the lookup order.
 * Virtual blocks at or above usable_blks are refused (-ERANGE): their
 * physical blocks form the reserved pool that holds the spare copies.
 */
#define K93_VSVFL_RSVD_MAP_OFFSET 0x026
#define K93_VSVFL_RSVD_MAP_ENTRIES 820
#define K93_VSVFL_RSVD_SENTINEL_MIN 0xfff0U
#define K93_VSVFL_CES (K93_BANKS / K93_BANKS_PER_CE)

struct k93_vsvfl_remap {
	k93_u16 rsvd_map[K93_VSVFL_RSVD_MAP_ENTRIES];
	k93_u32 rsvd_start, per_bank_rsvd, usable_blks;
	bool ready;
};

/*
 * Verifies the context with k93_vsvfl_parse_context() first, then requires
 * 0 < usable_blks <= rsvd_pool_start.
 */
int k93_vsvfl_load_remap(const k93_u8 raw[K93_VSVFL_CXT_BYTES],
			 struct k93_vsvfl_remap *out);
int k93_vsvfl_remap_pblock(const struct k93_vsvfl_remap *remap,
			   k93_u32 pblock, k93_u32 *out_pblock);
int k93_vsvfl_build_remap_lut(const struct k93_vsvfl_remap *remap,
			      k93_u16 lut[K93_BLOCKS_PER_CE]);
/* pCE p is bus p % 2, chip enable p / 2 (bus-interleaved). */
int k93_pce_to_target(k93_u32 pce, struct k93_target *target);
int k93_vsvfl_vpn_to_phys_150011(const struct k93_vsvfl_remap remap[K93_VSVFL_CES],
				 k93_u32 vpn, k93_u32 *pce, k93_u32 *row);

/*
 * Read-only YAFTL_Restore index replay. The CX01 tocArray is the baseline at
 * cxt_usn. A PAGETYPE_INDEX page whose spare USN is strictly newer replaces
 * the entry for its tocPage (spare lpn field).
 *
 * The YAFTL USN is an epoch counter: several index pages programmed into one
 * superblock can carry the same USN. OpeniBoot YAFTL_Restore walks a
 * superblock from its highest offset down, so the newest programmed page
 * wins. Equal newest USNs on distinct VPNs therefore resolve as follows:
 *  - same superblock (vpn / K93_LIVE_SUBLK_PAGES equal): the higher page
 *    offset (vpn % K93_LIVE_SUBLK_PAGES) wins, whatever the scan order
 *    (K93_REPLAY_SAME_BLK_TIE, never a conflict);
 *  - different superblocks: vblk order is wear-levelled, not chronological,
 *    so the entry is marked conflicted (its vpn cleared to K93_UNMAPPED,
 *    lookup -EBADMSG). Only a strictly newer USN clears that conflict; a
 *    further same-superblock page at the same USN never does.
 * The entry thus ends conflicted iff its newest-USN pages span two or more
 * superblocks, else it maps the highest offset: independent of scan order.
 *
 * USNs compare as unsigned, which is wrong once the counter wraps. Replay
 * therefore refuses an epoch near the wrap: init rejects cxt_usn at or above
 * K93_YAFTL_USN_GUARD (-ERANGE), and any page USN in that band poisons the
 * replay (ready = false, -ERANGE) so no lookup can serve a stale mapping.
 * Assumption: the context is rewritten at least once per 2^16 USNs.
 *
 * The guard band alone misses a retained pre-wrap page after the counter has
 * wrapped (cxt_usn = 1, page USN 0xfffeffff compares as "newer"). Replay thus
 * also bounds the epoch: a page USN further than K93_YAFTL_MAX_REPLAY_USN_DELTA
 * ahead of cxt_usn, or (when cxt_usn >= 0x80000000, i.e. a forward wrap is
 * possible) that far behind it, poisons the replay (ready = false, -EOVERFLOW).
 * The bound is 8x the whole 2M-page K93 NAND; live unclean-shutdown deltas are
 * a few thousand USNs (0xe56).
 */
#define K93_YAFTL_PAGETYPE_INDEX 0x04U
/* User data. Live user pages carry 0x10; closed/magic flags may be ORed in. */
#define K93_YAFTL_PAGETYPE_LBN 0x10U
#define K93_YAFTL_TOC_MAX 0xffffU
#define K93_YAFTL_USN_GUARD 0xffff0000U
#define K93_YAFTL_MAX_REPLAY_USN_DELTA 0x01000000U

enum k93_yaftl_replay_result {
	K93_REPLAY_IGNORED = 0,
	K93_REPLAY_ADOPTED = 1,
	K93_REPLAY_CONFLICT = 2,
	/* Equal USN in the same superblock: the higher offset is kept. */
	K93_REPLAY_SAME_BLK_TIE = 3,
};

struct k93_yaftl_spare {
	k93_u32 lpn, usn;
	k93_u8 field_8, type;
};

struct k93_yaftl_toc_slot {
	k93_u32 vpn, usn;
	/*
	 * Newest adopted VPN at usn. It stays set when a cross-superblock tie
	 * clears vpn, for tie-breaking and forensic logs only; never served.
	 */
	k93_u32 cand_vpn;
	bool replayed, conflict, poisoned;
};

struct k93_yaftl_replay {
	struct k93_yaftl_toc_slot *slots;
	k93_u32 toc_arr_len, cxt_usn, max_vpn;
	bool ready;
};

void k93_yaftl_decode_spare(const k93_u8 meta[K93_META_VALID_BYTES],
			    struct k93_yaftl_spare *out);
/* toc_array may be NULL (all unmapped). Entries must be < max_vpn or ~0. */
int k93_yaftl_replay_init(struct k93_yaftl_replay *replay,
			  struct k93_yaftl_toc_slot *slots, k93_u32 toc_arr_len,
			  const k93_u32 *toc_array, k93_u32 cxt_usn,
			  k93_u32 max_vpn);
/* Returns a k93_yaftl_replay_result, or a negative errno with no change. */
int k93_yaftl_select_newest_index_entry(struct k93_yaftl_replay *replay,
					k93_u32 vpn,
					const struct k93_yaftl_spare *spare);
/*
 * Marks a baseline entry corrupt (for example a CX01 tocArray VPN outside the
 * VSVFL range). Lookup returns -EBADMSG until a strictly newer PAGETYPE_INDEX
 * page for that tocPage is adopted; it never reads as an unmapped hole.
 */
int k93_yaftl_replay_poison(struct k93_yaftl_replay *replay, k93_u32 toc_page);
/* 0, -ENODATA for a true K93_UNMAPPED hole, -EBADMSG if conflicted/poisoned. */
int k93_yaftl_replay_lookup(const struct k93_yaftl_replay *replay,
			    k93_u32 toc_page, k93_u32 *vpn);

struct k93_bank {
	struct k93_target target;
	k93_u32 first_block, block_count;
	/* One normalized marker per bank-local block. Zero means known good. */
	const k93_u8 *bad;
};

/*
 * UNVERIFIED_HW_SPEC: this is a normalized RAM map, not an on-flash layout.
 * The decoder must establish bank order, block bases and all bad/remap entries.
 * Each map row contains eight bank-local block numbers, in bank order.
 * The map and bad-block tables must remain immutable for the reader lifetime.
 */
struct k93_vsvfl {
	struct k93_bank banks[K93_BANKS];
	k93_u32 virtual_blocks_per_bank;
	const k93_u32 *map;
	size_t map_entries;
	bool ready;
};

struct k93_physical_page {
	struct k93_target target;
	k93_u32 row;
};

/* Scratch has K93_BLOCKS_PER_CE bytes and is reused for each bank. */
int k93_vsvfl_validate(struct k93_vsvfl *vfl, k93_u8 *seen, size_t seen_len);
int k93_vsvfl_resolve(const struct k93_vsvfl *vfl, k93_u32 vpn,
		      struct k93_physical_page *physical);

/*
 * UNVERIFIED_HW_SPEC: a qualified decoder turns a consistent, selected YAFTL
 * context and its TOCs into these records. Generation is a normalized,
 * nonwrapping ordering within that context. Stale contexts and tombstones
 * must be resolved by the decoder before passing records to this layer.
 * Records are ordered by nondecreasing generation.
 */
struct k93_toc_entry {
	k93_u32 lpn, vpn, generation;
};

struct k93_index_entry {
	k93_u32 vpn, generation;
};

struct k93_yaftl {
	const struct k93_vsvfl *vfl;
	struct k93_index_entry *index;
	size_t index_entries;
	k93_u64 logical_bytes;
	bool ready;
};

/* The caller also supplies one scratch bit per virtual page. */
int k93_yaftl_build(struct k93_yaftl *ftl, const struct k93_toc_entry *toc,
		     size_t toc_entries, k93_u8 *seen, size_t seen_len);
int k93_yaftl_resolve(const struct k93_yaftl *ftl, k93_u32 lpn,
		      struct k93_physical_page *physical);

struct k93_lwvm {
	k93_u64 media_bytes;
	k93_u64 chunk_bytes;
	k93_u64 backup_offset;
	k93_u64 volume_bytes;
	k93_u16 physical_chunk[K93_LWVM_CHUNKS];
	bool ready;
};

k93_u32 k93_lwvm_crc(const k93_u8 header[K93_LWVM_HEADER_BYTES]);

/*
 * Primary-header check only: magic, IEEE CRC-32 over 4096 bytes with the
 * u32 at 0x2c zeroed, media size and 1..8 descriptors (0x200 + 128 * i)
 * with begin < end <= media size. The K93 kernelcache (0x809c1aac,
 * cmp r0, #8) rejects more than 8 ("LwVM: illegal partition count").
 * A partition count outside 1..8 returns -EINVAL; magic, CRC, media size
 * and range failures return -EBADMSG. Mounting still requires
 * k93_lwvm_validate() (replica match and chunk-map rules).
 */
#define K93_LWVM_MAX_PARTITION_SLOTS 8

struct k93_lwvm_partition {
	k93_u64 begin, end, attributes;
};

struct k93_lwvm_header_info {
	k93_u64 media_bytes;
	k93_u32 partition_count, crc;
	struct k93_lwvm_partition partitions[K93_LWVM_MAX_PARTITION_SLOTS];
};

/* On error *out is zeroed. */
int k93_lwvm_parse_and_verify(const k93_u8 *header, size_t len,
			      k93_u64 media_bytes,
			      struct k93_lwvm_header_info *out);
int k93_lwvm_validate(struct k93_lwvm *volume, const k93_u8 *primary,
		      size_t primary_len, const k93_u8 *backup,
		      size_t backup_len, k93_u64 media_bytes,
		      unsigned int partition);
/* Supply distinct 4096-byte buffers and separate per-read page scratch. */
int k93_lwvm_load(struct k93_lwvm *volume, const struct k93_yaftl *ftl,
		  struct k93_nand *nand, unsigned int partition,
		  k93_u8 *primary, k93_u8 *backup, struct k93_page *scratch);
/* On error, any earlier page copies in dest must be discarded. */
int k93_volume_read(const struct k93_lwvm *volume, const struct k93_yaftl *ftl,
		     struct k93_nand *nand, k93_u64 offset, void *dest,
		     size_t len, struct k93_page *scratch);

/*
 * AES-128 (FIPS-197) inverse cipher and CBC decryption for the public iBoot
 * NAND whitening keys. Pure C so the host build tests the exact code.
 * drk is the equivalent-inverse-cipher schedule (FIPS-197 5.3.5) as
 * little-endian state columns: drk[4r..4r+3] is round key 10 - r, with
 * InvMixColumns applied for r = 1..9.
 */
struct k93_aes128 {
	k93_u32 drk[44];
};

void k93_aes128_expand(struct k93_aes128 *ctx, const k93_u8 key[16]);
void k93_aes128_decrypt_block(const struct k93_aes128 *ctx, const k93_u8 in[16],
			      k93_u8 out[16]);
/* in == out is allowed. len must be a multiple of 16. */
int k93_aes128_cbc_decrypt(const struct k93_aes128 *ctx, const k93_u8 iv[16],
			   const k93_u8 *in, k93_u8 *out, size_t len);

/*
 * Live read-only mount, the Stage R5d/R6 sequence: DEVICEINFOBBT and newest
 * VSVFLCxt on all four pCEs, newest CX01, tocArray, YAFTL_Restore index
 * replay, then the LwVM primary (LPN 0) and backup (last LPN of chunk 0)
 * headers. FTL pages are decrypted with sys_key and IV(row), user pages with
 * usr_key and IV(lpn), each as one CBC chain over the 8 KiB page.
 *
 * read() returns 0 with page->metadata dewhitened, -ENODATA for an erased
 * page, -EBADMSG for an uncorrectable page, or any other error, which aborts.
 *
 * Index superblocks are the union of (a) the CX01 blockArray status page
 * (cxt_vpn + 2 * tocPagesPerBlock + 3: I_GC, I_ALLOCATED or I_CURRENT) and
 * (b) a probe of every other superblock: its first readable page must carry
 * PAGETYPE_INDEX. The probe skips uncorrectable pages (OpeniBoot
 * YAFTL_Restore). When page 0 is erased on a superblock the CX01 did not
 * record as FREE (an anomaly: superblocks are programmed from page 0), it
 * also probes the rest of row 0 (one page per bank); an erased page 0 on a
 * CX01-FREE superblock costs one read. Every non-BTOC page
 * (0 .. K93_LIVE_SUBLK_PAGES - tocPagesPerBlock - 1) of each index
 * superblock is then replayed, across any run of erased or uncorrectable
 * pages (OpeniBoot restoreIndexBlock). The kernel build yields the CPU
 * (cond_resched) on every NAND page read: CONFIG_PREEMPT_NONE=y.
 */
#define K93_WHITEN_BLOB_BYTES	32
#define K93_LIVE_SUBLK_PAGES	(K93_BANKS * K93_PAGES_PER_BLOCK)
#define K93_LIVE_TOC_ENTRIES	(K93_DATA_BYTES / 4)
/*
 * TOC pages are decoded once and kept for the life of the mount: one lazily
 * allocated 8 KiB array per tocPage, indexed directly (toc_arr_len <= 2048;
 * live K93AP has 976, so the whole 16 GB medium needs at most 7.6 MiB).
 * At most toc_resident_max pages are kept (0 selects K93_LIVE_TOC_RESIDENT).
 * Above the cap, or if an allocation fails, the page is decoded into the
 * single toc_spill buffer instead: the read still succeeds, uncached.
 * k93_live_unmount() frees them.
 */
#define K93_LIVE_MAX_TOC	K93_LIVE_TOC_ENTRIES
#define K93_LIVE_TOC_RESIDENT	1024
#define K93_DATA_SHIFT		13
/* Cross-superblock USN ties logged per mount (kernel build only). */
#define K93_LIVE_CROSS_BLK_LOG	16
#define K93_LIVE_MAX_INDEX_BLKS	64
#define K93_LIVE_MAX_BLKS	(K93_DATA_BYTES)
#define K93_LIVE_VFL_CXT_BLOCK	16
#define K93_LIVE_CX01_WALK	64
#define K93_YAFTL_PAGETYPE_CXT	0x20U
/* CX01 blockArray status bytes that mark an index superblock (OpeniBoot). */
#define K93_YAFTL_BLOCKSTATUS_I_GC		0x20U
#define K93_YAFTL_BLOCKSTATUS_I_ALLOCATED	0x40U
#define K93_YAFTL_BLOCKSTATUS_I_CURRENT		0x80U
#define K93_YAFTL_BLOCKSTATUS_FREE		0xffU
#define K93_LWVM_ENCRYPTED_BIT	48

typedef int (*k93_live_read_fn)(void *ctx, k93_u32 pce, k93_u32 row,
				struct k93_page *page);
typedef int (*k93_live_read_pair_fn)(void *ctx,
				     k93_u32 pce0, k93_u32 row0,
				     struct k93_page *page0,
				     k93_u32 pce1, k93_u32 row1,
				     struct k93_page *page1);

#ifdef __KERNEL__
struct crypto_skcipher;
struct skcipher_request;
#endif

struct k93_live_stats {
	k93_u32 index_blocks, index_from_status, index_pages, adopted, conflicts;
	k93_u32 skipped, toc_poisoned, nand_reads, same_blk_ties;
	k93_u32 toc_resident, toc_spills;
};

struct k93_ftl_live {
	k93_live_read_fn read;
	k93_live_read_pair_fn read_pair;
	void *ctx;
	struct k93_aes128 sys_key, usr_key;
#ifdef __KERNEL__
	struct crypto_skcipher *sys_tfm, *usr_tfm;
	struct skcipher_request *sys_req, *usr_req;
	k93_u8 *aes_buf;
#endif
	struct k93_vsvfl_remap remap[K93_VSVFL_CES], remap_scratch;
	/* rsvd_map applied once at mount: pblock -> physical block, per pCE. */
	k93_u16 remap_lut[K93_VSVFL_CES][K93_BLOCKS_PER_CE];
	bool remap_lut_ready;
	k93_u32 usable_blks, max_vpn;
	k93_u16 control_blks[3];
	k93_u32 cxt_vpn, cxt_usn, toc_arr_len, toc_ppb;
	struct k93_yaftl_toc_slot slots[K93_LIVE_TOC_ENTRIES];
	struct k93_yaftl_replay replay;
	k93_u32 index_blks[K93_LIVE_MAX_INDEX_BLKS], index_count;
	k93_u8 blk_status[K93_LIVE_MAX_BLKS];	/* CX01 blockArray status */
	k93_u32 *toc_pages[K93_LIVE_MAX_TOC];
	k93_u32 toc_resident_max;
	k93_u32 toc_spill_page;
	bool toc_spill_valid;
	/* Also the tocArray baseline scratch during the mount. */
	k93_u32 toc_spill[K93_LIVE_TOC_ENTRIES];
	k93_u32 data_lpn;
	bool data_valid;
	k93_u8 data[K93_DATA_BYTES];
	k93_u32 data2_lpn;
	bool data2_valid;
	k93_u8 data2[K93_DATA_BYTES];
	k93_u8 plain[K93_DATA_BYTES];
	struct k93_page page;
	struct k93_page page2;
	k93_u8 lwvm[K93_LWVM_HEADER_BYTES];
	struct k93_lwvm_header_info info;
	k93_u64 media_bytes, chunk_bytes, media_pages;
	unsigned int chunk_shift;	/* log2(chunk_bytes), set with it */
	struct k93_live_stats stats;
	bool ready;
};

/*
 * One LwVM partition. phys_chunk[logical] is the physical chunk index; 0
 * (the header chunk) marks an unmapped logical chunk, which reads as -EIO.
 */
struct k93_live_volume {
	k93_u64 volume_bytes, chunk_bytes;
	k93_u16 phys_chunk[K93_LWVM_CHUNKS];
	unsigned int index;
	bool ready;
};

/*
 * live must be zeroed by the caller. keys = sys_key[16] || usr_key[16].
 * Call k93_live_unmount() afterwards, whether the mount succeeded or not.
 */
int k93_live_mount(struct k93_ftl_live *live, k93_live_read_fn read, void *ctx,
		   const k93_u8 keys[K93_WHITEN_BLOB_BYTES]);
/*
 * Frees the TOC pages, clears ready and drops the remap LUT
 * (remap_lut_ready = false, table zeroed). Safe on a zeroed or failed mount.
 */
void k93_live_unmount(struct k93_ftl_live *live);
/* Same result as k93_vsvfl_vpn_to_phys_150011(), through the mount's LUT. */
int k93_live_vpn_to_phys(const struct k93_ftl_live *live, k93_u32 vpn,
			 k93_u32 *pce, k93_u32 *row);
/* Smallest power of two with 1024 chunks covering media; 0 if invalid. */
k93_u64 k93_lwvm_live_chunk_bytes(k93_u64 media_bytes, k93_u64 capacity_bytes);
/*
 * LwVM chunk map at header + 0x800: entry i describes physical chunk i.
 * 0xf000 at i = 0 (header), 0xfxxx unowned, else partition (entry >> 12)
 * logical chunk (entry & 0xfff). Unowned chunks are allowed; duplicates,
 * owners beyond the count, logical chunks beyond the partition and chunks
 * beyond the media are -EBADMSG.
 */
int k93_lwvm_map_live_partition(const k93_u8 header[K93_LWVM_HEADER_BYTES],
				const struct k93_lwvm_header_info *info,
				k93_u64 chunk_bytes, unsigned int index,
				struct k93_live_volume *volume);
/* -EACCES for a bit-48 (encrypted) partition: it is never exposed. */
int k93_live_open_partition(const struct k93_ftl_live *live, unsigned int index,
			    struct k93_live_volume *volume);
/* Decrypted 8 KiB page of one LPN; an unmapped LPN reads as zeros. */
int k93_live_read_lpn(struct k93_ftl_live *live, k93_u32 lpn, const k93_u8 **page);
int k93_live_volume_read(struct k93_ftl_live *live,
			 const struct k93_live_volume *volume, k93_u64 offset,
			 void *dest, size_t len);
/*
 * The decrypted page holding volume byte offset: *src points at that byte
 * inside the mount's single cached page and *take (<= len) bytes there are
 * valid until the next read. len must be > 0 and in range (as volume_read).
 */
int k93_live_volume_page(struct k93_ftl_live *live,
			 const struct k93_live_volume *volume, k93_u64 offset,
			 size_t len, const k93_u8 **src, size_t *take);
int k93_live_volume_page_hint(struct k93_ftl_live *live,
			      const struct k93_live_volume *volume,
			      k93_u64 offset, size_t len, size_t req_rem,
			      const k93_u8 **src, size_t *take);
/* 0 for an in-range read; -EOPNOTSUPP for any other op; -EIO if out of range. */
int k93_live_request_check(const struct k93_live_volume *volume, bool is_read,
			   k93_u64 sector, k93_u64 bytes);
#endif

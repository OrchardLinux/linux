/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SFTL_YAFTL_H
#define _APPLE_SFTL_YAFTL_H

#include <linux/types.h>
#include <linux/mtd/apple-ppn.h>

#include "apple-sftl.h"

#define APPLE_YAFTL_BUSES		2U
#define APPLE_YAFTL_BANKS_PER_CE	2U
/* Array bounds; struct apple_yaftl_geom has the package's own numbers. */
#define APPLE_YAFTL_MAX_CES		4U
#define APPLE_YAFTL_MAX_BLOCKS_PER_CE	4100U
/* The same on every supported package: 8 banks x 128 or 4 banks x 256. */
#define APPLE_YAFTL_SUBLK_PAGES		1024U
#define APPLE_YAFTL_PAGE_BYTES		8192U
#define APPLE_YAFTL_PAGE_SHIFT		13U
#define APPLE_YAFTL_META_BYTES		12U
#define APPLE_YAFTL_META_VALID_BYTES	10U
#define APPLE_YAFTL_VSVFL_CXT_BYTES	2048U
#define APPLE_YAFTL_WHITEN_BYTES	32U

#define APPLE_YAFTL_UNMAPPED		((u32)~0U)
#define APPLE_YAFTL_VENDOR_TOSHIBA_2B	0x00150011U
#define APPLE_YAFTL_RSVD_MAP_OFFSET	0x026U
#define APPLE_YAFTL_RSVD_MAP_ENTRIES	820U
#define APPLE_YAFTL_RSVD_SENTINEL_MIN	0xfff0U

/* On-media YAFTL spare type flags (OpeniBoot / live K93AP verified). */
#define APPLE_YAFTL_PAGETYPE_INDEX	0x04U
#define APPLE_YAFTL_PAGETYPE_BTOC	0x08U
#define APPLE_YAFTL_PAGETYPE_LBN	0x10U
#define APPLE_YAFTL_PAGETYPE_CXT	0x20U

/* CX01 blockArray status bytes marking index superblocks (OpeniBoot). */
#define APPLE_YAFTL_BLK_I_GC		0x20U
#define APPLE_YAFTL_BLK_I_ALLOCATED	0x40U
#define APPLE_YAFTL_BLK_I_CURRENT	0x80U
#define APPLE_YAFTL_BLK_FREE		0xffU

#define APPLE_YAFTL_TOC_ENTRIES		2048U
#define APPLE_YAFTL_TOC_MAX		0xffffU
#define APPLE_YAFTL_USN_GUARD		0xffff0000U
#define APPLE_YAFTL_MAX_USN_DELTA	0x01000000U

/*
 * The writer (k93-nand-write.md 6). A superblock's last page is its table of
 * contents; a context is 10 pages and the page after it, which stays erased
 * while the context is valid.
 */
#define APPLE_YAFTL_USER_PAGES		(APPLE_YAFTL_SUBLK_PAGES - 1U)
#define APPLE_YAFTL_CXT_PAGES		10U
#define APPLE_YAFTL_CXT_SLOT_PAGES	(APPLE_YAFTL_CXT_PAGES + 1U)
/* Free superblocks the writer never takes: iOS's next boot needs them. */
#define APPLE_YAFTL_FREE_KEEP		32U
/* Below this many free superblocks the writer gives space back. */
#define APPLE_YAFTL_GC_LOW		48U
#define APPLE_YAFTL_USN_STEP		16U
/* 4 KiB pages one apple_yaftl_write_pages() takes: a whole request. */
#define APPLE_YAFTL_WRITE_PAGES		512U

struct apple_yaftl;
struct apple_sftl_lwvm_fence;

struct apple_yaftl_geom {
	u32 ces;		/* across both buses */
	u32 banks;		/* ces * APPLE_YAFTL_BANKS_PER_CE */
	u32 blocks_per_ce;
	u32 pages_per_block;
};

struct apple_vsvfl_cxt_summary {
	u32 usn_inc;
	u32 usn_dec;
	u32 ftl_type;
	u32 vendor_type;
	u32 version;
	u16 vfl_cxt_blks[4];
	u16 usable_blks;
	u16 rsvd_pool_start;
	u16 control_blks[3];
};

struct apple_vsvfl_remap {
	u16 rsvd_map[APPLE_YAFTL_RSVD_MAP_ENTRIES];
	u32 rsvd_start;
	u32 per_bank_rsvd;
	u32 usable_blks;
	u32 blocks_per_ce;
	bool ready;
};

enum apple_yaftl_replay_result {
	APPLE_YAFTL_REPLAY_IGNORED = 0,
	APPLE_YAFTL_REPLAY_ADOPTED = 1,
	APPLE_YAFTL_REPLAY_CONFLICT = 2,
	APPLE_YAFTL_REPLAY_SAME_BLK_TIE = 3,
};

struct apple_yaftl_spare {
	u32 lpn;
	u32 usn;
	u8 field_8;
	u8 type;
};

struct apple_yaftl_toc_slot {
	u32 vpn;
	u32 usn;
	u32 cand_vpn;
	bool replayed;
	bool conflict;
	bool poisoned;
};

struct apple_yaftl_replay {
	struct apple_yaftl_toc_slot *slots;
	u32 toc_arr_len;
	u32 cxt_usn;
	u32 max_vpn;
	bool ready;
};

/* Pure helpers (exported for KUnit tests). */
void apple_yaftl_lfsr_iv(u32 row, u8 iv[16]);
int apple_yaftl_geom_init(u32 ces, u32 blocks_per_ce, u32 pages_per_block,
			  struct apple_yaftl_geom *out);
int apple_vsvfl_parse_context(const struct apple_yaftl_geom *geom,
			      const u8 raw[APPLE_YAFTL_VSVFL_CXT_BYTES],
			      struct apple_vsvfl_cxt_summary *out);
int apple_vsvfl_v2p_150011(const struct apple_yaftl_geom *geom, u32 vbank,
			   u32 vpage, u32 *pce, u32 *ppage);
int apple_vsvfl_load_remap(const struct apple_yaftl_geom *geom,
			   const u8 raw[APPLE_YAFTL_VSVFL_CXT_BYTES],
			   struct apple_vsvfl_remap *out);
int apple_vsvfl_remap_pblock(const struct apple_vsvfl_remap *remap,
			     u32 pblock, u32 *out_pblock);
int apple_vsvfl_build_remap_lut(const struct apple_vsvfl_remap *remap,
				u16 *lut);
int apple_vsvfl_vpn_to_phys_150011(const struct apple_yaftl_geom *geom,
				   const struct apple_vsvfl_remap *remap,
				   u32 vpn, u32 *pce, u32 *row);
void apple_yaftl_decode_spare(const u8 meta[APPLE_YAFTL_META_VALID_BYTES],
			      struct apple_yaftl_spare *out);
int apple_yaftl_replay_init(struct apple_yaftl_replay *replay,
			    struct apple_yaftl_toc_slot *slots,
			    u32 toc_arr_len, const u32 *toc_array,
			    u32 cxt_usn, u32 max_vpn);
int apple_yaftl_replay_select(struct apple_yaftl_replay *replay, u32 vpn,
			      const struct apple_yaftl_spare *spare);
int apple_yaftl_replay_poison(struct apple_yaftl_replay *replay, u32 toc_page);
int apple_yaftl_replay_lookup(const struct apple_yaftl_replay *replay,
			      u32 toc_page, u32 *vpn);

/* Backend hooks called by apple-sftl-core.c when provider->ftl == APPLE_PPN_FTL_YAFTL. */
int apple_yaftl_load(struct apple_ppn *provider, struct apple_yaftl **out);
int apple_yaftl_load_with_keys(struct apple_ppn *provider,
			       const u8 keys[APPLE_YAFTL_WHITEN_BYTES],
			       struct apple_yaftl **out);
void apple_yaftl_free(struct apple_yaftl *yaftl);
int apple_yaftl_read(struct apple_yaftl *yaftl, u32 logical_page, u8 *data);
int apple_yaftl_read_pages(struct apple_yaftl *yaftl, const u32 *logical,
			   struct page **pages, unsigned int count);
void apple_yaftl_prefetch(struct apple_yaftl *yaftl, const u32 *logical,
			  unsigned int count);
void apple_yaftl_get_info(const struct apple_yaftl *yaftl,
			  struct apple_sftl_info *info);
int apple_yaftl_write_pages(struct apple_yaftl *yaftl, u32 logical_page,
			    const u8 *data, unsigned int count);
void apple_yaftl_set_owned(struct apple_yaftl *yaftl,
			   const struct apple_sftl_lwvm_fence *fence);

#endif /* _APPLE_SFTL_YAFTL_H */

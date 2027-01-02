// SPDX-License-Identifier: GPL-2.0-only
/*
 * VSVFL + YAFTL backend for Apple S5L8940X raw MLC NAND (K93).
 *
 * Plugs into apple-sftl so the shared block frontend (apple-sftl-block.c),
 * LwVM partition parser (block/partitions/lwvm.c), and scattered-chunk view
 * (apple-sftl-lwvm.c) serve raw MLC boards as /dev/applesftlN without
 * duplicating any block or volume layer.
 *
 * Mount sequence:
 *   1. Locate DEVICEINFOBBT in the last five blocks of each pCE.
 *   2. Seed vfl_cxt_blks[4] from blocks 16..31, scan all 4 ring blocks with
 *      8-copy slot redundancy, and elect the highest-usn_inc VSVFL context
 *      across all CEs.
 *   3. Locate the newest CX01 checkpoint (PAGETYPE_CXT = 0x20) across
 *      control_blks[0..2], load the tocArray baseline (poisoning out-of-range
 *      VPNs) and blockArray statuses (0x20/0x40/0x80).
 *   4. Replay all PAGETYPE_INDEX pages across index superblocks with
 *      order-independent same-superblock tie breaking and fail-closed
 *      cross-superblock conflict detection.
 *   5. Verify primary (LPN 0) and backup (last 8 KiB page of chunk 0) LwVM
 *      headers via apple_sftl_lwvm_header_sound() to validate usr_key output
 *      and derive exact media capacity before publishing the disk.
 *   6. Serve 4 KiB logical pages (two per 8 KiB YAFTL LPN) with kernel
 *      cbc(aes) whitening decrypt (cbc-aes-neonbs when available) and batched
 *      dual-bus read_pages() prefetch into DMA-mappable page buffers.
 *
 * Writing, where the provider programs and erases, follows Project
 * Cascadia's k93yaftl (k93-nand-write.md 6): iOS's saved context is
 * invalidated the way iOS does it itself, then user pages go into whole free
 * superblocks in iOS's own page format, and iOS's next boot adopts them in
 * the restore it runs after a crash. Nothing else is written: no index
 * page, no context, no VSVFL page. See the writer further down.
 */

#include <crypto/skcipher.h>
#include <linux/crypto.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/firmware.h>
#include <linux/highmem.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl-lwvm.h"
#include "apple-sftl-yaftl.h"

#define PPN_ST_GOOD			0x40U
#define PPN_ST_ERASED			0x49U
#define YAFTL_VFL_CXT_START_BLK		16U
#define YAFTL_MAX_BLKS			2050U
#define YAFTL_MAX_TOC			2048U
#define YAFTL_MAX_INDEX_BLKS		64U
#define YAFTL_TOC_RESIDENT_CAP		96U
#define YAFTL_PREFETCH_SLOTS		16U
#define YAFTL_WHITEN_FW			"apple/k93-h2fmi-whiten.bin"
/* Physical blocks below this hold the partition slices and VSVFL contexts. */
#define YAFTL_FIRST_DATA_PBLOCK		20U
#define YAFTL_GC_VICTIMS		16U
#define YAFTL_PUT_TRIES			3U

/* What the scan at load saw of a superblock. */
enum {
	YAFTL_SB_OTHER = 0,
	YAFTL_SB_FREE,		/* its first page reads erased */
	YAFTL_SB_DATA,		/* its first readable page is a user page */
};

/* Whose a data superblock is, for the writer's reclaim. */
enum {
	YAFTL_SB_NOT = 0,	/* not the writer's to move */
	YAFTL_SB_CLOSED,	/* full, with its table of contents */
	YAFTL_SB_OPEN,
	YAFTL_SB_GIVEN_UP,	/* a program failed in it: no table */
};

/* iOS's newest saved context and the page after it. */
struct yaftl_ctl {
	bool known;	/* the layout is the one the writer knows */
	bool marked;	/* the context is invalidated: iOS restores */
	bool clean;	/* nothing follows the context or its marker */
	u32 sb;
	u32 set_off;
	u32 usn;
	u32 next;	/* first erased page of the control superblock */
};

struct yaftl_writer {
	bool able;
	bool open;
	bool in_gc;
	bool owned;	/* fence holds the frontend's current write fence */
	bool gc_stale;	/* candidates have to be looked up again */
	u32 base;	/* the next superblock's usn */
	u32 usn;
	u32 sb;
	u32 off;
	u32 nfree;
	u32 last_sb;
	u8 state[YAFTL_MAX_BLKS];
	u16 valid[YAFTL_MAX_BLKS];
	DECLARE_BITMAP(given_up, YAFTL_MAX_BLKS);
	DECLARE_BITMAP(unusable, YAFTL_MAX_BLKS);
	u32 toc[APPLE_YAFTL_SUBLK_PAGES];
	u32 gc_toc[APPLE_YAFTL_SUBLK_PAGES];
	u8 *plain;	/* a page merged from a half */
	u8 *enc;	/* a page as it is programmed */
	u8 *gc_raw;	/* a page the reclaim moves */
	u8 gc_oob[APPLE_YAFTL_META_BYTES];
	struct apple_sftl_lwvm_fence *fence;
	u64 pages;
	u32 sublks;
	u32 failed;
	u32 gc_victims;
	u32 gc_moved;
};

struct yaftl_cache_slot {
	u32 lpn;
	bool valid;
	u8 data[APPLE_YAFTL_PAGE_BYTES];
};

struct apple_yaftl {
	struct apple_ppn *ppn;
	struct apple_yaftl_geom geom;
	struct mutex lock; /* serializes FTL caches, crypto bounce buf and I/O */
	struct crypto_skcipher *sys_tfm;
	struct crypto_skcipher *usr_tfm;
	struct skcipher_request *sys_req;
	struct skcipher_request *usr_req;
	u8 *aes_buf; /* 8 KiB kmalloc buffer for scatterlist crypto */

	struct apple_vsvfl_remap remap[APPLE_YAFTL_MAX_CES];
	u16 *remap_lut[APPLE_YAFTL_MAX_CES];
	u32 usable_blks;
	u32 max_vpn;
	u16 control_blks[3];
	/* Every CE's own lists: FTL control superblocks, VSVFL context blocks. */
	u16 ce_control_blks[APPLE_YAFTL_MAX_CES][3];
	u16 ce_vfl_cxt_blks[APPLE_YAFTL_MAX_CES][4];

	u32 cxt_vpn;
	u32 cxt_usn;
	u32 toc_arr_len;
	u32 toc_ppb;
	struct apple_yaftl_replay replay;
	struct apple_yaftl_toc_slot *slots;

	u64 media_bytes;
	u32 media_lpns;
	u32 disk_4k_pages;
	u32 backup_lpn;

	/*
	 * Where the index pages do not count: everything the writer programs,
	 * and after an invalidated context the whole map, restored at load
	 * from the data superblocks. A leaf per TOC page, APPLE_YAFTL_UNMAPPED
	 * for an LPN it does not hold.
	 */
	u32 *ovl[YAFTL_MAX_TOC];
	bool restored;
	struct yaftl_ctl ctl;
	u8 sb_kind[YAFTL_MAX_BLKS];
	u32 scan_free;
	u32 scan_max_usn;
	u32 scan_newest_data;
	u32 scan_newest_index;
	struct yaftl_writer w;

	u8 blk_status[YAFTL_MAX_BLKS];
	u32 index_blks[YAFTL_MAX_INDEX_BLKS];
	u32 index_count;

	u32 *toc_pages[YAFTL_MAX_TOC];
	u32 toc_resident;
	u32 *toc_spill;
	u32 toc_spill_page;
	bool toc_spill_valid;

	/* Scratch page buffers used under yaftl->lock. */
	u8 *raw_buf;
	u8 *plain_buf;
	u8 oob_buf[APPLE_YAFTL_META_BYTES];

	/* Prefetch & read cache (YAFTL_PREFETCH_SLOTS x 8 KiB = 128 KiB). */
	struct yaftl_cache_slot *cache;
	/* Separate DMA-mappable kmalloc buffers for read_pages() per apple-ppn.h. */
	u8 *batch_raw[YAFTL_PREFETCH_SLOTS];
	u8 batch_oob[YAFTL_PREFETCH_SLOTS][APPLE_YAFTL_META_BYTES];
	struct apple_ppn_read batch_reqs[YAFTL_PREFETCH_SLOTS];
	struct apple_ppn_read batch_ordered[YAFTL_PREFETCH_SLOTS];
	unsigned int cache_next;
};

void apple_yaftl_lfsr_iv(u32 row, u8 iv[16])
{
	u32 x = row;
	unsigned int i;

	if (!iv)
		return;
	for (i = 0; i < 4; i++) {
		x = (x & 1U) ? ((x >> 1) ^ 0x80000061U) : (x >> 1);
		put_unaligned_le32(x, iv + i * 4);
	}
}
EXPORT_SYMBOL_GPL(apple_yaftl_lfsr_iv);

int apple_yaftl_geom_init(u32 ces, u32 blocks_per_ce, u32 pages_per_block,
			  struct apple_yaftl_geom *out)
{
	if (!out || !ces || ces > APPLE_YAFTL_MAX_CES || ces % APPLE_YAFTL_BUSES ||
	    !blocks_per_ce || blocks_per_ce > APPLE_YAFTL_MAX_BLOCKS_PER_CE ||
	    blocks_per_ce % APPLE_YAFTL_BANKS_PER_CE || !pages_per_block ||
	    ces * APPLE_YAFTL_BANKS_PER_CE * pages_per_block !=
	    APPLE_YAFTL_SUBLK_PAGES)
		return -EINVAL;
	out->ces = ces;
	out->banks = ces * APPLE_YAFTL_BANKS_PER_CE;
	out->blocks_per_ce = blocks_per_ce;
	out->pages_per_block = pages_per_block;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_yaftl_geom_init);

int apple_vsvfl_parse_context(const struct apple_yaftl_geom *geom,
			      const u8 raw[APPLE_YAFTL_VSVFL_CXT_BYTES],
			      struct apple_vsvfl_cxt_summary *out)
{
	u32 sum = 0, xsum = 0, c1, c2;
	unsigned int i;

	if (!geom || !raw || !out)
		return -EINVAL;

	for (i = 0; i < 510; i++) {
		u32 w = get_unaligned_le32(raw + i * 4);

		sum += w;
		xsum ^= w;
	}
	c1 = get_unaligned_le32(raw + 0x7f8);
	c2 = get_unaligned_le32(raw + 0x7fc);
	if ((sum + 0xaabbccddU) != c1 || (xsum ^ 0xaabbccddU) != c2)
		return -EBADMSG;

	out->usn_inc = get_unaligned_le32(raw + 0x000);
	out->usn_dec = get_unaligned_le32(raw + 0x004);
	out->ftl_type = get_unaligned_le32(raw + 0x008);
	out->vendor_type = get_unaligned_le32(raw + 0x6da);
	out->version = get_unaligned_le32(raw + 0x7f4);
	for (i = 0; i < 4; i++)
		out->vfl_cxt_blks[i] = get_unaligned_le16(raw + 0x68e + i * 2);
	out->usable_blks = get_unaligned_le16(raw + 0x696);
	out->rsvd_pool_start = get_unaligned_le16(raw + 0x698);
	for (i = 0; i < 3; i++)
		out->control_blks[i] = get_unaligned_le16(raw + 0x69a + i * 2);

	if (out->version != 2U ||
	    out->vendor_type != APPLE_YAFTL_VENDOR_TOSHIBA_2B ||
	    !out->usable_blks ||
	    out->usable_blks > geom->blocks_per_ce / APPLE_YAFTL_BANKS_PER_CE)
		return -EBADMSG;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_vsvfl_parse_context);

int apple_vsvfl_v2p_150011(const struct apple_yaftl_geom *geom, u32 vbank,
			   u32 vpage, u32 *pce, u32 *ppage)
{
	u32 pblock;

	if (!geom || !pce || !ppage || vbank >= geom->banks)
		return -EINVAL;
	if (vpage >= (geom->blocks_per_ce / APPLE_YAFTL_BANKS_PER_CE) *
		     geom->pages_per_block)
		return -EINVAL;

	pblock = 2U * (vpage / geom->pages_per_block);
	if (vbank >= geom->ces)
		pblock++;
	*pce = vbank % geom->ces;
	*ppage = pblock * geom->pages_per_block +
		 (vpage % geom->pages_per_block);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_vsvfl_v2p_150011);

int apple_vsvfl_load_remap(const struct apple_yaftl_geom *geom,
			   const u8 raw[APPLE_YAFTL_VSVFL_CXT_BYTES],
			   struct apple_vsvfl_remap *out)
{
	struct apple_vsvfl_cxt_summary sum;
	u8 seen[(APPLE_YAFTL_MAX_BLOCKS_PER_CE + 7) / 8] = { };
	unsigned int i, walk;
	u32 half;
	int err;

	if (!out)
		return -EINVAL;
	out->ready = false;
	if (!geom || !raw)
		return -EINVAL;
	err = apple_vsvfl_parse_context(geom, raw, &sum);
	if (err)
		return err;
	half = geom->blocks_per_ce / APPLE_YAFTL_BANKS_PER_CE;
	if (sum.rsvd_pool_start >= half ||
	    2U * (half - sum.rsvd_pool_start) > APPLE_YAFTL_RSVD_MAP_ENTRIES)
		return -EBADMSG;
	if (!sum.usable_blks || sum.usable_blks > sum.rsvd_pool_start)
		return -EBADMSG;

	out->rsvd_start = sum.rsvd_pool_start;
	out->per_bank_rsvd = half - sum.rsvd_pool_start;
	out->usable_blks = sum.usable_blks;
	out->blocks_per_ce = geom->blocks_per_ce;
	for (i = 0; i < APPLE_YAFTL_RSVD_MAP_ENTRIES; i++)
		out->rsvd_map[i] = get_unaligned_le16(raw + APPLE_YAFTL_RSVD_MAP_OFFSET + i * 2);

	walk = 2U * out->per_bank_rsvd;
	for (i = 0; i < walk; i++) {
		u32 orig = out->rsvd_map[i];

		if (orig >= APPLE_YAFTL_RSVD_SENTINEL_MIN)
			continue;
		if (orig >= geom->blocks_per_ce)
			return -EINVAL;
		if (seen[orig / 8] & BIT(orig % 8))
			return -EBADMSG;
		seen[orig / 8] |= BIT(orig % 8);
	}
	out->ready = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_vsvfl_load_remap);

static u32 yaftl_rsvd_spare_block(const struct apple_vsvfl_remap *remap,
				  unsigned int idx)
{
	return 2U * (remap->rsvd_start + idx % remap->per_bank_rsvd) +
	       ((idx / remap->per_bank_rsvd) & 1U);
}

int apple_vsvfl_remap_pblock(const struct apple_vsvfl_remap *remap,
			     u32 pblock, u32 *out_pblock)
{
	unsigned int i;

	if (!remap || !remap->ready || !out_pblock ||
	    pblock >= remap->blocks_per_ce)
		return -EINVAL;
	for (i = 0; i < 2U * remap->per_bank_rsvd; i++) {
		if (remap->rsvd_map[i] == pblock) {
			*out_pblock = yaftl_rsvd_spare_block(remap, i);
			return 0;
		}
	}
	*out_pblock = pblock;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_vsvfl_remap_pblock);

int apple_vsvfl_build_remap_lut(const struct apple_vsvfl_remap *remap,
				u16 *lut)
{
	unsigned int i;

	if (!remap || !remap->ready || !lut)
		return -EINVAL;
	for (i = 0; i < remap->blocks_per_ce; i++)
		lut[i] = i;
	for (i = 0; i < 2U * remap->per_bank_rsvd; i++) {
		u32 orig = remap->rsvd_map[i];

		if (orig < remap->blocks_per_ce)
			lut[orig] = yaftl_rsvd_spare_block(remap, i);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_vsvfl_build_remap_lut);

int apple_vsvfl_vpn_to_phys_150011(const struct apple_yaftl_geom *geom,
				   const struct apple_vsvfl_remap *remap,
				   u32 vpn, u32 *pce, u32 *row)
{
	u32 vbank, vpage, ce, page, pblock;
	int err;

	if (!geom || !remap || !pce || !row)
		return -EINVAL;
	vbank = vpn % geom->banks;
	vpage = vpn / geom->banks;
	ce = vbank % geom->ces;
	if (!remap[ce].ready)
		return -EINVAL;
	if (vpage / geom->pages_per_block >= remap[ce].usable_blks)
		return -ERANGE;
	err = apple_vsvfl_v2p_150011(geom, vbank, vpage, &ce, &page);
	if (err)
		return err;
	err = apple_vsvfl_remap_pblock(&remap[ce],
				       page / geom->pages_per_block,
				       &pblock);
	if (err)
		return err;
	*pce = ce;
	*row = pblock * geom->pages_per_block +
	       (page % geom->pages_per_block);
	return 0;
}
EXPORT_SYMBOL_GPL(apple_vsvfl_vpn_to_phys_150011);

void apple_yaftl_decode_spare(const u8 meta[APPLE_YAFTL_META_VALID_BYTES],
			      struct apple_yaftl_spare *out)
{
	out->lpn = get_unaligned_le32(meta);
	out->usn = get_unaligned_le32(meta + 4);
	out->field_8 = meta[8];
	out->type = meta[9];
}
EXPORT_SYMBOL_GPL(apple_yaftl_decode_spare);

int apple_yaftl_replay_init(struct apple_yaftl_replay *replay,
			    struct apple_yaftl_toc_slot *slots,
			    u32 toc_arr_len, const u32 *toc_array,
			    u32 cxt_usn, u32 max_vpn)
{
	u32 i;

	if (!replay)
		return -EINVAL;
	replay->ready = false;
	if (!slots || !toc_arr_len || toc_arr_len > APPLE_YAFTL_TOC_MAX ||
	    !max_vpn || max_vpn == APPLE_YAFTL_UNMAPPED)
		return -EINVAL;
	if (cxt_usn >= APPLE_YAFTL_USN_GUARD)
		return -ERANGE;
	for (i = 0; i < toc_arr_len; i++) {
		u32 vpn = toc_array ? toc_array[i] : APPLE_YAFTL_UNMAPPED;

		if (vpn != APPLE_YAFTL_UNMAPPED && vpn >= max_vpn)
			return -EBADMSG;
	}
	for (i = 0; i < toc_arr_len; i++) {
		slots[i] = (struct apple_yaftl_toc_slot){
			.vpn = toc_array ? toc_array[i] : APPLE_YAFTL_UNMAPPED,
			.usn = cxt_usn,
		};
	}
	replay->slots = slots;
	replay->toc_arr_len = toc_arr_len;
	replay->cxt_usn = cxt_usn;
	replay->max_vpn = max_vpn;
	replay->ready = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_yaftl_replay_init);

int apple_yaftl_replay_select(struct apple_yaftl_replay *replay, u32 vpn,
			      const struct apple_yaftl_spare *spare)
{
	struct apple_yaftl_toc_slot *slot;

	if (!replay || !replay->ready || !spare)
		return -EINVAL;
	if (spare->type != APPLE_YAFTL_PAGETYPE_INDEX)
		return -EBADMSG;
	if (spare->lpn >= replay->toc_arr_len || vpn >= replay->max_vpn)
		return -ERANGE;
	if (spare->usn >= APPLE_YAFTL_USN_GUARD) {
		replay->ready = false;
		return -ERANGE;
	}
	if ((spare->usn > replay->cxt_usn &&
	     spare->usn - replay->cxt_usn > APPLE_YAFTL_MAX_USN_DELTA) ||
	    (spare->usn < replay->cxt_usn && replay->cxt_usn >= 0x80000000U &&
	     replay->cxt_usn - spare->usn > APPLE_YAFTL_MAX_USN_DELTA)) {
		replay->ready = false;
		return -EOVERFLOW;
	}
	if (spare->usn <= replay->cxt_usn)
		return APPLE_YAFTL_REPLAY_IGNORED;

	slot = &replay->slots[spare->lpn];
	if (slot->replayed && spare->usn < slot->usn)
		return APPLE_YAFTL_REPLAY_IGNORED;
	if (slot->replayed && spare->usn == slot->usn) {
		if (slot->conflict)
			return APPLE_YAFTL_REPLAY_CONFLICT;
		if (slot->cand_vpn == vpn)
			return APPLE_YAFTL_REPLAY_IGNORED;
		if (vpn / APPLE_YAFTL_SUBLK_PAGES !=
		    slot->cand_vpn / APPLE_YAFTL_SUBLK_PAGES) {
			slot->vpn = APPLE_YAFTL_UNMAPPED;
			slot->conflict = true;
			return APPLE_YAFTL_REPLAY_CONFLICT;
		}
		if (!slot->poisoned &&
		    vpn % APPLE_YAFTL_SUBLK_PAGES >
		    slot->cand_vpn % APPLE_YAFTL_SUBLK_PAGES) {
			slot->vpn = vpn;
			slot->cand_vpn = vpn;
		}
		return APPLE_YAFTL_REPLAY_SAME_BLK_TIE;
	}
	slot->vpn = vpn;
	slot->cand_vpn = vpn;
	slot->usn = spare->usn;
	slot->replayed = true;
	slot->conflict = false;
	slot->poisoned = false;
	return APPLE_YAFTL_REPLAY_ADOPTED;
}
EXPORT_SYMBOL_GPL(apple_yaftl_replay_select);

int apple_yaftl_replay_poison(struct apple_yaftl_replay *replay, u32 toc_page)
{
	struct apple_yaftl_toc_slot *slot;

	if (!replay || !replay->ready || toc_page >= replay->toc_arr_len)
		return -EINVAL;
	slot = &replay->slots[toc_page];
	slot->vpn = APPLE_YAFTL_UNMAPPED;
	slot->poisoned = true;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_yaftl_replay_poison);

int apple_yaftl_replay_lookup(const struct apple_yaftl_replay *replay,
			      u32 toc_page, u32 *vpn)
{
	const struct apple_yaftl_toc_slot *slot;

	if (!replay || !replay->ready || !vpn || toc_page >= replay->toc_arr_len)
		return -EINVAL;
	slot = &replay->slots[toc_page];
	if (slot->conflict || slot->poisoned)
		return -EBADMSG;
	if (slot->vpn == APPLE_YAFTL_UNMAPPED)
		return -ENODATA;
	*vpn = slot->vpn;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_yaftl_replay_lookup);

static bool yaftl_soft_error(int err)
{
	return err == -ENODATA || err == -EBADMSG;
}

static int yaftl_crypt(struct apple_yaftl *yaftl, struct skcipher_request *req,
		       u32 iv_seed, const u8 *in, u8 *out, bool encrypt)
{
	DECLARE_CRYPTO_WAIT(wait);
	struct scatterlist sg;
	u8 iv[16];
	int ret;

	apple_yaftl_lfsr_iv(iv_seed, iv);
	memcpy(yaftl->aes_buf, in, APPLE_YAFTL_PAGE_BYTES);
	sg_init_one(&sg, yaftl->aes_buf, APPLE_YAFTL_PAGE_BYTES);
	skcipher_request_set_callback(req, CRYPTO_TFM_REQ_MAY_SLEEP,
				      crypto_req_done, &wait);
	skcipher_request_set_crypt(req, &sg, &sg, APPLE_YAFTL_PAGE_BYTES, iv);
	ret = crypto_wait_req(encrypt ? crypto_skcipher_encrypt(req) :
					crypto_skcipher_decrypt(req), &wait);
	if (ret)
		return ret;
	memcpy(out, yaftl->aes_buf, APPLE_YAFTL_PAGE_BYTES);
	return 0;
}

static int yaftl_decrypt(struct apple_yaftl *yaftl, struct skcipher_request *req,
			 u32 iv_seed, const u8 *in, u8 *out)
{
	return yaftl_crypt(yaftl, req, iv_seed, in, out, false);
}

static int yaftl_read_phys(struct apple_yaftl *yaftl, u32 pce, u32 row,
			   u8 *data, u8 *oob)
{
	unsigned int bus = pce % APPLE_YAFTL_BUSES;
	unsigned int cau = pce / APPLE_YAFTL_BUSES;
	unsigned int block = row / yaftl->geom.pages_per_block;
	unsigned int page = row % yaftl->geom.pages_per_block;
	u8 status = 0;
	int err;

	cond_resched();
	err = yaftl->ppn->ops->read_page(yaftl->ppn->priv, bus, cau, block,
					 page, false, data, oob, &status);
	if (err)
		return err;
	if (status == PPN_ST_ERASED)
		return -ENODATA;
	if (status != PPN_ST_GOOD)
		return -EBADMSG;
	return 0;
}

static int yaftl_vpn_to_phys(const struct apple_yaftl *yaftl, u32 vpn,
			     u32 *pce, u32 *row)
{
	const struct apple_yaftl_geom *geom = &yaftl->geom;
	u32 vbank = vpn % geom->banks;
	u32 vpage = vpn / geom->banks;
	u32 ce = vbank % geom->ces;
	u32 pblock, page;

	if (yaftl->remap_lut[ce]) {
		if (!yaftl->remap[ce].ready)
			return -EINVAL;
		if (vpage / geom->pages_per_block >=
		    yaftl->remap[ce].usable_blks)
			return -ERANGE;
		pblock = 2U * (vpage / geom->pages_per_block) +
			 (vbank >= geom->ces ? 1U : 0U);
		if (pblock >= geom->blocks_per_ce)
			return -EINVAL;
		page = vpage % geom->pages_per_block;
		*pce = ce;
		*row = (u32)yaftl->remap_lut[ce][pblock] *
		       geom->pages_per_block + page;
		return 0;
	}
	return apple_vsvfl_vpn_to_phys_150011(geom, yaftl->remap, vpn, pce, row);
}

static int yaftl_read_vpn(struct apple_yaftl *yaftl, u32 vpn, u32 *row_out)
{
	u32 pce, row;
	int err;

	err = yaftl_vpn_to_phys(yaftl, vpn, &pce, &row);
	if (err)
		return err;
	err = yaftl_read_phys(yaftl, pce, row, yaftl->raw_buf, yaftl->oob_buf);
	if (!err && row_out)
		*row_out = row;
	return err;
}

static int yaftl_load_vsvfl(struct apple_yaftl *yaftl, u32 pce,
			    struct apple_vsvfl_cxt_summary *best)
{
	static const char bbt_magic[] = "DEVICEINFOBBT";
	const struct apple_yaftl_geom *geom = &yaftl->geom;
	struct apple_vsvfl_cxt_summary sum;
	struct apple_vsvfl_remap *scratch;
	u16 cxt_blks[4] = { YAFTL_VFL_CXT_START_BLK, 0xffff, 0xffff, 0xffff };
	u32 block, page;
	unsigned int bi, copy;
	bool found = false, seeded = false;
	int err;

	scratch = kzalloc(sizeof(*scratch), GFP_KERNEL);
	if (!scratch)
		return -ENOMEM;

	for (block = geom->blocks_per_ce - 1;
	     block + 5 >= geom->blocks_per_ce; block--) {
		u32 row = block * geom->pages_per_block;

		err = yaftl_read_phys(yaftl, pce, row, yaftl->raw_buf,
				      yaftl->oob_buf);
		if (yaftl_soft_error(err))
			continue;
		if (err)
			goto out;
		err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
				    yaftl->plain_buf);
		if (err)
			goto out;
		if (!memcmp(yaftl->plain_buf, bbt_magic, sizeof(bbt_magic) - 1)) {
			found = true;
			break;
		}
	}
	if (!found) {
		err = -ENODEV;
		goto out;
	}

	/* Seed vfl_cxt_blks[4] from the first readable context in blocks 16..31. */
	for (block = YAFTL_VFL_CXT_START_BLK; block < 32 && !seeded; block++) {
		for (copy = 0; copy < 8; copy++) {
			u32 row = block * geom->pages_per_block + copy;

			err = yaftl_read_phys(yaftl, pce, row, yaftl->raw_buf,
					      yaftl->oob_buf);
			if (err == -ENODATA)
				break;
			if (err == -EBADMSG)
				continue;
			if (err)
				goto out;
			err = yaftl_decrypt(yaftl, yaftl->sys_req, row,
					    yaftl->raw_buf, yaftl->plain_buf);
			if (err)
				goto out;
			if (!apple_vsvfl_parse_context(geom, yaftl->plain_buf,
						       &sum)) {
				memcpy(cxt_blks, sum.vfl_cxt_blks,
				       sizeof(cxt_blks));
				seeded = true;
				break;
			}
		}
	}

	/* Scan all 4 ring blocks (8-copy slot redundancy) for highest usn_inc. */
	found = false;
	for (bi = 0; bi < 4; bi++) {
		u32 blk = cxt_blks[bi];
		unsigned int prev;
		bool dup = false;

		if (blk >= geom->blocks_per_ce)
			continue;
		for (prev = 0; prev < bi; prev++) {
			if (cxt_blks[prev] == blk) {
				dup = true;
				break;
			}
		}
		if (dup)
			continue;

		for (page = 0; page < geom->pages_per_block; page += 8) {
			bool slot_blank = false;

			for (copy = 0; copy < 8; copy++) {
				u32 row = blk * geom->pages_per_block +
					  page + copy;

				err = yaftl_read_phys(yaftl, pce, row,
						      yaftl->raw_buf,
						      yaftl->oob_buf);
				if (err == -ENODATA) {
					if (copy == 0)
						slot_blank = true;
					break;
				}
				if (err == -EBADMSG)
					continue;
				if (err)
					goto out;
				err = yaftl_decrypt(yaftl, yaftl->sys_req, row,
						    yaftl->raw_buf,
						    yaftl->plain_buf);
				if (err)
					goto out;
				if (apple_vsvfl_load_remap(geom, yaftl->plain_buf,
							   scratch) ||
				    apple_vsvfl_parse_context(geom,
							      yaftl->plain_buf,
							      &sum))
					continue;
				if (!found || sum.usn_inc > best->usn_inc) {
					yaftl->remap[pce] = *scratch;
					*best = sum;
					found = true;
				}
				break;
			}
			if (slot_blank)
				break;
		}
	}
	err = found ? 0 : -ENODEV;
out:
	kfree(scratch);
	return err;
}

static int yaftl_find_cx01(struct apple_yaftl *yaftl, u32 cb, u32 *vpn_out,
			   u32 *usn_out)
{
	struct apple_yaftl_spare spare;
	u32 base = cb * APPLE_YAFTL_SUBLK_PAGES;
	u32 lo = 0, hi = APPLE_YAFTL_SUBLK_PAGES - 1;
	u32 off, row;
	bool found = false, base_bad = false;
	int err;

	err = yaftl_read_vpn(yaftl, base, &row);
	if (err == -ENODATA)
		return -ENOENT;
	if (err && err != -EBADMSG)
		return err;
	if (err == -EBADMSG) {
		base_bad = true;
	} else {
		err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
				    yaftl->plain_buf);
		if (err)
			return err;
		if (memcmp(yaftl->plain_buf, "CX01", 4))
			return -ENOENT;
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		if (spare.type & APPLE_YAFTL_PAGETYPE_CXT) {
			*vpn_out = base;
			*usn_out = spare.usn;
			found = true;
		}
	}

	while (lo < hi) {
		u32 mid = (lo + hi + 1) / 2;

		err = yaftl_read_vpn(yaftl, base + mid, NULL);
		if (err == -ENODATA)
			hi = mid - 1;
		else if (!err || err == -EBADMSG)
			lo = mid;
		else
			return err;
	}

	/*
	 * Walk backward across the entire programmed prefix [0..lo] so any
	 * accepted toc_ppb layout (up to 505, spanning > 64 pages) is found
	 * without falling back to an older CX01 at offset 0.
	 */
	for (off = lo + 1; off-- > 0;) {
		err = yaftl_read_vpn(yaftl, base + off, &row);
		if (yaftl_soft_error(err))
			continue;
		if (err)
			return err;
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
				    yaftl->plain_buf);
		if (err)
			return err;
		if (!memcmp(yaftl->plain_buf, "CX01", 4) &&
		    (spare.type & APPLE_YAFTL_PAGETYPE_CXT)) {
			*vpn_out = base + off;
			*usn_out = spare.usn;
			found = true;
			break;
		}
	}
	if (found)
		return 0;
	return base_bad ? -EBADMSG : -ENOENT;
}

static int yaftl_load_cx01(struct apple_yaftl *yaftl)
{
	u32 i, best_vpn = 0, best_usn = 0, toc_ppb, toc_vpn, cxt_off, row;
	u32 *baseline = yaftl->toc_spill;
	bool found = false;
	int err;

	for (i = 0; i < 3; i++) {
		u32 cb = yaftl->control_blks[i], vpn, usn;

		if (cb >= yaftl->usable_blks)
			continue;
		err = yaftl_find_cx01(yaftl, cb, &vpn, &usn);
		if (err == -ENOENT)
			continue;
		if (err)
			return err;
		if (!found || usn > best_usn) {
			best_vpn = vpn;
			best_usn = usn;
			found = true;
		}
	}
	if (!found)
		return -ENODEV;

	err = yaftl_read_vpn(yaftl, best_vpn, &row);
	if (err)
		return err == -ENODATA ? -EIO : err;
	err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
			    yaftl->plain_buf);
	if (err)
		return err;
	yaftl->toc_arr_len = get_unaligned_le16(yaftl->plain_buf + 0x5c);
	toc_ppb = get_unaligned_le16(yaftl->plain_buf + 0x5e);
	cxt_off = best_vpn % APPLE_YAFTL_SUBLK_PAGES;
	if (!yaftl->toc_arr_len || yaftl->toc_arr_len > APPLE_YAFTL_TOC_ENTRIES ||
	    !toc_ppb || toc_ppb > (APPLE_YAFTL_SUBLK_PAGES - 4U) / 2U ||
	    cxt_off + 2U * toc_ppb + 3U >= APPLE_YAFTL_SUBLK_PAGES ||
	    best_vpn + 2U * toc_ppb + 3U >= yaftl->max_vpn ||
	    yaftl->usable_blks > YAFTL_MAX_BLKS)
		return -EBADMSG;
	yaftl->cxt_vpn = best_vpn;
	yaftl->cxt_usn = best_usn;
	yaftl->toc_ppb = toc_ppb;

	toc_vpn = best_vpn + 2 * toc_ppb + 2;
	err = yaftl_read_vpn(yaftl, toc_vpn, &row);
	if (err)
		return yaftl_soft_error(err) ? -EIO : err;
	err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
			    yaftl->plain_buf);
	if (err)
		return err;
	for (i = 0; i < yaftl->toc_arr_len; i++) {
		u32 vpn = get_unaligned_le32(yaftl->plain_buf + i * 4);

		baseline[i] = vpn != APPLE_YAFTL_UNMAPPED && vpn >= yaftl->max_vpn ?
			      APPLE_YAFTL_UNMAPPED : vpn;
	}
	err = apple_yaftl_replay_init(&yaftl->replay, yaftl->slots,
				      yaftl->toc_arr_len, baseline,
				      yaftl->cxt_usn, yaftl->max_vpn);
	memset(baseline, 0, yaftl->toc_arr_len * sizeof(*baseline));
	yaftl->toc_spill_valid = false;
	if (err)
		return err;
	for (i = 0; i < yaftl->toc_arr_len; i++) {
		u32 vpn = get_unaligned_le32(yaftl->plain_buf + i * 4);

		if (vpn == APPLE_YAFTL_UNMAPPED || vpn < yaftl->max_vpn)
			continue;
		err = apple_yaftl_replay_poison(&yaftl->replay, i);
		if (err)
			return err;
	}

	err = yaftl_read_vpn(yaftl, toc_vpn + 1, &row);
	if (err)
		return yaftl_soft_error(err) ? -EIO : err;
	err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
			    yaftl->plain_buf);
	if (err)
		return err;
	memcpy(yaftl->blk_status, yaftl->plain_buf, yaftl->usable_blks);
	yaftl->index_count = 0;
	for (i = 0; i < yaftl->usable_blks; i++) {
		u8 status = yaftl->plain_buf[i];

		if (status != APPLE_YAFTL_BLK_I_GC &&
		    status != APPLE_YAFTL_BLK_I_ALLOCATED &&
		    status != APPLE_YAFTL_BLK_I_CURRENT)
			continue;
		if (yaftl->index_count == YAFTL_MAX_INDEX_BLKS)
			return -E2BIG;
		yaftl->index_blks[yaftl->index_count++] = i;
	}
	return 0;
}

static bool yaftl_index_listed(const struct apple_yaftl *yaftl, u32 vblk)
{
	u32 i;

	for (i = 0; i < yaftl->index_count; i++)
		if (yaftl->index_blks[i] == vblk)
			return true;
	return false;
}

/*
 * Row-0 superblock classification for unlisted blocks (OpeniBoot YAFTL_Restore).
 *
 * MLC NAND requires sequential page programming within each erase block (page
 * 0 before page 1), and YAFTL allocates homogeneous superblocks starting at
 * row 0 (offsets 0..banks - 1, one page per bank). We always probe every bank
 * of row 0 before concluding a block is
 * genuinely free (-ENODATA), even when CX01 recorded it as BLK_FREE.
 *
 * If any bank in row 0 is uncorrectable (-EBADMSG) and no readable page proves
 * the superblock's type, fail closed (-EBADMSG) rather than skipping a
 * potentially unlisted index superblock.
 */
static int yaftl_probe_sublk(struct apple_yaftl *yaftl, u32 vblk)
{
	u32 base = vblk * APPLE_YAFTL_SUBLK_PAGES, off;
	bool saw_bad = false;
	int err;

	for (off = 0; off < APPLE_YAFTL_SUBLK_PAGES - yaftl->toc_ppb; off++) {
		err = yaftl_read_vpn(yaftl, base + off, NULL);
		if (!err)
			return 0;
		if (err == -EBADMSG) {
			saw_bad = true;
			continue;
		}
		if (err == -ENODATA && off + 1 >= yaftl->geom.banks)
			return saw_bad ? -EBADMSG : -ENODATA;
		if (err != -ENODATA)
			return err;
	}
	return saw_bad ? -EBADMSG : -ENODATA;
}

static int yaftl_restore(struct apple_yaftl *yaftl)
{
	struct apple_yaftl_spare spare;
	u32 vblk, i, off;
	int err;

	for (vblk = 0; vblk < yaftl->usable_blks; vblk++) {
		cond_resched();
		if (yaftl_index_listed(yaftl, vblk))
			continue;
		err = yaftl_probe_sublk(yaftl, vblk);
		if (err == -ENODATA)
			continue;
		/*
		 * After an invalidated context a superblock can begin with a
		 * page whose program was cut off or failed, iOS's or the
		 * writer's: iOS's restore takes such a superblock as free.
		 */
		if (err == -EBADMSG && yaftl->ctl.known && yaftl->ctl.marked)
			continue;
		if (err)
			return err;
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		if (!(spare.type & APPLE_YAFTL_PAGETYPE_INDEX))
			continue;
		if (yaftl->index_count == YAFTL_MAX_INDEX_BLKS)
			return -E2BIG;
		yaftl->index_blks[yaftl->index_count++] = vblk;
	}

	for (i = 0; i < yaftl->index_count; i++) {
		u32 base = yaftl->index_blks[i] * APPLE_YAFTL_SUBLK_PAGES;

		for (off = 0; off < APPLE_YAFTL_SUBLK_PAGES - yaftl->toc_ppb; off++) {
			err = yaftl_read_vpn(yaftl, base + off, NULL);
			if (err == -ENODATA)
				continue;
			/*
			 * Fail closed on uncorrectable index-superblock pages:
			 * skipping -EBADMSG could drop a newer TOC update and
			 * silently serve stale or zero-filled logical data.
			 */
			if (err)
				return err;
			apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
			if (spare.type != APPLE_YAFTL_PAGETYPE_INDEX)
				continue;
			err = apple_yaftl_replay_select(&yaftl->replay,
							base + off, &spare);
			if (err < 0)
				return err;
		}
	}
	return 0;
}

static int yaftl_get_toc(struct apple_yaftl *yaftl, u32 toc_page,
			 const u32 **entries)
{
	struct apple_yaftl_spare spare;
	u32 vpn, row, i, *slot;
	int err;

	if (toc_page >= yaftl->toc_arr_len || toc_page >= YAFTL_MAX_TOC)
		return -EIO;
	if (yaftl->toc_pages[toc_page]) {
		*entries = yaftl->toc_pages[toc_page];
		return 0;
	}
	if (yaftl->toc_spill_valid && yaftl->toc_spill_page == toc_page) {
		*entries = yaftl->toc_spill;
		return 0;
	}

	err = apple_yaftl_replay_lookup(&yaftl->replay, toc_page, &vpn);
	if (err == -ENODATA) {
		*entries = NULL;
		return 0;
	}
	if (err)
		return -EIO;
	err = yaftl_read_vpn(yaftl, vpn, &row);
	if (err)
		return yaftl_soft_error(err) ? -EIO : err;
	apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
	if (spare.type != APPLE_YAFTL_PAGETYPE_INDEX || spare.lpn != toc_page)
		return -EIO;
	err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
			    yaftl->plain_buf);
	if (err)
		return err;

	slot = NULL;
	if (yaftl->toc_resident < YAFTL_TOC_RESIDENT_CAP)
		slot = kmalloc(APPLE_YAFTL_TOC_ENTRIES * sizeof(u32),
			       GFP_NOIO | __GFP_NOWARN);
	if (!slot) {
		yaftl->toc_spill_valid = false;
		slot = yaftl->toc_spill;
	}
	for (i = 0; i < APPLE_YAFTL_TOC_ENTRIES; i++)
		slot[i] = get_unaligned_le32(yaftl->plain_buf + i * 4);
	if (slot == yaftl->toc_spill) {
		yaftl->toc_spill_page = toc_page;
		yaftl->toc_spill_valid = true;
	} else {
		yaftl->toc_pages[toc_page] = slot;
		yaftl->toc_resident++;
	}
	*entries = slot;
	return 0;
}

/*
 * Where an LPN's current page is: the overlay, else iOS's index pages, which
 * count only while iOS's context is valid.
 */
static int yaftl_map_lookup(struct apple_yaftl *yaftl, u32 lpn, u32 *vpn)
{
	u32 toc_page = lpn / APPLE_YAFTL_TOC_ENTRIES;
	const u32 *entries;
	int err;

	if (toc_page >= yaftl->toc_arr_len || toc_page >= YAFTL_MAX_TOC)
		return -EIO;
	if (yaftl->ovl[toc_page]) {
		*vpn = yaftl->ovl[toc_page][lpn % APPLE_YAFTL_TOC_ENTRIES];
		if (*vpn != APPLE_YAFTL_UNMAPPED)
			return 0;
	}
	/* Restored from the data superblocks: they hold no page of it. */
	if (yaftl->restored) {
		*vpn = APPLE_YAFTL_UNMAPPED;
		return 0;
	}
	err = yaftl_get_toc(yaftl, toc_page, &entries);
	if (err)
		return err;
	*vpn = entries ? entries[lpn % APPLE_YAFTL_TOC_ENTRIES] :
			 APPLE_YAFTL_UNMAPPED;
	return 0;
}

static int yaftl_ovl_leaf(struct apple_yaftl *yaftl, u32 lpn)
{
	u32 toc_page = lpn / APPLE_YAFTL_TOC_ENTRIES;

	if (toc_page >= yaftl->toc_arr_len || toc_page >= YAFTL_MAX_TOC)
		return -EINVAL;
	if (yaftl->ovl[toc_page])
		return 0;
	yaftl->ovl[toc_page] = kvmalloc_array(APPLE_YAFTL_TOC_ENTRIES,
					      sizeof(u32), GFP_NOIO);
	if (!yaftl->ovl[toc_page])
		return -ENOMEM;
	memset(yaftl->ovl[toc_page], 0xff,
	       APPLE_YAFTL_TOC_ENTRIES * sizeof(u32));
	return 0;
}

static int yaftl_ovl_set(struct apple_yaftl *yaftl, u32 lpn, u32 vpn)
{
	int err = yaftl_ovl_leaf(yaftl, lpn);

	if (!err)
		yaftl->ovl[lpn / APPLE_YAFTL_TOC_ENTRIES]
			  [lpn % APPLE_YAFTL_TOC_ENTRIES] = vpn;
	return err;
}

static bool yaftl_spare_lbn_ok(const u8 oob[APPLE_YAFTL_META_BYTES], u32 lpn)
{
	struct apple_yaftl_spare spare;

	apple_yaftl_decode_spare(oob, &spare);
	return (spare.type & (APPLE_YAFTL_PAGETYPE_LBN |
			      APPLE_YAFTL_PAGETYPE_INDEX)) ==
	       APPLE_YAFTL_PAGETYPE_LBN && spare.lpn == lpn;
}

static struct yaftl_cache_slot *yaftl_cache_find(struct apple_yaftl *yaftl,
						 u32 lpn)
{
	unsigned int i;

	for (i = 0; i < YAFTL_PREFETCH_SLOTS; i++) {
		if (yaftl->cache[i].valid && yaftl->cache[i].lpn == lpn)
			return &yaftl->cache[i];
	}
	return NULL;
}

static struct yaftl_cache_slot *yaftl_cache_alloc(struct apple_yaftl *yaftl)
{
	struct yaftl_cache_slot *slot = &yaftl->cache[yaftl->cache_next];

	yaftl->cache_next = (yaftl->cache_next + 1) % YAFTL_PREFETCH_SLOTS;
	slot->valid = false;
	return slot;
}

static int yaftl_read_lpn(struct apple_yaftl *yaftl, u32 lpn,
			  struct yaftl_cache_slot **out)
{
	struct yaftl_cache_slot *slot;
	u32 vpn;
	int err;

	slot = yaftl_cache_find(yaftl, lpn);
	if (slot) {
		*out = slot;
		return 0;
	}
	if ((yaftl->media_lpns && lpn >= yaftl->media_lpns) ||
	    lpn / APPLE_YAFTL_TOC_ENTRIES >= yaftl->toc_arr_len)
		return -EIO;

	err = yaftl_map_lookup(yaftl, lpn, &vpn);
	if (err)
		return err;
	slot = yaftl_cache_alloc(yaftl);
	if (vpn == APPLE_YAFTL_UNMAPPED) {
		memset(slot->data, 0, APPLE_YAFTL_PAGE_BYTES);
	} else {
		err = yaftl_read_vpn(yaftl, vpn, NULL);
		if (err)
			return yaftl_soft_error(err) || err == -ERANGE ?
			       -EIO : err;
		if (!yaftl_spare_lbn_ok(yaftl->oob_buf, lpn))
			return -EIO;
		err = yaftl_decrypt(yaftl, yaftl->usr_req, lpn, yaftl->raw_buf,
				    slot->data);
		if (err)
			return err;
	}
	slot->lpn = lpn;
	slot->valid = true;
	*out = slot;
	return 0;
}

/*
 * Verify primary (LPN 0) and backup (first 4 KiB of the last 8 KiB page of
 * chunk 0) LwVM headers using the shared apple-sftl-lwvm validator. Proves
 * usr_key decrypts valid media and establishes exact capacity before export.
 */
static int yaftl_verify_lwvm(struct apple_yaftl *yaftl)
{
	u64 cap = (u64)yaftl->toc_arr_len * APPLE_YAFTL_TOC_ENTRIES *
		  APPLE_YAFTL_PAGE_BYTES;
	struct yaftl_cache_slot *slot;
	u8 *primary;
	u64 media, backup_lpn;
	u32 count, i;
	unsigned int shift;
	int err;

	primary = kmalloc(APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	if (!primary)
		return -ENOMEM;

	err = yaftl_read_lpn(yaftl, 0, &slot);
	if (err)
		goto out;
	memcpy(primary, slot->data, APPLE_SFTL_LWVM_HEADER_BYTES);
	media = get_unaligned_le64(primary + 0x20);
	if (!media || media > cap || (media & (APPLE_YAFTL_PAGE_BYTES - 1))) {
		err = -EBADMSG;
		goto out;
	}
	if (!apple_sftl_lwvm_header_sound(primary, media)) {
		err = -EBADMSG;
		goto out;
	}
	count = get_unaligned_le32(primary + 0x28);
	for (i = 0; i < count; i++) {
		const u8 *desc = primary + 0x200 + i * 0x80;
		u64 begin = get_unaligned_le64(desc + 32);
		u64 end = get_unaligned_le64(desc + 40);

		if (begin >= end || end > media) {
			err = -EBADMSG;
			goto out;
		}
	}
	shift = apple_sftl_lwvm_chunk_shift(media);
	if (shift <= APPLE_YAFTL_PAGE_SHIFT) {
		err = -EBADMSG;
		goto out;
	}
	backup_lpn = (1ULL << (shift - APPLE_YAFTL_PAGE_SHIFT)) - 1;
	if (backup_lpn >= (media >> APPLE_YAFTL_PAGE_SHIFT)) {
		err = -EBADMSG;
		goto out;
	}
	err = yaftl_read_lpn(yaftl, (u32)backup_lpn, &slot);
	if (err)
		goto out;
	if (!apple_sftl_lwvm_header_sound(slot->data, media) ||
	    memcmp(primary, slot->data, APPLE_SFTL_LWVM_HEADER_BYTES)) {
		err = -EBADMSG;
		goto out;
	}

	yaftl->media_bytes = media;
	yaftl->backup_lpn = backup_lpn;
	yaftl->media_lpns = media >> APPLE_YAFTL_PAGE_SHIFT;
	yaftl->disk_4k_pages = media >> 12;
	err = 0;
out:
	kfree_sensitive(primary);
	return err;
}

static int yaftl_init_crypto(struct apple_yaftl *yaftl,
			     const u8 keys[APPLE_YAFTL_WHITEN_BYTES])
{
	int err;

	yaftl->aes_buf = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	if (!yaftl->aes_buf)
		return -ENOMEM;
	yaftl->sys_tfm = crypto_alloc_skcipher("cbc(aes)", 0, 0);
	if (IS_ERR(yaftl->sys_tfm)) {
		err = PTR_ERR(yaftl->sys_tfm);
		yaftl->sys_tfm = NULL;
		return err;
	}
	yaftl->usr_tfm = crypto_alloc_skcipher("cbc(aes)", 0, 0);
	if (IS_ERR(yaftl->usr_tfm)) {
		err = PTR_ERR(yaftl->usr_tfm);
		yaftl->usr_tfm = NULL;
		return err;
	}
	yaftl->sys_req = skcipher_request_alloc(yaftl->sys_tfm, GFP_KERNEL);
	yaftl->usr_req = skcipher_request_alloc(yaftl->usr_tfm, GFP_KERNEL);
	if (!yaftl->sys_req || !yaftl->usr_req)
		return -ENOMEM;
	err = crypto_skcipher_setkey(yaftl->sys_tfm, keys, 16);
	if (err)
		return err;
	err = crypto_skcipher_setkey(yaftl->usr_tfm, keys + 16, 16);
	if (err)
		return err;
	if (yaftl->ppn->dev) {
		const char *drv = crypto_tfm_alg_driver_name(
					crypto_skcipher_tfm(yaftl->usr_tfm));

		dev_info(yaftl->ppn->dev, "YAFTL cbc(aes) backend: %s\n",
			 drv ? drv : "unknown");
	}
	return 0;
}

static bool yaftl_is_control(const struct apple_yaftl *yaftl, u32 sb)
{
	unsigned int ce, i;

	for (ce = 0; ce < yaftl->geom.ces; ce++)
		for (i = 0; i < 3; i++)
			if (yaftl->ce_control_blks[ce][i] == sb)
				return true;
	return false;
}

/*
 * iOS's newest saved context and whether it is still valid
 * (k93-nand-write.md 6, k93yaftl.c ctl_find()). Contexts sit in slots of
 * 11 pages from page 0 of a control superblock: 10 pages with the context's
 * usn and one that stays erased while the context is valid. iOS's mount
 * takes the first slot whose last page reads erased; before its first
 * program after a mount it programs that page, a copy of the context's
 * page 2 with the next usn, and then restores from the data superblocks at
 * its next boot. Anything that is not exactly this layout leaves the
 * context unknown: then nothing newer than the index pages is read and
 * nothing is written.
 */
static int yaftl_ctl_find(struct apple_yaftl *yaftl)
{
	struct yaftl_ctl *c = &yaftl->ctl;
	struct apple_yaftl_spare spare;
	u32 cb = yaftl->cxt_vpn / APPLE_YAFTL_SUBLK_PAGES;
	u32 base = cb * APPLE_YAFTL_SUBLK_PAGES;
	u32 set_off = yaftl->cxt_vpn % APPLE_YAFTL_SUBLK_PAGES;
	u32 usn, pages, after, row, k;
	unsigned int ce, i;
	int err;

	c->known = false;
	if (yaftl->toc_ppb != 1)
		return -EOPNOTSUPP;

	err = yaftl_read_vpn(yaftl, yaftl->cxt_vpn, &row);
	if (err)
		return yaftl_soft_error(err) ? -EOPNOTSUPP : err;
	apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
	err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
			    yaftl->plain_buf);
	if (err)
		return err;
	usn = get_unaligned_le32(yaftl->plain_buf + 0x10);
	pages = get_unaligned_le32(yaftl->plain_buf + 0x2c);
	if (memcmp(yaftl->plain_buf, "CX01", 4) ||
	    spare.type != APPLE_YAFTL_PAGETYPE_CXT || spare.usn != usn ||
	    usn != yaftl->cxt_usn || usn >= APPLE_YAFTL_USN_GUARD ||
	    pages != APPLE_YAFTL_CXT_PAGES ||
	    set_off % APPLE_YAFTL_CXT_SLOT_PAGES)
		return -EOPNOTSUPP;

	/*
	 * It has to be the context iOS takes: no list of any CE holds a newer
	 * one, and each list's control superblock with the highest usn in its
	 * first page is this one.
	 */
	for (ce = 0; ce < yaftl->geom.ces; ce++) {
		u32 best = APPLE_YAFTL_UNMAPPED, best_usn = 0;

		for (i = 0; i < 3; i++) {
			u32 sb = yaftl->ce_control_blks[ce][i], vpn, other;

			if (sb >= yaftl->usable_blks)
				continue;
			if (sb != cb) {
				err = yaftl_find_cx01(yaftl, sb, &vpn, &other);
				if (!err && other >= usn)
					return -EOPNOTSUPP;
				if (err && err != -ENOENT)
					return yaftl_soft_error(err) ?
					       -EOPNOTSUPP : err;
			}
			err = yaftl_read_vpn(yaftl, sb * APPLE_YAFTL_SUBLK_PAGES,
					     NULL);
			if (yaftl_soft_error(err))
				continue;
			if (err)
				return err;
			apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
			if (spare.usn != APPLE_YAFTL_UNMAPPED &&
			    (best == APPLE_YAFTL_UNMAPPED ||
			     spare.usn > best_usn)) {
				best = sb;
				best_usn = spare.usn;
			}
		}
		if (best != cb)
			return -EOPNOTSUPP;
	}

	/* The context is whole. */
	for (k = 0; k < APPLE_YAFTL_CXT_PAGES; k++) {
		err = yaftl_read_vpn(yaftl, yaftl->cxt_vpn + k, NULL);
		if (err)
			return yaftl_soft_error(err) ? -EOPNOTSUPP : err;
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		if (spare.type != APPLE_YAFTL_PAGETYPE_CXT || spare.usn != usn)
			return -EOPNOTSUPP;
	}
	/* Every slot before it is invalidated: iOS would take the first. */
	for (k = 0; k < set_off; k += APPLE_YAFTL_CXT_SLOT_PAGES) {
		err = yaftl_read_vpn(yaftl, base + k + APPLE_YAFTL_CXT_PAGES,
				     NULL);
		if (err == -ENODATA)
			return -EOPNOTSUPP;
		if (err && err != -EBADMSG)
			return err;
	}

	after = set_off + APPLE_YAFTL_CXT_PAGES;
	err = yaftl_read_vpn(yaftl, base + after, NULL);
	if (err == -ENODATA) {
		c->marked = false;
		c->clean = true;
		c->next = after;
	} else if (!err) {
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		if (spare.type != APPLE_YAFTL_PAGETYPE_CXT ||
		    spare.usn != usn + 1)
			return -EOPNOTSUPP;
		c->marked = true;
		c->next = after + 1;
		c->clean = true;
		if (c->next < APPLE_YAFTL_SUBLK_PAGES) {
			err = yaftl_read_vpn(yaftl, base + c->next, NULL);
			if (err && err != -ENODATA && err != -EBADMSG)
				return err;
			c->clean = err == -ENODATA;
		}
	} else {
		return err == -EBADMSG ? -EOPNOTSUPP : err;
	}
	c->sb = cb;
	c->set_off = set_off;
	c->usn = usn;
	c->known = true;
	return 0;
}

/*
 * Every superblock by its first readable page, as iOS's restore classifies
 * them (k93yaftl.c yw_init()): erased is free, whatever follows; a user
 * page makes it a data superblock. @first_usn takes each data superblock's
 * usn of that page.
 */
static int yaftl_scan_sublks(struct apple_yaftl *yaftl, u32 *first_usn)
{
	struct apple_yaftl_spare spare;
	u32 sb, off, newest_data = 0, newest_index = 0;
	int err;

	yaftl->scan_free = 0;
	yaftl->scan_max_usn = yaftl->ctl.usn + 1;
	yaftl->scan_newest_data = APPLE_YAFTL_UNMAPPED;
	yaftl->scan_newest_index = APPLE_YAFTL_UNMAPPED;
	for (sb = 0; sb < yaftl->usable_blks; sb++) {
		bool control = yaftl_is_control(yaftl, sb);

		cond_resched();
		yaftl->sb_kind[sb] = YAFTL_SB_OTHER;
		err = -EBADMSG;
		for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++) {
			err = yaftl_read_vpn(yaftl,
					     sb * APPLE_YAFTL_SUBLK_PAGES + off,
					     NULL);
			if (err != -EBADMSG)
				break;
		}
		if (err == -ENODATA) {
			yaftl->sb_kind[sb] = YAFTL_SB_FREE;
			if (!control)
				yaftl->scan_free++;
			continue;
		}
		if (err == -EBADMSG)
			continue;
		if (err)
			return err;
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		if (control)
			continue;
		if (spare.usn != APPLE_YAFTL_UNMAPPED &&
		    spare.usn > yaftl->scan_max_usn)
			yaftl->scan_max_usn = spare.usn;
		if (spare.type == APPLE_YAFTL_PAGETYPE_LBN) {
			yaftl->sb_kind[sb] = YAFTL_SB_DATA;
			first_usn[sb] = spare.usn;
			if (yaftl->scan_newest_data == APPLE_YAFTL_UNMAPPED ||
			    spare.usn > newest_data) {
				yaftl->scan_newest_data = sb;
				newest_data = spare.usn;
			}
		} else if (spare.type == APPLE_YAFTL_PAGETYPE_INDEX) {
			if (yaftl->scan_newest_index == APPLE_YAFTL_UNMAPPED ||
			    spare.usn > newest_index) {
				yaftl->scan_newest_index = sb;
				newest_index = spare.usn;
			}
		}
	}
	return 0;
}

struct yaftl_newer {
	u32 sb;
	u32 usn;
};

static int yaftl_newer_cmp(const void *a, const void *b)
{
	const struct yaftl_newer *x = a, *y = b;

	if (x->usn != y->usn)
		return x->usn < y->usn ? -1 : 1;
	return x->sb < y->sb ? -1 : x->sb > y->sb;
}

/*
 * One data superblock's pages into the map: through its table of contents,
 * which is trusted as iOS's restore trusts it, or without one, the
 * superblock that was still being filled, page by page.
 */
static int yaftl_restore_sublk(struct apple_yaftl *yaftl, u32 sb)
{
	u32 base = sb * APPLE_YAFTL_SUBLK_PAGES;
	u32 limit = yaftl->toc_arr_len * APPLE_YAFTL_TOC_ENTRIES;
	struct apple_yaftl_spare spare;
	u32 off, row, lpn;
	int err;

	err = yaftl_read_vpn(yaftl, base + APPLE_YAFTL_USER_PAGES, &row);
	if (err && !yaftl_soft_error(err))
		return err;
	if (!err)
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
	if (!err && spare.type == APPLE_YAFTL_PAGETYPE_BTOC) {
		err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
				    yaftl->plain_buf);
		if (err)
			return err;
		for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++) {
			lpn = get_unaligned_le32(yaftl->plain_buf + off * 4);
			if (lpn >= limit)
				continue;
			err = yaftl_ovl_set(yaftl, lpn, base + off);
			if (err)
				return err;
		}
		return 0;
	}
	for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++) {
		cond_resched();
		err = yaftl_read_vpn(yaftl, base + off, NULL);
		if (err && !yaftl_soft_error(err))
			return err;
		if (err)
			continue;
		apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
		if (spare.type != APPLE_YAFTL_PAGETYPE_LBN || spare.lpn >= limit)
			continue;
		err = yaftl_ovl_set(yaftl, spare.lpn, base + off);
		if (err)
			return err;
	}
	return 0;
}

/*
 * After a context that was invalidated, by iOS before a crash or by the
 * writer here, the index pages no longer tell where every page is. The map
 * is then built from the data superblocks alone, as iOS's restore builds it
 * (k93-nand-write.md 6) and as Project Cascadia's reader does for every
 * mount (k93iosnand.c build_map()): every data superblock, whatever its
 * age, and no index page. They walk the superblocks newest first by the
 * usn of their first page, later pages first, and keep the first copy of an
 * LPN they see; here it is oldest first and pages in order, so that the
 * same copy is the one that stays.
 */
static int yaftl_restore_map(struct apple_yaftl *yaftl, const u32 *first_usn)
{
	struct yaftl_newer *list;
	u32 sb, n = 0, i;
	int err = 0;

	list = kvmalloc_array(yaftl->usable_blks, sizeof(*list), GFP_KERNEL);
	if (!list)
		return -ENOMEM;
	for (sb = 0; sb < yaftl->usable_blks; sb++) {
		if (yaftl->sb_kind[sb] != YAFTL_SB_DATA)
			continue;
		list[n].sb = sb;
		list[n].usn = first_usn[sb];
		n++;
	}
	sort(list, n, sizeof(*list), yaftl_newer_cmp, NULL);
	for (i = 0; i < n && !err; i++) {
		cond_resched();
		err = yaftl_restore_sublk(yaftl, list[i].sb);
	}
	kvfree(list);
	if (!err)
		yaftl->restored = true;
	return err;
}

static bool yaftl_can_program(const struct apple_yaftl *yaftl)
{
	return yaftl->ppn->ops->program_page && yaftl->ppn->ops->erase_block;
}

/*
 * The map of an invalidated context, where iOS's context is in the known
 * layout; any other is read through the index pages alone, as before.
 */
static int yaftl_load_newer(struct apple_yaftl *yaftl)
{
	u32 *first_usn;
	int err;

	if (!yaftl->ctl.known ||
	    (!yaftl->ctl.marked && !yaftl_can_program(yaftl)))
		return 0;
	first_usn = kvcalloc(yaftl->usable_blks, sizeof(*first_usn), GFP_KERNEL);
	if (!first_usn)
		return -ENOMEM;
	err = yaftl_scan_sublks(yaftl, first_usn);
	if (!err && yaftl->ctl.marked)
		err = yaftl_restore_map(yaftl, first_usn);
	kvfree(first_usn);
	return err;
}

/*
 * The writer (Project Cascadia's k93yaftl.c: yw_init(), yw_mark(),
 * yw_open(), yw_put_enc(), yw_close() and its GC; k93-nand-write.md 6).
 *
 * iOS's restore after a crash classifies every superblock by its first
 * readable page, takes the data superblocks newest first by that page's
 * usn, each through its table of contents or page by page, and the first
 * copy of an LPN it sees wins. The writer makes iOS's next boot such a
 * restore and leaves it only what that restore reads right:
 *
 *  - the page after iOS's context is programmed first, as iOS invalidates
 *    its context itself, before any other program or erase;
 *  - only whole superblocks that are verifiably free are taken, each erased
 *    first, and never the last APPLE_YAFTL_FREE_KEEP of them;
 *  - user pages in page order with metadata {LPN, usn, 0, 0x10} and the
 *    user key with the LPN's IV; one superblock is open at a time and its
 *    usn is above every usn on the flash, so its pages are the newest;
 *  - the table of contents in the last page once the superblock is full;
 *  - a failed program gives the superblock up: no page lands past a hole;
 *  - nothing else: no index page, no context, no VSVFL context.
 */
static void yaftl_put_meta(u8 oob[APPLE_YAFTL_META_BYTES], u32 lpn, u32 usn,
			   u8 type)
{
	memset(oob, 0xff, APPLE_YAFTL_META_BYTES);
	put_unaligned_le32(lpn, oob);
	put_unaligned_le32(usn, oob + 4);
	oob[8] = 0;
	oob[9] = type;
}

/* Never a block of the partition slices or of a VSVFL context. */
static bool yaftl_pblock_writable(const struct apple_yaftl *yaftl, u32 pce,
				  u32 pblock)
{
	unsigned int i;

	if (pblock < YAFTL_FIRST_DATA_PBLOCK ||
	    pblock >= yaftl->geom.blocks_per_ce)
		return false;
	for (i = 0; i < 4; i++)
		if (yaftl->ce_vfl_cxt_blks[pce][i] == pblock)
			return false;
	return true;
}

static int yaftl_program_vpn(struct apple_yaftl *yaftl, u32 vpn, const u8 *data,
			     const u8 *oob, bool erased)
{
	const struct apple_ppn_ops *ops = yaftl->ppn->ops;
	u32 pce, row, block;
	int err;

	err = yaftl_vpn_to_phys(yaftl, vpn, &pce, &row);
	if (err)
		return err;
	block = row / yaftl->geom.pages_per_block;
	if (!yaftl_pblock_writable(yaftl, pce, block))
		return -EPERM;
	cond_resched();
	return (erased && ops->program_erased_page ? ops->program_erased_page :
		ops->program_page)(yaftl->ppn->priv, pce % APPLE_YAFTL_BUSES,
				   pce / APPLE_YAFTL_BUSES, block,
				   row % yaftl->geom.pages_per_block, data, oob);
}

/*
 * A superblock the writer may take: no control superblock, and the first
 * page of every bank's block reads erased (k93yaftl.c sb_free_ok()).
 */
static int yaftl_sublk_free(struct apple_yaftl *yaftl, u32 sb)
{
	u32 bank, pce, row;
	int err;

	if (!sb || sb >= yaftl->usable_blks || yaftl_is_control(yaftl, sb))
		return 0;
	for (bank = 0; bank < yaftl->geom.banks; bank++) {
		u32 vpn = sb * APPLE_YAFTL_SUBLK_PAGES + bank;

		err = yaftl_vpn_to_phys(yaftl, vpn, &pce, &row);
		if (err ||
		    !yaftl_pblock_writable(yaftl, pce,
					   row / yaftl->geom.pages_per_block))
			return 0;
		err = yaftl_read_vpn(yaftl, vpn, NULL);
		if (!err || err == -EBADMSG)
			return 0;
		if (err != -ENODATA)
			return err;
	}
	return 1;
}

/* Every bank's block erased, its first page reading erased afterwards. */
static int yaftl_erase_sublk(struct apple_yaftl *yaftl, u32 sb)
{
	u32 bank, pce, row, block;
	int err;

	for (bank = 0; bank < yaftl->geom.banks; bank++) {
		u32 vpn = sb * APPLE_YAFTL_SUBLK_PAGES + bank;

		err = yaftl_vpn_to_phys(yaftl, vpn, &pce, &row);
		if (err)
			return err;
		block = row / yaftl->geom.pages_per_block;
		if (!yaftl_pblock_writable(yaftl, pce, block))
			return -EPERM;
		cond_resched();
		err = yaftl->ppn->ops->erase_block(yaftl->ppn->priv,
						   pce % APPLE_YAFTL_BUSES,
						   pce / APPLE_YAFTL_BUSES,
						   block);
		if (err)
			return err;
		err = yaftl_read_vpn(yaftl, vpn, NULL);
		if (err != -ENODATA)
			return err ? err : -EIO;
	}
	return 0;
}

/*
 * iOS's context is invalidated before anything else is programmed or
 * erased (k93yaftl.c yw_mark()): the page after it takes a copy of the
 * context's page 2 with the next usn, as iOS writes it. A marker that
 * cannot be written ends the writing: what iOS would mount is not known.
 */
static int yaftl_mark(struct apple_yaftl *yaftl)
{
	struct yaftl_ctl *c = &yaftl->ctl;
	u32 base = c->sb * APPLE_YAFTL_SUBLK_PAGES;
	u8 oob[APPLE_YAFTL_META_BYTES];
	u32 row, pce;
	int err;

	if (c->marked)
		return 0;
	err = yaftl_read_vpn(yaftl, base + c->set_off + 2, &row);
	if (!err)
		err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
				    yaftl->plain_buf);
	if (!err)
		err = yaftl_vpn_to_phys(yaftl, base + c->next, &pce, &row);
	if (!err) {
		err = yaftl_read_vpn(yaftl, base + c->next, NULL);
		err = err == -ENODATA ? 0 : err ? err : -EEXIST;
	}
	if (!err)
		err = yaftl_crypt(yaftl, yaftl->sys_req, row, yaftl->plain_buf,
				  yaftl->w.enc, true);
	if (!err) {
		yaftl_put_meta(oob, 0, c->usn + 1, APPLE_YAFTL_PAGETYPE_CXT);
		err = yaftl_program_vpn(yaftl, base + c->next, yaftl->w.enc,
					oob, false);
	}
	if (err) {
		yaftl->w.able = false;
		if (yaftl->ppn->dev)
			dev_err(yaftl->ppn->dev,
				"YAFTL: iOS's context could not be invalidated (%d), read-only\n",
				err);
		return yaftl_soft_error(err) ? -EIO : err;
	}
	c->marked = true;
	c->next++;
	return 0;
}

static void yaftl_give_up(struct apple_yaftl *yaftl)
{
	struct yaftl_writer *w = &yaftl->w;

	w->state[w->sb] = YAFTL_SB_GIVEN_UP;
	set_bit(w->sb, w->given_up);
	w->open = false;
	w->failed++;
}

/* The next free superblock below the last one taken, round (yw_open()). */
static int yaftl_open_sublk(struct apple_yaftl *yaftl)
{
	struct yaftl_writer *w = &yaftl->w;
	u32 nsb = yaftl->usable_blks, sb = APPLE_YAFTL_UNMAPPED, k;
	int err;

	if (w->nfree <= APPLE_YAFTL_FREE_KEEP)
		return -ENOSPC;
	if (w->base >= APPLE_YAFTL_USN_GUARD - APPLE_YAFTL_USN_STEP)
		return -EROFS;
	for (k = 1; k < nsb && sb == APPLE_YAFTL_UNMAPPED; k++) {
		u32 s = (w->last_sb + nsb - k) % nsb;

		if (yaftl->sb_kind[s] != YAFTL_SB_FREE ||
		    test_bit(s, w->unusable))
			continue;
		err = yaftl_sublk_free(yaftl, s);
		if (err < 0)
			return err;
		if (err)
			sb = s;
	}
	if (sb == APPLE_YAFTL_UNMAPPED)
		return -ENOSPC;
	w->last_sb = sb;
	err = yaftl_mark(yaftl);
	if (err)
		return err;
	err = yaftl_erase_sublk(yaftl, sb);
	if (err) {
		/* Whatever it holds now, it is not taken again. */
		set_bit(sb, w->unusable);
		yaftl->sb_kind[sb] = YAFTL_SB_OTHER;
		w->nfree--;
		return yaftl_soft_error(err) ? -EIO : err;
	}
	w->sb = sb;
	w->usn = w->base;
	w->base += APPLE_YAFTL_USN_STEP;
	w->off = 0;
	w->open = true;
	w->nfree--;
	w->sublks++;
	yaftl->sb_kind[sb] = YAFTL_SB_DATA;
	w->state[sb] = YAFTL_SB_OPEN;
	w->valid[sb] = 0;
	clear_bit(sb, w->given_up);
	memset(w->toc, 0xff, sizeof(w->toc));
	return 0;
}

/*
 * The full superblock's table of contents: its LPNs in page order, FF to
 * the end of the page, the system key with the row's IV, metadata
 * {0, 0, 0, 0x08} (yw_close()). If it fails the pages stay mapped and
 * readable, and iOS's restore reads such a superblock page by page.
 */
static int yaftl_close_sublk(struct apple_yaftl *yaftl)
{
	struct yaftl_writer *w = &yaftl->w;
	u32 vpn = w->sb * APPLE_YAFTL_SUBLK_PAGES + APPLE_YAFTL_USER_PAGES;
	u8 oob[APPLE_YAFTL_META_BYTES];
	u32 pce, row, off;
	int err;

	memset(yaftl->plain_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++)
		put_unaligned_le32(w->toc[off], yaftl->plain_buf + off * 4);
	err = yaftl_vpn_to_phys(yaftl, vpn, &pce, &row);
	if (!err)
		err = yaftl_crypt(yaftl, yaftl->sys_req, row, yaftl->plain_buf,
				  w->enc, true);
	if (!err) {
		yaftl_put_meta(oob, 0, 0, APPLE_YAFTL_PAGETYPE_BTOC);
		err = yaftl_program_vpn(yaftl, vpn, w->enc, oob, true);
	}
	if (err) {
		yaftl_give_up(yaftl);
		return err;
	}
	w->state[w->sb] = YAFTL_SB_CLOSED;
	w->open = false;
	return 0;
}

static void yaftl_gc(struct apple_yaftl *yaftl);

/*
 * The next page of the open superblock for @lpn: @plain, encrypted here,
 * or @raw, a page as the flash holds it (the reclaim's copies: a user
 * page's encryption follows its LPN, not its place). The provider reads
 * every program back (yw_put_enc()).
 */
static int yaftl_put(struct apple_yaftl *yaftl, u32 lpn, const u8 *plain,
		     const u8 *raw)
{
	struct yaftl_writer *w = &yaftl->w;
	struct yaftl_cache_slot *slot;
	u8 oob[APPLE_YAFTL_META_BYTES];
	u32 vpn, old;
	int err;

	if (lpn >= yaftl->media_lpns)
		return -EINVAL;
	err = yaftl_ovl_leaf(yaftl, lpn);
	if (err)
		return err;
	if (!w->open) {
		if (!w->in_gc && w->nfree < APPLE_YAFTL_GC_LOW)
			yaftl_gc(yaftl);	/* may leave one open, with its copies */
		if (!w->able)
			return -EROFS;
		if (!w->open) {
			err = yaftl_open_sublk(yaftl);
			if (err)
				return err;
		}
	}
	err = yaftl_map_lookup(yaftl, lpn, &old);
	if (err)
		return err;
	vpn = w->sb * APPLE_YAFTL_SUBLK_PAGES + w->off;
	if (!raw) {
		err = yaftl_crypt(yaftl, yaftl->usr_req, lpn, plain, w->enc,
				  true);
		if (err)
			return err;
		raw = w->enc;
	}
	yaftl_put_meta(oob, lpn, w->usn, APPLE_YAFTL_PAGETYPE_LBN);
	err = yaftl_program_vpn(yaftl, vpn, raw, oob, true);
	if (err) {
		/*
		 * Never a page past a hole: iOS's restore takes the newest
		 * superblock only up to its first bad page. This one is given
		 * up and the next write opens another.
		 */
		yaftl_give_up(yaftl);
		return yaftl_soft_error(err) ? -EIO : err;
	}
	yaftl->ovl[lpn / APPLE_YAFTL_TOC_ENTRIES]
		  [lpn % APPLE_YAFTL_TOC_ENTRIES] = vpn;
	slot = yaftl_cache_find(yaftl, lpn);
	if (slot && plain)
		memcpy(slot->data, plain, APPLE_YAFTL_PAGE_BYTES);
	w->valid[w->sb]++;
	if (old != APPLE_YAFTL_UNMAPPED &&
	    old / APPLE_YAFTL_SUBLK_PAGES < yaftl->usable_blks &&
	    w->state[old / APPLE_YAFTL_SUBLK_PAGES] != YAFTL_SB_NOT &&
	    w->valid[old / APPLE_YAFTL_SUBLK_PAGES])
		w->valid[old / APPLE_YAFTL_SUBLK_PAGES]--;
	w->pages++;
	w->toc[w->off++] = lpn;
	if (w->off == APPLE_YAFTL_USER_PAGES)
		yaftl_close_sublk(yaftl);	/* a failed table is not this page's */
	return 0;
}

/*
 * Room within a session (k93yaftl.c's GC, k93-nand-write.md 6). iOS frees
 * space only when it runs, so until then every superblock the writer fills
 * stays used. Below APPLE_YAFTL_GC_LOW free superblocks, those whose every
 * page belongs to a partition the frontend's fence lets Linux write give
 * space back: the one with the fewest current pages first, those copied as
 * they are into the open superblock, then its blocks erased. The copies'
 * usn is newer, so iOS's restore takes them wherever a power cut stops
 * this: before the erase both copies exist and the newer wins, after it one
 * is left. A superblock holding any page that is not Linux's, the LwVM
 * header pages included, is never a candidate, and one whose current page
 * does not read back as listed is left alone.
 */
static bool yaftl_page_owned(const struct apple_yaftl *yaftl, u32 page)
{
	return yaftl->w.owned &&
	       apple_sftl_lwvm_lba_writable(yaftl->w.fence, page);
}

static bool yaftl_lpn_owned(const struct apple_yaftl *yaftl, u32 lpn)
{
	return lpn < yaftl->media_lpns && yaftl_page_owned(yaftl, 2 * lpn) &&
	       yaftl_page_owned(yaftl, 2 * lpn + 1);
}

/*
 * A superblock's LPNs in page order: its table of contents, or for one the
 * writer gave up, which has none, each page's own metadata.
 */
static int yaftl_gc_read_toc(struct apple_yaftl *yaftl, u32 sb, u32 *toc)
{
	u32 base = sb * APPLE_YAFTL_SUBLK_PAGES, off, row;
	struct apple_yaftl_spare spare;
	int err;

	if (test_bit(sb, yaftl->w.given_up)) {
		for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++) {
			err = yaftl_read_vpn(yaftl, base + off, NULL);
			if (err && !yaftl_soft_error(err))
				return err;
			if (!err)
				apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
			toc[off] = !err && spare.type == APPLE_YAFTL_PAGETYPE_LBN ?
				   spare.lpn : APPLE_YAFTL_UNMAPPED;
		}
		return 0;
	}
	err = yaftl_read_vpn(yaftl, base + APPLE_YAFTL_USER_PAGES, &row);
	if (err)
		return yaftl_soft_error(err) ? -ENOENT : err;
	apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
	if (spare.type != APPLE_YAFTL_PAGETYPE_BTOC)
		return -ENOENT;
	err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
			    yaftl->plain_buf);
	if (err)
		return err;
	for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++)
		toc[off] = get_unaligned_le32(yaftl->plain_buf + off * 4);
	return 0;
}

/* Whether every page @toc lists is Linux's; *@valid counts the current ones. */
static int yaftl_gc_owned(struct apple_yaftl *yaftl, u32 sb, const u32 *toc,
			  u32 *valid)
{
	u32 off, vpn, n = 0;
	int err;

	for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++) {
		if (toc[off] == APPLE_YAFTL_UNMAPPED)
			continue;
		if (!yaftl_lpn_owned(yaftl, toc[off]))
			return -EPERM;
		err = yaftl_map_lookup(yaftl, toc[off], &vpn);
		if (err)
			return err;
		n += vpn == sb * APPLE_YAFTL_SUBLK_PAGES + off;
	}
	*valid = n;
	return 0;
}

/* Which data superblocks hold only Linux's pages (k93yaftl.c gc_setup()). */
static void yaftl_gc_setup(struct apple_yaftl *yaftl)
{
	struct yaftl_writer *w = &yaftl->w;
	u32 sb, valid;

	for (sb = 0; sb < yaftl->usable_blks; sb++) {
		if (yaftl->sb_kind[sb] != YAFTL_SB_DATA ||
		    w->state[sb] != YAFTL_SB_NOT || yaftl_is_control(yaftl, sb))
			continue;
		cond_resched();
		if (yaftl_gc_read_toc(yaftl, sb, w->gc_toc) ||
		    yaftl_gc_owned(yaftl, sb, w->gc_toc, &valid))
			continue;
		w->state[sb] = test_bit(sb, w->given_up) ? YAFTL_SB_GIVEN_UP :
							   YAFTL_SB_CLOSED;
		w->valid[sb] = valid;
	}
	w->gc_stale = false;
}

/* The fewest current pages; none with three quarters or more (gc_pick()). */
static u32 yaftl_gc_pick(const struct apple_yaftl *yaftl)
{
	const struct yaftl_writer *w = &yaftl->w;
	u32 sb, best = APPLE_YAFTL_UNMAPPED;

	for (sb = 0; sb < yaftl->usable_blks; sb++)
		if ((w->state[sb] == YAFTL_SB_CLOSED ||
		     w->state[sb] == YAFTL_SB_GIVEN_UP) &&
		    w->valid[sb] < APPLE_YAFTL_USER_PAGES * 3 / 4 &&
		    (best == APPLE_YAFTL_UNMAPPED ||
		     w->valid[sb] < w->valid[best]))
			best = sb;
	return best;
}

static int yaftl_gc_one(struct apple_yaftl *yaftl, u32 victim)
{
	struct yaftl_writer *w = &yaftl->w;
	u32 base = victim * APPLE_YAFTL_SUBLK_PAGES, off, vpn, valid, pce, row;
	struct apple_yaftl_spare spare;
	int err;

	err = yaftl_gc_read_toc(yaftl, victim, w->gc_toc);
	if (!err)
		err = yaftl_gc_owned(yaftl, victim, w->gc_toc, &valid);
	if (err) {
		w->state[victim] = YAFTL_SB_NOT;
		return err;
	}
	for (off = 0; off < APPLE_YAFTL_USER_PAGES; off++) {
		u32 lpn = w->gc_toc[off];

		if (lpn == APPLE_YAFTL_UNMAPPED)
			continue;
		err = yaftl_map_lookup(yaftl, lpn, &vpn);
		if (!err && vpn != base + off)
			continue;
		if (!err)
			err = yaftl_vpn_to_phys(yaftl, base + off, &pce, &row);
		if (!err)
			err = yaftl_read_phys(yaftl, pce, row, w->gc_raw,
					      w->gc_oob);
		if (!err) {
			apple_yaftl_decode_spare(w->gc_oob, &spare);
			if (spare.type != APPLE_YAFTL_PAGETYPE_LBN ||
			    spare.lpn != lpn)
				err = -EBADMSG;
		}
		if (err) {
			/* Not as listed: left alone. */
			w->state[victim] = YAFTL_SB_NOT;
			return err;
		}
		err = yaftl_put(yaftl, lpn, NULL, w->gc_raw);
		if (err)
			return err;	/* the copy's place failed: again later */
		w->gc_moved++;
	}
	/* Nothing of it may be current any more: checked on the map itself. */
	err = yaftl_gc_owned(yaftl, victim, w->gc_toc, &valid);
	w->state[victim] = YAFTL_SB_NOT;
	w->valid[victim] = 0;
	if (err || valid)
		return err ? err : -EBUSY;
	yaftl->sb_kind[victim] = YAFTL_SB_OTHER;
	clear_bit(victim, w->given_up);
	err = yaftl_erase_sublk(yaftl, victim);
	if (err) {
		set_bit(victim, w->unusable);
		return err;
	}
	yaftl->sb_kind[victim] = YAFTL_SB_FREE;
	w->nfree++;
	w->gc_victims++;
	return 0;
}

/* Up to YAFTL_GC_VICTIMS, until 8 more than the low mark are free (yw_gc()). */
static void yaftl_gc(struct apple_yaftl *yaftl)
{
	struct yaftl_writer *w = &yaftl->w;
	unsigned int k;

	if (!w->owned)
		return;
	w->in_gc = true;
	/* Nothing is erased before iOS's context is invalidated. */
	if (!yaftl_mark(yaftl)) {
		if (w->gc_stale)
			yaftl_gc_setup(yaftl);
		for (k = 0; k < YAFTL_GC_VICTIMS && w->able &&
		     w->nfree < APPLE_YAFTL_GC_LOW + 8; k++) {
			u32 victim = yaftl_gc_pick(yaftl);

			/* No room for its copies: nothing more to gain now. */
			if (victim == APPLE_YAFTL_UNMAPPED ||
			    yaftl_gc_one(yaftl, victim) == -ENOSPC)
				break;
		}
	}
	w->in_gc = false;
}

/*
 * Whether the writer may start: the provider programs and erases, iOS's
 * context is in the known layout with nothing after it or its marker, and
 * the two keys encrypt iOS's own pages back to what the flash holds. The
 * first usn is above every usn the flash shows: every superblock's first
 * page, and every page of the newest data and index superblocks.
 */
static void yaftl_writer_init(struct apple_yaftl *yaftl)
{
	struct yaftl_writer *w = &yaftl->w;
	struct apple_yaftl_spare spare;
	u32 max_usn = yaftl->scan_max_usn, k, off, vpn, row;
	const char *why = NULL;
	int err;

	if (!yaftl_can_program(yaftl))
		return;
	if (!yaftl->ctl.known || !yaftl->ctl.clean) {
		why = "iOS's saved context is not in the known layout";
		goto out;
	}
	w->plain = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	w->enc = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	w->gc_raw = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	w->fence = kzalloc_obj(*w->fence);
	if (!w->plain || !w->enc || !w->gc_raw || !w->fence) {
		why = "no memory";
		goto out;
	}
	for (k = 0; k < 2; k++) {
		u32 sb = k ? yaftl->scan_newest_index : yaftl->scan_newest_data;

		for (off = 0; sb != APPLE_YAFTL_UNMAPPED &&
		     off < APPLE_YAFTL_SUBLK_PAGES; off++) {
			err = yaftl_read_vpn(yaftl,
					     sb * APPLE_YAFTL_SUBLK_PAGES + off,
					     NULL);
			if (err && !yaftl_soft_error(err)) {
				why = "a superblock does not read";
				goto out;
			}
			if (err)
				continue;
			apple_yaftl_decode_spare(yaftl->oob_buf, &spare);
			if (spare.usn != APPLE_YAFTL_UNMAPPED &&
			    spare.usn > max_usn)
				max_usn = spare.usn;
		}
	}
	if (max_usn >= APPLE_YAFTL_USN_GUARD - 2 * APPLE_YAFTL_USN_STEP) {
		why = "the sequence numbers are used up";
		goto out;
	}

	/* The encoder, on iOS's own pages: the context's page 2 and LPN 0. */
	err = yaftl_read_vpn(yaftl, yaftl->cxt_vpn + 2, &row);
	if (!err)
		err = yaftl_decrypt(yaftl, yaftl->sys_req, row, yaftl->raw_buf,
				    yaftl->plain_buf);
	if (!err)
		err = yaftl_crypt(yaftl, yaftl->sys_req, row, yaftl->plain_buf,
				  w->enc, true);
	if (!err && memcmp(w->enc, yaftl->raw_buf, APPLE_YAFTL_PAGE_BYTES))
		err = -EBADMSG;
	if (!err)
		err = yaftl_map_lookup(yaftl, 0, &vpn);
	if (!err && vpn == APPLE_YAFTL_UNMAPPED)
		err = -ENODATA;
	if (!err)
		err = yaftl_read_vpn(yaftl, vpn, NULL);
	if (!err)
		err = yaftl_decrypt(yaftl, yaftl->usr_req, 0, yaftl->raw_buf,
				    yaftl->plain_buf);
	if (!err)
		err = yaftl_crypt(yaftl, yaftl->usr_req, 0, yaftl->plain_buf,
				  w->enc, true);
	if (!err && memcmp(w->enc, yaftl->raw_buf, APPLE_YAFTL_PAGE_BYTES))
		err = -EBADMSG;
	if (err) {
		why = "iOS's own pages do not encrypt back to what the flash holds";
		goto out;
	}

	w->base = max_usn + APPLE_YAFTL_USN_STEP;
	w->nfree = yaftl->scan_free;
	w->last_sb = yaftl->usable_blks;
	w->sb = APPLE_YAFTL_UNMAPPED;
	w->gc_stale = true;
	w->able = true;
out:
	if (!yaftl->ppn->dev)
		return;
	if (why)
		dev_warn(yaftl->ppn->dev, "YAFTL: %s, read-only\n", why);
	else
		dev_info(yaftl->ppn->dev,
			 "YAFTL writer: %u free superblocks (%u kept for iOS), usn from %#x, iOS's context %s\n",
			 w->nfree, APPLE_YAFTL_FREE_KEEP, w->base,
			 yaftl->ctl.marked ? "already invalidated" :
					     "valid until the first write");
}

void apple_yaftl_free(struct apple_yaftl *yaftl)
{
	unsigned int i;

	if (!yaftl)
		return;
	for (i = 0; i < YAFTL_MAX_TOC; i++) {
		kfree(yaftl->toc_pages[i]);
		kvfree(yaftl->ovl[i]);
	}
	kfree_sensitive(yaftl->w.plain);
	kfree_sensitive(yaftl->w.enc);
	kfree_sensitive(yaftl->w.gc_raw);
	kfree(yaftl->w.fence);
	for (i = 0; i < APPLE_YAFTL_MAX_CES; i++)
		kvfree(yaftl->remap_lut[i]);
	for (i = 0; i < YAFTL_PREFETCH_SLOTS; i++)
		kfree_sensitive(yaftl->batch_raw[i]);
	if (yaftl->sys_req)
		skcipher_request_free(yaftl->sys_req);
	if (yaftl->usr_req)
		skcipher_request_free(yaftl->usr_req);
	if (yaftl->sys_tfm)
		crypto_free_skcipher(yaftl->sys_tfm);
	if (yaftl->usr_tfm)
		crypto_free_skcipher(yaftl->usr_tfm);
	kfree_sensitive(yaftl->aes_buf);
	if (yaftl->cache) {
		memzero_explicit(yaftl->cache,
				 YAFTL_PREFETCH_SLOTS * sizeof(*yaftl->cache));
		kvfree(yaftl->cache);
	}
	if (yaftl->plain_buf) {
		memzero_explicit(yaftl->plain_buf, APPLE_YAFTL_PAGE_BYTES);
		kvfree(yaftl->plain_buf);
	}
	kfree_sensitive(yaftl->raw_buf);
	kvfree(yaftl->toc_spill);
	kvfree(yaftl->slots);
	kfree(yaftl);
}
EXPORT_SYMBOL_GPL(apple_yaftl_free);

int apple_yaftl_load_with_keys(struct apple_ppn *provider,
			       const u8 keys[APPLE_YAFTL_WHITEN_BYTES],
			       struct apple_yaftl **out)
{
	struct apple_vsvfl_cxt_summary sum, best = { };
	struct apple_yaftl_geom geom;
	struct apple_yaftl *yaftl;
	unsigned int pce, i;
	bool have = false;
	int err;

	if (out)
		*out = NULL;
	if (!provider || !provider->ops || !provider->ops->read_page ||
	    !keys || !out)
		return -EINVAL;
	if (provider->buses != APPLE_YAFTL_BUSES ||
	    apple_yaftl_geom_init(provider->buses * provider->caus,
				  provider->blocks, provider->pages, &geom) ||
	    provider->page_size != APPLE_YAFTL_PAGE_BYTES ||
	    provider->oob_size != APPLE_YAFTL_META_BYTES)
		return -EINVAL;

	yaftl = kzalloc(sizeof(*yaftl), GFP_KERNEL);
	if (!yaftl)
		return -ENOMEM;
	yaftl->ppn = provider;
	yaftl->geom = geom;
	mutex_init(&yaftl->lock);

	yaftl->slots = kvcalloc(APPLE_YAFTL_TOC_ENTRIES, sizeof(*yaftl->slots),
				GFP_KERNEL);
	yaftl->toc_spill = kvcalloc(APPLE_YAFTL_TOC_ENTRIES, sizeof(u32),
				    GFP_KERNEL);
	yaftl->raw_buf = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	yaftl->plain_buf = kvmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	yaftl->cache = kvcalloc(YAFTL_PREFETCH_SLOTS, sizeof(*yaftl->cache),
				GFP_KERNEL);
	if (!yaftl->slots || !yaftl->toc_spill || !yaftl->raw_buf ||
	    !yaftl->plain_buf || !yaftl->cache) {
		err = -ENOMEM;
		goto fail;
	}
	for (i = 0; i < YAFTL_PREFETCH_SLOTS; i++) {
		yaftl->batch_raw[i] = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
		if (!yaftl->batch_raw[i]) {
			err = -ENOMEM;
			goto fail;
		}
	}

	err = yaftl_init_crypto(yaftl, keys);
	if (err)
		goto fail;

	/* Elect the newest VSVFL context across all CEs (matches iOS/reference). */
	for (pce = 0; pce < geom.ces; pce++) {
		err = yaftl_load_vsvfl(yaftl, pce, &sum);
		if (err)
			goto fail;
		if (!have || sum.usn_inc >= best.usn_inc) {
			best = sum;
			have = true;
		}
		memcpy(yaftl->ce_control_blks[pce], sum.control_blks,
		       sizeof(sum.control_blks));
		memcpy(yaftl->ce_vfl_cxt_blks[pce], sum.vfl_cxt_blks,
		       sizeof(sum.vfl_cxt_blks));
		yaftl->remap_lut[pce] = kvmalloc(geom.blocks_per_ce *
						 sizeof(u16), GFP_KERNEL);
		if (!yaftl->remap_lut[pce]) {
			err = -ENOMEM;
			goto fail;
		}
		err = apple_vsvfl_build_remap_lut(&yaftl->remap[pce],
						  yaftl->remap_lut[pce]);
		if (err)
			goto fail;
	}

	yaftl->usable_blks = best.usable_blks;
	yaftl->max_vpn = yaftl->usable_blks * APPLE_YAFTL_SUBLK_PAGES;
	memcpy(yaftl->control_blks, best.control_blks,
	       sizeof(yaftl->control_blks));

	err = yaftl_load_cx01(yaftl);
	if (err)
		goto fail;
	err = yaftl_ctl_find(yaftl);
	if (err && err != -EOPNOTSUPP)
		goto fail;
	err = yaftl_restore(yaftl);
	if (err)
		goto fail;
	err = yaftl_load_newer(yaftl);
	if (err)
		goto fail;
	err = yaftl_verify_lwvm(yaftl);
	if (err)
		goto fail;
	yaftl_writer_init(yaftl);

	*out = yaftl;
	return 0;

fail:
	apple_yaftl_free(yaftl);
	return err;
}
EXPORT_SYMBOL_GPL(apple_yaftl_load_with_keys);

int apple_yaftl_load(struct apple_ppn *provider, struct apple_yaftl **out)
{
	const struct firmware *fw;
	u8 *keybuf;
	int err;

	if (out)
		*out = NULL;
	if (!provider || !provider->dev || !out)
		return -EINVAL;
	keybuf = kmalloc(APPLE_YAFTL_WHITEN_BYTES, GFP_KERNEL);
	if (!keybuf)
		return -ENOMEM;
	err = request_firmware_into_buf(&fw, YAFTL_WHITEN_FW, provider->dev,
					keybuf, APPLE_YAFTL_WHITEN_BYTES);
	if (err) {
		kfree_sensitive(keybuf);
		return err;
	}
	if (fw->size != APPLE_YAFTL_WHITEN_BYTES) {
		release_firmware(fw);
		kfree_sensitive(keybuf);
		return -EINVAL;
	}
	err = apple_yaftl_load_with_keys(provider, keybuf, out);
	release_firmware(fw);
	kfree_sensitive(keybuf);
	return err;
}
EXPORT_SYMBOL_GPL(apple_yaftl_load);

int apple_yaftl_read(struct apple_yaftl *yaftl, u32 logical_page, u8 *data)
{
	struct yaftl_cache_slot *slot;
	u32 lpn, half;
	int err;

	if (!yaftl || !data || logical_page >= yaftl->disk_4k_pages)
		return -EINVAL;
	lpn = logical_page >> 1;
	half = logical_page & 1U;

	mutex_lock(&yaftl->lock);
	err = yaftl_read_lpn(yaftl, lpn, &slot);
	if (!err)
		memcpy(data, slot->data + half * 4096U, 4096U);
	mutex_unlock(&yaftl->lock);
	return err;
}
EXPORT_SYMBOL_GPL(apple_yaftl_read);

void apple_yaftl_prefetch(struct apple_yaftl *yaftl, const u32 *logical,
			  unsigned int count)
{
	u32 req_lpn[YAFTL_PREFETCH_SLOTS], ord_lpn[YAFTL_PREFETCH_SLOTS];
	unsigned int i, j, bus, n = 0, out_n = 0;

	if (!yaftl || !logical || !count || !yaftl->ppn->ops->read_pages)
		return;

	mutex_lock(&yaftl->lock);
	for (i = 0; i < count && n < YAFTL_PREFETCH_SLOTS; i++) {
		u32 lpn = logical[i] >> 1;
		u32 vpn, pce, row;
		bool dup = false;

		if (logical[i] >= yaftl->disk_4k_pages ||
		    lpn / APPLE_YAFTL_TOC_ENTRIES >= yaftl->toc_arr_len)
			continue;
		if (yaftl_cache_find(yaftl, lpn))
			continue;
		for (j = 0; j < n; j++) {
			if (req_lpn[j] == lpn) {
				dup = true;
				break;
			}
		}
		if (dup)
			continue;
		if (yaftl_map_lookup(yaftl, lpn, &vpn))
			continue;
		if (vpn == APPLE_YAFTL_UNMAPPED)
			continue;
		if (yaftl_vpn_to_phys(yaftl, vpn, &pce, &row))
			continue;

		memset(&yaftl->batch_reqs[n], 0, sizeof(yaftl->batch_reqs[n]));
		yaftl->batch_reqs[n].bus = pce % APPLE_YAFTL_BUSES;
		yaftl->batch_reqs[n].cau = pce / APPLE_YAFTL_BUSES;
		yaftl->batch_reqs[n].block = row / yaftl->geom.pages_per_block;
		yaftl->batch_reqs[n].page = row % yaftl->geom.pages_per_block;
		yaftl->batch_reqs[n].data = yaftl->batch_raw[n];
		yaftl->batch_reqs[n].oob = yaftl->batch_oob[n];
		req_lpn[n] = lpn;
		n++;
	}

	if (n >= 2) {
		/* Group by ascending bus per apple-ppn.h read_pages contract. */
		for (bus = 0; bus < APPLE_YAFTL_BUSES; bus++) {
			for (i = 0; i < n; i++) {
				if (yaftl->batch_reqs[i].bus == bus) {
					yaftl->batch_ordered[out_n] = yaftl->batch_reqs[i];
					ord_lpn[out_n] = req_lpn[i];
					out_n++;
				}
			}
		}
		if (!yaftl->ppn->ops->read_pages(yaftl->ppn->priv,
						 yaftl->batch_ordered, out_n)) {
			for (i = 0; i < out_n; i++) {
				struct yaftl_cache_slot *slot;

				if (yaftl->batch_ordered[i].ret ||
				    yaftl->batch_ordered[i].status != PPN_ST_GOOD)
					continue;
				if (!yaftl_spare_lbn_ok(yaftl->batch_ordered[i].oob,
							ord_lpn[i]))
					continue;
				slot = yaftl_cache_alloc(yaftl);
				if (!yaftl_decrypt(yaftl, yaftl->usr_req,
						   ord_lpn[i],
						   yaftl->batch_ordered[i].data,
						   slot->data)) {
					slot->lpn = ord_lpn[i];
					slot->valid = true;
				}
			}
		}
	}
	mutex_unlock(&yaftl->lock);
}
EXPORT_SYMBOL_GPL(apple_yaftl_prefetch);

/*
 * Read whole 4 KiB pages, in any order, into the caller's pages. A request can
 * be longer than the cache, so it is read ahead and copied out one cache at a
 * time.
 */
int apple_yaftl_read_pages(struct apple_yaftl *yaftl, const u32 *logical,
			   struct page **pages, unsigned int count)
{
	unsigned int i, n;
	int err = 0;

	if (!yaftl || !logical || !pages)
		return -EINVAL;
	for (i = 0; i < count; i++)
		if (!pages[i] || logical[i] >= yaftl->disk_4k_pages)
			return -EINVAL;

	for (; count && !err; logical += n, pages += n, count -= n) {
		n = min(count, 2U * YAFTL_PREFETCH_SLOTS);
		apple_yaftl_prefetch(yaftl, logical, n);
		mutex_lock(&yaftl->lock);
		for (i = 0; i < n; i++) {
			struct yaftl_cache_slot *slot;

			err = yaftl_read_lpn(yaftl, logical[i] >> 1, &slot);
			if (err)
				break;
			memcpy_to_page(pages[i], 0,
				       slot->data + (logical[i] & 1U) * 4096U,
				       4096U);
		}
		mutex_unlock(&yaftl->lock);
	}
	return err;
}
EXPORT_SYMBOL_GPL(apple_yaftl_read_pages);

void apple_yaftl_get_info(const struct apple_yaftl *yaftl,
			  struct apple_sftl_info *info)
{
	memset(info, 0, sizeof(*info));
	info->read_only = !yaftl->w.able;
	if (yaftl->w.able) {
		u32 spare = yaftl->w.nfree > APPLE_YAFTL_FREE_KEEP ?
			    yaftl->w.nfree - APPLE_YAFTL_FREE_KEEP : 0;

		/* Only Linux's own LwVM partitions and the two header pages. */
		info->fenced_write = true;
		info->write_pages = APPLE_YAFTL_WRITE_PAGES;

		info->free_clean = yaftl->w.nfree;
		info->free_clean_bytes = (u64)spare * APPLE_YAFTL_USER_PAGES *
					 APPLE_YAFTL_PAGE_BYTES;
		info->reclaim = true;
		info->gc_victims = yaftl->w.gc_victims;
		info->gc_moved = yaftl->w.gc_moved;
	}
	info->lpp = 2;
	info->logical_pages = yaftl->disk_4k_pages;
	info->disk_pages = yaftl->disk_4k_pages;
	info->checkpoint_sequence = yaftl->cxt_usn;
	info->sequence = yaftl->cxt_usn;
	info->journal_sequence = yaftl->cxt_usn;
}
EXPORT_SYMBOL_GPL(apple_yaftl_get_info);

/*
 * The frontend's write fence, or NULL while it has none: what the reclaim
 * may move, and which 4 KiB pages a write may change besides the two LwVM
 * header pages.
 */
void apple_yaftl_set_owned(struct apple_yaftl *yaftl,
			   const struct apple_sftl_lwvm_fence *fence)
{
	if (!yaftl)
		return;
	mutex_lock(&yaftl->lock);
	if (yaftl->w.fence) {
		yaftl->w.owned = fence != NULL;
		if (fence)
			*yaftl->w.fence = *fence;
		yaftl->w.gc_stale = true;
	}
	mutex_unlock(&yaftl->lock);
}
EXPORT_SYMBOL_GPL(apple_yaftl_set_owned);

static bool yaftl_page_header(const struct apple_yaftl *yaftl, u32 page)
{
	return page == 0 || page == 2 * yaftl->backup_lpn;
}

/*
 * Write whole 4 KiB pages. An LPN is two of them: a half keeps the other
 * half as it reads now. The frontend's fence decides what may be written;
 * here a page outside it is refused once more, and so is a half whose
 * other half is not Linux's too. A page whose program fails is tried again
 * in the next superblock.
 */
int apple_yaftl_write_pages(struct apple_yaftl *yaftl, u32 logical_page,
			    const u8 *data, unsigned int count)
{
	struct yaftl_writer *w;
	int err = 0;

	if (!yaftl || !data || !count ||
	    logical_page >= yaftl->disk_4k_pages ||
	    count > yaftl->disk_4k_pages - logical_page)
		return -EINVAL;
	w = &yaftl->w;
	mutex_lock(&yaftl->lock);
	while (count && !err) {
		u32 lpn = logical_page >> 1, half = logical_page & 1U;
		unsigned int n = !half && count >= 2 ? 2 : 1, try;
		const u8 *plain = data;
		u32 failed;

		if (!w->able) {
			err = -EROFS;
			break;
		}
		if ((!yaftl_page_header(yaftl, logical_page) &&
		     !yaftl_page_owned(yaftl, logical_page)) ||
		    (n == 2 && !yaftl_page_owned(yaftl, logical_page + 1))) {
			err = -EROFS;
			break;
		}
		if (n == 1) {
			struct yaftl_cache_slot *slot;

			if (!yaftl_page_header(yaftl, 2 * lpn) &&
			    !yaftl_page_owned(yaftl, logical_page ^ 1U)) {
				err = -EROFS;
				break;
			}
			err = yaftl_read_lpn(yaftl, lpn, &slot);
			if (err)
				break;
			memcpy(w->plain, slot->data, APPLE_YAFTL_PAGE_BYTES);
			memcpy(w->plain + half * 4096U, data, 4096U);
			plain = w->plain;
		}
		for (try = 0; try < YAFTL_PUT_TRIES; try++) {
			failed = w->failed;
			err = yaftl_put(yaftl, lpn, plain, NULL);
			if (!err || failed == w->failed || !w->able)
				break;
		}
		logical_page += n;
		data += n * 4096U;
		count -= n;
	}
	mutex_unlock(&yaftl->lock);
	return err;
}
EXPORT_SYMBOL_GPL(apple_yaftl_write_pages);

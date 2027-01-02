// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only VSVFL + YAFTL backend for Apple S5L8940X raw MLC NAND (K93).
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

	u32 cxt_vpn;
	u32 cxt_usn;
	u32 toc_arr_len;
	u32 toc_ppb;
	struct apple_yaftl_replay replay;
	struct apple_yaftl_toc_slot *slots;

	u64 media_bytes;
	u32 media_lpns;
	u32 disk_4k_pages;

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

static int yaftl_decrypt(struct apple_yaftl *yaftl, struct skcipher_request *req,
			 u32 iv_seed, const u8 *in, u8 *out)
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
	ret = crypto_wait_req(crypto_skcipher_decrypt(req), &wait);
	if (ret)
		return ret;
	memcpy(out, yaftl->aes_buf, APPLE_YAFTL_PAGE_BYTES);
	return 0;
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
	const u32 *entries;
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

	err = yaftl_get_toc(yaftl, lpn / APPLE_YAFTL_TOC_ENTRIES, &entries);
	if (err)
		return err;
	vpn = entries ? entries[lpn % APPLE_YAFTL_TOC_ENTRIES] :
			APPLE_YAFTL_UNMAPPED;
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

void apple_yaftl_free(struct apple_yaftl *yaftl)
{
	unsigned int i;

	if (!yaftl)
		return;
	for (i = 0; i < YAFTL_MAX_TOC; i++)
		kfree(yaftl->toc_pages[i]);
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
	err = yaftl_restore(yaftl);
	if (err)
		goto fail;
	err = yaftl_verify_lwvm(yaftl);
	if (err)
		goto fail;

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
		const u32 *entries;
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
		if (yaftl_get_toc(yaftl, lpn / APPLE_YAFTL_TOC_ENTRIES,
				  &entries))
			continue;
		vpn = entries ? entries[lpn % APPLE_YAFTL_TOC_ENTRIES] :
				APPLE_YAFTL_UNMAPPED;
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
	info->read_only = true;
	info->lpp = 2;
	info->logical_pages = yaftl->disk_4k_pages;
	info->disk_pages = yaftl->disk_4k_pages;
	info->checkpoint_sequence = yaftl->cxt_usn;
	info->sequence = yaftl->cxt_usn;
	info->journal_sequence = yaftl->cxt_usn;
}
EXPORT_SYMBOL_GPL(apple_yaftl_get_info);

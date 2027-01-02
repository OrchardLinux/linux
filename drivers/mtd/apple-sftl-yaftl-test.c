// SPDX-License-Identifier: GPL-2.0-only
#include <crypto/skcipher.h>
#include <kunit/test.h>
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/gfp.h>
#include <linux/highmem.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl-lwvm.h"
#include "apple-sftl-yaftl.h"

#define PPN_ST_GOOD			0x40U
#define PPN_ST_ERASED			0x49U

/*
 * Independent on-media K93 YAFTL literals (not copied from production macros)
 * so regressions in production header constants cannot pass by self-agreement.
 */
#define SYNTH_RAW_PT_INDEX		0x04U
#define SYNTH_RAW_PT_LBN		0x10U
#define SYNTH_RAW_PT_CXT		0x20U
#define SYNTH_RAW_BLK_I_GC		0x20U
#define SYNTH_RAW_BLK_I_ALLOCATED	0x40U
#define SYNTH_RAW_BLK_I_CURRENT		0x80U
#define SYNTH_RAW_BLK_FREE		0xffU

#define SYNTH_MAX_PAGES			192U
#define SYNTH_USABLE_BLKS		48U
/* 48 MiB = 6144 x 8 KiB LPNs (3 TOC pages, chunk shift 16, backup LPN 7). */
#define SYNTH_MEDIA_BYTES		(48ULL * 1024 * 1024)
#define SYNTH_BACKUP_LPN		7U
#define SYNTH_CTRL_OLD_0		30U
#define SYNTH_CTRL_NEW_0		34U
#define SYNTH_CTRL_NEW_1		35U
#define SYNTH_IDX_CUR_VBLK		37U
#define SYNTH_DATA_VBLK			38U
#define SYNTH_IDX_ALLOC_VBLK		39U
#define SYNTH_IDX_GC_VBLK		40U
#define SYNTH_UNLISTED_VBLK		41U

/* The packages the suites run on: iPad2,1's Toshiba and iPad2,2's SanDisk. */
static const struct apple_yaftl_geom synth_toshiba = {
	.ces = 4, .banks = 8, .blocks_per_ce = 4100, .pages_per_block = 128,
};

static const struct apple_yaftl_geom synth_sandisk = {
	.ces = 2, .banks = 4, .blocks_per_ce = 4096, .pages_per_block = 256,
};

static const struct apple_yaftl_geom *synth_geom = &synth_toshiba;

struct synth_page {
	bool used;
	u32 pce;
	u32 row;
	int err;
	u8 status;
	u8 data[APPLE_YAFTL_PAGE_BYTES];
	u8 oob[APPLE_YAFTL_META_BYTES];
};

struct synth_flash {
	struct synth_page *pages;
	unsigned int count;
	unsigned int read_page_calls;
	unsigned int read_pages_calls;
	bool saw_ascending_bus_violation;
	bool fail_read_pages;
};

static const u8 synth_keys[APPLE_YAFTL_WHITEN_BYTES] = {
	0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
	0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f,
	0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
	0x28, 0x29, 0x2a, 0x2b, 0x2c, 0x2d, 0x2e, 0x2f,
};

static void yaftl_kunit_free(void *ptr)
{
	apple_yaftl_free(ptr);
}

static void synth_flash_kunit_free(void *ptr)
{
	struct synth_flash *sf = ptr;

	if (!sf)
		return;
	kvfree(sf->pages);
	kfree(sf);
}

static void synth_fill_user_page(u8 *buf, u32 lpn)
{
	u8 lpn_mix = (u8)((lpn * 37U) ^ ((lpn >> 8) * 53U) ^ ((lpn >> 16) * 71U));
	unsigned int i;

	for (i = 0; i < APPLE_YAFTL_PAGE_BYTES; i++) {
		u8 half_salt = (i >= 4096U) ? 0xa5U : 0x13U;

		buf[i] = (u8)((lpn_mix + (i >> 8) * 19U + i * 13U) ^ half_salt);
	}
}

static int synth_aes_encrypt_page(const u8 key[16], u32 iv_row,
				  const u8 *plain, u8 *cipher)
{
	struct crypto_skcipher *tfm;
	struct skcipher_request *req;
	struct scatterlist sg;
	DECLARE_CRYPTO_WAIT(wait);
	u8 *buf;
	u8 iv[16];
	int err;

	tfm = crypto_alloc_skcipher("cbc(aes)", 0, 0);
	if (IS_ERR(tfm))
		return PTR_ERR(tfm);
	req = skcipher_request_alloc(tfm, GFP_KERNEL);
	buf = kmalloc(APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	if (!req || !buf) {
		kfree(buf);
		skcipher_request_free(req);
		crypto_free_skcipher(tfm);
		return -ENOMEM;
	}
	err = crypto_skcipher_setkey(tfm, key, 16);
	if (!err) {
		memcpy(buf, plain, APPLE_YAFTL_PAGE_BYTES);
		apple_yaftl_lfsr_iv(iv_row, iv);
		sg_init_one(&sg, buf, APPLE_YAFTL_PAGE_BYTES);
		skcipher_request_set_callback(req, CRYPTO_TFM_REQ_MAY_SLEEP,
					      crypto_req_done, &wait);
		skcipher_request_set_crypt(req, &sg, &sg,
					   APPLE_YAFTL_PAGE_BYTES, iv);
		err = crypto_wait_req(crypto_skcipher_encrypt(req), &wait);
		if (!err)
			memcpy(cipher, buf, APPLE_YAFTL_PAGE_BYTES);
	}
	kfree(buf);
	skcipher_request_free(req);
	crypto_free_skcipher(tfm);
	return err;
}

static struct synth_page *synth_find(struct synth_flash *sf, u32 pce, u32 row)
{
	unsigned int i;

	for (i = 0; i < sf->count; i++) {
		if (sf->pages[i].used && sf->pages[i].pce == pce &&
		    sf->pages[i].row == row)
			return &sf->pages[i];
	}
	return NULL;
}

static void synth_put(struct kunit *test, struct synth_flash *sf, u32 pce,
		      u32 row, int err, u8 status, const u8 *data,
		      const u8 *oob)
{
	struct synth_page *p = synth_find(sf, pce, row);

	if (!p) {
		KUNIT_ASSERT_LT(test, sf->count, SYNTH_MAX_PAGES);
		p = &sf->pages[sf->count++];
		p->used = true;
		p->pce = pce;
		p->row = row;
	}
	p->err = err;
	p->status = status;
	if (data)
		memcpy(p->data, data, APPLE_YAFTL_PAGE_BYTES);
	else
		memset(p->data, 0xff, APPLE_YAFTL_PAGE_BYTES);
	if (oob)
		memcpy(p->oob, oob, APPLE_YAFTL_META_BYTES);
	else
		memset(p->oob, 0xff, APPLE_YAFTL_META_BYTES);
}

static void synth_put_vpn_err(struct kunit *test, struct synth_flash *sf,
			      u32 vpn, int err)
{
	u32 vbank = vpn % synth_geom->banks;
	u32 vpage = vpn / synth_geom->banks;
	u32 pce = 0, row = 0;

	KUNIT_ASSERT_EQ(test, apple_vsvfl_v2p_150011(synth_geom, vbank, vpage, &pce, &row), 0);
	synth_put(test, sf, pce, row, err, 0, NULL, NULL);
}

static void synth_encode_spare(u8 oob[APPLE_YAFTL_META_BYTES], u32 lpn,
			       u32 usn, u8 type)
{
	memset(oob, 0xff, APPLE_YAFTL_META_BYTES);
	put_unaligned_le32(lpn, oob + 0);
	put_unaligned_le32(usn, oob + 4);
	oob[8] = 0;
	oob[9] = type;
}

static void synth_put_vpn_enc(struct kunit *test, struct synth_flash *sf,
			      const u8 key[16], u32 vpn, bool iv_is_lpn,
			      u32 lpn, u32 usn, u8 spare_type, const u8 *plain)
{
	u32 vbank = vpn % synth_geom->banks;
	u32 vpage = vpn / synth_geom->banks;
	u32 pce = 0, row = 0;
	u8 *cipher;
	u8 oob[APPLE_YAFTL_META_BYTES];
	int err;

	KUNIT_ASSERT_EQ(test, apple_vsvfl_v2p_150011(synth_geom, vbank, vpage, &pce, &row), 0);
	cipher = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cipher);
	err = synth_aes_encrypt_page(key, iv_is_lpn ? lpn : row, plain, cipher);
	KUNIT_ASSERT_EQ(test, err, 0);
	synth_encode_spare(oob, lpn, usn, spare_type);
	synth_put(test, sf, pce, row, 0, PPN_ST_GOOD, cipher, oob);
}

static void synth_build_vsvfl_cxt(u8 raw[APPLE_YAFTL_VSVFL_CXT_BYTES],
				  u32 usn_inc, const u16 cxt_blks[4],
				  u16 usable_blks, u16 rsvd_start,
				  const u16 control_blks[3])
{
	u32 sum = 0, xsum = 0;
	unsigned int i;

	memset(raw, 0, APPLE_YAFTL_VSVFL_CXT_BYTES);
	put_unaligned_le32(usn_inc, raw + 0x000);
	put_unaligned_le32(~usn_inc, raw + 0x004);
	put_unaligned_le32(1U, raw + 0x008);
	for (i = 0; i < APPLE_YAFTL_RSVD_MAP_ENTRIES; i++)
		put_unaligned_le16(0xffffU, raw + APPLE_YAFTL_RSVD_MAP_OFFSET + i * 2);
	for (i = 0; i < 4; i++)
		put_unaligned_le16(cxt_blks[i], raw + 0x68e + i * 2);
	put_unaligned_le16(usable_blks, raw + 0x696);
	put_unaligned_le16(rsvd_start, raw + 0x698);
	for (i = 0; i < 3; i++)
		put_unaligned_le16(control_blks[i], raw + 0x69a + i * 2);
	put_unaligned_le32(APPLE_YAFTL_VENDOR_TOSHIBA_2B, raw + 0x6da);
	put_unaligned_le32(2U, raw + 0x7f4);

	for (i = 0; i < 510; i++) {
		u32 w = get_unaligned_le32(raw + i * 4);

		sum += w;
		xsum ^= w;
	}
	put_unaligned_le32(sum + 0xaabbccddU, raw + 0x7f8);
	put_unaligned_le32(xsum ^ 0xaabbccddU, raw + 0x7fc);
}

static void synth_build_lwvm_header(u8 hdr[APPLE_SFTL_LWVM_HEADER_BYTES],
				    u64 media_bytes, u64 part_begin,
				    u64 part_end)
{
	static const u8 sig[16] = {
		0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
		0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b,
	};
	static const u8 zero[4] = { };
	u32 crc;
	unsigned int k;

	memset(hdr, 0, APPLE_SFTL_LWVM_HEADER_BYTES);
	memcpy(hdr, sig, sizeof(sig));
	put_unaligned_le64(media_bytes, hdr + 0x20);
	put_unaligned_le32(1U, hdr + 0x28);
	put_unaligned_le64(part_begin, hdr + 0x200 + 32);
	put_unaligned_le64(part_end, hdr + 0x200 + 40);
	put_unaligned_le16(0xf000U, hdr + 0x800);
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(k - 1, hdr + 0x800 + k * 2);

	crc = crc32_le(~0U, hdr, 0x2c);
	crc = crc32_le(crc, zero, sizeof(zero));
	crc = crc32_le(crc, hdr + 0x30, APPLE_SFTL_LWVM_HEADER_BYTES - 0x30);
	put_unaligned_le32(~crc, hdr + 0x2c);
}

static int synth_read_page(void *priv, unsigned int bus, unsigned int cau,
			   unsigned int block, unsigned int page, bool context,
			   u8 *data, u8 *oob, u8 *status)
{
	struct synth_flash *sf = priv;
	u32 pce = cau * APPLE_YAFTL_BUSES + bus;
	u32 row = block * synth_geom->pages_per_block + page;
	struct synth_page *p;

	if (context)
		return -EINVAL;
	sf->read_page_calls++;
	p = synth_find(sf, pce, row);
	if (!p) {
		memset(data, 0xff, APPLE_YAFTL_PAGE_BYTES);
		memset(oob, 0xff, APPLE_YAFTL_META_BYTES);
		if (status)
			*status = PPN_ST_ERASED;
		return 0;
	}
	if (p->err) {
		memset(data, 0, APPLE_YAFTL_PAGE_BYTES);
		memset(oob, 0, APPLE_YAFTL_META_BYTES);
		if (status)
			*status = 0;
		return p->err;
	}
	memcpy(data, p->data, APPLE_YAFTL_PAGE_BYTES);
	memcpy(oob, p->oob, APPLE_YAFTL_META_BYTES);
	if (status)
		*status = p->status;
	return 0;
}

static int synth_read_pages(void *priv, struct apple_ppn_read *pages,
			    unsigned int n)
{
	struct synth_flash *sf = priv;
	unsigned int i, prev_bus = 0;

	sf->read_pages_calls++;
	for (i = 0; i < n; i++) {
		if (i && pages[i].bus < prev_bus)
			sf->saw_ascending_bus_violation = true;
		prev_bus = pages[i].bus;
	}
	if (sf->fail_read_pages)
		return -EIO;
	for (i = 0; i < n; i++) {
		u32 pce = pages[i].cau * APPLE_YAFTL_BUSES + pages[i].bus;
		u32 row = pages[i].block * synth_geom->pages_per_block +
			  pages[i].page;
		struct synth_page *p = synth_find(sf, pce, row);

		if (!p) {
			memset(pages[i].data, 0xff, APPLE_YAFTL_PAGE_BYTES);
			memset(pages[i].oob, 0xff, APPLE_YAFTL_META_BYTES);
			pages[i].status = PPN_ST_ERASED;
			pages[i].ret = 0;
		} else if (p->err) {
			pages[i].status = 0;
			pages[i].ret = p->err;
		} else {
			memcpy(pages[i].data, p->data, APPLE_YAFTL_PAGE_BYTES);
			memcpy(pages[i].oob, p->oob, APPLE_YAFTL_META_BYTES);
			pages[i].status = p->status;
			pages[i].ret = 0;
		}
	}
	return 0;
}

static const struct apple_ppn_ops synth_ppn_ops = {
	.read_page = synth_read_page,
	.read_pages = synth_read_pages,
};

static struct synth_flash *synth_build_valid_media(struct kunit *test,
						   struct apple_ppn *provider)
{
	u16 cxt_blks[4] = { 16, 20, 21, 22 };
	u16 old_ctrl[3] = { SYNTH_CTRL_OLD_0, SYNTH_CTRL_OLD_0 + 1, SYNTH_CTRL_OLD_0 + 2 };
	u16 new_ctrl[3] = { SYNTH_CTRL_NEW_0, SYNTH_CTRL_NEW_1, SYNTH_CTRL_NEW_0 + 2 };
	struct synth_flash *sf;
	u8 *page_buf, *cipher_buf;
	u32 base, idx_cur, idx_alloc, idx_gc, data_base, lpn;
	unsigned int pce, i;

	sf = kzalloc(sizeof(*sf), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sf);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, synth_flash_kunit_free, sf), 0);
	sf->pages = kvcalloc(SYNTH_MAX_PAGES, sizeof(*sf->pages), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sf->pages);

	page_buf = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	cipher_buf = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, page_buf);
	KUNIT_ASSERT_NOT_NULL(test, cipher_buf);

	/* 1. DEVICEINFOBBT in the last block's page 0 on every CE. */
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "DEVICEINFOBBT", 13);
	for (pce = 0; pce < synth_geom->ces; pce++) {
		u32 row = (synth_geom->blocks_per_ce - 1) * synth_geom->pages_per_block;

		KUNIT_ASSERT_EQ(test, synth_aes_encrypt_page(synth_keys, row,
							     page_buf, cipher_buf), 0);
		synth_put(test, sf, pce, row, 0, PPN_ST_GOOD, cipher_buf, NULL);
	}

	/*
	 * 2. VSVFL contexts across the CEs (non-index VSVFL spare type 0x80):
	 * - All CEs but the last carry older usn_inc=10 pointing to old_ctrl ({30,31,32}).
	 * - The last CE carries usn_inc=10 in block 16, usn_inc=12 in block 20 slot 0,
	 *   and winning usn_inc=25 pointing to new_ctrl ({34,35,36}) in block 20
	 *   slot 1 copy 3, with copies 0..2 injected as -EBADMSG.
	 */
	{
		u8 vfl_oob[APPLE_YAFTL_META_BYTES];

		synth_encode_spare(vfl_oob, 0, 0, 0x80U);
		for (pce = 0; pce < synth_geom->ces; pce++) {
			u32 row = 16U * synth_geom->pages_per_block;

			memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
			synth_build_vsvfl_cxt(page_buf, 10, cxt_blks, SYNTH_USABLE_BLKS,
					      2000, old_ctrl);
			KUNIT_ASSERT_EQ(test, synth_aes_encrypt_page(synth_keys, row,
								     page_buf, cipher_buf), 0);
			synth_put(test, sf, pce, row, 0, PPN_ST_GOOD, cipher_buf, vfl_oob);
		}
		{
			u32 row_s0 = 20U * synth_geom->pages_per_block;
			u32 row_s1 = row_s0 + 8;
			u32 last = synth_geom->ces - 1;

			memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
			synth_build_vsvfl_cxt(page_buf, 12, cxt_blks, SYNTH_USABLE_BLKS,
					      2000, old_ctrl);
			KUNIT_ASSERT_EQ(test, synth_aes_encrypt_page(synth_keys, row_s0,
								     page_buf, cipher_buf), 0);
			synth_put(test, sf, last, row_s0, 0, PPN_ST_GOOD, cipher_buf, vfl_oob);

			for (i = 0; i < 3; i++)
				synth_put(test, sf, last, row_s1 + i, -EBADMSG, 0, NULL, NULL);
			memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
			synth_build_vsvfl_cxt(page_buf, 25, cxt_blks, SYNTH_USABLE_BLKS,
					      2000, new_ctrl);
			KUNIT_ASSERT_EQ(test, synth_aes_encrypt_page(synth_keys, row_s1 + 3,
								     page_buf, cipher_buf), 0);
			synth_put(test, sf, last, row_s1 + 3, 0, PPN_ST_GOOD, cipher_buf, vfl_oob);
		}
	}

	/*
	 * 3. Two CX01 generations inside winning control superblock 34:
	 * - Gen 1 at base+0 (usn=400, literal 0x20).
	 * - Gen 2 at base+10 (usn=500, literal 0x20, toc_arr_len=3, toc_ppb=1).
	 */
	base = SYNTH_CTRL_NEW_0 * APPLE_YAFTL_SUBLK_PAGES;
	idx_cur = SYNTH_IDX_CUR_VBLK * APPLE_YAFTL_SUBLK_PAGES;
	idx_alloc = SYNTH_IDX_ALLOC_VBLK * APPLE_YAFTL_SUBLK_PAGES;
	idx_gc = SYNTH_IDX_GC_VBLK * APPLE_YAFTL_SUBLK_PAGES;
	data_base = SYNTH_DATA_VBLK * APPLE_YAFTL_SUBLK_PAGES;

	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "CX01", 4);
	put_unaligned_le16(3U, page_buf + 0x5c);
	put_unaligned_le16(1U, page_buf + 0x5e);
	synth_put_vpn_enc(test, sf, synth_keys, base + 0, false, 0, 400,
			  SYNTH_RAW_PT_CXT, page_buf);
	memset(page_buf, 0xaa, APPLE_YAFTL_PAGE_BYTES);
	for (i = 1; i < 10; i++)
		synth_put_vpn_enc(test, sf, synth_keys, base + i, false, 0,
				  400 + i, 0x00, page_buf);

	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "CX01", 4);
	put_unaligned_le16(3U, page_buf + 0x5c);
	put_unaligned_le16(1U, page_buf + 0x5e);
	synth_put_vpn_enc(test, sf, synth_keys, base + 10, false, 0, 500,
			  SYNTH_RAW_PT_CXT, page_buf);
	for (i = 11; i < 14; i++)
		synth_put_vpn_enc(test, sf, synth_keys, base + i, false, 0, 500,
				  0x00, page_buf);

	/* Gen 2 baseline tocArray at base + 14: all 3 slots unmapped initially. */
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	synth_put_vpn_enc(test, sf, synth_keys, base + 14, false, 0, 500,
			  0x00, page_buf);

	/* Gen 2 blockArray at base + 15 exercising all three literal index statuses. */
	memset(page_buf, SYNTH_RAW_BLK_FREE, APPLE_YAFTL_PAGE_BYTES);
	page_buf[SYNTH_IDX_CUR_VBLK] = SYNTH_RAW_BLK_I_CURRENT;
	page_buf[SYNTH_IDX_ALLOC_VBLK] = SYNTH_RAW_BLK_I_ALLOCATED;
	page_buf[SYNTH_IDX_GC_VBLK] = SYNTH_RAW_BLK_I_GC;
	synth_put_vpn_enc(test, sf, synth_keys, base + 15, false, 0, 500,
			  0x00, page_buf);

	/*
	 * 4. Place each index status strictly past the 8-bank discovery window
	 * (offsets 17, 18, 19), each owning an independently observable slot:
	 * - I_CURRENT   (0x80) at offset 17: TOC slot 0 (usn=520, LPNs 0..7).
	 * - I_GC        (0x20) at offset 19: TOC slot 1 (usn=525, LPN 2048).
	 * - I_ALLOCATED (0x40) at offset 18: TOC slot 2 (usn=530, LPN 4096).
	 */
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	for (lpn = 0; lpn < 8; lpn++)
		put_unaligned_le32(data_base + lpn, page_buf + lpn * 4);
	synth_put_vpn_enc(test, sf, synth_keys, idx_cur + 17, false, 0, 520,
			  SYNTH_RAW_PT_INDEX, page_buf);

	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	put_unaligned_le32(data_base + 8, page_buf + 0);
	synth_put_vpn_enc(test, sf, synth_keys, idx_gc + 19, false, 1, 525,
			  SYNTH_RAW_PT_INDEX, page_buf);

	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	put_unaligned_le32(data_base + 9, page_buf + 0);
	synth_put_vpn_enc(test, sf, synth_keys, idx_alloc + 18, false, 2, 530,
			  SYNTH_RAW_PT_INDEX, page_buf);

	/* 5. Primary (LPN 0) & K93 backup (LPN 7 for 48 MiB, shift 16) LwVM headers. */
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	synth_build_lwvm_header(page_buf, SYNTH_MEDIA_BYTES, 65536ULL,
				SYNTH_MEDIA_BYTES);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + 0, true, 0, 530,
			  SYNTH_RAW_PT_LBN, page_buf);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + SYNTH_BACKUP_LPN,
			  true, SYNTH_BACKUP_LPN, 537, SYNTH_RAW_PT_LBN, page_buf);

	/* 6. Distinct user data pages on LPNs 1..6, LPN 2048 (slot 1), LPN 4096 (slot 2). */
	for (lpn = 1; lpn < 7; lpn++) {
		synth_fill_user_page(page_buf, lpn);
		synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + lpn,
				  true, lpn, 530 + lpn, SYNTH_RAW_PT_LBN,
				  page_buf);
	}
	synth_fill_user_page(page_buf, 2048);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + 8, true,
			  2048, 540, SYNTH_RAW_PT_LBN, page_buf);
	synth_fill_user_page(page_buf, 4096);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + 9, true,
			  4096, 541, SYNTH_RAW_PT_LBN, page_buf);

	memset(provider, 0, sizeof(*provider));
	provider->ops = &synth_ppn_ops;
	provider->priv = sf;
	provider->buses = APPLE_YAFTL_BUSES;
	provider->caus = synth_geom->ces / APPLE_YAFTL_BUSES;
	provider->blocks = synth_geom->blocks_per_ce;
	provider->pages = synth_geom->pages_per_block;
	provider->page_size = APPLE_YAFTL_PAGE_BYTES;
	provider->oob_size = APPLE_YAFTL_META_BYTES;
	provider->ftl = APPLE_PPN_FTL_YAFTL;
	return sf;
}

static void test_lfsr_iv_vectors(struct kunit *test)
{
	static const u8 zero_iv[16] = { };
	u8 iv[16];
	u32 x = 0x12345U;
	unsigned int i;

	apple_yaftl_lfsr_iv(0, iv);
	KUNIT_EXPECT_MEMEQ(test, iv, zero_iv, sizeof(iv));

	apple_yaftl_lfsr_iv(0x12345U, iv);
	for (i = 0; i < 4; i++) {
		x = (x & 1U) ? ((x >> 1) ^ 0x80000061U) : (x >> 1);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(iv + i * 4), x);
	}
}

static void test_vsvfl_parse_and_remap(struct kunit *test)
{
	u16 cxt_blks[4] = { 16, 20, 21, 22 };
	u16 ctrl_blks[3] = { 34, 35, 36 };
	struct apple_vsvfl_cxt_summary sum;
	struct apple_vsvfl_remap *remap;
	u16 *lut;
	u8 *raw;
	u32 out_blk = 0;

	raw = kunit_kzalloc(test, APPLE_YAFTL_VSVFL_CXT_BYTES, GFP_KERNEL);
	remap = kunit_kzalloc(test, sizeof(*remap), GFP_KERNEL);
	lut = kunit_kcalloc(test, synth_geom->blocks_per_ce, sizeof(*lut),
			    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	KUNIT_ASSERT_NOT_NULL(test, remap);
	KUNIT_ASSERT_NOT_NULL(test, lut);

	synth_build_vsvfl_cxt(raw, 42, cxt_blks, 2000, 2000, ctrl_blks);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_parse_context(synth_geom, raw, &sum), 0);
	KUNIT_EXPECT_EQ(test, sum.usn_inc, 42U);
	KUNIT_EXPECT_EQ(test, sum.usable_blks, (u16)2000);
	KUNIT_EXPECT_EQ(test, sum.control_blks[0], (u16)34);

	/* Corrupt checksum -> -EBADMSG. */
	raw[0x7f8] ^= 0x01;
	KUNIT_EXPECT_EQ(test, apple_vsvfl_parse_context(synth_geom, raw, &sum), -EBADMSG);
	raw[0x7f8] ^= 0x01;

	/* Remap pblock 50 -> reserved slot 3 (pblock 2 * (2000 + 3) = 4006). */
	put_unaligned_le16(50U, raw + APPLE_YAFTL_RSVD_MAP_OFFSET + 3 * 2);
	{
		u32 s = 0, x = 0;
		unsigned int i;

		for (i = 0; i < 510; i++) {
			u32 w = get_unaligned_le32(raw + i * 4);

			s += w;
			x ^= w;
		}
		put_unaligned_le32(s + 0xaabbccddU, raw + 0x7f8);
		put_unaligned_le32(x ^ 0xaabbccddU, raw + 0x7fc);
	}
	KUNIT_EXPECT_EQ(test, apple_vsvfl_load_remap(synth_geom, raw, remap), 0);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_remap_pblock(remap, 50, &out_blk), 0);
	KUNIT_EXPECT_EQ(test, out_blk, 4006U);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_build_remap_lut(remap, lut), 0);
	KUNIT_EXPECT_EQ(test, lut[50], (u16)4006);
	KUNIT_EXPECT_EQ(test, lut[51], (u16)51);
}

static void test_geom_init(struct kunit *test)
{
	struct apple_yaftl_geom geom;

	KUNIT_ASSERT_EQ(test, apple_yaftl_geom_init(4, 4100, 128, &geom), 0);
	KUNIT_EXPECT_MEMEQ(test, &geom, &synth_toshiba, sizeof(geom));
	KUNIT_ASSERT_EQ(test, apple_yaftl_geom_init(2, 4096, 256, &geom), 0);
	KUNIT_EXPECT_MEMEQ(test, &geom, &synth_sandisk, sizeof(geom));

	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(2, 4096, 128, &geom), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(3, 4096, 128, &geom), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(8, 4096, 64, &geom), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(0, 4096, 256, &geom), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(2, 4102, 256, &geom), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(2, 4095, 256, &geom), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_yaftl_geom_init(2, 4096, 256, NULL), -EINVAL);
}

static void test_v2p(struct kunit *test)
{
	u32 pce = 0, row = 0;

	/* 4 CEs, 8 banks, 128 pages. */
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_toshiba, 0, 128, &pce, &row), 0);
	KUNIT_EXPECT_EQ(test, pce, 0U);
	KUNIT_EXPECT_EQ(test, row, 2U * 128U);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_toshiba, 5, 128, &pce, &row), 0);
	KUNIT_EXPECT_EQ(test, pce, 1U);
	KUNIT_EXPECT_EQ(test, row, 3U * 128U);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_toshiba, 8, 0, &pce, &row), -EINVAL);

	/* 2 CEs, 4 banks, 256 pages: page 200 stays in block 0. */
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_sandisk, 1, 200, &pce, &row), 0);
	KUNIT_EXPECT_EQ(test, pce, 1U);
	KUNIT_EXPECT_EQ(test, row, 200U);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_sandisk, 2, 256, &pce, &row), 0);
	KUNIT_EXPECT_EQ(test, pce, 0U);
	KUNIT_EXPECT_EQ(test, row, 3U * 256U);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_sandisk, 4, 0, &pce, &row), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_vsvfl_v2p_150011(&synth_sandisk, 0, 2048 * 256, &pce, &row),
			-EINVAL);
}

static void test_replay_engine(struct kunit *test)
{
	struct apple_yaftl_toc_slot slots[4];
	struct apple_yaftl_replay replay;
	u32 baseline[4] = { 100, APPLE_YAFTL_UNMAPPED, 200, 300 };
	struct apple_yaftl_spare sp;
	u32 vpn = 0;

	KUNIT_ASSERT_EQ(test, apple_yaftl_replay_init(&replay, slots, 4,
						      baseline, 500, 10000), 0);
	sp = (struct apple_yaftl_spare){
		.lpn = 0, .usn = 499, .type = SYNTH_RAW_PT_INDEX,
	};
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_select(&replay, 1500, &sp),
			APPLE_YAFTL_REPLAY_IGNORED);
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_lookup(&replay, 0, &vpn), 0);
	KUNIT_EXPECT_EQ(test, vpn, 100U);

	sp.usn = 510;
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_select(&replay, 1500, &sp),
			APPLE_YAFTL_REPLAY_ADOPTED);
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_lookup(&replay, 0, &vpn), 0);
	KUNIT_EXPECT_EQ(test, vpn, 1500U);

	/* Equal USN on distinct superblock -> conflict (-EBADMSG on lookup). */
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_select(&replay, 2600, &sp),
			APPLE_YAFTL_REPLAY_CONFLICT);
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_lookup(&replay, 0, &vpn), -EBADMSG);

	/* Unmapped slot returns -ENODATA; poisoned slot returns -EBADMSG. */
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_lookup(&replay, 1, &vpn), -ENODATA);
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_poison(&replay, 2), 0);
	KUNIT_EXPECT_EQ(test, apple_yaftl_replay_lookup(&replay, 2, &vpn), -EBADMSG);
}

static void test_yaftl_synthetic_mount_and_prefetch(struct kunit *test)
{
	u8 bad_keys[APPLE_YAFTL_WHITEN_BYTES];
	struct apple_ppn provider;
	struct synth_flash *sf;
	struct apple_yaftl *yaftl = NULL;
	struct apple_sftl_info info;
	u8 *read_buf, *expected_buf;
	unsigned int before_reads;
	u32 lpn;

	sf = synth_build_valid_media(test, &provider);
	read_buf = kunit_kzalloc(test, 4096, GFP_KERNEL);
	expected_buf = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, read_buf);
	KUNIT_ASSERT_NOT_NULL(test, expected_buf);

	/* Negative usr_key check: wrong user key MUST fail LwVM verification. */
	memcpy(bad_keys, synth_keys, sizeof(bad_keys));
	bad_keys[16] ^= 0x01;
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, bad_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/* Positive mount with exact keys. */
	KUNIT_ASSERT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl), 0);
	KUNIT_ASSERT_NOT_NULL(test, yaftl);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, yaftl_kunit_free, yaftl), 0);

	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	KUNIT_EXPECT_EQ(test, info.lpp, 2U);
	KUNIT_EXPECT_EQ(test, info.disk_pages, (u32)(SYNTH_MEDIA_BYTES >> 12));
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, 500ULL);

	/* Verify TOC slot 1 from I_GC (0x20) superblock at offset 19 (LPN 2048). */
	synth_fill_user_page(expected_buf, 2048);
	KUNIT_EXPECT_NE(test, memcmp(expected_buf, expected_buf + 4096, 4096), 0);
	KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, 2048U * 2, read_buf), 0);
	KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf, 4096);
	KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, 2048U * 2 + 1, read_buf), 0);
	KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf + 4096, 4096);

	/* Verify TOC slot 2 from I_ALLOCATED (0x40) superblock at offset 18 (LPN 4096). */
	synth_fill_user_page(expected_buf, 4096);
	KUNIT_EXPECT_NE(test, memcmp(expected_buf, expected_buf + 4096, 4096), 0);
	KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, 4096U * 2, read_buf), 0);
	KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf, 4096);
	KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, 4096U * 2 + 1, read_buf), 0);
	KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf + 4096, 4096);

	/*
	 * Prefetch LPNs 1..4 (8 x 4 KiB logical pages, spanning bus 0 & 1):
	 * must issue one ascending-bus read_pages() batch and satisfy all 8
	 * subsequent apple_yaftl_read() calls with ZERO additional read_page() calls.
	 */
	{
		const u32 pref[8] = { 2, 3, 4, 5, 6, 7, 8, 9 };

		sf->read_pages_calls = 0;
		sf->saw_ascending_bus_violation = false;
		apple_yaftl_prefetch(yaftl, pref, ARRAY_SIZE(pref));
		KUNIT_EXPECT_EQ(test, sf->read_pages_calls, 1U);
		KUNIT_EXPECT_FALSE(test, sf->saw_ascending_bus_violation);

		before_reads = sf->read_page_calls;
		for (lpn = 1; lpn <= 4; lpn++) {
			synth_fill_user_page(expected_buf, lpn);
			KUNIT_EXPECT_NE(test, memcmp(expected_buf,
						     expected_buf + 4096, 4096), 0);
			KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, lpn * 2, read_buf), 0);
			KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf, 4096);
			KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, lpn * 2 + 1, read_buf), 0);
			KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf + 4096, 4096);
		}
		KUNIT_EXPECT_EQ(test, sf->read_page_calls, before_reads);
	}

	/* Batch failure fallback: read_pages() returns -EIO, read() uses read_page(). */
	{
		const u32 pref_fail[4] = { 10, 11, 12, 13 };

		sf->fail_read_pages = true;
		apple_yaftl_prefetch(yaftl, pref_fail, ARRAY_SIZE(pref_fail));
		before_reads = sf->read_page_calls;
		for (lpn = 5; lpn <= 6; lpn++) {
			synth_fill_user_page(expected_buf, lpn);
			KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, lpn * 2, read_buf), 0);
			KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf, 4096);
			KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, lpn * 2 + 1, read_buf), 0);
			KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf + 4096, 4096);
		}
		KUNIT_EXPECT_EQ(test, sf->read_page_calls, before_reads + 2U);
	}

	/* Unmapped LPN reads back as all zeroes. */
	memset(expected_buf, 0, 4096);
	memset(read_buf, 0x5a, 4096);
	KUNIT_EXPECT_EQ(test, apple_yaftl_read(yaftl, 100, read_buf), 0);
	KUNIT_EXPECT_MEMEQ(test, read_buf, expected_buf, 4096);
}

#define SYNTH_READ_PAGES		40U

static void synth_free_page(void *page)
{
	__free_page(page);
}

/* A request longer than the cache, out of order, with unmapped pages in it. */
static void test_yaftl_read_pages(struct kunit *test)
{
	u32 logical[SYNTH_READ_PAGES];
	struct page *pages[SYNTH_READ_PAGES];
	struct apple_yaftl *yaftl = NULL;
	struct apple_sftl_info info;
	struct apple_ppn provider;
	struct synth_flash *sf;
	u8 *expected, *got;
	unsigned int i;

	sf = synth_build_valid_media(test, &provider);
	expected = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	got = kunit_kzalloc(test, 4096, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, expected);
	KUNIT_ASSERT_NOT_NULL(test, got);
	KUNIT_ASSERT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, yaftl_kunit_free, yaftl), 0);

	for (i = 0; i < SYNTH_READ_PAGES; i++) {
		pages[i] = alloc_page(GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, pages[i]);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, synth_free_page,
								pages[i]), 0);
		memset_page(pages[i], 0, 0x5a, 4096);
		/* LPNs 6..1, odd half first, then unmapped ones. */
		logical[i] = i < 12 ? 13 - i : 200 + i;
	}
	/* In the last, short round: LPNs 2048 and 4096. */
	logical[SYNTH_READ_PAGES - 2] = 2048U * 2 + 1;
	logical[SYNTH_READ_PAGES - 1] = 4096U * 2;

	sf->read_pages_calls = 0;
	KUNIT_ASSERT_EQ(test, apple_yaftl_read_pages(yaftl, logical, pages,
						     SYNTH_READ_PAGES), 0);
	KUNIT_EXPECT_EQ(test, sf->read_pages_calls, 2U);
	KUNIT_EXPECT_FALSE(test, sf->saw_ascending_bus_violation);
	for (i = 0; i < SYNTH_READ_PAGES; i++) {
		memset(expected, 0, APPLE_YAFTL_PAGE_BYTES);
		if (i < 12 || i >= SYNTH_READ_PAGES - 2)
			synth_fill_user_page(expected, logical[i] >> 1);
		memcpy_from_page(got, pages[i], 0, 4096);
		KUNIT_EXPECT_MEMEQ(test, got, expected + (logical[i] & 1U) * 4096, 4096);
	}

	/* A page past the disk or a missing target fails the whole request. */
	apple_yaftl_get_info(yaftl, &info);
	logical[1] = info.disk_pages;
	KUNIT_EXPECT_EQ(test, apple_yaftl_read_pages(yaftl, logical, pages, 2), -EINVAL);
	logical[1] = 2;
	pages[1] = NULL;
	KUNIT_EXPECT_EQ(test, apple_yaftl_read_pages(yaftl, logical, pages, 2), -EINVAL);
}

static void test_yaftl_cx01_selection_and_bounds(struct kunit *test)
{
	struct apple_ppn provider;
	struct synth_flash *sf;
	struct apple_yaftl *yaftl = NULL;
	struct apple_sftl_info info;
	u8 *page_buf;
	u32 base = SYNTH_CTRL_NEW_0 * APPLE_YAFTL_SUBLK_PAGES;
	u32 base1 = SYNTH_CTRL_NEW_1 * APPLE_YAFTL_SUBLK_PAGES;

	page_buf = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, page_buf);

	/* Case 1: CX01 magic present, but spare type lacks 0x20 (PAGETYPE_CXT). */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "CX01", 4);
	put_unaligned_le16(3U, page_buf + 0x5c);
	put_unaligned_le16(1U, page_buf + 0x5e);
	synth_put_vpn_enc(test, sf, synth_keys, base + 0, false, 0, 400,
			  0x00, page_buf);
	synth_put_vpn_enc(test, sf, synth_keys, base + 10, false, 0, 500,
			  0x00, page_buf);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-ENODEV);
	KUNIT_EXPECT_NULL(test, yaftl);

	/* Case 2: Base page -EBADMSG with newer readable CX01 at offset 10 -> recovers! */
	sf = synth_build_valid_media(test, &provider);
	synth_put_vpn_err(test, sf, base + 0, -EBADMSG);
	KUNIT_ASSERT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl), 0);
	KUNIT_ASSERT_NOT_NULL(test, yaftl);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, yaftl_kunit_free, yaftl), 0);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, 500ULL);
	yaftl = NULL;

	/*
	 * Case 3: Base page -EBADMSG with no readable typed CX01 in cb 34, while
	 * cb 35 holds an older CX01 (usn=400) -> must fail closed (-EBADMSG).
	 */
	sf = synth_build_valid_media(test, &provider);
	synth_put_vpn_err(test, sf, base + 0, -EBADMSG);
	synth_put_vpn_err(test, sf, base + 10, -EBADMSG);
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "CX01", 4);
	put_unaligned_le16(3U, page_buf + 0x5c);
	put_unaligned_le16(1U, page_buf + 0x5e);
	synth_put_vpn_enc(test, sf, synth_keys, base1 + 0, false, 0, 400,
			  SYNTH_RAW_PT_CXT, page_buf);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/*
	 * Case 4: Exact offset-aware toc_ppb boundary at cxt_off=10 (1024 pages):
	 * - toc_ppb=506 -> 10 + 2*506 + 3 = 1025 >= 1024 (within global 510) -> -EBADMSG.
	 * - toc_ppb=505 -> 10 + 2*505 + 3 = 1023 < 1024 -> succeeds!
	 */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "CX01", 4);
	put_unaligned_le16(3U, page_buf + 0x5c);
	put_unaligned_le16(506U, page_buf + 0x5e);
	synth_put_vpn_enc(test, sf, synth_keys, base + 10, false, 0, 500,
			  SYNTH_RAW_PT_CXT, page_buf);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	memcpy(page_buf, "CX01", 4);
	put_unaligned_le16(3U, page_buf + 0x5c);
	put_unaligned_le16(505U, page_buf + 0x5e);
	synth_put_vpn_enc(test, sf, synth_keys, base + 10, false, 0, 500,
			  SYNTH_RAW_PT_CXT, page_buf);
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	synth_put_vpn_enc(test, sf, synth_keys, base + 1022, false, 0, 500,
			  0x00, page_buf);
	memset(page_buf, SYNTH_RAW_BLK_FREE, APPLE_YAFTL_PAGE_BYTES);
	page_buf[SYNTH_IDX_CUR_VBLK] = SYNTH_RAW_BLK_I_CURRENT;
	page_buf[SYNTH_IDX_ALLOC_VBLK] = SYNTH_RAW_BLK_I_ALLOCATED;
	page_buf[SYNTH_IDX_GC_VBLK] = SYNTH_RAW_BLK_I_GC;
	synth_put_vpn_enc(test, sf, synth_keys, base + 1023, false, 0, 500,
			  0x00, page_buf);
	KUNIT_ASSERT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl), 0);
	KUNIT_ASSERT_NOT_NULL(test, yaftl);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, yaftl_kunit_free, yaftl), 0);
	yaftl = NULL;

	/*
	 * Case 5: Dense CX01 layout with toc_ppb=40 at offset 10 (tocArray at
	 * 92, blkArray at 93, contiguous payload across 11..91 so binary search
	 * lands at lo=93, 83 pages past the CX01 header > 64). Test both an
	 * older readable usn=400 base and an unreadable (-EBADMSG) base.
	 */
	{
		unsigned int mode, off;

		for (mode = 0; mode < 2; mode++) {
			sf = synth_build_valid_media(test, &provider);
			if (mode == 1)
				synth_put_vpn_err(test, sf, base + 0, -EBADMSG);
			memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
			memcpy(page_buf, "CX01", 4);
			put_unaligned_le16(3U, page_buf + 0x5c);
			put_unaligned_le16(40U, page_buf + 0x5e);
			synth_put_vpn_enc(test, sf, synth_keys, base + 10,
					  false, 0, 500, SYNTH_RAW_PT_CXT,
					  page_buf);
			memset(page_buf, 0x55, APPLE_YAFTL_PAGE_BYTES);
			for (off = 11; off < 92; off++)
				synth_put_vpn_enc(test, sf, synth_keys,
						  base + off, false, 0, 500,
						  0x00, page_buf);
			memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
			synth_put_vpn_enc(test, sf, synth_keys, base + 92,
					  false, 0, 500, 0x00, page_buf);
			memset(page_buf, SYNTH_RAW_BLK_FREE, APPLE_YAFTL_PAGE_BYTES);
			page_buf[SYNTH_IDX_CUR_VBLK] = SYNTH_RAW_BLK_I_CURRENT;
			page_buf[SYNTH_IDX_ALLOC_VBLK] = SYNTH_RAW_BLK_I_ALLOCATED;
			page_buf[SYNTH_IDX_GC_VBLK] = SYNTH_RAW_BLK_I_GC;
			synth_put_vpn_enc(test, sf, synth_keys, base + 93,
					  false, 0, 500, 0x00, page_buf);

			yaftl = NULL;
			KUNIT_ASSERT_EQ(test,
					apple_yaftl_load_with_keys(&provider,
								   synth_keys,
								   &yaftl), 0);
			KUNIT_ASSERT_NOT_NULL(test, yaftl);
			KUNIT_ASSERT_EQ(test,
					kunit_add_action_or_reset(test,
								  yaftl_kunit_free,
								  yaftl), 0);
			apple_yaftl_get_info(yaftl, &info);
			KUNIT_EXPECT_EQ(test, info.checkpoint_sequence, 500ULL);
		}
	}
}

static void test_yaftl_rejects_uncorrectable_and_malformed_index(struct kunit *test)
{
	struct apple_ppn provider;
	struct synth_flash *sf;
	struct apple_yaftl *yaftl = NULL;
	u8 *page_buf;
	u32 base = SYNTH_CTRL_NEW_0 * APPLE_YAFTL_SUBLK_PAGES;
	u32 idx_gc = SYNTH_IDX_GC_VBLK * APPLE_YAFTL_SUBLK_PAGES;
	u32 unlisted = SYNTH_UNLISTED_VBLK * APPLE_YAFTL_SUBLK_PAGES;

	page_buf = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, page_buf);

	/*
	 * Counterexample A (listed block): checkpoint maps slot 1 to an older
	 * VPN while a newer page in the index superblock is -EBADMSG.
	 */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	put_unaligned_le32(idx_gc + 19, page_buf + 4);
	synth_put_vpn_enc(test, sf, synth_keys, base + 14, false, 0, 500,
			  0x00, page_buf);
	synth_put_vpn_err(test, sf, idx_gc + 20, -EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/*
	 * Counterexample B (listed block): checkpoint leaves slot 1 unmapped
	 * while its index page is -EBADMSG.
	 */
	sf = synth_build_valid_media(test, &provider);
	synth_put_vpn_err(test, sf, idx_gc + 19, -EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/*
	 * Counterexample C (unlisted BLK_FREE block, older checkpoint mapping):
	 * post-checkpoint index block has off=0 erased, valid index on bank 1
	 * (off=1), and -EBADMSG at off=2 -> row-0 discovery finds it and fails.
	 */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	put_unaligned_le32(idx_gc + 19, page_buf + 4);
	synth_put_vpn_enc(test, sf, synth_keys, base + 14, false, 0, 500,
			  0x00, page_buf);
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	synth_put_vpn_enc(test, sf, synth_keys, unlisted + 1, false, 1, 526,
			  SYNTH_RAW_PT_INDEX, page_buf);
	synth_put_vpn_err(test, sf, unlisted + 2, -EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/*
	 * Counterexample D (unlisted BLK_FREE block, unmapped checkpoint slot):
	 * off=0 is -EBADMSG and off=1..7 are erased -> fails closed (-EBADMSG).
	 */
	sf = synth_build_valid_media(test, &provider);
	synth_put_vpn_err(test, sf, unlisted + 0, -EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/*
	 * Counterexample E: malformed index page with out-of-range TOC slot
	 * (lpn=3 >= toc_arr_len=3) -> propagates -ERANGE instead of suppressing.
	 */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0xff, APPLE_YAFTL_PAGE_BYTES);
	synth_put_vpn_enc(test, sf, synth_keys, idx_gc + 20, false, 3, 527,
			  SYNTH_RAW_PT_INDEX, page_buf);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-ERANGE);
	KUNIT_EXPECT_NULL(test, yaftl);
}

static void test_yaftl_rejects_invalid_lwvm_partition_range(struct kunit *test)
{
	struct apple_ppn provider;
	struct synth_flash *sf;
	struct apple_yaftl *yaftl = NULL;
	u8 *page_buf;
	u32 data_base = SYNTH_DATA_VBLK * APPLE_YAFTL_SUBLK_PAGES;

	page_buf = kunit_kzalloc(test, APPLE_YAFTL_PAGE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, page_buf);

	/* Matching CRC-valid replicas with begin >= end -> must reject (-EBADMSG). */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	synth_build_lwvm_header(page_buf, SYNTH_MEDIA_BYTES, 65536ULL, 65536ULL);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + 0, true, 0, 530,
			  SYNTH_RAW_PT_LBN, page_buf);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + SYNTH_BACKUP_LPN,
			  true, SYNTH_BACKUP_LPN, 537, SYNTH_RAW_PT_LBN, page_buf);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);

	/* Matching CRC-valid replicas with end > media_bytes -> must reject (-EBADMSG). */
	sf = synth_build_valid_media(test, &provider);
	memset(page_buf, 0, APPLE_YAFTL_PAGE_BYTES);
	synth_build_lwvm_header(page_buf, SYNTH_MEDIA_BYTES, 65536ULL,
				SYNTH_MEDIA_BYTES + 4096ULL);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + 0, true, 0, 530,
			  SYNTH_RAW_PT_LBN, page_buf);
	synth_put_vpn_enc(test, sf, synth_keys + 16, data_base + SYNTH_BACKUP_LPN,
			  true, SYNTH_BACKUP_LPN, 537, SYNTH_RAW_PT_LBN, page_buf);
	KUNIT_EXPECT_EQ(test, apple_yaftl_load_with_keys(&provider, synth_keys, &yaftl),
			-EBADMSG);
	KUNIT_EXPECT_NULL(test, yaftl);
}

static struct kunit_case apple_sftl_yaftl_test_cases[] = {
	KUNIT_CASE(test_lfsr_iv_vectors),
	KUNIT_CASE(test_geom_init),
	KUNIT_CASE(test_v2p),
	KUNIT_CASE(test_vsvfl_parse_and_remap),
	KUNIT_CASE(test_replay_engine),
	KUNIT_CASE(test_yaftl_synthetic_mount_and_prefetch),
	KUNIT_CASE(test_yaftl_read_pages),
	KUNIT_CASE(test_yaftl_cx01_selection_and_bounds),
	KUNIT_CASE(test_yaftl_rejects_uncorrectable_and_malformed_index),
	KUNIT_CASE(test_yaftl_rejects_invalid_lwvm_partition_range),
	{}
};

/* The same cases again: KUnit keeps results in the array. */
static struct kunit_case apple_sftl_yaftl_sandisk_cases[] = {
	KUNIT_CASE(test_lfsr_iv_vectors),
	KUNIT_CASE(test_geom_init),
	KUNIT_CASE(test_v2p),
	KUNIT_CASE(test_vsvfl_parse_and_remap),
	KUNIT_CASE(test_replay_engine),
	KUNIT_CASE(test_yaftl_synthetic_mount_and_prefetch),
	KUNIT_CASE(test_yaftl_read_pages),
	KUNIT_CASE(test_yaftl_cx01_selection_and_bounds),
	KUNIT_CASE(test_yaftl_rejects_uncorrectable_and_malformed_index),
	KUNIT_CASE(test_yaftl_rejects_invalid_lwvm_partition_range),
	{}
};

static int synth_toshiba_init(struct kunit_suite *suite)
{
	synth_geom = &synth_toshiba;
	return 0;
}

static int synth_sandisk_init(struct kunit_suite *suite)
{
	synth_geom = &synth_sandisk;
	return 0;
}

static struct kunit_suite apple_sftl_yaftl_toshiba_suite = {
	.name = "apple-sftl-yaftl-toshiba",
	.suite_init = synth_toshiba_init,
	.test_cases = apple_sftl_yaftl_test_cases,
};

static struct kunit_suite apple_sftl_yaftl_sandisk_suite = {
	.name = "apple-sftl-yaftl-sandisk",
	.suite_init = synth_sandisk_init,
	.test_cases = apple_sftl_yaftl_sandisk_cases,
};

kunit_test_suites(&apple_sftl_yaftl_toshiba_suite,
		  &apple_sftl_yaftl_sandisk_suite);

MODULE_DESCRIPTION("KUnit tests for Apple VSVFL/YAFTL read-only backend");
MODULE_LICENSE("GPL");

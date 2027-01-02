// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the YAFTL writer on a model flash, after Project
 * Cascadia's k93yaftl-sim.c: the writer runs against a flash whose programs
 * and erases can fail, and a model of iOS's restore (k93-nand-write.md 6) is
 * replayed over the flash at power cuts. No logical page may ever be
 * restored wrong, iOS's pages have to stay where they were, nothing outside
 * Linux's partitions and the LwVM header may be written, and the free
 * superblocks iOS needs have to stay free.
 *
 * The flash is the package's own geometry with 67 superblocks in use. Its
 * pages are programmed once, in order within each block. LwVM chunks are
 * 64 KiB: LPNs 2048-4095 and 4096-6143 are two Linux partitions, the rest
 * is iOS's.
 */
#include <crypto/skcipher.h>
#include <kunit/test.h>
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "apple-sftl-lwvm.h"
#include "apple-sftl-yaftl.h"

#define W_ST_GOOD		0x40U
#define W_ST_ERASED		0x49U

/* On-media literals of their own, not the production macros. */
#define W_T_INDEX		0x04U
#define W_T_BTOC		0x08U
#define W_T_USER		0x10U
#define W_T_CXT			0x20U
#define W_T_VFL			0x80U
#define W_SB_PAGES		1024U
#define W_USER_PAGES		1023U
#define W_PAGE			8192U
#define W_KEEP			32U

#define W_NONE			0xffffffffU
#define W_USABLE		67U
#define W_PAGES			(W_USABLE * W_SB_PAGES)
#define W_MEDIA			(64ULL << 20)
#define W_LPNS			8192U
#define W_BACKUP_LPN		7U
#define W_TOC_PAGES		4U
#define W_FIRST_SB		10U	/* below: the blocks no FTL page may use */
#define W_CTRL_SB		12U
#define W_INDEX_SB		15U
#define W_IOS_SB		20U	/* 20-23 iOS, 24-27 an older Linux session, 28 mixed */
#define W_OLD_SB		24U
#define W_MIXED_SB		28U
#define W_CXT_OFF		11U
#define W_CXT_USN		1000U
#define W_LINUX_LPN		2048U
#define W_LINUX_LPNS		4096U

static const struct apple_yaftl_geom w_toshiba = {
	.ces = 4, .banks = 8, .blocks_per_ce = 4100, .pages_per_block = 128,
};

static const struct apple_yaftl_geom w_sandisk = {
	.ces = 2, .banks = 4, .blocks_per_ce = 4096, .pages_per_block = 256,
};

static const struct apple_yaftl_geom *w_geom = &w_toshiba;

static const u8 w_keys[APPLE_YAFTL_WHITEN_BYTES] = {
	0x51, 0x0e, 0x52, 0x7f, 0xad, 0xe6, 0x82, 0xd1,
	0x9b, 0x05, 0x68, 0x8c, 0x2b, 0x3e, 0x6c, 0x1f,
	0x1f, 0x83, 0xd9, 0xab, 0xfb, 0x41, 0xbd, 0x6b,
	0x5b, 0xe0, 0xcd, 0x19, 0x13, 0x7e, 0x21, 0x79,
};

enum { W_ERASED = 0, W_PROGRAMMED, W_TORN };

struct wpage {
	u8 st;
	bool known;	/* version holds what the head decrypts to */
	u8 oob[APPLE_YAFTL_META_BYTES];
	u8 head[16];
	u32 version;
	u8 *body;	/* the whole page; NULL: head, then the filler */
};

struct wsim {
	struct kunit *test;
	struct wpage *pg;
	struct wpage bbt[APPLE_YAFTL_MAX_CES];
	u8 *filler;
	u8 *cbuf;
	struct crypto_skcipher *tfm[2];	/* system key, user key */
	struct skcipher_request *req[2];
	u32 *btoc;		/* a closed superblock's table, decrypted */
	bool has_btoc[W_USABLE];
	bool protected[W_USABLE];	/* never erased, never programmed */
	u32 *ver;		/* the last version written of each LPN */
	u32 *amb;		/* a version whose write failed */
	u32 *ios_at;		/* iOS's pages: where they have to stay */
	u32 *map;		/* scratch: what iOS's restore finds */
	struct apple_sftl_lwvm_fence fence;
	u32 rnd;
	u32 failrate, erase_failrate, cutrate;
	bool armed;
	u32 marker_vpn;
	bool marker_seen;
	bool header_ok;		/* the test is writing the LwVM header */
	bool fail_btoc;		/* the next table of contents does not program */
	unsigned int bad, checks, progs, pfail, erases, efail, min_free;
};

static void wsim_bad(struct wsim *ws, const char *what, u32 a, u32 b)
{
	if (ws->bad++ < 12)
		kunit_err(ws->test, "model flash: %s (%u, %u)\n", what, a, b);
}

static u32 wsim_rnd(struct wsim *ws)
{
	ws->rnd ^= ws->rnd << 13;
	ws->rnd ^= ws->rnd >> 17;
	ws->rnd ^= ws->rnd << 5;
	return ws->rnd;
}

static int wsim_crypt(struct wsim *ws, unsigned int key, u32 iv_seed,
		      const u8 *in, u8 *out, unsigned int len, bool encrypt)
{
	DECLARE_CRYPTO_WAIT(wait);
	struct scatterlist sg;
	u8 iv[16];
	int err;

	apple_yaftl_lfsr_iv(iv_seed, iv);
	memcpy(ws->cbuf, in, len);
	sg_init_one(&sg, ws->cbuf, len);
	skcipher_request_set_callback(ws->req[key], CRYPTO_TFM_REQ_MAY_SLEEP,
				      crypto_req_done, &wait);
	skcipher_request_set_crypt(ws->req[key], &sg, &sg, len, iv);
	err = crypto_wait_req(encrypt ? crypto_skcipher_encrypt(ws->req[key]) :
					crypto_skcipher_decrypt(ws->req[key]), &wait);
	if (!err)
		memcpy(out, ws->cbuf, len);
	return err;
}

/* Page addresses: the vendor layout of the kernel's reader, no remapping. */
static u32 wsim_vpn(unsigned int bus, unsigned int cau, unsigned int block,
		    unsigned int page)
{
	u32 pce = cau * APPLE_YAFTL_BUSES + bus;
	u32 vbank = pce + (block & 1U ? w_geom->ces : 0);

	if (block >= 2U * W_USABLE || page >= w_geom->pages_per_block ||
	    pce >= w_geom->ces)
		return W_NONE;
	return ((block / 2U) * w_geom->pages_per_block + page) * w_geom->banks + vbank;
}

static void wsim_phys(u32 vpn, u32 *pce, u32 *block, u32 *page)
{
	u32 vbank = vpn % w_geom->banks, vpage = vpn / w_geom->banks;

	*pce = vbank % w_geom->ces;
	*block = 2U * (vpage / w_geom->pages_per_block) + (vbank >= w_geom->ces);
	*page = vpage % w_geom->pages_per_block;
}

static u32 wsim_row(u32 vpn)
{
	u32 pce, block, page;

	wsim_phys(vpn, &pce, &block, &page);
	return block * w_geom->pages_per_block + page;
}

static void wsim_read_out(const struct wsim *ws, const struct wpage *p, u8 *data)
{
	if (p->body) {
		memcpy(data, p->body, W_PAGE);
	} else {
		memcpy(data, ws->filler, W_PAGE);
		memcpy(data, p->head, sizeof(p->head));
	}
}

static void wsim_store(struct wsim *ws, struct wpage *p, const u8 *data,
		       const u8 *oob)
{
	p->st = W_PROGRAMMED;
	p->known = false;
	memcpy(p->oob, oob, APPLE_YAFTL_META_BYTES);
	memcpy(p->head, data, sizeof(p->head));
	p->body = NULL;
	if (memcmp(data + sizeof(p->head), ws->filler + sizeof(p->head),
		   W_PAGE - sizeof(p->head))) {
		p->body = kmemdup(data, W_PAGE, GFP_KERNEL);
		if (!p->body)
			wsim_bad(ws, "out of memory", 0, 0);
	}
}

static int wsim_read_page(void *priv, unsigned int bus, unsigned int cau,
			  unsigned int block, unsigned int page, bool context,
			  u8 *data, u8 *oob, u8 *status)
{
	struct wsim *ws = priv;
	u32 vpn = wsim_vpn(bus, cau, block, page);
	const struct wpage *p = NULL;

	if (context)
		return -EINVAL;
	if (vpn != W_NONE)
		p = &ws->pg[vpn];
	else if (block == w_geom->blocks_per_ce - 1 && !page)
		p = &ws->bbt[cau * APPLE_YAFTL_BUSES + bus];
	if (p && p->st == W_TORN) {
		memset(data, 0, W_PAGE);
		memset(oob, 0, APPLE_YAFTL_META_BYTES);
		*status = 0;
		return -EBADMSG;
	}
	if (!p || p->st == W_ERASED) {
		memset(data, 0xff, W_PAGE);
		memset(oob, 0xff, APPLE_YAFTL_META_BYTES);
		*status = W_ST_ERASED;
		return 0;
	}
	wsim_read_out(ws, p, data);
	memcpy(oob, p->oob, APPLE_YAFTL_META_BYTES);
	*status = W_ST_GOOD;
	return 0;
}

static bool wsim_lpn_linux(u32 lpn)
{
	return lpn >= W_LINUX_LPN && lpn < W_LINUX_LPN + W_LINUX_LPNS;
}

/* Every bank's first page erased, as the writer has to find a superblock. */
static bool wsim_sb_free(const struct wsim *ws, u32 sb)
{
	u32 bank;

	if (sb < W_FIRST_SB || (sb >= W_CTRL_SB && sb < W_CTRL_SB + 3))
		return false;
	for (bank = 0; bank < w_geom->banks; bank++)
		if (ws->pg[sb * W_SB_PAGES + bank].st != W_ERASED)
			return false;
	return true;
}

static unsigned int wsim_free_count(const struct wsim *ws)
{
	unsigned int n = 0;
	u32 sb;

	for (sb = 0; sb < W_USABLE; sb++)
		n += wsim_sb_free(ws, sb);
	return n;
}

static void wsim_check(struct wsim *ws, const char *when);

static void wsim_maybe_cut(struct wsim *ws)
{
	if (ws->armed && ws->cutrate && wsim_rnd(ws) % ws->cutrate == 0)
		wsim_check(ws, "power cut");
}

/* What a program may be, and where: everything else is a finding. */
static void wsim_program_rules(struct wsim *ws, u32 vpn, const u8 *data,
			       const u8 *oob)
{
	u32 sb = vpn / W_SB_PAGES, off = vpn % W_SB_PAGES;
	u32 lpn = get_unaligned_le32(oob), usn = get_unaligned_le32(oob + 4);

	if (oob[9] == W_T_CXT) {
		/* Only iOS's marker: the page after its context, its next usn. */
		if (vpn != ws->marker_vpn || ws->marker_seen || lpn ||
		    usn != W_CXT_USN + 1 || oob[8])
			wsim_bad(ws, "a context page that is not the marker", vpn, usn);
		if (ws->progs || ws->erases)
			wsim_bad(ws, "the marker was not the first change", vpn, ws->progs);
		ws->marker_seen = true;
		return;
	}
	if (!ws->marker_seen)
		wsim_bad(ws, "a program before iOS's context was invalidated", vpn, 0);
	if (sb < W_FIRST_SB || ws->protected[sb]) {
		wsim_bad(ws, "a program in a superblock that is not Linux's", vpn, sb);
		return;
	}
	if (!off && wsim_free_count(ws) <= W_KEEP)
		wsim_bad(ws, "one of the last free superblocks was taken", sb,
			 wsim_free_count(ws));
	if (oob[9] == W_T_USER) {
		if (off >= W_USER_PAGES || oob[8] || usn <= W_CXT_USN + 1)
			wsim_bad(ws, "a user page in the wrong place", vpn, usn);
		if (!wsim_lpn_linux(lpn) &&
		    !(ws->header_ok && (!lpn || lpn == W_BACKUP_LPN)))
			wsim_bad(ws, "a page of a partition Linux does not own", vpn, lpn);
		if (off && (ws->pg[vpn - 1].st != W_PROGRAMMED ||
			    get_unaligned_le32(ws->pg[vpn - 1].oob + 4) != usn))
			wsim_bad(ws, "a page after a hole, or with another usn", vpn, usn);
	} else if (oob[9] == W_T_BTOC) {
		u32 *toc = ws->btoc + sb * W_USER_PAGES, i;

		if (off != W_USER_PAGES || lpn || usn || oob[8])
			wsim_bad(ws, "a table of contents in the wrong place", vpn, off);
		if (wsim_crypt(ws, 0, wsim_row(vpn), data, ws->cbuf, W_PAGE, false))
			wsim_bad(ws, "crypto", vpn, 0);
		for (i = 0; i < W_PAGE / 4; i++) {
			u32 l = get_unaligned_le32(ws->cbuf + i * 4);
			const struct wpage *p = &ws->pg[sb * W_SB_PAGES + i];

			if (i >= W_USER_PAGES) {
				if (l != W_NONE)
					wsim_bad(ws, "bytes after the table's list", vpn, i);
				continue;
			}
			/* iOS panics on an entry whose page holds another LPN. */
			if (p->st != W_PROGRAMMED || p->oob[9] != W_T_USER ||
			    get_unaligned_le32(p->oob) != l)
				wsim_bad(ws, "a table entry that is not its page", vpn, i);
			toc[i] = l;
		}
		ws->has_btoc[sb] = true;
	} else {
		wsim_bad(ws, "a page type the writer must not write", vpn, oob[9]);
	}
}

static int wsim_program_page(void *priv, unsigned int bus, unsigned int cau,
			     unsigned int block, unsigned int page,
			     const u8 *data, const u8 *oob)
{
	struct wsim *ws = priv;
	u32 vpn = wsim_vpn(bus, cau, block, page);
	struct wpage *p;

	wsim_maybe_cut(ws);
	if (vpn == W_NONE || block < 20) {
		wsim_bad(ws, "a program outside the FTL's blocks", block, page);
		return -EIO;
	}
	p = &ws->pg[vpn];
	if (p->st != W_ERASED) {
		wsim_bad(ws, "a program of a page that is not erased", vpn, p->st);
		return -EIO;
	}
	if (page && ws->pg[vpn - w_geom->banks].st == W_ERASED)
		wsim_bad(ws, "a page programmed before the one under it", vpn, page);
	wsim_program_rules(ws, vpn, data, oob);
	ws->progs++;
	if (ws->fail_btoc && oob[9] == W_T_BTOC) {
		ws->fail_btoc = false;
		ws->has_btoc[vpn / W_SB_PAGES] = false;
		p->st = W_TORN;
		ws->pfail++;
		return -EIO;
	}
	if (ws->armed && ws->failrate && wsim_rnd(ws) % ws->failrate == 0) {
		if (oob[9] == W_T_BTOC)
			ws->has_btoc[vpn / W_SB_PAGES] = false;
		p->st = W_TORN;
		ws->pfail++;
		return -EIO;
	}
	wsim_store(ws, p, data, oob);
	return 0;
}

static int wsim_erase_block(void *priv, unsigned int bus, unsigned int cau,
			    unsigned int block)
{
	struct wsim *ws = priv;
	u32 vpn = wsim_vpn(bus, cau, block, 0), page;

	wsim_maybe_cut(ws);
	if (vpn == W_NONE || block < 20 || vpn / W_SB_PAGES < W_FIRST_SB ||
	    ws->protected[vpn / W_SB_PAGES]) {
		wsim_bad(ws, "an erase of a block that is not Linux's", block, cau);
		return -EIO;
	}
	if (!ws->marker_seen)
		wsim_bad(ws, "an erase before iOS's context was invalidated", block, 0);
	if (ws->armed && ws->erase_failrate &&
	    wsim_rnd(ws) % ws->erase_failrate == 0) {
		ws->efail++;
		return -EIO;	/* the block as it was */
	}
	for (page = 0; page < w_geom->pages_per_block; page++) {
		struct wpage *p = &ws->pg[wsim_vpn(bus, cau, block, page)];

		kfree(p->body);
		memset(p, 0, sizeof(*p));
	}
	ws->has_btoc[vpn / W_SB_PAGES] = false;
	ws->erases++;
	return 0;
}

static const struct apple_ppn_ops wsim_ops = {
	.program_page = wsim_program_page,
	.program_erased_page = wsim_program_page,
	.read_page = wsim_read_page,
	.erase_block = wsim_erase_block,
};

static const struct apple_ppn_ops wsim_ro_ops = {
	.read_page = wsim_read_page,
};

struct wsim_sb {
	u32 sb;
	u32 usn;
};

static int wsim_sb_cmp(const void *a, const void *b)
{
	const struct wsim_sb *x = a, *y = b;

	return x->usn > y->usn ? -1 : x->usn < y->usn;
}

static void wsim_take(struct wsim *ws, u32 lpn, u32 vpn)
{
	if (lpn < W_LPNS && ws->map[lpn] == W_NONE)
		ws->map[lpn] = vpn;
}

/*
 * iOS's restore over the model (k93-nand-write.md 6, k93yaftl-sim.c
 * sim_restore()): data superblocks by the usn of their first readable page,
 * newest first; each through its table of contents if it has one, else page
 * by page, the newest only up to its first hole; the first sighting of an
 * LPN wins.
 */
static void wsim_restore(struct wsim *ws)
{
	struct wsim_sb list[W_USABLE];
	unsigned int n = 0, i;
	u32 sb;
	int off;

	memset(ws->map, 0xff, W_LPNS * sizeof(u32));
	for (sb = W_FIRST_SB; sb < W_USABLE; sb++) {
		const struct wpage *p = NULL;
		u32 k;

		if (sb >= W_CTRL_SB && sb < W_CTRL_SB + 3)
			continue;
		for (k = 0; k < W_USER_PAGES; k++) {
			p = &ws->pg[sb * W_SB_PAGES + k];
			if (p->st != W_TORN)
				break;
		}
		if (k == W_USER_PAGES || p->st != W_PROGRAMMED ||
		    p->oob[9] != W_T_USER)
			continue;
		list[n].sb = sb;
		list[n++].usn = get_unaligned_le32(p->oob + 4);
	}
	sort(list, n, sizeof(list[0]), wsim_sb_cmp, NULL);
	for (i = 1; i < n; i++)
		if (list[i].usn == list[i - 1].usn)
			wsim_bad(ws, "two superblocks with one usn", list[i].sb,
				 list[i - 1].sb);
	for (i = 0; i < n; i++) {
		u32 base = list[i].sb * W_SB_PAGES;
		const struct wpage *last = &ws->pg[base + W_USER_PAGES];

		if (last->st == W_PROGRAMMED && last->oob[9] == W_T_BTOC) {
			const u32 *toc = ws->btoc + list[i].sb * W_USER_PAGES;

			if (!ws->has_btoc[list[i].sb])
				wsim_bad(ws, "a table the model never saw", list[i].sb, 0);
			for (off = W_USER_PAGES - 1; off >= 0; off--)
				wsim_take(ws, toc[off], base + off);
		} else if (!i) {
			u32 wp = 0;

			while (wp < W_USER_PAGES &&
			       ws->pg[base + wp].st == W_PROGRAMMED &&
			       ws->pg[base + wp].oob[9] == W_T_USER)
				wp++;
			for (off = (int)wp - 1; off >= 0; off--)
				wsim_take(ws, get_unaligned_le32(ws->pg[base + off].oob),
					  base + off);
		} else {
			for (off = W_USER_PAGES - 1; off >= 0; off--)
				if (ws->pg[base + off].st == W_PROGRAMMED &&
				    ws->pg[base + off].oob[9] == W_T_USER)
					wsim_take(ws,
						  get_unaligned_le32(ws->pg[base + off].oob),
						  base + off);
		}
	}
}

static void wsim_head(u8 head[16], u32 lpn, u32 version)
{
	memcpy(head, "GCSM", 4);
	put_unaligned_le32(lpn, head + 4);
	put_unaligned_le32(version, head + 8);
	put_unaligned_le32(~lpn, head + 12);
}

/* The version a page holds: its first 16 bytes decrypted. */
static int wsim_page_version(struct wsim *ws, u32 vpn, u32 lpn, u32 *version)
{
	struct wpage *p = &ws->pg[vpn];
	u8 head[16], want[16];

	if (p->st != W_PROGRAMMED || p->oob[9] != W_T_USER ||
	    get_unaligned_le32(p->oob) != lpn)
		return -EBADMSG;
	if (!p->known) {
		if (wsim_crypt(ws, 1, lpn, p->head, head, 16, false))
			return -EIO;
		p->version = get_unaligned_le32(head + 8);
		wsim_head(want, lpn, p->version);
		if (memcmp(head, want, sizeof(head)))
			return -EBADMSG;
		p->known = true;
	}
	*version = p->version;
	return 0;
}

/* A power cut here: what iOS's restore makes of the flash. */
static void wsim_check(struct wsim *ws, const char *when)
{
	bool was = ws->armed;
	unsigned int nfree;
	u32 lpn, v;

	ws->armed = false;
	ws->checks++;
	wsim_restore(ws);
	for (lpn = 0; lpn < W_LPNS; lpn++) {
		if (ws->ios_at[lpn] != W_NONE) {
			if (ws->map[lpn] != ws->ios_at[lpn] && ws->bad++ < 12)
				kunit_err(ws->test, "%s, check %u: iOS's LPN %u restored at %u, not %u\n",
					  when, ws->checks, lpn, ws->map[lpn],
					  ws->ios_at[lpn]);
		} else if (ws->ver[lpn] || ws->amb[lpn]) {
			/* Never written: only a write that failed may be there. */
			if (ws->map[lpn] == W_NONE && !ws->ver[lpn])
				continue;
			if ((ws->map[lpn] == W_NONE ||
			     wsim_page_version(ws, ws->map[lpn], lpn, &v) ||
			     (v != ws->ver[lpn] && v != ws->amb[lpn])) &&
			    ws->bad++ < 12)
				kunit_err(ws->test, "%s, check %u: LPN %u restored wrong (vpn %u), written version %u\n",
					  when, ws->checks, lpn, ws->map[lpn],
					  ws->ver[lpn]);
		}
	}
	nfree = wsim_free_count(ws);
	if (nfree < ws->min_free)
		ws->min_free = nfree;
	if (nfree < W_KEEP)
		wsim_bad(ws, "fewer free superblocks than iOS needs", nfree, W_KEEP);
	ws->armed = was;
}

static void wsim_put(struct wsim *ws, u32 vpn, unsigned int key, u32 iv_seed,
		     u32 lpn, u32 usn, u8 type, const u8 *plain)
{
	u8 oob[APPLE_YAFTL_META_BYTES];
	u8 *enc = ws->cbuf;

	memset(oob, 0xff, sizeof(oob));
	put_unaligned_le32(lpn, oob);
	put_unaligned_le32(usn, oob + 4);
	oob[8] = 0;
	oob[9] = type;
	KUNIT_ASSERT_EQ(ws->test, wsim_crypt(ws, key, iv_seed, plain, enc, W_PAGE, true), 0);
	KUNIT_ASSERT_LT(ws->test, vpn, W_PAGES);
	wsim_store(ws, &ws->pg[vpn], enc, oob);
}

/* A user page that holds nothing but its version: the head alone. */
static void wsim_put_user(struct wsim *ws, u32 vpn, u32 lpn, u32 usn, u32 version)
{
	struct wpage *p = &ws->pg[vpn];
	u8 head[16];

	wsim_head(head, lpn, version);
	KUNIT_ASSERT_EQ(ws->test, wsim_crypt(ws, 1, lpn, head, p->head, 16, true), 0);
	p->st = W_PROGRAMMED;
	p->body = NULL;
	memset(p->oob, 0xff, sizeof(p->oob));
	put_unaligned_le32(lpn, p->oob);
	put_unaligned_le32(usn, p->oob + 4);
	p->oob[8] = 0;
	p->oob[9] = W_T_USER;
}

static void wsim_build_vsvfl(u8 *raw, u16 usable)
{
	static const u16 cxt_blks[4] = { 16, 17, 18, 19 };
	u32 sum = 0, xsum = 0;
	unsigned int i;

	memset(raw, 0, W_PAGE);
	put_unaligned_le32(10, raw);
	put_unaligned_le32(~10U, raw + 4);
	put_unaligned_le32(1, raw + 8);
	for (i = 0; i < APPLE_YAFTL_RSVD_MAP_ENTRIES; i++)
		put_unaligned_le16(0xffff, raw + 0x26 + i * 2);
	for (i = 0; i < 4; i++)
		put_unaligned_le16(cxt_blks[i], raw + 0x68e + i * 2);
	put_unaligned_le16(usable, raw + 0x696);
	put_unaligned_le16(2000, raw + 0x698);
	for (i = 0; i < 3; i++)
		put_unaligned_le16(W_CTRL_SB + i, raw + 0x69a + i * 2);
	put_unaligned_le32(0x00150011U, raw + 0x6da);
	put_unaligned_le32(2, raw + 0x7f4);
	for (i = 0; i < 510; i++) {
		u32 w = get_unaligned_le32(raw + i * 4);

		sum += w;
		xsum ^= w;
	}
	put_unaligned_le32(sum + 0xaabbccddU, raw + 0x7f8);
	put_unaligned_le32(xsum ^ 0xaabbccddU, raw + 0x7fc);
}

static void wsim_build_lwvm(u8 *hdr)
{
	static const u8 sig[16] = {
		0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
		0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b,
	};
	static const u8 zero[4];
	unsigned int k;
	u32 crc;

	memset(hdr, 0, 4096);
	memcpy(hdr, sig, sizeof(sig));
	put_unaligned_le64(W_MEDIA, hdr + 0x20);
	put_unaligned_le32(1, hdr + 0x28);
	put_unaligned_le64(65536, hdr + 0x200 + 32);
	put_unaligned_le64(W_MEDIA, hdr + 0x200 + 40);
	put_unaligned_le16(0xf000, hdr + 0x800);
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(k - 1, hdr + 0x800 + k * 2);
	crc = crc32_le(~0U, hdr, 0x2c);
	crc = crc32_le(crc, zero, sizeof(zero));
	crc = crc32_le(crc, hdr + 0x30, 4096 - 0x30);
	put_unaligned_le32(~crc, hdr + 0x2c);
}

/* A full superblock as someone else left it, with its table of contents. */
static void wsim_prefill(struct wsim *ws, u32 sb, const u32 *lpns, u32 usn,
			 bool ios, u8 *page)
{
	u32 *toc = ws->btoc + sb * W_USER_PAGES, i;

	memset(page, 0xff, W_PAGE);
	for (i = 0; i < W_USER_PAGES; i++) {
		u32 lpn = lpns[i], version = 0;

		if (!ios && wsim_lpn_linux(lpn))
			version = ++ws->ver[lpn];
		wsim_put_user(ws, sb * W_SB_PAGES + i, lpn, usn, version);
		put_unaligned_le32(lpn, page + i * 4);
		toc[i] = lpn;
	}
	wsim_put(ws, sb * W_SB_PAGES + W_USER_PAGES, 0,
		 wsim_row(sb * W_SB_PAGES + W_USER_PAGES), 0, 0, W_T_BTOC, page);
	ws->has_btoc[sb] = true;
	ws->protected[sb] = ios;
}

static void wsim_free(void *ptr)
{
	struct wsim *ws = ptr;
	u32 i;

	if (ws->pg)
		for (i = 0; i < W_PAGES; i++)
			kfree(ws->pg[i].body);
	for (i = 0; i < APPLE_YAFTL_MAX_CES; i++)
		kfree(ws->bbt[i].body);
	for (i = 0; i < 2; i++) {
		if (ws->req[i])
			skcipher_request_free(ws->req[i]);
		if (!IS_ERR_OR_NULL(ws->tfm[i]))
			crypto_free_skcipher(ws->tfm[i]);
	}
	vfree(ws->pg);
	vfree(ws->btoc);
	vfree(ws->ver);
	vfree(ws->amb);
	vfree(ws->ios_at);
	vfree(ws->map);
	kfree(ws->filler);
	kfree(ws->cbuf);
	kfree(ws);
}

/*
 * A flash as iOS left it after a clean shutdown: the VSVFL contexts, an
 * older context with its marker and the valid one after it, index pages
 * that map what the data superblocks hold, iOS's superblocks, those of an
 * older Linux session (later ones overwriting earlier ones), and one that
 * mixes both. @cxt_pages is the page count the context's header states.
 * Without @old_session as many superblocks are free as the writer wants
 * before it gives any back; @occupy of them are then taken away.
 */
static struct wsim *wsim_build(struct kunit *test, struct apple_ppn *provider,
			       u32 cxt_pages, bool old_session, u32 occupy)
{
	u32 base = W_CTRL_SB * W_SB_PAGES, i, k, lpn, pce, *lpns;
	struct wsim *ws;
	u8 *page;

	ws = kzalloc_obj(*ws);
	KUNIT_ASSERT_NOT_NULL(test, ws);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, wsim_free, ws), 0);
	ws->test = test;
	ws->rnd = 0x2545f491U;
	ws->min_free = W_USABLE;
	ws->pg = vzalloc(array_size(W_PAGES, sizeof(*ws->pg)));
	ws->btoc = vzalloc(array_size(W_USABLE * W_USER_PAGES, sizeof(u32)));
	ws->ver = vzalloc(W_LPNS * sizeof(u32));
	ws->amb = vzalloc(W_LPNS * sizeof(u32));
	ws->ios_at = vmalloc(W_LPNS * sizeof(u32));
	ws->map = vmalloc(W_LPNS * sizeof(u32));
	ws->filler = kmalloc(W_PAGE, GFP_KERNEL);
	ws->cbuf = kmalloc(W_PAGE, GFP_KERNEL);
	page = kunit_kzalloc(test, W_PAGE, GFP_KERNEL);
	lpns = kunit_kcalloc(test, W_USER_PAGES, sizeof(u32), GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, ws->pg && ws->btoc && ws->ver && ws->amb &&
			  ws->ios_at && ws->map && ws->filler && ws->cbuf &&
			  page && lpns);
	for (i = 0; i < W_PAGE; i++)
		ws->filler[i] = (u8)(i * 29U + (i >> 7) * 113U + 5U);
	for (i = 0; i < 2; i++) {
		ws->tfm[i] = crypto_alloc_skcipher("cbc(aes)", 0, 0);
		KUNIT_ASSERT_FALSE(test, IS_ERR(ws->tfm[i]));
		ws->req[i] = skcipher_request_alloc(ws->tfm[i], GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, ws->req[i]);
		KUNIT_ASSERT_EQ(test, crypto_skcipher_setkey(ws->tfm[i],
							     w_keys + i * 16, 16), 0);
	}

	/* DEVICEINFOBBT in the last block and a VSVFL context in block 16. */
	for (pce = 0; pce < w_geom->ces; pce++) {
		u32 row = (w_geom->blocks_per_ce - 1) * w_geom->pages_per_block;
		u8 oob[APPLE_YAFTL_META_BYTES];
		u32 vpn = wsim_vpn(pce % 2, pce / 2, 16, 0);

		memset(oob, 0xff, sizeof(oob));
		memset(page, 0, W_PAGE);
		memcpy(page, "DEVICEINFOBBT", 13);
		KUNIT_ASSERT_EQ(test, wsim_crypt(ws, 0, row, page, ws->cbuf, W_PAGE, true), 0);
		wsim_store(ws, &ws->bbt[pce], ws->cbuf, oob);
		wsim_build_vsvfl(page, W_USABLE);
		wsim_put(ws, vpn, 0, wsim_row(vpn), 0, 0, W_T_VFL, page);
	}
	/* The slices' and contexts' superblocks are nobody's to take. */
	for (i = 0; i < W_FIRST_SB; i++) {
		memset(page, 0, W_PAGE);
		if (ws->pg[i * W_SB_PAGES].st == W_ERASED)
			wsim_put(ws, i * W_SB_PAGES, 0, wsim_row(i * W_SB_PAGES),
				 0, 0, W_T_VFL, page);
		ws->protected[i] = true;
	}
	for (i = W_CTRL_SB; i <= W_INDEX_SB; i++)
		ws->protected[i] = true;

	/* An older context, invalidated; then the valid one. */
	for (k = 0; k < 2; k++) {
		u32 off = k * W_CXT_OFF, usn = k ? W_CXT_USN : W_CXT_USN - 100;

		for (i = 0; i < 10; i++) {
			memset(page, (u8)(0x30 + i + k), W_PAGE);
			if (!i) {
				memset(page, 0, W_PAGE);
				memcpy(page, "CX01", 4);
				put_unaligned_le32(usn, page + 0x10);
				put_unaligned_le32(k ? cxt_pages : 10, page + 0x2c);
				put_unaligned_le16(W_TOC_PAGES, page + 0x5c);
				put_unaligned_le16(1, page + 0x5e);
			} else if (i == 4) {
				/* Where each index page is. */
				memset(page, 0xff, W_PAGE);
				for (lpn = 0; lpn < W_TOC_PAGES; lpn++)
					put_unaligned_le32(W_INDEX_SB * W_SB_PAGES + lpn,
							   page + lpn * 4);
			} else if (i == 5) {
				memset(page, 0xff, W_PAGE);
				page[W_INDEX_SB] = 0x80;
			}
			wsim_put(ws, base + off + i, 0, wsim_row(base + off + i),
				 0, usn, W_T_CXT, page);
		}
		if (!k) {
			memset(page, 0x32, W_PAGE);
			wsim_put(ws, base + 10, 0, wsim_row(base + 10), 0, usn + 1,
				 W_T_CXT, page);
		}
	}
	ws->marker_vpn = base + W_CXT_OFF + 10;

	/* iOS: LPNs 0-2045 and 6144-8189, the LwVM header and its copy first. */
	for (k = 0; k < 4; k++) {
		for (i = 0; i < W_USER_PAGES; i++)
			lpns[i] = (k < 2 ? 0 : 6144) + (k % 2) * W_USER_PAGES + i;
		wsim_prefill(ws, W_IOS_SB + k, lpns, 100 + 16 * k, true, page);
	}
	memset(page, 0, W_PAGE);
	wsim_build_lwvm(page);
	wsim_put(ws, W_IOS_SB * W_SB_PAGES, 1, 0, 0, 100, W_T_USER, page);
	wsim_put(ws, W_IOS_SB * W_SB_PAGES + W_BACKUP_LPN, 1, W_BACKUP_LPN,
		 W_BACKUP_LPN, 100, W_T_USER, page);
	/* An older Linux session, its later superblocks overwriting earlier ones. */
	for (k = 0; k < 4 && old_session; k++) {
		for (i = 0; i < W_USER_PAGES; i++)
			lpns[i] = W_LINUX_LPN + (k % 2) * 2048 +
				  (k < 2 ? i : (i * 3) % 1500);
		wsim_prefill(ws, W_OLD_SB + k, lpns, 200 + 16 * k, false, page);
	}
	for (i = W_MIXED_SB + 1; occupy; i++, occupy--) {
		memset(page, 0, W_PAGE);
		wsim_put(ws, i * W_SB_PAGES, 0, wsim_row(i * W_SB_PAGES), 0, 0,
			 W_T_VFL, page);
		ws->protected[i] = true;
	}
	/* One superblock that holds pages of both: never Linux's to move. */
	for (i = 0; i < W_USER_PAGES; i++)
		lpns[i] = i % 2 ? 6144 + 1900 + (i % 100) : W_LINUX_LPN + 1600 + i;
	wsim_prefill(ws, W_MIXED_SB, lpns, 300, false, page);
	ws->protected[W_MIXED_SB] = true;

	/* The index pages hold what a restore of this flash finds. */
	wsim_restore(ws);
	for (lpn = 0; lpn < W_LPNS; lpn++)
		ws->ios_at[lpn] = wsim_lpn_linux(lpn) ? W_NONE : ws->map[lpn];
	for (k = 0; k < W_TOC_PAGES; k++) {
		for (i = 0; i < 2048; i++)
			put_unaligned_le32(ws->map[k * 2048 + i], page + i * 4);
		wsim_put(ws, W_INDEX_SB * W_SB_PAGES + k, 0,
			 wsim_row(W_INDEX_SB * W_SB_PAGES + k), k, W_CXT_USN - 10,
			 W_T_INDEX, page);
	}

	/* Linux's partitions as the frontend's fence has them. */
	ws->fence.chunk_shift = 16;
	ws->fence.nr_parts = 2;
	ws->fence.chunks = 1024;
	ws->fence.writable_count = 512;
	for (i = 256; i < 768; i++)
		ws->fence.owner[i] = 1 + (i >= 512);
	ws->fence.part[0].last_chunk = 511;
	ws->fence.part[0].last_pages = 16;
	ws->fence.part[1].last_chunk = 767;
	ws->fence.part[1].last_pages = 16;

	memset(provider, 0, sizeof(*provider));
	provider->ops = &wsim_ops;
	provider->priv = ws;
	provider->buses = APPLE_YAFTL_BUSES;
	provider->caus = w_geom->ces / APPLE_YAFTL_BUSES;
	provider->blocks = w_geom->blocks_per_ce;
	provider->pages = w_geom->pages_per_block;
	provider->page_size = APPLE_YAFTL_PAGE_BYTES;
	provider->oob_size = APPLE_YAFTL_META_BYTES;
	provider->ftl = APPLE_PPN_FTL_YAFTL;
	return ws;
}

static void wsim_yaftl_free(void *ptr)
{
	apple_yaftl_free(ptr);
}

static struct apple_yaftl *wsim_load(struct kunit *test, struct apple_ppn *provider)
{
	struct apple_yaftl *yaftl = NULL;

	KUNIT_ASSERT_EQ(test, apple_yaftl_load_with_keys(provider, w_keys, &yaftl), 0);
	KUNIT_ASSERT_NOT_NULL(test, yaftl);
	return yaftl;
}

static void wsim_fill(u8 *plain, u32 lpn, u32 version)
{
	memset(plain, (u8)(lpn * 7U + version), W_PAGE);
	wsim_head(plain, lpn, version);
}

/* Through the writer's own map: every LPN reads as its last version. */
static void wsim_check_reads(struct kunit *test, struct wsim *ws,
			     struct apple_yaftl *yaftl, u8 *buf)
{
	unsigned int wrong = 0;
	u8 want[16];
	u32 lpn;

	for (lpn = 0; lpn < W_LPNS; lpn++) {
		u32 v;

		/* A sample of iOS's pages, every page Linux wrote. */
		if (!wsim_lpn_linux(lpn) ? lpn % 61 != 13 || ws->ios_at[lpn] == W_NONE :
					   !ws->ver[lpn] && !ws->amb[lpn])
			continue;
		if (apple_yaftl_read(yaftl, 2 * lpn, buf)) {
			wrong++;
			continue;
		}
		v = get_unaligned_le32(buf + 8);
		wsim_head(want, lpn, v);
		/* A page that was never written reads as zeroes. */
		if (!ws->ver[lpn] && !memchr_inv(buf, 0, sizeof(want)))
			continue;
		if (memcmp(buf, want, sizeof(want)) ||
		    (v != ws->ver[lpn] && v != ws->amb[lpn]))
			wrong++;
	}
	KUNIT_EXPECT_EQ(test, wrong, 0U);
}

/*
 * The first write of a session: iOS's context is invalidated before
 * anything else, then one free superblock takes the pages in iOS's format.
 */
static void test_yaftl_write_first(struct kunit *test)
{
	struct apple_ppn provider;
	struct wsim *ws = wsim_build(test, &provider, 10, false, 0);
	struct apple_sftl_info info;
	struct apple_yaftl *yaftl;
	const struct wpage *p;
	u8 *buf, *got, *two;
	u32 vpn, lpn = W_LINUX_LPN + 40;

	buf = kunit_kzalloc(test, 2 * W_PAGE, GFP_KERNEL);
	got = kunit_kzalloc(test, W_PAGE, GFP_KERNEL);
	two = kunit_kzalloc(test, W_PAGE, GFP_KERNEL);
	KUNIT_ASSERT_TRUE(test, buf && got && two);

	yaftl = wsim_load(test, &provider);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, wsim_yaftl_free, yaftl), 0);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	KUNIT_EXPECT_TRUE(test, info.fenced_write);
	KUNIT_EXPECT_EQ(test, info.lpp, 2);
	KUNIT_EXPECT_EQ(test, info.free_clean, wsim_free_count(ws));
	KUNIT_EXPECT_EQ(test, info.sequence, info.journal_sequence);

	/* Without the frontend's fence only the header pages are anyone's. */
	wsim_fill(buf, lpn, 1);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * lpn, buf, 2), -EROFS);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	/* iOS's pages, and a run that leaves Linux's partition. */
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * 100, buf, 2), -EROFS);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * 6200, buf, 2), -EROFS);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN - 1, buf, 1),
			-EROFS);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 1, buf, 1), -EROFS);
	KUNIT_EXPECT_EQ(test, ws->progs, 0U);
	KUNIT_EXPECT_EQ(test, ws->erases, 0U);
	KUNIT_EXPECT_FALSE(test, ws->marker_seen);

	/* One LPN: the marker, the erases of one superblock, one page. */
	KUNIT_ASSERT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * lpn, buf, 2), 0);
	KUNIT_EXPECT_TRUE(test, ws->marker_seen);
	KUNIT_EXPECT_EQ(test, ws->progs, 2U);
	KUNIT_EXPECT_EQ(test, ws->erases, w_geom->banks);
	/* The marker is a copy of the context's page 2 under its own row's IV. */
	p = &ws->pg[ws->marker_vpn];
	KUNIT_ASSERT_EQ(test, p->st, W_PROGRAMMED);
	KUNIT_ASSERT_NOT_NULL(test, p->body);
	KUNIT_ASSERT_EQ(test, wsim_crypt(ws, 0, wsim_row(ws->marker_vpn), p->body,
					 got, W_PAGE, false), 0);
	memset(two, 0x32 + 1, W_PAGE);
	KUNIT_EXPECT_MEMEQ(test, got, two, W_PAGE);
	/* The highest free superblock, its first page the LPN's. */
	vpn = (W_USABLE - 1) * W_SB_PAGES;
	p = &ws->pg[vpn];
	KUNIT_ASSERT_EQ(test, p->st, W_PROGRAMMED);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(p->oob), lpn);
	/* Above every usn on the flash: the marker's 1001, by a step of 16. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(p->oob + 4), W_CXT_USN + 1 + 16);
	KUNIT_EXPECT_EQ(test, p->oob[8], 0);
	KUNIT_EXPECT_EQ(test, p->oob[9], W_T_USER);
	KUNIT_ASSERT_NOT_NULL(test, p->body);
	KUNIT_ASSERT_EQ(test, wsim_crypt(ws, 1, lpn, p->body, got, W_PAGE, false), 0);
	KUNIT_EXPECT_MEMEQ(test, got, buf, W_PAGE);

	/* It reads back, and a half keeps the other half. */
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * lpn, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, buf, 4096);
	memset(two, 0x77, 4096);
	KUNIT_ASSERT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * lpn + 1, two, 1), 0);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * lpn + 1, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, two, 4096);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * lpn, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, buf, 4096);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ws->pg[vpn + 1].oob), lpn);
	KUNIT_EXPECT_EQ(test, ws->progs, 3U);

	/* A run across two LPNs from an odd page: two halves and no more. */
	wsim_fill(buf, lpn + 1, 1);
	KUNIT_ASSERT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * lpn + 1, buf, 2), 0);
	KUNIT_EXPECT_EQ(test, ws->progs, 5U);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * lpn + 2, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, buf + 4096, 4096);

	/*
	 * The LwVM header page, main and copy: each is the first half of its
	 * LPN, and the half after it stays what it was.
	 */
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 0, buf), 0);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 1, buf + 4096), 0);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * W_BACKUP_LPN + 1, two), 0);
	ws->header_ok = true;
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 0, buf, 1), 0);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_BACKUP_LPN, buf, 1), 0);
	ws->header_ok = false;
	KUNIT_EXPECT_EQ(test, ws->progs, 7U);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 1, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, buf + 4096, 4096);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * W_BACKUP_LPN, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, buf, 4096);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * W_BACKUP_LPN + 1, got), 0);
	KUNIT_EXPECT_MEMEQ(test, got, two, 4096);
	/* The half after a header page is not a header page. */
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 1, buf, 1), -EROFS);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 0, buf, 2), -EROFS);
	KUNIT_EXPECT_EQ(test, ws->progs, 7U);
	KUNIT_EXPECT_EQ(test, ws->bad, 0U);
}

/* What the writer needs and does not find leaves the disk read-only. */
static void test_yaftl_write_refused(struct kunit *test)
{
	struct apple_ppn provider;
	struct apple_sftl_info info;
	struct apple_yaftl *yaftl;
	struct wsim *ws;
	u8 *buf;

	buf = kunit_kzalloc(test, W_PAGE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);

	/* A provider that does not program: as before the writer. */
	ws = wsim_build(test, &provider, 10, true, 0);
	provider.ops = &wsim_ro_ops;
	yaftl = wsim_load(test, &provider);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	KUNIT_EXPECT_FALSE(test, info.fenced_write);
	KUNIT_EXPECT_EQ(test, info.write_pages, 0);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN, buf, 2),
			-EROFS);
	KUNIT_ASSERT_EQ(test, apple_yaftl_read(yaftl, 2 * W_LINUX_LPN, buf), 0);
	apple_yaftl_free(yaftl);

	/* A context that is not 10 pages: a layout the writer does not know. */
	ws = wsim_build(test, &provider, 12, true, 0);
	yaftl = wsim_load(test, &provider);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN, buf, 2),
			-EROFS);
	KUNIT_EXPECT_EQ(test, ws->progs, 0U);
	apple_yaftl_free(yaftl);

	/* Something after the context that is not iOS's marker. */
	ws = wsim_build(test, &provider, 10, true, 0);
	memset(buf, 0, W_PAGE);
	wsim_put(ws, ws->marker_vpn, 0, wsim_row(ws->marker_vpn), 0, W_CXT_USN + 7,
		 W_T_CXT, buf);
	yaftl = wsim_load(test, &provider);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	apple_yaftl_free(yaftl);

	/* A marker that cannot be programmed ends the writing. */
	ws = wsim_build(test, &provider, 10, true, 0);
	yaftl = wsim_load(test, &provider);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	ws->armed = true;
	ws->failrate = 1;
	KUNIT_EXPECT_NE(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN, buf, 2), 0);
	ws->armed = false;
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN, buf, 2),
			-EROFS);
	KUNIT_EXPECT_EQ(test, ws->progs, 1U);
	KUNIT_EXPECT_EQ(test, ws->erases, 0U);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_TRUE(test, info.read_only);
	apple_yaftl_free(yaftl);
}

/*
 * The free superblocks iOS's next boot needs are never taken: with nothing
 * to give back, writing stops with 32 of them left.
 */
static void test_yaftl_write_reserve(struct kunit *test)
{
	struct apple_ppn provider;
	struct wsim *ws = wsim_build(test, &provider, 10, false, 14);
	struct apple_sftl_info info;
	struct apple_yaftl *yaftl;
	unsigned int n;
	u8 *plain;
	int err = 0;

	plain = kunit_kzalloc(test, W_PAGE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, plain);
	KUNIT_ASSERT_EQ(test, wsim_free_count(ws), W_KEEP + 2);
	yaftl = wsim_load(test, &provider);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, wsim_yaftl_free, yaftl), 0);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	/* Two superblocks of pages that all stay current. */
	for (n = 0; n < 2 * W_USER_PAGES && !err; n++) {
		wsim_fill(plain, W_LINUX_LPN + n, 1);
		err = apple_yaftl_write_pages(yaftl, 2 * (W_LINUX_LPN + n), plain, 2);
		ws->ver[W_LINUX_LPN + n] = 1;
	}
	KUNIT_EXPECT_EQ(test, err, 0);
	KUNIT_EXPECT_EQ(test, wsim_free_count(ws), W_KEEP);
	KUNIT_EXPECT_TRUE(test, ws->has_btoc[W_USABLE - 1]);
	KUNIT_EXPECT_TRUE(test, ws->has_btoc[W_USABLE - 2]);
	n = ws->progs;
	KUNIT_EXPECT_EQ(test, n, 1U + 2U * W_SB_PAGES);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN, plain, 2),
			-ENOSPC);
	KUNIT_EXPECT_EQ(test, apple_yaftl_write_pages(yaftl, 2 * W_LINUX_LPN + 6000, plain, 2),
			-ENOSPC);
	KUNIT_EXPECT_EQ(test, ws->progs, n);
	KUNIT_EXPECT_EQ(test, ws->erases, 2U * w_geom->banks);
	KUNIT_EXPECT_EQ(test, wsim_free_count(ws), W_KEEP);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_EQ(test, info.free_clean, W_KEEP);
	KUNIT_EXPECT_EQ(test, info.free_clean_bytes, 0ULL);
	wsim_check(ws, "full");
	wsim_check_reads(test, ws, yaftl, plain);
	KUNIT_EXPECT_EQ(test, ws->bad, 0U);
}

/* One session of the writer over the hot and cold LPNs of both partitions. */
static void wsim_session(struct kunit *test, struct wsim *ws,
			 struct apple_yaftl *yaftl, unsigned int writes, u8 *plain)
{
	unsigned int w, ok = 0, failed = 0;

	ws->armed = true;
	for (w = 0; w < writes; w++) {
		u32 lpn = W_LINUX_LPN + (wsim_rnd(ws) & 1U) * 2048 +
			  (wsim_rnd(ws) % 5 ? wsim_rnd(ws) % 300 : wsim_rnd(ws) % 1500);
		int err;

		wsim_fill(plain, lpn, ws->ver[lpn] + 1);
		ws->amb[lpn] = ws->ver[lpn] + 1;	/* in flight: a cut finds either */
		err = apple_yaftl_write_pages(yaftl, 2 * lpn, plain, 2);
		if (!err) {
			ws->ver[lpn]++;
			ws->amb[lpn] = 0;
			ok++;
		} else {
			failed++;
		}
	}
	ws->armed = false;
	wsim_check(ws, "end of session");
	kunit_info(test, "%u writes, %u failed; %u programs (%u failed), %u block erases (%u failed); %u restore checks, fewest free superblocks %u\n",
		   ok, failed, ws->progs, ws->pfail, ws->erases, ws->efail,
		   ws->checks, ws->min_free);
	KUNIT_EXPECT_GT(test, ok, writes * 9 / 10);
}

/*
 * Many writes with failing programs and erases, power cuts at random, the
 * reclaim at work, then a second session on what the first one left: a
 * context that is invalidated, a superblock left open.
 */
static void test_yaftl_write_sim(struct kunit *test)
{
	struct apple_ppn provider;
	struct wsim *ws = wsim_build(test, &provider, 10, true, 0);
	struct apple_sftl_info info;
	struct apple_yaftl *yaftl;
	unsigned int start_free, victims;
	u8 *plain;

	plain = kunit_kzalloc(test, W_PAGE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, plain);
	start_free = wsim_free_count(ws);
	KUNIT_ASSERT_GT(test, start_free, W_KEEP + 4);
	KUNIT_ASSERT_LT(test, start_free, APPLE_YAFTL_GC_LOW);
	wsim_check(ws, "start");
	KUNIT_ASSERT_EQ(test, ws->bad, 0U);

	yaftl = wsim_load(test, &provider);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	wsim_check_reads(test, ws, yaftl, plain);
	ws->failrate = 700;
	ws->erase_failrate = 150;
	ws->cutrate = 97;
	ws->fail_btoc = true;
	wsim_session(test, ws, yaftl, 4000, plain);
	KUNIT_EXPECT_FALSE(test, ws->fail_btoc);
	wsim_check_reads(test, ws, yaftl, plain);
	apple_yaftl_get_info(yaftl, &info);
	victims = info.gc_victims;
	/* Superblocks were given back, and iOS's were never among them. */
	KUNIT_EXPECT_GT(test, victims, 3U);
	KUNIT_EXPECT_GT(test, ws->pfail, 0U);
	KUNIT_EXPECT_GE(test, ws->min_free, W_KEEP);
	KUNIT_EXPECT_EQ(test, ws->pg[W_MIXED_SB * W_SB_PAGES].st, W_PROGRAMMED);
	KUNIT_EXPECT_EQ(test, ws->pg[W_IOS_SB * W_SB_PAGES].st, W_PROGRAMMED);
	apple_yaftl_free(yaftl);

	/* The next boot of Linux: no marker to write, everything where it was. */
	yaftl = wsim_load(test, &provider);
	apple_yaftl_get_info(yaftl, &info);
	KUNIT_EXPECT_FALSE(test, info.read_only);
	wsim_check_reads(test, ws, yaftl, plain);
	apple_yaftl_set_owned(yaftl, &ws->fence);
	wsim_session(test, ws, yaftl, 1000, plain);
	wsim_check_reads(test, ws, yaftl, plain);
	apple_yaftl_free(yaftl);

	/* And one without the writer reads the same. */
	provider.ops = &wsim_ro_ops;
	yaftl = wsim_load(test, &provider);
	wsim_check_reads(test, ws, yaftl, plain);
	apple_yaftl_free(yaftl);
	KUNIT_EXPECT_EQ(test, ws->bad, 0U);
}

static struct kunit_case apple_yaftl_write_cases[] = {
	KUNIT_CASE(test_yaftl_write_first),
	KUNIT_CASE(test_yaftl_write_refused),
	KUNIT_CASE(test_yaftl_write_reserve),
	KUNIT_CASE_SLOW(test_yaftl_write_sim),
	{}
};

static int w_toshiba_init(struct kunit_suite *suite)
{
	w_geom = &w_toshiba;
	return 0;
}

static int w_sandisk_init(struct kunit_suite *suite)
{
	w_geom = &w_sandisk;
	return 0;
}

static struct kunit_suite apple_yaftl_write_toshiba_suite = {
	.name = "apple-sftl-yaftl-write-toshiba",
	.suite_init = w_toshiba_init,
	.test_cases = apple_yaftl_write_cases,
};

static struct kunit_suite apple_yaftl_write_sandisk_suite = {
	.name = "apple-sftl-yaftl-write-sandisk",
	.suite_init = w_sandisk_init,
	.test_cases = apple_yaftl_write_cases,
};

kunit_test_suites(&apple_yaftl_write_toshiba_suite,
		  &apple_yaftl_write_sandisk_suite);

MODULE_DESCRIPTION("KUnit tests for the Apple VSVFL/YAFTL writer");
MODULE_LICENSE("GPL");

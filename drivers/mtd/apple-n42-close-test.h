/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_N42_CLOSE_TEST_H
#define _APPLE_N42_CLOSE_TEST_H

/*
 * Rung-2 N42 write test: fill one freshly claimed superblock with the
 * deterministic pattern until the writer closes it with its native 12H321
 * BTOC (0x1c summary, nb = 4/8/12/16 chunks, flags = nb << 1, +0 span).
 *
 * Shared verbatim by the debugfs close_test (apple-n42-map-audit.c), the
 * KUnit suite and the host replay, so all three run the same operation.
 * No core writer change: closing is the writer's own sftl_block_full() /
 * sftl_close_block() path. The caller arms the hard LBA fence first.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include "apple-sftl.h"
#include "apple-n42-write-pattern.h"

#define N42_CLOSE_TEST_SEED		0x4e343232U /* "N422" */
#define N42_CLOSE_BTOC_TYPE		0x1cU
#define N42_CLOSE_META			16U
#define N42_CLOSE_CHUNK			4096U

struct n42_close_result {
	u32 block;		/* landing superblock the writer claimed and closed */
	u16 lanes;		/* its lane mask */
	u32 slots;		/* 4 KiB slots in it: lanes * pages * 4 */
	u32 written;		/* logical pages written (multiple of 4) */
	u32 writes;		/* apple_sftl_write() calls (4 pages each) */
	u32 nb;			/* BTOC chunks: slots - written */
	u64 seq_before;		/* writer sequence before the first page */
	u64 seq_after;		/* writer sequence after the close */
	bool closed;
	bool timed_out;
	u32 fail_lba;		/* LBA of a failed write, U32_MAX if none */
	int fail_err;
};

/*
 * Write the pattern 4 pages per call from @start until the block the first
 * call claimed is closed. Stops at the close: one more call would claim a
 * second clean block. @stop (optional) is polled between calls; when it
 * fires the block stays open (the step-1 state) and -ETIMEDOUT is returned.
 */
static inline int n42_close_fill(struct apple_sftl *ftl, struct apple_sftl_inspect *insp,
				 u8 *batch, u32 start, u32 end, u32 seed,
				 bool (*stop)(void *priv), void *priv,
				 struct n42_close_result *r)
{
	struct apple_sftl_info info;
	u32 lba, j;
	int ret;

	memset(r, 0, sizeof(*r));
	r->block = U32_MAX;
	r->fail_lba = U32_MAX;
	if (!ftl || !insp || !batch || start >= end || end - start < 4)
		return -EINVAL;
	ret = apple_sftl_inspect(ftl, 0, insp, NULL);
	if (ret)
		return ret;
	/* Fresh claim only, and no torn-block evacuation: relocation would
	 * program pages outside the LBA fence.
	 */
	if (insp->append_block != U32_MAX || insp->nr_torn)
		return -EBUSY;
	apple_sftl_get_info(ftl, &info);
	r->seq_before = info.sequence;

	for (lba = start; lba + 4 <= end; lba += 4) {
		if (stop && stop(priv)) {
			r->timed_out = true;
			return -ETIMEDOUT;
		}
		for (j = 0; j < 4; j++)
			n42_write_pattern_fill(batch + j * N42_WRITE_TEST_PAGE_BYTES,
					       lba + j, seed, lba - start + j);
		ret = apple_sftl_write(ftl, lba, batch, 4);
		if (ret) {
			r->fail_lba = lba;
			r->fail_err = ret;
			return ret;
		}
		r->written += 4;
		r->writes++;
		ret = apple_sftl_inspect(ftl, 0, insp, NULL);
		if (ret)
			return ret;
		if (r->block == U32_MAX) {
			/* The first call claimed the landing block. */
			if (insp->append_block == U32_MAX ||
			    insp->append_block >= insp->subblocks)
				return -EBADMSG;
			r->block = insp->append_block;
			r->lanes = insp->block_lanes[r->block];
			r->slots = hweight16(r->lanes) * insp->pages * 4;
		}
		if (insp->append_block == U32_MAX) {
			r->closed = true;
			break;
		}
		/* Anything else (a given-up block, a moved append point) is a failure. */
		if (insp->append_block != r->block || insp->append_position != r->written)
			return -EIO;
	}
	apple_sftl_get_info(ftl, &info);
	r->seq_after = info.sequence;
	if (!r->closed)
		return -ENOSPC;
	r->nb = r->slots - r->written;
	if (r->nb < 4 || r->nb > 16 || r->nb % 4 ||
	    r->seq_after - r->seq_before != r->written)
		return -EBADMSG;
	return 0;
}

/* Read back @count pattern pages from @start through @ftl. */
static inline int n42_close_verify(struct apple_sftl *ftl, u8 *rbuf, u32 start, u32 count,
				   u32 seed, u32 *matched, u32 *first_bad)
{
	u32 i;
	int ret;

	*matched = 0;
	*first_bad = U32_MAX;
	for (i = 0; i < count; i++) {
		ret = apple_sftl_read(ftl, start + i, rbuf);
		if (ret || !n42_write_pattern_check(rbuf, start + i, seed, i, NULL, NULL)) {
			if (*first_bad == U32_MAX)
				*first_bad = start + i;
			continue;
		}
		(*matched)++;
	}
	return *matched == count ? 0 : -EIO;
}

struct n42_btoc_info {
	u32 pages;		/* BTOC program units read */
	u32 runs;		/* footer runs */
	u32 run_total;		/* sum of run lengths */
	u8 type, flags;
	u16 nb;
	u32 span;
	u64 base;
};

/* Map a 4-chunk program unit of @block to (bus, cau, page) for @lanes. */
static inline int n42_close_unit(u16 lanes, u32 pages, u32 unit,
				 unsigned int *bus, unsigned int *cau, unsigned int *page)
{
	unsigned int count = hweight16(lanes), wanted, lane;

	if (!count || unit / count >= pages)
		return -ERANGE;
	*page = unit / count;
	wanted = unit % count;
	for (lane = 0; lane < 4; lane++) {
		if (!(lanes & BIT(lane)))
			continue;
		if (!wanted--) {
			*bus = lane & 1;
			*cau = lane >> 1;
			return 0;
		}
	}
	return -ERANGE;
}

/*
 * Read the BTOC of the closed block straight from flash (normal view) and
 * check it is the native 12H321 form the writer was meant to produce: all
 * 4 metas per page = 0x1c, flags nb << 1, base = seq_before + 1 (when
 * @base is non-zero), span = written (+0), nb, 0xffff; footer runs cover
 * exactly [start, start + written) in order with relative = key - start.
 */
static inline int n42_close_check_btoc(const struct apple_ppn *ppn, u16 lanes, u32 pages,
				       u32 block, u32 start, u32 written, u32 nb, u64 base,
				       u8 *data, u8 *oob, struct n42_btoc_info *bi)
{
	unsigned int bus, cau, page, c;
	u32 unit, e, rel = 0, entries;
	u8 status = 0;
	int ret;

	memset(bi, 0, sizeof(*bi));
	if (!ppn || !ppn->ops || !ppn->ops->read_page || nb < 4 || nb > 16 || nb % 4 ||
	    written % 4)
		return -EINVAL;
	for (unit = written / 4; unit < (written + nb) / 4; unit++) {
		ret = n42_close_unit(lanes, pages, unit, &bus, &cau, &page);
		if (ret)
			return ret;
		ret = ppn->ops->read_page(ppn->priv, bus, cau, block, page, false,
					  data, oob, &status);
		if (ret)
			return ret;
		for (c = 0; c < 4; c++) {
			const u8 *m = oob + c * N42_CLOSE_META;

			bi->type = m[0];
			bi->flags = m[1];
			bi->base = get_unaligned_le64(m) >> 16;
			bi->span = get_unaligned_le32(m + 8);
			bi->nb = get_unaligned_le16(m + 12);
			if (m[0] != N42_CLOSE_BTOC_TYPE || m[1] != (u8)(nb << 1) ||
			    bi->span != written || bi->nb != nb ||
			    get_unaligned_le16(m + 14) != 0xffff ||
			    (base && bi->base != base))
				return -EBADMSG;
		}
		/* Footer runs: (relative, high, key, length), 16 B each. */
		entries = APPLE_PPN_PAGE_SIZE / N42_CLOSE_META;
		for (e = 0; e < entries; e++) {
			const u8 *f = data + e * N42_CLOSE_META;
			u32 len = get_unaligned_le32(f + 12);

			if (!len) {
				if (memchr_inv(f, 0, APPLE_PPN_PAGE_SIZE - e * N42_CLOSE_META))
					return -EBADMSG;
				break;
			}
			if (get_unaligned_le32(f) != rel ||
			    get_unaligned_le32(f + 8) != start + rel)
				return -EBADMSG;
			rel += len;
			bi->runs++;
		}
		bi->pages++;
		if (e < entries)
			break;
	}
	bi->run_total = rel;
	return rel == written ? 0 : -EBADMSG;
}

#endif

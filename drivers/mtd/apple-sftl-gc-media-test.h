// SPDX-License-Identifier: GPL-2.0-only
/* A sparse writable NAND model. Only programmed rows allocate RAM. */
#include <linux/xarray.h>

struct gc_test_flash {
	struct t16_fixture t;
	struct xarray rows;
	struct apple_sftl_context_record *context;
	u8 erased[N42_SUBBLOCKS];
	bool incident;
	u32 programs, erases, first_host_block, free_last;
};

static const u32 gc_test_victim[] = { 877, 1000 };
static const u64 gc_test_base[] = { 980930083, 981080805 };
#define GC_TEST_CXT 982000000ULL
#define GC_TEST_HOST 0x174000

static void gc_test_release(void *arg)
{
	struct gc_test_flash *f = arg;
	struct n42_wpage *row;
	unsigned long i;

	xa_for_each(&f->rows, i, row)
		kvfree(row);
	xa_destroy(&f->rows);
	kvfree(f->context);
}

static u32 gc_test_row(u32 block, u32 lane, u32 pg)
{
	return (block * T16_PAGES + pg) * 4 + lane;
}

static int gc_test_read(void *arg, unsigned int bus, unsigned int cau, unsigned int b,
			unsigned int pg, bool slc, u8 *data, u8 *oob, u8 *status)
{
	struct gc_test_flash *f = arg;
	u32 lane = cau * 2 + bus, row = pg * 4 + lane, i, n;
	struct n42_wpage *p;

	memset(data, 0xff, APPLE_PPN_PAGE_SIZE);
	memset(oob, 0xff, APPLE_PPN_OOB_SIZE);
	*status = 0x49;
	if (slc)
		return t16_vfl(&f->t, lane, b, pg, data, oob, status);
	if (b >= N42_SUBBLOCKS || pg >= T16_PAGES || lane >= 4)
		return -EINVAL;
	p = xa_load(&f->rows, gc_test_row(b, lane, pg));
	if (p) {
		memcpy(data, p->data, APPLE_PPN_PAGE_SIZE);
		memcpy(oob, p->oob, APPLE_PPN_OOB_SIZE);
	} else if (f->erased[b] & BIT(lane)) {
		return 0;
	} else if (b == 2 && row < 14) {
		for (i = 0; i < 4; i++) {
			memcpy(data + i * 4096, f->context[4 * row + i].data, 4096);
			memcpy(oob + i * 16, f->context[4 * row + i].meta, 16);
		}
	} else if (!f->incident && b == 22 && !row) {
		for (i = 0; i < 4; i++)
			t16_meta(oob + i * 16, 1, 0, GC_TEST_CXT + 56 + i, i,
				 (GC_TEST_CXT + 56 + i) >> 16);
	} else {
		for (n = 0; n < (f->incident ? 2 : 1); n++)
			if (b == gc_test_victim[n])
				break;
		if (n == (f->incident ? 2 : 1))
			return 0;
		if (row < 1023) {
			for (i = 0; i < 4; i++) {
				u32 slot = row * 4 + i;
				u64 seq = gc_test_base[n] + (f->incident ? 72 : 0) + slot;

				t16_meta(oob + i * 16, 1, 0, seq, 4 * n + slot, seq >> 16);
				put_unaligned_le32(b * T16_STRIDE + slot, data + i * 4096);
			}
		} else {
			memset(data, 0, APPLE_PPN_PAGE_SIZE);
			put_unaligned_le32(f->incident ? 72 : 0, data);
			put_unaligned_le32(gc_test_base[n] >> 16, data + 4);
			put_unaligned_le32(4 * n, data + 8);
			put_unaligned_le32(4092, data + 12);
			for (i = 0; i < 4; i++) {
				t16_meta(oob + i * 16, 0x1c, 8, gc_test_base[n],
					 4092 + (f->incident ? 72 : 0), 0xffff0004);
			}
		}
	}
	*status = 0x40;
	return 0;
}

static int gc_test_program(void *arg, unsigned int bus, unsigned int cau, unsigned int b,
			   unsigned int pg, const u8 *data, const u8 *oob)
{
	struct gc_test_flash *f = arg;
	u32 lane = cau * 2 + bus;
	struct n42_wpage *row;
	int ret;

	if (b >= N42_SUBBLOCKS || !(f->erased[b] & BIT(lane)))
		return -EPERM;
	row = kvmalloc(sizeof(*row), GFP_KERNEL);
	if (!row)
		return -ENOMEM;
	memcpy(row->data, data, APPLE_PPN_PAGE_SIZE);
	memcpy(row->oob, oob, APPLE_PPN_OOB_SIZE);
	ret = xa_insert(&f->rows, gc_test_row(b, lane, pg), row, GFP_KERNEL);
	if (ret) {
		kvfree(row);
		return ret;
	}
	f->programs++;
	if (oob[0] == 1 && get_unaligned_le32(oob + 8) == GC_TEST_HOST)
		f->first_host_block = b;
	return 0;
}

static int gc_test_erase(void *arg, unsigned int bus, unsigned int cau, unsigned int b)
{
	struct gc_test_flash *f = arg;
	u32 lane = cau * 2 + bus, pg;

	if (b != 2 && (b < 10 || b > f->free_last) && b != 877 && b != 1000)
		return -EPERM;
	for (pg = 0; pg < T16_PAGES; pg++)
		kvfree(xa_erase(&f->rows, gc_test_row(b, lane, pg)));
	f->erased[b] |= BIT(lane);
	f->erases++;
	return 0;
}

static struct gc_test_flash *gc_test_medium_free(struct kunit *test, bool incident,
						u32 free_last)
{
	struct gc_test_flash *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct apple_sftl_context_record *ctx;
	u32 i, n = incident ? 2 : 1;
	u8 *map;

	KUNIT_ASSERT_NOT_NULL(test, f);
	xa_init(&f->rows);
	f->context = kvzalloc(56 * sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->context);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, gc_test_release, f), 0);
	f->incident = incident;
	f->free_last = free_last;
	f->t.blocks = N42_BLOCKS;
	f->t.subblocks = N42_SUBBLOCKS;
	f->t.vfl_block = N42_BLOCKS - 1;
	f->t.ops.read_page = gc_test_read;
	f->t.ops.program_page = gc_test_program;
	f->t.ops.erase_block = gc_test_erase;
	f->t.provider = (struct apple_ppn) {
		.ops = &f->t.ops, .priv = f, .buses = 2, .caus = 2,
		.blocks = N42_BLOCKS, .pages = T16_PAGES,
	};
	ctx = f->context;
	apple_sftl_test_native_prefix_for(ctx, N42_SUBBLOCKS);
	put_unaligned_le32(2, ctx[0].data + 4);
	for (i = 0; i < N42_SUBBLOCKS; i++) {
		u8 *e = ctx[8 + i / 512].data + (i % 512) * 8;

		e[0] = i == 2 ? 7 : i >= 10 && i <= free_last ? 9 : 8;
		if (i == 877 || (incident && i == 1000)) {
			e[0] = 3;
			e[1] = 8;
			put_unaligned_le16(4, e + 2);
		}
		if (!incident && i == 22)
			e[0] = 3;
	}
	put_unaligned_le64(4 * n, ctx[4].data + 4 + 8 * 16 + 8);
	for (i = 0; i < 56; i++) {
		if (i >= 24) {
			memset(ctx[i].data, 0xff, 4096);
			apple_sftl_context_meta(ctx[i].meta, 4, GC_TEST_CXT + i, 0, 0);
		} else {
			apple_sftl_context_meta(ctx[i].meta, ctx[i].meta[1], GC_TEST_CXT + i,
						get_unaligned_le16(ctx[i].meta + 8),
						get_unaligned_le16(ctx[i].meta + 10));
		}
	}
	map = ctx[24].data;
	put_unaligned_le32(0, map);
	put_unaligned_le32(0xfffffff0, map + 4);
	for (i = 0; i < n; i++) {
		put_unaligned_le32(gc_test_victim[i] * T16_STRIDE, map + 8 + i * 8);
		put_unaligned_le32(4, map + 12 + i * 8);
	}
	put_unaligned_le32(T16_UNMAPPED, map + 8 + n * 8);
	put_unaligned_le32(T16_LPAGES - 4 * n, map + 12 + n * 8);
	return f;
}

static struct gc_test_flash *gc_test_medium(struct kunit *test, bool incident)
{
	return gc_test_medium_free(test, incident, 17);
}

static void gc_test_free_ftl(void *arg)
{
	apple_sftl_free(arg);
}

static void sftl_test_mandatory_gc_empty_save_close(struct kunit *test)
{
	struct gc_test_flash *f = gc_test_medium(test, false);
	struct apple_sftl *s;
	struct apple_sftl_info info;
	struct n42_wpage *tail, *head;
	u8 *buf = kunit_kzalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	u32 i;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->t.provider, &s), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, gc_test_free_ftl, s), 0);
	apple_sftl_set_write_fence(s, GC_TEST_HOST, GC_TEST_HOST + 4096);
	KUNIT_ASSERT_EQ(test, apple_sftl_write(s, GC_TEST_HOST, buf, 4), 0);
	apple_sftl_get_info(s, &info);
	KUNIT_ASSERT_GT(test, info.checkpoint_sequence, GC_TEST_CXT + 55);
	KUNIT_ASSERT_EQ(test, info.sequence, info.checkpoint_sequence + 4);
	for (i = 4; i < 4092; i += 4)
		KUNIT_ASSERT_EQ(test, apple_sftl_write(s, GC_TEST_HOST + i, buf, 4), 0);
	tail = xa_load(&f->rows, gc_test_row(f->first_host_block, 3, 255));
	head = xa_load(&f->rows, gc_test_row(f->first_host_block, 0, 0));
	KUNIT_ASSERT_NOT_NULL(test, tail);
	KUNIT_ASSERT_NOT_NULL(test, head);
	KUNIT_ASSERT_EQ(test, tail->oob[0], (u8)0x1c);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(tail->data), 0U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(tail->oob) >> 16,
			get_unaligned_le64(head->oob) >> 16);
}

#define GC_TEST_REGION 4092U
#define GC_TEST_ROUNDS 40U

static void gc_test_fill(u8 *buf, u32 lba, u32 round)
{
	u32 i;

	for (i = 0; i < 4; i++) {
		put_unaligned_le32(lba + i, buf + i * 4096);
		put_unaligned_le32(round, buf + i * 4096 + 4);
	}
}

/* A load of @f returns the last round written to every 4-page group. */
static void gc_test_check(struct kunit *test, struct gc_test_flash *f, u8 *buf,
			  u8 (*last)[GC_TEST_REGION / 4])
{
	struct apple_sftl_btoc_audit audit;
	struct apple_sftl *cold;
	u32 r, i, lba;

	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->t.provider, &cold), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, gc_test_free_ftl, cold), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_btoc_audit(cold, &audit), 0);
	KUNIT_EXPECT_EQ(test, audit.flagged, 0U);
	for (r = 0; r < 2; r++) {
		for (i = 0; i < GC_TEST_REGION; i += 4) {
			lba = GC_TEST_HOST + r * 4096 + i + (i / 4) % 4;
			KUNIT_ASSERT_EQ(test, apple_sftl_read(cold, lba, buf), 0);
			KUNIT_ASSERT_EQ(test, get_unaligned_le32(buf), lba);
			KUNIT_ASSERT_EQ(test, get_unaligned_le32(buf + 4), (u32)last[r][i / 4]);
		}
	}
}

/*
 * The 2026-12-04 gcfrag flight: fill, trim, refill. Every block written
 * before a save is saved live, so after its trim only a verified
 * collection checkpoint can release it. With a free pool at the floor each
 * refill needs a collection round. The writer refused the fifth round
 * (four collection saves per boot) and the host write failed with ENOSPC.
 * Collection must continue for as long as writes need space, more rounds
 * than the eight explicit checkpoints a boot allows, and a cold load must
 * return the last copy of every page.
 */
static void sftl_test_gc_rounds_unbounded(struct kunit *test)
{
	struct gc_test_flash *f = gc_test_medium_free(test, false, 23);
	struct apple_sftl_checkpoint_report rep;
	struct apple_sftl_btoc_audit audit;
	struct apple_sftl *s;
	struct apple_sftl_info info;
	u8 *buf = kunit_kzalloc(test, APPLE_PPN_PAGE_SIZE, GFP_KERNEL);
	u8 (*last)[GC_TEST_REGION / 4] = kunit_kzalloc(test, 2 * GC_TEST_REGION / 4, GFP_KERNEL);
	u32 round, r, len, lba, i, pages, saves = 0;
	u64 checkpoint;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, last);
	KUNIT_ASSERT_EQ(test, apple_sftl_load(&f->t.provider, &s), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, gc_test_free_ftl, s), 0);
	apple_sftl_set_write_fence(s, GC_TEST_HOST, GC_TEST_HOST + 2 * 4096);
	apple_sftl_get_info(s, &info);
	checkpoint = info.checkpoint_sequence;
	for (round = 0; round < GC_TEST_ROUNDS; round++) {
		/* Every third round rewrites half a region without a trim and
		 * leaves partly valid donors that collection must copy.
		 */
		bool partial = round % 3 == 2;

		r = round % 2;
		len = partial ? GC_TEST_REGION / 2 : GC_TEST_REGION;
		if (round >= 2 && !partial)
			KUNIT_ASSERT_EQ(test, apple_sftl_trim(s, GC_TEST_HOST + r * 4096,
							      GC_TEST_REGION), 0);
		for (i = 0; i < len; i += 4) {
			lba = GC_TEST_HOST + r * 4096 + i;
			gc_test_fill(buf, lba, round);
			KUNIT_ASSERT_EQ_MSG(test, apple_sftl_write(s, lba, buf, 4), 0,
					    "round %u lba %u after %u collection saves", round,
					    lba, saves);
			last[r][i / 4] = round;
		}
		apple_sftl_get_info(s, &info);
		if (info.checkpoint_sequence != checkpoint)
			saves++;
		checkpoint = info.checkpoint_sequence;
	}
	kunit_info(test, "%u collection saves, %u erases\n", saves, f->erases);
	KUNIT_EXPECT_GE(test, saves, 12U);
	KUNIT_EXPECT_GE(test, f->erases, saves);

	/* Recovery without a shutdown checkpoint replays the open stream. */
	gc_test_check(test, f, buf, last);

	/* Shutdown: pad any open block and write the explicit checkpoint. */
	ret = apple_sftl_pad_open_block(s, GC_TEST_HOST, buf, &pages);
	KUNIT_ASSERT_TRUE_MSG(test, !ret || ret == -EALREADY, "pad %d", ret);
	KUNIT_ASSERT_EQ(test, apple_sftl_write_checkpoint(s, &rep), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_btoc_audit(s, &audit), 0);
	KUNIT_EXPECT_EQ(test, audit.flagged, 0U);
	gc_test_check(test, f, buf, last);
}

static struct kunit_case sftl_gc_media_cases[] = {
	KUNIT_CASE(sftl_test_mandatory_gc_empty_save_close),
	KUNIT_CASE_SLOW(sftl_test_gc_rounds_unbounded),
	{}
};

static struct kunit_suite sftl_gc_media_suite = {
	.name = "apple-sftl-gc-media",
	.test_cases = sftl_gc_media_cases,
};
kunit_test_suite(sftl_gc_media_suite);

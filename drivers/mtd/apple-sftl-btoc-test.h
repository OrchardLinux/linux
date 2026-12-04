// SPDX-License-Identifier: GPL-2.0
/* Private append-cursor tests. The checkpoint writer hands the verified
 * recovered sequence to adopt_checkpoint while the landing is still open.
 */
#include <kunit/test.h>

static void sftl_test_btoc_checkpoint(struct kunit *test, bool populated,
				      u8 kind, u32 key)
{
	struct apple_sftl *live, *cold;
	u8 oob[APPLE_PPN_OOB_SIZE] = {};
	unsigned int chunk;
	u64 sequence = 980930082;

	live = kunit_kzalloc(test, sizeof(*live), GFP_KERNEL);
	cold = kunit_kzalloc(test, sizeof(*cold), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, live);
	KUNIT_ASSERT_NOT_NULL(test, cold);
	live->geo = &sftl_16gb_n42;
	live->footer = kunit_kzalloc(test, SFTL_FOOTER_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, live->footer);
	live->sequence = sequence;
	live->lanes[4] = 15;
	sftl_open_block(live, 4);
	if (populated) {
		for (chunk = 0; chunk < 4; chunk++) {
			sftl_data_meta(oob, ++sequence, 128 + chunk);
			sftl_append_summary(live, oob);
		}
		live->append_position = 4;
	}
	/* A zero-valid donor leaves the mandatory-GC landing empty. */
	cold->sequence = sequence + 72;
	cold->checkpoint_sequence = cold->journal_sequence = cold->sequence;
	sftl_adopt_checkpoint(live, cold);
	for (chunk = 0; chunk < 4; chunk++) {
		u8 *meta = oob + chunk * SFTL_META;

		meta[0] = kind;
		put_unaligned_le32(key, meta + 8);
	}
	sftl_stamp_page_at(live, oob, kind == 1, false, live->sequence);
	for (chunk = 0; chunk < 4; chunk++)
		sftl_append_summary(live, oob + chunk * SFTL_META);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(live->footer), 0U);
	KUNIT_EXPECT_EQ(test, live->append_base,
			populated ? 980930083ULL : cold->sequence + 1);
	if (populated)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(live->footer + SFTL_META), 76U);
}

static void sftl_test_empty_gc_landing_after_save(struct kunit *test)
{
	sftl_test_btoc_checkpoint(test, false, 1, 0x174000);
}

static void sftl_test_trim_first_after_save(struct kunit *test)
{
	sftl_test_btoc_checkpoint(test, false, 2, SFTL_TRIM);
}

static void sftl_test_populated_gc_landing_after_save(struct kunit *test)
{
	sftl_test_btoc_checkpoint(test, true, 1, 256);
}

static void sftl_test_btoc_close_invariants(struct kunit *test)
{
	struct apple_sftl *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	u8 entries[3 * SFTL_META] = {};

	KUNIT_ASSERT_NOT_NULL(test, s);
	s->geo = &sftl_16gb_n42;
	s->append_base = 100;
	s->sequence = 179;
	s->append_position = 8;
	s->footer_runs = 2;
	s->footer = entries;
	put_unaligned_le32(4, entries + 12);
	put_unaligned_le32(76, entries + 16);
	put_unaligned_le32(4, entries + 28);
	KUNIT_EXPECT_TRUE(test, sftl_summary_valid(s, 4, 80));
	put_unaligned_le32(72, entries);
	KUNIT_EXPECT_FALSE(test, sftl_summary_valid(s, 4, 80));
	put_unaligned_le32(0, entries);
	put_unaligned_le32(80, entries + 16);
	KUNIT_EXPECT_FALSE(test, sftl_summary_valid(s, 4, 80));
	put_unaligned_le32(3, entries + 16);
	KUNIT_EXPECT_FALSE(test, sftl_summary_valid(s, 4, 80));
	put_unaligned_le32(76, entries + 16);
	put_unaligned_le32(1, entries + 44);
	KUNIT_EXPECT_FALSE(test, sftl_summary_valid(s, 4, 80));
}

static struct kunit_case sftl_btoc_cases[] = {
	KUNIT_CASE(sftl_test_empty_gc_landing_after_save),
	KUNIT_CASE(sftl_test_trim_first_after_save),
	KUNIT_CASE(sftl_test_btoc_close_invariants),
	KUNIT_CASE(sftl_test_populated_gc_landing_after_save),
	{}
};

static struct kunit_suite sftl_btoc_suite = {
	.name = "apple-sftl-btoc",
	.test_cases = sftl_btoc_cases,
};
kunit_test_suite(sftl_btoc_suite);

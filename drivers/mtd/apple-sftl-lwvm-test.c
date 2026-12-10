// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synthetic LwVM headers: contiguous, interleaved and partial partitions,
 * and the view that lists the scattered ones in order.
 */
#include <kunit/test.h>
#include <crypto/sha2.h>
#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "apple-sftl-lwvm.h"

static_assert(sizeof(struct apple_sftl_lwvm_update_caps) == 64);
static_assert(sizeof(struct apple_sftl_lwvm_update_headers) == 8192);
static_assert(sizeof(struct apple_sftl_lwvm_update) == 16);
#ifdef CONFIG_ARM
static_assert(APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS == 0x8040f700U);
static_assert(APPLE_SFTL_IOC_UPDATE_LWVM == 0x4010f701U);
#endif

/* 8 MiB is the smallest LwVM disk: 1024 chunks of 8 KiB. */
#define TEST_MEDIA (8ULL << 20)
#define TEST_CHUNK 8192ULL

static const u8 test_signature[16] = {
	0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
	0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b,
};

struct lwvm_fixture {
	u8 *header;
	struct apple_sftl_lwvm *lwvm;
	struct apple_sftl_lwvm *again;	/* the view's header, decoded */
	struct apple_sftl_lwvm_view *view;
};

static void header_init(u8 *h, u64 media, u32 count)
{
	unsigned int k;

	memset(h, 0, APPLE_SFTL_LWVM_HEADER_BYTES);
	memcpy(h, test_signature, sizeof(test_signature));
	put_unaligned_le64(media, h + 0x20);
	put_unaligned_le32(count, h + 0x28);
	/* iOS marks the header chunk f000 and free chunks f111. */
	put_unaligned_le16(0xf000, h + 0x800);
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf111, h + 0x800 + 2 * k);
}

static void header_part(u8 *h, unsigned int i, u64 begin, u64 end, const char *name)
{
	u8 *entry = h + 0x200 + 0x80 * i;
	unsigned int c;

	memset(entry + 16, 0x10 + i, 16);
	put_unaligned_le64(begin, entry + 32);
	put_unaligned_le64(end, entry + 40);
	for (c = 0; name[c]; c++)
		put_unaligned_le16(name[c], entry + 56 + 2 * c);
}

static void header_map(u8 *h, unsigned int disk_chunk, unsigned int owner, unsigned int index)
{
	put_unaligned_le16(owner << 12 | index, h + 0x800 + 2 * disk_chunk);
}

static void header_seal(u8 *h)
{
	put_unaligned_le32(0, h + 0x2c);
	put_unaligned_le32(~crc32_le(~0, h, APPLE_SFTL_LWVM_HEADER_BYTES), h + 0x2c);
}

static int lwvm_init(struct kunit *test)
{
	struct lwvm_fixture *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->header = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	f->lwvm = kunit_kzalloc(test, sizeof(*f->lwvm), GFP_KERNEL);
	f->again = kunit_kzalloc(test, sizeof(*f->again), GFP_KERNEL);
	f->view = kunit_kzalloc(test, sizeof(*f->view), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->header);
	KUNIT_ASSERT_NOT_NULL(test, f->lwvm);
	KUNIT_ASSERT_NOT_NULL(test, f->again);
	KUNIT_ASSERT_NOT_NULL(test, f->view);
	test->priv = f;
	return 0;
}

static u64 map(struct kunit *test, const struct apple_sftl_lwvm_part *part, u64 offset)
{
	u64 disk = U64_MAX;

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(part, offset, &disk), 0);
	return disk;
}

static u64 view_map(struct kunit *test, const struct apple_sftl_lwvm_view *view, u64 offset)
{
	u64 disk = U64_MAX;

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, offset, &disk),
			APPLE_SFTL_LWVM_PAGE_DISK);
	return disk;
}

static void lwvm_chunk_size(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_chunk_shift(TEST_MEDIA), 13);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_chunk_shift(TEST_MEDIA - 512), 0);
	/* iPhone 5 16 GB: 3906250 logical pages, 953 whole 16 MiB chunks. */
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_chunk_shift(3906250ULL * 4096), 24);

	header_init(f->header, 3906250ULL * 4096, 1);
	header_part(f->header, 0, 0, 3ULL << 24, "System");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 3, 0, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, 3906250ULL * 4096, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->chunks, 953);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[0].nr_chunks, 3);
	KUNIT_EXPECT_FALSE(test, f->lwvm->parts[0].pieced);
}

/* In order and back to back: the partition parser adds these, never pieced. */
static void lwvm_contiguous(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *data = &f->lwvm->parts[1];

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "System");
	header_part(f->header, 1, 2 * TEST_CHUNK, 5 * TEST_CHUNK, "Data");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 3, 1, 0);
	header_map(f->header, 4, 1, 1);
	header_map(f->header, 5, 1, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->nr_parts, 2);
	KUNIT_EXPECT_STREQ(test, f->lwvm->parts[0].name, "System");
	KUNIT_EXPECT_STREQ(test, data->name, "Data");
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[0].error, 0);
	KUNIT_EXPECT_EQ(test, data->error, 0);
	KUNIT_EXPECT_FALSE(test, f->lwvm->parts[0].pieced);
	KUNIT_EXPECT_FALSE(test, data->pieced);
	KUNIT_EXPECT_EQ(test, data->nr_chunks, 3);
	KUNIT_EXPECT_EQ(test, map(test, data, 0), 3 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 3 * TEST_CHUNK - 1), 6 * TEST_CHUNK - 1);
}

/*
 * System in order but with gaps, Data out of order between them. Pages on
 * both sides of a chunk border land in unrelated disk chunks.
 */
static void lwvm_interleaved(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *system = &f->lwvm->parts[0];
	struct apple_sftl_lwvm_part *data = &f->lwvm->parts[1];

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 3 * TEST_CHUNK, "System");
	header_part(f->header, 1, 3 * TEST_CHUNK, 6 * TEST_CHUNK, "Data");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 3, 0, 1);
	header_map(f->header, 5, 0, 2);
	header_map(f->header, 6, 1, 0);
	header_map(f->header, 2, 1, 1);
	header_map(f->header, 4, 1, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_TRUE(test, system->pieced);
	KUNIT_EXPECT_TRUE(test, data->pieced);
	KUNIT_EXPECT_EQ(test, data->mapped, 3);

	KUNIT_EXPECT_EQ(test, map(test, system, 0), 1 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, system, TEST_CHUNK - 4096), 2 * TEST_CHUNK - 4096);
	KUNIT_EXPECT_EQ(test, map(test, system, TEST_CHUNK), 3 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, system, 2 * TEST_CHUNK + 512), 5 * TEST_CHUNK + 512);

	KUNIT_EXPECT_EQ(test, map(test, data, 0), 6 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, TEST_CHUNK - 1), 7 * TEST_CHUNK - 1);
	KUNIT_EXPECT_EQ(test, map(test, data, TEST_CHUNK), 2 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK - 4096), 3 * TEST_CHUNK - 4096);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK), 4 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 3 * TEST_CHUNK - 1), 5 * TEST_CHUNK - 1);
}

/* The last chunk is only half used: the size, not the chunk, ends the map. */
static void lwvm_partial_last_chunk(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *data = &f->lwvm->parts[0];
	u64 disk = 0;

	header_init(f->header, TEST_MEDIA, 1);
	header_part(f->header, 0, 0x100000, 0x100000 + 2 * TEST_CHUNK + TEST_CHUNK / 2, "Data");
	header_map(f->header, 7, 0, 0);
	header_map(f->header, 1, 0, 1);
	header_map(f->header, 1023, 0, 2);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_TRUE(test, data->pieced);
	KUNIT_EXPECT_EQ(test, data->nr_chunks, 3);
	KUNIT_EXPECT_EQ(test, map(test, data, TEST_CHUNK + 4096), TEST_CHUNK + 4096);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK), 1023 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 2 * TEST_CHUNK + TEST_CHUNK / 2 - 1),
			1023 * TEST_CHUNK + TEST_CHUNK / 2 - 1);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(data, 2 * TEST_CHUNK + TEST_CHUNK / 2, &disk),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(data, U64_MAX, &disk), -ERANGE);
}

/* A partition the map cannot serve is refused alone; the others stay. */
static void lwvm_broken_partitions(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm *lwvm = f->lwvm;
	u64 disk = 0;

	header_init(f->header, TEST_MEDIA, 5);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "Hole");
	header_part(f->header, 1, 0, 2 * TEST_CHUNK, "Twice");
	header_part(f->header, 2, 0, 1 * TEST_CHUNK, "Beyond");
	header_part(f->header, 3, 4096, 4096, "Empty");
	header_part(f->header, 4, 0, 2 * TEST_CHUNK, "Good");
	header_map(f->header, 10, 0, 1);
	header_map(f->header, 11, 1, 0);
	header_map(f->header, 12, 1, 0);
	header_map(f->header, 13, 1, 1);
	header_map(f->header, 14, 2, 0);
	header_map(f->header, 15, 2, 1);
	header_map(f->header, 21, 4, 0);
	header_map(f->header, 20, 4, 1);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, lwvm), 0);
	KUNIT_EXPECT_EQ(test, lwvm->parts[0].error, -ENODATA);
	KUNIT_EXPECT_EQ(test, lwvm->parts[1].error, -EEXIST);
	KUNIT_EXPECT_EQ(test, lwvm->parts[2].error, -ERANGE);
	KUNIT_EXPECT_EQ(test, lwvm->parts[3].error, -EINVAL);
	KUNIT_EXPECT_EQ(test, lwvm->parts[4].error, 0);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[0].pieced);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[1].pieced);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[2].pieced);
	KUNIT_EXPECT_FALSE(test, lwvm->parts[3].pieced);
	KUNIT_EXPECT_TRUE(test, lwvm->parts[4].pieced);
	KUNIT_EXPECT_EQ(test, lwvm->parts[1].mapped, 3);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_map(&lwvm->parts[0], TEST_CHUNK, &disk), -ERANGE);
	KUNIT_EXPECT_EQ(test, map(test, &lwvm->parts[4], 0), 21 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, &lwvm->parts[4], TEST_CHUNK), 20 * TEST_CHUNK);
}

/* Headers and maps that block/partitions/lwvm.c rejects as a whole. */
static void lwvm_bad_tables(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	u8 *h = f->header;

	header_init(h, TEST_MEDIA, 1);
	header_part(h, 0, 0, TEST_CHUNK, "System");
	header_map(h, 1, 0, 0);
	header_seal(h);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA + TEST_CHUNK, f->lwvm),
			-EBADMSG);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA / 2, f->lwvm), -ENOENT);
	h[100] ^= 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EBADMSG);
	h[0] ^= 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -ENOENT);

	header_init(h, TEST_MEDIA, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EBADMSG);

	/* An owner past the partition count. */
	header_init(h, TEST_MEDIA, 1);
	header_part(h, 0, 0, TEST_CHUNK, "System");
	header_map(h, 1, 0, 0);
	header_map(h, 2, 1, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EINVAL);

	/* A partition in the header chunk. */
	header_init(h, TEST_MEDIA, 1);
	header_part(h, 0, 0, TEST_CHUNK, "System");
	header_map(h, 0, 0, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA, f->lwvm), -EINVAL);

	/* 16 KiB chunks: only 512 lie on the disk. */
	header_init(h, TEST_MEDIA + 4096, 1);
	header_part(h, 0, 0, 16384, "System");
	header_map(h, 512, 0, 0);
	header_seal(h);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA + 4096, f->lwvm), -EINVAL);
	header_map(h, 512, 0xf, 0x111);
	header_map(h, 511, 0, 0);
	header_seal(h);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, TEST_MEDIA + 4096, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->chunks, 512);
	KUNIT_EXPECT_EQ(test, map(test, &f->lwvm->parts[0], 16383), 511 * 16384ULL + 16383);
}

/*
 * Only the scattered partition is listed, from chunk 1 and in order, so the
 * partition parser adds it under its own number, GUID and name; the one it
 * adds to the disk already is cleared. Every view page reads the right
 * disk page.
 */
static void lwvm_view(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_view *view = f->view;
	struct apple_sftl_lwvm_part *data = &f->again->parts[1];
	static const u8 empty[0x80];
	u64 disk = 0;

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "System");
	header_part(f->header, 1, 2 * TEST_CHUNK, 5 * TEST_CHUNK + 512, "Data");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 9, 1, 0);
	header_map(f->header, 4, 1, 1);
	header_map(f->header, 3, 1, 2);
	header_map(f->header, 700, 1, 3);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_view(f->header, f->lwvm, view), 1);
	KUNIT_EXPECT_EQ(test, view->media_bytes, TEST_MEDIA);

	/* The partition parser's checks pass, and Data is now in order. */
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(view->header, TEST_MEDIA, f->again), 0);
	KUNIT_EXPECT_EQ(test, f->again->nr_parts, 2);
	KUNIT_EXPECT_EQ(test, f->again->parts[0].error, -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, view->header + 0x200, empty, sizeof(empty));
	KUNIT_EXPECT_EQ(test, data->error, 0);
	KUNIT_EXPECT_FALSE(test, data->pieced);
	KUNIT_EXPECT_STREQ(test, data->name, "Data");
	KUNIT_EXPECT_MEMEQ(test, view->header + 0x280, f->header + 0x280, 0x80);
	KUNIT_EXPECT_EQ(test, data->nr_chunks, 4);
	KUNIT_EXPECT_EQ(test, map(test, data, 0), 1 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, map(test, data, 3 * TEST_CHUNK + 511), 4 * TEST_CHUNK + 511);
	KUNIT_EXPECT_MEMEQ(test, view->header, f->header, 0x2c);

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 0, &disk),
			APPLE_SFTL_LWVM_PAGE_HEADER);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 4095, &disk),
			APPLE_SFTL_LWVM_PAGE_HEADER);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 4096, &disk),
			APPLE_SFTL_LWVM_PAGE_ZERO);
	KUNIT_EXPECT_EQ(test, view_map(test, view, TEST_CHUNK), 9 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 2 * TEST_CHUNK - 1), 10 * TEST_CHUNK - 1);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 2 * TEST_CHUNK), 4 * TEST_CHUNK);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 3 * TEST_CHUNK + 4096), 3 * TEST_CHUNK + 4096);
	KUNIT_EXPECT_EQ(test, view_map(test, view, 4 * TEST_CHUNK + 511), 700 * TEST_CHUNK + 511);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, 5 * TEST_CHUNK, &disk),
			APPLE_SFTL_LWVM_PAGE_ZERO);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view_map(view, TEST_MEDIA, &disk),
			APPLE_SFTL_LWVM_PAGE_ZERO);
}

/* Nothing scattered, nothing to list; broken partitions are left out too. */
static void lwvm_view_empty(struct kunit *test)
{
	struct lwvm_fixture *f = test->priv;

	header_init(f->header, TEST_MEDIA, 2);
	header_part(f->header, 0, 0, 2 * TEST_CHUNK, "System");
	header_part(f->header, 1, 2 * TEST_CHUNK, 4 * TEST_CHUNK, "Hole");
	header_map(f->header, 1, 0, 0);
	header_map(f->header, 2, 0, 1);
	header_map(f->header, 9, 1, 1);
	header_seal(f->header);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->header, TEST_MEDIA, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[1].error, -ENODATA);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_view(f->header, f->lwvm, f->view), 0);
}

static void header_run(u8 *h, unsigned int owner, unsigned int index,
		       unsigned int disk_chunk, unsigned int count)
{
	while (count--)
		header_map(h, disk_chunk++, owner, index++);
}

#define P105_MEDIA		64000000000ULL
#define P105_CHUNK		(64ULL << 20)
#define P105_BACKUP_LBA		16383U
#define P105_SYSTEM_BEGIN	24576ULL
#define P105_SYSTEM_END		2716184576ULL
#define P105_DATA_OLD_END	63417901056ULL
#define P105_DATA_NEW_END	45665857536ULL
#define P105_ROOT_END		62881030144ULL

static const u8 p105_type_hfs[16] = {
	0x48, 0x46, 0x53, 0x00, 0x00, 0x00, 0x11, 0xaa,
	0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
};

static const u8 p105_type_linux[16] = {
	0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
	0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
};

static const u8 p105_type_xbootldr[16] = {
	0xbc, 0x13, 0xc2, 0xff, 0x59, 0xe6, 0x42, 0x62,
	0xa3, 0x52, 0xb2, 0x75, 0xfd, 0x6f, 0x71, 0x72,
};

static const u8 p105_install_media_id[16] = {
	0xef, 0x18, 0x1d, 0xa3, 0x55, 0x60, 0x4b, 0x31,
	0x9c, 0x70, 0xe4, 0x8c, 0xfb, 0x42, 0x39, 0xb4,
};

static const u8 p105_install_system_id[16] = {
	0x31, 0x5a, 0x98, 0xb8, 0x91, 0x5b, 0x4f, 0xf3,
	0xb8, 0x08, 0xaf, 0x91, 0x42, 0x88, 0x0c, 0x14,
};

static const u8 p105_install_data_id[16] = {
	0x83, 0x67, 0x92, 0x28, 0x72, 0x15, 0x41, 0x8a,
	0xba, 0xef, 0x43, 0x0b, 0xd8, 0xb2, 0x3f, 0x17,
};

static const u8 p105_install_linux_id[16] = {
	0x7c, 0x4d, 0xd2, 0x82, 0x0b, 0xec, 0x4c, 0x14,
	0x88, 0xf2, 0x01, 0x86, 0xfb, 0x55, 0x9d, 0xf1,
};

static const u8 p105_current_media_id[16] = {
	0xe7, 0xe8, 0x00, 0x43, 0xa0, 0x81, 0x47, 0x55,
	0x8b, 0xc1, 0x34, 0x16, 0x7f, 0xb9, 0x16, 0xb4,
};

static const u8 p105_current_system_id[16] = {
	0x35, 0x3c, 0x70, 0xb5, 0x72, 0xce, 0x47, 0x1b,
	0x80, 0xf6, 0x00, 0x0b, 0xe2, 0x89, 0xfb, 0x3b,
};

static const u8 p105_current_data_id[16] = {
	0x13, 0x05, 0x8c, 0x50, 0x34, 0xce, 0x44, 0x3c,
	0x91, 0x56, 0x4c, 0xf9, 0x7a, 0x5b, 0xf6, 0x29,
};

static const u8 p105_current_linux_id[16] = {
	0xf4, 0xd8, 0x73, 0xca, 0x32, 0xc4, 0x5e, 0x9e,
	0xb0, 0xd5, 0xb4, 0x6b, 0xe1, 0x73, 0xc1, 0x46,
};

static const u8 p105_current_boot_id[16] = {
	0xef, 0xf6, 0x2b, 0x75, 0x57, 0xab, 0x4f, 0x52,
	0x9e, 0xd4, 0xd1, 0x23, 0x51, 0x5f, 0xe1, 0x2e,
};

static void p105_part_id(u8 *header, u32 part, const u8 *id)
{
	memcpy(header + 0x200 + part * 0x80 + 16, id, 16);
}

static void p105_header_init(u8 *header, u32 count, const u8 *media_id)
{
	u32 k;

	header_init(header, P105_MEDIA, count);
	memcpy(header + 0x10, media_id, 16);
	for (k = P105_MEDIA / P105_CHUNK; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, header + 0x800 + 2 * k);
}

static void p105_ios_header(u8 *header, const u8 *media_id,
			    const u8 *system_id, const u8 *data_id)
{
	p105_header_init(header, 2, media_id);
	header_part(header, 0, P105_SYSTEM_BEGIN, P105_SYSTEM_END, "System");
	memcpy(header + 0x200, p105_type_hfs, sizeof(p105_type_hfs));
	p105_part_id(header, 0, system_id);
	header_part(header, 1, P105_SYSTEM_END, P105_DATA_OLD_END, "Data");
	memcpy(header + 0x280, p105_type_hfs, sizeof(p105_type_hfs));
	p105_part_id(header, 1, data_id);
	put_unaligned_le64(0x3000000000000ULL, header + 0x280 + 48);
	header_run(header, 0, 0, 1, 41);
	header_run(header, 1, 0, 42, 905);
	header_seal(header);
}

static void p105_linux_header(u8 *header, const u8 *media_id,
			      const u8 *system_id, const u8 *data_id,
			      const u8 *linux_id)
{
	p105_ios_header(header, media_id, system_id, data_id);
	put_unaligned_le32(3, header + 0x28);
	put_unaligned_le64(P105_DATA_NEW_END, header + 0x280 + 40);
	header_part(header, 2, P105_DATA_NEW_END, P105_DATA_OLD_END, "Linux");
	memcpy(header + 0x300, p105_type_linux, sizeof(p105_type_linux));
	p105_part_id(header, 2, linux_id);
	header_run(header, 2, 0, 682, 265);
	header_seal(header);
}

static struct apple_sftl_lwvm_update_headers *p105_ios_update(struct kunit *test)
{
	struct apple_sftl_lwvm_update_headers *request;

	request = kunit_kzalloc(test, sizeof(*request), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, request);
	p105_ios_header(request->before, p105_install_media_id,
			p105_install_system_id, p105_install_data_id);
	p105_linux_header(request->after, p105_install_media_id,
			  p105_install_system_id, p105_install_data_id,
			  p105_install_linux_id);
	return request;
}

static struct apple_sftl_lwvm_update_headers *p105_boot_update(struct kunit *test)
{
	struct apple_sftl_lwvm_update_headers *request;

	request = kunit_kzalloc(test, sizeof(*request), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, request);
	p105_linux_header(request->before, p105_current_media_id,
			  p105_current_system_id, p105_current_data_id,
			  p105_current_linux_id);
	memcpy(request->after, request->before, APPLE_SFTL_LWVM_HEADER_BYTES);
	put_unaligned_le32(4, request->after + 0x28);
	put_unaligned_le64(P105_ROOT_END, request->after + 0x300 + 40);
	header_part(request->after, 3, P105_ROOT_END, P105_DATA_OLD_END, "Boot");
	memcpy(request->after + 0x380, p105_type_xbootldr,
	       sizeof(p105_type_xbootldr));
	p105_part_id(request->after, 3, p105_current_boot_id);
	header_run(request->after, 3, 0, 939, 8);
	header_seal(request->after);
	return request;
}

enum update_event {
	UPDATE_READ_PRIMARY = 1,
	UPDATE_READ_BACKUP,
	UPDATE_CONSUME,
	UPDATE_WRITE_PRIMARY,
	UPDATE_WRITE_BACKUP,
	UPDATE_FLUSH,
};

enum update_write_result {
	UPDATE_WRITE_OK,
	UPDATE_WRITE_ERROR_UNCHANGED,
	UPDATE_WRITE_ERROR_LANDED,
	UPDATE_WRITE_ERROR_TORN,
	UPDATE_WRITE_ERROR_BLANK,
};

struct update_fixture {
	u8 primary[APPLE_SFTL_LWVM_HEADER_BYTES];
	u8 backup[APPLE_SFTL_LWVM_HEADER_BYTES];
	u8 events[32];
	u32 nr_events;
	u32 read_calls;
	u32 flush_calls;
	int fail_read_at;
	int fail_flush_at;
	enum update_write_result primary_result;
	enum update_write_result backup_result;
	bool corrupt_backup_after_first_flush;
	bool corrupt_primary_after_final_flush;
	bool consumed;
	bool write_before_consume;
};

static void update_record(struct update_fixture *fixture, enum update_event event)
{
	if (fixture->nr_events < ARRAY_SIZE(fixture->events))
		fixture->events[fixture->nr_events] = event;
	fixture->nr_events++;
}

static int update_read(void *priv, u32 logical_page, u8 *data)
{
	struct update_fixture *fixture = priv;
	const u8 *source;

	fixture->read_calls++;
	if (logical_page == 0) {
		update_record(fixture, UPDATE_READ_PRIMARY);
		source = fixture->primary;
	} else if (logical_page == P105_BACKUP_LBA) {
		update_record(fixture, UPDATE_READ_BACKUP);
		source = fixture->backup;
	} else {
		return -ERANGE;
	}
	if (fixture->fail_read_at == fixture->read_calls)
		return -EIO;
	memcpy(data, source, APPLE_SFTL_LWVM_HEADER_BYTES);
	return 0;
}

static int update_write_result(u8 *target, const u8 *data,
			       enum update_write_result result)
{
	switch (result) {
	case UPDATE_WRITE_OK:
		memcpy(target, data, APPLE_SFTL_LWVM_HEADER_BYTES);
		return 0;
	case UPDATE_WRITE_ERROR_UNCHANGED:
		return -EIO;
	case UPDATE_WRITE_ERROR_LANDED:
		memcpy(target, data, APPLE_SFTL_LWVM_HEADER_BYTES);
		return -EIO;
	case UPDATE_WRITE_ERROR_TORN:
		memcpy(target, data, APPLE_SFTL_LWVM_HEADER_BYTES);
		target[0x100] ^= 1;
		return -EIO;
	case UPDATE_WRITE_ERROR_BLANK:
		memset(target, 0xff, APPLE_SFTL_LWVM_HEADER_BYTES);
		return -EIO;
	}
	return -EINVAL;
}

static int update_write(void *priv, u32 logical_page, const u8 *data)
{
	struct update_fixture *fixture = priv;

	if (!fixture->consumed)
		fixture->write_before_consume = true;
	if (logical_page == 0) {
		update_record(fixture, UPDATE_WRITE_PRIMARY);
		return update_write_result(fixture->primary, data,
					   fixture->primary_result);
	}
	if (logical_page == P105_BACKUP_LBA) {
		update_record(fixture, UPDATE_WRITE_BACKUP);
		return update_write_result(fixture->backup, data,
					   fixture->backup_result);
	}
	return -ERANGE;
}

static int update_flush(void *priv)
{
	struct update_fixture *fixture = priv;

	fixture->flush_calls++;
	update_record(fixture, UPDATE_FLUSH);
	if (fixture->fail_flush_at == fixture->flush_calls)
		return -EIO;
	if (fixture->corrupt_backup_after_first_flush && fixture->flush_calls == 1)
		fixture->backup[0x100] ^= 1;
	if (fixture->corrupt_primary_after_final_flush && fixture->flush_calls == 2)
		fixture->primary[0x100] ^= 1;
	return 0;
}

static int update_consume(void *priv)
{
	struct update_fixture *fixture = priv;

	update_record(fixture, UPDATE_CONSUME);
	if (fixture->consumed)
		return -EALREADY;
	fixture->consumed = true;
	return 0;
}

static const struct apple_sftl_lwvm_update_io update_io = {
	.read = update_read,
	.write = update_write,
	.flush = update_flush,
	.consume = update_consume,
};

static struct update_fixture *update_fixture(struct kunit *test,
					     const struct apple_sftl_lwvm_update_headers *request,
					      bool primary_after, bool backup_after)
{
	struct update_fixture *fixture;

	fixture = kunit_kzalloc(test, sizeof(*fixture), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fixture);
	memcpy(fixture->primary, primary_after ? request->after : request->before,
	       APPLE_SFTL_LWVM_HEADER_BYTES);
	memcpy(fixture->backup, backup_after ? request->after : request->before,
	       APPLE_SFTL_LWVM_HEADER_BYTES);
	return fixture;
}

static void expect_events(struct kunit *test, const struct update_fixture *fixture,
			  const u8 *expected, size_t count)
{
	KUNIT_ASSERT_EQ(test, fixture->nr_events, (u32)count);
	KUNIT_EXPECT_MEMEQ(test, fixture->events, expected, count);
}

static void fence_sentinel(struct apple_sftl_lwvm_fence *fence)
{
	memset(fence, 0xa5, sizeof(*fence));
}

static void expect_sha256(struct kunit *test, const u8 *data, const u8 *expected)
{
	u8 digest[SHA256_DIGEST_SIZE];

	sha256(data, APPLE_SFTL_LWVM_HEADER_BYTES, digest);
	KUNIT_EXPECT_MEMEQ(test, digest, expected, sizeof(digest));
}

static void lwvm_p105_update_validation(struct kunit *test)
{
	/* Exact Nov 4 physical primary headers captured before and after the
	 * count-2 to count-3 install. The generated resize-hfs fixture starts
	 * 20,480 bytes earlier and is not a hardware qualification vector.
	 */
	static const u8 before_sha256[SHA256_DIGEST_SIZE] = {
		0x44, 0x52, 0x0d, 0x3f, 0xcb, 0x5c, 0xba, 0x48,
		0x29, 0x18, 0xc7, 0x90, 0x66, 0x1a, 0xb4, 0x71,
		0x46, 0xaf, 0x80, 0xf6, 0x10, 0xd5, 0x1f, 0x84,
		0xab, 0x7c, 0xee, 0xe1, 0xfe, 0x8a, 0x69, 0x34,
	};
	static const u8 after_sha256[SHA256_DIGEST_SIZE] = {
		0x73, 0x66, 0x09, 0x1b, 0x7b, 0xd5, 0xb8, 0xef,
		0xdd, 0x1b, 0xb9, 0xc4, 0xb6, 0x6a, 0x21, 0x3c,
		0xc6, 0x78, 0x97, 0x7e, 0xa3, 0xe9, 0x62, 0x54,
		0xd4, 0xdf, 0xe6, 0xf6, 0xa9, 0xc3, 0x3b, 0xb6,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	u32 transition = 0xa5a5a5a5;
	int ret;

	expect_sha256(test, request->before, before_sha256);
	expect_sha256(test, request->after, after_sha256);
	memset(&fence, 0xa5, sizeof(fence));
	unchanged = fence;
	ret = apple_sftl_lwvm_validate_update(request, P105_MEDIA, &fence,
					      &transition);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, transition,
			APPLE_SFTL_LWVM_TRANSITION_IOS_DATA_TO_LINUX_P3);
	KUNIT_EXPECT_EQ(test, fence.nr_extents, (u8)1);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 265U);
	KUNIT_EXPECT_EQ(test, fence.extent[0].first_page, 682U * 16384U);
	KUNIT_EXPECT_EQ(test, fence.extent[0].nr_pages, 4333995U);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 0));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(&fence,
							     946U * 16384U + 8618U));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence,
							      946U * 16384U + 8619U));

	request->after[0x100] ^= 1;
	header_seal(request->after);
	fence = unchanged;
	transition = 0xa5a5a5a5;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_validate_update(request, P105_MEDIA,
							      &fence, &transition),
			-EOPNOTSUPP);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	KUNIT_EXPECT_EQ(test, transition, 0xa5a5a5a5U);
	request->after[0x100] ^= 1;
	header_seal(request->after);

	fence = unchanged;
	transition = 0xa5a5a5a5;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_validate_update(request,
							      P105_MEDIA - 4096,
							      &fence, &transition),
			-ENODEV);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
}

static void lwvm_p105_boot_validation(struct kunit *test)
{
	/* Exact Nov 30 count-3 header and its derived sole-XBOOTLDR result.
	 * The historical live count-4 header used another p3 identity, so it is
	 * evidence for geometry only and is intentionally not admitted as a pair.
	 */
	static const u8 before_sha256[SHA256_DIGEST_SIZE] = {
		0x86, 0x42, 0xbf, 0xc0, 0xb3, 0x45, 0x8d, 0x70,
		0x24, 0x80, 0xb7, 0x88, 0xa5, 0x2a, 0x6b, 0xe2,
		0x7b, 0x0c, 0xca, 0xf8, 0xc3, 0x5c, 0xec, 0xf8,
		0xf4, 0x69, 0x55, 0x8d, 0x42, 0xe8, 0xae, 0xe9,
	};
	static const u8 after_sha256[SHA256_DIGEST_SIZE] = {
		0x25, 0x33, 0x70, 0xb7, 0xc6, 0x30, 0x4b, 0xae,
		0xd2, 0x67, 0x72, 0xde, 0xa6, 0xcb, 0x12, 0x3c,
		0xc9, 0x41, 0x9f, 0x53, 0x20, 0x2e, 0x15, 0x82,
		0x16, 0xf0, 0x2f, 0xfb, 0x0d, 0x5f, 0x0c, 0xfd,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_boot_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	u32 transition = 0xa5a5a5a5;
	u32 root_end, boot_first;

	expect_sha256(test, request->before, before_sha256);
	expect_sha256(test, request->after, after_sha256);
	memset(&fence, 0xa5, sizeof(fence));
	unchanged = fence;
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_validate_update(request, P105_MEDIA,
							      &fence, &transition), 0);
	KUNIT_EXPECT_EQ(test, transition,
			APPLE_SFTL_LWVM_TRANSITION_LINUX_P3_TO_XBOOTLDR_P4);
	KUNIT_EXPECT_EQ(test, fence.nr_extents, (u8)2);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 265U);
	KUNIT_EXPECT_EQ(test, fence.extent[0].first_page, 682U * 16384U);
	KUNIT_EXPECT_EQ(test, fence.extent[0].nr_pages, 4202923U);
	KUNIT_EXPECT_EQ(test, fence.extent[1].first_page, 939U * 16384U);
	KUNIT_EXPECT_EQ(test, fence.extent[1].nr_pages, 131072U);
	root_end = fence.extent[0].first_page + fence.extent[0].nr_pages;
	boot_first = fence.extent[1].first_page;
	KUNIT_EXPECT_EQ(test, boot_first - root_end, 7765U);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, root_end));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence,
							      boot_first - 1));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(&fence, boot_first));

	request->after[0x380 + 56] = 'X';
	header_seal(request->after);
	fence = unchanged;
	transition = 0xa5a5a5a5;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_validate_update(request, P105_MEDIA,
							      &fence, &transition),
			-EOPNOTSUPP);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	KUNIT_EXPECT_EQ(test, transition, 0xa5a5a5a5U);
}

static void lwvm_update_abi(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, sizeof(struct apple_sftl_lwvm_update_caps), (size_t)64);
	KUNIT_EXPECT_EQ(test, sizeof(struct apple_sftl_lwvm_update_headers),
			(size_t)8192);
	KUNIT_EXPECT_EQ(test, sizeof(struct apple_sftl_lwvm_update), (size_t)16);
	KUNIT_EXPECT_EQ(test, _IOC_TYPE(APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS), 0xf7U);
	KUNIT_EXPECT_EQ(test, _IOC_NR(APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS), 0U);
	KUNIT_EXPECT_EQ(test, _IOC_SIZE(APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS), 64U);
	KUNIT_EXPECT_EQ(test, _IOC_DIR(APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS),
			_IOC_READ);
	KUNIT_EXPECT_EQ(test, _IOC_TYPE(APPLE_SFTL_IOC_UPDATE_LWVM), 0xf7U);
	KUNIT_EXPECT_EQ(test, _IOC_NR(APPLE_SFTL_IOC_UPDATE_LWVM), 1U);
	KUNIT_EXPECT_EQ(test, _IOC_SIZE(APPLE_SFTL_IOC_UPDATE_LWVM), 16U);
	KUNIT_EXPECT_EQ(test, _IOC_DIR(APPLE_SFTL_IOC_UPDATE_LWVM), _IOC_WRITE);
#ifdef CONFIG_ARM
	KUNIT_EXPECT_EQ(test, (u32)APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS,
			0x8040f700U);
	KUNIT_EXPECT_EQ(test, (u32)APPLE_SFTL_IOC_UPDATE_LWVM, 0x4010f701U);
#endif
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_PROGRAM_READY, 0x01U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_JOURNAL_READY, 0x02U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_HEADERS_READABLE, 0x04U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_HEADERS_IDENTICAL, 0x08U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_HEADERS_VALID, 0x10U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_UPDATE_AVAILABLE, 0x20U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_HEADERS_SAME_MEDIA, 0x40U);
	KUNIT_EXPECT_EQ(test, APPLE_SFTL_LWVM_CAP_UPDATE_CONSUMED, 0x80U);
}

static struct apple_sftl_lwvm_update_gate valid_update_gate(void)
{
	return (struct apple_sftl_lwvm_update_gate) {
		.whole_disk = true,
		.admin = true,
		.read_open = true,
		.exclusive = true,
		.effective_read_only = true,
		.local_read_only = true,
		.mutation_capable = true,
		.fenced_write = true,
		.media_bytes = P105_MEDIA,
		.backup_lba = P105_BACKUP_LBA,
	};
}

static void lwvm_update_admission(struct kunit *test)
{
	struct apple_sftl_lwvm_update_gate gate = valid_update_gate();
	struct apple_sftl_lwvm_update update = {
		.headers_ptr = 0x1000,
		.headers_bytes = APPLE_SFTL_LWVM_UPDATE_BYTES,
	};

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), 0);
	gate.whole_disk = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -ENOTTY);
	gate = valid_update_gate();
	gate.admin = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EPERM);
	gate = valid_update_gate();
	gate.read_open = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EBADF);
	gate = valid_update_gate();
	gate.write_open = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EBADF);
	gate = valid_update_gate();
	gate.write_ioctl = true;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EBADF);
	gate = valid_update_gate();
	gate.exclusive = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EBUSY);
	gate = valid_update_gate();
	gate.effective_read_only = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EBUSY);
	gate = valid_update_gate();
	gate.local_read_only = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EBUSY);
	gate = valid_update_gate();
	gate.mutation_capable = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EROFS);
	gate = valid_update_gate();
	gate.fenced_write = false;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -EOPNOTSUPP);
	gate = valid_update_gate();
	gate.media_bytes--;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -ENODEV);
	gate = valid_update_gate();
	gate.backup_lba--;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_admit(&gate), -ENODEV);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_result(0, true),
			APPLE_SFTL_LWVM_UPDATE_INSTALL);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_result(-EINVAL, false),
			APPLE_SFTL_LWVM_UPDATE_UNCHANGED);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_result(-EIO, true),
			APPLE_SFTL_LWVM_UPDATE_FAIL_CLOSED);

	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_envelope(&update), 0);
	update.headers_ptr = 0;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_envelope(&update), 0);
	update.headers_ptr = 0x1000;
	update.headers_bytes--;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_envelope(&update), -EINVAL);
	update.headers_bytes = APPLE_SFTL_LWVM_UPDATE_BYTES;
	update.reserved = 1;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_envelope(&update), -EINVAL);
#if BITS_PER_LONG == 32
	update.reserved = 0;
	update.headers_ptr = 1ULL << 32 | 0x1000;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update_envelope(&update), -EINVAL);
#endif
}

static void lwvm_update_before_before(struct kunit *test)
{
	static const u8 expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
		UPDATE_FLUSH, UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, false, false);
	struct apple_sftl_lwvm_fence fence;

	fence_sentinel(&fence);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), 0);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_FALSE(test, fixture->write_before_consume);
	KUNIT_EXPECT_EQ(test, fixture->flush_calls, 2U);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, fixture->backup, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_EQ(test, fence.nr_extents, (u8)1);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 265U);
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));
}

static void lwvm_update_resume(struct kunit *test)
{
	static const u8 expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_FLUSH, UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY,
		UPDATE_READ_PRIMARY, UPDATE_FLUSH, UPDATE_READ_PRIMARY,
		UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, false, true);
	struct apple_sftl_lwvm_fence fence;

	fence_sentinel(&fence);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), 0);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_FALSE(test, fixture->write_before_consume);
	KUNIT_EXPECT_EQ(test, fixture->flush_calls, 2U);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, fixture->backup, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));
}

static void lwvm_update_after_after(struct kunit *test)
{
	static const u8 expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_FLUSH, UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, true, true);
	struct apple_sftl_lwvm_fence fence;

	fence_sentinel(&fence);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), 0);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_EQ(test, fixture->flush_calls, 1U);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 265U);
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));
}

static void lwvm_update_rejects_unexpected_pair(struct kunit *test)
{
	static const u8 expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, true, false);
	struct apple_sftl_lwvm_fence fence, unchanged;

	fence_sentinel(&fence);
	unchanged = fence;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), -EUCLEAN);
	KUNIT_EXPECT_FALSE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));

	fixture = update_fixture(test, request, false, true);
	memset(fixture->primary, 0, APPLE_SFTL_LWVM_HEADER_BYTES);
	fence_sentinel(&fence);
	unchanged = fence;
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), -EUCLEAN);
	KUNIT_EXPECT_FALSE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));
}

static void lwvm_update_backup_write_failures(struct kunit *test)
{
	static const u8 write_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP,
	};
	static const u8 second_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	struct update_fixture *fixture;
	int ret;

	fixture = update_fixture(test, request, false, false);
	fixture->backup_result = UPDATE_WRITE_ERROR_UNCHANGED;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_FALSE(test, fixture->write_before_consume);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, write_expected, ARRAY_SIZE(write_expected));

	fixture->nr_events = 0;
	fixture->read_calls = 0;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EALREADY);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, second_expected, ARRAY_SIZE(second_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->backup_result = UPDATE_WRITE_ERROR_TORN;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, write_expected, ARRAY_SIZE(write_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->backup_result = UPDATE_WRITE_ERROR_BLANK;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, write_expected, ARRAY_SIZE(write_expected));
}

static void lwvm_update_landed_provider_errors(struct kunit *test)
{
	static const u8 expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
		UPDATE_FLUSH, UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, false, false);
	struct apple_sftl_lwvm_fence fence;

	fixture->backup_result = UPDATE_WRITE_ERROR_LANDED;
	fixture->primary_result = UPDATE_WRITE_ERROR_LANDED;
	fence_sentinel(&fence);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), 0);
	KUNIT_EXPECT_FALSE(test, fixture->write_before_consume);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, fixture->backup, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));
}

static void lwvm_update_backup_durability_failures(struct kunit *test)
{
	static const u8 flush_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
	};
	static const u8 verify_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	struct update_fixture *fixture;
	int ret;

	fixture = update_fixture(test, request, false, false);
	fixture->fail_flush_at = 1;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->before,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, flush_expected, ARRAY_SIZE(flush_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->corrupt_backup_after_first_flush = true;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->before,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, verify_expected, ARRAY_SIZE(verify_expected));
}

static void lwvm_update_primary_failure_resume(struct kunit *test)
{
	static const u8 failed_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
	};
	static const u8 resumed_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_FLUSH, UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY,
		UPDATE_READ_PRIMARY, UPDATE_FLUSH, UPDATE_READ_PRIMARY,
		UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, false, false);
	struct apple_sftl_lwvm_fence fence, unchanged;
	int ret;

	fixture->primary_result = UPDATE_WRITE_ERROR_UNCHANGED;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->before,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, fixture->backup, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, failed_expected, ARRAY_SIZE(failed_expected));

	fixture->consumed = false;
	fixture->primary_result = UPDATE_WRITE_OK;
	fixture->nr_events = 0;
	fixture->read_calls = 0;
	fixture->flush_calls = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), 0);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	expect_events(test, fixture, resumed_expected, ARRAY_SIZE(resumed_expected));
}

static void lwvm_update_final_failure_replay(struct kunit *test)
{
	static const u8 failed_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
		UPDATE_FLUSH,
	};
	static const u8 replay_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_FLUSH, UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture = update_fixture(test, request, false, false);
	struct apple_sftl_lwvm_fence fence, unchanged;
	int ret;

	fixture->fail_flush_at = 2;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, fixture->primary, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, fixture->backup, request->after,
			   APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, failed_expected, ARRAY_SIZE(failed_expected));

	fixture->consumed = false;
	fixture->fail_flush_at = 0;
	fixture->nr_events = 0;
	fixture->read_calls = 0;
	fixture->flush_calls = 0;
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_update(request, P105_MEDIA,
						     P105_BACKUP_LBA, &update_io,
						    fixture, &fence), 0);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 265U);
	expect_events(test, fixture, replay_expected, ARRAY_SIZE(replay_expected));
}

static void lwvm_update_readback_failure(struct kunit *test)
{
	static const u8 immediate_backup_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP,
	};
	static const u8 durable_backup_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP,
	};
	static const u8 immediate_primary_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct update_fixture *fixture;
	struct apple_sftl_lwvm_fence fence, unchanged;
	int ret;

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 3;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_FALSE(test, fixture->write_before_consume);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, immediate_backup_expected,
		      ARRAY_SIZE(immediate_backup_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 4;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, durable_backup_expected,
		      ARRAY_SIZE(durable_backup_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 5;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, immediate_primary_expected,
		      ARRAY_SIZE(immediate_primary_expected));
}

static void lwvm_update_initial_read_failures(struct kunit *test)
{
	static const u8 primary_expected[] = { UPDATE_READ_PRIMARY };
	static const u8 backup_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	struct update_fixture *fixture;
	int ret;

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 1;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_FALSE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, primary_expected, ARRAY_SIZE(primary_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 2;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_EXPECT_FALSE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, backup_expected, ARRAY_SIZE(backup_expected));
}

static void lwvm_update_primary_media_failures(struct kunit *test)
{
	static const u8 expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	struct update_fixture *fixture;
	int ret;

	fixture = update_fixture(test, request, false, false);
	fixture->primary_result = UPDATE_WRITE_ERROR_TORN;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_EQ(test, fixture->flush_calls, 1U);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));

	fixture = update_fixture(test, request, false, false);
	fixture->primary_result = UPDATE_WRITE_ERROR_BLANK;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_EQ(test, fixture->flush_calls, 1U);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, expected, ARRAY_SIZE(expected));
}

static void lwvm_update_final_read_failures(struct kunit *test)
{
	static const u8 primary_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
		UPDATE_FLUSH, UPDATE_READ_PRIMARY,
	};
	static const u8 backup_expected[] = {
		UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP, UPDATE_CONSUME,
		UPDATE_WRITE_BACKUP, UPDATE_READ_BACKUP, UPDATE_FLUSH,
		UPDATE_READ_BACKUP, UPDATE_WRITE_PRIMARY, UPDATE_READ_PRIMARY,
		UPDATE_FLUSH, UPDATE_READ_PRIMARY, UPDATE_READ_BACKUP,
	};
	struct apple_sftl_lwvm_update_headers *request = p105_ios_update(test);
	struct apple_sftl_lwvm_fence fence, unchanged;
	struct update_fixture *fixture;
	int ret;

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 6;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, primary_expected, ARRAY_SIZE(primary_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->fail_read_at = 7;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, backup_expected, ARRAY_SIZE(backup_expected));

	fixture = update_fixture(test, request, false, false);
	fixture->corrupt_primary_after_final_flush = true;
	fence_sentinel(&fence);
	unchanged = fence;
	ret = apple_sftl_lwvm_update(request, P105_MEDIA, P105_BACKUP_LBA,
				     &update_io, fixture, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	KUNIT_EXPECT_TRUE(test, fixture->consumed);
	KUNIT_EXPECT_MEMEQ(test, &fence, &unchanged, sizeof(fence));
	expect_events(test, fixture, backup_expected, ARRAY_SIZE(backup_expected));
}

/*
 * The 16 GB iPad mini 1 (P105) as iOS 9.3.5 left it after the Linux
 * partition was added: System scattered over six runs, Data in order, and
 * Linux (3) in three runs, partial last chunk included. The view must
 * read the sectors the dm-linear table that booted it named:
 * 0 19529728 @ 8978432, 19529728 163840 @ 30048256, 19693568 532840 @ 30474240.
 */
static void lwvm_p105_16gb(struct kunit *test)
{
	static const u8 linux_guid[16] = {
		0x17, 0x46, 0xa4, 0x6a, 0xff, 0xc1, 0x4a, 0x28,
		0x84, 0x4f, 0x0b, 0x16, 0x8b, 0x79, 0x18, 0x5f,
	};
	const u64 media = 3906250ULL * 4096, chunk = 1ULL << 24;
	struct lwvm_fixture *f = test->priv;
	struct apple_sftl_lwvm_part *linux_part = &f->lwvm->parts[2];
	struct apple_sftl_lwvm_part *in_view = &f->again->parts[2];
	u8 *h = f->header;

	header_init(h, media, 3);
	header_part(h, 0, 0x6000, 0x87bd9000, "System");
	header_part(h, 1, 0x87bd9000, 0x147bd9000, "Data");
	header_part(h, 2, 0x147bd9000, 0x3b1006000, "Linux");
	memcpy(h + 0x200 + 2 * 0x80 + 16, linux_guid, sizeof(linux_guid));
	header_run(h, 0, 0, 1, 81);
	header_run(h, 0, 81, 924, 3);
	header_run(h, 0, 84, 913, 4);
	header_run(h, 0, 88, 870, 43);
	header_run(h, 0, 131, 927, 3);
	header_run(h, 0, 134, 922, 2);
	header_run(h, 1, 0, 82, 192);
	header_run(h, 2, 0, 274, 596);
	header_run(h, 2, 596, 917, 5);
	header_run(h, 2, 601, 930, 17);
	header_seal(h);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(h, media, f->lwvm), 0);
	KUNIT_EXPECT_EQ(test, f->lwvm->chunks, 953);
	KUNIT_EXPECT_TRUE(test, f->lwvm->parts[0].pieced);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[0].nr_chunks, 136);
	KUNIT_EXPECT_FALSE(test, f->lwvm->parts[1].pieced);
	KUNIT_EXPECT_EQ(test, f->lwvm->parts[1].error, 0);
	KUNIT_EXPECT_TRUE(test, linux_part->pieced);
	KUNIT_EXPECT_EQ(test, linux_part->nr_chunks, 618);
	KUNIT_EXPECT_EQ(test, linux_part->end - linux_part->begin, 20226408ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 0), 8978432ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 19529728ULL * 512 - 1),
			(8978432ULL + 19529728) * 512 - 1);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 19529728ULL * 512), 30048256ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 19693568ULL * 512), 30474240ULL * 512);
	KUNIT_EXPECT_EQ(test, map(test, linux_part, 20226408ULL * 512 - 1),
			(30474240ULL + 532840) * 512 - 1);

	/* System, then Linux from chunk 137: in order, same number and GUID. */
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_view(h, f->lwvm, f->view), 2);
	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_decode(f->view->header, media, f->again), 0);
	KUNIT_EXPECT_EQ(test, f->again->parts[0].error, 0);
	KUNIT_EXPECT_FALSE(test, f->again->parts[0].pieced);
	KUNIT_EXPECT_EQ(test, f->again->parts[0].chunk[0], 1);
	KUNIT_EXPECT_EQ(test, f->again->parts[1].error, -EINVAL);
	KUNIT_EXPECT_EQ(test, in_view->error, 0);
	KUNIT_EXPECT_FALSE(test, in_view->pieced);
	KUNIT_EXPECT_STREQ(test, in_view->name, "Linux");
	KUNIT_EXPECT_MEMEQ(test, in_view->guid, linux_guid, sizeof(linux_guid));
	KUNIT_EXPECT_EQ(test, in_view->chunk[0], 137);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk), 8978432ULL * 512);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk + 19529728ULL * 512),
			30048256ULL * 512);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk + 19693568ULL * 512 + 4096),
			30474240ULL * 512 + 4096);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 137 * chunk + 20226408ULL * 512 - 1),
			(30474240ULL + 532840) * 512 - 1);
	KUNIT_EXPECT_EQ(test, view_map(test, f->view, 89 * chunk), 870 * chunk);
}

static void lwvm_64gb_write_fence(struct kunit *test)
{
	static const u8 type_hfs[16] = {
		0x48, 0x46, 0x53, 0x00, 0x00, 0x00, 0x11, 0xaa,
		0xaa, 0x11, 0x00, 0x30, 0x65, 0x43, 0xec, 0xac,
	};
	static const u8 type_linux[16] = {
		0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
		0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
	};
	static const u8 type_xbootldr[16] = {
		0xbc, 0x13, 0xc2, 0xff, 0x59, 0xe6, 0x42, 0x62,
		0xa3, 0x52, 0xb2, 0x75, 0xfd, 0x6f, 0x71, 0x72,
	};
	static const u8 g_sys[16] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	static const u8 g_dat[16] = { 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	static const u8 g_lin[16] = { 3, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	static const u8 g_boot[16] = { 4, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 };
	u64 media = 15625000ULL * 4096ULL;	/* 64 GB iPad3,3 */
	u32 chunks = media >> 26;		/* 953 chunks */
	u8 *primary = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	u8 *backup = kunit_kzalloc(test, APPLE_SFTL_LWVM_HEADER_BYTES, GFP_KERNEL);
	struct apple_sftl_lwvm_fence fence;
	u32 range_start, range_pages;
	bool writable;
	u32 k;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, primary);
	KUNIT_ASSERT_NOT_NULL(test, backup);

	/* 1. Stock 64 GB iPad 3 layout: System (chunks 1..44) + pieced Data (chunks 45..946). */
	header_init(primary, media, 2);
	primary[0x10] = 0xa1;	/* non-zero media UUID */
	for (k = 1; k < chunks; k++)
		put_unaligned_le16(0xf111, primary + 0x800 + 2 * k);
	for (k = chunks; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, primary + 0x800 + 2 * k);
	header_part(primary, 0, 0x6000, 0x00afdfa000ULL, "System");
	memcpy(primary + 0x200, type_hfs, 16);
	memcpy(primary + 0x210, g_sys, 16);
	header_part(primary, 1, 0x00afdfa000ULL, 0x0ec4006000ULL, "Data");
	memcpy(primary + 0x280, type_hfs, 16);
	memcpy(primary + 0x290, g_dat, 16);
	header_run(primary, 0, 0, 1, 44);
	header_run(primary, 1, 892, 45, 10);
	header_run(primary, 1, 0, 55, 892);
	header_seal(primary);
	memcpy(backup, primary, APPLE_SFTL_LWVM_HEADER_BYTES);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(primary, backup, media, &fence), 0);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 0U);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 0));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 16384));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 55 * 16384));

	/* 2. Backup mismatch is rejected with -EUCLEAN. */
	backup[0x30] ^= 1;
	ret = apple_sftl_lwvm_build_fence(primary, backup, media, &fence);
	KUNIT_EXPECT_EQ(test, ret, -EUCLEAN);
	backup[0x30] ^= 1;

	/* 3. The current P105 split, synthesized from its descriptor and map. */
	header_init(primary, media, 4);
	primary[0x10] = 0xa1;
	for (k = 1; k < chunks; k++)
		put_unaligned_le16(0xf111, primary + 0x800 + 2 * k);
	for (k = chunks; k < APPLE_SFTL_LWVM_CHUNKS; k++)
		put_unaligned_le16(0xf3ff, primary + 0x800 + 2 * k);
	header_part(primary, 0, 24576, 2716184576ULL, "System");
	memcpy(primary + 0x200, type_hfs, 16);
	memcpy(primary + 0x210, g_sys, 16);
	header_part(primary, 1, 2716184576ULL, 45665857536ULL, "Data");
	memcpy(primary + 0x280, type_hfs, 16);
	memcpy(primary + 0x290, g_dat, 16);
	header_part(primary, 2, 45665857536ULL, 62881030144ULL, "Linux");
	memcpy(primary + 0x300, type_linux, 16);
	memcpy(primary + 0x310, g_lin, 16);
	header_part(primary, 3, 62881030144ULL, 63417901056ULL,
		    "Linux Boot");
	memcpy(primary + 0x380, type_xbootldr, 16);
	memcpy(primary + 0x390, g_boot, 16);
	header_run(primary, 0, 0, 1, 41);
	header_run(primary, 1, 0, 42, 640);
	header_run(primary, 2, 0, 682, 257);
	header_run(primary, 3, 0, 939, 8);
	header_seal(primary);
	memcpy(backup, primary, APPLE_SFTL_LWVM_HEADER_BYTES);

	KUNIT_ASSERT_EQ(test, apple_sftl_lwvm_build_fence(primary, backup, media, &fence), 0);
	KUNIT_EXPECT_EQ(test, fence.writable_count, 265U);
	KUNIT_EXPECT_EQ(test, fence.nr_extents, (u8)2);
	KUNIT_EXPECT_EQ(test, fence.extent[0].first_page, 682U * 16384U);
	KUNIT_EXPECT_EQ(test, fence.extent[0].nr_pages, 4202923U);
	KUNIT_EXPECT_EQ(test, fence.extent[1].first_page, 939U * 16384U);
	KUNIT_EXPECT_EQ(test, fence.extent[1].nr_pages, 131072U);
	/* The header, System, Data, and unowned tail stay read-only. */
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 0));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 16383));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 16384));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 681 * 16384 + 16383));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 947 * 16384));
	/* The two mapped Linux partitions are writable. */
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(&fence, 682 * 16384));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(&fence, 938 * 16384 + 8618));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_lba_writable(&fence, 938 * 16384 + 8619));
	writable = apple_sftl_lwvm_range_writable(&fence, 682 * 16384, 4202923);
	KUNIT_EXPECT_TRUE(test, writable);
	writable = apple_sftl_lwvm_range_writable(&fence, 938 * 16384 + 8618, 1);
	KUNIT_EXPECT_TRUE(test, writable);
	writable = apple_sftl_lwvm_range_writable(&fence, 938 * 16384 + 8618, 2);
	KUNIT_EXPECT_FALSE(test, writable);
	range_start = 938 * 16384 + 8618;
	range_pages = 939 * 16384 - range_start + 1;
	writable = apple_sftl_lwvm_range_writable(&fence, range_start, range_pages);
	KUNIT_EXPECT_FALSE(test, writable);
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(&fence, 939 * 16384));
	KUNIT_EXPECT_TRUE(test, apple_sftl_lwvm_lba_writable(&fence, 946 * 16384 + 16383));
	writable = apple_sftl_lwvm_range_writable(&fence, 939 * 16384, 131072);
	KUNIT_EXPECT_TRUE(test, writable);
	writable = apple_sftl_lwvm_range_writable(&fence, 946 * 16384 + 16383, 2);
	KUNIT_EXPECT_FALSE(test, writable);
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(&fence, 939 * 16384, 0));
	KUNIT_EXPECT_FALSE(test, apple_sftl_lwvm_range_writable(&fence, U32_MAX, 2));

	/* 4. A descriptor ending beyond the exported medium is rejected. */
	put_unaligned_le64(media + 4096, primary + 0x380 + 40);
	header_seal(primary);
	memcpy(backup, primary, APPLE_SFTL_LWVM_HEADER_BYTES);
	KUNIT_EXPECT_EQ(test, apple_sftl_lwvm_build_fence(primary, backup, media, &fence), -EINVAL);
}

static struct kunit_case lwvm_cases[] = {
	KUNIT_CASE(lwvm_chunk_size),
	KUNIT_CASE(lwvm_contiguous),
	KUNIT_CASE(lwvm_interleaved),
	KUNIT_CASE(lwvm_partial_last_chunk),
	KUNIT_CASE(lwvm_broken_partitions),
	KUNIT_CASE(lwvm_bad_tables),
	KUNIT_CASE(lwvm_view),
	KUNIT_CASE(lwvm_view_empty),
	KUNIT_CASE(lwvm_p105_update_validation),
	KUNIT_CASE(lwvm_p105_boot_validation),
	KUNIT_CASE(lwvm_update_abi),
	KUNIT_CASE(lwvm_update_admission),
	KUNIT_CASE(lwvm_update_before_before),
	KUNIT_CASE(lwvm_update_resume),
	KUNIT_CASE(lwvm_update_after_after),
	KUNIT_CASE(lwvm_update_rejects_unexpected_pair),
	KUNIT_CASE(lwvm_update_backup_write_failures),
	KUNIT_CASE(lwvm_update_landed_provider_errors),
	KUNIT_CASE(lwvm_update_backup_durability_failures),
	KUNIT_CASE(lwvm_update_primary_failure_resume),
	KUNIT_CASE(lwvm_update_final_failure_replay),
	KUNIT_CASE(lwvm_update_readback_failure),
	KUNIT_CASE(lwvm_update_initial_read_failures),
	KUNIT_CASE(lwvm_update_primary_media_failures),
	KUNIT_CASE(lwvm_update_final_read_failures),
	KUNIT_CASE(lwvm_p105_16gb),
	KUNIT_CASE(lwvm_64gb_write_fence),
	{}
};

static struct kunit_suite lwvm_suite = {
	.name = "apple-sftl-lwvm",
	.init = lwvm_init,
	.test_cases = lwvm_cases,
};
kunit_test_suite(lwvm_suite);
MODULE_LICENSE("GPL");

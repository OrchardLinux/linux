/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_N42_WRITE_PATTERN_H
#define _APPLE_N42_WRITE_PATTERN_H

#include <linux/crc32.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

/*
 * Step-1 N42 single-chunk fenced write test target:
 * Live LwVM header (l0.bin, media 16,000,000,000 B, chunk_shift 24 = 16 MiB
 * = 4,096 4 KiB logical pages/chunk) has 6 whole free chunks (947..952,
 * owner 0xf / 0xf111) between Data (144..946) and trailing partial chunk 953.
 * Chunk 950 sits in the middle (48 MiB clear of Data, 32 MiB clear of tail):
 *   LBA range [3,891,200 .. 3,895,295] (end exclusive 3,895,296).
 */
#define N42_WRITE_TEST_CHUNK		950U
#define N42_WRITE_TEST_CHUNK_SHIFT	24U
#define N42_WRITE_TEST_CHUNK_PAGES	4096U
#define N42_WRITE_TEST_LBA_START	(N42_WRITE_TEST_CHUNK * N42_WRITE_TEST_CHUNK_PAGES)
#define N42_WRITE_TEST_LBA_END		((N42_WRITE_TEST_CHUNK + 1U) * N42_WRITE_TEST_CHUNK_PAGES)
#define N42_WRITE_TEST_DEFAULT_COUNT	16U
#define N42_WRITE_TEST_DEFAULT_SEED	0x4e343231U /* "N421" */
#define N42_WRITE_TEST_PAGE_BYTES	4096U
#define N42_WRITE_TEST_MAGIC		"N42WT001"
#define N42_WRITE_TEST_MAGIC_LEN	8U
#define N42_WRITE_TEST_HEADER_BYTES	24U
#define N42_WRITE_TEST_CRC_OFFSET	(N42_WRITE_TEST_PAGE_BYTES - 4U)

static inline u32 n42_write_pattern_crc(const u8 *page)
{
	return crc32_le(~0U, page, N42_WRITE_TEST_CRC_OFFSET) ^ ~0U;
}

static inline u32 n42_write_pattern_word(u32 lba, u32 seed, u32 index, u32 k)
{
	return (lba * 2654435761U) ^ (seed + k * 0x9e3779b9U) ^
	       ((index + 1U) * 0x85ebca6bU);
}

static inline void n42_write_pattern_fill(u8 *page, u32 lba, u32 seed, u32 index)
{
	u32 off, k = 0;

	memcpy(page, N42_WRITE_TEST_MAGIC, N42_WRITE_TEST_MAGIC_LEN);
	put_unaligned_le32(lba, page + 8);
	put_unaligned_le32(seed, page + 12);
	put_unaligned_le32(index, page + 16);
	put_unaligned_le32(0, page + 20);
	for (off = N42_WRITE_TEST_HEADER_BYTES; off < N42_WRITE_TEST_CRC_OFFSET; off += 4, k++)
		put_unaligned_le32(n42_write_pattern_word(lba, seed, index, k), page + off);
	put_unaligned_le32(n42_write_pattern_crc(page), page + N42_WRITE_TEST_CRC_OFFSET);
}

static inline bool n42_write_pattern_check(const u8 *page, u32 lba, u32 seed, u32 index,
					   u32 *got_crc_out, u32 *want_crc_out)
{
	u32 off, k = 0, stored_crc, calc_crc;

	stored_crc = get_unaligned_le32(page + N42_WRITE_TEST_CRC_OFFSET);
	calc_crc = n42_write_pattern_crc(page);
	if (got_crc_out)
		*got_crc_out = stored_crc;
	if (want_crc_out)
		*want_crc_out = calc_crc;
	if (memcmp(page, N42_WRITE_TEST_MAGIC, N42_WRITE_TEST_MAGIC_LEN))
		return false;
	if (get_unaligned_le32(page + 8) != lba ||
	    get_unaligned_le32(page + 12) != seed ||
	    get_unaligned_le32(page + 16) != index ||
	    get_unaligned_le32(page + 20) != 0)
		return false;
	if (stored_crc != calc_crc)
		return false;
	for (off = N42_WRITE_TEST_HEADER_BYTES; off < N42_WRITE_TEST_CRC_OFFSET; off += 4, k++)
		if (get_unaligned_le32(page + off) != n42_write_pattern_word(lba, seed, index, k))
			return false;
	return true;
}

#endif

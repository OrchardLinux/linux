/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SFTL_TEST_FIXTURE_H
#define _APPLE_SFTL_TEST_FIXTURE_H

#include <linux/kernel.h>
#include <linux/unaligned.h>
#include "apple-sftl-reclaim.h"

/* Populate the measured native prefix for either 64 GB (2086 subblocks, 32
 * records) or 16 GB 12H321 (1046/1055 subblocks, 24 records).
 */
static inline void apple_sftl_test_native_prefix_for(struct apple_sftl_context_record *records,
						     u32 subblocks)
{
	const struct {
		u8 subtype, chunks;
		u16 entries;
	} groups[] = {
		{ 1, 4, 0 },
		{ 2, 4, 0 },
		{ 3, round_up(DIV_ROUND_UP(subblocks, 512), 4), 512 },
		{ 5, round_up(DIV_ROUND_UP(subblocks, 256), 4), 256 },
		{ 6, round_up(DIV_ROUND_UP(subblocks, 1024), 4), 1024 },
	};
	u32 i, pos, j, cursor = 0;
	u8 *stats;

	for (i = 0; i < ARRAY_SIZE(groups); i++) {
		for (j = 0; j < groups[i].chunks; j++) {
			u8 *meta = records[cursor++].meta;
			u32 start = j * groups[i].entries;
			u16 n = start >= subblocks ? 0 :
				min_t(u32, groups[i].entries, subblocks - start);

			meta[0] = 0x1f;
			meta[1] = groups[i].subtype;
			put_unaligned_le16(start, meta + 8);
			put_unaligned_le16(n, meta + 10);
			put_unaligned_le32(U32_MAX, meta + 12);
		}
	}
	put_unaligned_le32(1, records[0].data);
	put_unaligned_le32(1, records[0].data + 4);
	put_unaligned_le32(subblocks, records[3].data + APPLE_SFTL_CHUNK - 4);
	stats = records[4].data;
	put_unaligned_le32(45, stats);
	pos = 4;
	for (i = 0; i < 45; i++) {
		u32 words = i < 43 ? 2 : (i == 43 ? 22 : 116);

		put_unaligned_le32(i < 43 ? i + 1 : (i == 43 ? 255 : 254), stats + pos);
		put_unaligned_le32(words, stats + pos + 4);
		pos += 8 + words * 4;
	}
}

/* Populate the measured 64 GB layout in 32 zeroed synthetic records. */
static inline void apple_sftl_test_native_prefix(struct apple_sftl_context_record *records)
{
	apple_sftl_test_native_prefix_for(records, APPLE_SFTL_SUBBLOCKS);
}
#endif

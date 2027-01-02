// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mtd-apple-h2fmi-raw.h"

static void test_pmgr_gates_on(struct kunit *test)
{
	u32 ok[H2FMI_RAW_PMGR_GATES] = {
		0x000000f0U, 0x000000ffU, 0x123400f0U, 0x800000f5U,
	};
	u32 bad[H2FMI_RAW_PMGR_GATES];
	unsigned int i;

	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_pmgr_gates_on(NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_pmgr_gates_on(ok), 0);

	for (i = 0; i < H2FMI_RAW_PMGR_GATES; i++) {
		memcpy(bad, ok, sizeof(bad));
		bad[i] = 0x00000000U;
		KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_pmgr_gates_on(bad), -ENODEV);
		bad[i] = 0x000000e0U;
		KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_pmgr_gates_on(bad), -ENODEV);
	}
}

static void test_bus_preflight(struct kunit *test)
{
	struct apple_h2fmi_raw_bus_state st = {
		.fmc_on = 1,
		.fmc_ce = 0,
		.fmi_cfg = H2FMI_RAW_FMI_CONFIG_BCH30,
		.fmi_pio = H2FMI_RAW_FMI_PIO_8X1024_M10,
		.ecc_bits = H2FMI_RAW_ECC_BITS_INHERITED,
	};
	struct apple_h2fmi_raw_bus_state bad;

	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(&st), 0);

	bad = st;
	bad.fmc_on = 0;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(&bad), -ENODEV);

	bad = st;
	bad.fmc_ce = 1;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(&bad), -ENODEV);

	bad = st;
	bad.fmi_cfg ^= 1U;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(&bad), -ENODEV);

	bad = st;
	bad.fmi_pio ^= 1U;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(&bad), -ENODEV);

	bad = st;
	bad.ecc_bits ^= 1U;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_preflight(&bad), -ENODEV);
}

static void test_find_chip(struct kunit *test)
{
	static const u8 toshiba[4] = { 0x98, 0xe7, 0x94, 0x32 };
	static const u8 sandisk[4] = { 0x45, 0x2d, 0x94, 0x82 };
	static const u8 wrong[4] = { 0x98, 0xe7, 0x94, 0x33 };
	static const u8 ppn[4] = { 0x50, 0x50, 0x4e, 0x01 };
	const struct apple_h2fmi_raw_chip *chip;

	chip = apple_h2fmi_raw_find_chip(toshiba, sizeof(toshiba));
	KUNIT_ASSERT_NOT_NULL(test, chip);
	KUNIT_EXPECT_EQ(test, chip->ce_bitmap, 0x303U);
	KUNIT_EXPECT_EQ(test, chip->ces_per_bus, 2U);
	KUNIT_EXPECT_EQ(test, chip->blocks_per_ce, 4100U);
	KUNIT_EXPECT_EQ(test, chip->pages_per_block, 128U);

	chip = apple_h2fmi_raw_find_chip(sandisk, sizeof(sandisk));
	KUNIT_ASSERT_NOT_NULL(test, chip);
	KUNIT_EXPECT_EQ(test, chip->ce_bitmap, 0x101U);
	KUNIT_EXPECT_EQ(test, chip->ces_per_bus, 1U);
	KUNIT_EXPECT_EQ(test, chip->blocks_per_ce, 4096U);
	KUNIT_EXPECT_EQ(test, chip->pages_per_block, 256U);

	KUNIT_EXPECT_NULL(test, apple_h2fmi_raw_find_chip(wrong, sizeof(wrong)));
	KUNIT_EXPECT_NULL(test, apple_h2fmi_raw_find_chip(ppn, sizeof(ppn)));
	KUNIT_EXPECT_NULL(test, apple_h2fmi_raw_find_chip(toshiba, 3));
	KUNIT_EXPECT_NULL(test, apple_h2fmi_raw_find_chip(NULL, 4));
}

static void test_fmc_allowlists(struct kunit *test)
{
	/* Allowed read-only opcodes (both macro and independent literals). */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x00000000U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x00000090U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x00000070U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x00003000U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(H2FMI_RAW_FMC_CMD_READ_MODE), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(H2FMI_RAW_FMC_CMD_READ_ID), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(H2FMI_RAW_FMC_CMD_READ_STATUS), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(H2FMI_RAW_FMC_CMD_READ_PAGE), 0);

	/* Forbidden program, erase, reset, and set-feature opcodes. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x80U), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x1080U), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0x60U), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0xd060U), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0xffU), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(0xefU), -EPERM);

	/* Allowed vs forbidden RW_CTRL triggers. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x00U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x01U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x09U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x0bU), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x50U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x02U), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x04U), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_rw_allowed(0x20U), -EPERM);

	/* Allowed vs forbidden FMC register offsets. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_CE_CTRL), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_ADDR0), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_STATUS), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_ON), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_IF_CTRL), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_CMD), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_reg_writable(H2FMI_RAW_FMC_RW_CTRL), -EPERM);
}

static void test_ecc_decode_and_page_result(struct kunit *test)
{
	struct apple_h2fmi_raw_ecc_result ecc;
	u32 sectors[H2FMI_RAW_ECC_SECTORS];
	unsigned int flips = 99, i;

	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_decode_ecc_sector(5U << 16, &flips),
			H2FMI_RAW_ECC_OK);
	KUNIT_EXPECT_EQ(test, flips, 5U);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_decode_ecc_sector(0x0002U, &flips),
			H2FMI_RAW_ECC_EMPTY_CLEAN);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_decode_ecc_sector(0x0302U, &flips),
			H2FMI_RAW_ECC_EMPTY_DIRTY);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_decode_ecc_sector(0x0001U, &flips),
			H2FMI_RAW_ECC_UECC);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_decode_ecc_sector(0x0004U, &flips),
			H2FMI_RAW_ECC_FAIL);

	for (i = 0; i < H2FMI_RAW_ECC_SECTORS; i++)
		sectors[i] = i << 16;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_ecc_page_result(sectors, &ecc), 0);
	KUNIT_EXPECT_EQ(test, ecc.max_step_bitflips, 7U);
	KUNIT_EXPECT_EQ(test, ecc.total_bitflips, 28U);

	/* All 8 sectors empty -> -ENODATA. */
	for (i = 0; i < H2FMI_RAW_ECC_SECTORS; i++)
		sectors[i] = 0x0002U;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_ecc_page_result(sectors, &ecc), -ENODATA);

	/* Partly empty -> -EBADMSG. */
	sectors[0] = 0;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_ecc_page_result(sectors, &ecc), -EBADMSG);

	/* UECC -> -EBADMSG. */
	for (i = 0; i < H2FMI_RAW_ECC_SECTORS; i++)
		sectors[i] = 0;
	sectors[3] = 0x0001U;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_ecc_page_result(sectors, &ecc), -EBADMSG);

	/* > BCH-30 flips (31) -> -EBADMSG. */
	sectors[3] = 31U << 16;
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_ecc_page_result(sectors, &ecc), -EBADMSG);
}

static void test_unwhiten_meta_lcg(struct kunit *test)
{
	u32 lcg = 0x50f4546aU;
	u32 *expected;
	unsigned int i, step, row;

	expected = kunit_kcalloc(test, 256, sizeof(*expected), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, expected);

	for (i = 0; i < 256; i++) {
		for (step = 0; step < 763; step++)
			lcg = 0x19660dU * lcg + 0x3c6ef35fU;
		expected[i] = lcg;
	}

	for (row = 0; row < 256; row += 17) {
		u8 orig[H2FMI_RAW_META_BYTES] = {
			0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
			0x77, 0x88, 0x99, 0xaa, 0xff, 0xff,
		};
		u8 buf[H2FMI_RAW_META_BYTES];
		u8 ref[H2FMI_RAW_META_BYTES];

		memcpy(buf, orig, sizeof(buf));
		memcpy(ref, orig, sizeof(ref));
		for (i = 0; i < 3; i++) {
			u32 w = get_unaligned_le32(ref + i * 4) ^
				expected[(i + row) & 0xffU];
			put_unaligned_le32(w, ref + i * 4);
		}
		apple_h2fmi_raw_unwhiten_meta(buf, row);
		KUNIT_EXPECT_MEMEQ(test, buf, ref, H2FMI_RAW_META_BYTES);

		/* Applying again recovers bytes 0..9. */
		apple_h2fmi_raw_unwhiten_meta(buf, row);
		KUNIT_EXPECT_MEMEQ(test, buf, orig, H2FMI_RAW_META_VALID_BYTES);
	}
}

static struct kunit_case apple_h2fmi_raw_test_cases[] = {
	KUNIT_CASE(test_pmgr_gates_on),
	KUNIT_CASE(test_bus_preflight),
	KUNIT_CASE(test_find_chip),
	KUNIT_CASE(test_fmc_allowlists),
	KUNIT_CASE(test_ecc_decode_and_page_result),
	KUNIT_CASE(test_unwhiten_meta_lcg),
	{}
};

static struct kunit_suite apple_h2fmi_raw_test_suite = {
	.name = "apple-h2fmi-raw",
	.test_cases = apple_h2fmi_raw_test_cases,
};

kunit_test_suite(apple_h2fmi_raw_test_suite);

MODULE_DESCRIPTION("KUnit tests for Apple S5L8940X raw MLC H2FMI helpers");
MODULE_LICENSE("GPL");

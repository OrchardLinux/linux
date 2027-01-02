// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/slab.h>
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

/*
 * Without apple,ce-bitmap the probe takes the layout of the package it
 * identifies: each listed package's own layout must be one the probe
 * accepts, with bus 0's first chip enable in it (the one it asks).
 */
static void test_ce_layouts(struct kunit *test)
{
	static const u8 ids[][4] = {
		{ 0x98, 0xe7, 0x94, 0x32 },
		{ 0x45, 0x2d, 0x94, 0x82 },
	};
	unsigned int i, bus;

	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		const struct apple_h2fmi_raw_chip *chip =
			apple_h2fmi_raw_find_chip(ids[i], sizeof(ids[i]));

		KUNIT_ASSERT_NOT_NULL(test, chip);
		KUNIT_EXPECT_TRUE(test,
				  apple_h2fmi_raw_ce_bitmap_ok(chip->ce_bitmap));
		KUNIT_EXPECT_TRUE(test, chip->ce_bitmap & 1U);
		for (bus = 0; bus < H2FMI_RAW_BUSES; bus++)
			KUNIT_EXPECT_EQ(test,
					apple_h2fmi_raw_bus_ces(chip->ce_bitmap, bus),
					(u32)BIT(chip->ces_per_bus) - 1U);
	}

	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_ces(0x0301U, 0), 0x01U);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_ces(0x0301U, 1), 0x03U);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_bus_ces(0x0303U, 2), 0U);

	KUNIT_EXPECT_FALSE(test, apple_h2fmi_raw_ce_bitmap_ok(0));
	KUNIT_EXPECT_FALSE(test, apple_h2fmi_raw_ce_bitmap_ok(0x0003U));
	KUNIT_EXPECT_FALSE(test, apple_h2fmi_raw_ce_bitmap_ok(0x0300U));
	KUNIT_EXPECT_FALSE(test, apple_h2fmi_raw_ce_bitmap_ok(0x10303U));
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

/*
 * The write path's allowlist is a second one: closed without write=1, and
 * with it open for a program, an erase and the reset that gives a program up.
 */
static void test_write_allowlists(struct kunit *test)
{
	static const u32 cmds[] = { 0x80U, 0x1000U, 0xd060U, 0xffU };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cmds); i++) {
		KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(cmds[i], false),
				-EPERM);
		KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(cmds[i], true), 0);
		/* Never through the read path's list, with or without the parameter. */
		KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_cmd_allowed(cmds[i]), -EPERM);
	}
	KUNIT_EXPECT_EQ(test, H2FMI_RAW_FMC_CMD_PROGRAM, 0x80U);
	KUNIT_EXPECT_EQ(test, H2FMI_RAW_FMC_CMD_PROGRAM_GO, 0x1000U);
	KUNIT_EXPECT_EQ(test, H2FMI_RAW_FMC_CMD_ERASE, 0xd060U);
	KUNIT_EXPECT_EQ(test, H2FMI_RAW_FMC_CMD_RESET, 0xffU);

	/* 80h and 10h in one register write, a bare 60h, set-feature, copy-back. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(0x1080U, true), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(0x60U, true), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(0xefU, true), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(0x85U, true), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_cmd_allowed(0x1000ffU, true), -EPERM);

	/* 02h sends a program's 10h: only with the parameter. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x02U, false), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x02U, true), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x09U, true), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x0bU, true), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x0bU, false), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x04U, true), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_rw_allowed(0x03U, true), -EPERM);

	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_reg_writable(H2FMI_RAW_FMC_ON, false),
			-EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_reg_writable(H2FMI_RAW_FMC_IF_CTRL, false),
			-EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_reg_writable(H2FMI_RAW_FMC_ON, true), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_reg_writable(H2FMI_RAW_FMC_IF_CTRL, true), 0);
	/* Commands and cycle patterns only through their own checks. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_reg_writable(H2FMI_RAW_FMC_CMD, true),
			-EPERM);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_fmc_write_reg_writable(H2FMI_RAW_FMC_RW_CTRL, true),
			-EPERM);
}

/* Whitening for a program is the XOR a read takes off again. */
static void test_whiten_meta(struct kunit *test)
{
	static const u8 meta[H2FMI_RAW_META_BYTES] = {
		0x34, 0x12, 0x00, 0x00, 0x10, 0x32, 0x54, 0x76,
		0x00, 0x10, 0xff, 0xff,
	};
	u32 lcg = 0x50f4546aU, table[3] = { };
	unsigned int i, step, row;

	/* The first three table words, by the generator itself. */
	for (i = 0; i < 3; i++) {
		for (step = 0; step < 763; step++)
			lcg = 0x19660dU * lcg + 0x3c6ef35fU;
		table[i] = lcg;
	}
	{
		u8 out[H2FMI_RAW_META_VALID_BYTES], ref[H2FMI_RAW_META_BYTES];

		for (i = 0; i < 3; i++)
			put_unaligned_le32(get_unaligned_le32(meta + i * 4) ^ table[i],
					   ref + i * 4);
		apple_h2fmi_raw_whiten_meta(meta, out, 0);
		KUNIT_EXPECT_MEMEQ(test, out, ref, H2FMI_RAW_META_VALID_BYTES);
	}

	for (row = 0; row < 0x100000U; row += 0x10fedU) {
		u8 out[H2FMI_RAW_META_VALID_BYTES], back[H2FMI_RAW_META_BYTES];

		apple_h2fmi_raw_whiten_meta(meta, out, row);
		KUNIT_EXPECT_MEMNEQ(test, out, meta, H2FMI_RAW_META_VALID_BYTES);
		/* What the read path makes of the 10 bytes the flash holds. */
		memset(back, 0, sizeof(back));
		memcpy(back, out, sizeof(out));
		apple_h2fmi_raw_unwhiten_meta(back, row);
		KUNIT_EXPECT_MEMEQ(test, back, meta, H2FMI_RAW_META_VALID_BYTES);
	}
}

static void test_write_addresses_and_status(struct kunit *test)
{
	u8 *a, *b;
	u8 oob_a[H2FMI_RAW_META_BYTES], oob_b[H2FMI_RAW_META_BYTES];
	u32 addr0 = 0, addr1 = 0;

	/* Block 4000 of a 256-page block, page 0x34: column 0, three row bytes. */
	apple_h2fmi_raw_page_addr(0xfa034U, &addr0, &addr1);
	KUNIT_EXPECT_EQ(test, addr1, 0x0fU);
	KUNIT_EXPECT_EQ(test, addr0, 0xa0340000U);
	apple_h2fmi_raw_page_addr(0x1abcdefU, &addr0, &addr1);
	KUNIT_EXPECT_EQ(test, addr1, 0xabU);
	KUNIT_EXPECT_EQ(test, addr0, 0xcdef0000U);
	/* An erase sends the row alone. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_erase_addr(0xfa000U), 0xfa000U);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_erase_addr(0x1abcd00U), 0xabcd00U);

	/* Ready and not protected; failed; still write-protected. */
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_nand_status_result(0xe0U), 0);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_nand_status_result(0xe1U), -EIO);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_nand_status_result(0x60U), -EROFS);
	KUNIT_EXPECT_EQ(test, apple_h2fmi_raw_nand_status_result(0x61U), -EROFS);

	a = kunit_kzalloc(test, H2FMI_RAW_DATA_BYTES, GFP_KERNEL);
	b = kunit_kzalloc(test, H2FMI_RAW_DATA_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, a);
	KUNIT_ASSERT_NOT_NULL(test, b);
	memset(oob_a, 0x5a, sizeof(oob_a));
	memset(oob_b, 0x5a, sizeof(oob_b));
	KUNIT_EXPECT_TRUE(test, apple_h2fmi_raw_page_matches(a, oob_a, b, oob_b));
	/* The two bytes the flash does not hold are not compared. */
	oob_b[10] = 0;
	oob_b[11] = 0;
	KUNIT_EXPECT_TRUE(test, apple_h2fmi_raw_page_matches(a, oob_a, b, oob_b));
	oob_b[9] ^= 1;
	KUNIT_EXPECT_FALSE(test, apple_h2fmi_raw_page_matches(a, oob_a, b, oob_b));
	oob_b[9] ^= 1;
	b[H2FMI_RAW_DATA_BYTES - 1] = 1;
	KUNIT_EXPECT_FALSE(test, apple_h2fmi_raw_page_matches(a, oob_a, b, oob_b));
}

static struct kunit_case apple_h2fmi_raw_test_cases[] = {
	KUNIT_CASE(test_pmgr_gates_on),
	KUNIT_CASE(test_bus_preflight),
	KUNIT_CASE(test_find_chip),
	KUNIT_CASE(test_ce_layouts),
	KUNIT_CASE(test_fmc_allowlists),
	KUNIT_CASE(test_ecc_decode_and_page_result),
	KUNIT_CASE(test_unwhiten_meta_lcg),
	KUNIT_CASE(test_write_allowlists),
	KUNIT_CASE(test_whiten_meta),
	KUNIT_CASE(test_write_addresses_and_status),
	{}
};

static struct kunit_suite apple_h2fmi_raw_test_suite = {
	.name = "apple-h2fmi-raw",
	.test_cases = apple_h2fmi_raw_test_cases,
};

kunit_test_suite(apple_h2fmi_raw_test_suite);

MODULE_DESCRIPTION("KUnit tests for Apple S5L8940X raw MLC H2FMI helpers");
MODULE_LICENSE("GPL");

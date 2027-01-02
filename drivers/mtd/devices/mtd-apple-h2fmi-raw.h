/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTD_APPLE_H2FMI_RAW_H
#define _MTD_APPLE_H2FMI_RAW_H

#include <linux/types.h>

/* What the supported raw MLC packages behind S5L8940X's H2FMI share. */
#define H2FMI_RAW_BUSES			2U
#define H2FMI_RAW_CES_PER_BUS		8U
#define H2FMI_RAW_CE_BITMAP_DEFAULT	0x303U
#define H2FMI_RAW_DATA_BYTES		8192U
#define H2FMI_RAW_META_BYTES		12U
#define H2FMI_RAW_META_VALID_BYTES	10U
#define H2FMI_RAW_BCH_STRENGTH		30U
#define H2FMI_RAW_ECC_SECTORS		8U
#define H2FMI_RAW_ID_BYTES		4U
#define H2FMI_RAW_PMGR_GATES		4U

/* Verified inherited SDR BCH-30 controller state left by iBoot on S5L8940X. */
#define H2FMI_RAW_FMI_CONFIG_BCH30	0x000000f5U
#define H2FMI_RAW_FMI_PIO_8X1024_M10	0x14540008U
#define H2FMI_RAW_ECC_BITS_INHERITED	0x801e1f00U

/*
 * Closed read-only FMC_CMD allowlist: 00h (read mode), 90h (READ ID),
 * 70h (READ STATUS), and 00h/30h (READ PAGE). No program, erase, reset, or
 * set-feature opcode can ever be written to FMC_CMD.
 */
#define H2FMI_RAW_FMC_CMD_READ_MODE	0x00000000U
#define H2FMI_RAW_FMC_CMD_READ_ID	0x00000090U
#define H2FMI_RAW_FMC_CMD_READ_STATUS	0x00000070U
#define H2FMI_RAW_FMC_CMD_READ_PAGE	0x00003000U

enum {
	H2FMI_RAW_FMC_ON = 0x00,
	H2FMI_RAW_FMC_IF_CTRL = 0x08,
	H2FMI_RAW_FMC_CE_CTRL = 0x0c,
	H2FMI_RAW_FMC_RW_CTRL = 0x10,
	H2FMI_RAW_FMC_CMD = 0x14,
	H2FMI_RAW_FMC_ADDR0 = 0x18,
	H2FMI_RAW_FMC_ADDR1 = 0x1c,
	H2FMI_RAW_FMC_ADDR_NUM = 0x20,
	H2FMI_RAW_FMC_DATA_NUM = 0x24,
	H2FMI_RAW_FMC_INT_EN = 0x40,
	H2FMI_RAW_FMC_STATUS = 0x44,
	H2FMI_RAW_FMC_NAND_STATUS = 0x48,
	H2FMI_RAW_FMC_STATUS_MASK = 0x4c,
};

#define H2FMI_RAW_FMC_CMD_OK(c)						\
	((c) == H2FMI_RAW_FMC_CMD_READ_MODE ||				\
	 (c) == H2FMI_RAW_FMC_CMD_READ_ID ||				\
	 (c) == H2FMI_RAW_FMC_CMD_READ_STATUS ||			\
	 (c) == H2FMI_RAW_FMC_CMD_READ_PAGE)

#define H2FMI_RAW_FMC_RW_OK(v)						\
	((v) == 0x00U || (v) == 0x01U || (v) == 0x09U ||		\
	 (v) == 0x0bU || (v) == 0x50U)

#define H2FMI_RAW_FMC_REG_OK(o)						\
	((o) == H2FMI_RAW_FMC_CE_CTRL ||				\
	 (o) == H2FMI_RAW_FMC_ADDR0 ||					\
	 (o) == H2FMI_RAW_FMC_ADDR1 ||					\
	 (o) == H2FMI_RAW_FMC_ADDR_NUM ||				\
	 (o) == H2FMI_RAW_FMC_DATA_NUM ||				\
	 (o) == H2FMI_RAW_FMC_INT_EN ||					\
	 (o) == H2FMI_RAW_FMC_STATUS ||					\
	 (o) == H2FMI_RAW_FMC_STATUS_MASK)

enum apple_h2fmi_raw_ecc_state {
	H2FMI_RAW_ECC_OK = 0,
	H2FMI_RAW_ECC_EMPTY_CLEAN = 1,
	H2FMI_RAW_ECC_EMPTY_DIRTY = 2,
	H2FMI_RAW_ECC_FAIL = 3,
	H2FMI_RAW_ECC_UECC = 4,
};

struct apple_h2fmi_raw_chip {
	const char *name;
	u8 id[H2FMI_RAW_ID_BYTES];
	u32 ce_bitmap;
	u32 ces_per_bus;
	u32 blocks_per_ce;
	u32 pages_per_block;
};

struct apple_h2fmi_raw_bus_state {
	u32 fmc_on;
	u32 fmc_ce;
	u32 fmi_cfg;
	u32 fmi_pio;
	u32 ecc_bits;
};

struct apple_h2fmi_raw_ecc_result {
	unsigned int max_step_bitflips;
	unsigned int total_bitflips;
};

/* Pure protocol helpers (exported for KUnit tests). */
int apple_h2fmi_raw_pmgr_gates_on(const u32 gates[H2FMI_RAW_PMGR_GATES]);
int apple_h2fmi_raw_bus_preflight(const struct apple_h2fmi_raw_bus_state *state);
const struct apple_h2fmi_raw_chip *apple_h2fmi_raw_find_chip(const u8 *id, size_t len);
int apple_h2fmi_raw_fmc_cmd_allowed(u32 cmd);
int apple_h2fmi_raw_fmc_rw_allowed(u32 value);
int apple_h2fmi_raw_fmc_reg_writable(u32 offset);
enum apple_h2fmi_raw_ecc_state
apple_h2fmi_raw_decode_ecc_sector(u32 word, unsigned int *flips);
int apple_h2fmi_raw_ecc_page_result(const u32 sectors[H2FMI_RAW_ECC_SECTORS],
				    struct apple_h2fmi_raw_ecc_result *ecc);
void apple_h2fmi_raw_unwhiten_meta(u8 meta[H2FMI_RAW_META_BYTES], u32 row);

#endif /* _MTD_APPLE_H2FMI_RAW_H */

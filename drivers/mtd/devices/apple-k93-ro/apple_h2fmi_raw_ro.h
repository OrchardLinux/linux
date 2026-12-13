/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef APPLE_H2FMI_RAW_RO_H
#define APPLE_H2FMI_RAW_RO_H

#ifdef __KERNEL__
#include <linux/mutex.h>
#include <linux/types.h>
typedef u8 k93_u8;
typedef u16 k93_u16;
typedef u32 k93_u32;
typedef u64 k93_u64;
#else
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef uint8_t k93_u8;
typedef uint16_t k93_u16;
typedef uint32_t k93_u32;
typedef uint64_t k93_u64;
#endif

enum {
	K93_BUSES = 2,
	K93_CES_PER_BUS = 8,
	K93_CE_BITMAP = 0x303,
	K93_BANKS = 8,
	K93_BANKS_PER_CE = 2,
	K93_BLOCKS_PER_CE = 4100,
	K93_PAGES_PER_BLOCK = 128,
	K93_DATA_BYTES = 8192,
	K93_SPARE_BYTES = 448,
	K93_META_BYTES = 12,
	K93_META_VALID_BYTES = 10,
	K93_BCH_STRENGTH = 30,
	K93_BCH_THRESHOLD = 24,
	K93_ID_BYTES = 4,
};

#define K93_LOGICAL_BYTES 15955132416ULL

/* Live K93AP Stage R0/R2/R3 verified inherited H2FMI/FMC/ECC register values */
#define K93_FMI_CONFIG_BCH30		0x000000f5U
#define K93_FMI_PIO_CONFIG_8X1024_M10	0x14540008U
#define K93_FMC_IF_CTRL_INHERITED	0x00023121U
#define K93_ECC_BITS_INHERITED		0x801e1f00U

/* S5L8940X ECC+0x0C per-sector status decoding (iBEC 0x9ff063e8..0x9ff064b2) */
enum k93_ecc_sector_state {
	K93_ECC_OK = 0,
	K93_ECC_EMPTY_CLEAN = 1,
	K93_ECC_EMPTY_DIRTY = 2,
	K93_ECC_FAIL = 3,
	K93_ECC_UECC = 4,
};

struct k93_geometry {
	k93_u32 buses, ce_bitmap, banks_per_ce, blocks_per_ce, pages_per_block;
	k93_u32 data_bytes, spare_bytes, ecc_strength, ecc_threshold;
	k93_u32 meta_bytes, meta_valid_bytes;
	k93_u32 read_setup, read_hold, read_dccycle;
	bool ppn, toggle, metadata_whitening;
};

struct k93_target {
	unsigned int bus, ce;
};

/* Setup/confirm recipes are closed. There is no generic command/FIFO API. */
enum k93_read_kind {
	K93_READ_ID,
	K93_READ_PAGE,
	K93_READ_STATUS,
};

struct k93_command {
	enum k93_read_kind kind;
	k93_u8 setup, confirm;
	bool has_confirm;
};

struct k93_page {
	k93_u8 data[K93_DATA_BYTES];
	k93_u8 spare[K93_SPARE_BYTES];
	k93_u8 metadata[K93_META_BYTES];
};

struct k93_ecc_result {
	unsigned int max_step_bitflips, total_bitflips;
};

/*
 * UNVERIFIED_HW_SPEC: acquire_clocks may only verify PMGR state and pin
 * ownership. It must not enable gates. Its guard covers the entire transaction
 * through release_clocks, including every FMC/FMI/ECC register access.
 * transfer emits only the core-supplied recipe and returns data using a
 * bounded deadline. No automatic retry, reset, controller DMA or repair.
 * Positive callback results are protocol errors. ECC reports both the worst
 * step and the page total through its result, or returns -EBADMSG.
 * Whitening receives the same target and row as the BCH-corrected data.
 */
struct k93_bus_ops {
	int (*acquire_clocks)(void *ctx);
	void (*release_clocks)(void *ctx);
	int (*transfer)(void *ctx, struct k93_target target,
			const struct k93_command *command, k93_u32 row,
			k93_u8 *data, size_t data_len, k93_u8 *spare,
			size_t spare_len);
	int (*correct_bch30)(void *ctx, struct k93_target target, k93_u32 row,
			     struct k93_page *page, struct k93_ecc_result *ecc);
	int (*unwhiten_metadata)(void *ctx, struct k93_target target,
				k93_u32 row, struct k93_page *page);
};

struct k93_nand {
	const struct k93_bus_ops *ops;
	void *ctx;
	k93_u32 ce_bitmap;
	k93_u32 identified;
	bool faulted;
#ifdef __KERNEL__
	struct mutex lock;
#endif
};

int k93_validate_geometry(const struct k93_geometry *geometry);
int k93_validate_id(const k93_u8 *id, size_t len);
int k93_check_ce(k93_u32 bitmap, struct k93_target target);
int k93_check_command(k93_u8 setup, bool has_confirm, k93_u8 confirm);
/* Initialize before publishing a provider. The ops remain immutable. */
int k93_nand_init(struct k93_nand *nand, const struct k93_geometry *geometry,
		  const struct k93_bus_ops *ops, void *ctx);
int k93_nand_read_id(struct k93_nand *nand, struct k93_target target);
int k93_nand_read_status(struct k93_nand *nand, struct k93_target target,
			 k93_u8 *status);
/*
 * Writes straight into *output. On every error return, the argument checks
 * included, a non-NULL *output is all zero and *ecc is left unchanged.
 */
int k93_nand_read_page(struct k93_nand *nand, struct k93_target target,
		       k93_u32 row, struct k93_page *output,
		       struct k93_ecc_result *ecc);
enum k93_ecc_sector_state k93_decode_ecc_sector(k93_u32 word,
						unsigned int *flips);
void k93_unwhiten_meta_10(k93_u8 meta[K93_META_BYTES], k93_u32 row);
void k93_lfsr_iv_0x80000061(k93_u32 row, k93_u8 iv[16]);

/*
 * Live K93AP binding (Stage R0-R6 verified). The transport only ever loads
 * these four FMC_CMD values: 00h (back to array read), 90h (READ ID),
 * 70h (READ STATUS) and 00h/30h (READ PAGE). FMC_ON and FMC_IF_CTRL are
 * never written. Every predicate below is enforced at compile time on the
 * kernel accessors and again at run time.
 */
#define K93_FMC_CMD_READ_MODE	0x00000000U
#define K93_FMC_CMD_READ_ID	0x00000090U
#define K93_FMC_CMD_READ_STATUS	0x00000070U
#define K93_FMC_CMD_READ_PAGE	0x00003000U

enum {
	K93_FMC_ON = 0x00,
	K93_FMC_IF_CTRL = 0x08,
	K93_FMC_CE_CTRL = 0x0c,
	K93_FMC_RW_CTRL = 0x10,
	K93_FMC_CMD = 0x14,
	K93_FMC_ADDR0 = 0x18,
	K93_FMC_ADDR1 = 0x1c,
	K93_FMC_ADDR_NUM = 0x20,
	K93_FMC_DATA_NUM = 0x24,
	K93_FMC_INT_EN = 0x40,
	K93_FMC_STATUS = 0x44,
	K93_FMC_NAND_STATUS = 0x48,
	K93_FMC_STATUS_MASK = 0x4c,
	K93_PMGR_GATES = 4,
	K93_ECC_SECTORS = 8,
};

#define K93_FMC_CMD_OK(c)						\
	((c) == K93_FMC_CMD_READ_MODE || (c) == K93_FMC_CMD_READ_ID ||	\
	 (c) == K93_FMC_CMD_READ_STATUS || (c) == K93_FMC_CMD_READ_PAGE)
/* RW_CTRL triggers: cmd1, cmd1+addr, cmd1+addr+cmd2, status data, idle. */
#define K93_FMC_RW_OK(v)						\
	((v) == 0x00 || (v) == 0x01 || (v) == 0x09 || (v) == 0x0b ||	\
	 (v) == 0x50)
/* Plain stores: never FMC_ON, FMC_IF_CTRL, FMC_CMD or FMC_RW_CTRL. */
#define K93_FMC_REG_OK(o)						\
	((o) == K93_FMC_CE_CTRL || (o) == K93_FMC_ADDR0 ||		\
	 (o) == K93_FMC_ADDR1 || (o) == K93_FMC_ADDR_NUM ||		\
	 (o) == K93_FMC_DATA_NUM || (o) == K93_FMC_INT_EN ||		\
	 (o) == K93_FMC_STATUS || (o) == K93_FMC_STATUS_MASK)

struct k93_bus_state {
	k93_u32 fmc_on, fmc_ce, fmi_cfg, fmi_pio, ecc_bits;
};

/* -ENODEV unless k93_ro_live=1 and the root is apple,k93ap. */
int k93_live_gate(bool live_param, bool machine_k93ap);
int k93_pmgr_gates_on(const k93_u32 gates[K93_PMGR_GATES]);
int k93_bus_preflight(const struct k93_bus_state *state);
int k93_fmc_cmd_allowed(k93_u32 cmd);
int k93_fmc_rw_ctrl_allowed(k93_u32 value);
int k93_fmc_reg_writable(k93_u32 offset);
/* 0, -ENODATA (all eight sectors erased) or -EBADMSG. */
int k93_ecc_page_result(const k93_u32 sectors[K93_ECC_SECTORS],
			struct k93_ecc_result *ecc);

#ifndef __KERNEL__
int k93_test_refused_command(struct k93_nand *nand, k93_u8 setup,
			     bool has_confirm, k93_u8 confirm);
#endif

#ifdef __KERNEL__
struct device;
/* Exported only while bound with k93_ro_live=1. */
struct device *k93_live_device(void);
int k93_live_read_target(struct k93_target target, k93_u32 row,
			 struct k93_page *page, struct k93_ecc_result *ecc);
/*
 * Dual-bus read-only PIO pair read across distinct H2FMI buses (t0.bus != t1.bus).
 * Overlaps Toshiba MLC tR and 1 KiB SDR sector drains across Bus 0 and Bus 1 while
 * preserving per-call RESTORED_EXACT and identical read-only command allowlists.
 */
int k93_live_read_pair(struct k93_target t0, k93_u32 row0,
		       struct k93_page *page0, struct k93_ecc_result *ecc0,
		       struct k93_target t1, k93_u32 row1,
		       struct k93_page *page1, struct k93_ecc_result *ecc1);
#endif
#endif

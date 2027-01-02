// SPDX-License-Identifier: GPL-2.0-only
/*
 * S5L8940X raw MLC H2FMI platform driver.
 *
 * Drives the two inherited SDR H2FMI buses on Apple A5 raw-MLC boards
 * (iPad 2: Toshiba on K93AP, SanDisk on K94AP; 8 KiB + BCH-30) and publishes an
 * apple_ppn provider (APPLE_PPN_FTL_YAFTL) to the shared apple-sftl block
 * driver.
 *
 * Read-only unless loaded with write=1: without it FMC_ON and FMC_IF_CTRL
 * are never written, and every FMC_CMD and FMC_RW_CTRL write is restricted
 * at compile time and run time to READ MODE (00h), READ ID (90h), READ
 * STATUS (70h), and READ PAGE (00h/30h). With it the provider also programs
 * and erases, through a second allowlist that nothing else can use.
 */
#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mtd/apple-ppn.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mtd-apple-h2fmi-raw.h"

#ifdef CONFIG_CPU_BIG_ENDIAN
#error "mtd-apple-h2fmi-raw: FMI_DATA FIFO drain assumes a little-endian kernel"
#endif

#define PPN_ST_GOOD			0x40U
#define PPN_ST_ERASED			0x49U

/*
 * Program and erase for the apple-sftl child, off by default: this write
 * path has not run on a device from this kernel yet. Its register sequence
 * is the one Project Cascadia's k93nandw ran on an iPad 2 (SanDisk package).
 * The provider's operations are registered at probe, so the parameter is
 * read once and cannot change afterwards. Without it no 80h, 10h, 60h/D0h
 * or FFh leaves the controller and the disk is read-only.
 */
static bool h2fmi_raw_write;
module_param_named(write, h2fmi_raw_write, bool, 0444);
MODULE_PARM_DESC(write, "Let the YAFTL writer program and erase the raw MLC package (default off: not yet run on a device)");

enum {
	H2FMI_RAW_FMI_CFG = 0x00,
	H2FMI_RAW_FMI_CTRL = 0x04,
	H2FMI_RAW_FMI_ECC_BUSY = 0x08,
	H2FMI_RAW_FMI_STATUS = 0x0c,
	H2FMI_RAW_FMI_INT_EN = 0x10,
	H2FMI_RAW_FMI_DATA = 0x14,
	H2FMI_RAW_FMI_META = 0x18,
	H2FMI_RAW_FMI_DMA_STATUS = 0x1c,
	H2FMI_RAW_FMI_PIO = 0x34,
	H2FMI_RAW_ECC_BITS = 0x08,
	H2FMI_RAW_ECC_SECTOR = 0x0c,
	H2FMI_RAW_ECC_SUMMARY = 0x10,
};

struct h2fmi_raw_bus {
	void __iomem *fmi;
	void __iomem *fmc;
	void __iomem *ecc;
	unsigned int index;
	u32 cfg;
	u32 pio;
	u32 ecc_bits;
	u32 if_ctrl;
	u32 ce_mask;
	u32 identified;
	bool faulted;
	u32 sectors[H2FMI_RAW_ECC_SECTORS];
	/* Read-back of a program, under lock; allocated with write=1 only. */
	u8 *verify;
	struct mutex lock; /* serializes MMIO transactions on this bus */
};

struct apple_h2fmi_raw {
	struct device *dev;
	const struct apple_h2fmi_raw_chip *chip;
	void __iomem *pmgr;
	bool write;	/* write=1 at probe: the only key to the write path */
	struct h2fmi_raw_bus bus[H2FMI_RAW_BUSES];
	struct platform_device *sftl;
};

/*
 * Metadata whitening words: word i is the LCG x = 0x19660d * x + 0x3c6ef35f
 * advanced 763 * (i + 1) steps from 0x50f4546a.
 */
static const u32 h2fmi_raw_meta_lcg[256] = {
	0xac1f1d93U, 0x5d7600d0U, 0x27056531U, 0xb5e15d06U,
	0x76739edfU, 0x1d29d28cU, 0xcea0421dU, 0x51943ee2U,
	0x07e1ca6bU, 0x2d255388U, 0x04f09749U, 0x87ccf5feU,
	0xee09cc37U, 0x3be69fc4U, 0xda6b30b5U, 0x74e6be5aU,
	0xf1e01043U, 0x9d4d1340U, 0x1e571a61U, 0xa43413f6U,
	0x21b9428fU, 0x3c1549fcU, 0xde79a04dU, 0xf39ab2d2U,
	0xe9964f1bU, 0xee951ff8U, 0xa3024e79U, 0x606f96eeU,
	0x25b061e7U, 0x0ab7b134U, 0xf2b6f0e5U, 0xb992fc4aU,
	0x5b44e6f3U, 0x553959b0U, 0xeb5f9391U, 0x72cc5ee6U,
	0x83a18a3fU, 0xa823b56cU, 0xfa72827dU, 0x15667ac2U,
	0x157037cbU, 0xec89a068U, 0x020049a9U, 0x0a0b4bdeU,
	0x38431b97U, 0x438336a4U, 0x75dfb515U, 0xb7e00e3aU,
	0x4e60a1a3U, 0x7a69d420U, 0x3d19d0c1U, 0x34e13dd6U,
	0x40cf75efU, 0x265414dcU, 0x6395e8adU, 0x037e96b2U,
	0x39a2847bU, 0x02d1d4d8U, 0xe80588d9U, 0x997714ceU,
	0xb884f947U, 0x6fe83014U, 0x32107d45U, 0xabf4f42aU,
	0x2d864053U, 0x2b4d8290U, 0xfcc0d1f1U, 0x7ce9b0c6U,
	0x8626059fU, 0xa0e5684cU, 0xc12ed2ddU, 0xa5aa06a2U,
	0x58a0352bU, 0x6e7cbd48U, 0xed6d0c09U, 0x1ac9f1beU,
	0x9978faf7U, 0xf6c59d84U, 0x73b44975U, 0x6538ae1aU,
	0x0748c303U, 0x1f936500U, 0x7dcf9721U, 0x4c9cb7b6U,
	0xb8c8394fU, 0x9756afbcU, 0x50c8410dU, 0x6eefca92U,
	0x791c49dbU, 0x3dd959b8U, 0xacd1d339U, 0x815ae2aeU,
	0xde6220a7U, 0x8c3a7ef4U, 0x357619a5U, 0x36523c0aU,
	0x467b29b3U, 0x182a7b70U, 0xae012051U, 0x04f152a6U,
	0x261910ffU, 0x8e66eb2cU, 0x162d333dU, 0x4d96e282U,
	0x5609c28bU, 0xc076aa28U, 0xf30ede69U, 0x97c0e79eU,
	0x4ac36a57U, 0xa1a5d464U, 0x5040edd5U, 0xe5289dfaU,
	0x62307463U, 0x4f41c5e0U, 0x45506d81U, 0x561e8196U,
	0xb3bb8cafU, 0x80151a9cU, 0x0b68a96dU, 0x9b264e72U,
	0x0e9b9f3bU, 0xf723ae98U, 0xef3f2d99U, 0xefd3008eU,
	0x125fd807U, 0xd5a69dd4U, 0xab3fc605U, 0x9ae2d3eaU,
	0x8dbba313U, 0xe8484450U, 0xf5f87eb1U, 0x2f9b4486U,
	0x8f92ac5fU, 0x4ba03e0cU, 0x50c5a39dU, 0x0c650e62U,
	0xd644dfebU, 0x03ef6708U, 0x62bdc0c9U, 0xd2a82d7eU,
	0x893a69b7U, 0x641bdb44U, 0x6bdda235U, 0xd3e7dddaU,
	0x68afb5c3U, 0x5fecf6c0U, 0x9c7453e1U, 0xb01e9b76U,
	0xdfc1700fU, 0x2587557cU, 0x5ccf21cdU, 0xa15a2252U,
	0xa4b8849bU, 0x9a28d378U, 0xd12597f9U, 0x30976e6eU,
	0xd3961f67U, 0x96248cb4U, 0x25c58265U, 0x4fdebbcaU,
	0xaedfac73U, 0xfc1edd30U, 0x6f7eed11U, 0x159f8666U,
	0x72aad7bfU, 0x078960ecU, 0x2c5023fdU, 0x954c8a42U,
	0xe5e98d4bU, 0x6e5ef3e8U, 0xb051b329U, 0x9137c35eU,
	0x95f5f917U, 0x321fb224U, 0x0ae26695U, 0x01ae6dbaU,
	0xe85e8723U, 0x3c0cf7a0U, 0x30134a41U, 0xad550556U,
	0x6ef1e36fU, 0x20a5605cU, 0x7253aa2dU, 0x4ec34632U,
	0x2a0af9fbU, 0xa660c858U, 0x985d1259U, 0x03602c4eU,
	0xa51cf6c7U, 0xebac4b94U, 0x1b5f4ec5U, 0xff7df3aaU,
	0x197f45d3U, 0x48264610U, 0x596c6b71U, 0xc3b61846U,
	0x0379931fU, 0x451a53ccU, 0xc824b45dU, 0x4f855622U,
	0xd58fcaabU, 0x493d50c8U, 0x73a2b589U, 0x0d27a93eU,
	0xb60e1877U, 0xd3a95904U, 0x55a73af5U, 0x72b44d9aU,
	0x72d4e883U, 0x6219c880U, 0x510550a1U, 0x9479bf36U,
	0x1764e6cfU, 0x5e673b3cU, 0xdd4e428dU, 0x2499ba12U,
	0xd12aff5bU, 0xaf438d38U, 0xaebd9cb9U, 0x9be53a2eU,
	0x0e0c5e27U, 0xc835da74U, 0xe6652b25U, 0x87f87b8aU,
	0x01326f33U, 0x54d67ef0U, 0x9698f9d1U, 0x3a96fa26U,
	0xfa16de7fU, 0xdb4b16acU, 0xa79b54bdU, 0x56477202U,
	0x39cf980bU, 0xf2027da8U, 0x6888c7e9U, 0xf42fdf1eU,
	0x329ac7d7U, 0xe4b0cfe4U, 0x58841f55U, 0x5f317d7aU,
	0x5daad9e3U, 0xe48b6960U, 0xf4226701U, 0xa044c916U,
	0x13327a2fU, 0x1fc4e61cU, 0x9316eaedU, 0x58157df2U,
	0x10b094bbU, 0x5c492218U, 0xa21f3719U, 0xa1de980eU,
	0x997c5587U, 0xf1b93954U, 0xc52f1785U, 0xfb86536aU,
};

int apple_h2fmi_raw_pmgr_gates_on(const u32 gates[H2FMI_RAW_PMGR_GATES])
{
	unsigned int i;

	if (!gates)
		return -EINVAL;
	for (i = 0; i < H2FMI_RAW_PMGR_GATES; i++) {
		if (((gates[i] >> 4) & 0xfU) != 0xfU)
			return -ENODEV;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_pmgr_gates_on);

int apple_h2fmi_raw_bus_preflight(const struct apple_h2fmi_raw_bus_state *state)
{
	if (!state)
		return -EINVAL;
	if (state->fmc_on != 1 || state->fmc_ce != 0 ||
	    state->fmi_cfg != H2FMI_RAW_FMI_CONFIG_BCH30 ||
	    state->fmi_pio != H2FMI_RAW_FMI_PIO_8X1024_M10 ||
	    state->ecc_bits != H2FMI_RAW_ECC_BITS_INHERITED)
		return -ENODEV;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_bus_preflight);

/*
 * Read-only support is per package: a chip whose READ ID is not listed is
 * left alone. The numbers are iOS's own (#ce, #ce-blocks, #block-pages,
 * ce-bitmap and device-readid on the ADT's disk node).
 */
static const struct apple_h2fmi_raw_chip h2fmi_raw_chips[] = {
	{
		.name = "Toshiba",
		.id = { 0x98, 0xe7, 0x94, 0x32 },
		.ce_bitmap = 0x303,
		.ces_per_bus = 2,
		.blocks_per_ce = 4100,
		.pages_per_block = 128,
	}, {
		.name = "SanDisk",
		.id = { 0x45, 0x2d, 0x94, 0x82 },
		.ce_bitmap = 0x101,
		.ces_per_bus = 1,
		.blocks_per_ce = 4096,
		.pages_per_block = 256,
	},
};

const struct apple_h2fmi_raw_chip *apple_h2fmi_raw_find_chip(const u8 *id, size_t len)
{
	unsigned int i;

	if (!id || len != H2FMI_RAW_ID_BYTES)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(h2fmi_raw_chips); i++)
		if (!memcmp(id, h2fmi_raw_chips[i].id, H2FMI_RAW_ID_BYTES))
			return &h2fmi_raw_chips[i];
	return NULL;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_find_chip);

/* A layout needs a chip enable on each bus and none past the second bus. */
bool apple_h2fmi_raw_ce_bitmap_ok(u32 ce_bitmap)
{
	return (ce_bitmap & 0xffU) && (ce_bitmap >> H2FMI_RAW_CES_PER_BUS) &&
	       !(ce_bitmap >> (H2FMI_RAW_BUSES * H2FMI_RAW_CES_PER_BUS));
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_ce_bitmap_ok);

/* The chip enables of one bus: bits 0..7 are bus 0's, bits 8..15 bus 1's. */
u32 apple_h2fmi_raw_bus_ces(u32 ce_bitmap, unsigned int bus)
{
	if (bus >= H2FMI_RAW_BUSES)
		return 0;
	return (ce_bitmap >> (bus * H2FMI_RAW_CES_PER_BUS)) & 0xffU;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_bus_ces);

int apple_h2fmi_raw_fmc_cmd_allowed(u32 cmd)
{
	return H2FMI_RAW_FMC_CMD_OK(cmd) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_fmc_cmd_allowed);

int apple_h2fmi_raw_fmc_rw_allowed(u32 value)
{
	return H2FMI_RAW_FMC_RW_OK(value) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_fmc_rw_allowed);

int apple_h2fmi_raw_fmc_reg_writable(u32 offset)
{
	return H2FMI_RAW_FMC_REG_OK(offset) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_fmc_reg_writable);

enum apple_h2fmi_raw_ecc_state
apple_h2fmi_raw_decode_ecc_sector(u32 word, unsigned int *flips)
{
	if (flips)
		*flips = 0;
	if (word & 0x2U)
		return (word & 0x3f00U) > 0x200U ?
		       H2FMI_RAW_ECC_EMPTY_DIRTY : H2FMI_RAW_ECC_EMPTY_CLEAN;
	if (word & 0x5U)
		return (word & 0x4U) ? H2FMI_RAW_ECC_FAIL : H2FMI_RAW_ECC_UECC;
	if (flips)
		*flips = (word >> 16) & 0x1fU;
	return H2FMI_RAW_ECC_OK;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_decode_ecc_sector);

int apple_h2fmi_raw_ecc_page_result(const u32 sectors[H2FMI_RAW_ECC_SECTORS],
				    struct apple_h2fmi_raw_ecc_result *ecc)
{
	unsigned int i, flips, empty = 0;

	if (!sectors || !ecc)
		return -EINVAL;
	ecc->max_step_bitflips = 0;
	ecc->total_bitflips = 0;
	for (i = 0; i < H2FMI_RAW_ECC_SECTORS; i++) {
		switch (apple_h2fmi_raw_decode_ecc_sector(sectors[i], &flips)) {
		case H2FMI_RAW_ECC_OK:
			if (flips > ecc->max_step_bitflips)
				ecc->max_step_bitflips = flips;
			ecc->total_bitflips += flips;
			break;
		case H2FMI_RAW_ECC_EMPTY_CLEAN:
		case H2FMI_RAW_ECC_EMPTY_DIRTY:
			empty++;
			break;
		default:
			return -EBADMSG;
		}
	}
	if (empty == H2FMI_RAW_ECC_SECTORS) {
		ecc->max_step_bitflips = 0;
		ecc->total_bitflips = 0;
		return -ENODATA;
	}
	if (empty)
		return -EBADMSG;
	if (ecc->max_step_bitflips > H2FMI_RAW_BCH_STRENGTH)
		return -EBADMSG;
	return 0;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_ecc_page_result);

void apple_h2fmi_raw_unwhiten_meta(u8 meta[H2FMI_RAW_META_BYTES], u32 row)
{
	unsigned int i;

	if (!meta)
		return;
	meta[10] = 0xff;
	meta[11] = 0xff;
	for (i = 0; i < 3; i++) {
		u32 w = get_unaligned_le32(meta + i * 4);

		w ^= h2fmi_raw_meta_lcg[(i + row) & 0xffU];
		put_unaligned_le32(w, meta + i * 4);
	}
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_unwhiten_meta);

int apple_h2fmi_raw_fmc_write_cmd_allowed(u32 cmd, bool write_enabled)
{
	return write_enabled && H2FMI_RAW_FMC_WRITE_CMD_OK(cmd) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_fmc_write_cmd_allowed);

int apple_h2fmi_raw_fmc_write_rw_allowed(u32 value, bool write_enabled)
{
	return write_enabled && H2FMI_RAW_FMC_WRITE_RW_OK(value) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_fmc_write_rw_allowed);

int apple_h2fmi_raw_fmc_write_reg_writable(u32 offset, bool write_enabled)
{
	return write_enabled && H2FMI_RAW_FMC_WRITE_REG_OK(offset) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_fmc_write_reg_writable);

/*
 * The 10 metadata bytes as they go to the flash: the FTL's 12 XOR the same
 * words the read path takes off again (k93-nand-write.md 3.3: AppleIOPFMI
 * XORs meta32[i] with T[(row + i) & 0xff] before a write), the first 10.
 */
void apple_h2fmi_raw_whiten_meta(const u8 meta[H2FMI_RAW_META_BYTES],
				 u8 out[H2FMI_RAW_META_VALID_BYTES], u32 row)
{
	u8 whitened[H2FMI_RAW_META_BYTES];
	unsigned int i;

	for (i = 0; i < 3; i++)
		put_unaligned_le32(get_unaligned_le32(meta + i * 4) ^
				   h2fmi_raw_meta_lcg[(i + row) & 0xffU],
				   whitened + i * 4);
	memcpy(out, whitened, H2FMI_RAW_META_VALID_BYTES);
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_whiten_meta);

/* Column 0 and three row bytes, as the read path sends them. */
void apple_h2fmi_raw_page_addr(u32 row, u32 *addr0, u32 *addr1)
{
	*addr1 = (row >> 16) & 0xffU;
	*addr0 = (row & 0xffffU) << 16;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_page_addr);

/* An erase has no column: the three row bytes of the block's first page. */
u32 apple_h2fmi_raw_erase_addr(u32 row)
{
	return row & 0xffffffU;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_erase_addr);

/*
 * The status byte after a program or an erase (k93-nand-write.md 3.1): bit 7
 * clear is a package that is write-protected, bit 0 an operation that failed.
 */
int apple_h2fmi_raw_nand_status_result(u8 status)
{
	if (!(status & H2FMI_RAW_NAND_ST_UNPROTECTED))
		return -EROFS;
	return status & H2FMI_RAW_NAND_ST_FAIL ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_nand_status_result);

/* What a program's read-back has to show: the data and the 10 stored bytes. */
bool apple_h2fmi_raw_page_matches(const u8 *data, const u8 *oob,
				  const u8 *read_data, const u8 *read_oob)
{
	return !memcmp(data, read_data, H2FMI_RAW_DATA_BYTES) &&
	       !memcmp(oob, read_oob, H2FMI_RAW_META_VALID_BYTES);
}
EXPORT_SYMBOL_GPL(apple_h2fmi_raw_page_matches);

/* Compile-time + run-time allowlist enforcement on all FMC stores. */
#define h2fmi_raw_fmc_set(b, off, val) do {				\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_REG_OK(off));			\
	if (!apple_h2fmi_raw_fmc_reg_writable(off))			\
		writel((val), (b)->fmc + (off));			\
} while (0)

#define h2fmi_raw_fmc_set_relaxed(b, off, val) do {			\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_REG_OK(off));			\
	BUILD_BUG_ON((off) == H2FMI_RAW_FMC_CE_CTRL);			\
	if (!apple_h2fmi_raw_fmc_reg_writable(off))			\
		writel_relaxed((val), (b)->fmc + (off));		\
} while (0)

#define h2fmi_raw_fmc_cmd(b, cmd) ({					\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_CMD_OK(cmd));			\
	h2fmi_raw_fmc_cmd_checked((b), (cmd));				\
})

#define h2fmi_raw_fmc_trigger(b, rw) ({					\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_RW_OK(rw));				\
	h2fmi_raw_fmc_trigger_checked((b), (rw));			\
})

static int h2fmi_raw_fmc_cmd_checked(struct h2fmi_raw_bus *b, u32 cmd)
{
	int err = apple_h2fmi_raw_fmc_cmd_allowed(cmd);

	if (!err)
		writel(cmd, b->fmc + H2FMI_RAW_FMC_CMD);
	return err;
}

static int h2fmi_raw_fmc_trigger_checked(struct h2fmi_raw_bus *b, u32 rw)
{
	int err = apple_h2fmi_raw_fmc_rw_allowed(rw);

	if (!err)
		writel(rw, b->fmc + H2FMI_RAW_FMC_RW_CTRL);
	return err;
}

static int h2fmi_raw_poll(void __iomem *reg, u32 mask, u32 want,
			  unsigned int timeout_us)
{
	u32 val = readl(reg);

	if ((val & mask) == want)
		return 0;
	return readl_poll_timeout(reg, val, (val & mask) == want, 0, timeout_us);
}

static void h2fmi_raw_clear(struct h2fmi_raw_bus *b)
{
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_INT_EN, 0);
	writel(0, b->fmi + H2FMI_RAW_FMI_INT_EN);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_STATUS, 0x31ffffU);
	writel(0x10fU, b->fmi + H2FMI_RAW_FMI_STATUS);
}

static void h2fmi_raw_clear_relaxed(struct h2fmi_raw_bus *b)
{
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_INT_EN, 0);
	writel_relaxed(0, b->fmi + H2FMI_RAW_FMI_INT_EN);
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_STATUS, 0x31ffffU);
	writel_relaxed(0x10fU, b->fmi + H2FMI_RAW_FMI_STATUS);
}

/* Macro so BUILD_BUG_ON checks every FMC_CMD literal at compile time. */
#define h2fmi_raw_cmd1(b, cmd) ({					\
	int __err = h2fmi_raw_fmc_cmd((b), (cmd));			\
	if (!__err)							\
		__err = h2fmi_raw_fmc_trigger((b), 0x01U);		\
	if (!__err)							\
		__err = h2fmi_raw_poll((b)->fmc + H2FMI_RAW_FMC_STATUS,	\
				       0x01U, 0x01U, 200000);		\
	if (!__err)							\
		h2fmi_raw_fmc_set_relaxed((b), H2FMI_RAW_FMC_STATUS,	\
					  0x01U);			\
	__err;								\
})

static int h2fmi_raw_check_gates(const struct apple_h2fmi_raw *raw)
{
	u32 gates[H2FMI_RAW_PMGR_GATES];
	unsigned int i;

	for (i = 0; i < H2FMI_RAW_PMGR_GATES; i++)
		gates[i] = readl(raw->pmgr + i * 4);
	return apple_h2fmi_raw_pmgr_gates_on(gates);
}

static void h2fmi_raw_snapshot(struct h2fmi_raw_bus *b,
			       struct apple_h2fmi_raw_bus_state *st)
{
	st->fmc_on = readl(b->fmc + H2FMI_RAW_FMC_ON);
	st->fmc_ce = readl(b->fmc + H2FMI_RAW_FMC_CE_CTRL);
	st->fmi_cfg = readl(b->fmi + H2FMI_RAW_FMI_CFG);
	st->fmi_pio = readl(b->fmi + H2FMI_RAW_FMI_PIO);
	st->ecc_bits = readl(b->ecc + H2FMI_RAW_ECC_BITS);
}

static bool h2fmi_raw_restored(struct h2fmi_raw_bus *b)
{
	struct apple_h2fmi_raw_bus_state st;

	h2fmi_raw_snapshot(b, &st);
	return !apple_h2fmi_raw_bus_preflight(&st) &&
	       st.fmi_cfg == b->cfg && st.fmi_pio == b->pio &&
	       st.ecc_bits == b->ecc_bits &&
	       readl(b->fmc + H2FMI_RAW_FMC_IF_CTRL) == b->if_ctrl;
}

static int h2fmi_raw_acquire(const struct apple_h2fmi_raw *raw,
			     struct h2fmi_raw_bus *b)
{
	int err = h2fmi_raw_check_gates(raw);

	if (err)
		return err;
	return h2fmi_raw_restored(b) ? 0 : -ENODEV;
}

static void h2fmi_raw_restore(struct h2fmi_raw_bus *b)
{
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, 0);
	(void)h2fmi_raw_fmc_cmd(b, H2FMI_RAW_FMC_CMD_READ_MODE);
	writel(6, b->fmi + H2FMI_RAW_FMI_CTRL);
	h2fmi_raw_clear(b);
	writel(b->cfg, b->fmi + H2FMI_RAW_FMI_CFG);
	writel(b->pio, b->fmi + H2FMI_RAW_FMI_PIO);
	writel(b->ecc_bits, b->ecc + H2FMI_RAW_ECC_BITS);
}

static int h2fmi_raw_read_id(struct apple_h2fmi_raw *raw,
			     struct h2fmi_raw_bus *b, unsigned int ce)
{
	const struct apple_h2fmi_raw_chip *chip;
	u8 id[H2FMI_RAW_ID_BYTES];
	u32 first;
	int err;

	err = h2fmi_raw_acquire(raw, b);
	if (err)
		return err;

	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, BIT(ce));
	h2fmi_raw_clear(b);
	err = h2fmi_raw_fmc_cmd(b, H2FMI_RAW_FMC_CMD_READ_ID);
	if (err)
		goto restore;
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR0, 0);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR_NUM, 0);
	err = h2fmi_raw_fmc_trigger(b, 0x09U);
	if (!err)
		err = h2fmi_raw_poll(b->fmc + H2FMI_RAW_FMC_STATUS,
				     0x09U, 0x09U, 100000);
	if (err)
		goto restore;
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_STATUS, 0x09U);
	writel(0, b->fmi + H2FMI_RAW_FMI_CFG);
	writel((8U << 8) | 1U, b->fmi + H2FMI_RAW_FMI_PIO);
	writel(3U, b->fmi + H2FMI_RAW_FMI_CTRL);
	err = h2fmi_raw_poll(b->fmi + H2FMI_RAW_FMI_STATUS,
			     0x02U, 0x02U, 100000);
	if (err)
		goto restore;
	first = readl(b->fmi + H2FMI_RAW_FMI_DATA);
	(void)readl(b->fmi + H2FMI_RAW_FMI_DATA);
	writel(0x10fU, b->fmi + H2FMI_RAW_FMI_STATUS);
	put_unaligned_le32(first, id);
	chip = apple_h2fmi_raw_find_chip(id, sizeof(id));
	if (!chip) {
		dev_err(raw->dev, "bus %u ce %u: unsupported READ ID %*ph\n",
			b->index, ce, (int)sizeof(id), id);
		err = -ENODEV;
	} else if (raw->chip && raw->chip != chip) {
		dev_err(raw->dev, "bus %u ce %u: %s next to %s\n",
			b->index, ce, chip->name, raw->chip->name);
		err = -ENODEV;
	} else {
		raw->chip = chip;
	}

restore:
	h2fmi_raw_restore(b);
	if (!h2fmi_raw_restored(b)) {
		b->faulted = true;
		return -EIO;
	}
	if (!err)
		b->identified |= BIT(ce);
	return err;
}

static int h2fmi_raw_array_start(struct h2fmi_raw_bus *b, unsigned int ce,
				 u32 row)
{
	int err;

	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, BIT(ce));
	writel_relaxed(1U, b->ecc + H2FMI_RAW_ECC_SECTOR);
	writel_relaxed(0x1a8U, b->ecc + H2FMI_RAW_ECC_SUMMARY);
	h2fmi_raw_clear_relaxed(b);
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_ADDR1, (row >> 16) & 0xffU);
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_ADDR0,
				  ((row & 0xffU) << 16) |
				  (((row >> 8) & 0xffU) << 24));
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_ADDR_NUM, 4U);
	err = h2fmi_raw_fmc_cmd(b, H2FMI_RAW_FMC_CMD_READ_PAGE);
	if (!err)
		err = h2fmi_raw_fmc_trigger(b, 0x0bU);
	if (!err)
		err = h2fmi_raw_poll(b->fmc + H2FMI_RAW_FMC_STATUS,
				     0x0bU, 0x0bU, 200000);
	if (err)
		return err;
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_STATUS, 0x0bU);

	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_STATUS_MASK, 0x4040U);
	err = h2fmi_raw_cmd1(b, H2FMI_RAW_FMC_CMD_READ_STATUS);
	if (err)
		return err;
	h2fmi_raw_clear_relaxed(b);
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_DATA_NUM, 0);
	h2fmi_raw_fmc_set_relaxed(b, H2FMI_RAW_FMC_INT_EN, 0x20U);
	return h2fmi_raw_fmc_trigger(b, 0x50U);
}

static int h2fmi_raw_array_finish(struct h2fmi_raw_bus *b)
{
	int err;

	err = h2fmi_raw_poll(b->fmi + H2FMI_RAW_FMI_STATUS,
			     0x100U, 0x100U, 500000);
	if (err)
		return err;
	(void)readl(b->fmc + H2FMI_RAW_FMC_NAND_STATUS);
	writel_relaxed(0x100U, b->fmi + H2FMI_RAW_FMI_STATUS);
	err = h2fmi_raw_fmc_trigger(b, 0x00U);
	if (err)
		return err;
	h2fmi_raw_clear_relaxed(b);
	return h2fmi_raw_cmd1(b, H2FMI_RAW_FMC_CMD_READ_MODE);
}

static void h2fmi_raw_pio_start(struct h2fmi_raw_bus *b)
{
	h2fmi_raw_clear_relaxed(b);
	writel_relaxed(b->cfg, b->fmi + H2FMI_RAW_FMI_CFG);
	writel_relaxed(b->pio, b->fmi + H2FMI_RAW_FMI_PIO);
	writel(3U, b->fmi + H2FMI_RAW_FMI_CTRL);
}

static int h2fmi_raw_fifo_ready(struct h2fmi_raw_bus *b, unsigned int timeout_us)
{
	u32 val;

	if (readl_relaxed(b->fmi + H2FMI_RAW_FMI_DMA_STATUS) & 0x18U)
		return 0;
	return readl_poll_timeout(b->fmi + H2FMI_RAW_FMI_DMA_STATUS, val,
				  val & 0x18U, 0, timeout_us);
}

static u32 h2fmi_raw_meta_ready(const struct h2fmi_raw_bus *b)
{
	u32 st = readl(b->fmi + H2FMI_RAW_FMI_STATUS) & 0x02U;

	if (st)
		return st;
	return readl(b->fmi + H2FMI_RAW_FMI_DMA_STATUS) & 0x180U;
}

static int h2fmi_raw_drain_sector(struct h2fmi_raw_bus *b, u8 *dst)
{
	unsigned int word;
	int err;

	err = h2fmi_raw_fifo_ready(b, 300000);
	if (err)
		return err;
	for (word = 0; word < 256; word += 8) {
		err = h2fmi_raw_fifo_ready(b, 200000);
		if (err)
			return err;
		readsl(b->fmi + H2FMI_RAW_FMI_DATA, dst + word * 4, 8);
	}
	return 0;
}

static int h2fmi_raw_page_finish(struct h2fmi_raw_bus *b, u8 *meta)
{
	unsigned int i;
	u32 val;
	int err;

	err = read_poll_timeout(h2fmi_raw_meta_ready, val, val != 0,
				0, 200000, false, b);
	if (err)
		return err;
	for (i = 0; i < H2FMI_RAW_META_VALID_BYTES; i++)
		meta[i] = readb_relaxed(b->fmi + H2FMI_RAW_FMI_META);
	err = readl_poll_timeout(b->fmi + H2FMI_RAW_FMI_STATUS, val,
				 val & 0x02U, 0, 200000);
	if (err)
		return err;
	err = readl_poll_timeout(b->fmi + H2FMI_RAW_FMI_ECC_BUSY, val,
				 !(val & 0x04U), 0, 200000);
	if (err)
		return err;

	val = readl(b->ecc + H2FMI_RAW_ECC_SUMMARY);
	writel(val, b->ecc + H2FMI_RAW_ECC_SUMMARY);
	for (i = 0; i < H2FMI_RAW_ECC_SECTORS; i++)
		b->sectors[i] = readl_relaxed(b->ecc + H2FMI_RAW_ECC_SECTOR);
	/* Order relaxed ECC sector reads before restoring/inspecting the bus. */
	rmb();
	return 0;
}

/* One page of @b, with the bus lock held. */
static int h2fmi_raw_read_page_locked(struct apple_h2fmi_raw *raw,
				      struct h2fmi_raw_bus *b, unsigned int ce,
				      u32 row, u8 *data, u8 *oob, u8 *status)
{
	struct apple_h2fmi_raw_ecc_result ecc;
	unsigned int sector;
	int err;

	if (b->faulted) {
		err = -EIO;
		goto unlock;
	}
	if (!(b->identified & BIT(ce))) {
		err = -ENODEV;
		goto unlock;
	}
	err = h2fmi_raw_acquire(raw, b);
	if (err)
		goto unlock;

	memset(b->sectors, 0, sizeof(b->sectors));
	err = h2fmi_raw_array_start(b, ce, row);
	if (!err)
		err = h2fmi_raw_array_finish(b);
	if (!err) {
		h2fmi_raw_pio_start(b);
		for (sector = 0; sector < H2FMI_RAW_ECC_SECTORS; sector++) {
			err = h2fmi_raw_drain_sector(b, data + sector * 1024);
			if (err)
				break;
		}
		/* Order relaxed FIFO drains before metadata/ECC completion reads. */
		rmb();
	}
	if (!err)
		err = h2fmi_raw_page_finish(b, oob);

	h2fmi_raw_restore(b);
	if (!h2fmi_raw_restored(b)) {
		b->faulted = true;
		if (!err)
			err = -EIO;
	}
	if (err == -ETIMEDOUT || err == -EIO)
		b->faulted = true;
	if (err)
		goto unlock;

	err = apple_h2fmi_raw_ecc_page_result(b->sectors, &ecc);
	if (!err) {
		apple_h2fmi_raw_unwhiten_meta(oob, row);
		if (status)
			*status = PPN_ST_GOOD;
	} else if (err == -ENODATA) {
		memset(data, 0xff, H2FMI_RAW_DATA_BYTES);
		memset(oob, 0xff, H2FMI_RAW_META_BYTES);
		if (status)
			*status = PPN_ST_ERASED;
		err = 0;
	}

unlock:
	if (err) {
		memset(data, 0, H2FMI_RAW_DATA_BYTES);
		memset(oob, 0, H2FMI_RAW_META_BYTES);
	}
	return err;
}

static int h2fmi_raw_read_page(struct apple_h2fmi_raw *raw, unsigned int bus,
			       unsigned int ce, u32 row, u8 *data, u8 *oob,
			       u8 *status)
{
	struct h2fmi_raw_bus *b;
	int err;

	if (status)
		*status = 0;
	if (!data || !oob || bus >= H2FMI_RAW_BUSES ||
	    ce >= raw->chip->ces_per_bus ||
	    row >= raw->chip->blocks_per_ce * raw->chip->pages_per_block) {
		if (data)
			memset(data, 0, H2FMI_RAW_DATA_BYTES);
		if (oob)
			memset(oob, 0, H2FMI_RAW_META_BYTES);
		return -EINVAL;
	}

	b = &raw->bus[bus];
	mutex_lock(&b->lock);
	err = h2fmi_raw_read_page_locked(raw, b, ce, row, data, oob, status);
	mutex_unlock(&b->lock);
	return err;
}

/*
 * Dual-bus read-only PIO pair read overlapping MLC tR and 1 KiB SDR
 * sector drains across bus 0 and bus 1.
 *
 * Returns a negative errno on hard transport/preflight/restore errors (leaving
 * both pages zeroed). Returns 0 when hardware transport completed cleanly on
 * both buses, recording each page's individual ECC outcome in p[i]->ret and
 * p[i]->status.
 */
static int h2fmi_raw_read_pair(struct apple_h2fmi_raw *raw,
			       struct apple_ppn_read *p0,
			       struct apple_ppn_read *p1)
{
	const struct apple_h2fmi_raw_chip *chip = raw->chip;
	struct apple_ppn_read *pg[2] = { p0, p1 };
	struct h2fmi_raw_bus *b[2];
	u32 rows[2];
	bool started[2] = { false, false };
	unsigned int i, sector;
	int err = 0, err0 = 0, err1 = 0;

	if (!p0 || !p1 || !p0->data || !p0->oob || !p1->data || !p1->oob ||
	    p0->bus >= H2FMI_RAW_BUSES || p1->bus >= H2FMI_RAW_BUSES ||
	    p0->bus == p1->bus ||
	    p0->cau >= chip->ces_per_bus ||
	    p1->cau >= chip->ces_per_bus ||
	    p0->block >= chip->blocks_per_ce ||
	    p1->block >= chip->blocks_per_ce ||
	    p0->page >= chip->pages_per_block ||
	    p1->page >= chip->pages_per_block)
		return -EINVAL;

	b[0] = &raw->bus[p0->bus];
	b[1] = &raw->bus[p1->bus];
	rows[0] = p0->block * chip->pages_per_block + p0->page;
	rows[1] = p1->block * chip->pages_per_block + p1->page;

	/* Canonical lock order with lockdep subclass prevents AB/BA deadlock. */
	mutex_lock(&raw->bus[0].lock);
	mutex_lock_nested(&raw->bus[1].lock, 1);

	for (i = 0; i < 2; i++) {
		if (b[i]->faulted) {
			err = -EIO;
			goto unlock;
		}
		if (!(b[i]->identified & BIT(pg[i]->cau))) {
			err = -ENODEV;
			goto unlock;
		}
		err = h2fmi_raw_acquire(raw, b[i]);
		if (err)
			goto unlock;
		memset(b[i]->sectors, 0, sizeof(b[i]->sectors));
	}

	started[0] = true;
	err0 = h2fmi_raw_array_start(b[0], pg[0]->cau, rows[0]);
	if (!err0) {
		started[1] = true;
		err1 = h2fmi_raw_array_start(b[1], pg[1]->cau, rows[1]);
	}
	if (!err0 && !err1)
		err0 = h2fmi_raw_array_finish(b[0]);
	if (!err0 && !err1)
		err1 = h2fmi_raw_array_finish(b[1]);
	if (!err0 && !err1) {
		h2fmi_raw_pio_start(b[0]);
		h2fmi_raw_pio_start(b[1]);
		for (sector = 0; sector < H2FMI_RAW_ECC_SECTORS; sector++) {
			err0 = h2fmi_raw_drain_sector(b[0],
						      pg[0]->data + sector * 1024);
			if (err0)
				break;
			err1 = h2fmi_raw_drain_sector(b[1],
						      pg[1]->data + sector * 1024);
			if (err1)
				break;
		}
		/* Order relaxed dual-bus FIFO drains before page completion reads. */
		rmb();
	}
	if (!err0 && !err1)
		err0 = h2fmi_raw_page_finish(b[0], pg[0]->oob);
	if (!err0 && !err1)
		err1 = h2fmi_raw_page_finish(b[1], pg[1]->oob);

	err = err0 ? err0 : err1;

	/* Restore only buses whose hardware state was actually touched. */
	for (i = 2; i > 0; i--) {
		unsigned int idx = i - 1;

		if (!started[idx])
			continue;
		h2fmi_raw_restore(b[idx]);
		if (!h2fmi_raw_restored(b[idx])) {
			b[idx]->faulted = true;
			if (!err)
				err = -EIO;
		}
	}
	if (err == -ETIMEDOUT || err == -EIO) {
		for (i = 0; i < 2; i++) {
			if (started[i])
				b[i]->faulted = true;
		}
	}
	if (err)
		goto unlock;

	for (i = 0; i < 2; i++) {
		struct apple_h2fmi_raw_ecc_result ecc;
		int r = apple_h2fmi_raw_ecc_page_result(b[i]->sectors, &ecc);

		if (!r) {
			apple_h2fmi_raw_unwhiten_meta(pg[i]->oob, rows[i]);
			pg[i]->status = PPN_ST_GOOD;
			pg[i]->ret = 0;
		} else if (r == -ENODATA) {
			memset(pg[i]->data, 0xff, H2FMI_RAW_DATA_BYTES);
			memset(pg[i]->oob, 0xff, H2FMI_RAW_META_BYTES);
			pg[i]->status = PPN_ST_ERASED;
			pg[i]->ret = 0;
		} else {
			memset(pg[i]->data, 0, H2FMI_RAW_DATA_BYTES);
			memset(pg[i]->oob, 0, H2FMI_RAW_META_BYTES);
			pg[i]->status = 0;
			pg[i]->ret = r;
		}
	}

unlock:
	mutex_unlock(&raw->bus[1].lock);
	mutex_unlock(&raw->bus[0].lock);
	if (err) {
		for (i = 0; i < 2; i++) {
			memset(pg[i]->data, 0, H2FMI_RAW_DATA_BYTES);
			memset(pg[i]->oob, 0, H2FMI_RAW_META_BYTES);
			pg[i]->status = 0;
			pg[i]->ret = err;
		}
	}
	return err;
}

static int h2fmi_raw_ppn_read_page(void *priv, unsigned int bus,
				   unsigned int cau, unsigned int block,
				   unsigned int page, bool context,
				   u8 *data, u8 *oob, u8 *status)
{
	struct apple_h2fmi_raw *raw = priv;

	if (context || block >= raw->chip->blocks_per_ce ||
	    page >= raw->chip->pages_per_block) {
		if (status)
			*status = 0;
		if (data)
			memset(data, 0, H2FMI_RAW_DATA_BYTES);
		if (oob)
			memset(oob, 0, H2FMI_RAW_META_BYTES);
		return -EINVAL;
	}
	return h2fmi_raw_read_page(raw, bus, cau,
				   block * raw->chip->pages_per_block + page,
				   data, oob, status);
}

static bool h2fmi_raw_hard_error(int err)
{
	return err && err != -EBADMSG && err != -ENODATA;
}

static int h2fmi_raw_ppn_read_pages(void *priv, struct apple_ppn_read *pages,
				    unsigned int n)
{
	struct apple_h2fmi_raw *raw = priv;
	const struct apple_h2fmi_raw_chip *chip = raw->chip;
	unsigned int *bus0_idx, *bus1_idx;
	unsigned int n0 = 0, n1 = 0, pairs, i;
	int err = 0;

	if (!pages || !n)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		if (!pages[i].data || !pages[i].oob ||
		    pages[i].bus >= H2FMI_RAW_BUSES ||
		    pages[i].cau >= chip->ces_per_bus ||
		    pages[i].block >= chip->blocks_per_ce ||
		    pages[i].page >= chip->pages_per_block)
			return -EINVAL;
	}

	bus0_idx = kmalloc_array(n, sizeof(*bus0_idx), GFP_NOIO);
	bus1_idx = kmalloc_array(n, sizeof(*bus1_idx), GFP_NOIO);
	if (!bus0_idx || !bus1_idx) {
		kfree(bus0_idx);
		kfree(bus1_idx);
		return -ENOMEM;
	}

	/*
	 * Callers group pages[] by ascending bus per apple-ppn.h. Split by bus
	 * so bus-0 and bus-1 entries still overlap through h2fmi_raw_read_pair().
	 */
	for (i = 0; i < n; i++) {
		if (pages[i].bus == 0)
			bus0_idx[n0++] = i;
		else
			bus1_idx[n1++] = i;
	}

	pairs = min(n0, n1);
	for (i = 0; i < pairs; i++) {
		err = h2fmi_raw_read_pair(raw, &pages[bus0_idx[i]],
					  &pages[bus1_idx[i]]);
		if (err)
			goto out;
	}

	for (i = pairs; i < n0; i++) {
		struct apple_ppn_read *p = &pages[bus0_idx[i]];
		int r = h2fmi_raw_read_page(raw, p->bus, p->cau,
					    p->block * chip->pages_per_block +
					    p->page, p->data, p->oob, &p->status);

		p->ret = r;
		if (h2fmi_raw_hard_error(r)) {
			err = r;
			goto out;
		}
	}

	for (i = pairs; i < n1; i++) {
		struct apple_ppn_read *p = &pages[bus1_idx[i]];
		int r = h2fmi_raw_read_page(raw, p->bus, p->cau,
					    p->block * chip->pages_per_block +
					    p->page, p->data, p->oob, &p->status);

		p->ret = r;
		if (h2fmi_raw_hard_error(r)) {
			err = r;
			goto out;
		}
	}

out:
	kfree(bus0_idx);
	kfree(bus1_idx);
	return err;
}

/*
 * The write path. Its register sequence is Project Cascadia's k93nandw.c
 * (program_page(), erase_block(), wait_status(), abort_program()) on top of
 * k93nand.c's fmi_reset(), clear_irqs() and wait_bits(), which replay what
 * iOS's own H2FMI driver does with the CPU in the place of its two DMA
 * channels (k93-nand-write.md 2 and 3.4). Every function below runs with the
 * bus lock held and only when the driver was loaded with write=1; the macros
 * check each FMC command, cycle pattern and register against the write
 * allowlist at compile time and against that parameter at run time.
 */
#define h2fmi_raw_wfmc_set(raw, b, off, val) do {			\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_WRITE_REG_OK(off));			\
	if (!apple_h2fmi_raw_fmc_write_reg_writable((off), (raw)->write)) \
		writel((val), (b)->fmc + (off));			\
} while (0)

#define h2fmi_raw_wfmc_cmd(raw, b, cmd) ({				\
	int __err;							\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_WRITE_CMD_OK(cmd));			\
	__err = apple_h2fmi_raw_fmc_write_cmd_allowed((cmd), (raw)->write); \
	if (!__err)							\
		writel((cmd), (b)->fmc + H2FMI_RAW_FMC_CMD);		\
	__err;								\
})

#define h2fmi_raw_wfmc_trigger(raw, b, rw) ({				\
	int __err;							\
	BUILD_BUG_ON(!H2FMI_RAW_FMC_WRITE_RW_OK(rw));			\
	__err = apple_h2fmi_raw_fmc_write_rw_allowed((rw), (raw)->write); \
	if (!__err)							\
		writel((rw), (b)->fmc + H2FMI_RAW_FMC_RW_CTRL);		\
	__err;								\
})

/*
 * Wait for FMC cycle-done bits and write them back, on a timeout too
 * (k93nand.c wait_bits(), iBoot's h2fmi_wait_done: 100 ms).
 */
static int h2fmi_raw_fmc_wait_done(struct h2fmi_raw_bus *b, u32 bits)
{
	int err = h2fmi_raw_poll(b->fmc + H2FMI_RAW_FMC_STATUS, bits, bits,
				 100000);

	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_STATUS, bits);
	return err;
}

/*
 * h2fmi_reset (k93nand.c fmi_reset(), the first step of iOS's program,
 * k93-nand-write.md 3.1): the block reset in the bus's PMGR gate register,
 * the FMI stopped, the FMC on in SDR and the inherited timing back.
 */
static void h2fmi_raw_block_reset(struct apple_h2fmi_raw *raw,
				  struct h2fmi_raw_bus *b)
{
	void __iomem *gate = raw->pmgr + b->index * 8;

	if (!raw->write)
		return;
	writel(readl(gate) | H2FMI_RAW_PMGR_RESET, gate);
	usleep_range(100, 200);
	writel(readl(gate) & ~H2FMI_RAW_PMGR_RESET, gate);
	writel(6, b->fmi + H2FMI_RAW_FMI_CTRL);
	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_ON, 1);
	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_IF_CTRL, b->if_ctrl);
}

static u32 h2fmi_raw_status_event(const struct h2fmi_raw_bus *b)
{
	u32 st = readl(b->fmi + H2FMI_RAW_FMI_STATUS) & 0x100U;

	if (st)
		return st;
	return readl(b->fmc + H2FMI_RAW_FMC_STATUS) & 0x20U;
}

/*
 * The status byte once the package is ready again (k93nandw.c
 * wait_status(), iOS's h2fmi_wait_status): 70h, and the FMC polls the
 * status byte for bit 6. iOS allows a program and an erase 2 s each.
 */
static int h2fmi_raw_write_status(struct apple_h2fmi_raw *raw,
				  struct h2fmi_raw_bus *b, u8 *status)
{
	u32 val;
	int err;

	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_IF_CTRL,
			   readl(b->fmc + H2FMI_RAW_FMC_IF_CTRL) &
			   ~H2FMI_RAW_IF_CTRL_POLL);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_STATUS_MASK, 0x4040U);
	err = h2fmi_raw_fmc_cmd(b, H2FMI_RAW_FMC_CMD_READ_STATUS);
	if (!err)
		err = h2fmi_raw_fmc_trigger(b, 0x01U);
	if (!err)
		err = h2fmi_raw_fmc_wait_done(b, 0x01U);
	if (err)
		return err;
	h2fmi_raw_clear(b);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_DATA_NUM, 0);
	err = h2fmi_raw_fmc_trigger(b, 0x50U);
	if (err)
		return err;
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_INT_EN, 0x20U);
	writel(0x100U, b->fmi + H2FMI_RAW_FMI_INT_EN);
	err = read_poll_timeout(h2fmi_raw_status_event, val, val != 0,
				20, 2000000, false, b);
	*status = readl(b->fmc + H2FMI_RAW_FMC_NAND_STATUS);
	h2fmi_raw_clear(b);
	(void)h2fmi_raw_fmc_trigger(b, 0x00U);
	return err;
}

/* After a failed program or erase: the chip off, a block reset. */
static void h2fmi_raw_write_recover(struct apple_h2fmi_raw *raw,
				    struct h2fmi_raw_bus *b)
{
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, 0);
	h2fmi_raw_clear(b);
	h2fmi_raw_block_reset(raw, b);
}

/*
 * A program given up before its 10h (k93nandw.c abort_program()): nothing
 * was programmed; FFh drops the page register.
 */
static void h2fmi_raw_program_abort(struct apple_h2fmi_raw *raw,
				    struct h2fmi_raw_bus *b, unsigned int ce)
{
	h2fmi_raw_write_recover(raw, b);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, BIT(ce));
	if (!h2fmi_raw_wfmc_cmd(raw, b, H2FMI_RAW_FMC_CMD_RESET) &&
	    !h2fmi_raw_fmc_trigger(b, 0x01U))
		(void)h2fmi_raw_fmc_wait_done(b, 0x01U);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, 0);
}

/*
 * One page by PIO (k93nandw.c program_page() with the metadata before the
 * data, the mode that ran on the iPad; k93-nand-write.md 3.4). @data is the
 * page as the flash holds it, @meta the 10 whitened metadata bytes. The BCH
 * parity is the engine's own, computed while the data streams out.
 * -ETIMEDOUT is a bus that did not follow; *@sent says whether 10h went out.
 */
static int h2fmi_raw_program_seq(struct apple_h2fmi_raw *raw,
				 struct h2fmi_raw_bus *b, unsigned int ce,
				 u32 row, const u8 *data, const u8 *meta,
				 u8 *status, bool *sent)
{
	u32 ifc, addr0, addr1, val;
	unsigned int i;
	int err;

	*sent = false;
	h2fmi_raw_block_reset(raw, b);
	ifc = readl(b->fmc + H2FMI_RAW_FMC_IF_CTRL);
	writel(0xffffffffU, b->fmi + H2FMI_RAW_FMI_STATUS);
	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_IF_CTRL,
			   ifc | H2FMI_RAW_IF_CTRL_WRITE);
	/* The page format of a read: BCH-30, 8 x 1 KiB and 10 metadata bytes. */
	writel(b->cfg, b->fmi + H2FMI_RAW_FMI_CFG);
	writel(b->pio, b->fmi + H2FMI_RAW_FMI_PIO);
	writel(b->ecc_bits, b->ecc + H2FMI_RAW_ECC_BITS);
	writel(0x1a8U, b->ecc + H2FMI_RAW_ECC_SUMMARY);
	writel(2U, b->fmi + H2FMI_RAW_FMI_INT_EN);
	/* Host to FIFO, no transfer yet; the metadata FIFO takes its bytes now. */
	writel(4U, b->fmi + H2FMI_RAW_FMI_CTRL);
	for (i = 0; i < H2FMI_RAW_META_VALID_BYTES; i++)
		writeb(meta[i], b->fmi + H2FMI_RAW_FMI_META);

	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, BIT(ce));
	apple_h2fmi_raw_page_addr(row, &addr0, &addr1);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR1, addr1);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR0, addr0);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR_NUM, 4U);
	err = h2fmi_raw_wfmc_cmd(raw, b, H2FMI_RAW_FMC_CMD_PROGRAM);
	if (!err)
		err = h2fmi_raw_wfmc_trigger(raw, b, 0x09U);
	if (!err)
		err = h2fmi_raw_fmc_wait_done(b, 0x09U);
	if (err)
		return err;

	/* FIFO to the page register, BCH encoding; 10h loaded, not yet sent. */
	writel(2U, b->fmi + H2FMI_RAW_FMI_INT_EN);
	writel(5U, b->fmi + H2FMI_RAW_FMI_CTRL);
	err = h2fmi_raw_wfmc_cmd(raw, b, H2FMI_RAW_FMC_CMD_PROGRAM_GO);
	if (err)
		return err;
	/* Eight words whenever the FIFO has room, as the DMA's bursts. */
	for (i = 0; i < H2FMI_RAW_DATA_BYTES; i += 32) {
		err = h2fmi_raw_fifo_ready(b, 100000);
		if (err)
			return err;
		writesl(b->fmi + H2FMI_RAW_FMI_DATA, data + i, 8);
	}
	/* Transfer done. */
	err = readl_poll_timeout(b->fmi + H2FMI_RAW_FMI_STATUS, val,
				 val & 0x02U, 0, 100000);
	writel(0x02U, b->fmi + H2FMI_RAW_FMI_STATUS);
	if (err)
		return err;
	h2fmi_raw_clear(b);

	/* 10h: the package programs. */
	err = h2fmi_raw_wfmc_trigger(raw, b, 0x02U);
	if (err)
		return err;
	*sent = true;
	err = h2fmi_raw_fmc_wait_done(b, 0x02U);
	if (!err)
		err = h2fmi_raw_write_status(raw, b, status);
	(void)h2fmi_raw_fmc_trigger(b, 0x00U);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, 0);
	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_IF_CTRL, ifc);
	return err;
}

/* One block (k93nandw.c erase_block(), k93-nand-write.md 2). */
static int h2fmi_raw_erase_seq(struct apple_h2fmi_raw *raw,
			       struct h2fmi_raw_bus *b, unsigned int ce,
			       u32 row, u8 *status)
{
	u32 ifc;
	int err;

	h2fmi_raw_block_reset(raw, b);
	ifc = readl(b->fmc + H2FMI_RAW_FMC_IF_CTRL);
	writel(0xffffffffU, b->fmi + H2FMI_RAW_FMI_STATUS);
	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_IF_CTRL,
			   ifc | H2FMI_RAW_IF_CTRL_WRITE);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, BIT(ce));
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR0, apple_h2fmi_raw_erase_addr(row));
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_ADDR_NUM, 2U);
	err = h2fmi_raw_wfmc_cmd(raw, b, H2FMI_RAW_FMC_CMD_ERASE);
	if (!err)
		err = h2fmi_raw_wfmc_trigger(raw, b, 0x0bU);
	if (!err)
		err = h2fmi_raw_fmc_wait_done(b, 0x0bU);
	if (!err)
		err = h2fmi_raw_write_status(raw, b, status);
	(void)h2fmi_raw_fmc_trigger(b, 0x00U);
	h2fmi_raw_fmc_set(b, H2FMI_RAW_FMC_CE_CTRL, 0);
	h2fmi_raw_wfmc_set(raw, b, H2FMI_RAW_FMC_IF_CTRL, ifc);
	return err;
}

/*
 * Back to the state the read path inherited and checks before every page;
 * a bus that does not return to it takes nothing more.
 */
static int h2fmi_raw_write_done(struct apple_h2fmi_raw *raw,
				struct h2fmi_raw_bus *b, int err)
{
	h2fmi_raw_restore(b);
	if (!h2fmi_raw_restored(b)) {
		b->faulted = true;
		return err ? err : -EIO;
	}
	if (err == -ETIMEDOUT)
		b->faulted = true;
	return err;
}

static struct h2fmi_raw_bus *h2fmi_raw_write_bus(struct apple_h2fmi_raw *raw,
						 unsigned int bus,
						 unsigned int cau,
						 unsigned int block,
						 unsigned int page)
{
	if (!raw->write || bus >= H2FMI_RAW_BUSES ||
	    cau >= raw->chip->ces_per_bus ||
	    block >= raw->chip->blocks_per_ce ||
	    page >= raw->chip->pages_per_block)
		return NULL;
	return &raw->bus[bus];
}

static int h2fmi_raw_program(struct apple_h2fmi_raw *raw, unsigned int bus,
			     unsigned int cau, unsigned int block,
			     unsigned int page, const u8 *data, const u8 *oob,
			     bool blank_check)
{
	struct h2fmi_raw_bus *b = h2fmi_raw_write_bus(raw, bus, cau, block, page);
	u32 row = block * raw->chip->pages_per_block + page;
	u8 meta[H2FMI_RAW_META_VALID_BYTES], back[H2FMI_RAW_META_BYTES];
	u8 status = 0, nand = 0;
	bool sent;
	int err;

	if (!b)
		return -EROFS;
	if (!data || !oob)
		return -EINVAL;
	apple_h2fmi_raw_whiten_meta(oob, meta, row);

	mutex_lock(&b->lock);
	if (blank_check) {
		err = h2fmi_raw_read_page_locked(raw, b, cau, row, b->verify,
						 back, &status);
		if (!err && status != PPN_ST_ERASED)
			err = -EEXIST;
		if (err)
			goto unlock;
	}
	if (b->faulted) {
		err = -EIO;
		goto unlock;
	}
	if (!(b->identified & BIT(cau))) {
		err = -ENODEV;
		goto unlock;
	}
	err = h2fmi_raw_acquire(raw, b);
	if (err)
		goto unlock;

	err = h2fmi_raw_program_seq(raw, b, cau, row, data, meta, &nand, &sent);
	if (err && !sent)
		h2fmi_raw_program_abort(raw, b, cau);
	else if (err)
		h2fmi_raw_write_recover(raw, b);
	if (err) {
		dev_err(raw->dev, "bus %u ce %u row %#x: program %s (%d)\n",
			bus, cau, row,
			sent ? "did not finish" : "given up before 10h", err);
		err = -ETIMEDOUT;
	}
	err = h2fmi_raw_write_done(raw, b, err);
	if (!err)
		err = apple_h2fmi_raw_nand_status_result(nand);
	if (err) {
		if (err != -ETIMEDOUT)
			dev_err(raw->dev, "bus %u ce %u row %#x: program failed, status %#x (%d)\n",
				bus, cau, row, nand, err);
		goto unlock;
	}

	/* The page has to read back as it was sent, through the read path. */
	err = h2fmi_raw_read_page_locked(raw, b, cau, row, b->verify, back,
					 &status);
	if (!err && (status != PPN_ST_GOOD ||
		     !apple_h2fmi_raw_page_matches(data, oob, b->verify, back)))
		err = -EIO;
unlock:
	mutex_unlock(&b->lock);
	return err;
}

static int h2fmi_raw_ppn_program_page(void *priv, unsigned int bus,
				      unsigned int cau, unsigned int block,
				      unsigned int page, const u8 *data,
				      const u8 *oob)
{
	return h2fmi_raw_program(priv, bus, cau, block, page, data, oob, true);
}

/* A page of a block the caller erased: not read blank first (apple-ppn.h). */
static int h2fmi_raw_ppn_program_erased_page(void *priv, unsigned int bus,
					     unsigned int cau,
					     unsigned int block,
					     unsigned int page, const u8 *data,
					     const u8 *oob)
{
	return h2fmi_raw_program(priv, bus, cau, block, page, data, oob, false);
}

static int h2fmi_raw_ppn_erase_block(void *priv, unsigned int bus,
				     unsigned int cau, unsigned int block)
{
	struct apple_h2fmi_raw *raw = priv;
	struct h2fmi_raw_bus *b = h2fmi_raw_write_bus(raw, bus, cau, block, 0);
	u32 row = block * raw->chip->pages_per_block;
	u8 nand = 0;
	int err;

	if (!b)
		return -EROFS;
	mutex_lock(&b->lock);
	if (b->faulted) {
		err = -EIO;
		goto unlock;
	}
	if (!(b->identified & BIT(cau))) {
		err = -ENODEV;
		goto unlock;
	}
	err = h2fmi_raw_acquire(raw, b);
	if (err)
		goto unlock;
	err = h2fmi_raw_erase_seq(raw, b, cau, row, &nand);
	if (err) {
		h2fmi_raw_write_recover(raw, b);
		dev_err(raw->dev, "bus %u ce %u block %u: erase did not finish (%d)\n",
			bus, cau, block, err);
		err = -ETIMEDOUT;
	}
	err = h2fmi_raw_write_done(raw, b, err);
	if (!err)
		err = apple_h2fmi_raw_nand_status_result(nand);
	if (err && err != -ETIMEDOUT)
		dev_err(raw->dev, "bus %u ce %u block %u: erase failed, status %#x (%d)\n",
			bus, cau, block, nand, err);
unlock:
	mutex_unlock(&b->lock);
	return err;
}

static const struct apple_ppn_ops h2fmi_raw_ppn_ops = {
	.read_page = h2fmi_raw_ppn_read_page,
	.read_pages = h2fmi_raw_ppn_read_pages,
};

/* Registered in place of the above only when loaded with write=1. */
static const struct apple_ppn_ops h2fmi_raw_ppn_write_ops = {
	.program_page = h2fmi_raw_ppn_program_page,
	.program_erased_page = h2fmi_raw_ppn_program_erased_page,
	.read_page = h2fmi_raw_ppn_read_page,
	.erase_block = h2fmi_raw_ppn_erase_block,
	.read_pages = h2fmi_raw_ppn_read_pages,
};

static int apple_h2fmi_raw_probe(struct platform_device *pdev)
{
	struct apple_h2fmi_raw *raw;
	struct apple_ppn provider = { };
	struct resource *pmgr_res;
	unsigned int bus, ce;
	bool have_ce_bitmap;
	u32 ce_bitmap = 0;
	int err;

	/*
	 * Which package a unit carries is not a property of the board: one
	 * model ships with several. Without apple,ce-bitmap the layout is
	 * the one of the package that answers on bus 0, CE 0 (below).
	 */
	have_ce_bitmap = of_property_present(pdev->dev.of_node,
					     "apple,ce-bitmap");
	if (have_ce_bitmap) {
		err = of_property_read_variable_u32_array(pdev->dev.of_node,
							  "apple,ce-bitmap",
							  &ce_bitmap, 1, 1);
		if (err != 1)
			return dev_err_probe(&pdev->dev,
					     err < 0 ? err : -EINVAL,
					     "invalid apple,ce-bitmap\n");
		if (!apple_h2fmi_raw_ce_bitmap_ok(ce_bitmap))
			return dev_err_probe(&pdev->dev, -EINVAL,
					     "unsupported apple,ce-bitmap 0x%x\n",
					     ce_bitmap);
	}

	raw = devm_kzalloc(&pdev->dev, sizeof(*raw), GFP_KERNEL);
	if (!raw)
		return -ENOMEM;
	raw->dev = &pdev->dev;
	raw->write = h2fmi_raw_write;
	platform_set_drvdata(pdev, raw);

	/*
	 * Map the PMGR FMI/BCH clock-gate status window without claiming the
	 * resource (PMGR owns the enclosing region) and verify all four gates
	 * are enabled before touching any H2FMI/FMC/ECC register.
	 */
	pmgr_res = platform_get_resource(pdev, IORESOURCE_MEM, 6);
	if (!pmgr_res || resource_size(pmgr_res) < H2FMI_RAW_PMGR_GATES * 4)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "missing PMGR clock-gate status reg window\n");
	raw->pmgr = devm_ioremap(&pdev->dev, pmgr_res->start,
				 resource_size(pmgr_res));
	if (!raw->pmgr)
		return -ENOMEM;

	err = h2fmi_raw_check_gates(raw);
	if (err)
		return dev_err_probe(&pdev->dev, err,
				     "PMGR FMI/BCH clock gates are off\n");

	for (bus = 0; bus < H2FMI_RAW_BUSES; bus++) {
		struct h2fmi_raw_bus *b = &raw->bus[bus];
		struct apple_h2fmi_raw_bus_state st;

		b->index = bus;
		mutex_init(&b->lock);
		if (raw->write) {
			b->verify = devm_kmalloc(&pdev->dev, H2FMI_RAW_DATA_BYTES,
						 GFP_KERNEL);
			if (!b->verify)
				return -ENOMEM;
		}

		b->fmi = devm_platform_ioremap_resource(pdev, bus * 3 + 0);
		if (IS_ERR(b->fmi))
			return PTR_ERR(b->fmi);
		b->fmc = devm_platform_ioremap_resource(pdev, bus * 3 + 1);
		if (IS_ERR(b->fmc))
			return PTR_ERR(b->fmc);
		b->ecc = devm_platform_ioremap_resource(pdev, bus * 3 + 2);
		if (IS_ERR(b->ecc))
			return PTR_ERR(b->ecc);

		h2fmi_raw_snapshot(b, &st);
		err = apple_h2fmi_raw_bus_preflight(&st);
		if (err)
			return dev_err_probe(&pdev->dev, err,
					     "bus %u is not in inherited SDR BCH-30 state (on %#x ce %#x cfg %#x pio %#x ecc %#x)\n",
					     bus, st.fmc_on, st.fmc_ce,
					     st.fmi_cfg, st.fmi_pio,
					     st.ecc_bits);
		b->cfg = st.fmi_cfg;
		b->pio = st.fmi_pio;
		b->ecc_bits = st.ecc_bits;
		b->if_ctrl = readl(b->fmc + H2FMI_RAW_FMC_IF_CTRL);
	}

	if (!have_ce_bitmap) {
		struct h2fmi_raw_bus *b = &raw->bus[0];

		mutex_lock(&b->lock);
		err = h2fmi_raw_read_id(raw, b, 0);
		mutex_unlock(&b->lock);
		if (err)
			return dev_err_probe(&pdev->dev, err,
					     "READ ID bus 0 ce 0 failed\n");
		ce_bitmap = raw->chip->ce_bitmap;
	}

	for (bus = 0; bus < H2FMI_RAW_BUSES; bus++) {
		struct h2fmi_raw_bus *b = &raw->bus[bus];

		b->ce_mask = apple_h2fmi_raw_bus_ces(ce_bitmap, bus);
		for (ce = 0; ce < H2FMI_RAW_CES_PER_BUS; ce++) {
			if (!(b->ce_mask & BIT(ce)))
				continue;
			mutex_lock(&b->lock);
			err = h2fmi_raw_read_id(raw, b, ce);
			mutex_unlock(&b->lock);
			if (err)
				return dev_err_probe(&pdev->dev, err,
						     "READ ID bus %u ce %u failed\n",
						     bus, ce);
		}
	}

	if (ce_bitmap != raw->chip->ce_bitmap)
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "apple,ce-bitmap 0x%x, but %s has 0x%x\n",
				     ce_bitmap, raw->chip->name,
				     raw->chip->ce_bitmap);

	provider.dev = &pdev->dev;
	provider.ops = raw->write ? &h2fmi_raw_ppn_write_ops : &h2fmi_raw_ppn_ops;
	provider.priv = raw;
	provider.buses = H2FMI_RAW_BUSES;
	provider.caus = raw->chip->ces_per_bus;
	provider.blocks = raw->chip->blocks_per_ce;
	provider.pages = raw->chip->pages_per_block;
	provider.page_size = H2FMI_RAW_DATA_BYTES;
	provider.oob_size = H2FMI_RAW_META_BYTES;
	provider.ftl = APPLE_PPN_FTL_YAFTL;

	raw->sftl = platform_device_register_data(&pdev->dev, "apple-sftl",
						  PLATFORM_DEVID_AUTO,
						  &provider, sizeof(provider));
	if (IS_ERR(raw->sftl))
		return dev_err_probe(&pdev->dev, PTR_ERR(raw->sftl),
				     "failed to register apple-sftl child\n");

	dev_info(&pdev->dev,
		 "bound %s raw MLC H2FMI (%u CEs %s %*ph, dual-bus PIO)\n",
		 raw->write ? "read-write (write=1)" : "read-only",
		 H2FMI_RAW_BUSES * raw->chip->ces_per_bus, raw->chip->name,
		 H2FMI_RAW_ID_BYTES, raw->chip->id);
	return 0;
}

static void apple_h2fmi_raw_remove(struct platform_device *pdev)
{
	struct apple_h2fmi_raw *raw = platform_get_drvdata(pdev);
	unsigned int bus;

	if (!raw)
		return;
	if (raw->sftl)
		platform_device_unregister(raw->sftl);
	for (bus = 0; bus < H2FMI_RAW_BUSES; bus++) {
		struct h2fmi_raw_bus *b = &raw->bus[bus];

		mutex_lock(&b->lock);
		if (!h2fmi_raw_check_gates(raw))
			h2fmi_raw_restore(b);
		mutex_unlock(&b->lock);
	}
}

static const struct of_device_id apple_h2fmi_raw_of_match[] = {
	{ .compatible = "apple,s5l8940x-raw-fmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_h2fmi_raw_of_match);

static struct platform_driver apple_h2fmi_raw_driver = {
	.probe = apple_h2fmi_raw_probe,
	.remove = apple_h2fmi_raw_remove,
	.driver = {
		.name = "apple-h2fmi-raw",
		.of_match_table = apple_h2fmi_raw_of_match,
	},
};
module_platform_driver(apple_h2fmi_raw_driver);

MODULE_DESCRIPTION("Apple S5L8940X raw MLC H2FMI driver");
MODULE_LICENSE("GPL");

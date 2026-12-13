// SPDX-License-Identifier: GPL-2.0-only
#include "apple_h2fmi_raw_ro.h"

#ifdef __KERNEL__
#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#else
#include <errno.h>
#include <string.h>
#endif

#define K93_READ_RECIPES(X) \
	X(K93_READ_ID,     0x90, false, 0x00) \
	X(K93_READ_PAGE,   0x00, true,  0x30) \
	X(K93_READ_STATUS, 0x70, false, 0x00)

#define K93_ASSERT_RECIPE(kind, setup, pair, confirm)                       \
	_Static_assert(((kind) == K93_READ_ID && (setup) == 0x90 &&          \
			!(pair) && (confirm) == 0) ||                         \
		       ((kind) == K93_READ_PAGE && (setup) == 0x00 &&       \
			(pair) && (confirm) == 0x30) ||                       \
		       ((kind) == K93_READ_STATUS && (setup) == 0x70 &&     \
			!(pair) && (confirm) == 0), "Non-read NAND recipe");
K93_READ_RECIPES(K93_ASSERT_RECIPE)
#undef K93_ASSERT_RECIPE

#define K93_RECIPE(kind, setup, pair, confirm) \
	[kind] = {kind, setup, confirm, pair},
static const struct k93_command k93_read_commands[] = {
	K93_READ_RECIPES(K93_RECIPE)
};
#undef K93_RECIPE
#undef K93_READ_RECIPES

static const struct k93_command *find_command(k93_u8 setup, bool has_confirm,
					      k93_u8 confirm)
{
	size_t i;

	for (i = 0; i < sizeof(k93_read_commands) / sizeof(k93_read_commands[0]); i++) {
		const struct k93_command *command = &k93_read_commands[i];

		if (setup == command->setup && has_confirm == command->has_confirm &&
		    confirm == command->confirm)
			return command;
	}
	return NULL;
}

int k93_check_command(k93_u8 setup, bool has_confirm, k93_u8 confirm)
{
	return find_command(setup, has_confirm, confirm) ? 0 : -EPERM;
}

int k93_check_ce(k93_u32 bitmap, struct k93_target target)
{
	if (target.bus >= K93_BUSES || target.ce >= K93_CES_PER_BUS)
		return -ENODEV;

	if (!(bitmap & (1U << (target.bus * K93_CES_PER_BUS + target.ce))))
		return -ENODEV;

	return 0;
}

int k93_validate_id(const k93_u8 *id, size_t len)
{
	static const k93_u8 toshiba[K93_ID_BYTES] = { 0x98, 0xe7, 0x94, 0x32 };

	if (!id || len != sizeof(toshiba))
		return -EINVAL;
	return memcmp(id, toshiba, sizeof(toshiba)) ? -ENODEV : 0;
}

int k93_validate_geometry(const struct k93_geometry *g)
{
	if (!g)
		return -EINVAL;
	if (g->ppn || g->toggle || g->buses != K93_BUSES ||
	    g->ce_bitmap != K93_CE_BITMAP || g->banks_per_ce != K93_BANKS_PER_CE ||
	    g->blocks_per_ce != K93_BLOCKS_PER_CE ||
	    g->pages_per_block != K93_PAGES_PER_BLOCK ||
	    g->data_bytes != K93_DATA_BYTES || g->spare_bytes != K93_SPARE_BYTES ||
	    g->ecc_strength != K93_BCH_STRENGTH ||
	    g->ecc_threshold != K93_BCH_THRESHOLD || !g->metadata_whitening ||
	    g->meta_bytes != K93_META_BYTES ||
	    g->meta_valid_bytes != K93_META_VALID_BYTES ||
	    g->read_setup != 3 || g->read_hold != 1 || g->read_dccycle != 2)
		return -ENODEV;
	return 0;
}

int k93_nand_init(struct k93_nand *nand, const struct k93_geometry *geometry,
		  const struct k93_bus_ops *ops, void *ctx)
{
	int err = k93_validate_geometry(geometry);

	if (err)
		return err;
	if (!nand || !ops || !ops->acquire_clocks || !ops->release_clocks ||
	    !ops->transfer)
		return -EINVAL;

	memset(nand, 0, sizeof(*nand));
	nand->ops = ops;
	nand->ctx = ctx;
	nand->ce_bitmap = geometry->ce_bitmap;
#ifdef __KERNEL__
	mutex_init(&nand->lock);
#endif
	return 0;
}

static int callback_error(int result)
{
	return result > 0 ? -EIO : result;
}

static int run_read(struct k93_nand *nand, struct k93_target target,
		    k93_u8 setup, bool has_confirm, k93_u8 confirm,
		    k93_u32 row, k93_u8 *id_or_status, struct k93_page *output,
		    struct k93_ecc_result *ecc)
{
	const struct k93_command *command = find_command(setup, has_confirm, confirm);
	enum k93_read_kind kind;
	const struct k93_bus_ops *ops;
	struct k93_ecc_result result = { 0 };
	unsigned int bit;
	k93_u8 small[K93_ID_BYTES] = { 0 };
	int err;

	if (!command)
		return -EPERM;
	if (!nand || !nand->ops)
		return -EINVAL;
	err = k93_check_ce(nand->ce_bitmap, target);
	if (err)
		return err;

	ops = nand->ops;
	bit = 1U << (target.bus * K93_CES_PER_BUS + target.ce);
	kind = command->kind;
	switch (kind) {
	case K93_READ_ID:
		break;
	case K93_READ_PAGE:
		if (!output || !ecc ||
		    row >= K93_BLOCKS_PER_CE * K93_PAGES_PER_BLOCK)
			return -EINVAL;
		if (!ops->correct_bch30 || !ops->unwhiten_metadata)
			return -EOPNOTSUPP;
		break;
	case K93_READ_STATUS:
		if (!id_or_status)
			return -EINVAL;
		break;
	default:
		return -EPERM;
	}

#ifdef __KERNEL__
	mutex_lock(&nand->lock);
#endif
	if (nand->faulted) {
		err = -EIO;
		goto unlock;
	}
	if (kind == K93_READ_ID)
		nand->identified &= ~bit;
	else if (!(nand->identified & bit)) {
		err = -ENODEV;
		goto unlock;
	}

	err = callback_error(ops->acquire_clocks(nand->ctx));
	if (err)
		goto unlock;

	if (kind == K93_READ_PAGE) {
		/*
		 * Straight into the caller's page: transfer fills all of data[].
		 * spare[] and metadata[] start zeroed as before. Any error is
		 * zeroed by k93_nand_read_page(), so no partial data survives.
		 */
		struct k93_page *page = output;

		memset(page->spare, 0, sizeof(page->spare));
		memset(page->metadata, 0, sizeof(page->metadata));
		err = callback_error(ops->transfer(nand->ctx, target, command, row,
					   page->data, sizeof(page->data),
					   page->spare, sizeof(page->spare)));
		if (!err)
			err = callback_error(ops->correct_bch30(nand->ctx, target,
							      row, page, &result));
		if (!err && result.max_step_bitflips > K93_BCH_STRENGTH)
			err = -EBADMSG;
		if (!err && (result.total_bitflips < result.max_step_bitflips ||
			     result.total_bitflips > 8 * (K93_DATA_BYTES + K93_SPARE_BYTES) ||
			     (!result.max_step_bitflips && result.total_bitflips)))
			err = -EIO;
		if (!err)
			err = callback_error(ops->unwhiten_metadata(nand->ctx,
								 target, row, page));
	} else {
		size_t len = kind == K93_READ_ID ? K93_ID_BYTES : 1;

		err = callback_error(ops->transfer(nand->ctx, target, command, 0,
						  small, len, NULL, 0));
	}

	ops->release_clocks(nand->ctx);
	/* A timed-out transaction can leave the controller in an unknown phase. */
	if (err == -ETIMEDOUT || err == -EIO)
		nand->faulted = true;
	if (err)
		goto unlock;

	switch (kind) {
	case K93_READ_ID:
		err = k93_validate_id(small, sizeof(small));
		if (!err)
			nand->identified |= bit;
		break;
	case K93_READ_PAGE:
		*ecc = result;
		break;
	case K93_READ_STATUS:
		*id_or_status = small[0];
		break;
	}
unlock:
#ifdef __KERNEL__
	mutex_unlock(&nand->lock);
#endif
	return err;
}

/* Host tests can drive the very same preflight used by the typed API. */
#ifndef __KERNEL__
int k93_test_refused_command(struct k93_nand *nand, k93_u8 setup,
			     bool has_confirm, k93_u8 confirm)
{
	return run_read(nand, (struct k93_target){0, 0}, setup, has_confirm,
			confirm, 0, NULL, NULL, NULL);
}
#endif

int k93_nand_read_id(struct k93_nand *nand, struct k93_target target)
{
	return run_read(nand, target, 0x90, false, 0, 0, NULL, NULL, NULL);
}

int k93_nand_read_status(struct k93_nand *nand, struct k93_target target,
			 k93_u8 *status)
{
	return run_read(nand, target, 0x70, false, 0, 0, status, NULL, NULL);
}

/*
 * Every error return, from the argument checks to a timed-out transfer,
 * leaves a non-NULL output page all zero, so no stale or partial data
 * survives. The success path does not pay for a whole-page memset.
 */
int k93_nand_read_page(struct k93_nand *nand, struct k93_target target,
		       k93_u32 row, struct k93_page *output,
		       struct k93_ecc_result *ecc)
{
	int err = run_read(nand, target, 0x00, true, 0x30, row, NULL, output, ecc);

	if (err && output)
		memset(output, 0, sizeof(*output));
	return err;
}

enum k93_ecc_sector_state k93_decode_ecc_sector(k93_u32 word,
						unsigned int *flips)
{
	if (flips)
		*flips = 0;
	if (word & 0x2U)
		return (word & 0x3f00U) > 0x200U ? K93_ECC_EMPTY_DIRTY :
						   K93_ECC_EMPTY_CLEAN;
	if (word & 0x5U)
		return (word & 0x4U) ? K93_ECC_FAIL : K93_ECC_UECC;
	if (flips)
		*flips = (word >> 16) & 0x1fU;
	return K93_ECC_OK;
}

/*
 * Metadata whitening words: word i is the LCG x = 0x19660d * x + 0x3c6ef35f
 * advanced 763 * (i + 1) steps from 0x50f4546a. Constant data needs no
 * runtime initialization or locking; the host test recomputes all 256.
 */
static const k93_u32 k93_meta_lcg_table[256] = {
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

void k93_unwhiten_meta_10(k93_u8 meta[K93_META_BYTES], k93_u32 row)
{
	unsigned int i;

	if (!meta)
		return;
	meta[10] = 0xff;
	meta[11] = 0xff;
	for (i = 0; i < 3; i++) {
		k93_u32 w = (k93_u32)meta[i * 4] |
			    ((k93_u32)meta[i * 4 + 1] << 8) |
			    ((k93_u32)meta[i * 4 + 2] << 16) |
			    ((k93_u32)meta[i * 4 + 3] << 24);
		w ^= k93_meta_lcg_table[(i + row) & 0xffU];
		meta[i * 4] = w & 0xffU;
		meta[i * 4 + 1] = (w >> 8) & 0xffU;
		meta[i * 4 + 2] = (w >> 16) & 0xffU;
		meta[i * 4 + 3] = (w >> 24) & 0xffU;
	}
}

void k93_lfsr_iv_0x80000061(k93_u32 row, k93_u8 iv[16])
{
	k93_u32 x = row;
	unsigned int i;

	if (!iv)
		return;
	for (i = 0; i < 4; i++) {
		x = (x & 1U) ? ((x >> 1) ^ 0x80000061U) : (x >> 1);
		iv[i * 4] = x & 0xffU;
		iv[i * 4 + 1] = (x >> 8) & 0xffU;
		iv[i * 4 + 2] = (x >> 16) & 0xffU;
		iv[i * 4 + 3] = (x >> 24) & 0xffU;
	}
}

/* Each FMC_CMD word is a closed read recipe: setup | confirm << 8. */
_Static_assert(K93_FMC_CMD_READ_PAGE == (0x00U | (0x30U << 8)), "READ PAGE word");
_Static_assert(K93_FMC_CMD_READ_ID == 0x90U && K93_FMC_CMD_READ_STATUS == 0x70U &&
	       K93_FMC_CMD_READ_MODE == 0x00U, "Read-only FMC_CMD words");

int k93_live_gate(bool live_param, bool machine_k93ap)
{
	return live_param && machine_k93ap ? 0 : -ENODEV;
}

int k93_pmgr_gates_on(const k93_u32 gates[K93_PMGR_GATES])
{
	unsigned int i;

	if (!gates)
		return -EINVAL;
	for (i = 0; i < K93_PMGR_GATES; i++)
		if (((gates[i] >> 4) & 0xfU) != 0xfU)
			return -ENODEV;
	return 0;
}

int k93_bus_preflight(const struct k93_bus_state *state)
{
	if (!state)
		return -EINVAL;
	if (state->fmc_on != 1 || state->fmc_ce != 0 ||
	    state->fmi_cfg != K93_FMI_CONFIG_BCH30 ||
	    state->fmi_pio != K93_FMI_PIO_CONFIG_8X1024_M10 ||
	    state->ecc_bits != K93_ECC_BITS_INHERITED)
		return -ENODEV;
	return 0;
}

int k93_fmc_cmd_allowed(k93_u32 cmd)
{
	return K93_FMC_CMD_OK(cmd) ? 0 : -EPERM;
}

int k93_fmc_rw_ctrl_allowed(k93_u32 value)
{
	return K93_FMC_RW_OK(value) ? 0 : -EPERM;
}

int k93_fmc_reg_writable(k93_u32 offset)
{
	return K93_FMC_REG_OK(offset) ? 0 : -EPERM;
}

int k93_ecc_page_result(const k93_u32 sectors[K93_ECC_SECTORS],
			struct k93_ecc_result *ecc)
{
	unsigned int i, flips, empty = 0;

	if (!sectors || !ecc)
		return -EINVAL;
	ecc->max_step_bitflips = 0;
	ecc->total_bitflips = 0;
	for (i = 0; i < K93_ECC_SECTORS; i++) {
		switch (k93_decode_ecc_sector(sectors[i], &flips)) {
		case K93_ECC_OK:
			if (flips > ecc->max_step_bitflips)
				ecc->max_step_bitflips = flips;
			ecc->total_bitflips += flips;
			break;
		case K93_ECC_EMPTY_CLEAN:
		case K93_ECC_EMPTY_DIRTY:
			empty++;
			break;
		default:
			return -EBADMSG;
		}
	}
	/* Erased pages are reported as such; a partly erased page is corrupt. */
	if (empty == K93_ECC_SECTORS) {
		ecc->max_step_bitflips = 0;
		ecc->total_bitflips = 0;
		return -ENODATA;
	}
	return empty ? -EBADMSG : 0;
}

#ifdef __KERNEL__
EXPORT_SYMBOL_GPL(k93_check_ce);
EXPORT_SYMBOL_GPL(k93_nand_read_page);
EXPORT_SYMBOL_GPL(k93_decode_ecc_sector);
EXPORT_SYMBOL_GPL(k93_unwhiten_meta_10);
EXPORT_SYMBOL_GPL(k93_lfsr_iv_0x80000061);

/*
 * Live K93AP read-only binding. Fail-closed: module init returns -ENODEV
 * unless loaded with k93_ro_live=1 on an apple,k93ap root. The sequences
 * below are the live Stage R1 (READ ID) and Stage R2 (BCH-30 page read)
 * register programs, unchanged. No NAND program, erase, reset or
 * set-feature opcode can be loaded into FMC_CMD.
 */
/* readsl() stores raw FIFO words: the byte order below needs little endian. */
#ifdef CONFIG_CPU_BIG_ENDIAN
#error "apple_h2fmi_raw_ro: FMI_DATA drain assumes a little-endian kernel"
#endif

static bool k93_ro_live;
module_param(k93_ro_live, bool, 0444);
MODULE_PARM_DESC(k93_ro_live, "Bind the read-only K93AP NAND transport (default off)");

#define K93_PMGR_BASE	0x3f101000UL
static const u32 k93_pmgr_gate_offsets[K93_PMGR_GATES] = { 0x0c4, 0x0c8, 0x0cc, 0x0d0 };
static const resource_size_t k93_bus_mmio[K93_BUSES][3] = {
	{ 0x31200000, 0x31240000, 0x31280000 },
	{ 0x31300000, 0x31340000, 0x31380000 },
};
#define K93_MMIO_BYTES	0x1000

enum {
	K93_FMI_CFG = 0x00,
	K93_FMI_CTRL = 0x04,
	K93_FMI_ECC_BUSY = 0x08,
	K93_FMI_STATUS = 0x0c,
	K93_FMI_INT_EN = 0x10,
	K93_FMI_DATA = 0x14,
	K93_FMI_META = 0x18,
	K93_FMI_DMA_STATUS = 0x1c,
	K93_FMI_PIO = 0x34,
	K93_ECC_BITS = 0x08,
	K93_ECC_SECTOR = 0x0c,
	K93_ECC_SUMMARY = 0x10,
};

struct k93_live_bus {
	void __iomem *fmi, *fmc, *ecc;
	unsigned int index;
	u32 cfg, pio, ecc_bits, if_ctrl;
	u32 sectors[K93_ECC_SECTORS];
	struct k93_nand nand;
};

struct k93_live_h2fmi {
	struct platform_device *pdev;
	void __iomem *pmgr;
	struct k93_live_bus bus[K93_BUSES];
};

static struct k93_live_h2fmi *k93_h2fmi;

static const struct k93_geometry k93_live_geometry = {
	.buses = K93_BUSES, .ce_bitmap = K93_CE_BITMAP,
	.banks_per_ce = K93_BANKS_PER_CE, .blocks_per_ce = K93_BLOCKS_PER_CE,
	.pages_per_block = K93_PAGES_PER_BLOCK, .data_bytes = K93_DATA_BYTES,
	.spare_bytes = K93_SPARE_BYTES, .ecc_strength = K93_BCH_STRENGTH,
	.ecc_threshold = K93_BCH_THRESHOLD, .meta_bytes = K93_META_BYTES,
	.meta_valid_bytes = K93_META_VALID_BYTES, .metadata_whitening = true,
	.read_setup = 3, .read_hold = 1, .read_dccycle = 2,
};

/* Compile-time + run-time refusal of every non-read FMC store. */
#define k93_fmc_set(b, off, val) do {					\
	BUILD_BUG_ON(!K93_FMC_REG_OK(off));				\
	if (!k93_fmc_reg_writable(off))					\
		writel((val), (b)->fmc + (off));			\
} while (0)

/*
 * Phase 2S: the same allowlisted store without the leading __iowmb() (a
 * dsb st plus a PL310 outer_sync). Only for setup and acknowledge stores
 * inside a read transaction (address, counts, masks, interrupt enables,
 * status acks). Every such store is followed by a full writel() trigger
 * (FMC_CMD, FMC_RW_CTRL or FMI_CTRL) whose barrier orders it first. Never
 * FMC_CE_CTRL, and never used by k93_live_restore() or READ ID.
 */
#define k93_fmc_set_relaxed(b, off, val) do {				\
	BUILD_BUG_ON(!K93_FMC_REG_OK(off));				\
	BUILD_BUG_ON((off) == K93_FMC_CE_CTRL);				\
	if (!k93_fmc_reg_writable(off))					\
		writel_relaxed((val), (b)->fmc + (off));		\
} while (0)

#define k93_fmc_cmd(b, cmd) ({						\
	BUILD_BUG_ON(!K93_FMC_CMD_OK(cmd));				\
	k93_fmc_cmd_checked((b), (cmd));				\
})

#define k93_fmc_trigger(b, rw) ({					\
	BUILD_BUG_ON(!K93_FMC_RW_OK(rw));				\
	k93_fmc_trigger_checked((b), (rw));				\
})

static int k93_fmc_cmd_checked(struct k93_live_bus *b, u32 cmd)
{
	int err = k93_fmc_cmd_allowed(cmd);

	if (!err)
		writel(cmd, b->fmc + K93_FMC_CMD);
	return err;
}

static int k93_fmc_trigger_checked(struct k93_live_bus *b, u32 rw)
{
	int err = k93_fmc_rw_ctrl_allowed(rw);

	if (!err)
		writel(rw, b->fmc + K93_FMC_RW_CTRL);
	return err;
}

static void k93_fmi_set(struct k93_live_bus *b, u32 off, u32 val)
{
	writel(val, b->fmi + off);
}

static void k93_ecc_set(struct k93_live_bus *b, u32 off, u32 val)
{
	writel(val, b->ecc + off);
}

/* Setup stores of a page read only; see k93_fmc_set_relaxed(). */
static void k93_fmi_set_relaxed(struct k93_live_bus *b, u32 off, u32 val)
{
	writel_relaxed(val, b->fmi + off);
}

static void k93_ecc_set_relaxed(struct k93_live_bus *b, u32 off, u32 val)
{
	writel_relaxed(val, b->ecc + off);
}

/* One ordered read first: a ready register costs no ktime_get(). */
static int k93_poll(void __iomem *reg, u32 mask, u32 want, unsigned int timeout_us)
{
	u32 val = readl(reg);

	if ((val & mask) == want)
		return 0;
	return readl_poll_timeout(reg, val, (val & mask) == want, 0, timeout_us);
}

/* Ordered: used by k93_live_restore() and READ ID. */
static void k93_clear(struct k93_live_bus *b)
{
	k93_fmc_set(b, K93_FMC_INT_EN, 0);
	k93_fmi_set(b, K93_FMI_INT_EN, 0);
	k93_fmc_set(b, K93_FMC_STATUS, 0x31ffff);
	k93_fmi_set(b, K93_FMI_STATUS, 0x10f);
}

/* Same four stores inside a page read, ordered by the next trigger. */
static void k93_clear_relaxed(struct k93_live_bus *b)
{
	k93_fmc_set_relaxed(b, K93_FMC_INT_EN, 0);
	k93_fmi_set_relaxed(b, K93_FMI_INT_EN, 0);
	k93_fmc_set_relaxed(b, K93_FMC_STATUS, 0x31ffff);
	k93_fmi_set_relaxed(b, K93_FMI_STATUS, 0x10f);
}

/* Stage R2 issue_cmd1(): one allowlisted opcode, no address cycles. */
#define k93_cmd1(b, cmd) ({						\
	int __err = k93_fmc_cmd((b), (cmd));				\
	if (!__err)							\
		__err = k93_fmc_trigger((b), 0x01);			\
	if (!__err)							\
		__err = k93_poll((b)->fmc + K93_FMC_STATUS, 0x01, 0x01, 200000); \
	if (!__err)							\
		k93_fmc_set_relaxed((b), K93_FMC_STATUS, 0x01);		\
	__err;								\
})

static void k93_snapshot(struct k93_live_bus *b, struct k93_bus_state *state)
{
	state->fmc_on = readl(b->fmc + K93_FMC_ON);
	state->fmc_ce = readl(b->fmc + K93_FMC_CE_CTRL);
	state->fmi_cfg = readl(b->fmi + K93_FMI_CFG);
	state->fmi_pio = readl(b->fmi + K93_FMI_PIO);
	state->ecc_bits = readl(b->ecc + K93_ECC_BITS);
}

static int k93_live_gates(void)
{
	u32 gates[K93_PMGR_GATES];
	unsigned int i;

	for (i = 0; i < K93_PMGR_GATES; i++)
		gates[i] = readl(k93_h2fmi->pmgr + k93_pmgr_gate_offsets[i]);
	return k93_pmgr_gates_on(gates);
}

/* The inherited SDR state must be exactly what iBoot left before each op. */
static int k93_live_acquire(void *ctx)
{
	struct k93_live_bus *b = ctx;
	struct k93_bus_state state;
	int err = k93_live_gates();

	if (err)
		return err;
	k93_snapshot(b, &state);
	if (k93_bus_preflight(&state) || state.fmi_cfg != b->cfg ||
	    state.fmi_pio != b->pio || state.ecc_bits != b->ecc_bits ||
	    readl(b->fmc + K93_FMC_IF_CTRL) != b->if_ctrl)
		return -ENODEV;
	return 0;
}

/* Stage R1/R2 finally: block. Runs after every transaction. */
static void k93_live_restore(struct k93_live_bus *b)
{
	k93_fmc_set(b, K93_FMC_CE_CTRL, 0);
	/*
	 * With CE deasserted, park FMC_CMD at 00h so no 90h/70h/30h byte is
	 * left latched. Only a register store: no RW_CTRL trigger, no bus cycle.
	 */
	(void)k93_fmc_cmd(b, K93_FMC_CMD_READ_MODE);
	k93_fmi_set(b, K93_FMI_CTRL, 6);
	k93_clear(b);
	k93_fmi_set(b, K93_FMI_CFG, b->cfg);
	k93_fmi_set(b, K93_FMI_PIO, b->pio);
	k93_ecc_set(b, K93_ECC_BITS, b->ecc_bits);
}

static void k93_live_release(void *ctx)
{
	k93_live_restore(ctx);
}

static void k93_put_le32(u8 *out, u32 value)
{
	out[0] = value & 0xff;
	out[1] = (value >> 8) & 0xff;
	out[2] = (value >> 16) & 0xff;
	out[3] = (value >> 24) & 0xff;
}

/* Stage R1 read_id_one(). */
static int k93_live_id(struct k93_live_bus *b, unsigned int ce, u8 *id)
{
	u32 first;
	int err;

	k93_fmc_set(b, K93_FMC_CE_CTRL, BIT(ce));
	k93_clear(b);
	err = k93_fmc_cmd(b, K93_FMC_CMD_READ_ID);
	if (err)
		return err;
	k93_fmc_set(b, K93_FMC_ADDR0, 0);
	k93_fmc_set(b, K93_FMC_ADDR_NUM, 0);
	err = k93_fmc_trigger(b, 0x09);
	if (!err)
		err = k93_poll(b->fmc + K93_FMC_STATUS, 0x09, 0x09, 100000);
	if (err)
		return err;
	k93_fmc_set(b, K93_FMC_STATUS, 0x09);
	k93_fmi_set(b, K93_FMI_CFG, 0);
	k93_fmi_set(b, K93_FMI_PIO, (8 << 8) | 1);
	k93_fmi_set(b, K93_FMI_CTRL, 3);
	err = k93_poll(b->fmi + K93_FMI_STATUS, 0x02, 0x02, 100000);
	if (err)
		return err;
	first = readl(b->fmi + K93_FMI_DATA);
	(void)readl(b->fmi + K93_FMI_DATA);
	k93_fmi_set(b, K93_FMI_STATUS, 0x10f);
	k93_put_le32(id, first);
	return 0;
}

/* Stage R2 issue_read_array_and_wait_ready(), split so dual-bus can overlap tR. */
static int k93_live_array_start(struct k93_live_bus *b, unsigned int ce, u32 row)
{
	int err;

	k93_fmc_set(b, K93_FMC_CE_CTRL, BIT(ce));
	k93_ecc_set_relaxed(b, K93_ECC_SECTOR, 1);
	k93_ecc_set_relaxed(b, K93_ECC_SUMMARY, 0x1a8);
	k93_clear_relaxed(b);
	k93_fmc_set_relaxed(b, K93_FMC_ADDR1, (row >> 16) & 0xff);
	k93_fmc_set_relaxed(b, K93_FMC_ADDR0,
			    ((row & 0xff) << 16) | (((row >> 8) & 0xff) << 24));
	k93_fmc_set_relaxed(b, K93_FMC_ADDR_NUM, 4);
	err = k93_fmc_cmd(b, K93_FMC_CMD_READ_PAGE);
	if (!err)
		err = k93_fmc_trigger(b, 0x0b);
	if (!err)
		err = k93_poll(b->fmc + K93_FMC_STATUS, 0x0b, 0x0b, 200000);
	if (err)
		return err;
	k93_fmc_set_relaxed(b, K93_FMC_STATUS, 0x0b);

	k93_fmc_set_relaxed(b, K93_FMC_STATUS_MASK, 0x4040);
	err = k93_cmd1(b, K93_FMC_CMD_READ_STATUS);
	if (err)
		return err;
	k93_clear_relaxed(b);
	k93_fmc_set_relaxed(b, K93_FMC_DATA_NUM, 0);
	k93_fmc_set_relaxed(b, K93_FMC_INT_EN, 0x20);
	return k93_fmc_trigger(b, 0x50);
}

static int k93_live_array_finish(struct k93_live_bus *b)
{
	int err;

	err = k93_poll(b->fmi + K93_FMI_STATUS, 0x100, 0x100, 500000);
	if (err)
		return err;
	(void)readl(b->fmc + K93_FMC_NAND_STATUS);
	k93_fmi_set_relaxed(b, K93_FMI_STATUS, 0x100);
	err = k93_fmc_trigger(b, 0x00);
	if (err)
		return err;
	k93_clear_relaxed(b);
	return k93_cmd1(b, K93_FMC_CMD_READ_MODE);
}

static void k93_live_pio_start(struct k93_live_bus *b)
{
	k93_clear_relaxed(b);
	k93_fmi_set_relaxed(b, K93_FMI_CFG, b->cfg);
	k93_fmi_set_relaxed(b, K93_FMI_PIO, b->pio);
	k93_fmi_set(b, K93_FMI_CTRL, 3);
}

/*
 * Relaxed: FMI_DMA_STATUS and FMI_DATA are in the same FMI window, and
 * Device reads to one peripheral complete in program order, so the FIFO
 * words read after a ready status are never read ahead of it.
 */
static int k93_fifo_ready(struct k93_live_bus *b, unsigned int timeout_us)
{
	u32 val;

	if (readl_relaxed(b->fmi + K93_FMI_DMA_STATUS) & 0x18)
		return 0;
	return readl_poll_timeout(b->fmi + K93_FMI_DMA_STATUS, val, val & 0x18,
				  0, timeout_us);
}

static u32 k93_live_meta_ready(const struct k93_live_bus *b)
{
	u32 st = readl(b->fmi + K93_FMI_STATUS) & 0x02u;

	if (st)
		return st;
	return readl(b->fmi + K93_FMI_DMA_STATUS) & 0x180u;
}

static int k93_live_drain_sector(struct k93_live_bus *b, u8 *dst)
{
	unsigned int word;
	int err;

	err = k93_fifo_ready(b, 300000);
	if (err)
		return err;
	for (word = 0; word < 256; word += 8) {
		err = k93_fifo_ready(b, 200000);
		if (err)
			return err;
		readsl(b->fmi + K93_FMI_DATA, dst + word * 4, 8);
	}
	return 0;
}

static int k93_live_page_finish(struct k93_live_bus *b, u8 *meta)
{
	unsigned int i;
	u32 val;
	int err;

	/*
	 * The three Stage R2 settle waits, same conditions and 200 ms bounds.
	 * Stage R2 only stopped waiting on expiry; here an expiry fails the
	 * read with -ETIMEDOUT, so callers zero the page and latch the bus fault.
	 */
	err = read_poll_timeout(k93_live_meta_ready, val, val != 0, 0, 200000, false, b);
	if (err)
		return err;
	for (i = 0; i < K93_META_VALID_BYTES; i++)
		meta[i] = readb_relaxed(b->fmi + K93_FMI_META);
	err = readl_poll_timeout(b->fmi + K93_FMI_STATUS, val, val & 0x02, 0, 200000);
	if (err)
		return err;
	err = readl_poll_timeout(b->fmi + K93_FMI_ECC_BUSY, val, !(val & 0x04), 0, 200000);
	if (err)
		return err;

	val = readl(b->ecc + K93_ECC_SUMMARY);
	k93_ecc_set(b, K93_ECC_SUMMARY, val);
	for (i = 0; i < K93_ECC_SECTORS; i++)
		b->sectors[i] = readl_relaxed(b->ecc + K93_ECC_SECTOR);
	rmb();
	return 0;
}

/* Stage R2 read_bch30_page(): 8 x 1024 B PIO through inherited BCH-30. */
static int k93_live_page(struct k93_live_bus *b, unsigned int ce, u32 row,
			 u8 *data, u8 *meta)
{
	unsigned int sector;
	int err;

	err = k93_live_array_start(b, ce, row);
	if (!err)
		err = k93_live_array_finish(b);
	if (err)
		return err;
	k93_live_pio_start(b);

	for (sector = 0; sector < K93_ECC_SECTORS; sector++) {
		err = k93_live_drain_sector(b, data + sector * 1024);
		if (err)
			return err;
	}
	rmb();
	return k93_live_page_finish(b, meta);
}

static int k93_live_transfer(void *ctx, struct k93_target target,
			     const struct k93_command *command, k93_u32 row,
			     k93_u8 *data, size_t data_len, k93_u8 *spare,
			     size_t spare_len)
{
	struct k93_live_bus *b = ctx;

	if (target.bus != b->index || !command || !data)
		return -EINVAL;
	switch (command->kind) {
	case K93_READ_ID:
		if (data_len != K93_ID_BYTES || spare || spare_len)
			return -EINVAL;
		return k93_live_id(b, target.ce, data);
	case K93_READ_PAGE:
		if (data_len != K93_DATA_BYTES || !spare ||
		    spare_len < K93_META_VALID_BYTES)
			return -EINVAL;
		memset(b->sectors, 0, sizeof(b->sectors));
		/* Raw whitened metadata travels in spare[0..9]. */
		return k93_live_page(b, target.ce, row, data, spare);
	default:
		return -EOPNOTSUPP;
	}
}

static int k93_live_bch30(void *ctx, struct k93_target target, k93_u32 row,
			  struct k93_page *page, struct k93_ecc_result *ecc)
{
	struct k93_live_bus *b = ctx;

	(void)target;
	(void)row;
	(void)page;
	return k93_ecc_page_result(b->sectors, ecc);
}

static int k93_live_unwhiten(void *ctx, struct k93_target target, k93_u32 row,
			     struct k93_page *page)
{
	(void)ctx;
	(void)target;
	memcpy(page->metadata, page->spare, K93_META_VALID_BYTES);
	k93_unwhiten_meta_10(page->metadata, row);
	return 0;
}

static const struct k93_bus_ops k93_live_ops = {
	.acquire_clocks = k93_live_acquire,
	.release_clocks = k93_live_release,
	.transfer = k93_live_transfer,
	.correct_bch30 = k93_live_bch30,
	.unwhiten_metadata = k93_live_unwhiten,
};

struct device *k93_live_device(void)
{
	return k93_h2fmi ? &k93_h2fmi->pdev->dev : NULL;
}
EXPORT_SYMBOL_GPL(k93_live_device);

/*
 * Serialized per bus by that bus's k93_nand mutex, so callers must be able
 * to sleep: module init and the BLK_MQ_F_BLOCKING queue_rq of
 * apple_vsvfl_yaftl_ro are the only callers, and neither is atomic. The
 * register polls inside busy-wait (readl_poll_timeout, sleep_us = 0, so no
 * might_sleep) for at most 0.5 s each; tR is tens of microseconds and a
 * sleeping poll would add a scheduler wakeup to every page. The FTL calls
 * cond_resched() between pages, which keeps CONFIG_PREEMPT_NONE=y clear
 * of soft lockups.
 */
int k93_live_read_target(struct k93_target target, k93_u32 row,
			 struct k93_page *page, struct k93_ecc_result *ecc)
{
	might_sleep();
	if (!k93_h2fmi || target.bus >= K93_BUSES)
		return -ENODEV;
	return k93_nand_read_page(&k93_h2fmi->bus[target.bus].nand, target, row,
				  page, ecc);
}
EXPORT_SYMBOL_GPL(k93_live_read_target);

static int k93_live_validate_ecc(const struct k93_live_bus *b,
				 struct k93_ecc_result *ecc_out)
{
	struct k93_ecc_result res = { 0 };
	int err = k93_ecc_page_result(b->sectors, &res);

	if (err)
		return err;
	if (res.max_step_bitflips > K93_BCH_STRENGTH)
		return -EBADMSG;
	if (res.total_bitflips < res.max_step_bitflips ||
	    res.total_bitflips > 8 * (K93_DATA_BYTES + K93_SPARE_BYTES) ||
	    (!res.max_step_bitflips && res.total_bitflips))
		return -EIO;
	*ecc_out = res;
	return 0;
}

static bool k93_live_restored(struct k93_live_bus *b);

int k93_live_read_pair(struct k93_target t0, k93_u32 row0,
		       struct k93_page *page0, struct k93_ecc_result *ecc0,
		       struct k93_target t1, k93_u32 row1,
		       struct k93_page *page1, struct k93_ecc_result *ecc1)
{
	struct k93_target tg[2] = { t0, t1 };
	k93_u32 rows[2] = { row0, row1 };
	struct k93_page *pg[2] = { page0, page1 };
	struct k93_ecc_result res[2] = { { 0 }, { 0 } };
	struct k93_live_bus *b[2];
	unsigned int i, sector, bit;
	bool acq[2] = { false, false };
	int err = 0, err0 = 0, err1 = 0;

	might_sleep();
	if (!k93_h2fmi) {
		if (page0)
			memset(page0, 0, sizeof(*page0));
		if (page1)
			memset(page1, 0, sizeof(*page1));
		return -ENODEV;
	}
	if (!page0 || !ecc0 || !page1 || !ecc1 ||
	    t0.bus >= K93_BUSES || t1.bus >= K93_BUSES || t0.bus == t1.bus ||
	    row0 >= K93_BLOCKS_PER_CE * K93_PAGES_PER_BLOCK ||
	    row1 >= K93_BLOCKS_PER_CE * K93_PAGES_PER_BLOCK) {
		if (page0)
			memset(page0, 0, sizeof(*page0));
		if (page1)
			memset(page1, 0, sizeof(*page1));
		return -EINVAL;
	}
	b[0] = &k93_h2fmi->bus[t0.bus];
	b[1] = &k93_h2fmi->bus[t1.bus];
	for (i = 0; i < 2; i++) {
		err = k93_check_ce(b[i]->nand.ce_bitmap, tg[i]);
		if (err) {
			memset(page0, 0, sizeof(*page0));
			memset(page1, 0, sizeof(*page1));
			return err;
		}
	}

	/* Canonical lock order: bus 0 then bus 1 prevents AB/BA deadlock. */
	mutex_lock(&k93_h2fmi->bus[0].nand.lock);
	mutex_lock(&k93_h2fmi->bus[1].nand.lock);

	for (i = 0; i < 2; i++) {
		bit = 1U << (tg[i].bus * K93_CES_PER_BUS + tg[i].ce);
		if (b[i]->nand.faulted) {
			err = -EIO;
			goto unlock;
		}
		if (!(b[i]->nand.identified & bit)) {
			err = -ENODEV;
			goto unlock;
		}
	}

	for (i = 0; i < 2; i++) {
		err = callback_error(k93_live_acquire(b[i]));
		if (err)
			goto release;
		acq[i] = true;
		memset(pg[i]->spare, 0, sizeof(pg[i]->spare));
		memset(pg[i]->metadata, 0, sizeof(pg[i]->metadata));
		memset(b[i]->sectors, 0, sizeof(b[i]->sectors));
	}

	/* Overlap Toshiba MLC array tR (~65-75 us) across both buses. */
	err0 = callback_error(k93_live_array_start(b[0], tg[0].ce, rows[0]));
	if (!err0)
		err1 = callback_error(k93_live_array_start(b[1], tg[1].ce, rows[1]));
	if (!err0 && !err1)
		err0 = callback_error(k93_live_array_finish(b[0]));
	if (!err0 && !err1)
		err1 = callback_error(k93_live_array_finish(b[1]));
	if (!err0 && !err1) {
		k93_live_pio_start(b[0]);
		k93_live_pio_start(b[1]);
		/* Ping-pong 1 KiB sectors across Bus 0 and Bus 1 to overlap SDR shifts. */
		for (sector = 0; sector < K93_ECC_SECTORS; sector++) {
			err0 = callback_error(k93_live_drain_sector(b[0],
					pg[0]->data + sector * 1024));
			if (err0)
				break;
			err1 = callback_error(k93_live_drain_sector(b[1],
					pg[1]->data + sector * 1024));
			if (err1)
				break;
		}
		rmb();
	}
	if (!err0 && !err1)
		err0 = callback_error(k93_live_page_finish(b[0], pg[0]->spare));
	if (!err0 && !err1)
		err1 = callback_error(k93_live_page_finish(b[1], pg[1]->spare));
	if (!err0 && !err1)
		err0 = k93_live_validate_ecc(b[0], &res[0]);
	if (!err0 && !err1)
		err1 = k93_live_validate_ecc(b[1], &res[1]);
	if (!err0 && !err1) {
		k93_live_unwhiten(b[0], tg[0], rows[0], pg[0]);
		k93_live_unwhiten(b[1], tg[1], rows[1], pg[1]);
		*ecc0 = res[0];
		*ecc1 = res[1];
	}
	err = err0 ? err0 : err1;

release:
	for (i = 2; i > 0; i--) {
		if (acq[i - 1]) {
			k93_live_release(b[i - 1]);
			if (!k93_live_restored(b[i - 1])) {
				b[i - 1]->nand.faulted = true;
				if (!err)
					err = -EIO;
			}
		}
	}
	if (err == -ETIMEDOUT || err == -EIO) {
		b[0]->nand.faulted = true;
		b[1]->nand.faulted = true;
	}
unlock:
	mutex_unlock(&k93_h2fmi->bus[1].nand.lock);
	mutex_unlock(&k93_h2fmi->bus[0].nand.lock);
	if (err) {
		memset(page0, 0, sizeof(*page0));
		memset(page1, 0, sizeof(*page1));
	}
	return err;
}
EXPORT_SYMBOL_GPL(k93_live_read_pair);

static bool k93_live_restored(struct k93_live_bus *b)
{
	struct k93_bus_state state;

	k93_snapshot(b, &state);
	return !k93_bus_preflight(&state) && state.fmi_cfg == b->cfg &&
	       state.fmi_pio == b->pio && state.ecc_bits == b->ecc_bits &&
	       readl(b->fmc + K93_FMC_IF_CTRL) == b->if_ctrl;
}

static void k93_live_unmap(struct k93_live_h2fmi *live)
{
	unsigned int bus, i;

	for (bus = 0; bus < K93_BUSES; bus++) {
		void __iomem **regs[3] = { &live->bus[bus].fmi, &live->bus[bus].fmc,
					   &live->bus[bus].ecc };

		for (i = 0; i < 3; i++) {
			if (!*regs[i])
				continue;
			iounmap(*regs[i]);
			release_mem_region(k93_bus_mmio[bus][i], K93_MMIO_BYTES);
		}
	}
	if (live->pmgr)
		iounmap(live->pmgr);
}

static int k93_live_map(struct k93_live_h2fmi *live)
{
	unsigned int bus, i;

	/* PMGR is only read: it is mapped without claiming the region. */
	live->pmgr = ioremap(K93_PMGR_BASE, K93_MMIO_BYTES);
	if (!live->pmgr)
		return -ENOMEM;
	for (bus = 0; bus < K93_BUSES; bus++) {
		void __iomem **regs[3] = { &live->bus[bus].fmi, &live->bus[bus].fmc,
					   &live->bus[bus].ecc };

		live->bus[bus].index = bus;
		for (i = 0; i < 3; i++) {
			if (!request_mem_region(k93_bus_mmio[bus][i], K93_MMIO_BYTES,
						"k93-h2fmi-ro"))
				return -EBUSY;
			*regs[i] = ioremap(k93_bus_mmio[bus][i], K93_MMIO_BYTES);
			if (!*regs[i]) {
				release_mem_region(k93_bus_mmio[bus][i], K93_MMIO_BYTES);
				return -ENOMEM;
			}
		}
	}
	return 0;
}

static int __init k93_live_init(void)
{
	struct k93_live_h2fmi *live;
	unsigned int bus, ce;
	int err;

	err = k93_live_gate(k93_ro_live, of_machine_is_compatible("apple,k93ap"));
	if (err) {
		pr_info("k93-h2fmi-ro: not bound (needs k93_ro_live=1 on apple,k93ap)\n");
		return err;
	}

	live = kzalloc(sizeof(*live), GFP_KERNEL);
	if (!live)
		return -ENOMEM;
	k93_h2fmi = live;
	err = k93_live_map(live);
	if (err)
		goto unmap;
	err = k93_live_gates();
	if (err) {
		pr_err("k93-h2fmi-ro: PMGR FMI clock gate off, refusing\n");
		goto unmap;
	}
	for (bus = 0; bus < K93_BUSES; bus++) {
		struct k93_live_bus *b = &live->bus[bus];
		struct k93_bus_state state;

		k93_snapshot(b, &state);
		err = k93_bus_preflight(&state);
		if (err) {
			pr_err("k93-h2fmi-ro: bus %u is not in the inherited SDR state, refusing\n",
			       bus);
			goto unmap;
		}
		b->cfg = state.fmi_cfg;
		b->pio = state.fmi_pio;
		b->ecc_bits = state.ecc_bits;
		b->if_ctrl = readl(b->fmc + K93_FMC_IF_CTRL);
		err = k93_nand_init(&b->nand, &k93_live_geometry, &k93_live_ops, b);
		if (err)
			goto unmap;
		/* Each bus provider only owns its own two chip enables. */
		b->nand.ce_bitmap &= 0xffU << (bus * K93_CES_PER_BUS);
	}

	for (ce = 0; ce < K93_BANKS / K93_BANKS_PER_CE; ce++) {
		struct k93_target target = { ce % K93_BUSES, ce / K93_BUSES };

		err = k93_nand_read_id(&live->bus[target.bus].nand, target);
		if (err) {
			pr_err("k93-h2fmi-ro: READ ID bus %u ce %u failed (%d)\n",
			       target.bus, target.ce, err);
			goto unmap;
		}
	}
	for (bus = 0; bus < K93_BUSES; bus++) {
		if (!k93_live_restored(&live->bus[bus])) {
			pr_err("k93-h2fmi-ro: bus %u register drift after READ ID\n", bus);
			err = -EIO;
			goto unmap;
		}
	}

	live->pdev = platform_device_register_simple("k93-h2fmi-ro", PLATFORM_DEVID_NONE,
						     NULL, 0);
	if (IS_ERR(live->pdev)) {
		err = PTR_ERR(live->pdev);
		goto unmap;
	}
	pr_info("k93-h2fmi-ro: bound read-only, 4 CEs Toshiba 98 e7 94 32, both buses RESTORED_EXACT\n");
	return 0;

unmap:
	k93_h2fmi = NULL;
	k93_live_unmap(live);
	kfree(live);
	return err;
}

static void __exit k93_live_exit(void)
{
	struct k93_live_h2fmi *live = k93_h2fmi;
	unsigned int bus;

	for (bus = 0; bus < K93_BUSES; bus++) {
		struct k93_live_bus *b = &live->bus[bus];

		mutex_lock(&b->nand.lock);
		k93_live_restore(b);
		pr_info("k93-h2fmi-ro: bus %u %s\n", bus,
			k93_live_restored(b) ? "RESTORED_EXACT" : "DRIFT");
		mutex_unlock(&b->nand.lock);
	}
	platform_device_unregister(live->pdev);
	k93_h2fmi = NULL;
	k93_live_unmap(live);
	kfree(live);
}

module_init(k93_live_init);
module_exit(k93_live_exit);
MODULE_LICENSE("GPL");
#endif

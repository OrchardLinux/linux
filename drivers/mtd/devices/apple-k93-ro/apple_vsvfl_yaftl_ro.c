// SPDX-License-Identifier: GPL-2.0-only
#include "apple_vsvfl_yaftl_ro.h"

#ifdef __KERNEL__
#include <crypto/skcipher.h>
#include <linux/bio.h>
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/highmem.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/numa.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>

static bool k93_pair_read = true;
module_param(k93_pair_read, bool, 0644);
MODULE_PARM_DESC(k93_pair_read, "Enable dual-bus read-only PIO pair reads (default on)");

static bool k93_neon_aes = true;
module_param(k93_neon_aes, bool, 0644);
MODULE_PARM_DESC(k93_neon_aes, "Enable kernel cbc(aes) NEON backend when available (default on)");
#else
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#endif

_Static_assert(1U << K93_DATA_SHIFT == K93_DATA_BYTES, "8 KiB page shift");

enum {
	K93_SECTOR_BYTES = 512,
	LWVM_PARTITIONS = 8,
	LWVM_DESCRIPTORS = 0x200,
	LWVM_DESC_BYTES = 128,
	LWVM_MAP = 0x800,
	LWVM_CRC_OFFSET = 0x2c,
	LWVM_RESERVED = 0xf000,
	LWVM_UNUSED = 0xf111,
	LWVM_OUTSIDE = 0xf3ff,
};

static k93_u64 quotient(k93_u64 n, k93_u64 divisor)
{
#ifdef __KERNEL__
	return div64_u64(n, divisor);
#else
	return n / divisor;
#endif
}

static k93_u64 round_up_div(k93_u64 n, k93_u64 unit)
{
	return n ? quotient(n - 1, unit) + 1 : 0;
}

static size_t read_size(size_t remaining, k93_u64 available)
{
	return remaining < available ? remaining : (size_t)available;
}

static bool same_target(struct k93_target a, struct k93_target b)
{
	return a.bus == b.bus && a.ce == b.ce;
}

int k93_vsvfl_validate(struct k93_vsvfl *vfl, k93_u8 *seen, size_t seen_len)
{
	unsigned int i, j;
	k93_u32 vblock;

	if (!vfl)
		return -EINVAL;
	vfl->ready = false;

	if (!seen || seen_len < K93_BLOCKS_PER_CE || !vfl->map ||
	    !vfl->virtual_blocks_per_bank ||
	    vfl->virtual_blocks_per_bank > K93_BLOCKS_PER_CE ||
	    vfl->map_entries != (size_t)vfl->virtual_blocks_per_bank * K93_BANKS)
		return -EINVAL;

	for (i = 0; i < K93_BANKS; i++) {
		const struct k93_bank *bank = &vfl->banks[i];
		unsigned int same_ce = 1;

		if (k93_check_ce(K93_CE_BITMAP, bank->target) || !bank->bad ||
		    bank->first_block >= K93_BLOCKS_PER_CE || !bank->block_count ||
		    bank->block_count > K93_BLOCKS_PER_CE - bank->first_block)
			return -EINVAL;

		for (j = 0; j < K93_BANKS; j++) {
			const struct k93_bank *peer = &vfl->banks[j];

			if (i == j || !same_target(bank->target, peer->target))
				continue;
			same_ce++;
			/* The peer's end is only used after that bank is checked. */
			if (j < i &&
			    bank->first_block < peer->first_block + peer->block_count &&
			    peer->first_block < bank->first_block + bank->block_count)
				return -EINVAL;
		}
		if (same_ce != K93_BANKS_PER_CE)
			return -EINVAL;

		memset(seen, 0, bank->block_count);
		for (vblock = 0; vblock < vfl->virtual_blocks_per_bank; vblock++) {
			k93_u32 block = vfl->map[vblock * K93_BANKS + i];

			if (block == K93_UNMAPPED)
				continue;
			if (block >= bank->block_count || bank->bad[block] || seen[block])
				return -EBADMSG;
			seen[block] = 1;
		}
	}

	vfl->ready = true;
	return 0;
}

int k93_vsvfl_resolve(const struct k93_vsvfl *vfl, k93_u32 vpn,
		      struct k93_physical_page *physical)
{
	unsigned int lane = vpn % K93_BANKS;
	k93_u32 bank_page = vpn / K93_BANKS;
	k93_u32 vblock = bank_page / K93_PAGES_PER_BLOCK;
	const struct k93_bank *bank;
	k93_u32 block;

	if (!vfl || !vfl->ready || !physical || vblock >= vfl->virtual_blocks_per_bank)
		return -EINVAL;
	bank = &vfl->banks[lane];
	block = vfl->map[vblock * K93_BANKS + lane];
	if (block == K93_UNMAPPED)
		return -ENODATA;
	if (block >= bank->block_count || bank->bad[block])
		return -EBADMSG;
	physical->target = bank->target;
	physical->row = (bank->first_block + block) * K93_PAGES_PER_BLOCK +
			bank_page % K93_PAGES_PER_BLOCK;
	return 0;
}

int k93_yaftl_build(struct k93_yaftl *ftl, const struct k93_toc_entry *toc,
		     size_t toc_entries, k93_u8 *seen, size_t seen_len)
{
	size_t i, required_seen;

	if (!ftl)
		return -EINVAL;
	ftl->ready = false;
	if (!ftl->vfl || !ftl->vfl->ready || !ftl->index || !ftl->logical_bytes ||
	    ftl->logical_bytes > K93_LOGICAL_BYTES ||
	    ftl->logical_bytes % K93_SECTOR_BYTES ||
	    ftl->index_entries != round_up_div(ftl->logical_bytes, K93_DATA_BYTES) ||
	    !toc || !toc_entries || !seen)
		return -EINVAL;
	required_seen = (size_t)ftl->vfl->virtual_blocks_per_bank * K93_BANKS *
			K93_PAGES_PER_BLOCK / 8;
	if (seen_len < required_seen || ftl->index_entries > required_seen * 8)
		return -EINVAL;
	memset(seen, 0, required_seen);

	for (i = 0; i < ftl->index_entries; i++)
		ftl->index[i] = (struct k93_index_entry){ .vpn = K93_UNMAPPED };

	for (i = 0; i < toc_entries; i++) {
		const struct k93_toc_entry *entry = &toc[i];
		struct k93_physical_page physical;
		struct k93_index_entry *slot;
		int err;

		if (entry->lpn >= ftl->index_entries ||
		    (i && entry->generation < toc[i - 1].generation))
			return -EBADMSG;
		err = k93_vsvfl_resolve(ftl->vfl, entry->vpn, &physical);
		if (err)
			return err;

		slot = &ftl->index[entry->lpn];
		if (slot->vpn != K93_UNMAPPED && slot->generation == entry->generation &&
		    slot->vpn != entry->vpn)
			return -EBADMSG;
		if (slot->vpn == K93_UNMAPPED || slot->generation < entry->generation) {
			slot->vpn = entry->vpn;
			slot->generation = entry->generation;
		}
	}

	for (i = 0; i < ftl->index_entries; i++) {
		k93_u32 vpn = ftl->index[i].vpn;
		unsigned int mask;

		if (vpn == K93_UNMAPPED)
			continue;
		mask = 1U << (vpn % 8);
		if (seen[vpn / 8] & mask)
			return -EBADMSG;
		seen[vpn / 8] |= mask;
	}

	ftl->ready = true;
	return 0;
}

int k93_yaftl_resolve(const struct k93_yaftl *ftl, k93_u32 lpn,
		      struct k93_physical_page *physical)
{
	k93_u32 vpn;

	if (!ftl || !ftl->ready || !physical || lpn >= ftl->index_entries)
		return -EINVAL;
	vpn = ftl->index[lpn].vpn;
	if (vpn == K93_UNMAPPED)
		return -ENODATA;
	return k93_vsvfl_resolve(ftl->vfl, vpn, physical);
}

static k93_u32 get_le32(const k93_u8 *p)
{
	return (k93_u32)p[0] | (k93_u32)p[1] << 8 |
	       (k93_u32)p[2] << 16 | (k93_u32)p[3] << 24;
}

static k93_u64 get_le64(const k93_u8 *p)
{
	return get_le32(p) | (k93_u64)get_le32(p + 4) << 32;
}

static const k93_u8 lwvm_magic[16] = {
	0x6a, 0x90, 0x88, 0xcf, 0x8a, 0xfd, 0x63, 0x0a,
	0xe3, 0x51, 0xe2, 0x48, 0x87, 0xe0, 0xb9, 0x8b
};

k93_u32 k93_lwvm_crc(const k93_u8 header[K93_LWVM_HEADER_BYTES])
{
	k93_u32 crc = ~0U;
	unsigned int i, bit;

	for (i = 0; i < K93_LWVM_HEADER_BYTES; i++) {
		if (i < LWVM_CRC_OFFSET || i >= LWVM_CRC_OFFSET + 4)
			crc ^= header[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320U : 0);
	}
	return ~crc;
}

static k93_u64 lwvm_chunk_bytes(k93_u64 media_bytes)
{
	k93_u64 chunk = 1;
	k93_u64 threshold;

	if (media_bytes < 2 * K93_LWVM_HEADER_BYTES ||
	    media_bytes > K93_LOGICAL_BYTES || media_bytes % K93_LWVM_HEADER_BYTES)
		return 0;
	threshold = (media_bytes - 1) >> 10;
	while (chunk <= threshold)
		chunk <<= 1;
	if (chunk < 2 * K93_LWVM_HEADER_BYTES || quotient(media_bytes, chunk) < 2)
		return 0;
	return chunk;
}

static bool zero_id(const k93_u8 *id)
{
	static const k93_u8 zero[16];

	return memcmp(id, zero, sizeof(zero)) == 0;
}

static int lwvm_partition_map(struct k93_lwvm *volume, const k93_u8 *header,
			      k93_u64 chunk_size, k93_u64 media_bytes,
			      unsigned int partition)
{
	k93_u64 begin[LWVM_PARTITIONS], end[LWVM_PARTITIONS];
	unsigned int first[LWVM_PARTITIONS], needed[LWVM_PARTITIONS];
	k93_u8 seen[K93_LWVM_CHUNKS / 8] = { 0 };
	unsigned int total = 0, count = get_le32(header + 0x28);
	unsigned int chunks = quotient(media_bytes, chunk_size);
	unsigned int i, j;

	if (!count || count > LWVM_PARTITIONS || partition >= count)
		return -EBADMSG;

	for (i = 0; i < count; i++) {
		const k93_u8 *desc = header + LWVM_DESCRIPTORS + i * LWVM_DESC_BYTES;

		if (zero_id(desc) || zero_id(desc + 16))
			return -EBADMSG;
		begin[i] = get_le64(desc + 32);
		end[i] = get_le64(desc + 40);
		if (begin[i] < K93_LWVM_HEADER_BYTES || begin[i] >= end[i] ||
		    end[i] > media_bytes || begin[i] % K93_LWVM_HEADER_BYTES ||
		    end[i] % K93_LWVM_HEADER_BYTES)
			return -EBADMSG;
		for (j = 0; j < i; j++) {
			const k93_u8 *peer = header + LWVM_DESCRIPTORS + j * LWVM_DESC_BYTES;

			if (!memcmp(desc + 16, peer + 16, 16) ||
			    (begin[i] < end[j] && end[i] > begin[j]))
				return -EBADMSG;
		}
		first[i] = total;
		needed[i] = round_up_div(end[i] - begin[i], chunk_size);
		if (needed[i] > chunks - 1 - total)
			return -EBADMSG;
		total += needed[i];
	}

	for (i = 0; i < K93_LWVM_CHUNKS; i++) {
		const k93_u8 *word = header + LWVM_MAP + i * 2;
		unsigned int entry = word[0] | (unsigned int)word[1] << 8;
		unsigned int owner = entry >> 12, logical = entry & 0xfff;
		unsigned int pos, mask;

		if (i == 0 || i >= chunks || entry == LWVM_UNUSED) {
			unsigned int expected = i == 0 ? LWVM_RESERVED :
				i >= chunks ? LWVM_OUTSIDE : LWVM_UNUSED;

			if (entry != expected)
				return -EBADMSG;
			continue;
		}
		if (owner >= count || logical >= needed[owner])
			return -EBADMSG;
		pos = first[owner] + logical;
		mask = 1U << (pos % 8);
		if (seen[pos / 8] & mask)
			return -EBADMSG;

		seen[pos / 8] |= mask;
		if (owner == partition)
			volume->physical_chunk[logical] = i;
	}

	for (i = 0; i < total; i++)
		if (!(seen[i / 8] & (1U << (i % 8))))
			return -EBADMSG;

	volume->volume_bytes = end[partition] - begin[partition];
	return 0;
}

int k93_lwvm_validate(struct k93_lwvm *volume, const k93_u8 *primary,
		      size_t primary_len, const k93_u8 *backup,
		      size_t backup_len, k93_u64 media_bytes,
		      unsigned int partition)
{
	k93_u64 chunk_size = lwvm_chunk_bytes(media_bytes);
	int err;

	if (!volume)
		return -EINVAL;
	volume->ready = false;

	if (!primary || !backup || primary == backup || primary_len != K93_LWVM_HEADER_BYTES ||
	    backup_len != K93_LWVM_HEADER_BYTES || !chunk_size || !partition)
		return -EINVAL;
	if (memcmp(primary, lwvm_magic, sizeof(lwvm_magic)) ||
	    memcmp(backup, lwvm_magic, sizeof(lwvm_magic)) ||
	    k93_lwvm_crc(primary) != get_le32(primary + LWVM_CRC_OFFSET) ||
	    k93_lwvm_crc(backup) != get_le32(backup + LWVM_CRC_OFFSET) ||
	    memcmp(primary, backup, K93_LWVM_HEADER_BYTES) ||
	    zero_id(primary + 16) || get_le64(primary + 0x20) != media_bytes)
		return -EBADMSG;

	err = lwvm_partition_map(volume, primary, chunk_size, media_bytes, partition - 1);
	if (err)
		return err;

	volume->media_bytes = media_bytes;
	volume->chunk_bytes = chunk_size;
	volume->backup_offset = chunk_size - K93_LWVM_HEADER_BYTES;
	volume->ready = true;
	return 0;
}

static int read_medium(const struct k93_yaftl *ftl, struct k93_nand *nand,
		       k93_u64 offset, k93_u8 *dest, size_t len,
		       struct k93_page *scratch)
{
	if (!ftl || !ftl->ready || !scratch || offset > ftl->logical_bytes ||
	    len > ftl->logical_bytes - offset)
		return -EINVAL;

	while (len) {
		struct k93_physical_page physical;
		size_t skip = offset % K93_DATA_BYTES;
		size_t take = read_size(len, K93_DATA_BYTES - skip);
		struct k93_ecc_result ecc;
		int err;

		err = k93_yaftl_resolve(ftl, quotient(offset, K93_DATA_BYTES), &physical);
		if (err)
			return err;
		err = k93_nand_read_page(nand, physical.target, physical.row,
					scratch, &ecc);
		if (err)
			return err;
		memcpy(dest, scratch->data + skip, take);
		dest += take;
		offset += take;
		len -= take;
	}
	return 0;
}

int k93_lwvm_load(struct k93_lwvm *volume, const struct k93_yaftl *ftl,
		  struct k93_nand *nand, unsigned int partition,
		  k93_u8 *primary, k93_u8 *backup, struct k93_page *scratch)
{
	k93_u64 chunk;
	int err;

	if (!volume)
		return -EINVAL;
	volume->ready = false;
	if (!ftl || !ftl->ready || !primary || !backup || primary == backup || !partition)
		return -EINVAL;
	chunk = lwvm_chunk_bytes(ftl->logical_bytes);
	if (!chunk)
		return -EINVAL;

	err = read_medium(ftl, nand, 0, primary, K93_LWVM_HEADER_BYTES, scratch);
	if (err)
		return err;
	err = read_medium(ftl, nand, chunk - K93_LWVM_HEADER_BYTES, backup,
			  K93_LWVM_HEADER_BYTES, scratch);
	if (err)
		return err;
	return k93_lwvm_validate(volume, primary, K93_LWVM_HEADER_BYTES, backup,
				 K93_LWVM_HEADER_BYTES, ftl->logical_bytes, partition);
}

int k93_volume_read(const struct k93_lwvm *volume, const struct k93_yaftl *ftl,
		     struct k93_nand *nand, k93_u64 offset, void *dest,
		     size_t len, struct k93_page *scratch)
{
	k93_u8 *out = dest;

	if (!volume || !volume->ready || !ftl || !ftl->ready ||
	    volume->media_bytes != ftl->logical_bytes ||
	    offset > volume->volume_bytes || len > volume->volume_bytes - offset ||
	    (len && !dest))
		return -EINVAL;

	while (len) {
		k93_u64 logical_chunk = quotient(offset, volume->chunk_bytes);
		k93_u64 within = offset - logical_chunk * volume->chunk_bytes;
		k93_u64 physical = volume->physical_chunk[logical_chunk];
		size_t take = read_size(len, volume->chunk_bytes - within);
		int err;

		err = read_medium(ftl, nand, physical * volume->chunk_bytes + within,
				  out, take, scratch);
		if (err)
			return err;

		out += take;
		offset += take;
		len -= take;
	}
	return 0;
}

static k93_u16 k93_get_le16(const k93_u8 *p)
{
	return (k93_u16)p[0] | ((k93_u16)p[1] << 8);
}

int k93_vsvfl_parse_context(const k93_u8 raw[K93_VSVFL_CXT_BYTES],
			    struct k93_vsvfl_cxt_summary *out)
{
	k93_u32 sum = 0, xsum = 0, c1, c2;
	unsigned int i;

	if (!raw || !out)
		return -EINVAL;

	for (i = 0; i < 510; i++) {
		k93_u32 w = get_le32(raw + i * 4);

		sum += w;
		xsum ^= w;
	}
	c1 = get_le32(raw + 0x7f8);
	c2 = get_le32(raw + 0x7fc);
	if ((sum + 0xaabbccddU) != c1 || (xsum ^ 0xaabbccddU) != c2)
		return -EBADMSG;

	out->usn_inc = get_le32(raw + 0x000);
	out->usn_dec = get_le32(raw + 0x004);
	out->ftl_type = get_le32(raw + 0x008);
	out->vendor_type = get_le32(raw + 0x6da);
	out->version = get_le32(raw + 0x7f4);
	for (i = 0; i < 4; i++)
		out->vfl_cxt_blks[i] = k93_get_le16(raw + 0x68e + i * 2);
	out->usable_blks = k93_get_le16(raw + 0x696);
	out->rsvd_pool_start = k93_get_le16(raw + 0x698);
	for (i = 0; i < 3; i++)
		out->control_blks[i] = k93_get_le16(raw + 0x69a + i * 2);

	if (out->version != 2U || out->vendor_type != K93_VSVFL_VENDOR_TOSHIBA_2BANK ||
	    !out->usable_blks || out->usable_blks > K93_BLOCKS_PER_CE / K93_BANKS_PER_CE)
		return -EBADMSG;
	return 0;
}

int k93_vsvfl_v2p_150011(k93_u32 vbank, k93_u32 vpage, k93_u32 *pce,
			 k93_u32 *ppage)
{
	k93_u32 pblock, ce_count = K93_BANKS / K93_BANKS_PER_CE;

	if (!pce || !ppage || vbank >= K93_BANKS)
		return -EINVAL;
	if (vpage >= (K93_BLOCKS_PER_CE / K93_BANKS_PER_CE) * K93_PAGES_PER_BLOCK)
		return -EINVAL;

	pblock = 2U * (vpage / K93_PAGES_PER_BLOCK);
	if (vbank >= ce_count)
		pblock++;
	*pce = vbank % ce_count;
	*ppage = pblock * K93_PAGES_PER_BLOCK + (vpage % K93_PAGES_PER_BLOCK);
	return 0;
}

int k93_vsvfl_load_remap(const k93_u8 raw[K93_VSVFL_CXT_BYTES],
			 struct k93_vsvfl_remap *out)
{
	struct k93_vsvfl_cxt_summary sum;
	k93_u32 half = K93_BLOCKS_PER_CE / K93_BANKS_PER_CE;
	k93_u8 seen[(K93_BLOCKS_PER_CE + 7) / 8] = { 0 };
	unsigned int i, walk;
	int err;

	if (!out)
		return -EINVAL;
	out->ready = false;
	if (!raw)
		return -EINVAL;
	err = k93_vsvfl_parse_context(raw, &sum);
	if (err)
		return err;
	/* The walk must stay inside the 820-entry rsvd_map array. */
	if (sum.rsvd_pool_start >= half ||
	    2U * (half - sum.rsvd_pool_start) > K93_VSVFL_RSVD_MAP_ENTRIES)
		return -EBADMSG;
	/* Virtual blocks must not reach the reserved pool. */
	if (!sum.usable_blks || sum.usable_blks > sum.rsvd_pool_start)
		return -EBADMSG;

	out->rsvd_start = sum.rsvd_pool_start;
	out->per_bank_rsvd = half - sum.rsvd_pool_start;
	out->usable_blks = sum.usable_blks;
	for (i = 0; i < K93_VSVFL_RSVD_MAP_ENTRIES; i++)
		out->rsvd_map[i] = k93_get_le16(raw + K93_VSVFL_RSVD_MAP_OFFSET + i * 2);

	walk = 2U * out->per_bank_rsvd;
	for (i = 0; i < walk; i++) {
		k93_u32 orig = out->rsvd_map[i];

		if (orig >= K93_VSVFL_RSVD_SENTINEL_MIN)
			continue;
		if (orig >= K93_BLOCKS_PER_CE)
			return -EINVAL;
		if (seen[orig / 8] & (1U << (orig % 8)))
			return -EBADMSG;
		seen[orig / 8] |= 1U << (orig % 8);
	}
	out->ready = true;
	return 0;
}

static k93_u32 rsvd_spare_block(const struct k93_vsvfl_remap *remap,
				unsigned int idx)
{
	return 2U * (remap->rsvd_start + idx % remap->per_bank_rsvd) +
	       ((idx / remap->per_bank_rsvd) & 1U);
}

int k93_vsvfl_remap_pblock(const struct k93_vsvfl_remap *remap,
			   k93_u32 pblock, k93_u32 *out_pblock)
{
	unsigned int i;

	if (!remap || !remap->ready || !out_pblock || pblock >= K93_BLOCKS_PER_CE)
		return -EINVAL;
	/* Not gated on DEVICEINFOBBT: blocks 0..19 and good blocks remap too. */
	for (i = 0; i < 2U * remap->per_bank_rsvd; i++) {
		if (remap->rsvd_map[i] == pblock) {
			*out_pblock = rsvd_spare_block(remap, i);
			return 0;
		}
	}
	*out_pblock = pblock;
	return 0;
}

int k93_vsvfl_build_remap_lut(const struct k93_vsvfl_remap *remap,
			      k93_u16 lut[K93_BLOCKS_PER_CE])
{
	unsigned int i;

	if (!remap || !remap->ready || !lut)
		return -EINVAL;
	for (i = 0; i < K93_BLOCKS_PER_CE; i++)
		lut[i] = (k93_u16)i;
	for (i = 0; i < 2U * remap->per_bank_rsvd; i++) {
		k93_u32 orig = remap->rsvd_map[i];

		if (orig < K93_BLOCKS_PER_CE)
			lut[orig] = (k93_u16)rsvd_spare_block(remap, i);
	}
	return 0;
}

int k93_pce_to_target(k93_u32 pce, struct k93_target *target)
{
	if (!target || pce >= K93_VSVFL_CES)
		return -EINVAL;
	target->bus = pce % K93_BUSES;
	target->ce = pce / K93_BUSES;
	return 0;
}

int k93_vsvfl_vpn_to_phys_150011(const struct k93_vsvfl_remap remap[K93_VSVFL_CES],
				 k93_u32 vpn, k93_u32 *pce, k93_u32 *row)
{
	k93_u32 vbank = vpn % K93_BANKS, vpage = vpn / K93_BANKS;
	k93_u32 ce = vbank % K93_VSVFL_CES, page, pblock;
	int err;

	if (!remap || !pce || !row || !remap[ce].ready)
		return -EINVAL;
	/* vblk >= usable_blks would alias a spare in the reserved pool. */
	if (vpage / K93_PAGES_PER_BLOCK >= remap[ce].usable_blks)
		return -ERANGE;
	err = k93_vsvfl_v2p_150011(vbank, vpage, &ce, &page);
	if (err)
		return err;
	err = k93_vsvfl_remap_pblock(&remap[ce], page / K93_PAGES_PER_BLOCK, &pblock);
	if (err)
		return err;
	*pce = ce;
	*row = pblock * K93_PAGES_PER_BLOCK + page % K93_PAGES_PER_BLOCK;
	return 0;
}

void k93_yaftl_decode_spare(const k93_u8 meta[K93_META_VALID_BYTES],
			    struct k93_yaftl_spare *out)
{
	out->lpn = get_le32(meta);
	out->usn = get_le32(meta + 4);
	out->field_8 = meta[8];
	out->type = meta[9];
}

int k93_yaftl_replay_init(struct k93_yaftl_replay *replay,
			  struct k93_yaftl_toc_slot *slots, k93_u32 toc_arr_len,
			  const k93_u32 *toc_array, k93_u32 cxt_usn,
			  k93_u32 max_vpn)
{
	k93_u32 i;

	if (!replay)
		return -EINVAL;
	replay->ready = false;
	if (!slots || !toc_arr_len || toc_arr_len > K93_YAFTL_TOC_MAX || !max_vpn ||
	    max_vpn == K93_UNMAPPED)
		return -EINVAL;
	if (cxt_usn >= K93_YAFTL_USN_GUARD)
		return -ERANGE;
	for (i = 0; i < toc_arr_len; i++) {
		k93_u32 vpn = toc_array ? toc_array[i] : K93_UNMAPPED;

		if (vpn != K93_UNMAPPED && vpn >= max_vpn)
			return -EBADMSG;
	}
	for (i = 0; i < toc_arr_len; i++)
		slots[i] = (struct k93_yaftl_toc_slot){
			.vpn = toc_array ? toc_array[i] : K93_UNMAPPED,
			.usn = cxt_usn,
		};
	replay->slots = slots;
	replay->toc_arr_len = toc_arr_len;
	replay->cxt_usn = cxt_usn;
	replay->max_vpn = max_vpn;
	replay->ready = true;
	return 0;
}

/* Same-superblock tie-break: OpeniBoot yaftl.c superblocks are 1024 pages. */
_Static_assert(K93_LIVE_SUBLK_PAGES == 1024, "K93 superblock is 1024 pages");

int k93_yaftl_select_newest_index_entry(struct k93_yaftl_replay *replay,
					k93_u32 vpn,
					const struct k93_yaftl_spare *spare)
{
	struct k93_yaftl_toc_slot *slot;

	if (!replay || !replay->ready || !spare)
		return -EINVAL;
	if (spare->type != K93_YAFTL_PAGETYPE_INDEX)
		return -EBADMSG;
	if (spare->lpn >= replay->toc_arr_len || vpn >= replay->max_vpn)
		return -ERANGE;
	/* A USN near the wrap makes unsigned ordering ambiguous: poison. */
	if (spare->usn >= K93_YAFTL_USN_GUARD) {
		replay->ready = false;
		return -ERANGE;
	}
	/*
	 * Bound the epoch: a USN far from cxt_usn cannot be ordered safely. A
	 * retained pre-wrap page (e.g. 0xfffeffff against cxt_usn 1) is far
	 * "ahead"; a far "behind" page is only ambiguous once cxt_usn is in the
	 * upper half, where a forward wrap across 0 is possible. Poison either.
	 */
	if ((spare->usn > replay->cxt_usn &&
	     spare->usn - replay->cxt_usn > K93_YAFTL_MAX_REPLAY_USN_DELTA) ||
	    (spare->usn < replay->cxt_usn && replay->cxt_usn >= 0x80000000U &&
	     replay->cxt_usn - spare->usn > K93_YAFTL_MAX_REPLAY_USN_DELTA)) {
		replay->ready = false;
		return -EOVERFLOW;
	}
	/* The context tocArray already covers pages up to its own USN. */
	if (spare->usn <= replay->cxt_usn)
		return K93_REPLAY_IGNORED;

	slot = &replay->slots[spare->lpn];
	if (slot->replayed && spare->usn < slot->usn)
		return K93_REPLAY_IGNORED;
	if (slot->replayed && spare->usn == slot->usn) {
		/* A cross-superblock tie holds until a strictly newer USN. */
		if (slot->conflict)
			return K93_REPLAY_CONFLICT;
		if (slot->cand_vpn == vpn)
			return K93_REPLAY_IGNORED;
		/* Wear-levelled vblk order is not age: fail closed. */
		if (vpn / K93_LIVE_SUBLK_PAGES != slot->cand_vpn / K93_LIVE_SUBLK_PAGES) {
			slot->vpn = K93_UNMAPPED;
			slot->conflict = true;
			return K93_REPLAY_CONFLICT;
		}
		/*
		 * Same superblock, same USN epoch: the higher offset was programmed
		 * later (OpeniBoot walks a superblock highest offset first). A slot
		 * poisoned after adoption keeps its poison until a newer USN.
		 */
		if (!slot->poisoned &&
		    vpn % K93_LIVE_SUBLK_PAGES > slot->cand_vpn % K93_LIVE_SUBLK_PAGES) {
			slot->vpn = vpn;
			slot->cand_vpn = vpn;
		}
		return K93_REPLAY_SAME_BLK_TIE;
	}
	slot->vpn = vpn;
	slot->cand_vpn = vpn;
	slot->usn = spare->usn;
	slot->replayed = true;
	slot->conflict = false;
	/* Only a strictly newer index page may replace a corrupt baseline. */
	slot->poisoned = false;
	return K93_REPLAY_ADOPTED;
}

int k93_yaftl_replay_poison(struct k93_yaftl_replay *replay, k93_u32 toc_page)
{
	struct k93_yaftl_toc_slot *slot;

	if (!replay || !replay->ready || toc_page >= replay->toc_arr_len)
		return -EINVAL;
	slot = &replay->slots[toc_page];
	slot->vpn = K93_UNMAPPED;
	slot->poisoned = true;
	return 0;
}

int k93_yaftl_replay_lookup(const struct k93_yaftl_replay *replay,
			    k93_u32 toc_page, k93_u32 *vpn)
{
	const struct k93_yaftl_toc_slot *slot;

	if (!replay || !replay->ready || !vpn || toc_page >= replay->toc_arr_len)
		return -EINVAL;
	slot = &replay->slots[toc_page];
	if (slot->conflict || slot->poisoned)
		return -EBADMSG;
	if (slot->vpn == K93_UNMAPPED)
		return -ENODATA;
	*vpn = slot->vpn;
	return 0;
}

int k93_lwvm_parse_and_verify(const k93_u8 *header, size_t len,
			      k93_u64 media_bytes,
			      struct k93_lwvm_header_info *out)
{
	k93_u32 i;

	if (!out)
		return -EINVAL;
	memset(out, 0, sizeof(*out));
	if (!header || len != K93_LWVM_HEADER_BYTES || !media_bytes)
		return -EINVAL;
	if (memcmp(header, lwvm_magic, sizeof(lwvm_magic)))
		goto bad;
	out->crc = get_le32(header + LWVM_CRC_OFFSET);
	if (k93_lwvm_crc(header) != out->crc)
		goto bad;
	out->media_bytes = get_le64(header + 0x20);
	out->partition_count = get_le32(header + 0x28);
	if (!out->partition_count ||
	    out->partition_count > K93_LWVM_MAX_PARTITION_SLOTS) {
		memset(out, 0, sizeof(*out));
		return -EINVAL;
	}
	if (out->media_bytes != media_bytes)
		goto bad;
	for (i = 0; i < out->partition_count; i++) {
		const k93_u8 *desc = header + LWVM_DESCRIPTORS + i * LWVM_DESC_BYTES;
		struct k93_lwvm_partition *part = &out->partitions[i];

		part->begin = get_le64(desc + 32);
		part->end = get_le64(desc + 40);
		part->attributes = get_le64(desc + 48);
		if (part->begin >= part->end || part->end > media_bytes)
			goto bad;
	}
	return 0;
bad:
	memset(out, 0, sizeof(*out));
	return -EBADMSG;
}

static const k93_u8 k93_aes_sbox[256] = {
	0x63, 0x7c, 0x77, 0x7b, 0xf2, 0x6b, 0x6f, 0xc5,
	0x30, 0x01, 0x67, 0x2b, 0xfe, 0xd7, 0xab, 0x76,
	0xca, 0x82, 0xc9, 0x7d, 0xfa, 0x59, 0x47, 0xf0,
	0xad, 0xd4, 0xa2, 0xaf, 0x9c, 0xa4, 0x72, 0xc0,
	0xb7, 0xfd, 0x93, 0x26, 0x36, 0x3f, 0xf7, 0xcc,
	0x34, 0xa5, 0xe5, 0xf1, 0x71, 0xd8, 0x31, 0x15,
	0x04, 0xc7, 0x23, 0xc3, 0x18, 0x96, 0x05, 0x9a,
	0x07, 0x12, 0x80, 0xe2, 0xeb, 0x27, 0xb2, 0x75,
	0x09, 0x83, 0x2c, 0x1a, 0x1b, 0x6e, 0x5a, 0xa0,
	0x52, 0x3b, 0xd6, 0xb3, 0x29, 0xe3, 0x2f, 0x84,
	0x53, 0xd1, 0x00, 0xed, 0x20, 0xfc, 0xb1, 0x5b,
	0x6a, 0xcb, 0xbe, 0x39, 0x4a, 0x4c, 0x58, 0xcf,
	0xd0, 0xef, 0xaa, 0xfb, 0x43, 0x4d, 0x33, 0x85,
	0x45, 0xf9, 0x02, 0x7f, 0x50, 0x3c, 0x9f, 0xa8,
	0x51, 0xa3, 0x40, 0x8f, 0x92, 0x9d, 0x38, 0xf5,
	0xbc, 0xb6, 0xda, 0x21, 0x10, 0xff, 0xf3, 0xd2,
	0xcd, 0x0c, 0x13, 0xec, 0x5f, 0x97, 0x44, 0x17,
	0xc4, 0xa7, 0x7e, 0x3d, 0x64, 0x5d, 0x19, 0x73,
	0x60, 0x81, 0x4f, 0xdc, 0x22, 0x2a, 0x90, 0x88,
	0x46, 0xee, 0xb8, 0x14, 0xde, 0x5e, 0x0b, 0xdb,
	0xe0, 0x32, 0x3a, 0x0a, 0x49, 0x06, 0x24, 0x5c,
	0xc2, 0xd3, 0xac, 0x62, 0x91, 0x95, 0xe4, 0x79,
	0xe7, 0xc8, 0x37, 0x6d, 0x8d, 0xd5, 0x4e, 0xa9,
	0x6c, 0x56, 0xf4, 0xea, 0x65, 0x7a, 0xae, 0x08,
	0xba, 0x78, 0x25, 0x2e, 0x1c, 0xa6, 0xb4, 0xc6,
	0xe8, 0xdd, 0x74, 0x1f, 0x4b, 0xbd, 0x8b, 0x8a,
	0x70, 0x3e, 0xb5, 0x66, 0x48, 0x03, 0xf6, 0x0e,
	0x61, 0x35, 0x57, 0xb9, 0x86, 0xc1, 0x1d, 0x9e,
	0xe1, 0xf8, 0x98, 0x11, 0x69, 0xd9, 0x8e, 0x94,
	0x9b, 0x1e, 0x87, 0xe9, 0xce, 0x55, 0x28, 0xdf,
	0x8c, 0xa1, 0x89, 0x0d, 0xbf, 0xe6, 0x42, 0x68,
	0x41, 0x99, 0x2d, 0x0f, 0xb0, 0x54, 0xbb, 0x16,
};
static const k93_u8 k93_aes_inv_sbox[256] = {
	0x52, 0x09, 0x6a, 0xd5, 0x30, 0x36, 0xa5, 0x38,
	0xbf, 0x40, 0xa3, 0x9e, 0x81, 0xf3, 0xd7, 0xfb,
	0x7c, 0xe3, 0x39, 0x82, 0x9b, 0x2f, 0xff, 0x87,
	0x34, 0x8e, 0x43, 0x44, 0xc4, 0xde, 0xe9, 0xcb,
	0x54, 0x7b, 0x94, 0x32, 0xa6, 0xc2, 0x23, 0x3d,
	0xee, 0x4c, 0x95, 0x0b, 0x42, 0xfa, 0xc3, 0x4e,
	0x08, 0x2e, 0xa1, 0x66, 0x28, 0xd9, 0x24, 0xb2,
	0x76, 0x5b, 0xa2, 0x49, 0x6d, 0x8b, 0xd1, 0x25,
	0x72, 0xf8, 0xf6, 0x64, 0x86, 0x68, 0x98, 0x16,
	0xd4, 0xa4, 0x5c, 0xcc, 0x5d, 0x65, 0xb6, 0x92,
	0x6c, 0x70, 0x48, 0x50, 0xfd, 0xed, 0xb9, 0xda,
	0x5e, 0x15, 0x46, 0x57, 0xa7, 0x8d, 0x9d, 0x84,
	0x90, 0xd8, 0xab, 0x00, 0x8c, 0xbc, 0xd3, 0x0a,
	0xf7, 0xe4, 0x58, 0x05, 0xb8, 0xb3, 0x45, 0x06,
	0xd0, 0x2c, 0x1e, 0x8f, 0xca, 0x3f, 0x0f, 0x02,
	0xc1, 0xaf, 0xbd, 0x03, 0x01, 0x13, 0x8a, 0x6b,
	0x3a, 0x91, 0x11, 0x41, 0x4f, 0x67, 0xdc, 0xea,
	0x97, 0xf2, 0xcf, 0xce, 0xf0, 0xb4, 0xe6, 0x73,
	0x96, 0xac, 0x74, 0x22, 0xe7, 0xad, 0x35, 0x85,
	0xe2, 0xf9, 0x37, 0xe8, 0x1c, 0x75, 0xdf, 0x6e,
	0x47, 0xf1, 0x1a, 0x71, 0x1d, 0x29, 0xc5, 0x89,
	0x6f, 0xb7, 0x62, 0x0e, 0xaa, 0x18, 0xbe, 0x1b,
	0xfc, 0x56, 0x3e, 0x4b, 0xc6, 0xd2, 0x79, 0x20,
	0x9a, 0xdb, 0xc0, 0xfe, 0x78, 0xcd, 0x5a, 0xf4,
	0x1f, 0xdd, 0xa8, 0x33, 0x88, 0x07, 0xc7, 0x31,
	0xb1, 0x12, 0x10, 0x59, 0x27, 0x80, 0xec, 0x5f,
	0x60, 0x51, 0x7f, 0xa9, 0x19, 0xb5, 0x4a, 0x0d,
	0x2d, 0xe5, 0x7a, 0x9f, 0x93, 0xc9, 0x9c, 0xef,
	0xa0, 0xe0, 0x3b, 0x4d, 0xae, 0x2a, 0xf5, 0xb0,
	0xc8, 0xeb, 0xbb, 0x3c, 0x83, 0x53, 0x99, 0x61,
	0x17, 0x2b, 0x04, 0x7e, 0xba, 0x77, 0xd6, 0x26,
	0xe1, 0x69, 0x14, 0x63, 0x55, 0x21, 0x0c, 0x7d,
};

/*
 * Equivalent inverse cipher (FIPS-197 section 5.3.5) on 32-bit words. State
 * column c is the little-endian word s[c] (byte r is row r).
 * k93_aes_inv_t[t][x] is InvSbox[x] times column t of the InvMixColumns
 * matrix: InvSubBytes, InvShiftRows and InvMixColumns in four lookups per
 * column. Table t is table 0 rotated left by 8 * t. The keys are the public,
 * fixed iBoot whitening constants (not device-unique), so the key-dependent
 * table indices leak no secret.
 */
static const k93_u32 k93_aes_inv_t[4][256] = {
	{
		0x50a7f451U, 0x5365417eU, 0xc3a4171aU, 0x965e273aU,
		0xcb6bab3bU, 0xf1459d1fU, 0xab58faacU, 0x9303e34bU,
		0x55fa3020U, 0xf66d76adU, 0x9176cc88U, 0x254c02f5U,
		0xfcd7e54fU, 0xd7cb2ac5U, 0x80443526U, 0x8fa362b5U,
		0x495ab1deU, 0x671bba25U, 0x980eea45U, 0xe1c0fe5dU,
		0x02752fc3U, 0x12f04c81U, 0xa397468dU, 0xc6f9d36bU,
		0xe75f8f03U, 0x959c9215U, 0xeb7a6dbfU, 0xda595295U,
		0x2d83bed4U, 0xd3217458U, 0x2969e049U, 0x44c8c98eU,
		0x6a89c275U, 0x78798ef4U, 0x6b3e5899U, 0xdd71b927U,
		0xb64fe1beU, 0x17ad88f0U, 0x66ac20c9U, 0xb43ace7dU,
		0x184adf63U, 0x82311ae5U, 0x60335197U, 0x457f5362U,
		0xe07764b1U, 0x84ae6bbbU, 0x1ca081feU, 0x942b08f9U,
		0x58684870U, 0x19fd458fU, 0x876cde94U, 0xb7f87b52U,
		0x23d373abU, 0xe2024b72U, 0x578f1fe3U, 0x2aab5566U,
		0x0728ebb2U, 0x03c2b52fU, 0x9a7bc586U, 0xa50837d3U,
		0xf2872830U, 0xb2a5bf23U, 0xba6a0302U, 0x5c8216edU,
		0x2b1ccf8aU, 0x92b479a7U, 0xf0f207f3U, 0xa1e2694eU,
		0xcdf4da65U, 0xd5be0506U, 0x1f6234d1U, 0x8afea6c4U,
		0x9d532e34U, 0xa055f3a2U, 0x32e18a05U, 0x75ebf6a4U,
		0x39ec830bU, 0xaaef6040U, 0x069f715eU, 0x51106ebdU,
		0xf98a213eU, 0x3d06dd96U, 0xae053eddU, 0x46bde64dU,
		0xb58d5491U, 0x055dc471U, 0x6fd40604U, 0xff155060U,
		0x24fb9819U, 0x97e9bdd6U, 0xcc434089U, 0x779ed967U,
		0xbd42e8b0U, 0x888b8907U, 0x385b19e7U, 0xdbeec879U,
		0x470a7ca1U, 0xe90f427cU, 0xc91e84f8U, 0x00000000U,
		0x83868009U, 0x48ed2b32U, 0xac70111eU, 0x4e725a6cU,
		0xfbff0efdU, 0x5638850fU, 0x1ed5ae3dU, 0x27392d36U,
		0x64d90f0aU, 0x21a65c68U, 0xd1545b9bU, 0x3a2e3624U,
		0xb1670a0cU, 0x0fe75793U, 0xd296eeb4U, 0x9e919b1bU,
		0x4fc5c080U, 0xa220dc61U, 0x694b775aU, 0x161a121cU,
		0x0aba93e2U, 0xe52aa0c0U, 0x43e0223cU, 0x1d171b12U,
		0x0b0d090eU, 0xadc78bf2U, 0xb9a8b62dU, 0xc8a91e14U,
		0x8519f157U, 0x4c0775afU, 0xbbdd99eeU, 0xfd607fa3U,
		0x9f2601f7U, 0xbcf5725cU, 0xc53b6644U, 0x347efb5bU,
		0x7629438bU, 0xdcc623cbU, 0x68fcedb6U, 0x63f1e4b8U,
		0xcadc31d7U, 0x10856342U, 0x40229713U, 0x2011c684U,
		0x7d244a85U, 0xf83dbbd2U, 0x1132f9aeU, 0x6da129c7U,
		0x4b2f9e1dU, 0xf330b2dcU, 0xec52860dU, 0xd0e3c177U,
		0x6c16b32bU, 0x99b970a9U, 0xfa489411U, 0x2264e947U,
		0xc48cfca8U, 0x1a3ff0a0U, 0xd82c7d56U, 0xef903322U,
		0xc74e4987U, 0xc1d138d9U, 0xfea2ca8cU, 0x360bd498U,
		0xcf81f5a6U, 0x28de7aa5U, 0x268eb7daU, 0xa4bfad3fU,
		0xe49d3a2cU, 0x0d927850U, 0x9bcc5f6aU, 0x62467e54U,
		0xc2138df6U, 0xe8b8d890U, 0x5ef7392eU, 0xf5afc382U,
		0xbe805d9fU, 0x7c93d069U, 0xa92dd56fU, 0xb31225cfU,
		0x3b99acc8U, 0xa77d1810U, 0x6e639ce8U, 0x7bbb3bdbU,
		0x097826cdU, 0xf418596eU, 0x01b79aecU, 0xa89a4f83U,
		0x656e95e6U, 0x7ee6ffaaU, 0x08cfbc21U, 0xe6e815efU,
		0xd99be7baU, 0xce366f4aU, 0xd4099feaU, 0xd67cb029U,
		0xafb2a431U, 0x31233f2aU, 0x3094a5c6U, 0xc066a235U,
		0x37bc4e74U, 0xa6ca82fcU, 0xb0d090e0U, 0x15d8a733U,
		0x4a9804f1U, 0xf7daec41U, 0x0e50cd7fU, 0x2ff69117U,
		0x8dd64d76U, 0x4db0ef43U, 0x544daaccU, 0xdf0496e4U,
		0xe3b5d19eU, 0x1b886a4cU, 0xb81f2cc1U, 0x7f516546U,
		0x04ea5e9dU, 0x5d358c01U, 0x737487faU, 0x2e410bfbU,
		0x5a1d67b3U, 0x52d2db92U, 0x335610e9U, 0x1347d66dU,
		0x8c61d79aU, 0x7a0ca137U, 0x8e14f859U, 0x893c13ebU,
		0xee27a9ceU, 0x35c961b7U, 0xede51ce1U, 0x3cb1477aU,
		0x59dfd29cU, 0x3f73f255U, 0x79ce1418U, 0xbf37c773U,
		0xeacdf753U, 0x5baafd5fU, 0x146f3ddfU, 0x86db4478U,
		0x81f3afcaU, 0x3ec468b9U, 0x2c342438U, 0x5f40a3c2U,
		0x72c31d16U, 0x0c25e2bcU, 0x8b493c28U, 0x41950dffU,
		0x7101a839U, 0xdeb30c08U, 0x9ce4b4d8U, 0x90c15664U,
		0x6184cb7bU, 0x70b632d5U, 0x745c6c48U, 0x4257b8d0U,
	},
	{
		0xa7f45150U, 0x65417e53U, 0xa4171ac3U, 0x5e273a96U,
		0x6bab3bcbU, 0x459d1ff1U, 0x58faacabU, 0x03e34b93U,
		0xfa302055U, 0x6d76adf6U, 0x76cc8891U, 0x4c02f525U,
		0xd7e54ffcU, 0xcb2ac5d7U, 0x44352680U, 0xa362b58fU,
		0x5ab1de49U, 0x1bba2567U, 0x0eea4598U, 0xc0fe5de1U,
		0x752fc302U, 0xf04c8112U, 0x97468da3U, 0xf9d36bc6U,
		0x5f8f03e7U, 0x9c921595U, 0x7a6dbfebU, 0x595295daU,
		0x83bed42dU, 0x217458d3U, 0x69e04929U, 0xc8c98e44U,
		0x89c2756aU, 0x798ef478U, 0x3e58996bU, 0x71b927ddU,
		0x4fe1beb6U, 0xad88f017U, 0xac20c966U, 0x3ace7db4U,
		0x4adf6318U, 0x311ae582U, 0x33519760U, 0x7f536245U,
		0x7764b1e0U, 0xae6bbb84U, 0xa081fe1cU, 0x2b08f994U,
		0x68487058U, 0xfd458f19U, 0x6cde9487U, 0xf87b52b7U,
		0xd373ab23U, 0x024b72e2U, 0x8f1fe357U, 0xab55662aU,
		0x28ebb207U, 0xc2b52f03U, 0x7bc5869aU, 0x0837d3a5U,
		0x872830f2U, 0xa5bf23b2U, 0x6a0302baU, 0x8216ed5cU,
		0x1ccf8a2bU, 0xb479a792U, 0xf207f3f0U, 0xe2694ea1U,
		0xf4da65cdU, 0xbe0506d5U, 0x6234d11fU, 0xfea6c48aU,
		0x532e349dU, 0x55f3a2a0U, 0xe18a0532U, 0xebf6a475U,
		0xec830b39U, 0xef6040aaU, 0x9f715e06U, 0x106ebd51U,
		0x8a213ef9U, 0x06dd963dU, 0x053eddaeU, 0xbde64d46U,
		0x8d5491b5U, 0x5dc47105U, 0xd406046fU, 0x155060ffU,
		0xfb981924U, 0xe9bdd697U, 0x434089ccU, 0x9ed96777U,
		0x42e8b0bdU, 0x8b890788U, 0x5b19e738U, 0xeec879dbU,
		0x0a7ca147U, 0x0f427ce9U, 0x1e84f8c9U, 0x00000000U,
		0x86800983U, 0xed2b3248U, 0x70111eacU, 0x725a6c4eU,
		0xff0efdfbU, 0x38850f56U, 0xd5ae3d1eU, 0x392d3627U,
		0xd90f0a64U, 0xa65c6821U, 0x545b9bd1U, 0x2e36243aU,
		0x670a0cb1U, 0xe757930fU, 0x96eeb4d2U, 0x919b1b9eU,
		0xc5c0804fU, 0x20dc61a2U, 0x4b775a69U, 0x1a121c16U,
		0xba93e20aU, 0x2aa0c0e5U, 0xe0223c43U, 0x171b121dU,
		0x0d090e0bU, 0xc78bf2adU, 0xa8b62db9U, 0xa91e14c8U,
		0x19f15785U, 0x0775af4cU, 0xdd99eebbU, 0x607fa3fdU,
		0x2601f79fU, 0xf5725cbcU, 0x3b6644c5U, 0x7efb5b34U,
		0x29438b76U, 0xc623cbdcU, 0xfcedb668U, 0xf1e4b863U,
		0xdc31d7caU, 0x85634210U, 0x22971340U, 0x11c68420U,
		0x244a857dU, 0x3dbbd2f8U, 0x32f9ae11U, 0xa129c76dU,
		0x2f9e1d4bU, 0x30b2dcf3U, 0x52860decU, 0xe3c177d0U,
		0x16b32b6cU, 0xb970a999U, 0x489411faU, 0x64e94722U,
		0x8cfca8c4U, 0x3ff0a01aU, 0x2c7d56d8U, 0x903322efU,
		0x4e4987c7U, 0xd138d9c1U, 0xa2ca8cfeU, 0x0bd49836U,
		0x81f5a6cfU, 0xde7aa528U, 0x8eb7da26U, 0xbfad3fa4U,
		0x9d3a2ce4U, 0x9278500dU, 0xcc5f6a9bU, 0x467e5462U,
		0x138df6c2U, 0xb8d890e8U, 0xf7392e5eU, 0xafc382f5U,
		0x805d9fbeU, 0x93d0697cU, 0x2dd56fa9U, 0x1225cfb3U,
		0x99acc83bU, 0x7d1810a7U, 0x639ce86eU, 0xbb3bdb7bU,
		0x7826cd09U, 0x18596ef4U, 0xb79aec01U, 0x9a4f83a8U,
		0x6e95e665U, 0xe6ffaa7eU, 0xcfbc2108U, 0xe815efe6U,
		0x9be7bad9U, 0x366f4aceU, 0x099fead4U, 0x7cb029d6U,
		0xb2a431afU, 0x233f2a31U, 0x94a5c630U, 0x66a235c0U,
		0xbc4e7437U, 0xca82fca6U, 0xd090e0b0U, 0xd8a73315U,
		0x9804f14aU, 0xdaec41f7U, 0x50cd7f0eU, 0xf691172fU,
		0xd64d768dU, 0xb0ef434dU, 0x4daacc54U, 0x0496e4dfU,
		0xb5d19ee3U, 0x886a4c1bU, 0x1f2cc1b8U, 0x5165467fU,
		0xea5e9d04U, 0x358c015dU, 0x7487fa73U, 0x410bfb2eU,
		0x1d67b35aU, 0xd2db9252U, 0x5610e933U, 0x47d66d13U,
		0x61d79a8cU, 0x0ca1377aU, 0x14f8598eU, 0x3c13eb89U,
		0x27a9ceeeU, 0xc961b735U, 0xe51ce1edU, 0xb1477a3cU,
		0xdfd29c59U, 0x73f2553fU, 0xce141879U, 0x37c773bfU,
		0xcdf753eaU, 0xaafd5f5bU, 0x6f3ddf14U, 0xdb447886U,
		0xf3afca81U, 0xc468b93eU, 0x3424382cU, 0x40a3c25fU,
		0xc31d1672U, 0x25e2bc0cU, 0x493c288bU, 0x950dff41U,
		0x01a83971U, 0xb30c08deU, 0xe4b4d89cU, 0xc1566490U,
		0x84cb7b61U, 0xb632d570U, 0x5c6c4874U, 0x57b8d042U,
	},
	{
		0xf45150a7U, 0x417e5365U, 0x171ac3a4U, 0x273a965eU,
		0xab3bcb6bU, 0x9d1ff145U, 0xfaacab58U, 0xe34b9303U,
		0x302055faU, 0x76adf66dU, 0xcc889176U, 0x02f5254cU,
		0xe54ffcd7U, 0x2ac5d7cbU, 0x35268044U, 0x62b58fa3U,
		0xb1de495aU, 0xba25671bU, 0xea45980eU, 0xfe5de1c0U,
		0x2fc30275U, 0x4c8112f0U, 0x468da397U, 0xd36bc6f9U,
		0x8f03e75fU, 0x9215959cU, 0x6dbfeb7aU, 0x5295da59U,
		0xbed42d83U, 0x7458d321U, 0xe0492969U, 0xc98e44c8U,
		0xc2756a89U, 0x8ef47879U, 0x58996b3eU, 0xb927dd71U,
		0xe1beb64fU, 0x88f017adU, 0x20c966acU, 0xce7db43aU,
		0xdf63184aU, 0x1ae58231U, 0x51976033U, 0x5362457fU,
		0x64b1e077U, 0x6bbb84aeU, 0x81fe1ca0U, 0x08f9942bU,
		0x48705868U, 0x458f19fdU, 0xde94876cU, 0x7b52b7f8U,
		0x73ab23d3U, 0x4b72e202U, 0x1fe3578fU, 0x55662aabU,
		0xebb20728U, 0xb52f03c2U, 0xc5869a7bU, 0x37d3a508U,
		0x2830f287U, 0xbf23b2a5U, 0x0302ba6aU, 0x16ed5c82U,
		0xcf8a2b1cU, 0x79a792b4U, 0x07f3f0f2U, 0x694ea1e2U,
		0xda65cdf4U, 0x0506d5beU, 0x34d11f62U, 0xa6c48afeU,
		0x2e349d53U, 0xf3a2a055U, 0x8a0532e1U, 0xf6a475ebU,
		0x830b39ecU, 0x6040aaefU, 0x715e069fU, 0x6ebd5110U,
		0x213ef98aU, 0xdd963d06U, 0x3eddae05U, 0xe64d46bdU,
		0x5491b58dU, 0xc471055dU, 0x06046fd4U, 0x5060ff15U,
		0x981924fbU, 0xbdd697e9U, 0x4089cc43U, 0xd967779eU,
		0xe8b0bd42U, 0x8907888bU, 0x19e7385bU, 0xc879dbeeU,
		0x7ca1470aU, 0x427ce90fU, 0x84f8c91eU, 0x00000000U,
		0x80098386U, 0x2b3248edU, 0x111eac70U, 0x5a6c4e72U,
		0x0efdfbffU, 0x850f5638U, 0xae3d1ed5U, 0x2d362739U,
		0x0f0a64d9U, 0x5c6821a6U, 0x5b9bd154U, 0x36243a2eU,
		0x0a0cb167U, 0x57930fe7U, 0xeeb4d296U, 0x9b1b9e91U,
		0xc0804fc5U, 0xdc61a220U, 0x775a694bU, 0x121c161aU,
		0x93e20abaU, 0xa0c0e52aU, 0x223c43e0U, 0x1b121d17U,
		0x090e0b0dU, 0x8bf2adc7U, 0xb62db9a8U, 0x1e14c8a9U,
		0xf1578519U, 0x75af4c07U, 0x99eebbddU, 0x7fa3fd60U,
		0x01f79f26U, 0x725cbcf5U, 0x6644c53bU, 0xfb5b347eU,
		0x438b7629U, 0x23cbdcc6U, 0xedb668fcU, 0xe4b863f1U,
		0x31d7cadcU, 0x63421085U, 0x97134022U, 0xc6842011U,
		0x4a857d24U, 0xbbd2f83dU, 0xf9ae1132U, 0x29c76da1U,
		0x9e1d4b2fU, 0xb2dcf330U, 0x860dec52U, 0xc177d0e3U,
		0xb32b6c16U, 0x70a999b9U, 0x9411fa48U, 0xe9472264U,
		0xfca8c48cU, 0xf0a01a3fU, 0x7d56d82cU, 0x3322ef90U,
		0x4987c74eU, 0x38d9c1d1U, 0xca8cfea2U, 0xd498360bU,
		0xf5a6cf81U, 0x7aa528deU, 0xb7da268eU, 0xad3fa4bfU,
		0x3a2ce49dU, 0x78500d92U, 0x5f6a9bccU, 0x7e546246U,
		0x8df6c213U, 0xd890e8b8U, 0x392e5ef7U, 0xc382f5afU,
		0x5d9fbe80U, 0xd0697c93U, 0xd56fa92dU, 0x25cfb312U,
		0xacc83b99U, 0x1810a77dU, 0x9ce86e63U, 0x3bdb7bbbU,
		0x26cd0978U, 0x596ef418U, 0x9aec01b7U, 0x4f83a89aU,
		0x95e6656eU, 0xffaa7ee6U, 0xbc2108cfU, 0x15efe6e8U,
		0xe7bad99bU, 0x6f4ace36U, 0x9fead409U, 0xb029d67cU,
		0xa431afb2U, 0x3f2a3123U, 0xa5c63094U, 0xa235c066U,
		0x4e7437bcU, 0x82fca6caU, 0x90e0b0d0U, 0xa73315d8U,
		0x04f14a98U, 0xec41f7daU, 0xcd7f0e50U, 0x91172ff6U,
		0x4d768dd6U, 0xef434db0U, 0xaacc544dU, 0x96e4df04U,
		0xd19ee3b5U, 0x6a4c1b88U, 0x2cc1b81fU, 0x65467f51U,
		0x5e9d04eaU, 0x8c015d35U, 0x87fa7374U, 0x0bfb2e41U,
		0x67b35a1dU, 0xdb9252d2U, 0x10e93356U, 0xd66d1347U,
		0xd79a8c61U, 0xa1377a0cU, 0xf8598e14U, 0x13eb893cU,
		0xa9ceee27U, 0x61b735c9U, 0x1ce1ede5U, 0x477a3cb1U,
		0xd29c59dfU, 0xf2553f73U, 0x141879ceU, 0xc773bf37U,
		0xf753eacdU, 0xfd5f5baaU, 0x3ddf146fU, 0x447886dbU,
		0xafca81f3U, 0x68b93ec4U, 0x24382c34U, 0xa3c25f40U,
		0x1d1672c3U, 0xe2bc0c25U, 0x3c288b49U, 0x0dff4195U,
		0xa8397101U, 0x0c08deb3U, 0xb4d89ce4U, 0x566490c1U,
		0xcb7b6184U, 0x32d570b6U, 0x6c48745cU, 0xb8d04257U,
	},
	{
		0x5150a7f4U, 0x7e536541U, 0x1ac3a417U, 0x3a965e27U,
		0x3bcb6babU, 0x1ff1459dU, 0xacab58faU, 0x4b9303e3U,
		0x2055fa30U, 0xadf66d76U, 0x889176ccU, 0xf5254c02U,
		0x4ffcd7e5U, 0xc5d7cb2aU, 0x26804435U, 0xb58fa362U,
		0xde495ab1U, 0x25671bbaU, 0x45980eeaU, 0x5de1c0feU,
		0xc302752fU, 0x8112f04cU, 0x8da39746U, 0x6bc6f9d3U,
		0x03e75f8fU, 0x15959c92U, 0xbfeb7a6dU, 0x95da5952U,
		0xd42d83beU, 0x58d32174U, 0x492969e0U, 0x8e44c8c9U,
		0x756a89c2U, 0xf478798eU, 0x996b3e58U, 0x27dd71b9U,
		0xbeb64fe1U, 0xf017ad88U, 0xc966ac20U, 0x7db43aceU,
		0x63184adfU, 0xe582311aU, 0x97603351U, 0x62457f53U,
		0xb1e07764U, 0xbb84ae6bU, 0xfe1ca081U, 0xf9942b08U,
		0x70586848U, 0x8f19fd45U, 0x94876cdeU, 0x52b7f87bU,
		0xab23d373U, 0x72e2024bU, 0xe3578f1fU, 0x662aab55U,
		0xb20728ebU, 0x2f03c2b5U, 0x869a7bc5U, 0xd3a50837U,
		0x30f28728U, 0x23b2a5bfU, 0x02ba6a03U, 0xed5c8216U,
		0x8a2b1ccfU, 0xa792b479U, 0xf3f0f207U, 0x4ea1e269U,
		0x65cdf4daU, 0x06d5be05U, 0xd11f6234U, 0xc48afea6U,
		0x349d532eU, 0xa2a055f3U, 0x0532e18aU, 0xa475ebf6U,
		0x0b39ec83U, 0x40aaef60U, 0x5e069f71U, 0xbd51106eU,
		0x3ef98a21U, 0x963d06ddU, 0xddae053eU, 0x4d46bde6U,
		0x91b58d54U, 0x71055dc4U, 0x046fd406U, 0x60ff1550U,
		0x1924fb98U, 0xd697e9bdU, 0x89cc4340U, 0x67779ed9U,
		0xb0bd42e8U, 0x07888b89U, 0xe7385b19U, 0x79dbeec8U,
		0xa1470a7cU, 0x7ce90f42U, 0xf8c91e84U, 0x00000000U,
		0x09838680U, 0x3248ed2bU, 0x1eac7011U, 0x6c4e725aU,
		0xfdfbff0eU, 0x0f563885U, 0x3d1ed5aeU, 0x3627392dU,
		0x0a64d90fU, 0x6821a65cU, 0x9bd1545bU, 0x243a2e36U,
		0x0cb1670aU, 0x930fe757U, 0xb4d296eeU, 0x1b9e919bU,
		0x804fc5c0U, 0x61a220dcU, 0x5a694b77U, 0x1c161a12U,
		0xe20aba93U, 0xc0e52aa0U, 0x3c43e022U, 0x121d171bU,
		0x0e0b0d09U, 0xf2adc78bU, 0x2db9a8b6U, 0x14c8a91eU,
		0x578519f1U, 0xaf4c0775U, 0xeebbdd99U, 0xa3fd607fU,
		0xf79f2601U, 0x5cbcf572U, 0x44c53b66U, 0x5b347efbU,
		0x8b762943U, 0xcbdcc623U, 0xb668fcedU, 0xb863f1e4U,
		0xd7cadc31U, 0x42108563U, 0x13402297U, 0x842011c6U,
		0x857d244aU, 0xd2f83dbbU, 0xae1132f9U, 0xc76da129U,
		0x1d4b2f9eU, 0xdcf330b2U, 0x0dec5286U, 0x77d0e3c1U,
		0x2b6c16b3U, 0xa999b970U, 0x11fa4894U, 0x472264e9U,
		0xa8c48cfcU, 0xa01a3ff0U, 0x56d82c7dU, 0x22ef9033U,
		0x87c74e49U, 0xd9c1d138U, 0x8cfea2caU, 0x98360bd4U,
		0xa6cf81f5U, 0xa528de7aU, 0xda268eb7U, 0x3fa4bfadU,
		0x2ce49d3aU, 0x500d9278U, 0x6a9bcc5fU, 0x5462467eU,
		0xf6c2138dU, 0x90e8b8d8U, 0x2e5ef739U, 0x82f5afc3U,
		0x9fbe805dU, 0x697c93d0U, 0x6fa92dd5U, 0xcfb31225U,
		0xc83b99acU, 0x10a77d18U, 0xe86e639cU, 0xdb7bbb3bU,
		0xcd097826U, 0x6ef41859U, 0xec01b79aU, 0x83a89a4fU,
		0xe6656e95U, 0xaa7ee6ffU, 0x2108cfbcU, 0xefe6e815U,
		0xbad99be7U, 0x4ace366fU, 0xead4099fU, 0x29d67cb0U,
		0x31afb2a4U, 0x2a31233fU, 0xc63094a5U, 0x35c066a2U,
		0x7437bc4eU, 0xfca6ca82U, 0xe0b0d090U, 0x3315d8a7U,
		0xf14a9804U, 0x41f7daecU, 0x7f0e50cdU, 0x172ff691U,
		0x768dd64dU, 0x434db0efU, 0xcc544daaU, 0xe4df0496U,
		0x9ee3b5d1U, 0x4c1b886aU, 0xc1b81f2cU, 0x467f5165U,
		0x9d04ea5eU, 0x015d358cU, 0xfa737487U, 0xfb2e410bU,
		0xb35a1d67U, 0x9252d2dbU, 0xe9335610U, 0x6d1347d6U,
		0x9a8c61d7U, 0x377a0ca1U, 0x598e14f8U, 0xeb893c13U,
		0xceee27a9U, 0xb735c961U, 0xe1ede51cU, 0x7a3cb147U,
		0x9c59dfd2U, 0x553f73f2U, 0x1879ce14U, 0x73bf37c7U,
		0x53eacdf7U, 0x5f5baafdU, 0xdf146f3dU, 0x7886db44U,
		0xca81f3afU, 0xb93ec468U, 0x382c3424U, 0xc25f40a3U,
		0x1672c31dU, 0xbc0c25e2U, 0x288b493cU, 0xff41950dU,
		0x397101a8U, 0x08deb30cU, 0xd89ce4b4U, 0x6490c156U,
		0x7b6184cbU, 0xd570b632U, 0x48745c6cU, 0xd04257b8U,
	},
};

static void aes_put_le32(k93_u8 *p, k93_u32 v)
{
	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
	p[3] = v >> 24;
}

#define AES_INV_T(t, x) k93_aes_inv_t[t][(x) & 0xff]
#define AES_INV_S(x, shift) ((k93_u32)k93_aes_inv_sbox[((x) >> (shift)) & 0xff] << (shift))

/* InvMixColumns of one round-key column: InvT[Sbox[b]] cancels InvSubBytes. */
static k93_u32 aes_inv_mix_word(k93_u32 w)
{
	return AES_INV_T(0, k93_aes_sbox[w & 0xff]) ^
	       AES_INV_T(1, k93_aes_sbox[(w >> 8) & 0xff]) ^
	       AES_INV_T(2, k93_aes_sbox[(w >> 16) & 0xff]) ^
	       AES_INV_T(3, k93_aes_sbox[w >> 24]);
}

void k93_aes128_expand(struct k93_aes128 *ctx, const k93_u8 key[16])
{
	static const k93_u8 rcon[10] = {
		0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1b, 0x36
	};
	k93_u32 w[44];
	unsigned int i, round;

	for (i = 0; i < 4; i++)
		w[i] = get_le32(key + 4 * i);
	for (i = 4; i < 44; i++) {
		k93_u32 t = w[i - 1];

		if (!(i % 4))
			t = ((k93_u32)k93_aes_sbox[(t >> 8) & 0xff] ^ rcon[i / 4 - 1]) |
			    (k93_u32)k93_aes_sbox[(t >> 16) & 0xff] << 8 |
			    (k93_u32)k93_aes_sbox[t >> 24] << 16 |
			    (k93_u32)k93_aes_sbox[t & 0xff] << 24;
		w[i] = w[i - 4] ^ t;
	}
	/* drk[4r..4r+3]: round 10 - r; rounds 9..1 pass through InvMixColumns. */
	for (i = 0; i < 4; i++) {
		ctx->drk[i] = w[40 + i];
		ctx->drk[40 + i] = w[i];
	}
	for (round = 1; round < 10; round++)
		for (i = 0; i < 4; i++)
			ctx->drk[4 * round + i] = aes_inv_mix_word(w[4 * (10 - round) + i]);
}

/*
 * One block, four state words in place; dk is the 44-word inverse schedule.
 * Always inlined: with two callers clang -O2 keeps it out of line, and the
 * call then passes the state through the stack (with a stack canary) on
 * every block.
 */
static inline __attribute__((__always_inline__)) void aes_decrypt_words(const k93_u32 *dk, k93_u32 *w0, k93_u32 *w1,
				     k93_u32 *w2, k93_u32 *w3)
{
	k93_u32 s0 = *w0 ^ dk[0], s1 = *w1 ^ dk[1], s2 = *w2 ^ dk[2], s3 = *w3 ^ dk[3];
	k93_u32 t0, t1, t2, t3;
	unsigned int round;

	/* InvShiftRows: row r of column c comes from column (c - r) mod 4. */
	for (round = 1; round < 10; round++) {
		dk += 4;
		t0 = AES_INV_T(0, s0) ^ AES_INV_T(1, s3 >> 8) ^
		     AES_INV_T(2, s2 >> 16) ^ AES_INV_T(3, s1 >> 24) ^ dk[0];
		t1 = AES_INV_T(0, s1) ^ AES_INV_T(1, s0 >> 8) ^
		     AES_INV_T(2, s3 >> 16) ^ AES_INV_T(3, s2 >> 24) ^ dk[1];
		t2 = AES_INV_T(0, s2) ^ AES_INV_T(1, s1 >> 8) ^
		     AES_INV_T(2, s0 >> 16) ^ AES_INV_T(3, s3 >> 24) ^ dk[2];
		t3 = AES_INV_T(0, s3) ^ AES_INV_T(1, s2 >> 8) ^
		     AES_INV_T(2, s1 >> 16) ^ AES_INV_T(3, s0 >> 24) ^ dk[3];
		s0 = t0;
		s1 = t1;
		s2 = t2;
		s3 = t3;
	}
	dk += 4;
	*w0 = (AES_INV_S(s0, 0) | AES_INV_S(s3, 8) | AES_INV_S(s2, 16) |
	       AES_INV_S(s1, 24)) ^ dk[0];
	*w1 = (AES_INV_S(s1, 0) | AES_INV_S(s0, 8) | AES_INV_S(s3, 16) |
	       AES_INV_S(s2, 24)) ^ dk[1];
	*w2 = (AES_INV_S(s2, 0) | AES_INV_S(s1, 8) | AES_INV_S(s0, 16) |
	       AES_INV_S(s3, 24)) ^ dk[2];
	*w3 = (AES_INV_S(s3, 0) | AES_INV_S(s2, 8) | AES_INV_S(s1, 16) |
	       AES_INV_S(s0, 24)) ^ dk[3];
}

void k93_aes128_decrypt_block(const struct k93_aes128 *ctx, const k93_u8 in[16],
			      k93_u8 out[16])
{
	k93_u32 w0 = get_le32(in), w1 = get_le32(in + 4);
	k93_u32 w2 = get_le32(in + 8), w3 = get_le32(in + 12);

	aes_decrypt_words(ctx->drk, &w0, &w1, &w2, &w3);
	aes_put_le32(out, w0);
	aes_put_le32(out + 4, w1);
	aes_put_le32(out + 8, w2);
	aes_put_le32(out + 12, w3);
}

int k93_aes128_cbc_decrypt(const struct k93_aes128 *ctx, const k93_u8 iv[16],
			   const k93_u8 *in, k93_u8 *out, size_t len)
{
	k93_u32 p0, p1, p2, p3;
	size_t off;

	if (!ctx || !iv || !in || !out || len % 16)
		return -EINVAL;
	p0 = get_le32(iv);
	p1 = get_le32(iv + 4);
	p2 = get_le32(iv + 8);
	p3 = get_le32(iv + 12);
	for (off = 0; off < len; off += 16) {
		/* The ciphertext is read in full first, so in == out is safe. */
		k93_u32 c0 = get_le32(in + off), c1 = get_le32(in + off + 4);
		k93_u32 c2 = get_le32(in + off + 8), c3 = get_le32(in + off + 12);
		k93_u32 w0 = c0, w1 = c1, w2 = c2, w3 = c3;

		aes_decrypt_words(ctx->drk, &w0, &w1, &w2, &w3);
		aes_put_le32(out + off, w0 ^ p0);
		aes_put_le32(out + off + 4, w1 ^ p1);
		aes_put_le32(out + off + 8, w2 ^ p2);
		aes_put_le32(out + off + 12, w3 ^ p3);
		p0 = c0;
		p1 = c1;
		p2 = c2;
		p3 = c3;
	}
	return 0;
}

/* ---- Live read-only mount (Stage R5d/R6 sequence) ---- */

/*
 * K93 runs CONFIG_PREEMPT_NONE=y: a mount reads thousands of pages from one
 * insmod and a large request loops in queue_rq, so yield on every page. All
 * callers are process context (module init, BLK_MQ_F_BLOCKING queue_rq
 * under a mutex); none holds a spinlock or runs in atomic context.
 */
static void live_yield(void)
{
#ifdef __KERNEL__
	cond_resched();
#endif
}

static int live_read(struct k93_ftl_live *live, k93_u32 pce, k93_u32 row)
{
	int err;

	live_yield();
	live->stats.nand_reads++;
	err = live->read(live->ctx, pce, row, &live->page);
	/* Erased and uncorrectable pages are data; anything else aborts. */
	if (err > 0)
		return -EIO;
	return err;
}

static bool live_soft_error(int err)
{
	return err == -ENODATA || err == -EBADMSG;
}

/*
 * k93_vsvfl_vpn_to_phys_150011() with the rsvd_map scan (2 * per_bank_rsvd
 * entries and a division per entry) replaced by the LUT built at mount.
 * The host test checks both agree on every VPN.
 */
int k93_live_vpn_to_phys(const struct k93_ftl_live *live, k93_u32 vpn,
			 k93_u32 *pce, k93_u32 *row)
{
	k93_u32 vbank = vpn % K93_BANKS, vpage = vpn / K93_BANKS;
	k93_u32 ce = vbank % K93_VSVFL_CES, page, pblock;
	int err;

	if (!live || !pce || !row || !live->remap_lut_ready || !live->remap[ce].ready)
		return -EINVAL;
	/* vblk >= usable_blks would alias a spare in the reserved pool. */
	if (vpage / K93_PAGES_PER_BLOCK >= live->remap[ce].usable_blks)
		return -ERANGE;
	err = k93_vsvfl_v2p_150011(vbank, vpage, &ce, &page);
	if (err)
		return err;
	pblock = page / K93_PAGES_PER_BLOCK;
	if (pblock >= K93_BLOCKS_PER_CE)
		return -EINVAL;
	*pce = ce;
	*row = (k93_u32)live->remap_lut[ce][pblock] * K93_PAGES_PER_BLOCK +
	       page % K93_PAGES_PER_BLOCK;
	return 0;
}

/* No VPN resolves through the LUT until the next live_build_remap_lut(). */
static void live_drop_remap_lut(struct k93_ftl_live *live)
{
	live->remap_lut_ready = false;
	memset(live->remap_lut, 0, sizeof(live->remap_lut));
}

static int live_build_remap_lut(struct k93_ftl_live *live)
{
	k93_u32 pce;
	int err;

	live_drop_remap_lut(live);
	for (pce = 0; pce < K93_VSVFL_CES; pce++) {
		err = k93_vsvfl_build_remap_lut(&live->remap[pce], live->remap_lut[pce]);
		if (err)
			return err;
	}
	live->remap_lut_ready = true;
	return 0;
}

static int live_read_vpn(struct k93_ftl_live *live, k93_u32 vpn, k93_u32 *row_out)
{
	k93_u32 pce, row;
	int err;

	if (vpn >= live->max_vpn)
		return -ERANGE;
	err = k93_live_vpn_to_phys(live, vpn, &pce, &row);
	if (err)
		return err;
	if (row_out)
		*row_out = row;
	return live_read(live, pce, row);
}

/* Decrypts an 8 KiB raw NAND payload into out (NEON cbc(aes) when active, else C InvT). */
static void live_decrypt_buf(struct k93_ftl_live *live, const struct k93_aes128 *key,
			     k93_u32 iv_seed, const k93_u8 *in, k93_u8 *out)
{
	k93_u8 iv[16];

	k93_lfsr_iv_0x80000061(iv_seed, iv);
#ifdef __KERNEL__
	if (READ_ONCE(k93_neon_aes) && live->aes_buf) {
		struct skcipher_request *req = NULL;

		if (key == &live->usr_key)
			req = live->usr_req;
		else if (key == &live->sys_key)
			req = live->sys_req;
		if (req) {
			DECLARE_CRYPTO_WAIT(wait);
			struct scatterlist sg;
			int ret;

			memcpy(live->aes_buf, in, K93_DATA_BYTES);
			sg_init_one(&sg, live->aes_buf, K93_DATA_BYTES);
			skcipher_request_set_callback(req, CRYPTO_TFM_REQ_MAY_SLEEP,
						      crypto_req_done, &wait);
			skcipher_request_set_crypt(req, &sg, &sg, K93_DATA_BYTES, iv);
			ret = crypto_wait_req(crypto_skcipher_decrypt(req), &wait);
			if (!ret) {
				memcpy(out, live->aes_buf, K93_DATA_BYTES);
				return;
			}
			/* Reload IV because failed skcipher_decrypt may have mutated it. */
			k93_lfsr_iv_0x80000061(iv_seed, iv);
		}
	}
#else
	(void)live;
#endif
	k93_aes128_cbc_decrypt(key, iv, in, out, K93_DATA_BYTES);
}

/* Decrypts live->page.data into out. */
static void live_decrypt(struct k93_ftl_live *live, const struct k93_aes128 *key,
			 k93_u32 iv_seed, k93_u8 *out)
{
	live_decrypt_buf(live, key, iv_seed, live->page.data, out);
}

static void live_spare(const struct k93_ftl_live *live, struct k93_yaftl_spare *spare)
{
	k93_yaftl_decode_spare(live->page.metadata, spare);
}

/* Step 1: DEVICEINFOBBT and the newest valid VSVFLCxt on one pCE. */
static int live_load_vsvfl(struct k93_ftl_live *live, k93_u32 pce,
			   struct k93_vsvfl_cxt_summary *best)
{
	static const char bbt_magic[] = "DEVICEINFOBBT";
	struct k93_vsvfl_cxt_summary sum;
	k93_u32 block, page;
	bool found = false;
	int err;

	for (block = K93_BLOCKS_PER_CE - 1; block + 5 >= K93_BLOCKS_PER_CE; block--) {
		k93_u32 row = block * K93_PAGES_PER_BLOCK;

		err = live_read(live, pce, row);
		if (live_soft_error(err))
			continue;
		if (err)
			return err;
		live_decrypt(live, &live->sys_key, row, live->plain);
		if (!memcmp(live->plain, bbt_magic, sizeof(bbt_magic) - 1)) {
			found = true;
			break;
		}
	}
	if (!found)
		return -ENODEV;

	{
		k93_u16 cxt_blks[4] = { K93_LIVE_VFL_CXT_BLOCK, 0xffff, 0xffff, 0xffff };
		k93_u32 best_blk = 0, best_page = 0;
		unsigned int bi, copy;
		bool seeded = false;

		/* Seed vfl_cxt_blks[4] from the first readable VFL context in blocks 16..31. */
		for (block = K93_LIVE_VFL_CXT_BLOCK; block < 32 && !seeded; block++) {
			for (copy = 0; copy < 8; copy++) {
				k93_u32 row = block * K93_PAGES_PER_BLOCK + copy;

				err = live_read(live, pce, row);
				if (err == -ENODATA)
					break;
				if (err == -EBADMSG)
					continue;
				if (err)
					return err;
				live_decrypt(live, &live->sys_key, row, live->plain);
				if (!k93_vsvfl_parse_context(live->plain, &sum)) {
					memcpy(cxt_blks, sum.vfl_cxt_blks, sizeof(cxt_blks));
					seeded = true;
					break;
				}
			}
		}

		/*
		 * Scan all 4 blocks in the VSVFL context ring (with 8-copy slot
		 * redundancy) and select the valid context with the highest usn_inc.
		 */
		found = false;
		for (bi = 0; bi < 4; bi++) {
			k93_u32 blk = cxt_blks[bi];
			unsigned int prev;
			bool dup = false;

			if (blk >= K93_BLOCKS_PER_CE)
				continue;
			for (prev = 0; prev < bi; prev++) {
				if (cxt_blks[prev] == blk) {
					dup = true;
					break;
				}
			}
			if (dup)
				continue;

			for (page = 0; page < K93_PAGES_PER_BLOCK; page += 8) {
				bool slot_blank = false;

				for (copy = 0; copy < 8; copy++) {
					k93_u32 row = blk * K93_PAGES_PER_BLOCK + page + copy;

					err = live_read(live, pce, row);
					if (err == -ENODATA) {
						if (copy == 0)
							slot_blank = true;
						break;
					}
					if (err == -EBADMSG)
						continue;
					if (err)
						return err;
					live_decrypt(live, &live->sys_key, row, live->plain);
					if (k93_vsvfl_load_remap(live->plain, &live->remap_scratch) ||
					    k93_vsvfl_parse_context(live->plain, &sum))
						continue;
					if (!found || sum.usn_inc > best->usn_inc) {
						live->remap[pce] = live->remap_scratch;
						*best = sum;
						best_blk = blk;
						best_page = page + copy;
						found = true;
					}
					break;
				}
				if (slot_blank)
					break;
			}
		}
#ifdef __KERNEL__
		if (found)
			pr_info("k93-nand-ro: pCE%u vfl_cxt blk=%u page=%u usn=0x%x blks=[%u,%u,%u,%u]\n",
				pce, best_blk, best_page, best->usn_inc,
				best->vfl_cxt_blks[0], best->vfl_cxt_blks[1],
				best->vfl_cxt_blks[2], best->vfl_cxt_blks[3]);
#else
		(void)best_blk;
		(void)best_page;
#endif
	}
	return found ? 0 : -ENODEV;
}

/* Step 2: newest CX01 slot inside one control superblock. */
static int live_find_cx01(struct k93_ftl_live *live, k93_u32 cb, k93_u32 *vpn_out,
			  k93_u32 *usn_out)
{
	struct k93_yaftl_spare spare;
	k93_u32 base = cb * K93_LIVE_SUBLK_PAGES, lo = 0, hi = K93_LIVE_SUBLK_PAGES - 1;
	k93_u32 off, row, stop;
	int err;

	err = live_read_vpn(live, base, &row);
	if (live_soft_error(err))
		return -ENOENT;
	if (err)
		return err;
	live_decrypt(live, &live->sys_key, row, live->plain);
	if (memcmp(live->plain, "CX01", 4))
		return -ENOENT;
	live_spare(live, &spare);
	*vpn_out = base;
	*usn_out = spare.usn;

	while (lo < hi) {
		k93_u32 mid = (lo + hi + 1) / 2;

		err = live_read_vpn(live, base + mid, NULL);
		if (err == -ENODATA)
			hi = mid - 1;
		else if (!err || err == -EBADMSG)
			lo = mid;
		else
			return err;
	}
	/* Walk back over at most 64 pages, as Stage R5d does. */
	stop = lo >= K93_LIVE_CX01_WALK - 1 ? lo - (K93_LIVE_CX01_WALK - 1) : 0;
	for (off = lo + 1; off-- > stop;) {
		err = live_read_vpn(live, base + off, &row);
		if (live_soft_error(err))
			continue;
		if (err)
			return err;
		live_spare(live, &spare);
		live_decrypt(live, &live->sys_key, row, live->plain);
		if (!memcmp(live->plain, "CX01", 4) &&
		    (spare.type & K93_YAFTL_PAGETYPE_CXT)) {
			*vpn_out = base + off;
			*usn_out = spare.usn;
			break;
		}
	}
	return 0;
}

static k93_u32 live_le32(const k93_u8 *p)
{
	return (k93_u32)p[0] | (k93_u32)p[1] << 8 | (k93_u32)p[2] << 16 |
	       (k93_u32)p[3] << 24;
}

/* Steps 2-3: newest CX01 across control blocks, then the tocArray baseline. */
static int live_load_cx01(struct k93_ftl_live *live)
{
	k93_u32 i, best_vpn = 0, best_usn = 0, toc_ppb, toc_vpn, row;
	k93_u32 *baseline = live->toc_spill;
	bool found = false;
	int err;

	for (i = 0; i < 3; i++) {
		k93_u32 cb = live->control_blks[i], vpn, usn;

		if (cb >= live->usable_blks)
			continue;
		err = live_find_cx01(live, cb, &vpn, &usn);
		if (err == -ENOENT)
			continue;
		if (err)
			return err;
		if (!found || usn > best_usn) {
			best_vpn = vpn;
			best_usn = usn;
			found = true;
		}
	}
	if (!found)
		return -ENODEV;

	err = live_read_vpn(live, best_vpn, &row);
	if (err)
		return err == -ENODATA ? -EIO : err;
	live_decrypt(live, &live->sys_key, row, live->plain);
	live->toc_arr_len = k93_get_le16(live->plain + 0x5c);
	toc_ppb = k93_get_le16(live->plain + 0x5e);
	if (!live->toc_arr_len || live->toc_arr_len > K93_LIVE_TOC_ENTRIES ||
	    !toc_ppb || toc_ppb >= K93_LIVE_SUBLK_PAGES)
		return -EBADMSG;
	if (live->usable_blks > K93_LIVE_MAX_BLKS)
		return -EBADMSG;
	live->cxt_vpn = best_vpn;
	live->cxt_usn = best_usn;
	live->toc_ppb = toc_ppb;

	/* OpeniBoot YAFTL_readCxtInfo: tocArray at +2*tpb+2 (one page here). */
	toc_vpn = best_vpn + 2 * toc_ppb + 2;
	err = live_read_vpn(live, toc_vpn, &row);
	if (err)
		return live_soft_error(err) ? -EIO : err;
	live_decrypt(live, &live->sys_key, row, live->plain);
	for (i = 0; i < live->toc_arr_len; i++) {
		k93_u32 vpn = live_le32(live->plain + i * 4);

		/* Corrupt entries are poisoned below, never served as holes. */
		baseline[i] = vpn != K93_UNMAPPED && vpn >= live->max_vpn ?
			      K93_UNMAPPED : vpn;
	}
	err = k93_yaftl_replay_init(&live->replay, live->slots, live->toc_arr_len,
				    baseline, live->cxt_usn, live->max_vpn);
	memset(baseline, 0, live->toc_arr_len * sizeof(*baseline));
	live->toc_spill_valid = false;
	if (err)
		return err;
	for (i = 0; i < live->toc_arr_len; i++) {
		k93_u32 vpn = live_le32(live->plain + i * 4);

		if (vpn == K93_UNMAPPED || vpn < live->max_vpn)
			continue;
		err = k93_yaftl_replay_poison(&live->replay, i);
		if (err)
			return err;
		live->stats.toc_poisoned++;
	}

	/*
	 * blockArray statuses follow the one tocArray page (live Stage R5c:
	 * cxt+4 tocArray, cxt+5 statuses), one byte per superblock. Every
	 * superblock the context knew as an index block is scanned, even if
	 * its page 0 is erased or unreadable.
	 */
	err = live_read_vpn(live, toc_vpn + 1, &row);
	if (err)
		return live_soft_error(err) ? -EIO : err;
	live_decrypt(live, &live->sys_key, row, live->plain);
	memcpy(live->blk_status, live->plain, live->usable_blks);
	live->index_count = 0;
	for (i = 0; i < live->usable_blks; i++) {
		k93_u8 status = live->plain[i];

		if (status != K93_YAFTL_BLOCKSTATUS_I_GC &&
		    status != K93_YAFTL_BLOCKSTATUS_I_ALLOCATED &&
		    status != K93_YAFTL_BLOCKSTATUS_I_CURRENT)
			continue;
		if (live->index_count == K93_LIVE_MAX_INDEX_BLKS)
			return -E2BIG;
		live->index_blks[live->index_count++] = i;
	}
	live->stats.index_from_status = live->index_count;
	return 0;
}

static bool live_index_listed(const struct k93_ftl_live *live, k93_u32 vblk)
{
	k93_u32 i;

	for (i = 0; i < live->index_count; i++)
		if (live->index_blks[i] == vblk)
			return true;
	return false;
}

/*
 * OpeniBoot YAFTL_Restore block discovery: the first readable page decides
 * the superblock's type, so uncorrectable pages are skipped. Superblocks are
 * programmed from page 0 upward, so an erased page 0 on a superblock the
 * CX01 recorded as FREE is a free superblock (one read). If the CX01 recorded
 * it as anything else, an erased page 0 is an anomaly, and the rest of row 0
 * (one page per bank, at most K93_BANKS - 1 reads) is probed so it cannot
 * hide an index superblock. Index superblocks the CX01 knew are already
 * listed, and one allocated after the CX01 has page 0 programmed. Returns 0
 * with the spare in live->page, -ENODATA for a free superblock, or a hard
 * error.
 */
static int live_probe_sublk(struct k93_ftl_live *live, k93_u32 vblk)
{
	k93_u32 base = vblk * K93_LIVE_SUBLK_PAGES, off;
	int err;

	for (off = 0; off < K93_LIVE_SUBLK_PAGES - live->toc_ppb; off++) {
		err = live_read_vpn(live, base + off, NULL);
		if (!err)
			return 0;
		if (err == -ENODATA &&
		    (off + 1 >= K93_BANKS ||
		     live->blk_status[vblk] == K93_YAFTL_BLOCKSTATUS_FREE))
			return -ENODATA;
		if (!live_soft_error(err))
			return err;
	}
	return -ENODATA;
}

/* Step 4: read-only YAFTL_Restore over every live PAGETYPE_INDEX superblock. */
static int live_restore(struct k93_ftl_live *live)
{
	struct k93_yaftl_spare spare;
	k93_u32 vblk, i, off;
	int err;

	for (vblk = 0; vblk < live->usable_blks; vblk++) {
		live_yield();
		if (live_index_listed(live, vblk))
			continue;
		err = live_probe_sublk(live, vblk);
		if (err == -ENODATA)
			continue;
		if (err)
			return err;
		live_spare(live, &spare);
		if (!(spare.type & K93_YAFTL_PAGETYPE_INDEX))
			continue;
		if (live->index_count == K93_LIVE_MAX_INDEX_BLKS)
			return -E2BIG;
		live->index_blks[live->index_count++] = vblk;
	}
	live->stats.index_blocks = live->index_count;

	/*
	 * Walk every non-BTOC page, as OpeniBoot restoreIndexBlock does when the
	 * BTOC is not usable: an erased or uncorrectable run never ends the
	 * scan, so a newer index copy anywhere in the superblock is replayed.
	 */
	for (i = 0; i < live->index_count; i++) {
		k93_u32 base = live->index_blks[i] * K93_LIVE_SUBLK_PAGES;

		for (off = 0; off < K93_LIVE_SUBLK_PAGES - live->toc_ppb; off++) {
			err = live_read_vpn(live, base + off, NULL);
			if (live_soft_error(err))
				continue;
			if (err)
				return err;
			live_spare(live, &spare);
			if (spare.type != K93_YAFTL_PAGETYPE_INDEX)
				continue;
			live->stats.index_pages++;
			err = k93_yaftl_select_newest_index_entry(&live->replay,
								  base + off, &spare);
			if (err < 0) {
				if (!live->replay.ready)
					return err;
				live->stats.skipped++;
			} else if (err == K93_REPLAY_ADOPTED) {
				live->stats.adopted++;
			} else if (err == K93_REPLAY_SAME_BLK_TIE) {
				live->stats.same_blk_ties++;
			} else if (err == K93_REPLAY_CONFLICT) {
#ifdef __KERNEL__
				const struct k93_yaftl_toc_slot *slot =
					&live->replay.slots[spare.lpn];

				if (live->stats.conflicts < K93_LIVE_CROSS_BLK_LOG)
					pr_warn("k93-nand-ro: cross-block usn tie: toc=%u usn=0x%08x a=%u:%u b=%u:%u (fail closed)\n",
						spare.lpn, spare.usn,
						slot->cand_vpn / K93_LIVE_SUBLK_PAGES,
						slot->cand_vpn % K93_LIVE_SUBLK_PAGES,
						live->index_blks[i], off);
#endif
				live->stats.conflicts++;
			}
		}
	}
	return 0;
}

static k93_u32 *live_toc_alloc(struct k93_ftl_live *live)
{
	k93_u32 cap = live->toc_resident_max ? live->toc_resident_max :
					      K93_LIVE_TOC_RESIDENT;

	if (live->stats.toc_resident >= cap)
		return NULL;
#ifdef __KERNEL__
	/* Reached from queue_rq: no I/O recursion; failure falls back below. */
	return kmalloc(K93_LIVE_TOC_ENTRIES * sizeof(k93_u32), GFP_NOIO | __GFP_NOWARN);
#else
	return malloc(K93_LIVE_TOC_ENTRIES * sizeof(k93_u32));
#endif
}

static void live_toc_free(k93_u32 *entries)
{
#ifdef __KERNEL__
	kfree(entries);
#else
	free(entries);
#endif
}

/*
 * O(1): a tocPage is read and decrypted once per mount and then served from
 * toc_pages[toc_page]. A page the cap or the allocator refuses goes into
 * toc_spill, which only ever holds the last such page.
 */
static int live_toc(struct k93_ftl_live *live, k93_u32 toc_page,
		    const k93_u32 **entries)
{
	struct k93_yaftl_spare spare;
	k93_u32 vpn, row, i, *slot;
	int err;

	if (toc_page >= live->toc_arr_len || toc_page >= K93_LIVE_MAX_TOC)
		return -EIO;
	if (live->toc_pages[toc_page]) {
		*entries = live->toc_pages[toc_page];
		return 0;
	}
	if (live->toc_spill_valid && live->toc_spill_page == toc_page) {
		*entries = live->toc_spill;
		return 0;
	}

	err = k93_yaftl_replay_lookup(&live->replay, toc_page, &vpn);
	if (err == -ENODATA) {
		*entries = NULL;
		return 0;
	}
	if (err)
		return -EIO;
	err = live_read_vpn(live, vpn, &row);
	if (err)
		return live_soft_error(err) ? -EIO : err;
	live_spare(live, &spare);
	if (spare.type != K93_YAFTL_PAGETYPE_INDEX || spare.lpn != toc_page)
		return -EIO;
	slot = live_toc_alloc(live);
	if (!slot) {
		live->stats.toc_spills++;
		live->toc_spill_valid = false;
		slot = live->toc_spill;
	}
	live_decrypt(live, &live->sys_key, row, live->plain);
	for (i = 0; i < K93_LIVE_TOC_ENTRIES; i++)
		slot[i] = live_le32(live->plain + i * 4);
	if (slot == live->toc_spill) {
		live->toc_spill_page = toc_page;
		live->toc_spill_valid = true;
	} else {
		live->toc_pages[toc_page] = slot;
		live->stats.toc_resident++;
	}
	*entries = slot;
	return 0;
}

void k93_live_unmount(struct k93_ftl_live *live)
{
	k93_u32 i;

	if (!live)
		return;
	live->ready = false;
	live->replay.ready = false;
	live->data_valid = false;
	live->data2_valid = false;
	live->toc_spill_valid = false;
	live_drop_remap_lut(live);
	for (i = 0; i < K93_LIVE_MAX_TOC; i++) {
		live_toc_free(live->toc_pages[i]);
		live->toc_pages[i] = NULL;
	}
	live->stats.toc_resident = 0;
}

int k93_live_read_lpn(struct k93_ftl_live *live, k93_u32 lpn, const k93_u8 **page)
{
	struct k93_yaftl_spare spare;
	const k93_u32 *entries;
	k93_u32 vpn;
	int err;

	if (!live || !page || !live->replay.ready)
		return -EINVAL;
	if (live->data_valid && live->data_lpn == lpn) {
		*page = live->data;
		return 0;
	}
	if (live->data2_valid && live->data2_lpn == lpn) {
		*page = live->data2;
		return 0;
	}
	if (live->media_pages && lpn >= live->media_pages)
		return -EIO;
	if (lpn / K93_LIVE_TOC_ENTRIES >= live->toc_arr_len)
		return -EIO;
	live->data_valid = false;
	live->data2_valid = false;
	err = live_toc(live, lpn / K93_LIVE_TOC_ENTRIES, &entries);
	if (err)
		return err;
	vpn = entries ? entries[lpn % K93_LIVE_TOC_ENTRIES] : K93_UNMAPPED;
	if (vpn == K93_UNMAPPED) {
		memset(live->data, 0, sizeof(live->data));
	} else {
		err = live_read_vpn(live, vpn, NULL);
		if (err) {
#ifdef __KERNEL__
			static unsigned int vpn_err_logs;

			if (vpn_err_logs < 8) {
				vpn_err_logs++;
				pr_warn("k93-nand-ro: read_lpn lpn=%u vpn=%u live_read_vpn err=%d\n",
					lpn, vpn, err);
			}
#endif
			return live_soft_error(err) || err == -ERANGE ? -EIO : err;
		}
		live_spare(live, &spare);
		/*
		 * Live R2/R5b: a user page is PAGETYPE_LBN (0x10, closed/magic
		 * flags may be ORed in) and carries its own LPN in the spare.
		 * An index, context or other page is never returned as data.
		 */
		if ((spare.type & (K93_YAFTL_PAGETYPE_LBN | K93_YAFTL_PAGETYPE_INDEX)) !=
		    K93_YAFTL_PAGETYPE_LBN || spare.lpn != lpn) {
#ifdef __KERNEL__
			static unsigned int spare_err_logs;

			if (spare_err_logs < 8) {
				spare_err_logs++;
				pr_warn("k93-nand-ro: read_lpn lpn=%u vpn=%u spare_type=0x%x spare_lpn=%u\n",
					lpn, vpn, spare.type, spare.lpn);
			}
#endif
			return -EIO;
		}
		live_decrypt(live, &live->usr_key, lpn, live->data);
	}
	live->data_lpn = lpn;
	live->data_valid = true;
	*page = live->data;
	return 0;
}

static bool live_spare_lbn_ok(const struct k93_page *pg, k93_u32 lpn)
{
	struct k93_yaftl_spare spare;

	k93_yaftl_decode_spare(pg->metadata, &spare);
	return (spare.type & (K93_YAFTL_PAGETYPE_LBN | K93_YAFTL_PAGETYPE_INDEX)) ==
	       K93_YAFTL_PAGETYPE_LBN && spare.lpn == lpn;
}

/*
 * Dual-bus pair read for two LPNs belonging to the same blk-mq request.
 * Only executes k93_live_read_pair() when both LPNs are mapped and reside
 * on distinct H2FMI buses (pce0 % 2 != pce1 % 2); otherwise falls back
 * transparently to single-page k93_live_read_lpn().
 */
static int live_read_lpn_pair(struct k93_ftl_live *live, k93_u32 lpn0,
			      k93_u32 lpn1, const k93_u8 **page0)
{
	const k93_u32 *ent0, *ent1;
	k93_u32 vpn0, vpn1, pce0, row0, pce1, row1;
	bool pair_ok = live && live->read_pair;
	int err;

#ifdef __KERNEL__
	pair_ok = pair_ok && READ_ONCE(k93_pair_read);
#endif
	if (!pair_ok || lpn0 == lpn1)
		return k93_live_read_lpn(live, lpn0, page0);
	if (!page0 || !live->replay.ready)
		return -EINVAL;
	if (live->data_valid && live->data_lpn == lpn0) {
		*page0 = live->data;
		return 0;
	}
	if (live->data2_valid && live->data2_lpn == lpn0) {
		*page0 = live->data2;
		return 0;
	}
	if ((live->media_pages && (lpn0 >= live->media_pages || lpn1 >= live->media_pages)) ||
	    lpn0 / K93_LIVE_TOC_ENTRIES >= live->toc_arr_len ||
	    lpn1 / K93_LIVE_TOC_ENTRIES >= live->toc_arr_len)
		return k93_live_read_lpn(live, lpn0, page0);

	err = live_toc(live, lpn0 / K93_LIVE_TOC_ENTRIES, &ent0);
	if (err)
		return err;
	vpn0 = ent0 ? ent0[lpn0 % K93_LIVE_TOC_ENTRIES] : K93_UNMAPPED;
	if (vpn0 == K93_UNMAPPED)
		return k93_live_read_lpn(live, lpn0, page0);

	if (lpn1 / K93_LIVE_TOC_ENTRIES == lpn0 / K93_LIVE_TOC_ENTRIES) {
		ent1 = ent0;
	} else {
		err = live_toc(live, lpn1 / K93_LIVE_TOC_ENTRIES, &ent1);
		if (err)
			return k93_live_read_lpn(live, lpn0, page0);
	}
	vpn1 = ent1 ? ent1[lpn1 % K93_LIVE_TOC_ENTRIES] : K93_UNMAPPED;
	if (vpn1 == K93_UNMAPPED || vpn0 >= live->max_vpn || vpn1 >= live->max_vpn)
		return k93_live_read_lpn(live, lpn0, page0);

	if (k93_live_vpn_to_phys(live, vpn0, &pce0, &row0) ||
	    k93_live_vpn_to_phys(live, vpn1, &pce1, &row1) ||
	    (pce0 & 1U) == (pce1 & 1U))
		return k93_live_read_lpn(live, lpn0, page0);

	live->data_valid = false;
	live->data2_valid = false;
	live->stats.nand_reads += 2;
	err = live->read_pair(live->ctx, pce0, row0, &live->page,
			      pce1, row1, &live->page2);
	if (err)
		return live_soft_error(err) || err == -ERANGE ? -EIO : err;
	if (!live_spare_lbn_ok(&live->page, lpn0) ||
	    !live_spare_lbn_ok(&live->page2, lpn1))
		return -EIO;

	live_decrypt_buf(live, &live->usr_key, lpn0, live->page.data, live->data);
	live_decrypt_buf(live, &live->usr_key, lpn1, live->page2.data, live->data2);
	live->data_lpn = lpn0;
	live->data_valid = true;
	live->data2_lpn = lpn1;
	live->data2_valid = true;
	*page0 = live->data;
	return 0;
}

k93_u64 k93_lwvm_live_chunk_bytes(k93_u64 media_bytes, k93_u64 capacity_bytes)
{
	k93_u64 chunk = 2 * K93_DATA_BYTES;

	if (!media_bytes || media_bytes > capacity_bytes ||
	    media_bytes % K93_DATA_BYTES)
		return 0;
	while (chunk * K93_LWVM_CHUNKS < media_bytes)
		chunk <<= 1;
	return quotient(media_bytes, chunk) >= 2 ? chunk : 0;
}

int k93_lwvm_map_live_partition(const k93_u8 header[K93_LWVM_HEADER_BYTES],
				const struct k93_lwvm_header_info *info,
				k93_u64 chunk_bytes, unsigned int index,
				struct k93_live_volume *volume)
{
	k93_u64 needed[K93_LWVM_MAX_PARTITION_SLOTS], chunks;
	unsigned int i;

	if (!volume)
		return -EINVAL;
	memset(volume, 0, sizeof(*volume));
	if (!header || !info || !chunk_bytes || chunk_bytes % K93_DATA_BYTES ||
	    !info->partition_count ||
	    info->partition_count > K93_LWVM_MAX_PARTITION_SLOTS ||
	    index >= info->partition_count)
		return -EINVAL;
	chunks = round_up_div(info->media_bytes, chunk_bytes);
	for (i = 0; i < info->partition_count; i++) {
		const struct k93_lwvm_partition *part = &info->partitions[i];

		needed[i] = round_up_div(part->end - part->begin, chunk_bytes);
		if (part->begin >= part->end || needed[i] >= K93_LWVM_CHUNKS)
			return -EBADMSG;
	}
	if ((info->partitions[index].end - info->partitions[index].begin) %
	    K93_SECTOR_BYTES)
		return -EBADMSG;
	if (k93_get_le16(header + LWVM_MAP) != LWVM_RESERVED)
		goto bad;
	for (i = 1; i < K93_LWVM_CHUNKS; i++) {
		unsigned int entry = k93_get_le16(header + LWVM_MAP + i * 2);
		unsigned int owner = entry >> 12, logical = entry & 0xfff;

		if (entry >= 0xf000)
			continue;
		if (owner >= info->partition_count || logical >= needed[owner] ||
		    i >= chunks)
			goto bad;
		if (owner != index)
			continue;
		if (volume->phys_chunk[logical])
			goto bad;
		volume->phys_chunk[logical] = i;
	}
	volume->volume_bytes = info->partitions[index].end - info->partitions[index].begin;
	volume->chunk_bytes = chunk_bytes;
	volume->index = index;
	volume->ready = true;
	return 0;
bad:
	memset(volume, 0, sizeof(*volume));
	return -EBADMSG;
}

/* Step 5: LwVM primary (LPN 0) and backup (last page of chunk 0) headers. */
static int live_load_lwvm(struct k93_ftl_live *live)
{
	k93_u64 capacity = (k93_u64)live->toc_arr_len * K93_LIVE_TOC_ENTRIES *
			   K93_DATA_BYTES;
	struct k93_lwvm_header_info backup_info;
	const k93_u8 *page;
	k93_u64 media;
	int err;

	err = k93_live_read_lpn(live, 0, &page);
	if (err)
		return err;
	memcpy(live->lwvm, page, K93_LWVM_HEADER_BYTES);
	media = get_le64(live->lwvm + 0x20);
	live->chunk_bytes = k93_lwvm_live_chunk_bytes(media, capacity);
	if (!live->chunk_bytes)
		return -EBADMSG;
	/* A power of two (16 KiB << n): offset / chunk_bytes is a shift. */
	for (live->chunk_shift = 0;
	     ((k93_u64)1 << live->chunk_shift) < live->chunk_bytes;
	     live->chunk_shift++)
		;
	if ((k93_u64)1 << live->chunk_shift != live->chunk_bytes)
		return -EBADMSG;
	err = k93_lwvm_parse_and_verify(live->lwvm, K93_LWVM_HEADER_BYTES, media,
					&live->info);
	if (err)
		return err;
	err = k93_live_read_lpn(live, (k93_u32)((live->chunk_bytes >> K93_DATA_SHIFT) - 1),
				&page);
	if (err)
		return err;
	err = k93_lwvm_parse_and_verify(page, K93_LWVM_HEADER_BYTES, media, &backup_info);
	if (err)
		return err;
	if (memcmp(live->lwvm, page, K93_LWVM_HEADER_BYTES))
		return -EBADMSG;
	live->media_bytes = media;
	live->media_pages = media >> K93_DATA_SHIFT;
	return 0;
}

int k93_live_mount(struct k93_ftl_live *live, k93_live_read_fn read, void *ctx,
		   const k93_u8 keys[K93_WHITEN_BLOB_BYTES])
{
	struct k93_vsvfl_cxt_summary sum, best;
	k93_u32 pce;
	bool have = false;
	int err;

	memset(&best, 0, sizeof(best));
	if (!live || !read || !keys)
		return -EINVAL;
	live->ready = false;
	live_drop_remap_lut(live);
	live->read = read;
	live->ctx = ctx;
	k93_aes128_expand(&live->sys_key, keys);
	k93_aes128_expand(&live->usr_key, keys + 16);

	for (pce = 0; pce < K93_VSVFL_CES; pce++) {
		err = live_load_vsvfl(live, pce, &sum);
		if (err)
			return err;
		if (!have || sum.usn_inc >= best.usn_inc) {
			best = sum;
			have = true;
		}
	}
	memcpy(live->control_blks, best.control_blks, sizeof(live->control_blks));
	live->usable_blks = best.usable_blks;
	live->max_vpn = live->usable_blks * K93_LIVE_SUBLK_PAGES;

	err = live_build_remap_lut(live);
	if (!err)
		err = live_load_cx01(live);
	if (!err)
		err = live_restore(live);
	if (!err)
		err = live_load_lwvm(live);
	if (err) {
		/* The mount used the LUT internally; a failed mount keeps none. */
		live->replay.ready = false;
		live_drop_remap_lut(live);
		return err;
	}
	live->ready = true;
	return 0;
}

int k93_live_open_partition(const struct k93_ftl_live *live, unsigned int index,
			    struct k93_live_volume *volume)
{
	if (!volume)
		return -EINVAL;
	memset(volume, 0, sizeof(*volume));
	if (!live || !live->ready || index >= live->info.partition_count)
		return -EINVAL;
	if ((live->info.partitions[index].attributes >> K93_LWVM_ENCRYPTED_BIT) & 1)
		return -EACCES;
	return k93_lwvm_map_live_partition(live->lwvm, &live->info, live->chunk_bytes,
					   index, volume);
}

static bool live_volume_ok(const struct k93_ftl_live *live,
			   const struct k93_live_volume *volume, k93_u64 offset,
			   size_t len)
{
	return live && live->ready && volume && volume->ready &&
	       volume->chunk_bytes == live->chunk_bytes &&
	       live->chunk_bytes == (k93_u64)1 << live->chunk_shift &&
	       offset <= volume->volume_bytes && len <= volume->volume_bytes - offset;
}

/* Callers have checked live_volume_ok(live, volume, offset, len), len > 0. */
static int live_volume_page(struct k93_ftl_live *live,
			    const struct k93_live_volume *volume, k93_u64 offset,
			    size_t len, size_t req_rem,
			    const k93_u8 **src, size_t *take)
{
	k93_u64 logical = offset >> live->chunk_shift;
	k93_u64 media, skip, next_off, next_log, next_media;
	k93_u32 lpn, next_lpn;
	const k93_u8 *page;
	size_t step;
	int err;

	if (logical >= K93_LWVM_CHUNKS || !volume->phys_chunk[logical])
		return -EIO;
	media = ((k93_u64)volume->phys_chunk[logical] << live->chunk_shift) +
		(offset & (live->chunk_bytes - 1));
	skip = media & (K93_DATA_BYTES - 1);
	lpn = (k93_u32)(media >> K93_DATA_SHIFT);
	step = K93_DATA_BYTES - (size_t)skip;

	if (req_rem > step && offset + step < volume->volume_bytes) {
		next_off = offset + step;
		next_log = next_off >> live->chunk_shift;
		if (next_log < K93_LWVM_CHUNKS && volume->phys_chunk[next_log]) {
			next_media = ((k93_u64)volume->phys_chunk[next_log] << live->chunk_shift) +
				     (next_off & (live->chunk_bytes - 1));
			next_lpn = (k93_u32)(next_media >> K93_DATA_SHIFT);
			err = live_read_lpn_pair(live, lpn, next_lpn, &page);
			goto done;
		}
	}
	err = k93_live_read_lpn(live, lpn, &page);
done:
	if (err)
		return err;
	*src = page + skip;
	*take = read_size(len, step);
	return 0;
}

int k93_live_volume_page(struct k93_ftl_live *live,
			 const struct k93_live_volume *volume, k93_u64 offset,
			 size_t len, const k93_u8 **src, size_t *take)
{
	if (!src || !take || !len || !live_volume_ok(live, volume, offset, len))
		return -EINVAL;
	return live_volume_page(live, volume, offset, len, len, src, take);
}

int k93_live_volume_page_hint(struct k93_ftl_live *live,
			      const struct k93_live_volume *volume,
			      k93_u64 offset, size_t len, size_t req_rem,
			      const k93_u8 **src, size_t *take)
{
	if (!src || !take || !len || req_rem < len ||
	    !live_volume_ok(live, volume, offset, req_rem))
		return -EINVAL;
	return live_volume_page(live, volume, offset, len, req_rem, src, take);
}

int k93_live_volume_read(struct k93_ftl_live *live,
			 const struct k93_live_volume *volume, k93_u64 offset,
			 void *dest, size_t len)
{
	k93_u8 *out = dest;

	if (!live_volume_ok(live, volume, offset, len) || (len && !dest))
		return -EINVAL;
	while (len) {
		const k93_u8 *src;
		size_t take;
		int err = live_volume_page(live, volume, offset, len, len, &src, &take);

		if (err)
			return err;
		memcpy(out, src, take);
		out += take;
		offset += take;
		len -= take;
		live_yield();
	}
	return 0;
}

int k93_live_request_check(const struct k93_live_volume *volume, bool is_read,
			   k93_u64 sector, k93_u64 bytes)
{
	k93_u64 sectors;

	if (!is_read)
		return -EOPNOTSUPP;
	if (!volume || !volume->ready)
		return -EIO;
	sectors = volume->volume_bytes / K93_SECTOR_BYTES;
	if (sector > sectors || bytes > volume->volume_bytes - sector * K93_SECTOR_BYTES)
		return -EIO;
	return 0;
}

#ifdef __KERNEL__
EXPORT_SYMBOL_GPL(k93_vsvfl_parse_context);
EXPORT_SYMBOL_GPL(k93_vsvfl_v2p_150011);
EXPORT_SYMBOL_GPL(k93_vsvfl_load_remap);
EXPORT_SYMBOL_GPL(k93_vsvfl_remap_pblock);
EXPORT_SYMBOL_GPL(k93_vsvfl_build_remap_lut);
EXPORT_SYMBOL_GPL(k93_pce_to_target);
EXPORT_SYMBOL_GPL(k93_vsvfl_vpn_to_phys_150011);
EXPORT_SYMBOL_GPL(k93_yaftl_decode_spare);
EXPORT_SYMBOL_GPL(k93_yaftl_replay_init);
EXPORT_SYMBOL_GPL(k93_yaftl_select_newest_index_entry);
EXPORT_SYMBOL_GPL(k93_yaftl_replay_lookup);
EXPORT_SYMBOL_GPL(k93_lwvm_parse_and_verify);
EXPORT_SYMBOL_GPL(k93_aes128_expand);
EXPORT_SYMBOL_GPL(k93_aes128_cbc_decrypt);
EXPORT_SYMBOL_GPL(k93_live_mount);
EXPORT_SYMBOL_GPL(k93_live_open_partition);
EXPORT_SYMBOL_GPL(k93_live_volume_read);
EXPORT_SYMBOL_GPL(k93_live_volume_page);
EXPORT_SYMBOL_GPL(k93_live_volume_page_hint);
EXPORT_SYMBOL_GPL(k93_live_unmount);
EXPORT_SYMBOL_GPL(k93_live_vpn_to_phys);

/*
 * Read-only blk-mq disks over the live mount. Needs apple_h2fmi_raw_ro bound
 * with k93_ro_live=1 and /lib/firmware/apple/k93-h2fmi-whiten.bin (32 bytes,
 * sys_key || usr_key; never logged). Only bit-48-clear LwVM partitions are
 * exposed, as k93nand_p<index>, with set_disk_ro(); every op other than
 * REQ_OP_READ completes BLK_STS_NOTSUPP.
 */
#define K93_WHITEN_FW "apple/k93-h2fmi-whiten.bin"

struct k93_live_disk {
	struct k93_live_volume volume;
	struct blk_mq_tag_set tags;
	struct gendisk *disk;
};

static struct k93_live_ftl_state {
	struct k93_ftl_live *live;
	struct mutex lock;
	struct k93_live_disk *disks[K93_LWVM_MAX_PARTITION_SLOTS];
} k93_ftl;

static int k93_live_kread(void *ctx, k93_u32 pce, k93_u32 row, struct k93_page *page)
{
	struct k93_ecc_result ecc;
	struct k93_target target;
	int err = k93_pce_to_target(pce, &target);

	(void)ctx;
	if (err)
		return err;
	return k93_live_read_target(target, row, page, &ecc);
}

/*
 * One request is served under k93_ftl.lock from start to end, so a
 * concurrent request cannot evict the cached 8 KiB page between two 4 KiB
 * segments of it. Each piece is copied straight from that page into the
 * bio with memcpy_to_page(): the NAND read, the decryption and
 * cond_resched() all happen before the segment is mapped, the kmap_local
 * window holds only the memcpy, and flush_dcache_page() then keeps the
 * destination page coherent for user mappings on ARM, the contract for a
 * driver that fills bio pages with the CPU.
 */
static int k93_live_kread_pair(void *ctx,
			       k93_u32 pce0, k93_u32 row0, struct k93_page *page0,
			       k93_u32 pce1, k93_u32 row1, struct k93_page *page1)
{
	struct k93_ecc_result ecc0, ecc1;
	struct k93_target t0, t1;
	int err;

	(void)ctx;
	err = k93_pce_to_target(pce0, &t0);
	if (err)
		return err;
	err = k93_pce_to_target(pce1, &t1);
	if (err)
		return err;
	return k93_live_read_pair(t0, row0, page0, &ecc0, t1, row1, page1, &ecc1);
}

static void k93_live_aes_free(struct k93_ftl_live *live)
{
	if (!live)
		return;
	if (live->sys_req) {
		skcipher_request_free(live->sys_req);
		live->sys_req = NULL;
	}
	if (live->usr_req) {
		skcipher_request_free(live->usr_req);
		live->usr_req = NULL;
	}
	if (live->sys_tfm) {
		crypto_free_skcipher(live->sys_tfm);
		live->sys_tfm = NULL;
	}
	if (live->usr_tfm) {
		crypto_free_skcipher(live->usr_tfm);
		live->usr_tfm = NULL;
	}
	if (live->aes_buf) {
		kfree_sensitive(live->aes_buf);
		live->aes_buf = NULL;
	}
}

static bool k93_live_aes_selftest(struct k93_ftl_live *live,
				  struct skcipher_request *req,
				  const struct k93_aes128 *oracle)
{
	DECLARE_CRYPTO_WAIT(wait);
	struct scatterlist sg;
	k93_u8 ref[64], iv[16], iv2[16];
	unsigned int i;
	int ret;

	for (i = 0; i < sizeof(ref); i++)
		live->aes_buf[i] = (k93_u8)(i * 37U + 11U);
	k93_lfsr_iv_0x80000061(0x12345U, iv);
	memcpy(iv2, iv, sizeof(iv));
	k93_aes128_cbc_decrypt(oracle, iv, live->aes_buf, ref, sizeof(ref));

	sg_init_one(&sg, live->aes_buf, sizeof(ref));
	skcipher_request_set_callback(req, CRYPTO_TFM_REQ_MAY_SLEEP,
				      crypto_req_done, &wait);
	skcipher_request_set_crypt(req, &sg, &sg, sizeof(ref), iv2);
	ret = crypto_wait_req(crypto_skcipher_decrypt(req), &wait);
	if (ret)
		return false;
	return !memcmp(live->aes_buf, ref, sizeof(ref));
}

static void k93_live_aes_init(struct k93_ftl_live *live,
			      const k93_u8 keys[K93_WHITEN_BLOB_BYTES])
{
	const char *sys_drv, *usr_drv;

	live->aes_buf = kmalloc(K93_DATA_BYTES, GFP_KERNEL);
	if (!live->aes_buf)
		return;
	live->sys_tfm = crypto_alloc_skcipher("cbc(aes)", 0, 0);
	if (IS_ERR(live->sys_tfm)) {
		live->sys_tfm = NULL;
		k93_live_aes_free(live);
		return;
	}
	live->usr_tfm = crypto_alloc_skcipher("cbc(aes)", 0, 0);
	if (IS_ERR(live->usr_tfm)) {
		live->usr_tfm = NULL;
		k93_live_aes_free(live);
		return;
	}
	live->sys_req = skcipher_request_alloc(live->sys_tfm, GFP_KERNEL);
	live->usr_req = skcipher_request_alloc(live->usr_tfm, GFP_KERNEL);
	if (!live->sys_req || !live->usr_req ||
	    crypto_skcipher_setkey(live->sys_tfm, keys, 16) ||
	    crypto_skcipher_setkey(live->usr_tfm, keys + 16, 16) ||
	    !k93_live_aes_selftest(live, live->sys_req, &live->sys_key) ||
	    !k93_live_aes_selftest(live, live->usr_req, &live->usr_key)) {
		k93_live_aes_free(live);
		pr_warn("k93-nand-ro: kernel cbc(aes) init/self-test failed; using C InvT\n");
		return;
	}
	sys_drv = crypto_tfm_alg_driver_name(crypto_skcipher_tfm(live->sys_tfm));
	usr_drv = crypto_tfm_alg_driver_name(crypto_skcipher_tfm(live->usr_tfm));
	pr_info("k93-nand-ro: AES backend sys=%s usr=%s (self-test PASS)\n",
		sys_drv ? sys_drv : "unknown", usr_drv ? usr_drv : "unknown");
}

static blk_status_t k93_queue_rq(struct blk_mq_hw_ctx *hctx,
				 const struct blk_mq_queue_data *queue)
{
	struct request *rq = queue->rq;
	struct k93_live_disk *d = hctx->queue->queuedata;
	struct req_iterator iter;
	struct bio_vec segment;
	k93_u64 offset;
	size_t req_rem;
	int err;

	err = k93_live_request_check(&d->volume, req_op(rq) == REQ_OP_READ,
				     blk_rq_pos(rq), blk_rq_bytes(rq));
	if (err == -EOPNOTSUPP)
		return BLK_STS_NOTSUPP;
	if (err)
		return BLK_STS_IOERR;

	blk_mq_start_request(rq);
	offset = (k93_u64)blk_rq_pos(rq) * K93_SECTOR_BYTES;
	req_rem = blk_rq_bytes(rq);
	mutex_lock(&k93_ftl.lock);
	rq_for_each_segment(segment, rq, iter) {
		unsigned int done = 0;

		if (segment.bv_offset >= PAGE_SIZE ||
		    segment.bv_len > PAGE_SIZE - segment.bv_offset) {
			err = -EIO;
			break;
		}
		while (done < segment.bv_len) {
			const k93_u8 *src;
			size_t take;

			err = k93_live_volume_page_hint(k93_ftl.live, &d->volume, offset,
							segment.bv_len - done, req_rem,
							&src, &take);
			if (err)
				break;
			/* kmap_local + memcpy + flush_dcache_page + kunmap_local. */
			memcpy_to_page(segment.bv_page, segment.bv_offset + done,
				       (const char *)src, take);
			done += take;
			offset += take;
			req_rem -= take;
		}
		if (err)
			break;
		cond_resched();
	}
	mutex_unlock(&k93_ftl.lock);
	blk_mq_end_request(rq, errno_to_blk_status(err));
	return BLK_STS_OK;
}

static const struct blk_mq_ops k93_mq_ops = {
	.queue_rq = k93_queue_rq,
};

static int k93_disk_open(struct gendisk *disk, blk_mode_t mode)
{
	(void)disk;
	return mode & BLK_OPEN_WRITE ? -EROFS : 0;
}

static const struct block_device_operations k93_disk_ops = {
	.owner = THIS_MODULE,
	.open = k93_disk_open,
};

static int k93_live_disk_add(struct device *parent, unsigned int index)
{
	/*
	 * 8 KiB NAND page; requests up to 512 KiB. 6.12 has no ra_pages limit:
	 * blk_apply_bdi_limits() sets ra_pages = max(2 * io_opt / PAGE_SIZE,
	 * VM_READAHEAD_PAGES), so io_opt = 256 KiB gives 128 pages (512 KiB).
	 */
	struct queue_limits limits = {
		.logical_block_size = K93_SECTOR_BYTES,
		.physical_block_size = K93_DATA_BYTES,
		.io_min = K93_DATA_BYTES,
		.io_opt = 256 * 1024,
		.max_segment_size = PAGE_SIZE,
		.max_hw_sectors = 1024,
	};
	struct k93_live_disk *d;
	int err;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	err = k93_live_open_partition(k93_ftl.live, index, &d->volume);
	if (err)
		goto free;
	d->tags.ops = &k93_mq_ops;
	d->tags.nr_hw_queues = 1;
	d->tags.queue_depth = 8;
	d->tags.numa_node = NUMA_NO_NODE;
	d->tags.flags = BLK_MQ_F_BLOCKING;
	err = blk_mq_alloc_tag_set(&d->tags);
	if (err)
		goto free;
	d->disk = blk_mq_alloc_disk(&d->tags, &limits, d);
	if (IS_ERR(d->disk)) {
		err = PTR_ERR(d->disk);
		goto free_tags;
	}
	/* major 0 / minors 0: dynamic dev_t, and no partition scan. */
	d->disk->flags |= GENHD_FL_NO_PART;
	d->disk->fops = &k93_disk_ops;
	d->disk->private_data = d;
	snprintf(d->disk->disk_name, sizeof(d->disk->disk_name), "k93nand_p%u", index);
	set_capacity(d->disk, d->volume.volume_bytes / K93_SECTOR_BYTES);
	set_disk_ro(d->disk, true);
	err = device_add_disk(parent, d->disk, NULL);
	if (err)
		goto put;
	k93_ftl.disks[index] = d;
	return 0;
put:
	put_disk(d->disk);
free_tags:
	blk_mq_free_tag_set(&d->tags);
free:
	kfree(d);
	return err;
}

static void k93_live_disks_remove(void)
{
	unsigned int i;

	for (i = 0; i < K93_LWVM_MAX_PARTITION_SLOTS; i++) {
		struct k93_live_disk *d = k93_ftl.disks[i];

		if (!d)
			continue;
		del_gendisk(d->disk);
		put_disk(d->disk);
		blk_mq_free_tag_set(&d->tags);
		kfree(d);
		k93_ftl.disks[i] = NULL;
	}
}

static int __init k93_live_ftl_init(void)
{
	struct device *parent = k93_live_device();
	const struct firmware *fw;
	unsigned int i, exposed = 0;
	int err;

	if (!parent)
		return -ENODEV;
	mutex_init(&k93_ftl.lock);
	k93_ftl.live = vzalloc(sizeof(*k93_ftl.live));
	if (!k93_ftl.live)
		return -ENOMEM;

	err = request_firmware(&fw, K93_WHITEN_FW, parent);
	if (err) {
		pr_err("k93-nand-ro: %s unavailable (%d)\n", K93_WHITEN_FW, err);
		goto free;
	}
	if (fw->size != K93_WHITEN_BLOB_BYTES) {
		release_firmware(fw);
		pr_err("k93-nand-ro: %s must be %u bytes\n", K93_WHITEN_FW,
		       K93_WHITEN_BLOB_BYTES);
		err = -EINVAL;
		goto free;
	}
	err = k93_live_mount(k93_ftl.live, k93_live_kread, NULL, fw->data);
	if (!err) {
		k93_ftl.live->read_pair = k93_live_kread_pair;
		k93_live_aes_init(k93_ftl.live, fw->data);
	}
	release_firmware(fw);
	pr_info("k93-nand-ro: mount %d: usable=%u cxt_usn=0x%08x toc=%u index_blks=%u (cx01 %u) index_pages=%u adopted=%u conflicts=%u same_blk_ties=%u skipped=%u poisoned=%u reads=%u\n",
		err, k93_ftl.live->usable_blks, k93_ftl.live->cxt_usn,
		k93_ftl.live->toc_arr_len, k93_ftl.live->stats.index_blocks,
		k93_ftl.live->stats.index_from_status,
		k93_ftl.live->stats.index_pages, k93_ftl.live->stats.adopted,
		k93_ftl.live->stats.conflicts, k93_ftl.live->stats.same_blk_ties,
		k93_ftl.live->stats.skipped,
		k93_ftl.live->stats.toc_poisoned, k93_ftl.live->stats.nand_reads);
	if (err)
		goto free;

	for (i = 0; i < k93_ftl.live->info.partition_count; i++) {
		const struct k93_lwvm_partition *part = &k93_ftl.live->info.partitions[i];

		if ((part->attributes >> K93_LWVM_ENCRYPTED_BIT) & 1) {
			pr_info("k93-nand-ro: LwVM part[%u] bit48 set: not exposed\n", i);
			continue;
		}
		err = k93_live_disk_add(parent, i);
		if (err) {
			pr_err("k93-nand-ro: LwVM part[%u] refused (%d)\n", i, err);
			continue;
		}
		pr_info("k93-nand-ro: k93nand_p%u read-only, %llu bytes\n", i,
			(unsigned long long)k93_ftl.disks[i]->volume.volume_bytes);
		exposed++;
	}
	if (exposed)
		return 0;
	err = -ENODEV;
	k93_live_disks_remove();
free:
	k93_live_aes_free(k93_ftl.live);
	k93_live_unmount(k93_ftl.live);
	kvfree_sensitive(k93_ftl.live, sizeof(*k93_ftl.live));
	k93_ftl.live = NULL;
	return err;
}

static void __exit k93_live_ftl_exit(void)
{
	k93_live_disks_remove();
	k93_live_aes_free(k93_ftl.live);
	k93_live_unmount(k93_ftl.live);
	kvfree_sensitive(k93_ftl.live, sizeof(*k93_ftl.live));
	k93_ftl.live = NULL;
}

module_init(k93_live_ftl_init);
module_exit(k93_live_ftl_exit);
MODULE_LICENSE("GPL");
#endif

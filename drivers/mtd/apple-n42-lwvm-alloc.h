/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_N42_LWVM_ALLOC_H
#define _APPLE_N42_LWVM_ALLOC_H

/*
 * Rung-4 N42 Linux LwVM partition: the header change and the block-device
 * write fence derived from it. Shared by the kernel (apple-n42-map-audit.c
 * lwvm_create, apple-sftl-block.c), KUnit and the host replay.
 *
 * n42_lwvm_allocate() is Orchard's tests/lwvm.py allocate_free() (after
 * Shayne Legault's #94 allocate): one Linux entry (0fc63daf-..., name
 * "Linux", no attributes) appended after the others, its virtual range after
 * every other partition's, the free chunks mapped to it in order, the CRC
 * recomputed, the result decoded again. Nothing else in the header changes;
 * that is checked byte for byte.
 *
 * The N42 window is fixed: chunks 176..179 (16 MiB each), LBAs
 * [720896, 737280), freed by iOS's own LwVM tail release (Data shrunk to
 * 3 GiB, physical 180..371). They are the tail of the 36-chunk run 144..179
 * that Orchard's install plan does not use: its 512 MiB boot partition takes
 * 144..175 and its root the long run 372..952. The entry's virtual range
 * starts right after Data's new end, 5,605,498,880.
 */

#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include "apple-sftl-lwvm.h"

#define N42_FS_FIRST_CHUNK	176U
#define N42_FS_CHUNKS		4U
#define N42_FS_CHUNK_LBAS	4096U
#define N42_FS_LBA_START	(N42_FS_FIRST_CHUNK * N42_FS_CHUNK_LBAS)
#define N42_FS_LBA_END		((N42_FS_FIRST_CHUNK + N42_FS_CHUNKS) * N42_FS_CHUNK_LBAS)
#define N42_LWVM_PRIMARY_LBA	0U
#define N42_LWVM_BACKUP_LBA	(N42_FS_CHUNK_LBAS - 1U)	/* 16 MiB - 4 KiB */
/* Data's end after the 3 GiB release; the only layout lwvm_create accepts. */
#define N42_LWVM_DATA_END	5605498880ULL
/* Data's end as the 12H321 restore leaves it (2,384,273,408 + 13,470,220,288). */
#define N42_LWVM_DATA_ORIGINAL_END	15854493696ULL


#define N42_LWVM_BYTES		4096U
#define N42_LWVM_ID		0x10U
#define N42_LWVM_MEDIA		0x20U
#define N42_LWVM_COUNT		0x28U
#define N42_LWVM_CRC		0x2cU
#define N42_LWVM_PARTS		0x200U
#define N42_LWVM_PART_BYTES	0x80U
#define N42_LWVM_MAX_PARTS	8U
#define N42_LWVM_MAP		0x800U
#define N42_LWVM_FREE		0xf111U
#define N42_LWVM_HEAD		0xf000U
#define N42_LWVM_PAST		0xf3ffU

/* 0fc63daf-8483-4772-8e79-3d69d8477de4, network byte order as LwVM stores it. */
static const u8 n42_lwvm_linux_type[16] = {
	0x0f, 0xc6, 0x3d, 0xaf, 0x84, 0x83, 0x47, 0x72,
	0x8e, 0x79, 0x3d, 0x69, 0xd8, 0x47, 0x7d, 0xe4,
};

/* Fixed PARTUUID of the N42 test partition: 4e34324c-696e-7578-8000-6e3432667331 */
static const u8 n42_lwvm_fs_guid[16] = {
	0x4e, 0x34, 0x32, 0x4c, 0x69, 0x6e, 0x75, 0x78,
	0x80, 0x00, 0x6e, 0x34, 0x32, 0x66, 0x73, 0x31,
};

static inline u32 n42_lwvm_crc(const u8 *h)
{
	static const u8 zero[4];
	u32 crc = crc32_le(~0U, h, N42_LWVM_CRC);

	crc = crc32_le(crc, zero, sizeof(zero));
	crc = crc32_le(crc, h + N42_LWVM_CRC + 4, N42_LWVM_BYTES - N42_LWVM_CRC - 4);
	return ~crc;
}

/*
 * iOS's own LwVM tail release for a Data filesystem shrunk to 3 GiB, byte for
 * byte (resize-hfs-n42 n42_release_header, Shayne Legault, MIT; the header
 * AppleLwVM writes): Data's end lowered to N42_LWVM_DATA_END, every Data
 * chunk past it marked free, the CRC again. Nothing else changes. BEFORE must
 * be the restore's two-entry layout, else -ESTALE. The caller checks that
 * Data's filesystem fits before the header is written.
 */
static inline int n42_lwvm_release(const u8 *before, u8 *after, u64 media,
				   struct apple_sftl_lwvm *lw)
{
	u32 keep, k;
	int ret = apple_sftl_lwvm_decode(before, media, lw);

	if (ret)
		return ret;
	/* The restore leaves Data in two physical runs (pieced): that is its layout. */
	if (lw->nr_parts != 2 ||
	    lw->parts[1].end != N42_LWVM_DATA_ORIGINAL_END ||
	    lw->parts[1].begin >= N42_LWVM_DATA_END ||
	    (N42_LWVM_DATA_END - lw->parts[1].begin) & ((1ULL << lw->chunk_shift) - 1))
		return -ESTALE;
	keep = (N42_LWVM_DATA_END - lw->parts[1].begin) >> lw->chunk_shift;
	memcpy(after, before, N42_LWVM_BYTES);
	put_unaligned_le64(N42_LWVM_DATA_END, after + N42_LWVM_PARTS + N42_LWVM_PART_BYTES + 40);
	for (k = 1; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 w = get_unaligned_le16(after + N42_LWVM_MAP + 2 * k);

		if ((w >> 12) == 1 && (w & 0x3ff) >= keep)
			put_unaligned_le16(N42_LWVM_FREE, after + N42_LWVM_MAP + 2 * k);
	}
	put_unaligned_le32(n42_lwvm_crc(after), after + N42_LWVM_CRC);
	ret = apple_sftl_lwvm_decode(after, media, lw);
	if (ret)
		return ret;
	return lw->nr_parts == 2 && lw->parts[1].end == N42_LWVM_DATA_END &&
	       !lw->parts[1].pieced ? 0 : -EINVAL;
}

/* Data's end in HEADER (entry 2), or 0 when it has fewer entries. */
static inline u64 n42_lwvm_data_end(const u8 *header)
{
	if (get_unaligned_le32(header + N42_LWVM_COUNT) < 2)
		return 0;
	return get_unaligned_le64(header + N42_LWVM_PARTS + N42_LWVM_PART_BYTES + 40);
}

static inline bool n42_lwvm_is_linux_entry(const u8 *entry)
{
	static const u8 name[12] = { 'L', 0, 'i', 0, 'n', 0, 'u', 0, 'x', 0, 0, 0 };

	return !memcmp(entry, n42_lwvm_linux_type, 16) && !memcmp(entry + 56, name, sizeof(name));
}

/*
 * Strict check of a header pair as Orchard's parse() does it: copies equal,
 * signature/CRC/size/count (the kernel decoder), non-zero media identity,
 * every partition fully and singly mapped with unique non-zero identities
 * and disjoint 4 KiB-aligned virtual ranges, and only the known sentinels.
 */
/*
 * iOS 8.4.1's limit on where a partition may end (LwVM FUN_80a71afc and the
 * header check FUN_80a71f30, N42 kernelcache): the usable logical space is the
 * media's chunk count less 8 chunks, after the header reserve of two blocks
 * and 16 KiB. A header past it fails iOS's sanity check and iOS then waits
 * for its root device forever (2026-11-30).
 */
static inline u64 n42_lwvm_ios_end(u64 media, unsigned int chunk_shift)
{
	u64 chunks = media >> chunk_shift;

	return chunks > 8 ? ((chunks - 8) << chunk_shift) + 2 * N42_LWVM_BYTES + 0x4000 : 0;
}

static inline int n42_lwvm_check(const u8 *primary, const u8 *backup, u64 media,
				 struct apple_sftl_lwvm *lw)
{
	u32 i, j, k;
	int ret;

	if (memcmp(primary, backup, N42_LWVM_BYTES))
		return -EUCLEAN;
	ret = apple_sftl_lwvm_decode(primary, media, lw);
	if (ret)
		return ret;
	if (!memchr_inv(primary + N42_LWVM_ID, 0, 16))
		return -EINVAL;
	for (i = 0; i < lw->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];
		const u8 *e = primary + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES;

		if (p->error || p->mapped != p->nr_chunks || !memchr_inv(e, 0, 16) ||
		    !memchr_inv(p->guid, 0, 16) || p->begin < N42_LWVM_BYTES ||
		    p->begin % N42_LWVM_BYTES || p->end % N42_LWVM_BYTES || p->end > media ||
		    p->end > n42_lwvm_ios_end(media, lw->chunk_shift))
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (!memcmp(p->guid, lw->parts[j].guid, 16) ||
			    (p->begin < lw->parts[j].end && p->end > lw->parts[j].begin))
				return -EINVAL;
	}
	for (k = 0; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 w = get_unaligned_le16(primary + N42_LWVM_MAP + 2 * k);

		if (w >> 12 != 0xf)
			continue;
		if (!k ? w != N42_LWVM_HEAD :
		    k < lw->chunks ? w != N42_LWVM_FREE : w != N42_LWVM_PAST)
			return -EINVAL;
	}
	return 0;
}

/*
 * Build in @out the header with a Linux entry over chunks
 * [first, first + chunks). -EEXIST when exactly that Linux entry is already
 * there (nothing to write), -ENOSPC when the chunks are not free or there is
 * no descriptor or virtual room.
 */
static inline int n42_lwvm_allocate(const u8 *primary, const u8 *backup, u64 media,
				    u32 first, u32 chunks, const u8 *guid, u8 *out,
				    struct apple_sftl_lwvm *lw, u32 *slot_out)
{
	u64 chunk_bytes, begin = N42_LWVM_BYTES, end;
	u32 count, i, k;
	u8 *d;
	int ret;

	ret = n42_lwvm_check(primary, backup, media, lw);
	if (ret)
		return ret;
	chunk_bytes = 1ULL << lw->chunk_shift;
	count = lw->nr_parts;
	for (i = 0; i < count; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];

		if (n42_lwvm_is_linux_entry(primary + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES) &&
		    !p->pieced && p->nr_chunks == chunks && p->chunk[0] == first) {
			*slot_out = i;
			return -EEXIST;
		}
		if (!memcmp(p->guid, guid, 16))
			return -EINVAL;
		if (p->end > begin)
			begin = p->end;
	}
	if (count >= N42_LWVM_MAX_PARTS ||
	    memchr_inv(primary + N42_LWVM_PARTS + count * N42_LWVM_PART_BYTES, 0, N42_LWVM_PART_BYTES))
		return -ENOSPC;
	if (!chunks || !first || first + chunks > lw->chunks || !memchr_inv(guid, 0, 16))
		return -EINVAL;
	for (k = first; k < first + chunks; k++)
		if (get_unaligned_le16(primary + N42_LWVM_MAP + 2 * k) != N42_LWVM_FREE)
			return -ENOSPC;
	begin = (begin + N42_LWVM_BYTES - 1) / N42_LWVM_BYTES * N42_LWVM_BYTES;
	end = begin + (u64)chunks * chunk_bytes;
	if (end > media)
		return -ENOSPC;

	memcpy(out, primary, N42_LWVM_BYTES);
	put_unaligned_le32(count + 1, out + N42_LWVM_COUNT);
	d = out + N42_LWVM_PARTS + count * N42_LWVM_PART_BYTES;
	memset(d, 0, N42_LWVM_PART_BYTES);
	memcpy(d, n42_lwvm_linux_type, 16);
	memcpy(d + 16, guid, 16);
	put_unaligned_le64(begin, d + 32);
	put_unaligned_le64(end, d + 40);
	put_unaligned_le64(0, d + 48);
	memcpy(d + 56, "L\0i\0n\0u\0x\0", 10);
	for (i = 0; i < chunks; i++)
		put_unaligned_le16(count << 12 | i, out + N42_LWVM_MAP + 2 * (first + i));
	put_unaligned_le32(n42_lwvm_crc(out), out + N42_LWVM_CRC);

	/* Parse the result again; only the expected bytes may differ. */
	ret = n42_lwvm_check(out, out, media, lw);
	if (ret)
		return ret;
	if (lw->nr_parts != count + 1 || lw->parts[count].pieced ||
	    lw->parts[count].nr_chunks != chunks || lw->parts[count].chunk[0] != first ||
	    lw->parts[count].begin != begin || lw->parts[count].end != end)
		return -EBADMSG;
	for (k = 0; k < N42_LWVM_BYTES; k++) {
		bool expected = (k >= N42_LWVM_COUNT && k < N42_LWVM_CRC + 4) ||
				(k >= (u32)(d - out) && k < (u32)(d - out) + N42_LWVM_PART_BYTES) ||
				(k >= N42_LWVM_MAP + 2 * first && k < N42_LWVM_MAP + 2 * (first + chunks));

		if (!expected && out[k] != primary[k])
			return -EBADMSG;
	}
	*slot_out = count;
	return 0;
}

/*
 * The released layout rung 4 was planned on: exactly System and Data, with
 * Data ending at 5,605,498,880. -ESTALE for anything else (the header from
 * before the release included), so a stale or foreign table is never
 * extended.
 */
static inline int n42_lwvm_released_layout(const u8 *primary, u64 media,
					   struct apple_sftl_lwvm *lw)
{
	int ret = apple_sftl_lwvm_decode(primary, media, lw);

	if (ret)
		return ret;
	if (lw->nr_parts != 2 || lw->parts[1].end != N42_LWVM_DATA_END ||
	    lw->parts[1].pieced || lw->parts[0].end > lw->parts[1].begin)
		return -ESTALE;
	return 0;
}

/*
 * The write fence for the block device: the LBA range of the one Linux
 * entry stored in order inside chunks 176..179. -ENOENT when there is none.
 */
static inline int n42_lwvm_linux_range(const u8 *header, u64 media, struct apple_sftl_lwvm *lw,
				       u32 *start, u32 *end, u32 *slot)
{
	u32 i, found = 0, lbas_per_chunk;
	int ret;

	ret = apple_sftl_lwvm_decode(header, media, lw);
	if (ret)
		return ret;
	if (lw->chunk_shift < 12)
		return -EINVAL;
	lbas_per_chunk = 1U << (lw->chunk_shift - 12);
	for (i = 0; i < lw->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];

		if (!n42_lwvm_is_linux_entry(header + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES))
			continue;
		if (p->error || p->pieced || !p->nr_chunks ||
		    p->end - p->begin != (u64)p->nr_chunks << lw->chunk_shift ||
		    p->chunk[0] < N42_FS_FIRST_CHUNK ||
		    p->chunk[0] + p->nr_chunks > N42_FS_FIRST_CHUNK + N42_FS_CHUNKS)
			return -EPERM;
		*start = p->chunk[0] * lbas_per_chunk;
		*end = (p->chunk[0] + p->nr_chunks) * lbas_per_chunk;
		*slot = i;
		found++;
	}
	return found == 1 ? 0 : found ? -EEXIST : -ENOENT;
}


/*
 * The Orchard install on N42 (boot + root, as Orchard's planner places them
 * after the release): entries the host planned are added to the header
 * exactly the way OrchardLinux/orchard's USB receiver takes them
 * (boot/initramfs/recovery/orchard-install-usb.c do_plan_lwvm): the new
 * header only adds entries over free chunks and changes nothing else, and
 * each new entry is the planned partition over its chunks in order.
 */
#define N42_INSTALL_MAX_RANGES	4U

/* bc13c2ff-59e6-4262-a352-b275fd6f7172, the XBOOTLDR boot partition. */
static const u8 n42_lwvm_xbootldr_type[16] = {
	0xbc, 0x13, 0xc2, 0xff, 0x59, 0xe6, 0x42, 0x62,
	0xa3, 0x52, 0xb2, 0x75, 0xfd, 0x6f, 0x71, 0x72,
};

/* The physical windows a Linux entry may occupy: 144..179 and 372..952. */
static inline bool n42_lwvm_install_window(u32 first, u32 chunks)
{
	return chunks && ((first >= 144 && first + chunks <= 180) ||
			  (first >= 372 && first + chunks <= 953));
}

/* NEXT is OLD with entries added over free chunks and nothing else changed. */
static inline bool n42_lwvm_only_adds(const u8 *old, const u8 *next, u32 *old_count,
				      u32 *new_count)
{
	u32 k;

	*old_count = get_unaligned_le32(old + N42_LWVM_COUNT);
	*new_count = get_unaligned_le32(next + N42_LWVM_COUNT);
	if (*old_count < 1 || *new_count <= *old_count || *new_count > N42_LWVM_MAX_PARTS ||
	    get_unaligned_le32(next + N42_LWVM_CRC) != n42_lwvm_crc(next))
		return false;
	if (memcmp(old, next, N42_LWVM_COUNT) ||
	    memcmp(old + N42_LWVM_CRC + 4, next + N42_LWVM_CRC + 4, N42_LWVM_PARTS - N42_LWVM_CRC - 4) ||
	    memcmp(old + N42_LWVM_PARTS, next + N42_LWVM_PARTS, *old_count * N42_LWVM_PART_BYTES) ||
	    memcmp(old + N42_LWVM_PARTS + *new_count * N42_LWVM_PART_BYTES,
		   next + N42_LWVM_PARTS + *new_count * N42_LWVM_PART_BYTES,
		   N42_LWVM_MAP - N42_LWVM_PARTS - *new_count * N42_LWVM_PART_BYTES))
		return false;
	for (k = 0; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 was = get_unaligned_le16(old + N42_LWVM_MAP + 2 * k);
		u16 now = get_unaligned_le16(next + N42_LWVM_MAP + 2 * k);

		if (was == now)
			continue;
		if (was != N42_LWVM_FREE || (now >> 12) < *old_count || (now >> 12) >= *new_count)
			return false;
	}
	return true;
}

/* Entry NUMBER (1-based) is the partition GUID of TYPE over FIRST.., in order. */
static inline bool n42_lwvm_entry_is(const u8 *h, u32 number, const u8 *type, const u8 *guid,
				     u32 first, u32 chunks, u64 chunk_bytes)
{
	const u8 *e = h + N42_LWVM_PARTS + (number - 1) * N42_LWVM_PART_BYTES;
	u32 k, owned = 0;

	if (!number || number > N42_LWVM_MAX_PARTS || memcmp(e, type, 16) || memcmp(e + 16, guid, 16) ||
	    get_unaligned_le64(e + 40) - get_unaligned_le64(e + 32) != (u64)chunks * chunk_bytes ||
	    get_unaligned_le64(e + 48))
		return false;
	for (k = 0; k < APPLE_SFTL_LWVM_CHUNKS; k++) {
		u16 w = get_unaligned_le16(h + N42_LWVM_MAP + 2 * k);

		if (w >> 12 == 0xf || (w >> 12) != number - 1)
			continue;
		if (k < first || k >= first + chunks || (w & 0xfff) != k - first)
			return false;
		owned++;
	}
	return owned == chunks;
}

struct n42_install_spec {
	u32 boot_number, boot_first, boot_chunks;
	u32 root_number, root_first, root_chunks;
	u8 boot_guid[16], root_guid[16];
};

/*
 * Whether NEXT may replace OLD (both copies of OLD equal): it adds exactly
 * the planned boot (XBOOTLDR) and root (Linux) entries, inside the N42
 * install windows, and passes the strict parse.
 */
static inline int n42_lwvm_install_check(const u8 *old, const u8 *old_backup, const u8 *next,
					 u64 media, const struct n42_install_spec *sp,
					 struct apple_sftl_lwvm *lw)
{
	u32 had, have;
	u64 chunk_bytes;
	int ret;

	ret = n42_lwvm_check(old, old_backup, media, lw);
	if (ret)
		return ret;
	chunk_bytes = 1ULL << lw->chunk_shift;
	if (!n42_lwvm_only_adds(old, next, &had, &have) || have != had + 2 ||
	    get_unaligned_le64(next + N42_LWVM_MEDIA) != media)
		return -EPERM;
	if (sp->boot_number <= had || sp->boot_number > have || sp->root_number <= had ||
	    sp->root_number > have || sp->boot_number == sp->root_number ||
	    !n42_lwvm_install_window(sp->boot_first, sp->boot_chunks) ||
	    !n42_lwvm_install_window(sp->root_first, sp->root_chunks) ||
	    !n42_lwvm_entry_is(next, sp->boot_number, n42_lwvm_xbootldr_type, sp->boot_guid,
			       sp->boot_first, sp->boot_chunks, chunk_bytes) ||
	    !n42_lwvm_entry_is(next, sp->root_number, n42_lwvm_linux_type, sp->root_guid,
			       sp->root_first, sp->root_chunks, chunk_bytes))
		return -EPERM;
	return n42_lwvm_check(next, next, media, lw);
}

/*
 * The block-device write fence after the install: every Linux or XBOOTLDR
 * entry, each contiguous and inside the install windows. -EPERM when such
 * an entry lies anywhere else; -ENOENT when there is none.
 */
static inline int n42_lwvm_install_ranges(const u8 *header, u64 media, struct apple_sftl_lwvm *lw,
					  u32 (*ranges)[2], u32 *slots, u32 *nr)
{
	u32 i, lbas_per_chunk;
	int ret;

	*nr = 0;
	ret = apple_sftl_lwvm_decode(header, media, lw);
	if (ret)
		return ret;
	if (lw->chunk_shift < 12)
		return -EINVAL;
	lbas_per_chunk = 1U << (lw->chunk_shift - 12);
	for (i = 0; i < lw->nr_parts; i++) {
		const struct apple_sftl_lwvm_part *p = &lw->parts[i];
		const u8 *e = header + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES;

		if (memcmp(e, n42_lwvm_linux_type, 16) && memcmp(e, n42_lwvm_xbootldr_type, 16))
			continue;
		if (p->error || p->pieced || !p->nr_chunks || get_unaligned_le64(e + 48) ||
		    p->end - p->begin != (u64)p->nr_chunks << lw->chunk_shift ||
		    !n42_lwvm_install_window(p->chunk[0], p->nr_chunks) ||
		    *nr == N42_INSTALL_MAX_RANGES)
			return -EPERM;
		ranges[*nr][0] = p->chunk[0] * lbas_per_chunk;
		ranges[*nr][1] = (p->chunk[0] + p->nr_chunks) * lbas_per_chunk;
		slots[*nr] = i + 1;
		(*nr)++;
	}
	return *nr ? 0 : -ENOENT;
}


/*
 * A header write through the block device, as Orchard's USB receiver makes
 * it: the copy at the end of chunk 0 (LBA 4095) first, then the primary
 * (LBA 0), each the host's new header. Allowed only when the pair now on the
 * medium is sound and NEXT only adds Linux or XBOOTLDR entries over free
 * chunks inside the install windows (the receiver's own rule, with the N42
 * windows on top), and, for the primary, NEXT is the copy just written.
 * Rewriting the bytes already there is allowed too.
 */
static inline int n42_lwvm_header_write_ok(const u8 *primary, const u8 *backup, const u8 *next,
					   u32 lba, u64 media, struct apple_sftl_lwvm *lw)
{
	u32 ranges[N42_INSTALL_MAX_RANGES][2], slots[N42_INSTALL_MAX_RANGES], nr, had, have, i;
	int ret;

	if (lba != N42_LWVM_PRIMARY_LBA && lba != N42_LWVM_BACKUP_LBA)
		return -EINVAL;
	if (!memcmp(lba ? backup : primary, next, N42_LWVM_BYTES))
		return 0;
	if (lba == N42_LWVM_PRIMARY_LBA ? memcmp(backup, next, N42_LWVM_BYTES) :
					  memcmp(primary, backup, N42_LWVM_BYTES))
		return -EPERM;
	ret = n42_lwvm_check(primary, primary, media, lw);
	if (ret)
		return ret;
	if (!n42_lwvm_only_adds(primary, next, &had, &have) ||
	    get_unaligned_le64(next + N42_LWVM_MEDIA) != media)
		return -EPERM;
	for (i = had; i < have; i++) {
		const u8 *e = next + N42_LWVM_PARTS + i * N42_LWVM_PART_BYTES;

		if (memcmp(e, n42_lwvm_linux_type, 16) && memcmp(e, n42_lwvm_xbootldr_type, 16))
			return -EPERM;
	}
	ret = n42_lwvm_check(next, next, media, lw);
	if (ret)
		return ret;
	return n42_lwvm_install_ranges(next, media, lw, ranges, slots, &nr);
}


#endif

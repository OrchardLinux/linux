/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_SFTL_LWVM_H
#define _APPLE_SFTL_LWVM_H

#include <linux/types.h>
#include <uapi/linux/apple-sftl.h>

#define APPLE_SFTL_LWVM_CHUNKS 1024U
#define APPLE_SFTL_LWVM_MAX_PARTS 8U
#define APPLE_SFTL_LWVM_NO_CHUNK 0xffffU

/*
 * One LwVM partition. chunk[] maps each partition chunk to the disk chunk
 * that stores it. error is 0 when every chunk is mapped exactly once, else
 * why the map cannot serve the partition. pieced marks a valid partition
 * that block/partitions/lwvm.c skips because it is not stored in order and
 * back to back.
 */
struct apple_sftl_lwvm_part {
	u64 begin;
	u64 end;
	u64 attributes;
	u8 guid[16];
	char name[37];
	u8 chunk_shift;
	bool pieced;
	int error;
	u32 nr_chunks;	/* chunks the size needs, the last one can be partial */
	u32 mapped;	/* map entries that name this partition */
	u16 chunk[APPLE_SFTL_LWVM_CHUNKS];
};

struct apple_sftl_lwvm {
	u64 media_bytes;
	u32 chunks;	/* whole chunks on the disk */
	u32 nr_parts;
	u8 chunk_shift;
	struct apple_sftl_lwvm_part parts[APPLE_SFTL_LWVM_MAX_PARTS];
};

unsigned int apple_sftl_lwvm_chunk_shift(u64 media_bytes);
int apple_sftl_lwvm_decode(const u8 *header, u64 media_bytes, struct apple_sftl_lwvm *lwvm);
int apple_sftl_lwvm_map(const struct apple_sftl_lwvm_part *part, u64 offset, u64 *disk_offset);

/*
 * A disk of the medium's size that lists only the pieced partitions, each
 * stored in order and back to back from chunk 1, so that the partition
 * parser adds them with their LwVM number, PARTUUID and name. header is
 * its first page; chunk[] maps each of its chunks to the disk chunk that
 * stores it, and the rest of it reads as zeroes.
 */
struct apple_sftl_lwvm_view {
	u64 media_bytes;
	u8 chunk_shift;
	u32 nr_parts;	/* pieced partitions it lists */
	u16 chunk[APPLE_SFTL_LWVM_CHUNKS];
	u8 header[APPLE_SFTL_LWVM_HEADER_BYTES];
};

enum apple_sftl_lwvm_page {
	APPLE_SFTL_LWVM_PAGE_DISK,	/* *disk_offset on the disk */
	APPLE_SFTL_LWVM_PAGE_HEADER,	/* the view's own header */
	APPLE_SFTL_LWVM_PAGE_ZERO,	/* no data */
};

u32 apple_sftl_lwvm_view(const u8 *header, const struct apple_sftl_lwvm *lwvm,
			 struct apple_sftl_lwvm_view *view);
enum apple_sftl_lwvm_page apple_sftl_lwvm_view_map(const struct apple_sftl_lwvm_view *view,
						   u64 offset, u64 *disk_offset);

/*
 * Immutable write allowlist derived from a verified primary/backup LwVM header
 * pair. Exact 4 KiB ranges owned by contiguous Linux or XBOOTLDR partitions
 * may be written. Partial-chunk padding, HFS+ partitions and unowned chunks
 * stay read-only.
 */
struct apple_sftl_lwvm_fence {
	u8 chunk_shift;
	u8 nr_extents;
	u32 chunks;
	u32 writable_count;
	struct {
		u32 first_page;
		u32 nr_pages;
	} extent[APPLE_SFTL_LWVM_MAX_PARTS];
};

int apple_sftl_lwvm_build_fence(const u8 *primary, const u8 *backup,
				u64 media_bytes, struct apple_sftl_lwvm_fence *fence);
bool apple_sftl_lwvm_same_media(const u8 *primary, const u8 *backup);
bool apple_sftl_lwvm_lba_writable(const struct apple_sftl_lwvm_fence *fence,
				  u32 logical_page);
bool apple_sftl_lwvm_range_writable(const struct apple_sftl_lwvm_fence *fence,
				    u32 logical_page, u32 pages);

struct apple_sftl_lwvm_update_io {
	int (*read)(void *priv, u32 logical_page, u8 *data);
	int (*write)(void *priv, u32 logical_page, const u8 *data);
	int (*flush)(void *priv);
	int (*consume)(void *priv);
};

struct apple_sftl_lwvm_update_gate {
	bool whole_disk;
	bool admin;
	bool read_open;
	bool write_open;
	bool write_ioctl;
	bool exclusive;
	bool effective_read_only;
	bool local_read_only;
	bool mutation_capable;
	bool fenced_write;
	u64 media_bytes;
	u32 backup_lba;
};

enum apple_sftl_lwvm_update_result {
	APPLE_SFTL_LWVM_UPDATE_UNCHANGED,
	APPLE_SFTL_LWVM_UPDATE_INSTALL,
	APPLE_SFTL_LWVM_UPDATE_FAIL_CLOSED,
};

int apple_sftl_lwvm_update_admit(const struct apple_sftl_lwvm_update_gate *gate);
int apple_sftl_lwvm_update_envelope(const struct apple_sftl_lwvm_update *update);
enum apple_sftl_lwvm_update_result apple_sftl_lwvm_update_result(int ret,
								 bool consumed);

int apple_sftl_lwvm_validate_update(const struct apple_sftl_lwvm_update_headers *request,
				    u64 media_bytes,
				    struct apple_sftl_lwvm_fence *new_fence,
				    u32 *transition);
int apple_sftl_lwvm_update(const struct apple_sftl_lwvm_update_headers *request,
			   u64 media_bytes, u32 backup_lba,
			   const struct apple_sftl_lwvm_update_io *io, void *priv,
			   struct apple_sftl_lwvm_fence *new_fence);

#endif

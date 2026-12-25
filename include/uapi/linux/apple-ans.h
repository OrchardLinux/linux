/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_APPLE_ANS_H
#define _UAPI_LINUX_APPLE_ANS_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* The key is raw (32 bytes) rather than SEP wrapped (64 bytes) */
#define APPLE_ANS_KEYED_READ_RAW_KEY	(1 << 0)
/* No key and no decryption: a plain read through a keyed-read slot */
#define APPLE_ANS_KEYED_READ_NO_KEY	(1 << 1)

#define APPLE_ANS_KEYED_READ_BLOCK_SIZE	4096
#define APPLE_ANS_KEYED_READ_MAX_BLOCKS	32

/**
 * struct apple_ans_keyed_read - read blocks that the NVMMU decrypts
 * @nsid: NVMe namespace
 * @nblocks: 4 KiB blocks to read, 1 to APPLE_ANS_KEYED_READ_MAX_BLOCKS
 * @slba: first block, in 4 KiB blocks from the start of the namespace
 * @iv: IV of the first block; the NVMMU counts up by one per block
 * @flags: APPLE_ANS_KEYED_READ_*
 * @key_len: 64, 32 with APPLE_ANS_KEYED_READ_RAW_KEY or 0 with
 *           APPLE_ANS_KEYED_READ_NO_KEY
 * @key: the key
 * @data: user buffer of @nblocks * 4096 bytes
 */
struct apple_ans_keyed_read {
	__u32 nsid;
	__u32 nblocks;
	__u64 slba;
	__u64 iv;
	__u32 flags;
	__u32 key_len;
	__u8  key[64];
	__u64 data;
};

#define APPLE_ANS_IOC_KEYED_READ _IOWR('N', 0xa9, struct apple_ans_keyed_read)

/* A scratch binding: for raw keys only, never in the first partition */
#define APPLE_ANS_KEYED_BIND_SCRATCH	(1 << 0)
#define APPLE_ANS_KEYED_BIND_SCRATCH_MAX_BLOCKS	64

/**
 * struct apple_ans_keyed_bind - name the blocks that a file may rewrite
 * @fd: a partition of the namespace, open for writing
 * @flags: APPLE_ANS_KEYED_BIND_*
 * @first: first block, in 4 KiB blocks from the start of the partition
 * @nblocks: 4 KiB blocks; at most
 *           APPLE_ANS_KEYED_BIND_SCRATCH_MAX_BLOCKS in a scratch binding
 *
 * Once per open file of the device, and not undone before its last close.
 * Without APPLE_ANS_KEYED_BIND_SCRATCH the file rewrites with wrapped keys
 * only, with it with raw keys only.
 */
struct apple_ans_keyed_bind {
	__s32 fd;
	__u32 flags;
	__u64 first;
	__u64 nblocks;
};

/* The key is raw (32 bytes) rather than SEP wrapped (64 bytes) */
#define APPLE_ANS_KEYED_WRITE_RAW_KEY	(1 << 0)
/* One B-tree node of an APFS volume, under the wrapped key of the volume */
#define APPLE_ANS_KEYED_WRITE_META	(1 << 1)
/* Blocks of a file after its first one, under the wrapped key of the file */
#define APPLE_ANS_KEYED_WRITE_TAIL	(1 << 2)
/* One block that is not encrypted: an APFS object, no key */
#define APPLE_ANS_KEYED_WRITE_PLAIN	(1 << 3)
/* With APPLE_ANS_KEYED_WRITE_PLAIN: an allocation bitmap, no object */
#define APPLE_ANS_KEYED_WRITE_BITMAP	(1 << 4)

/* Bits that one write may set in an allocation bitmap */
#define APPLE_ANS_KEYED_WRITE_BITMAP_MAX_BITS	64

/* The blocks hold @data, and @readback is what is on the disk */
#define APPLE_ANS_REWRITE_DONE		0
/* ESTALE: the disk does not hold @expect; nothing was written */
#define APPLE_ANS_REWRITE_STALE		1
/* EIO: written, but the blocks do not decrypt to @data; see @readback */
#define APPLE_ANS_REWRITE_MISMATCH	2
/* The write, its flush or a read after it failed: the blocks may hold anything */
#define APPLE_ANS_REWRITE_UNKNOWN	3
/* EBADMSG: the plaintext is not what its kind allows; nothing was written */
#define APPLE_ANS_REWRITE_REFUSED	4
/* Any other error: nothing was written */
#define APPLE_ANS_REWRITE_FAILED	5

/**
 * struct apple_ans_keyed_rewrite - replace blocks that the NVMMU encrypts
 * @nsid: NVMe namespace
 * @nblocks: 4 KiB blocks to write, 1 to APPLE_ANS_KEYED_READ_MAX_BLOCKS
 * @slba: first block, in 4 KiB blocks from the start of the namespace
 * @iv: IV of the first block; 0 with a wrapped key, unless a flag says else
 * @flags: APPLE_ANS_KEYED_WRITE_*
 * @key_len: 64, 32 with APPLE_ANS_KEYED_WRITE_RAW_KEY or 0 with
 *           APPLE_ANS_KEYED_WRITE_PLAIN
 * @key: the key
 * @data: user buffer of @nblocks * 4096 bytes, the new plaintext
 * @expect: user buffer of the same size, the ciphertext on the disk now
 * @readback: user buffer of the same size or 0; gets the ciphertext on the
 *            disk after the write
 * @result: APPLE_ANS_REWRITE_*, also set when the call fails
 * @reserved: 0 without APPLE_ANS_KEYED_WRITE_TAIL
 * @head: with APPLE_ANS_KEYED_WRITE_TAIL, the first block of the file, in
 *        4 KiB blocks from the first block that the file is bound to
 *
 * The blocks must lie in what the file was bound to with
 * APPLE_ANS_IOC_KEYED_BIND. They are written only while a plain read of them
 * returns @expect and, with a wrapped key, while both what they decrypt to
 * and @data begin with "bplist00". The write is flushed, and the blocks are
 * read back plain into @readback and through the key to compare with @data.
 *
 * Three more kinds write what a file of an APFS volume needs to grow. Each
 * takes a binding for wrapped keys and one flag, and is off unless the
 * apple_ans_keyed_meta parameter is set. "Address" is the number of the block
 * in the partition that the file is bound to, and an object is valid when its
 * Fletcher-64 checksum is right.
 *
 * APPLE_ANS_KEYED_WRITE_META: one block, @iv is its address. What it decrypts
 * to and @data are valid objects with the same identifier, transaction, type
 * and subtype, a B-tree root or node of the file-system tree or of the
 * extent-reference tree, with the same node flags and level. A physical
 * object has its address as its identifier.
 *
 * APPLE_ANS_KEYED_WRITE_TAIL: @iv is not 0. The block @head lies in the
 * binding, is not written by this call and begins with "bplist00" when read
 * through the key with an IV of 0.
 *
 * APPLE_ANS_KEYED_WRITE_PLAIN: one block, no key, @iv 0. The block and @data
 * are valid objects with the same identifier, transaction, type and subtype:
 * a space manager, a chunk-info block, a volume superblock or a node of the
 * extent-reference tree. With APPLE_ANS_KEYED_WRITE_BITMAP they are no
 * objects: @data has every bit that the block has, and at most
 * APPLE_ANS_KEYED_WRITE_BITMAP_MAX_BITS more.
 */
struct apple_ans_keyed_rewrite {
	__u32 nsid;
	__u32 nblocks;
	__u64 slba;
	__u64 iv;
	__u32 flags;
	__u32 key_len;
	__u8  key[64];
	__u64 data;
	__u64 expect;
	__u64 readback;
	__u32 result;
	union {
		__u32 reserved;
		__u32 head;
	};
};

#define APPLE_ANS_IOC_KEYED_REWRITE \
	_IOWR('N', 0xaa, struct apple_ans_keyed_rewrite)
#define APPLE_ANS_IOC_KEYED_BIND _IOW('N', 0xab, struct apple_ans_keyed_bind)

#endif /* _UAPI_LINUX_APPLE_ANS_H */

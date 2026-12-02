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

/* The blocks hold @data, and @readback is what is on the disk */
#define APPLE_ANS_REWRITE_DONE		0
/* ESTALE: the disk does not hold @expect; nothing was written */
#define APPLE_ANS_REWRITE_STALE		1
/* EIO: written, but the blocks do not decrypt to @data; see @readback */
#define APPLE_ANS_REWRITE_MISMATCH	2
/* The write, its flush or a read after it failed: the blocks may hold anything */
#define APPLE_ANS_REWRITE_UNKNOWN	3
/* EBADMSG: the plaintext is not a property list; nothing was written */
#define APPLE_ANS_REWRITE_REFUSED	4
/* Any other error: nothing was written */
#define APPLE_ANS_REWRITE_FAILED	5

/**
 * struct apple_ans_keyed_rewrite - replace blocks that the NVMMU encrypts
 * @nsid: NVMe namespace
 * @nblocks: 4 KiB blocks to write, 1 to APPLE_ANS_KEYED_READ_MAX_BLOCKS
 * @slba: first block, in 4 KiB blocks from the start of the namespace
 * @iv: IV of the first block; 0 with a wrapped key
 * @flags: APPLE_ANS_KEYED_WRITE_*
 * @key_len: 64, or 32 with APPLE_ANS_KEYED_WRITE_RAW_KEY
 * @key: the key
 * @data: user buffer of @nblocks * 4096 bytes, the new plaintext
 * @expect: user buffer of the same size, the ciphertext on the disk now
 * @readback: user buffer of the same size or 0; gets the ciphertext on the
 *            disk after the write
 * @result: APPLE_ANS_REWRITE_*, also set when the call fails
 * @reserved: 0
 *
 * The blocks must lie in what the file was bound to with
 * APPLE_ANS_IOC_KEYED_BIND. They are written only while a plain read of them
 * returns @expect and, with a wrapped key, while both what they decrypt to
 * and @data begin with "bplist00". The write is flushed, and the blocks are
 * read back plain into @readback and through the key to compare with @data.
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
	__u32 reserved;
};

#define APPLE_ANS_IOC_KEYED_REWRITE \
	_IOWR('N', 0xaa, struct apple_ans_keyed_rewrite)
#define APPLE_ANS_IOC_KEYED_BIND _IOW('N', 0xab, struct apple_ans_keyed_bind)

#endif /* _UAPI_LINUX_APPLE_ANS_H */

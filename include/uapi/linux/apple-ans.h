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

#endif /* _UAPI_LINUX_APPLE_ANS_H */

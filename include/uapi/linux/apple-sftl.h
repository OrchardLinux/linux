/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_APPLE_SFTL_H
#define _UAPI_LINUX_APPLE_SFTL_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define APPLE_SFTL_LWVM_UPDATE_ABI_VERSION	1U
#define APPLE_SFTL_LWVM_HEADER_BYTES		4096U
#define APPLE_SFTL_LWVM_UPDATE_BYTES		8192U

#define APPLE_SFTL_LWVM_TRANSITION_IOS_DATA_TO_LINUX_P3	(1U << 0)
#define APPLE_SFTL_LWVM_TRANSITION_LINUX_P3_TO_XBOOTLDR_P4	(1U << 1)

#define APPLE_SFTL_LWVM_CAP_PROGRAM_READY	(1U << 0)
#define APPLE_SFTL_LWVM_CAP_JOURNAL_READY	(1U << 1)
#define APPLE_SFTL_LWVM_CAP_HEADERS_READABLE	(1U << 2)
#define APPLE_SFTL_LWVM_CAP_HEADERS_IDENTICAL	(1U << 3)
#define APPLE_SFTL_LWVM_CAP_HEADERS_VALID	(1U << 4)
#define APPLE_SFTL_LWVM_CAP_UPDATE_AVAILABLE	(1U << 5)
#define APPLE_SFTL_LWVM_CAP_HEADERS_SAME_MEDIA	(1U << 6)
#define APPLE_SFTL_LWVM_CAP_UPDATE_CONSUMED	(1U << 7)

struct apple_sftl_lwvm_update_caps {
	__u32 abi_version;
	__u32 struct_bytes;
	__u32 header_bytes;
	__u32 request_bytes;
	__u32 logical_block_bytes;
	__u32 primary_lba;
	__u32 backup_lba;
	__u32 supported_transitions;
	__u32 flags;
	__u32 reserved[7];
};

struct apple_sftl_lwvm_update_headers {
	__u8 before[APPLE_SFTL_LWVM_HEADER_BYTES];
	__u8 after[APPLE_SFTL_LWVM_HEADER_BYTES];
};

struct apple_sftl_lwvm_update {
	__aligned_u64 headers_ptr;
	__u32 headers_bytes;
	__u32 reserved;
};

#define APPLE_SFTL_IOCTL_MAGIC	0xf7
#define APPLE_SFTL_IOC_GET_LWVM_UPDATE_CAPS \
	_IOR(APPLE_SFTL_IOCTL_MAGIC, 0x00, struct apple_sftl_lwvm_update_caps)
#define APPLE_SFTL_IOC_UPDATE_LWVM \
	_IOW(APPLE_SFTL_IOCTL_MAGIC, 0x01, struct apple_sftl_lwvm_update)

#endif /* _UAPI_LINUX_APPLE_SFTL_H */

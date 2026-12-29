/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_APPLE_Z2_FIREFLY_H
#define _UAPI_LINUX_APPLE_Z2_FIREFLY_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define APPLE_Z2_FIREFLY_MAGIC			'Z'

#define APPLE_Z2_FIREFLY_DESCRIPTOR_LEN		44
#define APPLE_Z2_FIREFLY_DISCONNECT_LEN		6
#define APPLE_Z2_FIREFLY_CONNECT_FRAME_LEN	50
#define APPLE_Z2_FIREFLY_MODE_FRAME_LEN		2
#define APPLE_Z2_FIREFLY_MAX_REPORT_LEN		512

#define APPLE_Z2_FIREFLY_REPORT_INPUT		0x53
#define APPLE_Z2_FIREFLY_REPORT_MODE		0x60
#define APPLE_Z2_FIREFLY_REPORT_CONNECT		0x62

#define APPLE_Z2_FIREFLY_MODE_OFF		0x00
#define APPLE_Z2_FIREFLY_MODE_ON		0x01
#define APPLE_Z2_FIREFLY_MODE_ON_V2		0x02
#define APPLE_Z2_FIREFLY_MODE_RESEND		0xff

struct apple_z2_firefly_connect {
	__u8 descriptor[APPLE_Z2_FIREFLY_DESCRIPTOR_LEN];
};

struct apple_z2_firefly_mode {
	__u8 mode;
	__u8 reserved[3];
};

struct apple_z2_firefly_status {
	__u32 armed;
	__u32 mode;
	__u32 queued;
	__u32 dropped;
};

/*
 * Each read() from /dev/apple-z2-firefly returns one length-framed 0x53
 * report: __le16 len (payload length, 6..512) followed by payload[len].
 */
struct apple_z2_firefly_frame_hdr {
	__le16 len;
};

#define APPLE_Z2_FIREFLY_IOC_CONNECT \
	_IOW(APPLE_Z2_FIREFLY_MAGIC, 0x60, struct apple_z2_firefly_connect)
#define APPLE_Z2_FIREFLY_IOC_DISCONNECT \
	_IO(APPLE_Z2_FIREFLY_MAGIC, 0x61)
#define APPLE_Z2_FIREFLY_IOC_SET_MODE \
	_IOW(APPLE_Z2_FIREFLY_MAGIC, 0x62, struct apple_z2_firefly_mode)
#define APPLE_Z2_FIREFLY_IOC_RESEND \
	_IO(APPLE_Z2_FIREFLY_MAGIC, 0x63)
#define APPLE_Z2_FIREFLY_IOC_GET_STATUS \
	_IOR(APPLE_Z2_FIREFLY_MAGIC, 0x64, struct apple_z2_firefly_status)

#endif /* _UAPI_LINUX_APPLE_Z2_FIREFLY_H */

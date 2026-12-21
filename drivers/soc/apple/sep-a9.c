// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A9 (s8000/s8003) Secure Enclave mailbox driver.
 *
 * The SEP is an ASC coprocessor: registers at 0x20DA00000, a 32-bit mailbox
 * at +0x4000 and four GIC interrupts (ADT "interrupts" = 99 98 101 100).
 * The AP and the SEP exchange 64-bit little-endian messages:
 *
 *	bits  0..7	destination endpoint
 *	bits  8..15	tag
 *	bits 16..23	opcode
 *	bits 24..31	parameter
 *	bits 32..63	data
 *
 * sepOS announces its services on endpoint 0xfd: op 0 carries the endpoint's
 * 4CC, op 1 its OOL (out-of-line buffer) page-count ranges. The driver only
 * listens; it never asks for, guesses or probes an endpoint. A service is
 * usable once both halves of its advertisement are known from the mailbox.
 *
 * A usable endpoint gets a send and a receive OOL buffer, published with four
 * control messages on endpoint 0 ('cntl'). Commands then use
 * AppleSEPGenericTransfer: each OOL buffer holds a seven-u32 little-endian
 * header (version, total, offset, flags, reserved, command, chunk length) and
 * the payload at +0x1c, and a message is carried in as many chunks as the
 * endpoint's own buffer needs. Tags 0xfc/0xfd/0xfe/0xff are the chunk, credit
 * and error tags; exactly one such transaction may exist mailbox-wide, and it
 * has one absolute deadline.
 *
 * Words that arrive with a tag outside 0xfc..0xff on the selected SBIO async
 * endpoint are recorded read-only in a fixed-size ring and never answered.
 * xarm has a separate, explicitly enabled worker below.
 *
 * Nothing is sent automatically until a privileged /dev/sep-a9 ioctl opts in.
 * Arming, publishing buffers and transactions are explicit ioctls; xART
 * responder mode (SEP_A9_XART_START) is consent-gated and services later
 * SEP-driven GET/SAVE words from RAM or, after SEP_A9_XART_SHARED_SELECT,
 * read-only from the store that iOS keeps on disk.
 *
 * Arming activates the AppleA7IOPV2 wrapper the way AppleA7IOP::start does
 * after setActive(true), but only while the SEP PMGR word is
 * what pongoOS handed over (0x4f0000ff; AUTO_ENABLE is only warned about):
 * the driver never writes PMGR, CPU RUN, NMI or reset. Every AP->SEP message
 * is one 64-bit store to +0x4010, as in AppleA7IOPV2::postMailbox. Probe and
 * arm log the PMGR word and SEP +0x28/+0x44/+0xb88 read-only, for comparison
 * with pongoOS peeks.
 *
 * SEP->AP messages are popped with the matching single 64-bit load from
 * +0x4038, but only after recv_sts bit 17 says that the FIFO is nonempty.
 */

#include <linux/bitfield.h>
#include <linux/bio.h>
#include <linux/blkdev.h>
#include <linux/capability.h>
#include <linux/poll.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/of_reserved_mem.h>
#include <linux/seq_file.h>
#include <linux/firmware.h>
#include <linux/pagemap.h>
#include <linux/seq_buf.h>
#include <linux/vmalloc.h>
#include <linux/fs.h>
#include <linux/rwsem.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/mm.h>
#include <linux/sched/signal.h>
#include <linux/completion.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <asm/cacheflush.h>

#include <uapi/linux/apple-sep.h>

#include <linux/apple-sep-a9.h>

#define SEP_MBOX_OFFSET		0x4000
#define SEP_MBOX_SIZE		0x1000

/*
 * Mailbox register layout (pongoOS struct mailbox_registers32), except that
 * the AP->SEP message is sent the way AppleA7IOPV2::postMailbox
 * (0xfffffff005b4e4a8) does: one 64-bit store to +0x4010, not pongoOS's two
 * 32-bit stores to +0x4010/+0x4014. AppleA7IOPV2's receive primitive
 * (0xfffffff005b4e498) uses one 64-bit load from +0x4038.
 */
#define SEP_MBOX_DIS_INT	0x00
#define SEP_MBOX_EN_INT		0x04
#define SEP_MBOX_SND_STS	0x08
#define SEP_MBOX_SND		0x10	/* 64-bit, written with writeq() only */
#define SEP_MBOX_RECV_STS	0x20
#define SEP_MBOX_RECV		0x38	/* 64-bit, read with readq() only */

/*
 * Status bits, as in every Apple mailbox variant: bit 16 full, bit 17 empty.
 * recv_sts bit 17 clear => a message is waiting (pongoOS sep_check_mailbox);
 * snd_sts bit 16 set => the AP->SEP FIFO has no room.
 */
#define SEP_MBOX_STS_FULL	0x10000
#define SEP_MBOX_STS_EMPTY	0x20000
/* pongoOS enables exactly this interrupt bit after probe */
#define SEP_MBOX_INT_ENABLE	0x1000
#define SEP_TX_TIMEOUT_US	100000
/* transport proof: queued AP->SEP words must be consumed within 1 s */
#define SEP_DRAIN_TIMEOUT_US	1000000

/*
 * AppleA7IOPV2 wrapper, offsets from the SEP base (not the mailbox). The
 * interrupt mask has a set/clear pair in two views, primary +0x4000/+0x4004
 * (= DIS_INT/EN_INT above) and mirror +0xc00/+0xc04; reads of either register
 * of a pair return the mask. +0x4008 and +0x4020 are snd_sts and recv_sts.
 */
#define SEP_WRAP_MASK_SET	0x4000
#define SEP_WRAP_MASK_CLR	0x4004
#define SEP_WRAP_MIRROR_SET	0x0c00
#define SEP_WRAP_MIRROR_CLR	0x0c04
#define SEP_WRAP_INBOX_CTL	0x4008
#define SEP_WRAP_OUTBOX_CTL	0x4020
#define SEP_WRAP_MASK_ALL	0x1111
#define SEP_WRAP_INBOX_IRQ	0x0001	/* bit 0: AP->SEP (inbox) notification */
#define SEP_WRAP_OUTBOX_IRQ	0x1000	/* bit 12: SEP->AP (outbox) notification */
#define SEP_WRAP_OUTBOX_EN	0x0001	/* AppleA7IOPV2_setOutboxEnable */
#define SEP_WRAP_NREGS		6

/* PMGR power-state word, as in drivers/pmdomain/apple/pmgr-pwrstate.c */
#define SEP_PS_RESET		BIT(31)
#define SEP_PS_AUTO_ENABLE	BIT(28)
#define SEP_PS_ACTUAL		GENMASK(7, 4)
#define SEP_PS_TARGET		GENMASK(3, 0)
#define SEP_PS_ACTIVE		0xf

struct sep_regs {
	u16 mbox;
	u16 wrap_mask_set;
	u16 wrap_mask_clr;
	u16 mirror_set;
	u16 mirror_clr;
	u16 inbox_ctl;
	u16 outbox_ctl;
	u16 cpu_ctrl;
	u16 cpu_status;
	u16 core_regs[5];
};

static const struct sep_regs sep_regs_v2 = {
	.mbox = SEP_MBOX_OFFSET,
	.wrap_mask_set = SEP_WRAP_MASK_SET,
	.wrap_mask_clr = SEP_WRAP_MASK_CLR,
	.mirror_set = SEP_WRAP_MIRROR_SET,
	.mirror_clr = SEP_WRAP_MIRROR_CLR,
	.inbox_ctl = SEP_WRAP_INBOX_CTL,
	.outbox_ctl = SEP_WRAP_OUTBOX_CTL,
	.cpu_ctrl = 0x44,
	.cpu_status = 0xb88,
	.core_regs = { 0x28, 0x44, 0xb88, SEP_WRAP_INBOX_CTL, SEP_WRAP_OUTBOX_CTL },
};

/*
 * AppleA7IOPV1 (T7000 / A8, ADT reg window 0x2000): mailbox at +0x1000,
 * CPU control at +0x28 (RUN bit 4), CPU status at +0xb88, no IRQ mirror.
 */
static const struct sep_regs sep_regs_v1 = {
	.mbox = 0x1000,
	.wrap_mask_set = 0x1000,
	.wrap_mask_clr = 0x1004,
	.mirror_set = 0,
	.mirror_clr = 0,
	.inbox_ctl = 0x1008,
	.outbox_ctl = 0x1020,
	.cpu_ctrl = 0x28,
	.cpu_status = 0xb88,
	.core_regs = { 0x28, 0x28, 0xb88, 0x1008, 0x1020 },
};

struct sep_soc_data {
	const struct sep_regs *regs;
	u32 handoff;
	u64 dram_base;
	bool alloc_root;
	bool no_split_rom_tx;
	bool arts_save_gate;
};

/*
 * The word pongoOS leaves after booting sepOS ("PMGR sep inherited
 * reg=4f0000ff", 15:42). ps_sep carries apple,no-auto-pm so Linux keeps it.
 * AUTO_ENABLE (bit 28) is no longer suspected: at 16:18 a word stayed queued
 * under pongoOS with the word at 0x4f0000ff. Arm and wake-test therefore only
 * warn about bit 28, and refuse any other difference from this value.
 */
static const struct sep_soc_data sep_s800x = {
	.regs = &sep_regs_v2,
	.handoff = 0x4f0000ff, .dram_base = 0x800000000ULL,
};
static const struct sep_soc_data sep_t8010 = {
	.regs = &sep_regs_v2,
	.handoff = 0x5f0000ff, .dram_base = 0x800000000ULL, .alloc_root = true,
};
static const struct sep_soc_data sep_t7000 = {
	.regs = &sep_regs_v1,
	.handoff = 0, .dram_base = 0x800000000ULL,
	.alloc_root = true, .no_split_rom_tx = true, .arts_save_gate = true,
};

/*
 * SEP block registers snapshotted read-only at probe and arm, in this order:
 * +0x28, +0x44 (CPU control, RUN), +0xb88, then snd_sts and recv_sts.
 */
#define SEP_CORE_NREGS		5

/* Endpoint-0 nap wake, as XNU's AppleSEPManager sends it */
#define SEP_OP_NAP_WAKE		0x0e	/* AP: raw 0x00000000000e0000, twice */
#define SEP_OP_NAP_AWAKE	0x0f	/* SEP: wake indication */
#define SEP_OP_OS_ACTIVE	0x15	/* SEP: wake indication, also OS active */
#define SEP_WAKE_WAIT_US	1000000

#define SEP_LOG_ENTRIES		256
/* Passive capture of unsolicited (non-transport) SBIO words; read-only. */
#define SEP_NOTIFY_ENTRIES	32

#define SEP_MSG_EP(ep)		((u64)(ep) & 0xff)
#define SEP_MSG_TAG(tag)	(((u64)(tag) & 0xff) << 8)
#define SEP_MSG_OP(op)		(((u64)(op) & 0xff) << 16)
#define SEP_MSG_PARAM(param)	(((u64)(param) & 0xff) << 24)
#define SEP_MSG_DATA(data)	(((u64)(data)) << 32)
#define SEP_MSG(ep, tag, op, param, data) \
	(SEP_MSG_EP(ep) | SEP_MSG_TAG(tag) | SEP_MSG_OP(op) | \
	 SEP_MSG_PARAM(param) | SEP_MSG_DATA(data))

#define SEP_MSG_GET_EP(msg)	((u8)((msg) & 0xff))
#define SEP_MSG_GET_TAG(msg)	((u8)(((msg) >> 8) & 0xff))
#define SEP_MSG_GET_OP(msg)	((u8)(((msg) >> 16) & 0xff))
#define SEP_MSG_GET_PARAM(msg)	((u8)(((msg) >> 24) & 0xff))
#define SEP_MSG_GET_DATA(msg)	((u32)((msg) >> 32))

/*
 * xART's eight-byte service word and CRC.  This block deliberately has no
 * kernel dependencies, so it can be compiled and tested on its own.
 */
/* >>> SEP_XART_CORE_BEGIN */
#define SEP_XART_OP_GET		0x00
#define SEP_XART_OP_SAVE	0x01
#define SEP_XART_OP_GET_LOCKER	0x05
#define SEP_XART_OP_SAVE_LOCKER	0x06
#define SEP_XART_OP_DEL_LOCKER	0x07
#define SEP_XART_OP_CAPABILITY	0x0e
#define SEP_XART_NS_COUNT	2
#define SEP_XART_PREFIX_LEN	17
#define SEP_XART_OOL_SIZE	0x8000
#define SEP_XART_MAX_PAYLOAD	(SEP_XART_OOL_SIZE - SEP_XART_PREFIX_LEN)
/* Results are XNU errno values, as AppleSEPXART returns them. */
#define SEP_XART_RESULT_OK	0x00
#define SEP_XART_RESULT_EIO	0x05
#define SEP_XART_RESULT_EINVAL	0x16
#define SEP_XART_RESULT_EROFS	0x1e

enum sep_xart_phase {
	SEP_XART_EXPECT_MISS,
	SEP_XART_EXPECT_SAVE,
	SEP_XART_EXPECT_HIT,
	SEP_XART_COMPLETE,
};

struct sep_xart_word {
	u16 len;
	u16 crc;
	u8 ep;
	u8 tag;
	u8 op;
	u8 flags;
};

static void sep_xart_unpack(u64 raw, struct sep_xart_word *word)
{
	word->ep = (u8)raw;
	word->tag = (u8)(raw >> 8);
	word->op = (u8)(raw >> 16);
	word->len = (u16)(raw >> 24);
	word->flags = (u8)(raw >> 40);
	word->crc = (u16)(raw >> 48);
}

/* A response changes only result/op and length; tag, flags and CRC echo. */
static u64 sep_xart_response(const struct sep_xart_word *request, u8 result,
			     u16 len)
{
	return (u64)request->ep | (u64)request->tag << 8 |
	       (u64)result << 16 | (u64)len << 24 |
	       (u64)request->flags << 40 | (u64)request->crc << 48;
}

static u16 sep_xart_crc16(const u8 *bytes, size_t len)
{
	u16 crc = 0xffff;
	size_t i;
	unsigned int bit;

	for (i = 0; i < len; i++) {
		crc ^= (u16)bytes[i] << 8;
		for (bit = 0; bit < 8; bit++)
			crc = crc & 0x8000 ? (u16)(crc << 1) ^ 0x1021 :
			      (u16)(crc << 1);
	}
	return crc;
}

static bool sep_xart_request_valid(const struct sep_xart_word *request)
{
	if (request->flags & ~1)
		return false;
	if (request->op == SEP_XART_OP_GET)
		return request->len == 0;
	if (request->op == SEP_XART_OP_SAVE)
		return request->len && request->len <= SEP_XART_MAX_PAYLOAD;
	return false;
}

static bool sep_xart_generation_live(u32 generation, u32 pending_generation,
				     bool enabled, bool stopped, bool pending)
{
	return enabled && !stopped && pending &&
	       generation == pending_generation;
}

static bool sep_xart_sequence_valid(u8 phase, u8 flow_ns,
				    const struct sep_xart_word *request,
				    bool record_valid)
{
	/* Boot-lifetime service: any main-record GET or SAVE, in any order. */
	if (request->op == SEP_XART_OP_GET || request->op == SEP_XART_OP_SAVE)
		return true;
	switch (phase) {
	case SEP_XART_EXPECT_MISS:
		return request->op == SEP_XART_OP_GET && !record_valid;
	case SEP_XART_EXPECT_SAVE:
		return request->op == SEP_XART_OP_SAVE &&
		       request->flags == flow_ns;
	case SEP_XART_EXPECT_HIT:
		return request->op == SEP_XART_OP_GET &&
		       request->flags == flow_ns && record_valid;
	default:
		return false;
	}
}

/* Apple frames every main-record GET as 17 zero bytes followed by the record. */
static size_t sep_xart_frame_get(u8 *out, size_t capacity,
				 const u8 *record, size_t record_len,
				 bool valid)
{
	size_t framed_len = SEP_XART_PREFIX_LEN + (valid ? record_len : 0);

	if (!out || framed_len > capacity ||
	    (valid && (!record || record_len > SEP_XART_MAX_PAYLOAD)))
		return 0;
	memset(out, 0, SEP_XART_PREFIX_LEN);
	if (valid && record_len)
		memcpy(out + SEP_XART_PREFIX_LEN, record, record_len);
	return framed_len;
}
/* <<< SEP_XART_CORE_END */

/*
 * iOS keeps xART in a "gigalocker" file: an array of 0x9000-byte slots with
 * one record per slot.  AppleSEPManager writes a 0x22-byte header in front of
 * each record; the record itself is the sepOS blob, byte for byte:
 *
 *	+0x00 u8	unused
 *	+0x01 u8	type: 0 free, 1 USER xART, 2 SEP xART, 3 USER locker,
 *			4 SEP locker
 *	+0x02 u8[16]	locker UUID, all zero for types 1 and 2
 *	+0x12 le32	payload size, 1..0x8000
 *	+0x16 le32	CRC-32 of the payload (the zlib one)
 *	+0x1a le64	generation, a file-wide counter of record writes
 *	+0x22		payload
 *
 * A record's id is its type and UUID.  When iOS opens the file it wipes every
 * slot that fails the checks below and the older one of two slots with the
 * same id.  This block only reports such slots: repairing them is left to
 * iOS.  It has no kernel dependencies either and is tested on the host
 * against a real file.
 *
 * A record is never changed in place.  iOS writes the new copy, with the next
 * generation, into a free slot and then zeroes the first 4 KiB of the old
 * one; the block also holds that slot choice and the slot image.
 */
/* >>> SEP_GL_CORE_BEGIN */
#define SEP_GL_SLOT_SIZE	0x9000
#define SEP_GL_HDR_LEN		0x22
#define SEP_GL_MAX_PAYLOAD	0x8000
/* A main record goes to sepOS after a 17-byte prefix in a 0x8000-byte buffer. */
#define SEP_GL_MAX_MAIN_PAYLOAD	(0x8000 - 17)
#define SEP_GL_UUID_LEN		16
#define SEP_GL_TYPE_FREE	0
#define SEP_GL_TYPE_USER_XART	1
#define SEP_GL_TYPE_SEP_XART	2
#define SEP_GL_TYPE_USER_LOCKER	3
#define SEP_GL_TYPE_SEP_LOCKER	4
/* iOS keeps one free slot as the target of an update, and so needs two. */
#define SEP_GL_MIN_FREE		2

enum sep_gl_fault {
	SEP_GL_OK,
	SEP_GL_FREE_WITH_UUID,	/* would be wiped by iOS */
	SEP_GL_BAD_TYPE,	/* would be wiped by iOS */
	SEP_GL_BAD_SIZE,	/* would be wiped by iOS */
	SEP_GL_BAD_CRC,		/* would be wiped by iOS */
	SEP_GL_DUPLICATE,	/* the older copy would be wiped by iOS */
	SEP_GL_NO_SEP_RECORD,	/* iOS has not initialised the store */
	SEP_GL_NO_SPARE,	/* fewer than SEP_GL_MIN_FREE free slots */
	SEP_GL_TOO_LARGE,	/* a main record a GET could not carry */
	SEP_GL_NO_USER_RECORD,	/* read-write only: iOS has made no USER record */
};

struct sep_gl_hdr {
	u64 generation;
	u32 size;
	u32 crc;
	u8 type;
	u8 uuid[SEP_GL_UUID_LEN];
};

struct sep_gl_summary {
	u64 max_generation;
	u32 used;
	u32 free;
	u32 fault_slot;		/* valid when the check returned a fault */
};

static void sep_gl_unpack(const u8 *raw, struct sep_gl_hdr *hdr)
{
	unsigned int i;

	hdr->type = raw[1];
	memcpy(hdr->uuid, raw + 2, SEP_GL_UUID_LEN);
	hdr->size = 0;
	hdr->crc = 0;
	hdr->generation = 0;
	for (i = 0; i < 4; i++) {
		hdr->size |= (u32)raw[0x12 + i] << (8 * i);
		hdr->crc |= (u32)raw[0x16 + i] << (8 * i);
	}
	for (i = 0; i < 8; i++)
		hdr->generation |= (u64)raw[0x1a + i] << (8 * i);
}

static void sep_gl_pack(u8 *raw, const struct sep_gl_hdr *hdr)
{
	unsigned int i;

	raw[0] = 0;
	raw[1] = hdr->type;
	memcpy(raw + 2, hdr->uuid, SEP_GL_UUID_LEN);
	for (i = 0; i < 4; i++) {
		raw[0x12 + i] = (u8)(hdr->size >> (8 * i));
		raw[0x16 + i] = (u8)(hdr->crc >> (8 * i));
	}
	for (i = 0; i < 8; i++)
		raw[0x1a + i] = (u8)(hdr->generation >> (8 * i));
}

static u32 sep_gl_crc32(const u8 *bytes, size_t len)
{
	u32 crc = 0xffffffff;
	size_t i;
	unsigned int bit;

	for (i = 0; i < len; i++) {
		crc ^= bytes[i];
		for (bit = 0; bit < 8; bit++)
			crc = crc & 1 ? (crc >> 1) ^ 0xedb88320 : crc >> 1;
	}
	return ~crc;
}

static bool sep_gl_uuid_is_zero(const u8 *uuid)
{
	unsigned int i;

	for (i = 0; i < SEP_GL_UUID_LEN; i++)
		if (uuid[i])
			return false;
	return true;
}

/* The checks that need the header only.  A free slot is SEP_GL_OK. */
static enum sep_gl_fault sep_gl_check_hdr(const struct sep_gl_hdr *hdr)
{
	if (hdr->type == SEP_GL_TYPE_FREE)
		return sep_gl_uuid_is_zero(hdr->uuid) ? SEP_GL_OK :
		       SEP_GL_FREE_WITH_UUID;
	if (hdr->type > SEP_GL_TYPE_SEP_LOCKER)
		return SEP_GL_BAD_TYPE;
	if (!hdr->size || hdr->size > SEP_GL_MAX_PAYLOAD)
		return SEP_GL_BAD_SIZE;
	return SEP_GL_OK;
}

/* @payload holds hdr->size bytes of a used slot that passed the check above. */
static enum sep_gl_fault sep_gl_check_payload(const struct sep_gl_hdr *hdr,
					      const u8 *payload)
{
	return sep_gl_crc32(payload, hdr->size) == hdr->crc ? SEP_GL_OK :
	       SEP_GL_BAD_CRC;
}

/*
 * The slot that holds a record, or -1.  A NULL @uuid is the all-zero one.
 * An accepted store has no id twice.  After a failed write it can have, and
 * then the copy with the higher generation is the record, as iOS's repair
 * would choose.
 */
static int sep_gl_find(const struct sep_gl_hdr *table, u32 slots, u8 type,
		       const u8 *uuid)
{
	int found = -1;
	u32 i;

	for (i = 0; i < slots; i++) {
		if (table[i].type != type || type == SEP_GL_TYPE_FREE)
			continue;
		if (!(uuid ? !memcmp(table[i].uuid, uuid, SEP_GL_UUID_LEN) :
			     sep_gl_uuid_is_zero(table[i].uuid)))
			continue;
		if (found < 0 || table[i].generation > table[found].generation)
			found = (int)i;
	}
	return found;
}

/*
 * The checks over the whole table, for slots that each passed the two checks
 * above: no id twice, every main record fits a GET reply, a SEP xART record,
 * and room for iOS's next writes.  iOS never saves a main record that large;
 * a store with one is not served, because that GET could not be answered.
 */
static enum sep_gl_fault sep_gl_check_table(const struct sep_gl_hdr *table,
					    u32 slots,
					    struct sep_gl_summary *sum)
{
	u32 i;

	memset(sum, 0, sizeof(*sum));
	for (i = 0; i < slots; i++) {
		if (table[i].type == SEP_GL_TYPE_FREE) {
			sum->free++;
			continue;
		}
		sum->used++;
		if (table[i].generation > sum->max_generation)
			sum->max_generation = table[i].generation;
		if (sep_gl_find(table, i, table[i].type, table[i].uuid) >= 0) {
			sum->fault_slot = i;
			return SEP_GL_DUPLICATE;
		}
		if ((table[i].type == SEP_GL_TYPE_USER_XART ||
		     table[i].type == SEP_GL_TYPE_SEP_XART) &&
		    table[i].size > SEP_GL_MAX_MAIN_PAYLOAD) {
			sum->fault_slot = i;
			return SEP_GL_TOO_LARGE;
		}
	}
	if (sep_gl_find(table, slots, SEP_GL_TYPE_SEP_XART, NULL) < 0)
		return SEP_GL_NO_SEP_RECORD;
	if (sum->free < SEP_GL_MIN_FREE)
		return SEP_GL_NO_SPARE;
	return SEP_GL_OK;
}

/*
 * The extra check for a store that Linux will write to.  Without a USER
 * record the first client write would make sepOS create one, and Linux must
 * not be the system that creates a record iOS has not made.
 */
static enum sep_gl_fault sep_gl_check_rw(const struct sep_gl_hdr *table,
					 u32 slots)
{
	return sep_gl_find(table, slots, SEP_GL_TYPE_USER_XART, NULL) < 0 ?
	       SEP_GL_NO_USER_RECORD : SEP_GL_OK;
}

/*
 * iOS's slot for a record write: the first free slot for an id that exists,
 * the second for a new id; -1 if there is none.  Free means type 0, nothing
 * else.
 */
static int sep_gl_pick_slot(const struct sep_gl_hdr *table, u32 slots,
			    bool id_exists)
{
	u32 i, skip = id_exists ? 0 : 1;

	for (i = 0; i < slots; i++) {
		if (table[i].type != SEP_GL_TYPE_FREE)
			continue;
		if (!skip)
			return (int)i;
		skip--;
	}
	return -1;
}

/*
 * Fill a SEP_GL_SLOT_SIZE-byte slot image: all zero, then the header (byte 0
 * stays 0) and the payload.  @size is 1..SEP_GL_MAX_PAYLOAD and a NULL @uuid
 * is the all-zero one.  @hdr gets the header as the table will hold it.
 */
static void sep_gl_build_slot(u8 *slot, u8 type, const u8 *uuid,
			      const u8 *payload, u32 size, u64 generation,
			      struct sep_gl_hdr *hdr)
{
	memset(slot, 0, SEP_GL_SLOT_SIZE);
	memset(hdr, 0, sizeof(*hdr));
	hdr->type = type;
	if (uuid)
		memcpy(hdr->uuid, uuid, SEP_GL_UUID_LEN);
	hdr->size = size;
	hdr->crc = sep_gl_crc32(payload, size);
	hdr->generation = generation;
	sep_gl_pack(slot, hdr);
	memcpy(slot + SEP_GL_HDR_LEN, payload, size);
}

/* <<< SEP_GL_CORE_END */

/* A gigalocker file of this size would hold 1820 records; iOS makes 6 MiB. */
#define SEP_GL_MAX_BYTES	SZ_64M
static_assert(SEP_GL_MAX_MAIN_PAYLOAD == SEP_XART_MAX_PAYLOAD);

/* How this boot uses the iOS gigalocker; chosen once by xart-gl. */
enum sep_gl_mode {
	SEP_GL_OFF,
	SEP_GL_RO,
	SEP_GL_RW,
};

/* The whole 8-bit endpoint namespace; 0xfd..0xff are transport endpoints. */
#define SEP_EP_COUNT		256
#define SEP_EP_DISCOVERY	0xfd
#define SEP_EP_CLIENT_MAX	0xfc

/* Endpoint 0xfd (AppleSEPDiscovery): param = endpoint ID. */
#define SEP_DISC_NAME		0x00	/* data = 4CC, 0x636e746c = 'cntl' */
#define SEP_DISC_OOL		0x01	/* data bytes LSB first: in min/max, out min/max */

/* OOL ranges are counted in 4 KiB SEP pages. "in" is AP->SEP (send). */
#define SEP_OOL_PAGE		0x1000

/* Control-endpoint opcodes that publish an endpoint OOL buffer. */
#define SEP_OP_SET_SEND_ADDR	0x02
#define SEP_OP_SET_RECV_ADDR	0x03
#define SEP_OP_SET_SEND_SIZE	0x04
#define SEP_OP_SET_RECV_SIZE	0x05

/*
 * ---------------------------------------------------------------------------
 * AppleSEPGenericTransfer: the host-testable core.
 *
 * The frame, the state machine, its validation codes and the transfer
 * contract follow AppleSEPGenericTransfer in the iOS 16.7.10 kernelcache for
 * this device, from reverse engineering. Everything between the two markers
 * below is plain C: no MMIO, no locks, no allocation, no sleeping and no
 * kernel helpers (the little-endian accessors are local for that reason), so
 * the block can be lifted out of this file and tested on a host against the
 * code that ships instead of a model of it. Keep it free of kernel APIs.
 *
 * Besides the state machine the block holds two things the driver glue must not
 * re-implement: sep_gt_is_protocol_error(), the single classification that
 * decides what has to be quarantined, and sep_xfer_parse(), the strict parser
 * for the debugfs 'xfer' line.
 * ---------------------------------------------------------------------------
 */
/* >>> SEP_GT_CORE_BEGIN (host-testable block) */

/* Wire tags. 0xfc..0xff are the transport tags; everything else is a service
 * notification (tag = "request" in the kext log).
 */
#define SEP_GT_TAG_FIRST	0xfc	/* AP: opener.  SEP: first reply chunk */
#define SEP_GT_TAG_CONT		0xfd	/* continuation chunk, both directions */
#define SEP_GT_TAG_CREDIT	0xfe	/* SEP: send the next chunk.  seq 0 */
#define SEP_GT_TAG_ERR		0xff	/* SEP: error, status word in recv+0x10 */

/* The seven-u32 little-endian header every OOL buffer starts with. */
#define SEP_GT_VERSION		1
#define SEP_GT_HDR_LEN		0x1c
#define SEP_GT_VERSION_OFF	0x00	/* 1; anything else is rejected */
#define SEP_GT_TOTAL_OFF	0x04	/* payload bytes of the whole message */
#define SEP_GT_OFFSET_OFF	0x08	/* this chunk's offset in the message */
#define SEP_GT_FLAGS_OFF	0x0c	/* request 0; reply allocation selector */
#define SEP_GT_RESERVED_OFF	0x10	/* request 0; tag 0xff reply: status */
#define SEP_GT_COMMAND_OFF	0x14	/* SEP opcode, echoed in the reply */
#define SEP_GT_CHUNK_OFF	0x18	/* payload bytes in this buffer */
#define SEP_GT_PAYLOAD_OFF	SEP_GT_HDR_LEN

/* A reply with either allocation bit set cannot be honoured: both allocators
 * are stubs returning 0xe00002c7 in this build.
 */
#define SEP_GT_FLAGS_ALLOC	0x6

/*
 * Bounds. 19,668 request bytes and 16,379 reply bytes are proven on the wire;
 * the request cap XNU uses is unknown, so 64 KiB is a self-imposed ceiling.
 * Chunks are bounded in both directions, and one absolute deadline covers a
 * whole transaction: XNU restarts its 10 s clock at every wait, which is
 * exactly what we do not copy.
 */
#define SEP_GT_MAX_TOTAL	0x10000
/*
 * A request may be longer than a reply: a catacomb of five fingers that iOS
 * saved is a load of about 95 KiB.  Eight chunks of the 16 KiB buffer carry
 * a little less than this; requests above 19,668 bytes are unproven.
 */
#define SEP_GT_MAX_REQUEST	0x20000
/*
 * A reply to a caller that brought the room for it: the same catacomb, saved.
 * The caller's capacity is the bound that counts; replies above 64 KiB are
 * unproven.
 */
#define SEP_GT_MAX_REPLY	0x20000
#define SEP_GT_MAX_CHUNKS	8
#define SEP_GT_TIMEOUT_MS	10000
#define SEP_GT_QUIET_MS		100	/* quarantine after a timeout/-EPROTO */

/* gt+0x30 in XNU: 0 idle, 2 AP owns the wire, 1 a reply is arriving. */
enum sep_gt_state {
	SEP_GT_IDLE = 0,
	SEP_GT_RECV = 1,
	SEP_GT_SEND = 2,
};

/* Who owns one received word. Pure, so the routing split is testable:
 * a non-GT tag can never satisfy a transaction, and an ARTS reply (tag 1 on
 * the 'arts' endpoint) can never be filed as SBIO async traffic.
 */
enum sep_gt_rx_kind {
	SEP_GT_RX_OTHER = 0,	/* not ours at all */
	SEP_GT_RX_CHUNK,	/* 0xfc/0xfd for the active transaction */
	SEP_GT_RX_CREDIT,	/* 0xfe for the active transaction */
	SEP_GT_RX_ERROR,	/* 0xff for the active transaction */
	SEP_GT_RX_STALE,	/* a GT tag with no transaction to satisfy */
	SEP_GT_RX_NOTIFY,	/* non-GT tag on the selected async endpoint */
};

/* The header, unpacked. */
struct sep_gt_hdr {
	u32 version;
	u32 total;
	u32 offset;
	u32 flags;
	u32 reserved;
	u32 command;
	u32 chunk;
};

/* One GT word as it went over the wire, kept for the debugfs readback. */
struct sep_gt_word {
	u16 seq;
	u32 offset;
	u32 len;
	u8 tag;
};

/*
 * One transaction. Lives in struct sep_a9 (there is one mailbox), so detaching
 * it never frees anything and RX can be written without a lifetime rule.
 */
struct sep_gt_xact {
	const u8 *in;		/* request payload, caller's, read only */
	u8 *out;		/* reply payload, caller's */
	size_t out_cap;
	u32 in_total;
	u32 in_done;
	u32 out_total;
	u32 out_done;
	u32 cmd;
	u32 status;		/* tag 0xff status, raw and uninterpreted */
	u16 seq;		/* sequence of the next request chunk */
	u16 recv_seq;		/* last accepted reply sequence */
	u8 state;
	bool credit;		/* a 0xfe credit waits to be used */
	bool want_more;		/* reply incomplete: a 0xfe must go out */
	bool done;
	int err;		/* local protocol/size error, sticky */
	u32 n_sent;
	u32 n_recv;
	u32 credits;		/* 0xfe words accepted */
	u32 ignored;		/* GT words dropped without any effect */
	u32 violations;		/* rejected reply headers */
	struct sep_gt_hdr last;	/* last header seen, either direction */
	u32 last_msg_data;	/* bits 32..63 of the last GT word */
	u8 last_tag;
	u16 last_seq;
	struct sep_gt_word sent[SEP_GT_MAX_CHUNKS];
	struct sep_gt_word recv[SEP_GT_MAX_CHUNKS];
};

static u32 sep_gt_le32(const u8 *p)
{
	return (u32)p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 |
	       (u32)p[3] << 24;
}

static void sep_gt_le32_put(u8 *p, u32 v)
{
	p[0] = (u8)v;
	p[1] = (u8)(v >> 8);
	p[2] = (u8)(v >> 16);
	p[3] = (u8)(v >> 24);
}

static void sep_gt_hdr_pack(u8 *buf, const struct sep_gt_hdr *h)
{
	sep_gt_le32_put(buf + SEP_GT_VERSION_OFF, h->version);
	sep_gt_le32_put(buf + SEP_GT_TOTAL_OFF, h->total);
	sep_gt_le32_put(buf + SEP_GT_OFFSET_OFF, h->offset);
	sep_gt_le32_put(buf + SEP_GT_FLAGS_OFF, h->flags);
	sep_gt_le32_put(buf + SEP_GT_RESERVED_OFF, h->reserved);
	sep_gt_le32_put(buf + SEP_GT_COMMAND_OFF, h->command);
	sep_gt_le32_put(buf + SEP_GT_CHUNK_OFF, h->chunk);
}

static void sep_gt_hdr_unpack(const u8 *buf, struct sep_gt_hdr *h)
{
	h->version = sep_gt_le32(buf + SEP_GT_VERSION_OFF);
	h->total = sep_gt_le32(buf + SEP_GT_TOTAL_OFF);
	h->offset = sep_gt_le32(buf + SEP_GT_OFFSET_OFF);
	h->flags = sep_gt_le32(buf + SEP_GT_FLAGS_OFF);
	h->reserved = sep_gt_le32(buf + SEP_GT_RESERVED_OFF);
	h->command = sep_gt_le32(buf + SEP_GT_COMMAND_OFF);
	h->chunk = sep_gt_le32(buf + SEP_GT_CHUNK_OFF);
}

/*
 * The mailbox word of a GT chunk: endpoint in bits 0..7, tag in 8..15, the
 * whole 32-bit command in 16..47 and the chunk sequence in 48..63. The
 * endpoint byte is supplied by the provider in XNU, so a real endpoint there is
 * XNU-compatible.
 */
static u64 sep_gt_word(u8 ep, u8 tag, u32 cmd, u16 seq)
{
	return (u64)ep | (u64)tag << 8 | (u64)cmd << 16 | (u64)seq << 48;
}

/* The credit word: no payload, command echoed, sequence 0, never counted as a
 * chunk.
 */
static u64 sep_gt_credit_word(u8 ep, u32 cmd)
{
	return sep_gt_word(ep, SEP_GT_TAG_CREDIT, cmd, 0);
}

static u8 sep_gt_word_ep(u64 w)
{
	return (u8)w;
}

static u8 sep_gt_word_tag(u64 w)
{
	return (u8)(w >> 8);
}

static u32 sep_gt_word_cmd(u64 w)
{
	return (u32)(w >> 16);
}

static u16 sep_gt_word_seq(u64 w)
{
	return (u16)(w >> 48);
}

/* Payload capacity of a published OOL buffer: its own length minus 0x1c. Not
 * every endpoint is 0x4000 bytes, so this is the only correct source.
 */
static u32 sep_gt_cap(size_t ool_len)
{
	if (ool_len <= SEP_GT_HDR_LEN)
		return 0;
	return (u32)(ool_len - SEP_GT_HDR_LEN);
}

/* How much of the request still fits in one chunk. */
static u32 sep_gt_chunk_bytes(u32 total, u32 done, u32 cap)
{
	if (done >= total)
		return 0;
	return total - done < cap ? total - done : cap;
}

/*
 * Which handler owns this word? `async_ep` is the selected unsolicited-tag
 * endpoint (-1 when none is selected).
 */
static enum sep_gt_rx_kind sep_gt_classify(u64 msg, bool active, u8 xact_ep,
					   int async_ep)
{
	u8 ep = sep_gt_word_ep(msg);
	u8 tag = sep_gt_word_tag(msg);

	if (tag != SEP_GT_TAG_FIRST && tag != SEP_GT_TAG_CONT &&
	    tag != SEP_GT_TAG_CREDIT && tag != SEP_GT_TAG_ERR)
		return (int)ep == async_ep ? SEP_GT_RX_NOTIFY : SEP_GT_RX_OTHER;

	if (!active || ep != xact_ep)
		return SEP_GT_RX_STALE;

	if (tag == SEP_GT_TAG_CREDIT)
		return SEP_GT_RX_CREDIT;
	if (tag == SEP_GT_TAG_ERR)
		return SEP_GT_RX_ERROR;
	return SEP_GT_RX_CHUNK;
}

/*
 * May a transfer start at all? Separate from the driver so the quarantine rule
 * is testable: a refused start is what stops a late word from a
 * timed-out transaction being taken for a reply to the next one.
 */
static int sep_gt_gate(bool dead, bool active, bool fifo_empty,
		       s64 quiet_ms_left)
{
	if (dead)
		return -ENODEV;		/* poisoned for this boot */
	if (active)
		return -EBUSY;		/* one transaction per mailbox */
	if (!fifo_empty)
		return -EBUSY;		/* words still queued: they would race */
	if (quiet_ms_left > 0)
		return -EAGAIN;		/* quarantine window still open */
	return 0;
}

static int sep_gt_xact_init(struct sep_gt_xact *x, u32 cmd, u32 in_total,
			    const void *in, void *out, size_t out_cap)
{
	memset(x, 0, sizeof(*x));
	/*
	 * XNU rejects `(out != NULL) == (outlen == NULL)` with 0xe00002c2 before
	 * it sends anything. Both halves of the pair have to agree: a buffer with
	 * no capacity is as useless as a body with nowhere to go, and a command
	 * whose reply turns out to have bytes may not be started without one.
	 */
	if ((out == NULL) != (out_cap == 0)) {
		x->err = -EINVAL;
		return -EINVAL;
	}
	x->cmd = cmd;
	x->in = in;
	x->in_total = in_total;
	x->out = out;
	x->out_cap = out_cap;
	x->state = SEP_GT_SEND;
	return 0;
}

/*
 * Stage the next request chunk (header + payload) into the endpoint's send OOL
 * buffer and advance the per-transfer state. Returns the number of buffer bytes
 * to clean before the doorbell word, or 0 when nothing is left to send.
 *
 * The sequence is per transfer and counts chunks only: 0 for the 0xfc opener,
 * 1 for the first 0xfd, and the 0xfe credit never consumes a number. A
 * zero-length request still sends exactly one 0xfc word with chunk = 0.
 *
 * Being asked for a chunk in a state that cannot send one is the core's own
 * error (`-EPROTO`), so a credit that arrives together with a reply opener
 * fails closed here instead of pushing a 0xfd the SEP is not waiting for. It
 * still returns 0 bytes, so the caller must check `x->err`.
 */
static u32 sep_gt_xact_stage(struct sep_gt_xact *x, u8 *ool, size_t ool_len,
			     u8 *tag, u16 *seq)
{
	struct sep_gt_hdr h;
	u32 cap = sep_gt_cap(ool_len);
	u32 chunk;

	if (x->err)
		return 0;
	if (x->state != SEP_GT_SEND) {
		x->err = -EPROTO;	/* no request chunk belongs on the wire */
		return 0;
	}
	if (x->n_sent && x->in_done >= x->in_total)
		return 0;		/* nothing left; not an error */
	if (x->n_sent >= SEP_GT_MAX_CHUNKS) {
		x->err = -EMSGSIZE;
		return 0;
	}

	chunk = sep_gt_chunk_bytes(x->in_total, x->in_done, cap);
	if (!chunk && x->in_done < x->in_total) {
		x->err = -EMSGSIZE;	/* no room for a payload byte */
		return 0;
	}

	memset(&h, 0, sizeof(h));
	h.version = SEP_GT_VERSION;
	h.total = x->in_total;
	h.offset = x->in_done;
	h.command = x->cmd;
	h.chunk = chunk;
	sep_gt_hdr_pack(ool, &h);
	if (chunk)
		memcpy(ool + SEP_GT_HDR_LEN, x->in + x->in_done, chunk);

	*tag = x->n_sent ? SEP_GT_TAG_CONT : SEP_GT_TAG_FIRST;
	*seq = x->seq++;
	x->sent[x->n_sent].tag = *tag;
	x->sent[x->n_sent].seq = *seq;
	x->sent[x->n_sent].offset = h.offset;
	x->sent[x->n_sent].len = chunk;
	x->n_sent++;
	x->in_done += chunk;
	x->last = h;
	x->last_tag = *tag;
	x->last_seq = *seq;
	x->last_msg_data = (u32)(x->cmd >> 16) | (u32)*seq << 16;
	return SEP_GT_HDR_LEN + chunk;
}

/*
 * Any word after the transaction ended: counted, dropped, no state changed.
 * `status`/`done` are written by the RX side under the driver lock, so this is
 * also the "is it too late to touch x" test below.
 */
static bool sep_gt_xact_closed(const struct sep_gt_xact *x)
{
	if (x->status || x->done)
		return true;
	return false;
}

static int sep_gt_fail(struct sep_gt_xact *x, int err)
{
	x->err = err;
	x->violations++;
	return err;
}

/*
 * A credit only means something while the AP still owns the wire and has bytes
 * left to send. XNU's handleChunk turns 0xfe into buildSendChunk, which only
 * works in state 2; anywhere else it fails 0x102 and aborts the transfer.
 * So a credit in RECV, a credit after the request is complete, a
 * credit after the transaction ended, and a second credit that arrives before
 * the waiter consumed the first are all protocol errors here, not something to
 * count and drop: the SEP is out of step and the next word cannot be trusted.
 */
static int sep_gt_xact_rx_credit(struct sep_gt_xact *x)
{
	if (x->err)
		return x->err;
	if (sep_gt_xact_closed(x) || x->state != SEP_GT_SEND ||
	    x->in_done >= x->in_total || x->credit)
		return sep_gt_fail(x, -EPROTO);

	x->credits++;
	x->credit = true;
	return 0;
}

/*
 * Parse one reply chunk out of the receive OOL buffer and append its payload to
 * the caller's buffer. Every rule XNU applies to a reply chunk is checked
 * here, and nothing is copied before all of them pass. The payload is copied before the caller's
 * 0xfe goes out, which is the only way it survives: the SEP rewrites the buffer
 * from offset 0 on the next chunk.
 *
 * Two rules are ours, not XNU's, and both fail closed:
 *
 *  - the reply tag and sequence progression: the first reply must be 0xfc with
 *    sequence 0, and every continuation 0xfd with a strictly greater sequence
 *    (0x6c is the trace: fc seq 0, then fd seq 1). None of XNU's three reply
 *    parsers looks at the sequence, so this is defensive: it catches a
 *    duplicated or reordered continuation, and it tolerates gaps so that a
 *    sepOS with a different numbering is not refused over the exact step. The
 *    observed wire agrees with it; if a real reply is refused here, relax this
 *    check from the log, not pre-emptively.
 *  - a reply tag outside 0xfc/0xfd never reaches this function in the driver
 *    (sep_gt_classify() splits the tags), but the core rejects it too, so the
 *    host tests and any future caller get the same answer.
 */
static int sep_gt_xact_rx_chunk(struct sep_gt_xact *x, const u8 *ool,
				size_t ool_len, u8 tag, u16 seq)
{
	struct sep_gt_hdr h;
	u32 cap = sep_gt_cap(ool_len);

	if (x->err)
		return x->err;
	if (sep_gt_xact_closed(x)) {
		x->ignored++;
		return 0;
	}
	if (tag != SEP_GT_TAG_FIRST && tag != SEP_GT_TAG_CONT)
		return sep_gt_fail(x, -EPROTO);
	if (ool_len < SEP_GT_HDR_LEN)
		return sep_gt_fail(x, -EMSGSIZE);

	memset(&h, 0, sizeof(h));
	sep_gt_hdr_unpack(ool, &h);
	x->last = h;
	x->last_tag = tag;
	x->last_seq = seq;

	if (h.version != SEP_GT_VERSION)
		return sep_gt_fail(x, -EPROTO);
	if (h.flags & SEP_GT_FLAGS_ALLOC)
		return sep_gt_fail(x, -EPROTO);
	if (h.total > SEP_GT_MAX_REPLY)
		return sep_gt_fail(x, -EMSGSIZE);
	if (h.chunk > h.total)
		return sep_gt_fail(x, -EPROTO);
	if (h.chunk > cap)
		return sep_gt_fail(x, -EMSGSIZE);
	/* +0x10 is the status field only in a tag 0xff envelope; a chunk reply
	 * that puts anything there is not a chunk reply we understand.
	 */
	if (h.reserved)
		return sep_gt_fail(x, -EPROTO);
	/* A body with nowhere to go. XNU asserts on this after the fact
	 * (`out == NULL && gt->outlen`); we refuse the frame before the copy and
	 * before any state says "complete".
	 */
	if (h.chunk && !x->out)
		return sep_gt_fail(x, -ENOBUFS);

	if (tag == SEP_GT_TAG_FIRST) {
		if (x->state != SEP_GT_SEND)
			return sep_gt_fail(x, -EPROTO);	/* duplicate opener */
		if (seq)
			return sep_gt_fail(x, -EPROTO);	/* fc is sequence 0 */
		if (h.offset)
			return sep_gt_fail(x, -EPROTO);
		if (h.command != x->cmd)
			return sep_gt_fail(x, -EPROTO);
		if (h.total > x->out_cap)
			return sep_gt_fail(x, -EMSGSIZE);
		x->out_total = h.total;
		x->state = SEP_GT_RECV;
	} else {
		if (x->state != SEP_GT_RECV)
			return sep_gt_fail(x, -EPROTO);	/* no opener yet */
		if (seq <= x->recv_seq)
			return sep_gt_fail(x, -EPROTO);	/* duplicate or reordered */
		if (h.offset != x->out_done)
			return sep_gt_fail(x, -EPROTO);
		if (h.command != x->cmd)
			return sep_gt_fail(x, -EPROTO);
		if (h.total != x->out_total)
			return sep_gt_fail(x, -EPROTO);
	}
	if (x->out_done > x->out_total)	/* cannot happen; keep the maths safe */
		return sep_gt_fail(x, -EPROTO);
	if (h.chunk > x->out_total - x->out_done)
		return sep_gt_fail(x, -EPROTO);	/* progress + chunk > total */
	if (x->n_recv >= SEP_GT_MAX_CHUNKS)
		return sep_gt_fail(x, -EPROTO);	/* chunk-count ceiling */

	if (h.chunk)
		memcpy(x->out + x->out_done, ool + SEP_GT_HDR_LEN, h.chunk);
	x->recv[x->n_recv].tag = tag;
	x->recv[x->n_recv].seq = seq;
	x->recv[x->n_recv].offset = h.offset;
	x->recv[x->n_recv].len = h.chunk;
	x->n_recv++;
	x->out_done += h.chunk;
	x->want_more = x->out_done < x->out_total;
	x->done = !x->want_more;
	x->recv_seq = seq;		/* the last accepted reply sequence */
	return 0;
}

/*
 * Parse a tag 0xff error envelope: the 32-bit status sits at +0x10, which is
 * the header's reserved field, and the command is not echoed. The
 * value is reported raw — 0x101 has no symbolic meaning in the kernelcache and
 * is never special-cased. Status 0 is XNU's "treat as complete".
 */
static int sep_gt_xact_rx_error(struct sep_gt_xact *x, const u8 *ool,
				size_t ool_len, u16 seq)
{
	struct sep_gt_hdr h;

	if (x->err)
		return x->err;
	if (sep_gt_xact_closed(x)) {
		x->ignored++;
		return 0;
	}
	if (ool_len < SEP_GT_HDR_LEN)
		return sep_gt_fail(x, -EMSGSIZE);

	memset(&h, 0, sizeof(h));
	sep_gt_hdr_unpack(ool, &h);
	x->last = h;
	x->last_tag = SEP_GT_TAG_ERR;
	x->last_seq = seq;
	x->status = h.reserved;
	if (x->n_recv < SEP_GT_MAX_CHUNKS) {
		x->recv[x->n_recv].tag = SEP_GT_TAG_ERR;
		x->recv[x->n_recv].seq = seq;
		x->recv[x->n_recv].offset = h.offset;
		x->recv[x->n_recv].len = 0;
	}
	x->n_recv++;
	if (!x->status) {
		x->want_more = false;
		x->done = true;
	}
	return 0;
}

/*
 * Does this failure mean "the SEP and this driver no longer agree about the
 * wire", i.e. does the next transaction have to wait for the quarantine?
 *
 * Every way a received frame can be rejected lands here (-EPROTO for a shape or
 * state violation, -EMSGSIZE for an impossible size, -ENODEV for a missing
 * receive buffer, -ENOBUFS for a body with nowhere to go), so the driver's
 * quarantine decision is one classification instead of a list of errnos that
 * silently misses the next one. -ETIMEDOUT has its own accounting, -EIO is the
 * AP->SEP transport (a local store failure, not a received frame) and -EINVAL
 * is a caller mistake before anything was sent; none of them mean a desynced
 * peer.
 */
static bool sep_gt_is_protocol_error(int err)
{
	switch (err) {
	case -EPROTO:
	case -EMSGSIZE:
	case -ENODEV:
	case -ENOBUFS:
		return true;
	default:
		return false;
	}
}

/* <<< SEP_GT_CORE_END */

#define SEP_CMD_SBIO_INIT	0x73

/* AppleSEPARTStorageService on the advertised 'arts' endpoint. */
#define SEP_NAME_ARTS		0x61727473	/* 'arts', big-endian 4CC */
#define SEP_NAME_ARTR		0x61727472	/* 'artr', big-endian 4CC */
#define SEP_NAME_SKS		0x736b7320	/* 'sks ', big-endian 4CC */
#define SEP_NAME_XARM		0x7861726d	/* 'xarm', big-endian 4CC */
#define SEP_NAME_XARS		0x78617273	/* 'xars', big-endian 4CC */
#define SEP_NAME_SBIO		0x7362696f	/* 'sbio', big-endian 4CC */
#define SEP_ARTS_OOL_SIZE	0x4000		/* j71t advertises 4 pages */
#define SEP_ARTS_TAG		0x01		/* first XNU tag-pool entry + 1 */
#define SEP_ARTS_OP_MANIFEST	0x06		/* Opcode::MANIFEST (3) << 1 */
#define SEP_ARTS_OP_REPLY	0x07		/* request opcode | 1 */
#define SEP_ARTS_OP_SAVE	0x14		/* SEP asks the AP to persist a new ART */
#define SEP_ARTS_OP_SAVE_REPLY	0x15		/* SAVE request | reply bit */
#define SEP_ARTS_TAG_LOAD	0x02		/* second XNU tag-pool entry + 1 */
#define SEP_ARTS_OP_LOAD	0x02		/* Opcode::ART_LOAD (1) << 1 */
#define SEP_ARTS_OP_LOAD_REPLY	0x03		/* request opcode | 1 */
#define SEP_ARTS_TIMEOUT_MS	10000
#define SEP_ARTS_SAVE_TIMEOUT_MS 30000
#define SEP_ARTS_DER_MIN	10
#define SEP_ARTS_SAVE_SLOTS	4

/* >>> SEP_ARTS_CORE_BEGIN
 * Keep the unsolicited SAVE classifier and DER boundary parser host-testable.
 * Neither helper acknowledges a request or interprets the ART contents.
 */
static bool sep_arts_is_save_request(u64 msg, u8 arts_ep)
{
	return SEP_MSG_GET_EP(msg) == arts_ep &&
	       SEP_MSG_GET_OP(msg) == SEP_ARTS_OP_SAVE;
}

/*
 * The only SAVE replies Linux may construct, exactly as iOS builds them
 * (request word, reply bit set, param in byte 3, ep/tag/data echoed): param 0
 * after userspace durably stored the ART, else param 1 ("not persisted").
 */
static u64 sep_arts_save_reply_word(u64 request, bool saved)
{
	u64 reply = (request & 0xffffffff0000ffffULL) |
		    SEP_MSG_OP(SEP_ARTS_OP_SAVE_REPLY);
	return saved ? reply : reply | SEP_MSG_PARAM(1);
}

static int sep_arts_der_length(const u8 *der, size_t capacity, size_t *length)
{
	size_t content = 0, header, i, octets;
	u8 first;

	*length = 0;
	if (capacity < 2)
		return -EMSGSIZE;
	if (der[0] != 0x30)
		return -EPROTO;

	first = der[1];
	if (!(first & 0x80)) {
		header = 2;
		content = first;
	} else {
		octets = first & 0x7f;
		if (!octets || octets > 2)
			return -EPROTO;
		if (capacity < 2 + octets)
			return -EMSGSIZE;
		if ((octets == 1 && der[2] < 0x80) ||
		    (octets == 2 && !der[2]))
			return -EPROTO;
		header = 2 + octets;
		for (i = 0; i < octets; i++)
			content = (content << 8) | der[2 + i];
	}
	if (content > capacity - header)
		return -EMSGSIZE;
	*length = header + content;
	return 0;
}

/* Match SEP_BOOT_PAGE so every positively acknowledged ART can be staged on reboot. */
#define SEP_ARTS_DER_MAX	4096U

struct sep_arts_save_record {
	size_t raw_len;
	size_t der_len;
	u64 request;
	u32 generation;
	bool valid;
	bool exported;
};

struct sep_arts_save_state {
	u8 *art;
	struct sep_arts_save_record record[SEP_ARTS_SAVE_SLOTS];
	u32 count;
	u32 stored;
	u32 faults;
	bool pending;
	bool overflow;
	bool reply_attempted;
	bool replied;
	bool aborted;
	int reply_ret;
};

/*
 * Capture one legacy ART SAVE payload without replying.
 *
 * Only one unanswered SAVE may be active at a time: an overlapping SAVE while
 * a prior request still awaits disposition fails closed (sets overflow without
 * overwriting the unanswered state or dropping its disposition). Once an abort
 * is recorded, it is terminal for the boot and never cleared by later SAVEs.
 * Once a prior SAVE was cleanly answered (saved or rejected, not aborted), the
 * next SAVE recycles the buffer slots so long-running boots do not overflow.
 */
static int sep_arts_save_capture(struct sep_arts_save_state *state, u64 request,
				 const u8 *recv, size_t recv_len,
				 size_t art_capacity)
{
	struct sep_arts_save_record *record;
	size_t length = 0;
	int ret;

	if (state->aborted) {
		state->faults++;
		return -ECANCELED;
	}
	if (state->overflow) {
		state->faults++;
		return -EOVERFLOW;
	}
	if (state->pending && !state->replied) {
		state->faults++;
		state->overflow = true;
		return -EBUSY;
	}
	if (state->replied)
		state->stored = 0;

	state->count++;
	state->pending = true;
	state->replied = false;
	state->reply_attempted = false;
	if (state->stored >= SEP_ARTS_SAVE_SLOTS) {
		state->faults++;
		state->overflow = true;
		return -ENOSPC;
	}
	record = &state->record[state->stored++];
	*record = (struct sep_arts_save_record){
		.request = request,
		.generation = state->count,
	};

	if (!recv || !state->art || recv_len != SEP_ARTS_OOL_SIZE ||
	    art_capacity < SEP_ARTS_SAVE_SLOTS * SEP_ARTS_OOL_SIZE) {
		ret = -EMSGSIZE;
		goto fault;
	}
	memcpy(state->art + (state->stored - 1) * SEP_ARTS_OOL_SIZE,
	       recv, recv_len);
	record->raw_len = recv_len;
	ret = sep_arts_der_length(
		state->art + (state->stored - 1) * SEP_ARTS_OOL_SIZE,
		record->raw_len, &length);
	if (ret)
		goto fault;
	if (length < SEP_ARTS_DER_MIN || length > SEP_ARTS_DER_MAX) {
		ret = -EBADMSG;
		goto fault;
	}

	record->der_len = length;
	record->valid = true;
	return 0;

fault:
	state->faults++;
	return ret;
}

static bool sep_arts_save_mark_exported(struct sep_arts_save_state *state,
					 u32 export_gen, size_t position)
{
	u32 i;

	if (!state->stored || state->overflow || state->aborted || !export_gen ||
	    export_gen != state->count ||
	    position != state->stored * SEP_ARTS_OOL_SIZE)
		return false;
	for (i = 0; i < state->stored; i++) {
		if (state->record[i].raw_len != SEP_ARTS_OOL_SIZE)
			return false;
	}
	for (i = 0; i < state->stored; i++)
		state->record[i].exported = true;
	return true;
}

/* saved: the request generation durably persisted by userspace, 0 to reject. */
static int sep_arts_save_prepare_reply(struct sep_arts_save_state *state,
				       u32 saved, u64 *reply)
{
	struct sep_arts_save_record *record;

	*reply = 0;
	if (state->aborted)
		return -ECANCELED;
	if (!state->pending)
		return -ENODATA;
	if (state->overflow || state->stored != 1)
		return -EOVERFLOW;
	record = &state->record[0];
	if (!record->raw_len || !record->exported)
		return -EPERM;
	/* A newer request arrived: what was stored is not its ART. */
	if (saved && (saved != state->count || record->generation != saved))
		return -ESTALE;
	if (saved && (!record->valid || record->der_len < SEP_ARTS_DER_MIN ||
		      record->der_len > SEP_ARTS_DER_MAX))
		return -EBADMSG;
	if (state->reply_attempted || state->replied)
		return -EALREADY;

	*reply = sep_arts_save_reply_word(record->request, saved);
	return 0;
}

static void sep_arts_save_mark_reply_sent(struct sep_arts_save_state *state,
					  bool saved)
{
	/* Durable storage has the newest ART now: the retained copy is obsolete. */
	if (saved)
		state->stored = 0;
	state->reply_attempted = true;
	state->replied = true;
}

/*
 * Terminal local disposition for a pending SAVE that cannot receive a reply.
 * expected_gen == 0 is an explicit operator abort; nonzero binds a timeout
 * abort to the exact generation that expired. Abort sends nothing, keeps the
 * captured bytes, closes the traffic gate for the rest of the boot and fails
 * paused waiters with -ECANCELED.
 */
static int sep_arts_save_abort(struct sep_arts_save_state *state,
			       u32 expected_gen)
{
	if (state->aborted)
		return -EALREADY;
	if (!state->pending)
		return -ENODATA;
	if (expected_gen && state->count != expected_gen)
		return -ESTALE;
	if (state->replied)
		return -EALREADY;
	state->aborted = true;
	state->reply_attempted = true;
	state->replied = true;
	return 0;
}

static bool sep_arts_save_blocks_timeout(const struct sep_arts_save_state *state)
{
	return state->pending && !state->replied;
}

/*
 * An unanswered SAVE holds every endpoint: the SEP waits for its reply before
 * any later request. The operator's reject reply releases that wait, so the
 * gate opens once replied is set without an abort. An abort deliberately
 * answers nothing and keeps the gate.
 */
static bool sep_arts_save_gates_traffic(const struct sep_arts_save_state *state)
{
	return READ_ONCE(state->pending) &&
	       !(READ_ONCE(state->replied) && !READ_ONCE(state->aborted));
}

/* <<< SEP_ARTS_CORE_END */

enum sep_arts_result {
	SEP_ARTS_NEVER,
	SEP_ARTS_WAITING,
	SEP_ARTS_REPLY,
	SEP_ARTS_TIMEOUT,
};

struct sep_ep {
	/* advertisement */
	u32 name;
	u8 in_min, in_max, out_min, out_max;	/* 4 KiB pages */
	bool has_name;
	bool has_ool;
	bool conflict;		/* a later mailbox advertisement disagreed */

	/* OOL buffers, kept until the driver goes away once published */
	bool published;
	bool recv_posted;	/* receive OOL address posted to SEP; RX may read recv */
	bool publish_broken;	/* partial or unconfirmed publish; never reused */
	void *send;
	void *recv;
	phys_addr_t send_pa;
	phys_addr_t recv_pa;
	size_t send_len;
	size_t recv_len;
};

/* One unsolicited non-transport word and its host-side arrival context. */
struct sep_notify {
	u64 msg;
	ktime_t at;
	u64 seq;
	u32 data;		/* bits 32..63, the whole info/data field */
	u16 len;		/* bits 16..31, the 16-bit value/length field */
	u8 ep;
	u8 tag;
	bool before_init;
	bool init_pending;
	bool ready;
};

/* PMGR word and, only while it says on and out of reset, SEP core registers */
struct sep_core_snap {
	bool taken;
	int pmgr_ret;
	u32 pmgr;
	bool valid;			/* reg[] was read */
	u32 reg[SEP_CORE_NREGS];
};

#define SEP_BOOT_RX_LIMIT 4096
#define SEP_BOOT_MAX_FW SZ_16M
#define SEP_BOOT_PAGE SZ_4K /* sep_xnu_cmd: no "aarch64" in the ADT SEP node: 4 KiB pages */
#define SEP_BOOT_NULL 0x6e756c6c /* sep_xnu_cmd: empty root channel table */
#define SEP_BOOT_FAULT GENMASK(19, 18) /* sep_stat_cmd: RX under/overflow */

struct sep_boot {
	u32 count;
	DECLARE_BITMAP(seen, 256);	/* sep_handle_msg_from_seprom */
	u32 data[256];
	bool booted, discovered;
};

struct sep_a9 {
	const struct sep_soc_data *soc;
	struct sep_boot *boot;		/* synchronous cold path, under cfg_lock */
	int boot_result;		/* under lock */
	bool boot_ok;			/* under lock */
	bool arts_manifest_ok;		/* under lock */
	bool arts_loaded;		/* under lock */
	/* Optional anti-replay token (NVRAM com.apple.System.sep.art), sent before the image. */
	u8 art[SEP_BOOT_PAGE];
	size_t art_size;
	struct device *dev;
	void __iomem *base;
	void __iomem *mbox;
	void __iomem *tz_regs;
	void __iomem *fuse_regs;

	struct mutex lock;		/* receive side: log, endpoint table */
	struct mutex tx_lock;		/* AP->SEP FIFO */
	struct mutex cfg_lock;		/* debugfs configuration and transfers */
	u64 log[SEP_LOG_ENTRIES];
	unsigned int log_head;
	unsigned int log_count;
	unsigned long last_rx;		/* jiffies */

	struct delayed_work poll;
	struct work_struct xart_work;
	unsigned int poll_us;
	bool running;

	/* Debug-only, per-boot xarm RAM responder.  No field is persistent. */
	bool xart_enabled;		/* routing state, under lock */
	bool xart_pending;		/* exactly one copied request, under lock */
	bool xart_stopped;		/* terminal protocol fault, under lock */
	bool xart_ran;			/* one-shot gate, writer holds cfg_lock + lock */
	bool xart_no_ios;		/* xart-no-ios override, one-way per boot */
	/*
	 * System sleep, under lock: from PM_SUSPEND_PREPARE to PM_POST_SUSPEND a
	 * request is kept and its worker is not queued, so that nothing reaches
	 * the store while the disk is stopped.
	 */
	bool xart_sleeping;
	bool xart_deferred;		/* a request came while sleeping */
	struct notifier_block pm_nb;
	/*
	 * The iOS gigalocker.  The mode is set once by
	 * SEP_A9_XART_SHARED_SELECT under cfg_lock and lock before the opt-in,
	 * and constant afterwards.
	 */
	enum sep_gl_mode gl_mode;
	struct file *gl_bdev;
	/*
	 * gl_io_lock covers all I/O on gl_bdev, the buffers and gl_table.  It
	 * is taken outside lock.  What status prints is also written under
	 * lock.
	 */
	struct mutex gl_io_lock;
	u8 *gl_slot_buf;		/* SEP_GL_SLOT_SIZE bytes, page aligned */
	u8 *gl_verify_buf;		/* the same, read-write mode only */
	u8 *gl_req_buf;			/* SEP_XART_MAX_PAYLOAD bytes, rw only */
	loff_t gl_start;		/* byte offset of slot 0 on gl_bdev */
	loff_t gl_end;			/* end of the last whole slot */
	u32 gl_slots;
	u32 gl_used;
	u64 gl_max_generation;
	struct sep_gl_hdr *gl_table;	/* every slot header as checked */
	/* A failed write ends writing for the boot; set once, never cleared. */
	bool gl_demoted;
	/*
	 * sepOS was told that a main record was not saved; set once, under
	 * lock.  See sep_gl_shared_check().
	 */
	bool gl_save_refused;
	bool gl_vwc, gl_fua;		/* what the device reported at accept */
	u8 gl_main_lost;		/* bit per ns: record unreadable after a failed write */
	const char *gl_fail;		/* the step the last failed write stopped at */
	int gl_fail_slot;
	u32 gl_refused_saves;		/* under lock */
	u32 gl_gets_served;		/* under lock */
	u32 gl_writes, gl_wipes, gl_deletes, gl_deletes_absent;
	u32 gl_write_errors, gl_flush_errors, gl_verify_errors;
	u32 gl_crc_refused;
	/* Length of the record a main GET was answered with, 0 for none. */
	u16 gl_served_len[SEP_XART_NS_COUNT];
	/* Never set: the responder is a boot-lifetime service next to SBIO and sks. */
	bool xart_exclusive;
	u8 xart_ep;			/* under lock */
	u8 xart_phase;			/* enum sep_xart_phase, under lock */
	u8 xart_flow_ns;		/* namespace selected by first GET */
	u64 xart_cap_query;		/* pre-arm exact query; never logged/printed */
	u32 xart_cap_matches;
	u32 xart_generation;		/* invalidates workers, under lock */
	u32 xart_pending_generation;	/* request's generation, under lock */
	u64 xart_request;		/* metadata only; never printed */
	u8 *xart_request_data;		/* SEP_XART_MAX_PAYLOAD bytes, devm */
	u8 *xart_record[SEP_XART_NS_COUNT]; /* volatile USER and SEP stores */
	/* Volatile UUID-keyed lockers (AppleSEPXART ops 5/6/7), under lock. */
	struct {
		bool used;
		u8 ns;
		u8 uuid[16];
		u16 len;
		u8 *data;
	} xart_locker[16];
	u32 xart_locker_ops;
	size_t xart_record_len[SEP_XART_NS_COUNT];
	bool xart_record_valid[SEP_XART_NS_COUNT];
	u32 xart_ok;
	u32 xart_faults;
	u32 xart_get_miss;
	u32 xart_save_user;
	u32 xart_save_sep;
	u32 xart_get_hit;
	u16 xart_saved_len;
	u16 xart_final_len;
	bool xart_final_verified;
	bool xart_cleanup_confirmed;

	struct sep_ep *eps;		/* SEP_EP_COUNT entries */

	/*
	 * The one mailbox-wide GenericTransfer transaction.
	 *
	 * Ownership, one rule for everything RX can see: sep->lock. gt_active and
	 * gt_ep are read by RX; gt_quiet_until is restarted by every stale GT word
	 * on the RX path and is the quarantine the next transfer's gate looks at;
	 * gt_ok/gt_stale/gt_tmo/gt_proto/gt_dead are counted and read under the
	 * same lock (status, xfer readback, gate). cfg_lock only serialises whole
	 * transactions, it does not protect any field on its own.
	 *
	 * `gt` itself is written by RX only while gt_active is set (RX holds
	 * sep->lock throughout), by the waiter under sep->lock when it consumes
	 * an event, and by the holder of cfg_lock before/after the active window.
	 * Nothing RX touches is ever reachable after the atomic detach in
	 * sep_gt_transfer().
	 */
	struct sep_gt_xact gt;
	struct completion gt_ev;
	bool gt_active;			/* under sep->lock */
	u8 gt_ep;			/* under sep->lock */
	unsigned long gt_quiet_until;	/* under sep->lock */
	u32 gt_ok;			/* under sep->lock */
	u32 gt_stale;			/* under sep->lock */
	u32 gt_tmo;			/* under sep->lock */
	u32 gt_proto;			/* under sep->lock */
	bool gt_dead;			/* under sep->lock */
	bool gt_stale_logged;		/* under sep->lock */

	int sbio_ep;			/* -1 = unset, under sep->lock */
	bool sbio_first_select;
	unsigned int sbio_init_attempts;
	bool sbio_ready;		/* 0x73 acknowledged on sbio_ep */

	/* passive capture of non-GT tags on sbio_ep, under sep->lock */
	struct sep_notify notify[SEP_NOTIFY_ENTRIES];
	unsigned int notify_head;
	unsigned int notify_count;
	unsigned int notify_dropped;
	u64 notify_total;
	u64 notify_seen[5];
	u64 notify_consumed[5];

	/* last debugfs xfer, for reading back */
	int last_ep;
	u8 last_cmd;
	int last_ret;
	u32 last_status;
	size_t last_out_len;
	u8 *last_out;			/* SEP_GT_MAX_TOTAL bytes, devm */

	/* Raw OOL exchange (SEP_A9_SKS_XFER), one request at a time, under cfg_lock. */
	struct completion raw_done;
	bool raw_waiting;
	bool raw_busy;			/* one SKS request at a time, under cfg_lock */
	int raw_ep;
	u8 raw_tag;
	u8 raw_seq;
	u64 raw_reply;

	/* One-shot AppleSEPARTStorage MANIFEST request, under cfg_lock. */
	struct completion arts_done;
	enum sep_arts_result arts_result;
	bool arts_ran;
	bool arts_waiting;
	int arts_ep;
	size_t arts_manifest_len;
	u8 arts_reply_tag;
	u8 arts_reply_op;
	u8 arts_reply_param;
	u32 arts_reply_data;
	u64 arts_reply_raw;
	int arts_ret;
	s64 arts_reply_us;
	ktime_t arts_t0;
	/* One-shot ART_LOAD staging the ART the ROM already received. Under cfg_lock. */
	struct completion arts_load_done;
	enum sep_arts_result arts_load_result;
	bool arts_load_ran;
	bool arts_load_waiting;
	u8 arts_load_reply_param;
	u64 arts_load_reply_raw;
	int arts_load_ret;
	s64 arts_load_reply_us;
	ktime_t arts_load_t0;
	/* Unsolicited legacy ART SAVE state (T7000). Never auto-acknowledged. */
	struct sep_arts_save_state arts_save;
	ktime_t arts_save_arrived;

	/* last wrapper activation (debugfs start), under cfg_lock */
	bool armed_once;
	u32 pwrstate;
	u32 wrap_before[SEP_WRAP_NREGS];
	u32 wrap_after[SEP_WRAP_NREGS];
	u32 outbox_read;		/* +0x4020 before the RMW */

	/* read-only snapshots: probe, then around the last arm (cfg_lock) */
	struct sep_core_snap probe_snap;
	struct sep_core_snap arm_snap;
	struct sep_core_snap arm_after_snap;

	/* last AP->SEP drain check, under cfg_lock */
	char drain_what[32];
	int drain_ret;
	u32 drain_sts_before;
	u32 drain_sts_after;
	s64 drain_us;

	struct dentry *dbg;
	u64 tx_count;
	u64 rx_count;
	u64 tx_busy;
	u64 dropped;
};

/* There is exactly one SEP on these A9 boards. */
static DECLARE_RWSEM(sep_ctrl_rwsem);
static DECLARE_WAIT_QUEUE_HEAD(sep_ctrl_wq);
static struct sep_a9 *sep_ctrl_sep;
static struct sep_a9 *sep_a9_instance;
static bool sep_a9_no_ios_flag;
static bool sep_a9_single_user_store;

static void sep_wrap_snapshot(struct sep_a9 *sep, u32 *v)
{
	const struct sep_regs *r = sep->soc->regs;

	v[0] = readl(sep->base + r->wrap_mask_set);
	v[1] = readl(sep->base + r->wrap_mask_clr);
	v[2] = r->mirror_set ? readl(sep->base + r->mirror_set) : 0;
	v[3] = r->mirror_clr ? readl(sep->base + r->mirror_clr) : 0;
	v[4] = readl(sep->base + r->inbox_ctl);
	v[5] = readl(sep->base + r->outbox_ctl);
}

static int sep_wrap_print(const struct sep_a9 *sep, char *buf, size_t size,
			  const u32 *v)
{
	const struct sep_regs *r = sep->soc->regs;

	if (!r->mirror_set)
		return scnprintf(buf, size,
				 "set%x=%08x clr%x=%08x snd%x=%08x rcv%x=%08x",
				 r->wrap_mask_set, v[0], r->wrap_mask_clr, v[1],
				 r->inbox_ctl, v[4], r->outbox_ctl, v[5]);
	return scnprintf(buf, size,
			 "set%x=%08x clr%x=%08x set%x=%08x clr%x=%08x snd%x=%08x rcv%x=%08x",
			 r->wrap_mask_set, v[0], r->wrap_mask_clr, v[1],
			 r->mirror_set, v[2], r->mirror_clr, v[3],
			 r->inbox_ctl, v[4], r->outbox_ctl, v[5]);
}

static int sep_core_print(const struct sep_a9 *sep, char *buf, size_t size,
			  const struct sep_core_snap *s)
{
	const struct sep_regs *r = sep->soc->regs;

	if (!s->taken)
		return scnprintf(buf, size, "not taken");
	if (s->pmgr_ret)
		return scnprintf(buf, size, "pmgr=read error %d, SEP not read",
				 s->pmgr_ret);
	if (!s->valid)
		return scnprintf(buf, size, "pmgr=%08x (not on), SEP not read",
				 s->pmgr);
	return scnprintf(buf, size,
			 "pmgr=%08x sep%x=%08x cpu%x=%08x sepb88=%08x snd%x=%08x rcv%x=%08x",
			 s->pmgr, r->core_regs[0], s->reg[0], r->core_regs[1],
			 s->reg[1], s->reg[2], r->core_regs[3], s->reg[3],
			 r->core_regs[4], s->reg[4]);
}

/* snd_sts/recv_sts: bit 17 empty, bit 16 full */
static const char *sep_fifo_state(u32 sts)
{
	if (sts & SEP_MBOX_STS_EMPTY)
		return "empty";
	return sts & SEP_MBOX_STS_FULL ? "full" : "not empty";
}

/*
 * Pop exactly one SEP->AP word. The caller must first observe recv_sts bit 17
 * clear. noinline keeps this primitive visible for the packaged-vmlinux
 * instruction audit: one 64-bit load from mbox + 0x38 and no access to +0x34.
 */
static noinline u64 sep_read_msg(struct sep_a9 *sep)
{
	return readq(sep->mbox + SEP_MBOX_RECV);
}

static void sep_log_push(struct sep_a9 *sep, u64 msg)
{
	unsigned int slot = (sep->log_head + sep->log_count) % SEP_LOG_ENTRIES;

	sep->log[slot] = msg;
	if (sep->log_count < SEP_LOG_ENTRIES)
		sep->log_count++;
	else
		sep->log_head = (sep->log_head + 1) % SEP_LOG_ENTRIES;

	sep->rx_count++;
	sep->last_rx = jiffies;
}

/* The 4CC is stored most significant byte first; decode only printable names. */
static bool sep_fourcc(u32 word, char name[5])
{
	int i;

	for (i = 0; i < 4; i++) {
		name[i] = (char)(word >> (24 - 8 * i));
		if (name[i] < 0x20 || name[i] > 0x7e)
			return false;
	}
	name[4] = '\0';
	return true;
}

static void sep_ool_word(u32 word, u8 *in_min, u8 *in_max, u8 *out_min,
			 u8 *out_max)
{
	*in_min = word & 0xff;
	*in_max = (word >> 8) & 0xff;
	*out_min = (word >> 16) & 0xff;
	*out_max = word >> 24;
}

static bool sep_ep_complete(const struct sep_ep *e)
{
	return e->has_name && e->has_ool;
}

/* Record one 0xfd message. Called with sep->lock held. */
static void sep_discovery_rx(struct sep_a9 *sep, u64 msg)
{
	u8 id = SEP_MSG_GET_PARAM(msg);
	u32 data = SEP_MSG_GET_DATA(msg);
	struct sep_ep *e = &sep->eps[id];
	u8 a, b, c, d;
	char name[5];

	switch (SEP_MSG_GET_OP(msg)) {
	case SEP_DISC_NAME:
		if (!sep_fourcc(data, name))
			strscpy(name, "????");
		if (e->has_name && e->name != data) {
			e->conflict = true;
			dev_warn(sep->dev, "ep %#04x: name %08x conflicts with %08x\n",
				 id, data, e->name);
			return;
		}
		e->name = data;
		e->has_name = true;
		dev_info(sep->dev, "ep %#04x: advertised '%s'\n", id, name);
		break;
	case SEP_DISC_OOL:
		sep_ool_word(data, &a, &b, &c, &d);
		if (e->has_ool && (e->in_min != a || e->in_max != b ||
				   e->out_min != c || e->out_max != d)) {
			e->conflict = true;
			dev_warn(sep->dev, "ep %#04x: OOL advertisement %08x conflicts\n",
				 id, data);
			return;
		}
		e->in_min = a;
		e->in_max = b;
		e->out_min = c;
		e->out_max = d;
		e->has_ool = true;
		dev_info(sep->dev, "ep %#04x: OOL in [%u,%u] out [%u,%u] pages%s\n",
			 id, a, b, c, d, e->has_name ? "" : " (no name yet)");
		break;
	default:
		dev_warn(sep->dev, "ep 0xfd: unknown op %#x\n", SEP_MSG_GET_OP(msg));
		break;
	}
}

/*
 * A transport word that no unfinished transaction is waiting for: either no
 * transaction at all, or one that has already completed (a full reply or a SEP
 * error). Count it, drop it, and restart the quarantine. Nothing here touches an
 * OOL buffer or a completion, which is what keeps a late word from an abandoned
 * transaction from ever satisfying a later one.
 *
 * Restarting gt_quiet_until on *every* stale word is what makes the window mean
 * "100 ms after the last stale GT word" instead of "100 ms after the error that
 * abandoned the transaction": a SEP that dribbles out late chunks 30 ms apart
 * would otherwise hand the next transfer a word inside its quiet period. Called
 * with sep->lock held, so the deadline is visible to the next gate test at once.
 *
 * Logged once per boot only; the counter and the deadline are the real signal,
 * a stale word per poll would otherwise flood dmesg.
 */
static void sep_gt_stale(struct sep_a9 *sep, u64 msg)
{
	lockdep_assert_held(&sep->lock);
	sep->gt_quiet_until = jiffies + msecs_to_jiffies(SEP_GT_QUIET_MS);
	sep->gt_stale++;
	if (sep->gt_stale_logged)
		return;
	sep->gt_stale_logged = true;
	dev_warn(sep->dev,
		 "gt: stale word with no unfinished transaction: raw=%016llx ep=%02x tag=%02x cmd=%#x seq=%u (dropped, no buffer touched, quarantine restarted)\n",
		 msg, sep_gt_word_ep(msg), sep_gt_word_tag(msg),
		 sep_gt_word_cmd(msg), sep_gt_word_seq(msg));
}

/* Bucket zero combines all tags outside the four observed classes. */
static u8 sep_notify_bucket(u8 tag)
{
	return tag <= 4 ? tag : 0;
}

/*
 * Passive capture of one unsolicited non-transport word on the selected async
 * endpoint. Recorded raw with its two service fields (bits 16..31 the 16-bit
 * value/length, bits 32..63 the whole info/data word) and never
 * interpreted: no reply is sent, no lock state is synthesised and no body is
 * read from anywhere.
 *
 * What the trace and handler show: tags 1, 2 and 3 are self-contained service
 * notifications. Later GenericTransfer traffic can be causally related to an
 * operation, but it is not a payload continuation owned by this mailbox word.
 * The driver therefore records every field and infers no body or lock state.
 * Called with sep->lock held; no allocation, no sleeping.
 */
static void sep_notify_push(struct sep_a9 *sep, u64 msg)
{
	unsigned int slot = (sep->notify_head + sep->notify_count) %
			    SEP_NOTIFY_ENTRIES;
	struct sep_notify *n = &sep->notify[slot];
	u8 tag = sep_gt_word_tag(msg);

	lockdep_assert_held(&sep->lock);
	sep->notify_total++;
	sep->notify_seen[sep_notify_bucket(tag)]++;
	n->msg = msg;
	n->at = ktime_get();
	n->seq = sep->notify_total;
	n->ready = sep->sbio_ready;
	n->before_init = sep->sbio_first_select && !sep->sbio_init_attempts &&
			 !sep->sbio_ready && !sep->gt_active;
	n->init_pending = sep->gt_active && sep->gt_ep == sep->sbio_ep &&
			  sep->gt.cmd == SEP_CMD_SBIO_INIT && !sep->gt.err &&
			  !sep_gt_xact_closed(&sep->gt);
	n->ep = sep_gt_word_ep(msg);
	n->tag = tag;
	n->len = (u16)((msg >> 16) & 0xffff);
	n->data = (u32)(msg >> 32);

	if (sep->notify_count < SEP_NOTIFY_ENTRIES) {
		sep->notify_count++;
	} else {
		sep->notify_head = (sep->notify_head + 1) % SEP_NOTIFY_ENTRIES;
		sep->notify_dropped++;
	}
}

/*
 * One transport word for the active transaction. Called with sep->lock held and
 * inside the RX path, so: invalidate, parse, copy, complete — no allocation, no
 * sleeping, no mailbox write, and no lock other than the one already held. The
 * whole receive buffer is invalidated because the CPU never writes it between
 * publication and the end of a transfer; the payload is copied out here,
 * before the waiter can send the 0xfe that asks for the next chunk.
 */
static void sep_gt_rx(struct sep_a9 *sep, enum sep_gt_rx_kind kind, u64 msg)
{
	struct sep_gt_xact *x = &sep->gt;
	struct sep_ep *e = &sep->eps[sep->gt_ep];
	u8 tag = sep_gt_word_tag(msg);
	u16 seq = sep_gt_word_seq(msg);
	int ret = 0;

	lockdep_assert_held(&sep->lock);
	x->last_msg_data = (u32)(msg >> 32);
	/*
	 * The transaction has already ended (a complete reply or a SEP error):
	 * this word cannot belong to it. Treat it as stale — the same path as a
	 * word with no transaction at all — so it restarts the quiet window and
	 * cannot be followed immediately by a transfer that would race it. The
	 * core's own "closed" branch is the identical rule for direct callers;
	 * the driver never reaches it.
	 */
	if (sep_gt_xact_closed(x)) {
		sep_gt_stale(sep, msg);
		goto out;
	}
	if (!e->recv || !e->recv_len) {
		/* No buffer to parse: a receive-side shape failure, so it is
		 * accounted like any other rejected frame, not silently fatal.
		 */
		ret = sep_gt_fail(x, -ENODEV);
		goto out;
	}

	if (kind == SEP_GT_RX_CREDIT) {
		ret = sep_gt_xact_rx_credit(x);
	} else {
		dcache_inval_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + e->recv_len);
		if (kind == SEP_GT_RX_CHUNK)
			ret = sep_gt_xact_rx_chunk(x, e->recv, e->recv_len,
						   tag, seq);
		else
			ret = sep_gt_xact_rx_error(x, e->recv, e->recv_len, seq);
	}

	if (ret && x->violations == 1) {
		dev_warn(sep->dev,
			 "gt: ep %#04x cmd %#x: reply rejected (%d): tag=%02x seq=%u v=%u total=%u offset=%u flags=%#x reserved=%#x command=%#x chunk=%u\n",
			 sep->gt_ep, x->cmd, ret, tag, seq, x->last.version,
			 x->last.total, x->last.offset, x->last.flags,
			 x->last.reserved, x->last.command, x->last.chunk);
	}
out:
	complete(&sep->gt_ev);
}

/* Reply to a rawx request: same endpoint and sequence, tag with bit 7 set. Lock held. */
static void sep_raw_rx(struct sep_a9 *sep, u64 msg)
{
	if (!sep->raw_waiting || SEP_MSG_GET_EP(msg) != sep->raw_ep ||
	    SEP_MSG_GET_TAG(msg) != (sep->raw_tag | 0x80) ||
	    SEP_MSG_GET_OP(msg) != sep->raw_seq)
		return;
	sep->raw_reply = msg;
	sep->raw_waiting = false;
	complete(&sep->raw_done);
}

/*
 * Capture a legacy ART SAVE request without immediately replying. An ART SAVE
 * is a security boundary: until userspace has durably persisted the new token
 * on a no-iOS system and explicitly acknowledged it (guarded by xart-no-ios
 * consent), claiming success would advance the SEP state ahead of stored ARTs.
 * Keeping the validated OOL copy lets the keeper commit it durably while the
 * gate stops all later AP->SEP traffic.
 * Called with sep->lock held; the buffers are preallocated at probe.
 */
static void sep_arts_save_rx(struct sep_a9 *sep, u8 ep, u64 msg)
{
	struct sep_ep *e = &sep->eps[ep];
	const u8 *recv = NULL;
	size_t recv_len = 0;

	lockdep_assert_held(&sep->lock);
	if ((e->published || e->recv_posted) && e->recv &&
	    e->recv_len == SEP_ARTS_OOL_SIZE) {
		dcache_inval_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + e->recv_len);
		recv = e->recv;
		recv_len = e->recv_len;
	}
	{
		u32 prev_count = sep->arts_save.count;
		int ret;

		ret = sep_arts_save_capture(&sep->arts_save, msg, recv,
					    recv_len,
					    SEP_ARTS_SAVE_SLOTS *
					    SEP_ARTS_OOL_SIZE);
		/* Timestamp every newly pending generation, even faulted DER. */
		if (sep->arts_save.count != prev_count)
			sep->arts_save_arrived = ktime_get();
		if (ret) {
			dev_crit(sep->dev,
				 "arts: SAVE request capture fault; stored=%u requests=%u, no reply sent\n",
				 sep->arts_save.stored, sep->arts_save.count);
		} else {
			dev_info(sep->dev,
				 "arts: SAVE %u captured (raw=%zu DER=%s/%zu); awaiting durable export\n",
				 sep->arts_save.count,
				 sep->arts_save.record[0].raw_len,
				 sep->arts_save.record[0].valid ? "valid" : "invalid",
				 sep->arts_save.record[0].der_len);
		}
		wake_up_all(&sep_ctrl_wq);
	}
}

/* Record the one expected arts MANIFEST response or an ART SAVE request. */
static void sep_arts_rx(struct sep_a9 *sep, u64 msg)
{
	u8 ep = SEP_MSG_GET_EP(msg);

	if (sep->soc->arts_save_gate &&
	    ((sep->arts_ep >= 0 && sep_arts_is_save_request(msg, sep->arts_ep)) ||
	     (ep <= SEP_EP_CLIENT_MAX && sep->eps[ep].name == SEP_NAME_ARTS &&
	      sep_arts_is_save_request(msg, ep)))) {
		sep_arts_save_rx(sep, ep, msg);
		return;
	}
	if (sep->arts_load_waiting && SEP_MSG_GET_EP(msg) == sep->arts_ep &&
	    SEP_MSG_GET_TAG(msg) == SEP_ARTS_TAG_LOAD &&
	    SEP_MSG_GET_OP(msg) == SEP_ARTS_OP_LOAD_REPLY) {
		sep->arts_load_reply_param = SEP_MSG_GET_PARAM(msg);
		sep->arts_load_reply_raw = msg;
		sep->arts_load_reply_us = ktime_us_delta(ktime_get(), sep->arts_load_t0);
		sep->arts_load_result = SEP_ARTS_REPLY;
		sep->arts_load_waiting = false;
		complete(&sep->arts_load_done);
		return;
	}
	if (!sep->arts_waiting || SEP_MSG_GET_EP(msg) != sep->arts_ep ||
	    SEP_MSG_GET_TAG(msg) != SEP_ARTS_TAG ||
	    SEP_MSG_GET_OP(msg) != SEP_ARTS_OP_REPLY)
		return;

	sep->arts_reply_tag = SEP_MSG_GET_TAG(msg);
	sep->arts_reply_op = SEP_MSG_GET_OP(msg);
	sep->arts_reply_param = SEP_MSG_GET_PARAM(msg);
	sep->arts_reply_data = SEP_MSG_GET_DATA(msg);
	sep->arts_reply_raw = msg;
	sep->arts_reply_us = ktime_us_delta(ktime_get(), sep->arts_t0);
	sep->arts_result = SEP_ARTS_REPLY;
	sep->arts_waiting = false;
	complete(&sep->arts_done);
}

static void sep_xart_wipe_private_locked(struct sep_a9 *sep)
{
	unsigned int i;

	lockdep_assert_held(&sep->lock);
	memzero_explicit(sep->xart_request_data, SEP_XART_MAX_PAYLOAD);
	sep->xart_request = 0;
	sep->xart_cap_query = 0;
	sep->xart_cap_matches = 0;
	for (i = 0; i < SEP_XART_NS_COUNT; i++) {
		memzero_explicit(sep->xart_record[i], SEP_XART_MAX_PAYLOAD);
		sep->xart_record_len[i] = 0;
		sep->xart_record_valid[i] = false;
	}
}

static bool sep_xart_is_capability_query(u64 msg, u8 ep)
{
	struct sep_xart_word request;
	bool match;

	sep_xart_unpack(msg, &request);
	match = request.ep == ep && request.op == SEP_XART_OP_CAPABILITY &&
		!request.len && !request.flags && !request.crc;
	memzero_explicit(&request, sizeof(request));
	return match;
}

static void sep_xart_capture_capability_locked(struct sep_a9 *sep, u64 msg,
					       u8 ep)
{
	lockdep_assert_held(&sep->lock);
	if (!sep_xart_is_capability_query(msg, ep))
		return;
	if (!sep->xart_cap_matches)
		sep->xart_cap_query = msg;
	sep->xart_cap_matches++;
}

/* Remove every retained word for one xarm endpoint, preserving other order. */
static void sep_xart_scrub_log_ep_locked(struct sep_a9 *sep, u8 ep,
					 bool capture_capability)
{
	unsigned int i, kept = 0;

	lockdep_assert_held(&sep->lock);
	for (i = 0; i < sep->log_count; i++) {
		u64 msg = sep->log[(sep->log_head + i) % SEP_LOG_ENTRIES];

		if (SEP_MSG_GET_EP(msg) == ep) {
			if (capture_capability)
				sep_xart_capture_capability_locked(sep, msg, ep);
			memzero_explicit(&msg, sizeof(msg));
			continue;
		}
		sep->log[(sep->log_head + kept++) % SEP_LOG_ENTRIES] = msg;
	}
	for (i = kept; i < sep->log_count; i++)
		sep->log[(sep->log_head + i) % SEP_LOG_ENTRIES] = 0;
	sep->log_count = kept;
}

static void sep_xart_scrub_log_locked(struct sep_a9 *sep)
{
	lockdep_assert_held(&sep->lock);
	if (sep->xart_ran)
		sep_xart_scrub_log_ep_locked(sep, sep->xart_ep, false);
}

static void sep_xart_wipe_all_locked(struct sep_a9 *sep)
{
	struct sep_ep *e = &sep->eps[sep->xart_ep];

	lockdep_assert_held(&sep->lock);
	sep_xart_wipe_private_locked(sep);
	sep_xart_scrub_log_locked(sep);
	if (e->send && e->send_len) {
		memzero_explicit(e->send, e->send_len);
		dcache_clean_poc((unsigned long)e->send,
				 (unsigned long)e->send + e->send_len);
	}
	if (e->recv && e->recv_len) {
		memzero_explicit(e->recv, e->recv_len);
		dcache_clean_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + e->recv_len);
	}
}

static void sep_xart_stop_locked(struct sep_a9 *sep)
{
	lockdep_assert_held(&sep->lock);
	sep->xart_enabled = false;
	sep->xart_pending = false;
	sep->xart_stopped = true;
	sep->xart_generation++;
	sep->xart_faults++;
	sep_xart_wipe_all_locked(sep);
	sep->xart_cleanup_confirmed = true;
}

/* A committed response whose FIFO did not drain may still reference send OOL. */
static void sep_xart_stop_after_commit_locked(struct sep_a9 *sep)
{
	struct sep_ep *e = &sep->eps[sep->xart_ep];

	lockdep_assert_held(&sep->lock);
	sep->xart_enabled = false;
	sep->xart_pending = false;
	sep->xart_stopped = true;
	sep->xart_generation++;
	sep->xart_faults++;
	sep_xart_wipe_private_locked(sep);
	sep_xart_scrub_log_locked(sep);
	if (e->recv && e->recv_len) {
		memzero_explicit(e->recv, e->recv_len);
		dcache_clean_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + e->recv_len);
	}
	sep->xart_cleanup_confirmed = false;
}

/* The responder's name in its log lines: the RAM store or the iOS store. */
static const char *sep_xart_name(const struct sep_a9 *sep)
{
	return sep->gl_mode != SEP_GL_OFF ? "xart-gl" : "xart-ram";
}

/*
 * Claim one SEP-driven xarm word.  SAVE bytes are copied only after the SEP's
 * receive OOL ownership notification and a PoC invalidation.  The worker never
 * reads that shared buffer, so a later SEP write cannot change what is checked
 * or committed.  No payload, identifier or CRC is logged.
 */
static bool sep_xart_rx(struct sep_a9 *sep, u64 msg)
{
	struct sep_xart_word request;
	struct sep_ep *e;

	lockdep_assert_held(&sep->lock);
	if (!sep->xart_ran || SEP_MSG_GET_EP(msg) != sep->xart_ep)
		return false;
	/* Terminal completed/faulted responders consume and reject all later words. */
	if (!sep->xart_enabled)
		return true;
	sep_xart_unpack(msg, &request);
	if (sep->xart_pending) {
		sep_xart_stop_locked(sep);
		dev_warn(sep->dev, "%s: stopped on overlapping request\n",
			 sep_xart_name(sep));
		goto out;
	}
	if (request.op == SEP_XART_OP_GET_LOCKER ||
	    request.op == SEP_XART_OP_SAVE_LOCKER ||
	    request.op == SEP_XART_OP_DEL_LOCKER) {
		/* The UUID (and, for a save, the data after it) is in the SEP->AP buffer. */
		e = &sep->eps[sep->xart_ep];
		if (request.len < 16 || request.len > SEP_XART_MAX_PAYLOAD ||
		    (request.op == SEP_XART_OP_GET_LOCKER && request.len != 16) ||
		    !e->recv || request.len > e->recv_len) {
			sep_xart_stop_locked(sep);
			dev_warn(sep->dev, "%s: stopped on invalid locker request op %#x len %#x\n",
				 sep_xart_name(sep), request.op, request.len);
			goto out;
		}
		dcache_inval_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + request.len);
		memcpy(sep->xart_request_data, e->recv, request.len);
		goto queue;
	}
	if (request.op != SEP_XART_OP_GET && request.op != SEP_XART_OP_SAVE) {
		sep_xart_stop_locked(sep);
		dev_warn(sep->dev, "%s: stopped on unsupported request\n",
			 sep_xart_name(sep));
		goto out;
	}
	if (!sep_xart_request_valid(&request)) {
		sep_xart_stop_locked(sep);
		dev_warn(sep->dev, "%s: stopped on invalid request metadata\n",
			 sep_xart_name(sep));
		goto out;
	}
	if (!sep_xart_sequence_valid(sep->xart_phase, sep->xart_flow_ns,
				     &request,
				     sep->xart_record_valid[request.flags])) {
		sep_xart_stop_locked(sep);
		dev_warn(sep->dev, "%s: stopped on duplicate or out-of-sequence request\n",
			 sep_xart_name(sep));
		goto out;
	}

	e = &sep->eps[sep->xart_ep];
	if (request.op == SEP_XART_OP_SAVE) {
		if (!e->recv || request.len > e->recv_len) {
			sep_xart_stop_locked(sep);
			dev_warn(sep->dev, "%s: stopped on receive OOL bounds failure\n",
				 sep_xart_name(sep));
			goto out;
		}
		dcache_inval_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + request.len);
		memcpy(sep->xart_request_data, e->recv, request.len);
	}
queue:
	sep->xart_request = msg;
	sep->xart_pending = true;
	sep->xart_pending_generation = sep->xart_generation;
	/* Answered after the sleep, when the disk is back: see sep_pm_notify(). */
	if (sep->xart_sleeping)
		sep->xart_deferred = true;
	else
		queue_work(system_unbound_wq, &sep->xart_work);

out:
	memzero_explicit(&request, sizeof(request));
	memzero_explicit(&msg, sizeof(msg));
	return true;
}

/* Keep pre-arm xarm words out of the ordinary log; retain only the cap query. */
static bool sep_xart_capture_prearm_rx(struct sep_a9 *sep, u64 msg)
{
	u8 ep = SEP_MSG_GET_EP(msg);

	lockdep_assert_held(&sep->lock);
	if (sep->xart_ran || !sep->eps[ep].has_name ||
	    sep->eps[ep].name != SEP_NAME_XARM)
		return false;
	sep_xart_capture_capability_locked(sep, msg, ep);
	return true;
}

/* Pongo sep_handle_msg_from_sep, sep_handle_msg_from_seprom and
 * sep_handle_ctrl_msg_from_sep. Keep early events from the same FIFO burst.
 */
static void sep_boot_rx(struct sep_boot *boot, u64 msg)
{
	u8 ep = SEP_MSG_GET_EP(msg), op = SEP_MSG_GET_OP(msg);

	boot->count++;
	if (ep == 0xff) {
		__set_bit(op, boot->seen);
		boot->data[op] = SEP_MSG_GET_DATA(msg);
	} else if (!ep && op == 0x0d) {
		boot->booted = true;
	}
}

/*
 * Drain everything the SEP queued. The status bit is the same handshake
 * pongoOS uses; there is no separate acknowledge on the AP side.
 *
 * This is the single RX entry point, and the only place a received word is
 * classified. Order matters:
 *
 * wake indication -> discovery -> xART -> ordinary raw ring -> ARTS ->
 * GenericTransfer -> passive async capture
 *
 * A word can be claimed by exactly one of the last four. Discovery is the
 * transport endpoint itself; ARTS is the named storage service (its replies use
 * tag 1, so endpoint filtering is what keeps them out of the SBIO async ring);
 * GenericTransfer only accepts 0xfc..0xff for the endpoint of the transaction in
 * flight; everything else on the selected async endpoint is captured read-only.
 */
static int sep_drain_capture(struct sep_a9 *sep, struct sep_boot *boot)
{
	unsigned int drained = 0;

	mutex_lock(&sep->lock);
	while (!(readl(sep->mbox + SEP_MBOX_RECV_STS) & SEP_MBOX_STS_EMPTY)) {
		u64 msg;
		enum sep_gt_rx_kind kind;

		if (boot && boot->count >= SEP_BOOT_RX_LIMIT) {
			mutex_unlock(&sep->lock);
			return -EOVERFLOW;
		}
		msg = sep_read_msg(sep);
		if (boot)
			sep_boot_rx(boot, msg);
		if (SEP_MSG_GET_EP(msg) == SEP_EP_DISCOVERY) {
			sep_discovery_rx(sep, msg);
		} else {
			if (sep_xart_capture_prearm_rx(sep, msg)) {
				sep->rx_count++;
				sep->last_rx = jiffies;
				goto next;
			}
			if (sep_xart_rx(sep, msg)) {
				sep->rx_count++;
				sep->last_rx = jiffies;
				goto next;
			}
			sep_log_push(sep, msg);
			sep_arts_rx(sep, msg);
			sep_raw_rx(sep, msg);
			kind = sep_gt_classify(msg, sep->gt_active, sep->gt_ep,
					       sep->sbio_ep);
			switch (kind) {
			case SEP_GT_RX_CHUNK:
			case SEP_GT_RX_CREDIT:
			case SEP_GT_RX_ERROR:
				sep_gt_rx(sep, kind, msg);
				break;
			case SEP_GT_RX_STALE:
				sep_gt_stale(sep, msg);
				break;
			case SEP_GT_RX_NOTIFY:
				sep_notify_push(sep, msg);
				break;
			default:
				break;
			}
		}
		if (SEP_MSG_GET_EP(msg) == SEP_EP_DISCOVERY)
			sep_log_push(sep, msg);

next:
		if (++drained > SEP_LOG_ENTRIES) {
			sep->dropped++;
			break;
		}
	}
	mutex_unlock(&sep->lock);

	return drained;
}

static int sep_drain(struct sep_a9 *sep)
{
	return sep_drain_capture(sep, NULL);
}

static void sep_poll_work(struct work_struct *work)
{
	struct sep_a9 *sep = container_of(to_delayed_work(work),
					  struct sep_a9, poll);

	if (!sep->running)
		return;

	sep_drain(sep);
	schedule_delayed_work(&sep->poll, usecs_to_jiffies(sep->poll_us));
}

/* Runtime traffic uses a single 64-bit store; ROM handshake uses split32. */
enum sep_tx_mode { SEP_TX_NORMAL, SEP_TX_BOOT_SPLIT };

static noinline int sep_post_word(struct sep_a9 *sep, u64 msg,
				  enum sep_tx_mode mode)
{
	u32 sts;
	int ret;

	if (mode == SEP_TX_NORMAL && !sep->running)
		return -ENXIO;
	if (mode == SEP_TX_NORMAL && sep_arts_save_gates_traffic(&sep->arts_save))
		return -ESHUTDOWN;

	mutex_lock(&sep->tx_lock);
	if (mode != SEP_TX_NORMAL) {
		/* Boot handshake words require FIFO room (mailbox_write_split32). */
		sts = readl(sep->mbox + SEP_MBOX_SND_STS);
		ret = !!(sts & SEP_MBOX_STS_FULL);
	} else {
		/* Poll FIFO readiness outside sep->lock so RX is never stalled. */
		ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 !(sts & SEP_MBOX_STS_FULL), 100,
				 SEP_TX_TIMEOUT_US);
	}
	if (ret) {
		sep->tx_busy++;
		dev_warn(sep->dev,
			 "tx FIFO full (snd_sts=%#x), message not sent\n", sts);
		mutex_unlock(&sep->tx_lock);
		return -EBUSY;
	}
	if (mode == SEP_TX_NORMAL) {
		mutex_lock(&sep->lock);
		if (sep_arts_save_gates_traffic(&sep->arts_save)) {
			mutex_unlock(&sep->lock);
			mutex_unlock(&sep->tx_lock);
			return -ESHUTDOWN;
		}
		writeq(msg, sep->mbox + SEP_MBOX_SND);
		mb();
		sep->tx_count++;
		mutex_unlock(&sep->lock);
	} else {
		if (mode == SEP_TX_BOOT_SPLIT && !sep->soc->no_split_rom_tx) {
			/* mailbox_write_split32: low half, then high half. */
			writel(lower_32_bits(msg), sep->mbox + SEP_MBOX_SND);
			writel(upper_32_bits(msg), sep->mbox + SEP_MBOX_SND + sizeof(u32));
		} else {
			writeq(msg, sep->mbox + SEP_MBOX_SND);
		}
		/* dsb sy: the word is visible before the SEP can drop the FIFO */
		mb();
		sep->tx_count++;
	}
	mutex_unlock(&sep->tx_lock);

	return 0;
}

static int sep_send_word(struct sep_a9 *sep, u64 msg)
{
	return sep_post_word(sep, msg, SEP_TX_NORMAL);
}

/*
 * The control-plane word shape: opcode in bits 16..23, parameter in 24..31,
 * data in 32..63. A GenericTransfer chunk word is built by sep_gt_word()
 * instead, which keeps the full 32-bit command and adds the sequence.
 */
static inline int sep_send_raw(struct sep_a9 *sep, u8 ep, u8 tag, u8 op,
			       u8 param, u32 data)
{
	return sep_send_word(sep, SEP_MSG(ep, tag, op, param, data));
}

/*
 * Wait up to 1 s for the AP->SEP FIFO to empty (snd_sts bit 17): the transport
 * proof that sepOS consumed what was just queued. It only reports; nothing is
 * resent. 'before' is snd_sts read before queueing. Called with cfg_lock held
 * on an armed mailbox.
 */
static __printf(3, 4) int sep_tx_drain(struct sep_a9 *sep, u32 before,
				       const char *fmt, ...)
{
	ktime_t start = ktime_get();
	va_list args;
	u32 sts;
	int ret;

	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 sts & SEP_MBOX_STS_EMPTY, 100,
				 SEP_DRAIN_TIMEOUT_US);

	va_start(args, fmt);
	vscnprintf(sep->drain_what, sizeof(sep->drain_what), fmt, args);
	va_end(args);
	sep->drain_ret = ret;
	sep->drain_sts_before = before;
	sep->drain_sts_after = sts;
	sep->drain_us = ktime_us_delta(ktime_get(), start);

	if (ret)
		dev_warn(sep->dev, "%s: AP->SEP FIFO not drained after %lld us (snd_sts %#x -> %#x): transport FAIL\n",
			 sep->drain_what, sep->drain_us, before, sts);
	else
		dev_info(sep->dev, "%s: AP->SEP FIFO drained in %lld us (snd_sts %#x -> %#x): transport pass\n",
			 sep->drain_what, sep->drain_us, before, sts);
	return ret;
}

/*
 * Commit an xART response only if its generation is still live.  FIFO waiting
 * happens under tx_lock but outside sep->lock; the final state check and the
 * single MMIO store are one non-sleeping sep->lock critical section.  Thus a
 * terminal stop and a response store have an unambiguous order.
 */
static int sep_xart_commit_response(struct sep_a9 *sep, u64 response,
				    u32 generation)
{
	u32 sts;
	int ret;

	if (!sep->running)
		return -ENXIO;
	mutex_lock(&sep->tx_lock);
	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 !(sts & SEP_MBOX_STS_FULL), 100,
				 SEP_TX_TIMEOUT_US);
	if (ret) {
		sep->tx_busy++;
		ret = -EBUSY;
		goto out;
	}

	mutex_lock(&sep->lock);
	if (sep_arts_save_gates_traffic(&sep->arts_save) ||
	    !sep_xart_generation_live(sep->xart_generation, generation,
				      sep->xart_enabled, sep->xart_stopped,
				      sep->xart_pending) ||
	    sep->xart_pending_generation != generation) {
		ret = -ECANCELED;
	} else {
		writeq(response, sep->mbox + SEP_MBOX_SND);
		mb();
		sep->tx_count++;
		ret = 0;
	}
	mutex_unlock(&sep->lock);
out:
	mutex_unlock(&sep->tx_lock);
	memzero_explicit(&response, sizeof(response));
	return ret;
}

static void sep_bio_event(char *variable);

static const char *sep_gl_fault_name(enum sep_gl_fault fault)
{
	switch (fault) {
	case SEP_GL_FREE_WITH_UUID:
		return "free slot with a UUID";
	case SEP_GL_BAD_TYPE:
		return "invalid type";
	case SEP_GL_BAD_SIZE:
		return "invalid size";
	case SEP_GL_BAD_CRC:
		return "CRC mismatch";
	case SEP_GL_DUPLICATE:
		return "duplicate id";
	case SEP_GL_NO_SEP_RECORD:
		return "no SEP xART record";
	case SEP_GL_NO_SPARE:
		return "fewer than two free slots";
	case SEP_GL_TOO_LARGE:
		return "main record too large to serve";
	case SEP_GL_NO_USER_RECORD:
		return "no USER xART record";
	default:
		return "ok";
	}
}

/* The store is read and written in the 4 KiB blocks iOS uses for it. */
#define SEP_GL_BLOCK		0x1000

/* The blocks that hold a record of @size payload bytes, from the slot start. */
static u32 sep_gl_record_span(u32 size)
{
	return round_up(SEP_GL_HDR_LEN + size, SEP_GL_BLOCK);
}

/*
 * A slot buffer for sep_gl_submit(): whole pages from the direct map, so it
 * is neither a vmalloc address nor unaligned for the controller.
 */
static u8 *sep_gl_alloc_buf(void)
{
	return alloc_pages_exact(SEP_GL_SLOT_SIZE, GFP_KERNEL | __GFP_ZERO);
}

static void sep_gl_free_buf(u8 *buf)
{
	if (!buf)
		return;
	memzero_explicit(buf, SEP_GL_SLOT_SIZE);
	free_pages_exact(buf, SEP_GL_SLOT_SIZE);
}

/*
 * One synchronous bio, past the page cache: bdev_rw_virt() with the request
 * flags left to the caller.  @pos and @len are multiples of 4 KiB and @data
 * comes from sep_gl_alloc_buf().
 */
static int sep_gl_submit(struct block_device *bdev, loff_t pos, void *data,
			 size_t len, blk_opf_t opf)
{
	struct bio_vec bv;
	struct bio bio;
	int ret;

	if (WARN_ON_ONCE(is_vmalloc_addr(data) || !virt_addr_valid(data)))
		return -EIO;
	if (WARN_ON_ONCE(pos < 0 || !len || len > SEP_GL_SLOT_SIZE ||
			 pos % SEP_GL_BLOCK || len % SEP_GL_BLOCK))
		return -EIO;
	/* A read, or the one plain write of sep_gl_write_blocks(). */
	if (WARN_ON_ONCE(opf != (REQ_OP_READ | REQ_SYNC) &&
			 opf != (REQ_OP_WRITE | REQ_SYNC | REQ_FUA)))
		return -EIO;

	bio_init(&bio, bdev, &bv, 1, opf);
	bio.bi_iter.bi_sector = pos >> SECTOR_SHIFT;
	bio_add_virt_nofail(&bio, data, len);
	ret = submit_bio_wait(&bio);
	bio_uninit(&bio);
	return ret;
}

static int sep_gl_read(struct block_device *bdev, loff_t pos, u8 *buf,
		       size_t len)
{
	return sep_gl_submit(bdev, pos, buf, len, REQ_OP_READ | REQ_SYNC);
}

/*
 * Read the record in @slot into gl_slot_buf; the payload starts at
 * SEP_GL_HDR_LEN.  The slot must still be what xart-gl checked: nothing may
 * change the file while Linux serves it.
 */
static int sep_gl_read_slot(struct sep_a9 *sep, u32 slot)
{
	const struct sep_gl_hdr *hdr = &sep->gl_table[slot];
	u8 raw[SEP_GL_HDR_LEN];
	u8 *buf = sep->gl_slot_buf;
	int ret;

	lockdep_assert_held(&sep->gl_io_lock);
	ret = sep_gl_read(file_bdev(sep->gl_bdev),
			  sep->gl_start + (loff_t)slot * SEP_GL_SLOT_SIZE,
			  buf, sep_gl_record_span(hdr->size));
	if (ret)
		return ret;
	sep_gl_pack(raw, hdr);
	/* Byte 0 is never written by iOS and not compared by it. */
	if (memcmp(buf + 1, raw + 1, SEP_GL_HDR_LEN - 1) ||
	    sep_gl_check_payload(hdr, buf + SEP_GL_HDR_LEN) != SEP_GL_OK)
		return -ESTALE;
	return 0;
}

/*
 * The payload sizes iOS takes.  A main record is also bounded by what a GET
 * can carry, as at accept: Linux must not write a store it would not serve.
 */
static bool sep_gl_size_ok(u8 type, u32 size)
{
	if (!size || size > SEP_GL_MAX_PAYLOAD)
		return false;
	return (type != SEP_GL_TYPE_USER_XART && type != SEP_GL_TYPE_SEP_XART) ||
	       size <= SEP_GL_MAX_MAIN_PAYLOAD;
}

/* A wipe is one block of zeroes over the start of a slot, as on iOS. */
#define SEP_GL_WIPE_LEN		SEP_GL_BLOCK

/* Under gl_io_lock.  False for good after the first failed write. */
static bool sep_gl_writable(const struct sep_a9 *sep)
{
	return sep->gl_mode == SEP_GL_RW && !sep->gl_demoted;
}

static void sep_gl_count(struct sep_a9 *sep, u32 *counter)
{
	mutex_lock(&sep->lock);
	(*counter)++;
	mutex_unlock(&sep->lock);
}

/*
 * Write @len bytes at the start of @slot, make them durable, read them back.
 *
 * This is the only function that writes to the block device, and so to the
 * iOS container.  It writes a whole slot image into a slot the table has as
 * free, or one block of zeroes over the start of a slot the table has as
 * used, inside the slot array that xart-gl checked, and nothing else.  A
 * request that is anything else is a bug in the caller and is refused.
 *
 * The write is a plain FUA write followed by a Flush whose status is checked,
 * which is what iOS sends.  The read-back shows that the controller took the
 * bytes at this place.  Whether they survive a power cut is a property of the
 * controller that no check here can show; userspace qualifies it before it
 * asks for read-write mode.
 *
 * An error does not say what is on the disk.  The caller reads the slot back
 * and ends writing for the boot.
 */
static int sep_gl_write_blocks(struct sep_a9 *sep, u32 slot, const u8 *data,
			       u32 len)
{
	bool wipe = len == SEP_GL_WIPE_LEN;
	struct block_device *bdev;
	struct sep_gl_hdr hdr;
	loff_t pos;
	int ret;

	lockdep_assert_held(&sep->gl_io_lock);
	sep->gl_fail = wipe ? "wipe" : "slot write";
	sep->gl_fail_slot = slot;
	if (WARN_ON_ONCE(!sep_gl_writable(sep) || !sep->gl_bdev ||
			 !sep->gl_table || !sep->gl_verify_buf))
		return -EIO;
	if (WARN_ON_ONCE(slot >= sep->gl_slots))
		return -EIO;
	if (WARN_ON_ONCE(len != SEP_GL_SLOT_SIZE && len != SEP_GL_WIPE_LEN))
		return -EIO;
	bdev = file_bdev(sep->gl_bdev);
	pos = sep->gl_start + (loff_t)slot * SEP_GL_SLOT_SIZE;
	if (WARN_ON_ONCE(sep->gl_end != sep->gl_start +
					(loff_t)sep->gl_slots * SEP_GL_SLOT_SIZE ||
			 pos < sep->gl_start || pos + len > sep->gl_end ||
			 sep->gl_end > bdev_nr_bytes(bdev)))
		return -EIO;
	if (wipe) {
		/* Only zeroes, and only over a record. */
		if (WARN_ON_ONCE(sep->gl_table[slot].type == SEP_GL_TYPE_FREE ||
				 memchr_inv(data, 0, len)))
			return -EIO;
	} else {
		/* Only a record iOS would accept, and never over a record. */
		sep_gl_unpack(data, &hdr);
		if (WARN_ON_ONCE(sep->gl_table[slot].type != SEP_GL_TYPE_FREE ||
				 data[0] || hdr.type == SEP_GL_TYPE_FREE ||
				 sep_gl_check_hdr(&hdr) != SEP_GL_OK ||
				 !sep_gl_size_ok(hdr.type, hdr.size) ||
				 memchr_inv(data + SEP_GL_HDR_LEN + hdr.size, 0,
					    SEP_GL_SLOT_SIZE - SEP_GL_HDR_LEN -
					    hdr.size) ||
				 sep_gl_check_payload(&hdr, data + SEP_GL_HDR_LEN) !=
				 SEP_GL_OK))
			return -EIO;
	}

	/*
	 * Without a write cache on the queue the block layer drops the Flush
	 * (and FUA) before the driver sees it.  Accept refuses such a device;
	 * the queue flag can still be changed from sysfs afterwards.
	 */
	if (!bdev_write_cache(bdev)) {
		sep->gl_fail = "flush";
		sep_gl_count(sep, &sep->gl_flush_errors);
		return -EIO;
	}

	/* Never write-zeroes or discard: a wipe is a write of zeroes. */
	ret = sep_gl_submit(bdev, pos, (void *)data, len,
			    REQ_OP_WRITE | REQ_SYNC | REQ_FUA);
	if (ret) {
		sep_gl_count(sep, &sep->gl_write_errors);
		goto out;
	}
	ret = blkdev_issue_flush(bdev);
	if (ret) {
		sep->gl_fail = "flush";
		sep_gl_count(sep, &sep->gl_flush_errors);
		goto out;
	}
	sep->gl_fail = "read-back";
	ret = sep_gl_read(bdev, pos, sep->gl_verify_buf, len);
	if (!ret && memcmp(sep->gl_verify_buf, data, len))
		ret = -EIO;
	if (ret)
		sep_gl_count(sep, &sep->gl_verify_errors);
out:
	/* A buffered reader of the device in this boot must not see old pages. */
	invalidate_inode_pages2_range(bdev->bd_mapping, pos >> PAGE_SHIFT,
				      (pos + len - 1) >> PAGE_SHIFT);
	memzero_explicit(sep->gl_verify_buf, SEP_GL_SLOT_SIZE);
	return ret;
}

/*
 * After a failed write: enter what @slot holds now.  A whole record is
 * entered as it is; anything else (a zeroed first block, a torn slot, a read
 * error) is entered as free.  Reads only.
 */
static void sep_gl_resync_slot(struct sep_a9 *sep, u32 slot)
{
	struct block_device *bdev = file_bdev(sep->gl_bdev);
	loff_t pos = sep->gl_start + (loff_t)slot * SEP_GL_SLOT_SIZE;
	struct sep_gl_hdr hdr = { }, free = { };
	u8 *buf = sep->gl_slot_buf;
	bool whole = false;
	u32 span;

	lockdep_assert_held(&sep->gl_io_lock);
	if (WARN_ON_ONCE(slot >= sep->gl_slots))
		return;
	if (!sep_gl_read(bdev, pos, buf, SEP_GL_BLOCK)) {
		sep_gl_unpack(buf, &hdr);
		if (hdr.type != SEP_GL_TYPE_FREE &&
		    sep_gl_check_hdr(&hdr) == SEP_GL_OK) {
			span = sep_gl_record_span(hdr.size);
			whole = span == SEP_GL_BLOCK ||
				!sep_gl_read(bdev, pos + SEP_GL_BLOCK,
					     buf + SEP_GL_BLOCK,
					     span - SEP_GL_BLOCK);
			whole = whole &&
				sep_gl_check_payload(&hdr, buf + SEP_GL_HDR_LEN) ==
				SEP_GL_OK;
			/* As at accept: a main record a GET could not carry. */
			if ((hdr.type == SEP_GL_TYPE_USER_XART ||
			     hdr.type == SEP_GL_TYPE_SEP_XART) &&
			    hdr.size > SEP_GL_MAX_MAIN_PAYLOAD)
				whole = false;
		}
	}
	mutex_lock(&sep->lock);
	if (sep->gl_table[slot].type != SEP_GL_TYPE_FREE)
		sep->gl_used--;
	sep->gl_table[slot] = whole ? hdr : free;
	if (whole)
		sep->gl_used++;
	mutex_unlock(&sep->lock);
	memzero_explicit(buf, SEP_GL_SLOT_SIZE);
}

/* End writing for this boot.  GETs go on; there is no way back. */
static void sep_gl_demote(struct sep_a9 *sep, u8 op, u8 ns, int err)
{
	lockdep_assert_held(&sep->gl_io_lock);
	mutex_lock(&sep->lock);
	sep->gl_demoted = true;
	mutex_unlock(&sep->lock);
	dev_err(sep->dev,
		"xart-gl: DEMOTED to read-only for this boot: %s (op %#x ns %u slot %d, error %d)\n",
		sep->gl_fail, op, ns, sep->gl_fail_slot, err);
}

/*
 * Write one record the way iOS does: the new copy with the next generation
 * into a free slot, made durable, then one block of zeroes over the old copy,
 * made durable.  The table changes only after the last flush, and the caller
 * answers sepOS only after this returns 0.
 *
 * The caller has checked @size.  On any error the table holds what the slots
 * now read as, and the caller demotes.
 */
static int sep_gl_rec_write(struct sep_a9 *sep, u8 type, const u8 *uuid,
			    const u8 *payload, u32 size, int *target, int *old,
			    u64 *generation)
{
	struct sep_gl_hdr hdr, free = { };
	int ret;

	lockdep_assert_held(&sep->gl_io_lock);
	*target = -1;
	*old = -1;
	*generation = 0;
	sep->gl_fail = "slot write";
	sep->gl_fail_slot = -1;
	if (WARN_ON_ONCE(!sep_gl_size_ok(type, size)))
		return -EIO;
	*old = sep_gl_find(sep->gl_table, sep->gl_slots, type, uuid);
	*target = sep_gl_pick_slot(sep->gl_table, sep->gl_slots, *old >= 0);
	if (*target < 0) {
		sep->gl_fail = "no free slot";
		sep->gl_fail_slot = -1;
		return -ENOSPC;
	}
	/* Kept even if a later step fails, as on iOS. */
	mutex_lock(&sep->lock);
	*generation = ++sep->gl_max_generation;
	mutex_unlock(&sep->lock);

	sep_gl_build_slot(sep->gl_slot_buf, type, uuid, payload, size,
			  *generation, &hdr);
	ret = sep_gl_write_blocks(sep, *target, sep->gl_slot_buf,
				  SEP_GL_SLOT_SIZE);
	if (ret) {
		sep_gl_resync_slot(sep, *target);
		goto lost;
	}
	if (*old >= 0) {
		memset(sep->gl_slot_buf, 0, SEP_GL_SLOT_SIZE);
		ret = sep_gl_write_blocks(sep, *old, sep->gl_slot_buf,
					  SEP_GL_WIPE_LEN);
		if (ret) {
			sep_gl_resync_slot(sep, *target);
			sep_gl_resync_slot(sep, *old);
			goto lost;
		}
	}

	mutex_lock(&sep->lock);
	sep->gl_table[*target] = hdr;
	if (*old >= 0) {
		sep->gl_table[*old] = free;
		sep->gl_wipes++;
	} else {
		sep->gl_used++;
	}
	mutex_unlock(&sep->lock);
	return 0;

lost:
	/*
	 * A main record that existed and now reads back nowhere must not be
	 * answered as "not found": sepOS would make a new one.  Its GET is
	 * left unanswered instead.
	 */
	if (*old >= 0 && !uuid &&
	    sep_gl_find(sep->gl_table, sep->gl_slots, type, NULL) < 0)
		sep->gl_main_lost |= BIT(type == SEP_GL_TYPE_SEP_XART);
	return ret;
}

/* What the worker did with a request that writes. */
enum sep_gl_done {
	SEP_GL_DONE_NOTHING,
	SEP_GL_DONE_RO,		/* not writable: refused as in read-only mode */
	SEP_GL_DONE_NO_RECORD,	/* main SAVE without a served record */
	SEP_GL_DONE_BAD_CRC,
	SEP_GL_DONE_BAD_SIZE,
	SEP_GL_DONE_WROTE,
	SEP_GL_DONE_DELETED,
	SEP_GL_DONE_ABSENT,
	SEP_GL_DONE_FAILED,	/* demoted */
};

/*
 * A SAVE, locker SAVE or locker DELETE in read-write mode.  The request body
 * is in gl_req_buf.  Returns the result code for sepOS.  Zero is returned
 * only when everything the request asked for is on the disk and flushed.
 */
static u8 sep_gl_serve_write(struct sep_a9 *sep,
			     const struct sep_xart_word *request, u8 ns,
			     const u8 *uuid, bool crc_ok, u16 served_len,
			     enum sep_gl_done *done)
{
	const struct sep_gl_hdr free = { };
	const u8 *payload = sep->gl_req_buf;
	u32 size = request->len;
	int target = -1, old = -1, ret;
	u64 generation;
	u8 type;

	lockdep_assert_held(&sep->gl_io_lock);
	if (request->op == SEP_XART_OP_DEL_LOCKER) {
		if (request->len != SEP_GL_UUID_LEN) {
			*done = SEP_GL_DONE_BAD_SIZE;
			return SEP_XART_RESULT_EINVAL;
		}
		old = sep_gl_find(sep->gl_table, sep->gl_slots,
				  ns ? SEP_GL_TYPE_SEP_LOCKER :
				       SEP_GL_TYPE_USER_LOCKER, uuid);
		if (old < 0) {
			*done = SEP_GL_DONE_ABSENT;
			dev_info(sep->dev,
				 "xart-gl: delete of an absent locker ns %u; nothing written\n",
				 ns);
			return SEP_XART_RESULT_OK;
		}
		memset(sep->gl_slot_buf, 0, SEP_GL_SLOT_SIZE);
		ret = sep_gl_write_blocks(sep, old, sep->gl_slot_buf,
					  SEP_GL_WIPE_LEN);
		if (ret) {
			sep_gl_resync_slot(sep, old);
			sep_gl_demote(sep, request->op, ns, ret);
			*done = SEP_GL_DONE_FAILED;
			return SEP_XART_RESULT_EIO;
		}
		mutex_lock(&sep->lock);
		sep->gl_table[old] = free;
		sep->gl_used--;
		sep->gl_deletes++;
		mutex_unlock(&sep->lock);
		*done = SEP_GL_DONE_DELETED;
		dev_info(sep->dev, "xart-gl: deleted locker ns %u slot %d\n",
			 ns, old);
		return SEP_XART_RESULT_OK;
	}

	/* iOS panics on a SAVE whose CRC is wrong; nothing is written. */
	if (!crc_ok) {
		*done = SEP_GL_DONE_BAD_CRC;
		return SEP_XART_RESULT_EINVAL;
	}
	if (request->op == SEP_XART_OP_SAVE) {
		type = ns ? SEP_GL_TYPE_SEP_XART : SEP_GL_TYPE_USER_XART;
		uuid = NULL;
		/*
		 * sepOS reads a main record before it saves one.  A SAVE
		 * without that would create a record iOS has not made.
		 */
		if (!served_len) {
			dev_err(sep->dev,
				"xart-gl: STOP-SERIES: main SAVE ns %u len %#x without a served record; refused\n",
				ns, request->len);
			*done = SEP_GL_DONE_NO_RECORD;
			return SEP_XART_RESULT_EROFS;
		}
		dev_info(sep->dev,
			 "xart-gl: main SAVE ns %u len %#x replaces a served record of %#x bytes\n",
			 ns, request->len, served_len);
	} else {
		type = ns ? SEP_GL_TYPE_SEP_LOCKER : SEP_GL_TYPE_USER_LOCKER;
		/* An empty locker payload is EINVAL on iOS too. */
		if (size <= SEP_GL_UUID_LEN) {
			*done = SEP_GL_DONE_BAD_SIZE;
			return SEP_XART_RESULT_EINVAL;
		}
		payload += SEP_GL_UUID_LEN;
		size -= SEP_GL_UUID_LEN;
	}

	/* Refused before anything is written, so no demotion. */
	if (!sep_gl_size_ok(type, size)) {
		*done = SEP_GL_DONE_BAD_SIZE;
		return SEP_XART_RESULT_EINVAL;
	}

	/* Every error from here on is a failed write, whatever its errno. */
	ret = sep_gl_rec_write(sep, type, uuid, payload, size, &target, &old,
			       &generation);
	if (ret) {
		sep_gl_demote(sep, request->op, ns, ret);
		*done = SEP_GL_DONE_FAILED;
		return SEP_XART_RESULT_EIO;
	}
	*done = SEP_GL_DONE_WROTE;
	dev_info(sep->dev,
		 "xart-gl: wrote op %#x ns %u slot %d (was %d) len %#x generation %llu\n",
		 request->op, ns, target, old, request->len, generation);
	return SEP_XART_RESULT_OK;
}

/*
 * Serve one request from the iOS gigalocker.
 *
 * A GET is answered with what the file holds: 17 zero bytes and the record
 * for a main GET, the bare payload for a locker GET, and AppleSEPXART's "not
 * found" answers when the id is absent (17 zero bytes, length 0).  sepOS
 * aborts on a main GET that comes back with an error or with fewer than 17
 * bytes, so a GET that cannot be served correctly is not answered at all and
 * the responder stops for this boot.
 *
 * In read-only mode, and after a failed write, a SAVE or a locker DELETE is
 * refused with EROFS.  sepOS then keeps its previous record and does not roll
 * its nonce, so the store on disk stays the one that opens.  iOS panics on a
 * SAVE whose CRC is wrong; answer EINVAL.
 *
 * In read-write mode they are carried out by sep_gl_serve_write(), and the
 * answer is sent only after its last flush: sepOS rolls its nonce when it
 * sees result 0, and a record that is not on the disk by then is lost.
 *
 * No payload byte and no locker UUID is logged.
 */
static void sep_xart_gl_work(struct sep_a9 *sep)
{
	enum sep_gl_done done = SEP_GL_DONE_NOTHING;
	struct sep_xart_word request = { };
	const struct sep_gl_hdr *hdr = NULL;
	u8 uuid[SEP_GL_UUID_LEN] = { };
	struct sep_ep *e;
	u8 *buf = sep->gl_slot_buf;
	u32 before, generation;
	u16 reply_len = 0, served_len = 0, saved_len;
	u8 result = SEP_XART_RESULT_OK, ns;
	bool get, locker_get, writes, rw, crc_ok = true, committed = false;
	bool save_refused = false;
	int slot = -1, ret = 0;

	/* Outside lock, and held until the buffers are cleared again. */
	mutex_lock(&sep->gl_io_lock);
	mutex_lock(&sep->lock);
	if (!sep->xart_pending || sep->xart_stopped) {
		mutex_unlock(&sep->lock);
		mutex_unlock(&sep->gl_io_lock);
		return;
	}
	sep_xart_unpack(sep->xart_request, &request);
	ns = request.flags & 1;
	generation = sep->xart_pending_generation;
	get = request.op == SEP_XART_OP_GET;
	locker_get = request.op == SEP_XART_OP_GET_LOCKER;
	writes = request.op == SEP_XART_OP_SAVE ||
		 request.op == SEP_XART_OP_SAVE_LOCKER ||
		 request.op == SEP_XART_OP_DEL_LOCKER;
	rw = writes && sep_gl_writable(sep);
	saved_len = sep->gl_served_len[ns];
	if (locker_get || (rw && request.op != SEP_XART_OP_SAVE))
		memcpy(uuid, sep->xart_request_data, SEP_GL_UUID_LEN);
	if (writes && request.op != SEP_XART_OP_DEL_LOCKER)
		crc_ok = sep_xart_crc16(sep->xart_request_data, request.len) ==
			 request.crc;
	/* The receive path bounds every length by SEP_XART_MAX_PAYLOAD. */
	if (rw && crc_ok && request.op != SEP_XART_OP_DEL_LOCKER)
		memcpy(sep->gl_req_buf, sep->xart_request_data, request.len);
	memzero_explicit(sep->xart_request_data, SEP_XART_MAX_PAYLOAD);
	sep->xart_request = 0;
	mutex_unlock(&sep->lock);

	if (get || locker_get) {
		u8 type = get ? (ns ? SEP_GL_TYPE_SEP_XART : SEP_GL_TYPE_USER_XART) :
				(ns ? SEP_GL_TYPE_SEP_LOCKER : SEP_GL_TYPE_USER_LOCKER);

		slot = sep_gl_find(sep->gl_table, sep->gl_slots, type,
				   get ? NULL : uuid);
		if (slot >= 0) {
			hdr = &sep->gl_table[slot];
			ret = sep_gl_read_slot(sep, slot);
		} else if (get && (sep->gl_main_lost & BIT(ns))) {
			ret = -ESTALE;
		}
	} else if (!writes) {
		ret = -EOPNOTSUPP;
	} else if (!rw) {
		done = SEP_GL_DONE_RO;
		result = crc_ok ? SEP_XART_RESULT_EROFS : SEP_XART_RESULT_EINVAL;
	} else {
		result = sep_gl_serve_write(sep, &request, ns, uuid, crc_ok,
					    saved_len, &done);
	}

	if (!ret && (get || locker_get)) {
		mutex_lock(&sep->lock);
		e = &sep->eps[sep->xart_ep];
		if (!e->send) {
			ret = -ENODEV;
		} else if (get) {
			reply_len = sep_xart_frame_get(e->send, e->send_len,
					hdr ? buf + SEP_GL_HDR_LEN : NULL,
					hdr ? hdr->size : 0, hdr);
			if (reply_len < SEP_XART_PREFIX_LEN)
				ret = -EOVERFLOW;
			else if (hdr)
				served_len = hdr->size;
		} else if (hdr && hdr->size > e->send_len) {
			ret = -EOVERFLOW;
		} else if (hdr) {
			reply_len = hdr->size;
			memcpy(e->send, buf + SEP_GL_HDR_LEN, reply_len);
		}
		if (!ret && reply_len)
			dcache_clean_poc((unsigned long)e->send,
					 (unsigned long)e->send + reply_len);
		mutex_unlock(&sep->lock);
	}

	/* Everything a write asked for is on the disk and flushed by now. */
	if (!ret) {
		before = readl(sep->mbox + SEP_MBOX_SND_STS);
		ret = sep_xart_commit_response(sep,
				sep_xart_response(&request, result, reply_len),
				generation);
		committed = !ret;
		if (!ret)
			ret = sep_tx_drain(sep, before, "xart-gl response");
	}

	mutex_lock(&sep->lock);
	/* sepOS has the answer by now, whatever became of the responder. */
	if (committed && request.op == SEP_XART_OP_SAVE &&
	    result != SEP_XART_RESULT_OK && !sep->gl_save_refused) {
		sep->gl_save_refused = true;
		save_refused = true;
	}
	if (ret) {
		if (!sep->xart_stopped) {
			if (committed)
				sep_xart_stop_after_commit_locked(sep);
			else
				sep_xart_stop_locked(sep);
		}
	} else if (sep->xart_enabled && !sep->xart_stopped &&
		   sep->xart_pending && sep->xart_generation == generation &&
		   sep->xart_pending_generation == generation) {
		if (writes) {
			if (done == SEP_GL_DONE_RO ||
			    done == SEP_GL_DONE_NO_RECORD)
				sep->gl_refused_saves++;
			else if (done == SEP_GL_DONE_BAD_CRC)
				sep->gl_crc_refused++;
			else if (done == SEP_GL_DONE_WROTE)
				sep->gl_writes++;
			else if (done == SEP_GL_DONE_ABSENT)
				sep->gl_deletes_absent++;
		} else {
			sep->gl_gets_served++;
			if (get) {
				sep->gl_served_len[ns] = served_len;
				if (served_len)
					sep->xart_get_hit++;
				else
					sep->xart_get_miss++;
			}
		}
		sep->xart_pending = false;
		sep->xart_ok++;
	}
	mutex_unlock(&sep->lock);

	if (ret == -ECANCELED)
		dev_info(sep->dev, "xart-gl: responder stopped during op %#x\n",
			 request.op);
	else if (ret)
		dev_err(sep->dev,
			"xart-gl: DEAD: op %#x ns %u not answered (%d, committed=%u); no xART until reboot\n",
			request.op, ns, ret, committed);
	else if (!writes)
		dev_info(sep->dev,
			 "xart-gl: served op %#x ns %u slot %d reply_len %#x\n",
			 request.op, ns, slot, reply_len);
	else if (result != SEP_XART_RESULT_OK && done != SEP_GL_DONE_FAILED)
		dev_warn(sep->dev,
			 "xart-gl: refused op %#x ns %u len %#x result %#x\n",
			 request.op, ns, request.len, result);
	/*
	 * Not writable, and a main SAVE after a main GET that returned a
	 * record: either a client wrote, or sepOS could not open the record
	 * Linux served and made a new one, which rolls the nonce.  Only the
	 * lengths can tell them apart.
	 */
	if (!ret && done == SEP_GL_DONE_RO &&
	    request.op == SEP_XART_OP_SAVE && saved_len)
		dev_err(sep->dev,
			"xart-gl: STOP-SERIES: main SAVE ns %u len %#x after a served record of %#x bytes\n",
			ns, request.len, saved_len);
	if (save_refused) {
		dev_err(sep->dev,
			"xart-gl: a main SAVE of ns %u got result %#x: sepOS may hold no record of that namespace now; no further message to its services in this boot\n",
			ns, result);
		/* SEP_A9_ST_XART_SAVE_REFUSED is set: EPOLLPRI on /dev/sep-a9. */
		wake_up_all(&sep_ctrl_wq);
	}

	memzero_explicit(&request, sizeof(request));
	memzero_explicit(uuid, sizeof(uuid));
	memzero_explicit(buf, SEP_GL_SLOT_SIZE);
	if (sep->gl_req_buf)
		memzero_explicit(sep->gl_req_buf, SEP_XART_MAX_PAYLOAD);
	mutex_unlock(&sep->gl_io_lock);
}

static void sep_xart_work(struct work_struct *work)
{
	bool store_changed = false;
	struct sep_a9 *sep = container_of(work, struct sep_a9, xart_work);
	struct sep_xart_word request = { };
	struct sep_ep *e = NULL;
	u8 *scratch;
	u8 ns = 0;
	u16 reply_len = 0;
	u32 before = 0, generation = 0;
	u64 raw = 0;
	bool get = false, save = false, committed = false;
	bool locker = false;
	int ret = 0;

	/* Constant once the responder runs: the RAM store below is never used. */
	if (sep->gl_mode != SEP_GL_OFF) {
		sep_xart_gl_work(sep);
		return;
	}

	scratch = kvzalloc(SEP_XART_OOL_SIZE, GFP_KERNEL);
	if (!scratch) {
		mutex_lock(&sep->lock);
		if (sep->xart_pending)
			sep_xart_stop_locked(sep);
		mutex_unlock(&sep->lock);
		return;
	}

	/* No cfg_lock here: SBIO and keystore senders hold it while sepOS calls xART. */
	mutex_lock(&sep->lock);
	if (!sep->xart_pending || sep->xart_stopped) {
		goto out_locked;
	}
	raw = sep->xart_request;
	sep_xart_unpack(raw, &request);
	ns = request.flags & 1;
	generation = sep->xart_pending_generation;
	e = &sep->eps[sep->xart_ep];
	get = request.op == SEP_XART_OP_GET;
	save = request.op == SEP_XART_OP_SAVE;
	if (get) {
		reply_len = sep_xart_frame_get(scratch, SEP_XART_OOL_SIZE,
					sep->xart_record[ns],
					sep->xart_record_len[ns],
					sep->xart_record_valid[ns]);
		if (!reply_len)
			ret = -EOVERFLOW;
		else if (!e->send || reply_len > e->send_len)
			ret = -ENODEV;
		else {
			memcpy(e->send, scratch, reply_len);
			dcache_clean_poc((unsigned long)e->send,
					 (unsigned long)e->send + reply_len);
		}
	} else if (save) {
		memcpy(scratch, sep->xart_request_data, request.len);
	} else if (request.op == SEP_XART_OP_GET_LOCKER ||
		   request.op == SEP_XART_OP_SAVE_LOCKER ||
		   request.op == SEP_XART_OP_DEL_LOCKER) {
		int slot = -1, free_slot = -1;
		unsigned int i;

		locker = true;
		memcpy(scratch, sep->xart_request_data, request.len);
		for (i = 0; i < ARRAY_SIZE(sep->xart_locker); i++) {
			if (!sep->xart_locker[i].used) {
				if (free_slot < 0)
					free_slot = i;
			} else if (sep->xart_locker[i].ns == ns &&
				   !memcmp(sep->xart_locker[i].uuid, scratch, 16)) {
				slot = i;
			}
		}
		if (request.op == SEP_XART_OP_SAVE_LOCKER &&
		    sep_xart_crc16(scratch, request.len) != request.crc) {
			ret = -EBADMSG;
		} else if (request.op == SEP_XART_OP_GET_LOCKER) {
			/* AppleSEPXART: found -> data at send OOL offset 0; not found -> length 0. */
			if (slot >= 0 && sep->xart_locker[slot].len <= e->send_len) {
				reply_len = sep->xart_locker[slot].len;
				if (reply_len) {
					memcpy(e->send, sep->xart_locker[slot].data, reply_len);
					dcache_clean_poc((unsigned long)e->send,
							 (unsigned long)e->send + reply_len);
				}
			}
		} else if (request.op == SEP_XART_OP_SAVE_LOCKER) {
			u8 *copy = kmemdup(scratch + 16, request.len - 16 ?: 1, GFP_KERNEL);

			if (slot < 0)
				slot = free_slot;
			if (!copy || slot < 0) {
				kfree(copy);
				ret = -ENOSPC;
			} else {
				kfree_sensitive(sep->xart_locker[slot].data);
				sep->xart_locker[slot].data = copy;
				sep->xart_locker[slot].len = request.len - 16;
				sep->xart_locker[slot].ns = ns;
				memcpy(sep->xart_locker[slot].uuid, scratch, 16);
				sep->xart_locker[slot].used = true;
			}
		} else if (slot >= 0) {
			kfree_sensitive(sep->xart_locker[slot].data);
			memset(&sep->xart_locker[slot], 0, sizeof(sep->xart_locker[slot]));
		}
		dev_info(sep->dev, "xart-ram: locker op %#x ns %u len %#x: slot %d reply_len %#x ret %d\n",
			 request.op, ns, request.len, slot, reply_len, ret);
	} else {
		ret = -EOPNOTSUPP;
	}
	mutex_unlock(&sep->lock);

	if (!ret && save) {
		if (sep_xart_crc16(scratch, request.len) != request.crc)
			ret = -EBADMSG;
	}

	/*
	 * Wipe the shared receive buffer before sending the response so the
	 * SEP cannot race by writing its next request into e->recv.
	 */
	if (e && (save || locker) && e->recv) {
		memzero_explicit(e->recv, e->recv_len);
		dcache_clean_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + e->recv_len);
	}

	if (!ret) {
		before = readl(sep->mbox + SEP_MBOX_SND_STS);
		ret = sep_xart_commit_response(sep,
				sep_xart_response(&request, SEP_XART_RESULT_OK,
						  reply_len), generation);
		committed = !ret;
		if (!ret)
			ret = sep_tx_drain(sep, before, "xart-ram response");
	}

	mutex_lock(&sep->lock);
	if (ret) {
		if (!sep->xart_stopped) {
			if (committed)
				sep_xart_stop_after_commit_locked(sep);
			else
				sep_xart_stop_locked(sep);
		}
	} else if (sep->xart_enabled && !sep->xart_stopped &&
		   sep->xart_pending && sep->xart_generation == generation &&
		   sep->xart_pending_generation == generation) {
		if (locker) {
			sep->xart_locker_ops++;
		} else if (save) {
			memzero_explicit(sep->xart_record[ns],
					 SEP_XART_MAX_PAYLOAD);
			memcpy(sep->xart_record[ns], scratch, request.len);
			sep->xart_record_len[ns] = request.len;
			sep->xart_record_valid[ns] = true;
			sep->xart_saved_len = request.len;
			if (ns)
				sep->xart_save_sep++;
			else
				sep->xart_save_user++;
			sep->xart_phase = SEP_XART_EXPECT_HIT;
		} else if (!sep->xart_record_valid[ns]) {
			sep->xart_get_miss++;
			sep->xart_flow_ns = ns;
		} else {
			/* Boot-lifetime service: a hit does not end the responder. */
			sep->xart_final_len = reply_len;
			sep->xart_final_verified = true;
			sep->xart_get_hit++;
		}
		if (sep->xart_enabled) {
			sep->xart_pending = false;
			sep->xart_ok++;
		}
	}
	memzero_explicit(sep->xart_request_data, SEP_XART_MAX_PAYLOAD);
	sep->xart_request = 0;
	/* The store changed: a record was saved, or a locker was saved or deleted. */
	store_changed = !ret && (save || (locker && request.op != SEP_XART_OP_GET_LOCKER));
out_locked:
	mutex_unlock(&sep->lock);
	/*
	 * sepOS changes its lockers during every boot, and a store copy from before a change is
	 * refused on the next boot.  Tell userspace to write the store back now (udev rule on
	 * SEP_XART_DIRTY=1).  The reply has already gone out: a power cut in between loses the change.
	 */
	if (store_changed)
		sep_bio_event("SEP_XART_DIRTY=1");

	if (e && get && ret && !committed && e->send) {
		memzero_explicit(e->send, e->send_len);
		dcache_clean_poc((unsigned long)e->send,
				 (unsigned long)e->send + e->send_len);
	}
	if (ret && ret != -ECANCELED)
		dev_warn(sep->dev,
			 "xart-ram: stopped; request not acknowledged (%d, committed=%u)\n",
			 ret, committed);
	memzero_explicit(&request, sizeof(request));
	memzero_explicit(&raw, sizeof(raw));
	memzero_explicit(scratch, SEP_XART_OOL_SIZE);
	kvfree(scratch);
}

/*
 * Publish an endpoint's OOL buffers through 'cntl' (endpoint 0, the target
 * endpoint in param): send size (0x04), send address (0x02), receive size
 * (0x05), receive address (0x03). Sizes in bytes, addresses as PA >> 12, as
 * AppleSEPManager::setSendOOLBuffer/setReceiveOOLBuffer do.
 */
static int sep_arts_wait_pending(struct sep_a9 *sep);

static int sep_ool_post_recv_addr(struct sep_a9 *sep, u8 ep, struct sep_ep *e)
{
	u64 msg = SEP_MSG(0, 0, SEP_OP_SET_RECV_ADDR, ep, e->recv_pa >> 12);
	u32 sts;
	int ret;

	if (!sep->running)
		return -ENXIO;
	if (sep_arts_save_gates_traffic(&sep->arts_save))
		return -ESHUTDOWN;

	mutex_lock(&sep->tx_lock);
	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 !(sts & SEP_MBOX_STS_FULL), 100,
				 SEP_TX_TIMEOUT_US);
	if (ret) {
		sep->tx_busy++;
		dev_warn(sep->dev,
			 "tx FIFO full (snd_sts=%#x), message not sent\n", sts);
		mutex_unlock(&sep->tx_lock);
		return -EBUSY;
	}
	mutex_lock(&sep->lock);
	if (sep_arts_save_gates_traffic(&sep->arts_save)) {
		mutex_unlock(&sep->lock);
		mutex_unlock(&sep->tx_lock);
		return -ESHUTDOWN;
	}
	e->recv_posted = true;
	writeq(msg, sep->mbox + SEP_MBOX_SND);
	mb();
	sep->tx_count++;
	mutex_unlock(&sep->lock);
	mutex_unlock(&sep->tx_lock);
	return 0;
}

static int sep_ool_publish(struct sep_a9 *sep, u8 ep, struct sep_ep *e,
			   bool *sent_any)
{
	int ret;

	*sent_any = false;
	ret = sep_send_raw(sep, 0, 0, SEP_OP_SET_SEND_SIZE, ep, e->send_len);
	if (ret)
		return ret;
	*sent_any = true;
	ret = sep_send_raw(sep, 0, 0, SEP_OP_SET_SEND_ADDR, ep,
			   e->send_pa >> 12);
	if (!ret)
		ret = sep_send_raw(sep, 0, 0, SEP_OP_SET_RECV_SIZE, ep,
				   e->recv_len);
	if (!ret)
		ret = sep_ool_post_recv_addr(sep, ep, e);
	return ret;
}

static bool sep_ool_size_ok(size_t len, u8 min, u8 max)
{
	return len && IS_ALIGNED(len, SEP_OOL_PAGE) &&
	       len >= (size_t)min * SEP_OOL_PAGE &&
	       len <= (size_t)max * SEP_OOL_PAGE;
}

/*
 * Allocate and publish an endpoint's send and receive buffers, sized within
 * its advertised ranges. Physically contiguous and page aligned: the SEP
 * reads AP DRAM directly (no DART), so the physical address is handed over
 * as-is. The AP->SEP FIFO must be empty before the four control words, and
 * must drain within 1 s after them (-ETIMEDOUT otherwise: stop, no retry).
 * Called with cfg_lock held.
 */
static int sep_ep_alloc(struct sep_a9 *sep, u8 ep, size_t send_len,
			size_t recv_len)
{
	struct sep_ep *e = &sep->eps[ep];
	struct sep_ep adv;
	void *send, *recv;
	bool sent_any = false;
	u32 before;
	int ret;

	if (ep > SEP_EP_CLIENT_MAX)
		return -EINVAL;

	mutex_lock(&sep->lock);
	adv = *e;
	mutex_unlock(&sep->lock);

	if (adv.published)
		return -EBUSY;	/* sepOS keeps the first binding */
	if (adv.publish_broken)
		return -EIO;	/* partial or unconfirmed publish; do not reuse */
	if (!sep_ep_complete(&adv))
		return -ENOENT;	/* no complete advertisement for ep */
	if (!sep_ool_size_ok(send_len, adv.in_min, adv.in_max) ||
	    !sep_ool_size_ok(recv_len, adv.out_min, adv.out_max))
		return -ERANGE;

	ret = sep_arts_wait_pending(sep);
	if (ret)
		return ret;

	/* Words still queued would only pile up behind the new ones. */
	before = readl(sep->mbox + SEP_MBOX_SND_STS);
	if (!(before & SEP_MBOX_STS_EMPTY)) {
		dev_warn(sep->dev, "ep %#04x: AP->SEP FIFO not empty (snd_sts=%#x), OOL not published, nothing sent\n",
			 ep, before);
		return -EBUSY;
	}

	send = alloc_pages_exact(PAGE_ALIGN(send_len), GFP_KERNEL | __GFP_ZERO);
	recv = alloc_pages_exact(PAGE_ALIGN(recv_len), GFP_KERNEL | __GFP_ZERO);
	if (!send || !recv) {
		ret = -ENOMEM;
		goto err_free;
	}

	/*
	 * Write the zeroes back and drop the lines: the SEP must not read
	 * stale data, and no dirty line may later overwrite a SEP write.
	 */
	dcache_clean_inval_poc((unsigned long)send,
			       (unsigned long)send + PAGE_ALIGN(send_len));
	dcache_clean_inval_poc((unsigned long)recv,
			       (unsigned long)recv + PAGE_ALIGN(recv_len));

	mutex_lock(&sep->lock);
	e->send = send;
	e->recv = recv;
	e->send_pa = virt_to_phys(send);
	e->recv_pa = virt_to_phys(recv);
	e->send_len = send_len;
	e->recv_len = recv_len;
	mutex_unlock(&sep->lock);

	ret = sep_ool_publish(sep, ep, e, &sent_any);
	if (ret && !sent_any) {
		mutex_lock(&sep->lock);
		e->send = NULL;
		e->recv = NULL;
		e->send_pa = 0;
		e->recv_pa = 0;
		e->send_len = 0;
		e->recv_len = 0;
		mutex_unlock(&sep->lock);
		dev_warn(sep->dev, "ep %#04x: OOL publish aborted before posting (%d), retryable\n",
			 ep, ret);
		goto err_free;
	}
	/*
	 * Once any control message went out the SEP may hold these addresses,
	 * so the pages are never freed after a partial or unconfirmed publish.
	 * Mark the endpoint published only after the FIFO drains cleanly.
	 */
	if (!ret)
		ret = sep_tx_drain(sep, before, "ool ep %#04x", ep);

	mutex_lock(&sep->lock);
	if (!ret)
		e->published = true;
	else
		e->publish_broken = true;
	mutex_unlock(&sep->lock);

	dev_info(sep->dev, "ep %#04x: OOL send %pa len %#zx recv %pa len %#zx%s\n",
		 ep, &e->send_pa, send_len, &e->recv_pa, recv_len,
		 ret ? " (publish failed; endpoint unusable)" : "");
	return ret;

err_free:
	if (send)
		free_pages_exact(send, PAGE_ALIGN(send_len));
	if (recv)
		free_pages_exact(recv, PAGE_ALIGN(recv_len));
	return ret;
}

/*
 * GenericTransfer engine, driver half.
 *
 * Lock order:
 *
 *	cfg_lock -> tx_lock -> sep->lock (xART response, GT chunk/credit, ART SAVE reject)
 *	cfg_lock -> sep->lock (all other configuration/transfer state)
 *
 * cfg_lock is the mailbox-wide GenericTransfer mutex: every transfer entry point
 * holds it for the whole transaction, which is what makes "exactly one
 * transaction per mailbox" true (I1), and gt_active re-checks that invariant
 * from the RX side. The tx_lock -> sep->lock nestings finish FIFO polling
 * before taking sep->lock so RX is never stalled; the nested critical section
 * performs only non-sleeping state checks/staging and one MMIO store. The ART
 * SAVE abort takes sep->lock alone. No path takes cfg_lock while holding either.
 * RX takes sep->lock only: it never sleeps, never allocates, never writes the
 * mailbox, and the only thing it signals is gt_ev.
 *
 * sep->lock, not cfg_lock, owns everything RX can see: gt_active/gt_ep, the
 * transaction fields RX writes, and the gate/quarantine state (gt_quiet_until,
 * gt_dead, gt_tmo, gt_proto, gt_ok, gt_stale). That is why sep_gt_stale() can
 * push the quiet deadline out from the poll path while a debugfs reader is
 * printing it: both hold sep->lock. cfg_lock only serialises whole transfers.
 */

/*
 * XNU wipes both OOL buffers after every transfer: payloads must not
 * linger in a buffer the next command reuses. Clean, never invalidate, so no
 * line of ours is discarded; only called once the transaction is detached
 * and the mailbox drained, so no RX path is reading the receive buffer. A
 * GenericTransfer on the 'arts' endpoint therefore discards a staged IM4M — the
 * two are not used together.
 */
static void sep_gt_wipe(struct sep_ep *e)
{
	if (e->send && e->send_len) {
		memset(e->send, 0, e->send_len);
		dcache_clean_poc((unsigned long)e->send,
				 (unsigned long)e->send + e->send_len);
	}
	if (e->recv && e->recv_len) {
		memset(e->recv, 0, e->recv_len);
		dcache_clean_poc((unsigned long)e->recv,
				 (unsigned long)e->recv + e->recv_len);
	}
}

/*
 * Stage, clean and post one request chunk. Called with cfg_lock held.
 * FIFO polling finishes under tx_lock before taking sep->lock; staging,
 * final RX-state verification and the MMIO doorbell share one sep->lock
 * critical section so RX errors or ART SAVEs cannot race chunk staging.
 */
static int sep_gt_send_chunk(struct sep_a9 *sep, struct sep_ep *e,
			     bool consume_credit)
{
	struct sep_gt_xact *x = &sep->gt;
	u8 tag = 0;
	u16 seq = 0;
	u32 sts, staged;
	int ret;

	if (!sep->running)
		return -ENXIO;

	mutex_lock(&sep->tx_lock);
	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 !(sts & SEP_MBOX_STS_FULL), 100,
				 SEP_TX_TIMEOUT_US);
	if (ret) {
		sep->tx_busy++;
		dev_warn(sep->dev,
			 "tx FIFO full (snd_sts=%#x), message not sent\n", sts);
		mutex_lock(&sep->lock);
		if (!x->err)
			x->err = -EIO;
		mutex_unlock(&sep->lock);
		mutex_unlock(&sep->tx_lock);
		return -EBUSY;
	}

	mutex_lock(&sep->lock);
	if (!sep->gt_active) {
		ret = -ECANCELED;
	} else if (x->err) {
		ret = x->err;
	} else if (x->status) {
		ret = -EIO;
	} else if (x->done) {
		ret = x->n_sent ? 0 : -EPROTO;
	} else if (sep_arts_save_gates_traffic(&sep->arts_save)) {
		ret = -EAGAIN;
	} else if (consume_credit && !x->credit) {
		ret = 0;
	} else {
		staged = sep_gt_xact_stage(x, e->send, e->send_len, &tag, &seq);
		if (!staged) {
			if (!x->err)
				x->err = -EPROTO; /* asked for a chunk with none left */
			ret = x->err;
		} else {
			/* header and payload complete before the doorbell (I2) */
			dcache_clean_poc((unsigned long)e->send,
					 (unsigned long)e->send + staged);
			if (consume_credit)
				x->credit = false;
			writeq(sep_gt_word(sep->gt_ep, tag, x->cmd, seq),
			       sep->mbox + SEP_MBOX_SND);
			mb();
			sep->tx_count++;
			ret = 0;
		}
	}
	mutex_unlock(&sep->lock);
	mutex_unlock(&sep->tx_lock);
	return ret;
}

/*
 * The 0xfe that asks for the next reply chunk. No payload, sequence 0, command
 * echoed, and the previous send header is left in the OOL buffer exactly as XNU
 * leaves it.
 */
static int sep_gt_send_credit(struct sep_a9 *sep)
{
	struct sep_gt_xact *x = &sep->gt;
	u32 sts;
	int ret;

	if (!sep->running)
		return -ENXIO;

	mutex_lock(&sep->tx_lock);
	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 !(sts & SEP_MBOX_STS_FULL), 100,
				 SEP_TX_TIMEOUT_US);
	if (ret) {
		sep->tx_busy++;
		dev_warn(sep->dev,
			 "tx FIFO full (snd_sts=%#x), message not sent\n", sts);
		mutex_lock(&sep->lock);
		if (!x->err)
			x->err = -EIO;
		mutex_unlock(&sep->lock);
		mutex_unlock(&sep->tx_lock);
		return -EBUSY;
	}

	mutex_lock(&sep->lock);
	if (!sep->gt_active) {
		ret = -ECANCELED;
	} else if (x->err) {
		ret = x->err;
	} else if (x->status) {
		ret = -EIO;
	} else if (x->done) {
		ret = 0;
	} else if (sep_arts_save_gates_traffic(&sep->arts_save)) {
		ret = -EAGAIN;
	} else if (!x->want_more) {
		ret = 0;
	} else {
		x->want_more = false;
		writeq(sep_gt_credit_word(sep->gt_ep, x->cmd),
		       sep->mbox + SEP_MBOX_SND);
		mb();
		sep->tx_count++;
		ret = 0;
	}
	mutex_unlock(&sep->lock);
	mutex_unlock(&sep->tx_lock);
	return ret;
}

static int sep_arts_save_abort_locked(struct sep_a9 *sep, u32 expected_gen);

/*
 * Abort a timed-out SAVE generation unless a keeper reply or another
 * disposition already won the race; returning 0 tells the waiter to recheck
 * SAVE state rather than failing with -ETIMEDOUT.
 */
static int sep_arts_save_timeout_abort(struct sep_a9 *sep, u32 expected_gen,
				       const char *where)
{
	int ret = sep_arts_save_abort_locked(sep, expected_gen);

	if (ret == -EALREADY || ret == -ESTALE || ret == -ENODATA)
		return 0;
	dev_err(sep->dev,
		"arts: SAVE %u disposition timed out after %u ms%s, aborted\n",
		expected_gen, SEP_ARTS_SAVE_TIMEOUT_MS, where);
	return -ETIMEDOUT;
}

/*
 * Wait for a pending ART SAVE disposition bounded from the SAVE arrival
 * timestamp. On timeout, abort that exact generation locally so a dead keeper
 * can never wedge transfers or ioctl locks forever.
 */
static int sep_arts_wait_pending(struct sep_a9 *sep)
{
	if (!sep->soc->arts_save_gate)
		return 0;

	for (;;) {
		bool save_wait, aborted;
		ktime_t arrived;
		u32 gen;

		mutex_lock(&sep->lock);
		save_wait = sep_arts_save_blocks_timeout(&sep->arts_save);
		aborted = sep->arts_save.aborted;
		gen = sep->arts_save.count;
		arrived = sep->arts_save_arrived;
		mutex_unlock(&sep->lock);
		if (aborted)
			return -ECANCELED;
		if (!save_wait)
			return 0;
		if (ktime_after(ktime_get(),
				ktime_add_ms(arrived, SEP_ARTS_SAVE_TIMEOUT_MS))) {
			int ret = sep_arts_save_timeout_abort(sep, gen, "");

			if (ret)
				return ret;
			continue;
		}
		if (signal_pending(current))
			return -EINTR;
		msleep_interruptible(2);
		sep_drain(sep);
	}
}

/*
 * T7000 read-only/volatile SBIO command allowlist: sensor session setup,
 * volatile calibration and read-only match queries do not mutate persistent
 * SEP state or trigger ART SAVEs. Every other SBIO opcode (including enrol
 * 0x03/0x08, delete, catacomb and unknown opcodes) requires explicit
 * xart-no-ios consent.
 */
static bool sep_t7000_sbio_cmd_readonly(u8 cmd)
{
	switch (cmd) {
	case SEP_CMD_SBIO_INIT:
	case 0x01:
	case 0x06:
	case 0x07:
	case 0x09:
	case 0x0b:
	case 0x15:
	case 0x16:
	case 0x17:
	case 0x18:
	case 0x19:
	case 0x1f:
	case 0x21:
	case 0x22:
	case 0x23:
	case 0x25:
	case 0x31:
	case 0x32:
	case 0x42:
	case 0x48:
	case 0x5b:
	case 0x5c:
	case 0x5d:
	case 0x5f:
	case 0x63:
	case 0x65:
	case 0x6a:
		return true;
	default:
		return false;
	}
}

/*
 * Centralized endpoint/command safety policy shared by SKS ioctl and kernel
 * SBIO transfers. allow_readonly_sbio is false for SKS, whose payload byte 0
 * is not an SBIO command byte.
 */
static int sep_ep_policy_check(struct sep_a9 *sep, u8 ep, bool has_cmd, u8 cmd,
			       bool allow_readonly_sbio)
{
	bool is_arts, is_sbio, trusted, conflict;
	int ret = 0;

	mutex_lock(&sep->lock);
	if (ep <= SEP_EP_CLIENT_MAX) {
		struct sep_ep *e = &sep->eps[ep];

		conflict = e->conflict;
		trusted = e->has_name && !e->conflict;
		is_arts = (sep->arts_ep >= 0 && (int)ep == sep->arts_ep) ||
			  e->name == SEP_NAME_ARTS || e->name == SEP_NAME_ARTR;
		is_sbio = (sep->sbio_ep >= 0 && (int)ep == sep->sbio_ep) ||
			  (e->has_name && e->name == SEP_NAME_SBIO);
	} else {
		conflict = false;
		trusted = false;
		is_arts = false;
		is_sbio = false;
	}
	mutex_unlock(&sep->lock);

	if (is_arts)
		return -EOPNOTSUPP;
	if (conflict)
		return -EPROTO;

	if (sep->soc->arts_save_gate && !READ_ONCE(sep->xart_no_ios)) {
		if (!ep)
			return 0;
		if (!trusted)
			return -EPERM;
		if (is_sbio) {
			if (!allow_readonly_sbio || !has_cmd ||
			    !sep_t7000_sbio_cmd_readonly(cmd))
				return -EPERM;
		} else {
			return -EPERM;
		}
	}
	return ret;
}

/*
 * Wait for the next transport event, bounded by the transaction's one absolute
 * deadline. A 2 ms slice with one drain per slice keeps a multi-chunk transfer
 * from depending on the poll cadence; the deadline still ends it.
 *
 * While an ART SAVE awaits disposition, keep draining without consuming gt_ev:
 * returning a chunk credit while the traffic gate is shut would make the next
 * send fail with -ESHUTDOWN after advancing the chunk state. Preserve the
 * remaining transaction budget across the pause, bound the SAVE wait from its
 * arrival timestamp and return -EINTR (never -ERESTARTSYS) on signals since
 * the transaction has already been submitted on the wire.
 */
static int sep_gt_wait(struct sep_a9 *sep, ktime_t *deadline)
{
	struct sep_gt_xact *x = &sep->gt;
	ktime_t remaining = 0;
	bool paused = false;

	for (;;) {
		bool save_wait, aborted, ready;
		ktime_t arrived;
		u32 gen;
		s64 left_ms;
		unsigned long slice;

		mutex_lock(&sep->lock);
		save_wait = sep_arts_save_blocks_timeout(&sep->arts_save);
		aborted = sep->arts_save.aborted;
		gen = sep->arts_save.count;
		arrived = sep->arts_save_arrived;
		ready = !save_wait && !aborted &&
			!sep_arts_save_gates_traffic(&sep->arts_save) &&
			(x->err || x->status || x->done || x->credit ||
			 x->want_more);
		mutex_unlock(&sep->lock);
		if (aborted)
			return -ECANCELED;
		if (save_wait) {
			if (!paused) {
				remaining = ktime_sub(*deadline, ktime_get());
				if (remaining < 0)
					remaining = 0;
				paused = true;
			}
			if (ktime_after(ktime_get(),
					ktime_add_ms(arrived,
						     SEP_ARTS_SAVE_TIMEOUT_MS))) {
				int ret = sep_arts_save_timeout_abort(sep, gen,
								      " in GT wait");

				if (ret)
					return ret;
				continue;
			}
			if (signal_pending(current))
				return -EINTR;
			msleep_interruptible(2);
			sep_drain(sep);
			continue;
		}
		if (paused) {
			/* Disposition time is outside the transaction budget. */
			*deadline = ktime_add(ktime_get(), remaining);
			paused = false;
		}
		if (ready)
			return 0;
		left_ms = ktime_ms_delta(*deadline, ktime_get());
		if (left_ms <= 0)
			return -ETIMEDOUT;
		slice = msecs_to_jiffies(left_ms < 2 ? 1 : 2);
		if (wait_for_completion_timeout(&sep->gt_ev, slice))
			return 0;
		sep_drain(sep);
	}
}

/*
 * One GenericTransfer transaction: the request goes out in as many 0xfc/0xfd
 * chunks as the endpoint's own published send buffer needs, each one only after
 * the SEP asked for it with 0xfe, then the reply arrives the same way with our
 * 0xfe credits in between.
 *
 *	AP:  ep=E tag=0xfc cmd           opener, sequence 0, payload in the OOL
 *	SEP: ep=E tag=0xfe cmd           send the next chunk
 *	AP:  ep=E tag=0xfd cmd           continuation, sequence 1..
 *	SEP: ep=E tag=0xfc / 0xfd cmd    reply chunks, offset = bytes so far
 *	SEP: ep=E tag=0xff op=0          error, status at receive OOL +0x10
 *
 * One absolute deadline and no retries. Sequence is checked only for defensive
 * intra-reply progression; it is not a transaction correlation token. On the
 * wire a late word of an abandoned transaction is indistinguishable from one
 * of the next, which is why the gate and quarantine exist. A terminal ART
 * SAVE abort (sep_arts_save_abort) ends a paused transaction with
 * -ECANCELED. Called with cfg_lock held.
 *
 * Failure classes, and why they are not one class:
 *
 *	-ETIMEDOUT	nothing arrived in time; 2 in a row poison the mailbox
 *	-EIO		the AP->SEP store failed; local, no quiet window
 *	protocol	anything sep_gt_is_protocol_error() accepts, i.e. a frame
 *			we received and could not believe or a state it broke;
 *			quarantine, and 3 in a row poison the mailbox
 *
 * Everything the quarantine protects is decided inside one sep->lock section at
 * the detach below, so a stale word that arrives while this transaction is
 * still detached-or-active can never be classified against the next one.
 */
static int sep_gt_transfer(struct sep_a9 *sep, u8 ep, u8 cmd,
			   const void *in, size_t in_len,
			   void *out, size_t out_cap,
			   size_t *replylen, u32 *status,
			   bool *submitted_out)
{
	struct sep_gt_xact *x = &sep->gt;
	struct sep_ep *e = &sep->eps[ep];
	ktime_t deadline;
	u32 cap_send, cap_recv;
	bool fifo_empty, dead, active;
	bool proto, poisoned, submitted = false;
	s64 quiet_ms = 0;
	int ret;

	*replylen = 0;
	*status = 0;
	if (submitted_out)
		*submitted_out = false;

	if (!sep->running)
		return -ENXIO;		/* unarmed: not one MMIO access either */
	ret = sep_ep_policy_check(sep, ep, true, cmd, true);
	if (ret)
		return ret;
	if (ep > SEP_EP_CLIENT_MAX || !e->published || !e->send || !e->recv)
		return -ENODEV;
	cap_send = sep_gt_cap(e->send_len);
	cap_recv = sep_gt_cap(e->recv_len);
	if (!cap_send || !cap_recv)
		return -ENODEV;
	if (in_len > SEP_GT_MAX_REQUEST ||
	    in_len > (size_t)SEP_GT_MAX_CHUNKS * cap_send)
		return -EMSGSIZE;
	if (in_len && !in)
		return -EINVAL;

	/*
	 * The output contract, checked before a single byte goes out: a buffer
	 * with no capacity and a capacity with no buffer are both caller bugs,
	 * and a command that answers with a body we cannot take must never be
	 * started (XNU: `(out != NULL) == (outlen == NULL)` -> 0xe00002c2).
	 */
	if ((out == NULL) != (out_cap == 0))
		return -EINVAL;

	/*
	 * Flush what is already queued before the gate looks at it: those words
	 * belong to an earlier transaction (or to nobody) and must be counted as
	 * stale now, not mistaken for a reply to this one. If an unsolicited
	 * ART SAVE arrived between transfers, wait for the keeper to answer it.
	 */
	sep_drain(sep);
	ret = sep_arts_wait_pending(sep);
	if (ret)
		return ret;

	fifo_empty = !!(readl(sep->mbox + SEP_MBOX_SND_STS) & SEP_MBOX_STS_EMPTY);
	mutex_lock(&sep->lock);
	if (time_before(jiffies, sep->gt_quiet_until))
		quiet_ms = (s64)jiffies_to_msecs(sep->gt_quiet_until - jiffies);
	dead = sep->gt_dead;
	active = sep->gt_active;
	ret = sep_gt_gate(dead, active, fifo_empty, quiet_ms);
	mutex_unlock(&sep->lock);
	if (ret) {
		dev_warn(sep->dev,
			 "gt: ep %#04x cmd %#x refused: %d (dead=%d active=%d fifo_empty=%d quiet %lld ms)\n",
			 ep, cmd, ret, dead, active, fifo_empty, quiet_ms);
		return ret;
	}

	ret = sep_gt_xact_init(x, cmd, in_len, in, out, out_cap);
	if (ret)
		return ret;
	mutex_lock(&sep->lock);
	reinit_completion(&sep->gt_ev);
	sep->gt_ep = ep;
	if (ep == sep->sbio_ep && cmd == SEP_CMD_SBIO_INIT)
		sep->sbio_init_attempts++;
	sep->gt_active = true;
	mutex_unlock(&sep->lock);

	dev_dbg(sep->dev,
		"gt: ep %#04x cmd %#x request %zu bytes, OOL send %#zx recv %#zx, one deadline of %d ms\n",
		ep, cmd, in_len, e->send_len, e->recv_len, SEP_GT_TIMEOUT_MS);

	for (;;) {
		ret = sep_gt_send_chunk(sep, e, false);
		if (ret != -EAGAIN)
			break;
		ret = sep_arts_wait_pending(sep);
		if (ret)
			goto out;
	}
	if (ret)
		goto out;
	submitted = true;
	deadline = ktime_add_ms(ktime_get(), SEP_GT_TIMEOUT_MS);

	for (;;) {
		bool stop, credit, more, gated;

		ret = sep_gt_wait(sep, &deadline);
		if (ret)
			break;

		/*
		 * Inspect the event under sep->lock and re-arm the completion
		 * before dropping it: RX runs under the same lock, so no word
		 * that arrives between these two steps can be lost. Keep
		 * credit and want_more pending until the doorbell critical
		 * section consumes them so duplicate RX credits during FIFO
		 * polling or an ART SAVE pause still trip -EPROTO.
		 */
		mutex_lock(&sep->lock);
		stop = x->err || x->status || x->done;
		gated = !stop && sep_arts_save_gates_traffic(&sep->arts_save);
		if (gated) {
			mutex_unlock(&sep->lock);
			continue;
		}
		if (x->err)
			ret = x->err;
		else if (x->status)
			ret = -EIO;
		else
			ret = 0;
		credit = !stop && x->credit;
		more = !stop && !credit && x->want_more;
		reinit_completion(&sep->gt_ev);
		mutex_unlock(&sep->lock);

		if (stop)
			break;
		if (credit) {
			ret = sep_gt_send_chunk(sep, e, true);	/* next 0xfd */
			if (ret == -EAGAIN)
				continue;
		} else if (more) {
			ret = sep_gt_send_credit(sep);		/* 0xfe */
			if (ret == -EAGAIN)
				continue;
		} else {
			continue;				/* spurious wake */
		}
		if (ret)
			break;
	}

out:
	/*
	 * Detach atomically: from here on no RX path can reach this transaction,
	 * so nothing that is still on the wire can complete it, and nothing that
	 * arrives later can be classified against the next one. Counters and the
	 * quarantine deadline are updated in the same sep->lock section, because
	 * sep_gt_stale() (RX) restarts the same deadline and the readers
	 * (status, xfer) take the same lock.
	 *
	 * `proto` is the one classification of a received-frame failure: a frame
	 * rejected by the core for its shape, its size or the state it implies is
	 * quarantined exactly like -EPROTO, so an -EMSGSIZE can no longer skip
	 * the quiet window just because its local errno is not -EPROTO.
	 */
	mutex_lock(&sep->lock);
	sep->gt_active = false;
	sep->gt_ep = 0xff;
	proto = sep_gt_is_protocol_error(ret) ||
		sep_gt_is_protocol_error(x->err);
	if (ret == -ETIMEDOUT) {
		sep->gt_quiet_until = jiffies +
				      msecs_to_jiffies(SEP_GT_QUIET_MS);
		if (++sep->gt_tmo >= 2)
			sep->gt_dead = true;
	} else if (proto) {
		sep->gt_quiet_until = jiffies +
				      msecs_to_jiffies(SEP_GT_QUIET_MS);
		if (++sep->gt_proto >= 3)
			sep->gt_dead = true;
	} else if (ret && submitted && ret != -EIO) {
		/* Any abandoned in-flight transaction (e.g. -EINTR/-ECANCELED)
		 * must wait out late wire replies before a new command starts.
		 */
		sep->gt_quiet_until = jiffies +
				      msecs_to_jiffies(SEP_GT_QUIET_MS);
	}
	if (!ret) {
		sep->gt_tmo = 0;
		sep->gt_proto = 0;
		sep->gt_ok++;
	}
	poisoned = sep->gt_dead;
	mutex_unlock(&sep->lock);

	if (submitted_out)
		*submitted_out = submitted;

	if (!ret) {
		*replylen = x->out_done;
	} else {
		*status = x->status;	/* raw; 0x101 is never special-cased */
		if (proto)
			dev_warn(sep->dev,
				 "gt: ep %#04x cmd %#x: abandoned after a frame failure (%d), quarantine %d ms%s\n",
				 ep, cmd, x->err ? x->err : ret, SEP_GT_QUIET_MS,
				 poisoned ? ", mailbox poisoned" : "");
	}

	/* Swallow the words of the abandoned transaction before anything may be
	 * queued behind them, then wipe both buffers. A word that shows up here
	 * is a stale GT word, and sep_gt_stale() pushes the quiet deadline out
	 * again, so the window is 100 ms after the last one and not 100 ms after
	 * the failure.
	 */
	sep_drain(sep);
	sep_gt_wipe(e);
	return ret;
}

/*
 * What the control ioctls and the Touch ID driver may not send while iOS's
 * own xART store is served.  @cmd is the command of a framed transfer, or -1 for
 * a message that is not framed here.
 *
 * 'xars' is the AP-driven side of xART.  Its op 3 resets the nonce and clears
 * the USER record, and op 0x0c with a nonzero byte resets the whole store;
 * either makes iOS's records unreadable.  Linux has no use for the endpoint,
 * so nothing is let through to it.
 *
 * On 'sbio' the commands that enrol, delete or save a template move iOS's
 * fingerprints to keys that iOS does not have.
 *
 * After a main SAVE that was answered with an error nothing is let through
 * to any service.  sepOS goes back to the copy of the record that it took
 * before the change.  For a change that a service asked for that is the
 * record as it was loaded.  But sepOS 14.1 also saves while it loads a
 * record, to drop lockers whose creation was never finished, and the copy it
 * goes back to then was taken before the record was parsed: the namespace is
 * left as if the store held no record.  The next request that stores a locker
 * there makes sepOS create an empty record, and for that it rolls its nonce
 * first.  iOS's record does not open afterwards.  The two cases cannot be
 * told apart from here, and only a service's request can start the second
 * step, so none is passed on.
 *
 * Called under cfg_lock, which the store selection holds too.
 */
static int sep_gl_shared_check(struct sep_a9 *sep, unsigned int ep, int cmd)
{
	bool has_name, save_refused;
	u32 name;

	if (READ_ONCE(sep->gl_mode) == SEP_GL_OFF || ep > SEP_EP_CLIENT_MAX)
		return 0;
	mutex_lock(&sep->lock);
	has_name = sep->eps[ep].has_name;
	name = sep->eps[ep].name;
	save_refused = sep->gl_save_refused;
	mutex_unlock(&sep->lock);
	if (save_refused)
		return -EPERM;
	if (!has_name)
		return 0;
	if (name == SEP_NAME_XARS)
		return -EPERM;
	if (name == SEP_NAME_SBIO &&
	    (cmd < 0 || apple_sep_a9_sbio_changes_templates(cmd)))
		return -EPERM;
	return 0;
}

/* True after a main SAVE of this boot was answered with an error. */
static bool sep_gl_save_refused(struct sep_a9 *sep)
{
	bool refused;

	mutex_lock(&sep->lock);
	refused = sep->gl_save_refused;
	mutex_unlock(&sep->lock);
	return refused;
}

/*
 * Shared mode, write-back.  The fingers are those of iOS, but a caller that
 * also writes the result into the two catacomb files of iOS may delete one
 * and save: iOS then loads what the SEP holds.  The one open sep-bio file
 * asks for it with SEP_BIO_A9_SHARED_WRITEBACK and must keep to the order of
 * iOS's own save: remove, user prepare, user confirm, global prepare, then
 * the global confirm, which is the only step that reaches the xART store.
 * Between the last two the caller writes the files.
 *
 * Written under sep_bio_lock.  The SBIO gate reads it from inside an ioctl
 * on that file, which holds the lock.
 *
 * The file may ask for one enrolment in place of, or after, the removes.
 * That runs in the worker of the Touch ID driver, outside any ioctl: the
 * state says so from before the worker is queued until the worker itself
 * reports the end, which is the one write without the lock.  In this mode
 * the first error ends write-back.
 */
enum sep_bio_wb {
	SEP_BIO_WB_OFF,
	SEP_BIO_WB_ARMED,
	SEP_BIO_WB_DELETED,
	SEP_BIO_WB_USER_PREPARED,
	SEP_BIO_WB_USER_CONFIRMED,
	SEP_BIO_WB_GLOBAL_PREPARED,
	SEP_BIO_WB_ENROLLING,
	SEP_BIO_WB_ENROLLED,
};

static enum sep_bio_wb bio_wb;
/* Armed for an enrolment; read only while bio_wb is not off */
static bool bio_wb_enrol;

bool apple_sep_a9_bio_writeback(void)
{
	return READ_ONCE(bio_wb) != SEP_BIO_WB_OFF;
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_writeback);

bool apple_sep_a9_bio_enrolling(void)
{
	return READ_ONCE(bio_wb) == SEP_BIO_WB_ENROLLING;
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_enrolling);

void apple_sep_a9_bio_enrol_done(bool stored)
{
	/* Not if the file was closed or write-back ended in the meantime */
	cmpxchg(&bio_wb, SEP_BIO_WB_ENROLLING,
		stored ? SEP_BIO_WB_ENROLLED : SEP_BIO_WB_OFF);
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_enrol_done);

/* The SBIO command that the armed file may send at this step, and no other. */
static bool sep_bio_wb_allows(u8 command)
{
	switch (READ_ONCE(bio_wb)) {
	case SEP_BIO_WB_ARMED:
		return command == 0x57;
	case SEP_BIO_WB_DELETED:
		return command == 0x57 || command == 0x6c;
	case SEP_BIO_WB_USER_PREPARED:
	case SEP_BIO_WB_GLOBAL_PREPARED:
		return command == 0x37;
	case SEP_BIO_WB_USER_CONFIRMED:
	case SEP_BIO_WB_ENROLLED:
		return command == 0x6c;
	case SEP_BIO_WB_ENROLLING:
		/* EnrollMode, and the step that stores the template */
		return command == 0x03 || command == 0x08;
	default:
		return false;
	}
}

/*
 * True once this boot serves iOS's own xART store, read-only or read-write.
 * It does not go back to false while the SEP driver is bound.
 */
bool apple_sep_a9_xart_shared(void)
{
	struct sep_a9 *sep = READ_ONCE(sep_a9_instance);

	return sep && READ_ONCE(sep->gl_mode) != SEP_GL_OFF;
}
EXPORT_SYMBOL_GPL(apple_sep_a9_xart_shared);

bool apple_sep_a9_no_ios_consented(void)
{
	return READ_ONCE(sep_a9_no_ios_flag);
}
EXPORT_SYMBOL_GPL(apple_sep_a9_no_ios_consented);

int apple_sep_a9_sbio_transfer_ex(u8 command, const void *input,
				  size_t input_len, void *output,
				  size_t output_capacity, size_t *output_len,
				  u32 *sep_status, bool *submitted)
{
	struct sep_a9 *sep;
	int ep, ret;

	if (submitted)
		*submitted = false;
	if (!output_len || !sep_status)
		return -EINVAL;
	*output_len = 0;
	*sep_status = 0;

	down_read(&sep_ctrl_rwsem);
	sep = sep_a9_instance;
	if (!sep) {
		ret = -ENODEV;
		goto out_rwsem;
	}
	if (READ_ONCE(sep->xart_exclusive)) {
		ret = -EBUSY;
		goto out_rwsem;
	}

	/*
	 * cfg_lock is the mailbox-wide transaction lock.  Read the selected
	 * endpoint and readiness under the RX lock, then keep cfg_lock across the
	 * complete multi-chunk transaction.
	 */
	mutex_lock(&sep->cfg_lock);
	if (sep->xart_exclusive) {
		ret = -EBUSY;
		goto out;
	}
	mutex_lock(&sep->lock);
	ep = sep->sbio_ready ? sep->sbio_ep : -1;
	mutex_unlock(&sep->lock);
	if (ep < 0) {
		ret = -EHOSTDOWN;
		goto out;
	}
	/*
	 * The Touch ID driver refuses these itself; this is the last gate.
	 * Write-back opens it for one command at a time, here only: the debug
	 * files keep the full refusal.  It does not open it after a refused
	 * record save: then nothing is passed on, see sep_gl_shared_check().
	 */
	if (sep_bio_wb_allows(command))
		ret = sep_gl_save_refused(sep) ? -EPERM : 0;
	else
		ret = sep_gl_shared_check(sep, ep, command);
	if (ret)
		goto out;

	ret = sep_gt_transfer(sep, ep, command, input, input_len, output,
			      output_capacity, output_len, sep_status,
			      submitted);
out:
	mutex_unlock(&sep->cfg_lock);
out_rwsem:
	up_read(&sep_ctrl_rwsem);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_a9_sbio_transfer_ex);

int apple_sep_a9_sbio_transfer(u8 command, const void *input, size_t input_len,
			       void *output, size_t output_capacity,
			       size_t *output_len, u32 *sep_status)
{
	return apple_sep_a9_sbio_transfer_ex(command, input, input_len, output,
					     output_capacity, output_len,
					     sep_status, NULL);
}
EXPORT_SYMBOL_GPL(apple_sep_a9_sbio_transfer);

static int sep_sbio_notifications(struct apple_sep_a9_notification *notification,
				  u32 accepted_tags)
{
	struct sep_a9 *sep;
	struct sep_notify *queued;
	int ret = 0;

	if (notification)
		memset(notification, 0, sizeof(*notification));
	/*
	 * Readiness queries (notification == NULL, including 0444 sysfs reads)
	 * must never sleep or abort a pending ART SAVE; active consumers wait.
	 */
	if (notification) {
		down_read(&sep_ctrl_rwsem);
	} else {
		if (!down_read_trylock(&sep_ctrl_rwsem))
			return -EBUSY;
	}
	sep = sep_a9_instance;
	if (!sep) {
		ret = -ENODEV;
		goto out_rwsem;
	}
	if (READ_ONCE(sep->xart_exclusive)) {
		ret = -EBUSY;
		goto out_rwsem;
	}
	if (notification) {
		ret = sep_arts_wait_pending(sep);
		if (ret)
			goto out_rwsem;
		mutex_lock(&sep->lock);
	} else {
		if (!mutex_trylock(&sep->lock)) {
			ret = -EBUSY;
			goto out_rwsem;
		}
	}
	if (sep->xart_exclusive) {
		ret = -EBUSY;
		goto out;
	}
	if (sep->soc->arts_save_gate) {
		if (sep->arts_save.aborted) {
			ret = -ECANCELED;
			goto out;
		}
		if (!notification && sep_arts_save_blocks_timeout(&sep->arts_save)) {
			ret = -EBUSY;
			goto out;
		}
		if (sep_arts_save_gates_traffic(&sep->arts_save)) {
			ret = -ESHUTDOWN;
			goto out;
		}
	}
	if (!sep->sbio_ready || sep->sbio_ep < 0) {
		ret = -EHOSTDOWN;
		goto out;
	}
	/*
	 * Discard any unexpected or malformed tag at the head so an unknown
	 * notification can never wedge readiness queries or consumers.
	 */
	while (sep->notify_count) {
		struct sep_notify *event = &sep->notify[sep->notify_head];
		u8 tag = event->tag;
		bool bad_device_list =
			tag == APPLE_SEP_A9_NOTIFY_DEVICE_LIST &&
			(event->seq != 1 || event->ready || event->len ||
			 event->data || event->ep != sep->sbio_ep ||
			 !sep->sbio_first_select ||
			 sep->sbio_init_attempts != 1 ||
			 (!event->before_init && !event->init_pending));

		if (!bad_device_list && tag < 32 && (accepted_tags & BIT(tag)))
			break;
		dev_warn_ratelimited(sep->dev,
				     "sbio: dropping unexpected notification tag %u\n",
				     tag);
		memset(event, 0, sizeof(*event));
		sep->notify_head = (sep->notify_head + 1) % SEP_NOTIFY_ENTRIES;
		sep->notify_count--;
	}
	if (!notification)
		goto out;
	if (!sep->notify_count) {
		ret = -EAGAIN;
		goto out;
	}

	queued = &sep->notify[sep->notify_head];
	notification->sequence = queued->seq;
	notification->data = queued->data;
	notification->value = queued->len;
	notification->tag = queued->tag;
	sep->notify_consumed[sep_notify_bucket(queued->tag)]++;
	memset(queued, 0, sizeof(*queued));
	sep->notify_head = (sep->notify_head + 1) % SEP_NOTIFY_ENTRIES;
	sep->notify_count--;
out:
	mutex_unlock(&sep->lock);
out_rwsem:
	up_read(&sep_ctrl_rwsem);
	return ret;
}

int apple_sep_a9_sbio_check_notifications(u32 accepted_tags)
{
	return sep_sbio_notifications(NULL, accepted_tags);
}
EXPORT_SYMBOL_GPL(apple_sep_a9_sbio_check_notifications);

int apple_sep_a9_sbio_next_notification(
	struct apple_sep_a9_notification *notification, u32 accepted_tags)
{
	if (!notification)
		return -EINVAL;
	return sep_sbio_notifications(notification, accepted_tags);
}
EXPORT_SYMBOL_GPL(apple_sep_a9_sbio_next_notification);

/* One-way per-boot gate: safe to sample before any contended debugfs lock. */
static bool sep_xart_blocks_unrelated_io(const struct sep_a9 *sep)
{
	return READ_ONCE(sep->xart_exclusive);
}

#define SEP_STATUS_LEN		2048

static ssize_t sep_dbg_status_read(struct file *file, char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct sep_a9 *sep = file->private_data;
	unsigned int i, complete = 0, published = 0;
	u32 gt_ok, gt_stale;
	u32 gl_slots, gl_used, gl_refused_saves, gl_gets_served;
	u32 gl_writes, gl_wipes, gl_deletes, gl_deletes_absent;
	u32 gl_write_errors, gl_flush_errors, gl_verify_errors, gl_crc_refused;
	u64 gl_max_generation;
	bool gt_dead, xart_no_ios, gl_demoted, gl_vwc, gl_fua, gl_save_refused;
	enum sep_gl_mode gl_mode;
	int sbio_ep, sbio_ready;
	char *buf;
	ssize_t ret;

	buf = kzalloc(SEP_STATUS_LEN, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (!mutex_trylock(&sep->lock)) {
		kfree(buf);
		return -EBUSY;
	}
	for (i = 0; i < SEP_EP_COUNT; i++) {
		complete += sep_ep_complete(&sep->eps[i]);
		published += sep->eps[i].published;
	}
	sbio_ep = sep->sbio_ep;
	sbio_ready = sep->sbio_ready;
	gt_ok = sep->gt_ok;
	gt_stale = sep->gt_stale;
	gt_dead = sep->gt_dead;
	xart_no_ios = sep->xart_no_ios;
	gl_mode = sep->gl_mode;
	gl_slots = sep->gl_slots;
	gl_used = sep->gl_used;
	gl_max_generation = sep->gl_max_generation;
	gl_refused_saves = sep->gl_refused_saves;
	gl_gets_served = sep->gl_gets_served;
	gl_demoted = sep->gl_demoted;
	gl_writes = sep->gl_writes;
	gl_wipes = sep->gl_wipes;
	gl_deletes = sep->gl_deletes;
	gl_deletes_absent = sep->gl_deletes_absent;
	gl_write_errors = sep->gl_write_errors;
	gl_flush_errors = sep->gl_flush_errors;
	gl_verify_errors = sep->gl_verify_errors;
	gl_crc_refused = sep->gl_crc_refused;
	gl_vwc = sep->gl_vwc;
	gl_fua = sep->gl_fua;
	gl_save_refused = sep->gl_save_refused;
	mutex_unlock(&sep->lock);

	if (sep->running) {
		u32 rsts = readl(sep->mbox + SEP_MBOX_RECV_STS);
		u32 ssts = readl(sep->mbox + SEP_MBOX_SND_STS);

		ret = scnprintf(buf, SEP_STATUS_LEN,
				"running=1\n"
				"recv_sts=%#x (%s) snd_sts=%#x (%s) en_int=%#x\n",
				rsts, rsts & SEP_MBOX_STS_EMPTY ? "empty" : "pending",
				ssts, sep_fifo_state(ssts),
				readl(sep->mbox + SEP_MBOX_EN_INT));
	} else {
		ret = scnprintf(buf, SEP_STATUS_LEN,
				"running=0 (mailbox untouched)\n");
	}
	ret += scnprintf(buf + ret, SEP_STATUS_LEN - ret,
			 "tx=%llu rx=%llu tx_busy=%llu dropped=%llu log=%u\n"
			 "rx_idle_ms=%u endpoints_complete=%u published=%u\n"
			 "sbio_ep=%d sbio_ready=%d gt_ok=%u gt_stale=%u gt_dead=%d\n"
			 "xart_no_ios=%u gl_mode=%s gl_slots=%u gl_used=%u gl_max_generation=%llu gl_refused_saves=%u gl_gets_served=%u gl_demoted=%u gl_writes=%u gl_wipes=%u gl_deletes=%u gl_deletes_absent=%u gl_write_errors=%u gl_flush_errors=%u gl_verify_errors=%u gl_crc_refused=%u gl_vwc=%u gl_fua=%u gl_save_refused=%u\n",
			 sep->tx_count, sep->rx_count, sep->tx_busy, sep->dropped,
			 sep->log_count,
			 sep->rx_count ? jiffies_to_msecs(jiffies - sep->last_rx) : 0,
			 complete, published, sbio_ep, sbio_ready, gt_ok,
			 gt_stale, gt_dead, xart_no_ios,
			 gl_mode == SEP_GL_OFF ? "off" :
			 gl_mode == SEP_GL_RW && !gl_demoted ? "rw" : "ro",
			 gl_slots, gl_used, gl_max_generation, gl_refused_saves,
			 gl_gets_served, gl_demoted, gl_writes, gl_wipes,
			 gl_deletes, gl_deletes_absent, gl_write_errors,
			 gl_flush_errors, gl_verify_errors, gl_crc_refused,
			 gl_vwc, gl_fua, gl_save_refused);

	ret = simple_read_from_buffer(ubuf, count, ppos, buf, ret);
	kfree(buf);
	return ret;
}

static const struct file_operations sep_dbg_status_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sep_dbg_status_read,
};

static ssize_t sep_dbg_log_read(struct file *file, char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct sep_a9 *sep = file->private_data;
	size_t size = SEP_LOG_ENTRIES * 112;
	unsigned int i;
	char *buf;
	ssize_t len = 0;

	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	buf = kvzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&sep->lock);
	if (sep->xart_exclusive) {
		mutex_unlock(&sep->lock);
		kvfree(buf);
		return -EBUSY;
	}
	for (i = 0; i < sep->log_count; i++) {
		u64 msg = sep->log[(sep->log_head + i) % SEP_LOG_ENTRIES];
		u32 data = SEP_MSG_GET_DATA(msg);
		u8 a, b, c, d;
		char name[5];

		if (sep->eps[SEP_MSG_GET_EP(msg)].has_name &&
		    sep->eps[SEP_MSG_GET_EP(msg)].name == SEP_NAME_XARM)
			len += scnprintf(buf + len, size - len,
					 "ep=%02x tag=%02x op=%02x xart-metadata=<redacted>",
					 SEP_MSG_GET_EP(msg), SEP_MSG_GET_TAG(msg),
					 SEP_MSG_GET_OP(msg));
		else
			len += scnprintf(buf + len, size - len,
					 "ep=%02x tag=%02x op=%02x param=%02x data=%08x",
					 SEP_MSG_GET_EP(msg), SEP_MSG_GET_TAG(msg),
					 SEP_MSG_GET_OP(msg), SEP_MSG_GET_PARAM(msg),
					 data);
		if (SEP_MSG_GET_EP(msg) == SEP_EP_DISCOVERY &&
		    SEP_MSG_GET_OP(msg) == SEP_DISC_NAME &&
		    sep_fourcc(data, name)) {
			len += scnprintf(buf + len, size - len,
					 "  [ep %#04x '%s']",
					 SEP_MSG_GET_PARAM(msg), name);
		} else if (SEP_MSG_GET_EP(msg) == SEP_EP_DISCOVERY &&
			   SEP_MSG_GET_OP(msg) == SEP_DISC_OOL) {
			sep_ool_word(data, &a, &b, &c, &d);
			len += scnprintf(buf + len, size - len,
					 "  [ep %#04x OOL in %u-%u out %u-%u pages]",
					 SEP_MSG_GET_PARAM(msg), a, b, c, d);
		}
		len += scnprintf(buf + len, size - len, "\n");
	}
	mutex_unlock(&sep->lock);

	len = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kvfree(buf);
	return len;
}

static const struct file_operations sep_dbg_log_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sep_dbg_log_read,
};

static const char *sep_ep_state(const struct sep_ep *e)
{
	if (!e->has_ool)
		return "incomplete: no OOL message";
	if (!e->has_name)
		return "incomplete: no name message";
	if (e->publish_broken)
		return "publish failed";
	if (e->published)
		return "published";
	if (!e->in_max && !e->out_max)
		return "complete, no OOL";
	return "complete";
}

/* Endpoint table, one line per endpoint the driver knows anything about. */
static ssize_t sep_dbg_endpoints_read(struct file *file, char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct sep_a9 *sep = file->private_data;
	size_t size = SEP_EP_COUNT * 192;
	unsigned int i;
	char *buf;
	ssize_t len = 0;

	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	buf = kvzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	len += scnprintf(buf + len, size - len,
			 "# id   name  in_pages out_pages state\n");
	mutex_lock(&sep->lock);
	if (sep->xart_exclusive) {
		mutex_unlock(&sep->lock);
		kvfree(buf);
		return -EBUSY;
	}
	for (i = 0; i < SEP_EP_COUNT; i++) {
		struct sep_ep *e = &sep->eps[i];
		char name[5] = "-";
		char in[8] = "-", out[8] = "-";

		if (!e->has_name && !e->has_ool)
			continue;
		if (e->has_name && !sep_fourcc(e->name, name))
			snprintf(name, sizeof(name), "????");
		if (e->has_ool) {
			snprintf(in, sizeof(in), "%u-%u", e->in_min, e->in_max);
			snprintf(out, sizeof(out), "%u-%u", e->out_min, e->out_max);
		}
		len += scnprintf(buf + len, size - len,
				 "0x%02x %-5s %-8s %-9s %s",
				 i, name, in, out, sep_ep_state(e));
		if (e->conflict)
			len += scnprintf(buf + len, size - len, " CONFLICT");
		if (sep_ep_complete(e) && !e->published && (e->in_max || e->out_max))
			len += scnprintf(buf + len, size - len,
					 " max_send=%#x max_recv=%#x",
					 e->in_max * SEP_OOL_PAGE,
					 e->out_max * SEP_OOL_PAGE);
		if (e->published)
			len += scnprintf(buf + len, size - len,
					 " send=%pa/%#zx recv=%pa/%#zx",
					 &e->send_pa, e->send_len,
					 &e->recv_pa, e->recv_len);
		len += scnprintf(buf + len, size - len, "\n");
	}
	mutex_unlock(&sep->lock);

	len = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kvfree(buf);
	return len;
}

static const struct file_operations sep_dbg_endpoints_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sep_dbg_endpoints_read,
};

static int sep_find_named_ep(struct sep_a9 *sep, u32 name)
{
	unsigned int i;
	int found = -1;

	mutex_lock(&sep->lock);
	for (i = 0; i <= SEP_EP_CLIENT_MAX; i++) {
		if (!sep_ep_complete(&sep->eps[i]) || sep->eps[i].name != name)
			continue;
		if (found >= 0) {
			found = -EEXIST;
			break;
		}
		found = i;
	}
	mutex_unlock(&sep->lock);
	return found;
}

/* Whether SEP_A9_XART_SHARED_SELECT may still select a store.  Under lock. */
static int sep_gl_select_check(struct sep_a9 *sep)
{
	unsigned int i;

	lockdep_assert_held(&sep->lock);
	if (sep->gl_mode != SEP_GL_OFF)
		return -EALREADY;
	if (sep->xart_ran || sep->xart_no_ios ||
	    sep->xart_record_valid[0] || sep->xart_record_valid[1])
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(sep->xart_locker); i++)
		if (sep->xart_locker[i].used)
			return -EBUSY;
	return 0;
}

/*
 * SEP_A9_XART_SHARED_SELECT: select the iOS gigalocker as the store for this
 * boot.  The caller names the block device and where the file lies on it.
 * The file's blocks are found by userspace, which also checks the APFS side
 * (unencrypted volume, no snapshots, one uncloned file in one extent).  The
 * start is in 512-byte sectors from the start of the block device.
 *
 * Every slot is read and checked, with direct I/O so that no page-cache copy
 * of the store stays behind.  The store is accepted only if iOS would find
 * nothing to repair in it, it holds a SEP xART record, and two slots are
 * free.  Otherwise the call fails and nothing changes.
 *
 * Without SEP_A9_XART_SHARED_RW the device is opened for reading only.  With
 * it the device is claimed exclusively for writing, so a mount or a second
 * claimant fails, and more is asked for: a writable partition with 4 KiB
 * logical blocks and a write cache (without one the block layer sends no
 * Flush), a USER xART record next to the SEP one, and a Flush that succeeds.
 * No block is written here.
 *
 * The mode is chosen once per boot.  A second call returns -EALREADY, and
 * read-write is not tried at all once the RAM responder's store is in use.
 */
static int sep_ctrl_xart_shared_select(struct sep_a9 *sep,
				       const struct sep_a9_xart_shared *arg)
{
	struct sep_gl_hdr *table = NULL;
	struct sep_gl_summary sum = { };
	enum sep_gl_fault fault = SEP_GL_OK;
	unsigned long long sector = arg->start_sector, bytes = arg->bytes;
	const char *path = arg->path;
	u8 *slot_buf = NULL, *verify_buf = NULL, *req_buf = NULL;
	bool rw, vwc = false, fua = false;
	struct file *bdev = NULL;
	loff_t start;
	u32 slots, i;
	int ret;

	if (arg->reserved || (arg->flags & ~SEP_A9_XART_SHARED_RW) ||
	    !path[0] || strnlen(path, sizeof(arg->path)) == sizeof(arg->path))
		return -EINVAL;
	rw = arg->flags & SEP_A9_XART_SHARED_RW;
	/* APFS blocks and iOS's own size rule (gl_open) are 4 KiB. */
	if (sector % 8 || sector > (S64_MAX >> 10) || bytes % 0x1000 ||
	    bytes < 2 * SEP_GL_SLOT_SIZE || bytes > SEP_GL_MAX_BYTES)
		return -EINVAL;
	start = (loff_t)sector << 9;
	slots = bytes / SEP_GL_SLOT_SIZE;

	mutex_lock(&sep->cfg_lock);
	/*
	 * Checked again when the store is taken.  Here it keeps a line that
	 * cannot be accepted from opening the device for writing.
	 */
	mutex_lock(&sep->lock);
	ret = sep_gl_select_check(sep);
	mutex_unlock(&sep->lock);
	if (ret == -EALREADY || (rw && ret))
		goto out;

	if (rw)
		bdev = bdev_file_open_by_path(path,
					      BLK_OPEN_READ | BLK_OPEN_WRITE,
					      sep, NULL);
	else
		bdev = bdev_file_open_by_path(path, BLK_OPEN_READ, NULL, NULL);
	if (IS_ERR(bdev)) {
		ret = PTR_ERR(bdev);
		bdev = NULL;
		goto out;
	}
	if (start + bytes > bdev_nr_bytes(file_bdev(bdev))) {
		ret = -ERANGE;
		goto out;
	}
	if (rw) {
		unsigned int lbs = bdev_logical_block_size(file_bdev(bdev));

		if (bdev_read_only(file_bdev(bdev))) {
			ret = -EROFS;
			goto out;
		}
		/* A wipe and a slot must be whole blocks of the device. */
		if (lbs != SEP_GL_BLOCK) {
			dev_warn(sep->dev,
				 "xart-gl: not accepted: logical block size %u\n",
				 lbs);
			ret = -EINVAL;
			goto out;
		}
		/* The block layer then also keeps every write inside it. */
		if (!bdev_is_partition(file_bdev(bdev))) {
			dev_warn(sep->dev,
				 "xart-gl: not accepted: not a partition\n");
			ret = -EINVAL;
			goto out;
		}
		/*
		 * Without a write cache on the queue the block layer completes
		 * a Flush without sending it, and the check below and the one
		 * after every write would show nothing.
		 */
		if (!bdev_write_cache(file_bdev(bdev))) {
			dev_warn(sep->dev,
				 "xart-gl: not accepted: no write cache reported, a Flush would not be sent\n");
			ret = -EOPNOTSUPP;
			goto out;
		}
		verify_buf = sep_gl_alloc_buf();
		req_buf = kzalloc(SEP_XART_MAX_PAYLOAD, GFP_KERNEL);
		if (!verify_buf || !req_buf) {
			ret = -ENOMEM;
			goto out;
		}
	}
	table = kvcalloc(slots, sizeof(*table), GFP_KERNEL);
	slot_buf = sep_gl_alloc_buf();
	if (!table || !slot_buf) {
		ret = -ENOMEM;
		goto out;
	}
	for (i = 0; i < slots && fault == SEP_GL_OK; i++) {
		loff_t pos = start + (loff_t)i * SEP_GL_SLOT_SIZE;
		u32 span;

		ret = sep_gl_read(file_bdev(bdev), pos, slot_buf, SEP_GL_BLOCK);
		if (ret)
			goto out;
		sep_gl_unpack(slot_buf, &table[i]);
		fault = sep_gl_check_hdr(&table[i]);
		if (fault != SEP_GL_OK || table[i].type == SEP_GL_TYPE_FREE)
			continue;
		span = sep_gl_record_span(table[i].size);
		if (span > SEP_GL_BLOCK) {
			ret = sep_gl_read(file_bdev(bdev), pos + SEP_GL_BLOCK,
					  slot_buf + SEP_GL_BLOCK,
					  span - SEP_GL_BLOCK);
			if (ret)
				goto out;
		}
		fault = sep_gl_check_payload(&table[i],
					     slot_buf + SEP_GL_HDR_LEN);
	}
	if (fault != SEP_GL_OK)
		sum.fault_slot = i - 1;
	else
		fault = sep_gl_check_table(table, slots, &sum);
	if (fault == SEP_GL_OK && rw) {
		fault = sep_gl_check_rw(table, slots);
		sum.fault_slot = 0;
	}
	if (fault != SEP_GL_OK) {
		dev_warn(sep->dev, "xart-gl: not accepted: %s (slot %u)\n",
			 sep_gl_fault_name(fault), sum.fault_slot);
		ret = -EUCLEAN;
		goto out;
	}
	if (rw) {
		/* With nothing to flush this is harmless; it must work later. */
		ret = blkdev_issue_flush(file_bdev(bdev));
		if (ret) {
			dev_warn(sep->dev,
				 "xart-gl: not accepted: flush failed (%d)\n",
				 ret);
			ret = -EIO;
			goto out;
		}
		vwc = bdev_write_cache(file_bdev(bdev));
		fua = bdev_fua(file_bdev(bdev));
	}
	/* Before the worker can see the buffer: it must never be cleared later. */
	memzero_explicit(slot_buf, SEP_GL_SLOT_SIZE);

	mutex_lock(&sep->lock);
	ret = sep_gl_select_check(sep);
	if (!ret) {
		sep->gl_bdev = bdev;
		sep->gl_start = start;
		sep->gl_end = start + (loff_t)slots * SEP_GL_SLOT_SIZE;
		sep->gl_slots = slots;
		sep->gl_used = sum.used;
		sep->gl_max_generation = sum.max_generation;
		sep->gl_table = table;
		/* From here on the worker's, under gl_io_lock. */
		sep->gl_slot_buf = slot_buf;
		sep->gl_verify_buf = verify_buf;
		sep->gl_req_buf = req_buf;
		sep->gl_vwc = vwc;
		sep->gl_fua = fua;
		WRITE_ONCE(sep->gl_mode, rw ? SEP_GL_RW : SEP_GL_RO);
		bdev = NULL;
		table = NULL;
		slot_buf = NULL;
		verify_buf = NULL;
		req_buf = NULL;
	}
	mutex_unlock(&sep->lock);
	if (!ret && rw)
		dev_info(sep->dev,
			 "xart-gl: read-write iOS store accepted: %u slots, %u used, max generation %llu, vwc=%u fua=%u\n",
			 slots, sum.used, sum.max_generation, vwc, fua);
	else if (!ret)
		dev_info(sep->dev,
			 "xart-gl: read-only iOS store accepted: %u slots, %u used, max generation %llu\n",
			 slots, sum.used, sum.max_generation);
out:
	mutex_unlock(&sep->cfg_lock);
	sep_gl_free_buf(slot_buf);
	sep_gl_free_buf(verify_buf);
	kfree(req_buf);
	kvfree(table);
	if (bdev)
		bdev_fput(bdev);
	return ret;
}
static int sep_arts_manifest_start(struct sep_a9 *sep)
{
	struct sep_ep *e;
	unsigned long left;
	u16 der_content;
	u32 before;
	int ep, ret;

	if (!sep->running)
		return -ENXIO;
	if (sep->arts_ran)
		return -EALREADY;
	ep = sep_find_named_ep(sep, SEP_NAME_ARTS);
	if (ep < 0)
		return ep == -1 ? -ENOENT : ep;
	ret = sep_gl_shared_check(sep, ep, -1);
	if (ret)
		return ret;
	e = &sep->eps[ep];
	if (!e->published || !e->send || e->send_len != SEP_ARTS_OOL_SIZE)
		return -ENODEV;
	if (sep->arts_manifest_len < SEP_ARTS_DER_MIN)
		return -ENODATA;
	if (((u8 *)e->send)[0] != 0x30 || ((u8 *)e->send)[1] != 0x82 ||
	    memcmp(e->send + 4, "\x16\x04IM4M", 6))
		return -EBADMSG;
	der_content = get_unaligned_be16(e->send + 2);
	if ((size_t)der_content + 4 != sep->arts_manifest_len)
		return -EMSGSIZE;

	before = readl(sep->mbox + SEP_MBOX_SND_STS);
	if (!(before & SEP_MBOX_STS_EMPTY))
		return -EBUSY;

	/* This request is one-shot even on timeout: never resend in this boot. */
	sep->arts_ran = true;
	sep->arts_ep = ep;
	sep->arts_reply_tag = 0;
	sep->arts_reply_op = 0;
	sep->arts_reply_param = 0xff;
	sep->arts_reply_data = 0;
	sep->arts_reply_raw = 0;
	sep->arts_reply_us = 0;
	sep->arts_ret = 0;
	sep->arts_result = SEP_ARTS_WAITING;
	reinit_completion(&sep->arts_done);
	mutex_lock(&sep->lock);
	sep->arts_waiting = true;
	mutex_unlock(&sep->lock);
	dcache_clean_poc((unsigned long)e->send,
			 (unsigned long)e->send + sep->arts_manifest_len);

	dev_info(sep->dev, "arts ep %#04x: sending MANIFEST tag=%#x op=%#x, IM4M %#zx bytes\n",
		 ep, SEP_ARTS_TAG, SEP_ARTS_OP_MANIFEST,
		 sep->arts_manifest_len);
	sep->arts_t0 = ktime_get();
	ret = sep_send_raw(sep, ep, SEP_ARTS_TAG, SEP_ARTS_OP_MANIFEST, 0, 0);
	if (!ret)
		ret = sep_tx_drain(sep, before, "arts MANIFEST");
	if (ret)
		goto cancel;

	left = wait_for_completion_timeout(&sep->arts_done,
					   msecs_to_jiffies(SEP_ARTS_TIMEOUT_MS));
	if (!left) {
		ret = -ETIMEDOUT;
		sep->arts_result = SEP_ARTS_TIMEOUT;
		goto cancel;
	}

	ret = sep->arts_reply_param ? -EIO : 0;
	sep->arts_ret = ret;
	dev_info(sep->dev, "arts ep %#04x: MANIFEST reply raw=%016llx param=%#x data=%#x after %lld us: %s\n",
		 ep, sep->arts_reply_raw, sep->arts_reply_param,
		 sep->arts_reply_data, sep->arts_reply_us,
		 ret ? "SEP rejected" : "success");
	return ret;

cancel:
	mutex_lock(&sep->lock);
	sep->arts_waiting = false;
	mutex_unlock(&sep->lock);
	sep->arts_ret = ret;
	dev_warn(sep->dev, "arts ep %#04x: MANIFEST stopped: %d (no retry in this boot)\n",
		 ep, ret);
	return ret;
}

/*
 * One-shot ART_LOAD (tag 2, op 2) staging the same ART DER the ROM already
 * received through boot-art. AppleSEPARTStorageService sends it right after
 * a successful MANIFEST; sepOS holds sbio, sks and sse back until the arts
 * service has both the manifest and the ART.
 * Uses the ART copy kept from the boot-art write; stages nothing new.
 */
static int sep_arts_load_start(struct sep_a9 *sep)
{
	struct sep_ep *e;
	unsigned long left;
	u32 before;
	int ep, ret;

	if (!sep->running)
		return -ENXIO;
	if (sep->arts_load_ran)
		return -EALREADY;
	if (!sep->arts_ran)
		return -ENODATA;
	if (sep->arts_ret)
		return -EPROTO;
	if (!sep->art_size)
		return -ENODATA;
	ep = sep_find_named_ep(sep, SEP_NAME_ARTS);
	if (ep < 0)
		return ep == -1 ? -ENOENT : ep;
	ret = sep_gl_shared_check(sep, ep, -1);
	if (ret)
		return ret;
	e = &sep->eps[ep];
	if (!e->published || !e->send || e->send_len != SEP_ARTS_OOL_SIZE)
		return -ENODEV;

	before = readl(sep->mbox + SEP_MBOX_SND_STS);
	if (!(before & SEP_MBOX_STS_EMPTY))
		return -EBUSY;

	/* This request is one-shot even on timeout: never resend in this boot. */
	sep->arts_load_ran = true;
	sep->arts_load_reply_param = 0xff;
	sep->arts_load_reply_raw = 0;
	sep->arts_load_reply_us = 0;
	sep->arts_load_ret = 0;
	sep->arts_load_result = SEP_ARTS_WAITING;
	reinit_completion(&sep->arts_load_done);
	mutex_lock(&sep->lock);
	sep->arts_load_waiting = true;
	mutex_unlock(&sep->lock);
	memset(e->send, 0, e->send_len);
	memcpy(e->send, sep->art, sep->art_size);
	dcache_clean_poc((unsigned long)e->send,
			 (unsigned long)e->send + e->send_len);

	dev_info(sep->dev,
		 "arts ep %#04x: sending ART_LOAD tag=%#x op=%#x, ART %zu bytes\n",
		 ep, SEP_ARTS_TAG_LOAD, SEP_ARTS_OP_LOAD, sep->art_size);
	sep->arts_load_t0 = ktime_get();
	ret = sep_send_raw(sep, ep, SEP_ARTS_TAG_LOAD, SEP_ARTS_OP_LOAD, 0, 0);
	if (!ret)
		ret = sep_tx_drain(sep, before, "arts ART_LOAD");
	if (ret)
		goto cancel;

	left = wait_for_completion_timeout(&sep->arts_load_done,
					   msecs_to_jiffies(SEP_ARTS_TIMEOUT_MS));
	if (!left) {
		ret = -ETIMEDOUT;
		sep->arts_load_result = SEP_ARTS_TIMEOUT;
		goto cancel;
	}

	ret = sep->arts_load_reply_param ? -EIO : 0;
	sep->arts_load_ret = ret;
	dev_info(sep->dev,
		 "arts ep %#04x: ART_LOAD reply raw=%016llx param=%#x after %lld us: %s\n",
		 ep, sep->arts_load_reply_raw, sep->arts_load_reply_param,
		 sep->arts_load_reply_us, ret ? "SEP rejected" : "success");
	return ret;

cancel:
	mutex_lock(&sep->lock);
	sep->arts_load_waiting = false;
	mutex_unlock(&sep->lock);
	sep->arts_load_ret = ret;
	dev_warn(sep->dev, "arts ep %#04x: ART_LOAD stopped: %d (no retry in this boot)\n",
		 ep, ret);
	return ret;
}

/*
 * Answer the newest SAVE: "saved N" once userspace has durably stored the ART
 * of request N and read it back, "reject" when it was not persisted. Positive
 * acknowledgement requires xart-no-ios consent. This is deliberately separate
 * from reading it. Once the word is posted the attempt is one-shot even if it
 * does not drain; a full FIFO before the store remains retryable. When no reply
 * can ever be constructed, "abort" is the terminal local disposition: it sends
 * nothing, keeps the captured bytes and fails paused waiters with -ECANCELED.
 */
static int sep_arts_save_answer(struct sep_a9 *sep, u32 saved)
{
	u64 reply = 0;
	u32 sts;
	int ret;

	if (!sep->running)
		return -ENXIO;
	if (saved && !READ_ONCE(sep->xart_no_ios)) {
		dev_warn(sep->dev,
			 "arts: refusing saved %u without xart-no-ios consent\n",
			 saved);
		return -EPERM;
	}

	mutex_lock(&sep->tx_lock);
	mutex_lock(&sep->lock);
	ret = sep_arts_save_prepare_reply(&sep->arts_save, saved, &reply);
	if (ret)
		goto out_unlock_both;
	mutex_unlock(&sep->lock);

	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 !(sts & SEP_MBOX_STS_FULL), 100,
				 SEP_TX_TIMEOUT_US);
	if (ret) {
		sep->tx_busy++;
		ret = -EBUSY;
		goto out_unlock_tx;
	}

	mutex_lock(&sep->lock);
	ret = sep_arts_save_prepare_reply(&sep->arts_save, saved, &reply);
	if (ret) {
		mutex_unlock(&sep->lock);
		goto out_unlock_tx;
	}
	sep_arts_save_mark_reply_sent(&sep->arts_save, saved);
	writeq(reply, sep->mbox + SEP_MBOX_SND);
	mb();
	sep->tx_count++;
	mutex_unlock(&sep->lock);
	ret = readl_poll_timeout(sep->mbox + SEP_MBOX_SND_STS, sts,
				 sts & SEP_MBOX_STS_EMPTY, 100,
				 SEP_DRAIN_TIMEOUT_US);
	mutex_unlock(&sep->tx_lock);
	mutex_lock(&sep->lock);
	sep->arts_save.reply_ret = ret;
	mutex_unlock(&sep->lock);
	memzero_explicit(&reply, sizeof(reply));
	return ret;

out_unlock_both:
	mutex_unlock(&sep->lock);
out_unlock_tx:
	mutex_unlock(&sep->tx_lock);
	mutex_lock(&sep->lock);
	if (sep->arts_save.pending && ret != -EALREADY)
		sep->arts_save.reply_ret = ret;
	mutex_unlock(&sep->lock);
	memzero_explicit(&reply, sizeof(reply));
	return ret;
}

static int sep_arts_save_abort_locked(struct sep_a9 *sep, u32 expected_gen)
{
	int ret;

	mutex_lock(&sep->lock);
	ret = sep_arts_save_abort(&sep->arts_save, expected_gen);
	wake_up_all(&sep_ctrl_wq);
	mutex_unlock(&sep->lock);
	return ret;
}

/*
 * Raw OOL exchange for endpoints that do not use the GenericTransfer header
 * (AppleSEPKeyStore on 'sks'): binary write of
 *	u8 ep, u8 tag, u16 0, request bytes
 * The request bytes go to offset 0 of the published AP->SEP buffer; the
 * message is tag, opcode = an 8-bit sequence number, param 0, data = length
 * in bits 16..31.  The reply is the message on that endpoint with tag | 0x80
 * and the same sequence.  read() returns: u64 reply message, s32 result
 * (0, or a negative errno when no reply arrived), u32 reply length, then that
 * many bytes from offset 0 of the SEP->AP buffer.  The SEP status is the
 * param byte of the reply message.
 */
#define SEP_RAW_TIMEOUT_MS	20000

static int sep_raw_wait(struct sep_a9 *sep)
{
	ktime_t deadline = ktime_add_ms(ktime_get(), SEP_RAW_TIMEOUT_MS);
	ktime_t remaining = 0;
	bool paused = false;

	for (;;) {
		bool save_wait, aborted;
		ktime_t arrived;
		u32 gen;
		s64 left_ms;
		unsigned long slice;

		if (try_wait_for_completion(&sep->raw_done))
			return 0;
		mutex_lock(&sep->lock);
		save_wait = sep_arts_save_blocks_timeout(&sep->arts_save);
		aborted = sep->arts_save.aborted;
		gen = sep->arts_save.count;
		arrived = sep->arts_save_arrived;
		mutex_unlock(&sep->lock);
		if (aborted)
			return -ECANCELED;
		if (save_wait) {
			if (!paused) {
				remaining = ktime_sub(deadline, ktime_get());
				if (remaining < 0)
					remaining = 0;
				paused = true;
			}
			if (ktime_after(ktime_get(),
					ktime_add_ms(arrived,
						     SEP_ARTS_SAVE_TIMEOUT_MS))) {
				int ret = sep_arts_save_timeout_abort(sep, gen,
								      " in rawx wait");

				if (ret)
					return ret;
				continue;
			}
			if (signal_pending(current))
				return -EINTR;
			slice = msecs_to_jiffies(50);
		} else {
			if (paused) {
				/* Disposition time is outside the transaction budget. */
				deadline = ktime_add(ktime_get(), remaining);
				paused = false;
			}
			left_ms = ktime_ms_delta(deadline, ktime_get());
			if (left_ms <= 0)
				return -ETIMEDOUT;
			slice = msecs_to_jiffies(min_t(s64, left_ms, 50));
		}
		if (wait_for_completion_timeout(&sep->raw_done, max(1UL, slice)))
			return 0;
	}
}

static int sep_pwrstate_read(u32 *val);

/*
 * cat fifo: both FIFO status words decoded, the four mask views, the current
 * PMGR word, the last wrapper activation (PMGR word, registers before and
 * after), the last AP->SEP drain check, the read-only probe/arm snapshots and
 * the wake-test verdict. Unarmed, no SEP register is read: only the PMGR word
 * and the recorded values are shown.
 */
static ssize_t sep_dbg_fifo_read(struct file *file, char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct sep_a9 *sep = file->private_data;
	const size_t size = 2048;
	u32 v[SEP_WRAP_NREGS], ps;
	ssize_t len = 0;
	char *buf;
	int ret;

	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	buf = kzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&sep->cfg_lock);
	if (sep->xart_exclusive) {
		mutex_unlock(&sep->cfg_lock);
		kfree(buf);
		return -EBUSY;
	}
	if (sep->running) {
		sep_wrap_snapshot(sep, v);
		len += scnprintf(buf + len, size - len,
				 "running=1\nap->sep snd_sts=%#x (%s)\nsep->ap recv_sts=%#x (%s)\nnow   ",
				 v[4], sep_fifo_state(v[4]),
				 v[5], sep_fifo_state(v[5]));
		len += sep_wrap_print(sep, buf + len, size - len, v);
		len += scnprintf(buf + len, size - len, "\n");
	} else {
		len += scnprintf(buf + len, size - len,
				 "running=0 (mailbox untouched)\n");
	}

	ret = sep_pwrstate_read(&ps);
	if (ret)
		len += scnprintf(buf + len, size - len,
				 "pmgr now: read error %d\n", ret);
	else
		len += scnprintf(buf + len, size - len,
				 "pmgr now=%08x (%s %08x)\n", ps,
				 !sep->soc->handoff ? "unpinned" :
				 ps == sep->soc->handoff ? "handoff" :
				 !((ps ^ sep->soc->handoff) & ~SEP_PS_AUTO_ENABLE) ?
				 "handoff+AUTO" : "NOT handoff",
				 sep->soc->handoff);

	if (sep->armed_once) {
		len += scnprintf(buf + len, size - len,
				 "arm pwrstate=%08x actual=%lx target=%lx\nbefore ",
				 sep->pwrstate,
				 FIELD_GET(SEP_PS_ACTUAL, sep->pwrstate),
				 FIELD_GET(SEP_PS_TARGET, sep->pwrstate));
		len += sep_wrap_print(sep, buf + len, size - len, sep->wrap_before);
		len += scnprintf(buf + len, size - len,
				 "\nrmw%x read=%08x wrote=%08x\nafter  ",
				 sep->soc->regs->outbox_ctl, sep->outbox_read,
				 sep->outbox_read | SEP_WRAP_OUTBOX_EN);
		len += sep_wrap_print(sep, buf + len, size - len, sep->wrap_after);
		len += scnprintf(buf + len, size - len, "\n");
	} else {
		len += scnprintf(buf + len, size - len, "arm: never\n");
	}

	if (sep->drain_what[0])
		len += scnprintf(buf + len, size - len,
				 "drain %s: %s after %lld us, snd_sts %#x -> %#x\n",
				 sep->drain_what,
				 sep->drain_ret ? "FAIL (not drained)" : "pass",
				 sep->drain_us, sep->drain_sts_before,
				 sep->drain_sts_after);
	else
		len += scnprintf(buf + len, size - len, "drain: none yet\n");

	len += scnprintf(buf + len, size - len, "probe      ");
	len += sep_core_print(sep, buf + len, size - len, &sep->probe_snap);
	len += scnprintf(buf + len, size - len, "\narm before ");
	len += sep_core_print(sep, buf + len, size - len, &sep->arm_snap);
	len += scnprintf(buf + len, size - len, "\narm after  ");
	len += sep_core_print(sep, buf + len, size - len, &sep->arm_after_snap);
	len += scnprintf(buf + len, size - len, "\n");
	mutex_unlock(&sep->cfg_lock);

	len = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kfree(buf);
	return len;
}

static const struct file_operations sep_dbg_fifo_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sep_dbg_fifo_read,
};


/* One misc node, one caller, and an optional SPI engine with its own lifetime. */
static DEFINE_MUTEX(sep_bio_lock);
static DECLARE_WAIT_QUEUE_HEAD(sep_bio_wait);
static const struct apple_sep_a9_bio_ops *bio_ops;
static void *bio_priv;
static bool bio_opened, bio_detached, bio_online;

/* Workers can emit an event while release holds sep_bio_lock to drain them. */
static DEFINE_MUTEX(sep_bio_event_lock);
static struct device *bio_event_dev;

static void sep_bio_event(char *variable)
{
	char *env[] = { variable, NULL };

	mutex_lock(&sep_bio_event_lock);
	if (bio_event_dev)
		kobject_uevent_env(&bio_event_dev->kobj, KOBJ_CHANGE, env);
	mutex_unlock(&sep_bio_event_lock);
}

void apple_sep_a9_bio_dirty(void)
{
	sep_bio_event("SEP_BIO_CATACOMB_DIRTY=1");
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_dirty);

void apple_sep_a9_bio_sensor_ready(void)
{
	sep_bio_event("SEP_BIO_SENSOR=1");
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_sensor_ready);

int apple_sep_a9_bio_register(const struct apple_sep_a9_bio_ops *ops, void *priv,
			      wait_queue_head_t **wq)
{
	int ret = 0;

	mutex_lock(&sep_bio_lock);
	if (bio_ops) {
		ret = -EBUSY;
	} else {
		*wq = &sep_bio_wait;
		bio_ops = ops;
		bio_priv = priv;
	}
	mutex_unlock(&sep_bio_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_register);

void apple_sep_a9_bio_unregister(void *priv)
{
	mutex_lock(&sep_bio_lock);
	if (bio_priv == priv) {
		bio_ops->cancel(priv, true);
		bio_ops = NULL;
		bio_priv = NULL;
		bio_detached = bio_opened;
		wake_up_interruptible(&sep_bio_wait);
	}
	mutex_unlock(&sep_bio_lock);
}
EXPORT_SYMBOL_GPL(apple_sep_a9_bio_unregister);

static int sep_bio_open(struct inode *inode, struct file *file)
{
	int ret = 0;

	mutex_lock(&sep_bio_lock);
	if (!bio_online)
		ret = -ENODEV;
	else if (bio_opened)
		ret = -EBUSY;
	else {
		bio_opened = true;
		bio_detached = false;
	}
	mutex_unlock(&sep_bio_lock);
	return ret;
}

static int sep_bio_release(struct inode *inode, struct file *file)
{
	mutex_lock(&sep_bio_lock);
	if (bio_ops && !bio_detached)
		bio_ops->cancel(bio_priv, true);
	WRITE_ONCE(bio_wb, SEP_BIO_WB_OFF);
	bio_opened = false;
	wake_up_interruptible(&sep_bio_wait);
	mutex_unlock(&sep_bio_lock);
	return 0;
}

static __poll_t sep_bio_poll(struct file *file, poll_table *wait)
{
	__poll_t mask = 0;

	poll_wait(file, &sep_bio_wait, wait);
	mutex_lock(&sep_bio_lock);
	if (bio_detached || !bio_online)
		mask = EPOLLERR | EPOLLHUP;
	else if (bio_ops && bio_ops->ready(bio_priv))
		mask = EPOLLIN | EPOLLRDNORM;
	mutex_unlock(&sep_bio_lock);
	return mask;
}

static int sep_bio_blob(unsigned int cmd, struct sep_bio_a9_blob *req)
{
	void __user *user = u64_to_user_ptr(req->data);
	bool load = cmd == SEP_BIO_A9_CATACOMB_LOAD;
	size_t size;
	void *buf;
	int ret;

	/* LOAD has no kind selector. On single-user stores (T8010/T7000) the
	 * empty global blob is represented solely by its length, with no
	 * userspace pointer.
	 */
	if (load && !req->length && !req->kind &&
	    READ_ONCE(sep_a9_single_user_store))
		return bio_ops->blob(bio_priv, cmd, req->kind, NULL, &req->length);
	if (load && (req->kind || req->length < 0x40 ||
		     req->length > SEP_BIO_A9_LOAD_MAX))
		return -EINVAL;
	if (!load && req->kind > SEP_BIO_A9_GLOBAL)
		return -EINVAL;
	if (cmd == SEP_BIO_A9_CATACOMB_PREPARE_SIZED) {
		if (req->length < SEP_BIO_A9_BLOB_MAX ||
		    req->length > SEP_BIO_A9_LOAD_MAX)
			return -EINVAL;
		cmd = SEP_BIO_A9_CATACOMB_PREPARE;
	} else if (!load) {
		/* The size of the buffer that the caller of old has */
		req->length = SEP_BIO_A9_BLOB_MAX;
	}
	size = req->length;
	buf = kvmalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (load && copy_from_user(buf, user, req->length))
		ret = -EFAULT;
	else {
		ret = bio_ops->blob(bio_priv, cmd, req->kind, buf, &req->length);
		if (!ret && !load && req->length > size)
			ret = -EPROTO;
		if (!ret && !load && copy_to_user(user, buf, req->length))
			ret = -EFAULT;
	}
	kvfree_sensitive(buf, size);
	return ret;
}

/*
 * In shared mode the fingers are those of iOS, and the sensor driver refuses
 * what would change them.  The answer is the same without a sensor driver.
 */
static bool sep_bio_shared_refuses(unsigned int cmd)
{
	switch (cmd) {
	case SEP_BIO_ENROL_START:
	case SEP_BIO_DELETE:
	case SEP_BIO_DELETE_ALL:
	case SEP_BIO_A9_CATACOMB_PREPARE:
	case SEP_BIO_A9_CATACOMB_PREPARE_SIZED:
	case SEP_BIO_A9_CATACOMB_CONFIRM:
	case SEP_BIO_A9_ENROL_START:
		return apple_sep_a9_xart_shared();
	default:
		return false;
	}
}

static bool sep_bio_store_writable(void)
{
	struct sep_a9 *sep = READ_ONCE(sep_a9_instance);
	bool writable;

	if (!sep)
		return false;
	mutex_lock(&sep->gl_io_lock);
	writable = sep_gl_writable(sep);
	mutex_unlock(&sep->gl_io_lock);
	return writable;
}

static int sep_bio_wb_arm(u32 on)
{
	if (on > 2)
		return -EINVAL;
	if (!on) {
		WRITE_ONCE(bio_wb, SEP_BIO_WB_OFF);
		return 0;
	}
	if (!apple_sep_a9_xart_shared())
		return -ENXIO;
	/* The confirm at the end saves to iOS's store. */
	if (!sep_bio_store_writable())
		return -EROFS;
	if (bio_wb != SEP_BIO_WB_OFF)
		return -EALREADY;
	bio_wb_enrol = on == 2;
	WRITE_ONCE(bio_wb, SEP_BIO_WB_ARMED);
	pr_info("sep-a9: shared write-back armed by %s[%d]%s\n", current->comm,
		task_pid_nr(current), bio_wb_enrol ? " for an enrolment" : "");
	return 0;
}

/*
 * The step that a request is at while write-back is armed: 0 and the state
 * to enter once the request succeeded, or why it is out of order.  Without
 * write-back nothing is decided here and the driver's refusal stands.
 */
static int sep_bio_wb_step(unsigned int cmd, u32 kind, enum sep_bio_wb *next)
{
	enum sep_bio_wb now = bio_wb;

	*next = now;
	if (now == SEP_BIO_WB_OFF)
		return 0;
	switch (cmd) {
	case SEP_BIO_DELETE_ALL:
		return -EPERM;
	case SEP_BIO_DELETE:
		if (now != SEP_BIO_WB_ARMED && now != SEP_BIO_WB_DELETED)
			return -EBADFD;
		*next = SEP_BIO_WB_DELETED;
		return 0;
	case SEP_BIO_A9_ENROL_START:
		/* The mode for removes alone never enrols */
		if (!bio_wb_enrol)
			return -EPERM;
		if (now != SEP_BIO_WB_ARMED && now != SEP_BIO_WB_DELETED)
			return -EBADFD;
		*next = SEP_BIO_WB_ENROLLING;
		return 0;
	case SEP_BIO_A9_CATACOMB_PREPARE:
		if (kind == SEP_BIO_A9_GLOBAL) {
			if (now != SEP_BIO_WB_USER_CONFIRMED)
				return -EBADFD;
			*next = SEP_BIO_WB_GLOBAL_PREPARED;
			return 0;
		}
		/* What is saved is the enrolment, once it is there */
		if (now != (bio_wb_enrol ? SEP_BIO_WB_ENROLLED :
					   SEP_BIO_WB_DELETED))
			return -EBADFD;
		*next = SEP_BIO_WB_USER_PREPARED;
		return 0;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		if (kind != SEP_BIO_A9_GLOBAL) {
			if (now != SEP_BIO_WB_USER_PREPARED)
				return -EBADFD;
			*next = SEP_BIO_WB_USER_CONFIRMED;
			return 0;
		}
		if (now != SEP_BIO_WB_GLOBAL_PREPARED)
			return -EBADFD;
		/* sepOS would rotate its key pair with nowhere to save it. */
		if (!sep_bio_store_writable())
			return -EROFS;
		*next = SEP_BIO_WB_OFF;
		return 0;
	default:
		return 0;
	}
}

static int sep_bio_dispatch(unsigned int cmd, void *buf, u64 *generation)
{
	struct sep_bio_a9_enrol_start *enrol_token = buf;
	struct sep_bio_enrol_start *enrol = buf;
	struct sep_bio_verify_start *verify = buf;
	struct sep_bio_info *info = buf;
	struct sep_bio_verify_poll *match = buf;
	enum sep_bio_wb next, was;
	u32 len = 0;
	int ret;

	switch (cmd) {
	case SEP_BIO_GET_INFO:
		info->version = SEP_BIO_IFACE_VERSION;
		if (bio_ops)
			bio_ops->info(bio_priv, info);
		if (apple_sep_a9_xart_shared())
			info->reserved[0] |= SEP_BIO_INFO_ENROL_UNSUPPORTED;
		return 0;
	case SEP_BIO_LIST:
		if (bio_ops)
			bio_ops->list(bio_priv, buf);
		return 0;
	case SEP_BIO_ENROL_POLL:
	case SEP_BIO_VERIFY_POLL:
		if (bio_ops)
			return bio_ops->snapshot(bio_priv, cmd, buf, generation);
		if (cmd == SEP_BIO_VERIFY_POLL)
			match->result = SEP_BIO_NOT_COMPARED;
		return 0;
	case SEP_BIO_CANCEL:
		if (bio_ops)
			bio_ops->cancel(bio_priv, false);
		return 0;
	}

	if (!bio_ops)
		return sep_bio_shared_refuses(cmd) ? -EPERM : -ENOSYS;

	switch (cmd) {
	case SEP_BIO_ENROL_START:
		if (enrol->flags || enrol->reserved)
			return -EINVAL;
		return bio_ops->enrol(bio_priv, enrol);
	case SEP_BIO_A9_ENROL_START:
		if (enrol_token->flags || enrol_token->reserved)
			return -EINVAL;
		if (!apple_sep_a9_xart_shared())
			return -ENXIO;
		was = bio_wb;
		ret = sep_bio_wb_step(cmd, 0, &next);
		/* Without write-back the step decides nothing: refused */
		if (!ret && next != SEP_BIO_WB_ENROLLING)
			ret = -EPERM;
		if (!ret && !bio_ops->enrol_token)
			ret = -ENOSYS;
		if (ret)
			break;
		/* Before the worker exists: it may end before this returns */
		WRITE_ONCE(bio_wb, SEP_BIO_WB_ENROLLING);
		ret = bio_ops->enrol_token(bio_priv, enrol_token);
		/* No worker was queued then, so the state is still ours */
		if (ret)
			WRITE_ONCE(bio_wb, ret == -EBUSY ? was : SEP_BIO_WB_OFF);
		return ret;
	case SEP_BIO_VERIFY_START:
		if (verify->flags || verify->reserved)
			return -EINVAL;
		return bio_ops->verify(bio_priv, verify);
	case SEP_BIO_DELETE:
	case SEP_BIO_DELETE_ALL:
		ret = sep_bio_wb_step(cmd, 0, &next);
		if (!ret)
			ret = bio_ops->delete(bio_priv, cmd == SEP_BIO_DELETE ? buf : NULL);
		break;
	case SEP_BIO_ATTEST:
		return -EOPNOTSUPP;
	case SEP_BIO_A9_CATACOMB_CONFIRM:
		if (*(u32 *)buf > SEP_BIO_A9_GLOBAL)
			return -EINVAL;
		ret = sep_bio_wb_step(cmd, *(u32 *)buf, &next);
		if (!ret)
			ret = bio_ops->blob(bio_priv, cmd, *(u32 *)buf, NULL, &len);
		break;
	case SEP_BIO_A9_CATACOMB_PREPARE:
	case SEP_BIO_A9_CATACOMB_PREPARE_SIZED:
		ret = sep_bio_wb_step(SEP_BIO_A9_CATACOMB_PREPARE,
				      ((struct sep_bio_a9_blob *)buf)->kind, &next);
		if (!ret)
			ret = sep_bio_blob(cmd, buf);
		break;
	case SEP_BIO_A9_CATACOMB_LOAD:
		return sep_bio_blob(cmd, buf);
	case SEP_BIO_A9_SHARED_WRITEBACK:
		return sep_bio_wb_arm(*(u32 *)buf);
	case SEP_BIO_A9_IDENTITIES_GET5:
	case SEP_BIO_A9_IDENTITIES_SET5:
		return bio_ops->identities(bio_priv, buf, cmd == SEP_BIO_A9_IDENTITIES_SET5);
	default:
		return -ENOTTY;
	}
	if (!ret)
		WRITE_ONCE(bio_wb, next);
	else if (bio_wb != SEP_BIO_WB_OFF && bio_wb_enrol && ret != -EBUSY)
		/* An enrolment is not carried past an error */
		WRITE_ONCE(bio_wb, SEP_BIO_WB_OFF);
	return ret;
}

static long sep_bio_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *user = (void __user *)arg;
	size_t len = _IOC_SIZE(cmd);
	size_t user_len = len;
	u64 generation = 0;
	bool admin = false;
	void *buf = NULL;
	int ret;

	/*
	 * The table has five slots here.  The ioctls of the three-slot table
	 * keep working: only that part crosses, and GET fails when it does
	 * not hold everything.
	 */
	if (cmd == SEP_BIO_A9_IDENTITIES_GET) {
		cmd = SEP_BIO_A9_IDENTITIES_GET5;
		len = sizeof(struct sep_bio_a9_identities5);
	} else if (cmd == SEP_BIO_A9_IDENTITIES_SET) {
		cmd = SEP_BIO_A9_IDENTITIES_SET5;
		len = sizeof(struct sep_bio_a9_identities5);
	}

	switch (cmd) {
	case SEP_BIO_ENROL_START:
	case SEP_BIO_DELETE:
	case SEP_BIO_DELETE_ALL:
	case SEP_BIO_A9_CATACOMB_PREPARE:
	case SEP_BIO_A9_CATACOMB_PREPARE_SIZED:
	case SEP_BIO_A9_CATACOMB_CONFIRM:
	case SEP_BIO_A9_CATACOMB_LOAD:
	case SEP_BIO_A9_IDENTITIES_GET5:
	case SEP_BIO_A9_IDENTITIES_SET5:
	case SEP_BIO_A9_SHARED_WRITEBACK:
	case SEP_BIO_A9_ENROL_START:
		admin = true;
		break;
	case SEP_BIO_GET_INFO:
	case SEP_BIO_LIST:
	case SEP_BIO_ENROL_POLL:
	case SEP_BIO_VERIFY_START:
	case SEP_BIO_VERIFY_POLL:
	case SEP_BIO_CANCEL:
	case SEP_BIO_ATTEST:
		break;
	default:
		return -ENOTTY;
	}
	mutex_lock(&sep_bio_lock);
	if (bio_detached || !bio_online) {
		ret = -ENODEV;
		goto out;
	}
	if (!bio_ops && (cmd == SEP_BIO_ENROL_START || cmd == SEP_BIO_VERIFY_START ||
			 cmd == SEP_BIO_A9_ENROL_START ||
			 cmd == SEP_BIO_DELETE || cmd == SEP_BIO_DELETE_ALL || cmd == SEP_BIO_ATTEST)) {
		ret = sep_bio_shared_refuses(cmd) ? -EPERM : -ENOSYS;
		goto out;
	}
	if (admin && !capable(CAP_SYS_ADMIN)) {
		ret = -EPERM;
		goto out;
	}
	if (len) {
		buf = kzalloc(len, GFP_KERNEL);
		if (!buf) {
			ret = -ENOMEM;
			goto out;
		}
		if ((_IOC_DIR(cmd) & _IOC_WRITE) &&
		    copy_from_user(buf, user, user_len)) {
			ret = -EFAULT;
			goto out;
		}
	}
	if (user_len < len && cmd == SEP_BIO_A9_IDENTITIES_SET5 &&
	    ((struct sep_bio_a9_identities5 *)buf)->count > SEP_BIO_A9_CAPACITY) {
		ret = -EINVAL;
		goto out;
	}
	ret = sep_bio_dispatch(cmd, buf, &generation);
	if (!ret && user_len < len && cmd == SEP_BIO_A9_IDENTITIES_GET5 &&
	    ((struct sep_bio_a9_identities5 *)buf)->count > SEP_BIO_A9_CAPACITY)
		ret = -EOVERFLOW;
	if (!ret && (_IOC_DIR(cmd) & _IOC_READ)) {
		if (copy_to_user(user, buf, user_len))
			ret = -EFAULT;
		else if (bio_ops && (cmd == SEP_BIO_ENROL_POLL || cmd == SEP_BIO_VERIFY_POLL))
			bio_ops->ack(bio_priv, generation);
	}
out:
	mutex_unlock(&sep_bio_lock);
	kfree_sensitive(buf);
	return ret;
}

static const struct file_operations sep_bio_fops = {
	.owner = THIS_MODULE,
	.open = sep_bio_open,
	.release = sep_bio_release,
	.poll = sep_bio_poll,
	.unlocked_ioctl = sep_bio_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

/* Allow desktop discovery without claiming the exclusive biometric device. */
static int sep_bio_read_info(struct sep_bio_info *info)
{
	if (!mutex_trylock(&sep_bio_lock))
		return -EBUSY;
	if (bio_online && bio_ops)
		bio_ops->info(bio_priv, info);
	mutex_unlock(&sep_bio_lock);
	return 0;
}

static ssize_t sensor_present_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct sep_bio_info info = {};
	int ret;

	ret = sep_bio_read_info(&info);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%u\n", info.sensor_present);
}
static DEVICE_ATTR_RO(sensor_present);

static ssize_t enroll_capacity_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	struct sep_bio_info info = {};
	int ret;

	ret = sep_bio_read_info(&info);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%u\n", info.capacity);
}
static DEVICE_ATTR_RO(enroll_capacity);

static struct attribute *sep_bio_attrs[] = {
	&dev_attr_sensor_present.attr,
	&dev_attr_enroll_capacity.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sep_bio);

static struct miscdevice sep_bio_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "sep-bio",
	.mode = 0600,
	.fops = &sep_bio_fops,
	.groups = sep_bio_groups,
};


/*
 * Read, never write, the SEP's PMGR power-state word: the apple,pmgr child
 * labelled "sep" (ps_sep, apple,always-on), through the syscon regmap the
 * pmgr-pwrstate driver uses. This is the hardware state behind the "sep"
 * line of pm_genpd_summary.
 */
static int sep_pwrstate_read(u32 *val)
{
	struct device_node *pmgr, *np = NULL, *child;
	struct regmap *map;
	const char *label;
	u32 off;
	int ret;

	for_each_compatible_node(pmgr, NULL, "apple,pmgr") {
		for_each_child_of_node(pmgr, child) {
			if (of_device_is_compatible(child, "apple,pmgr-pwrstate") &&
			    !of_property_read_string(child, "label", &label) &&
			    !strcmp(label, "sep")) {
				np = child;
				break;
			}
		}
		if (np)
			break;
	}
	if (!np)
		return -ENODEV;

	ret = of_property_read_u32(np, "reg", &off);
	if (!ret) {
		map = syscon_node_to_regmap(pmgr);
		ret = IS_ERR(map) ? PTR_ERR(map) : regmap_read(map, off, val);
	}
	of_node_put(np);
	of_node_put(pmgr);
	return ret;
}

/*
 * Gate for arm and wake-test on a PMGR word just read: refuse (-EIO, nothing
 * touched) unless the domain is on and out of reset and the word equals the
 * handoff value apart from AUTO_ENABLE; AUTO_ENABLE alone is a warning and is
 * never repaired.
 */
static int sep_pwrstate_gate(struct sep_a9 *sep, u32 ps, const char *what)
{
	if (FIELD_GET(SEP_PS_ACTUAL, ps) != SEP_PS_ACTIVE || (ps & SEP_PS_RESET)) {
		dev_err(sep->dev, "%s refused: sep power domain not on (pwrstate=%08x actual=%lx target=%lx%s), SEP untouched\n",
			what, ps, FIELD_GET(SEP_PS_ACTUAL, ps),
			FIELD_GET(SEP_PS_TARGET, ps),
			ps & SEP_PS_RESET ? " reset" : "");
		return -EIO;
	}
	if (sep->soc->handoff &&
	    ((ps ^ sep->soc->handoff) & ~SEP_PS_AUTO_ENABLE)) {
		dev_err(sep->dev, "%s refused: pwrstate=%08x differs from the pongoOS handoff word %08x beyond AUTO_ENABLE, SEP untouched\n",
			what, ps, sep->soc->handoff);
		return -EIO;
	}
	if (ps & SEP_PS_AUTO_ENABLE)
		dev_warn(sep->dev, "%s: PMGR sep AUTO_ENABLE (bit 28) set (pwrstate=%08x), not repaired, continuing\n",
			 what, ps);
	return 0;
}

/*
 * Read-only snapshot, the counterpart of pongoOS "peek": the PMGR word, then
 * the per-SoC SEP core registers, but only if the PMGR word says actual on and
 * no reset (a read of the powered-down block can stall).
 */
static void sep_core_snapshot(struct sep_a9 *sep, struct sep_core_snap *s)
{
	const struct sep_regs *r = sep->soc->regs;
	unsigned int i;

	memset(s, 0, sizeof(*s));
	s->taken = true;
	s->pmgr_ret = sep_pwrstate_read(&s->pmgr);
	if (s->pmgr_ret || FIELD_GET(SEP_PS_ACTUAL, s->pmgr) != SEP_PS_ACTIVE ||
	    (s->pmgr & SEP_PS_RESET))
		return;
	for (i = 0; i < SEP_CORE_NREGS; i++)
		s->reg[i] = readl(sep->base + r->core_regs[i]);
	s->valid = true;
}

/*
 * Activate the SEP wrapper so sepOS can see AP->SEP words: mask all wrapper
 * IRQs, unmask inbox/outbox IRQs in both views (where present), set outbox_ctl
 * bit 0 by read-modify-write, and read back to flush.
 *
 * setActive(true) has no SEP-local MMIO equivalent, so the PMGR word must be
 * on and out of reset (and match the expected handoff word where set).
 * AUTO_ENABLE (bit 28) only draws a warning and is not repaired; any other
 * difference is refused and nothing is touched. No PMGR, CPU RUN, NMI, reset
 * or auto-boot write is performed. Called with cfg_lock held.
 */
static int sep_arm(struct sep_a9 *sep)
{
	struct sep_core_snap *pre = &sep->arm_snap, *post = &sep->arm_after_snap;
	const struct sep_regs *r = sep->soc->regs;
	void __iomem *b = sep->base;
	u32 ps, v;
	char line[192];
	int ret;

	ret = sep_pwrstate_read(&ps);
	if (ret) {
		dev_err(sep->dev, "arm refused: no PMGR sep power state (%d), SEP untouched\n",
			ret);
		return ret;
	}
	ret = sep_pwrstate_gate(sep, ps, "arm");
	if (ret)
		return ret;
	sep->pwrstate = ps;
	dev_info(sep->dev, "arm: sep power domain on (pwrstate=%08x)\n", ps);

	sep_core_snapshot(sep, pre);
	sep_core_print(sep, line, sizeof(line), pre);
	dev_info(sep->dev, "arm: core before %s\n", line);

	sep_wrap_snapshot(sep, sep->wrap_before);
	sep_wrap_print(sep, line, sizeof(line), sep->wrap_before);
	dev_info(sep->dev, "arm: before %s\n", line);

	writel(SEP_WRAP_MASK_ALL, b + r->wrap_mask_set);
	if (r->mirror_set)
		writel(SEP_WRAP_MASK_ALL, b + r->mirror_set);
	writel(SEP_WRAP_INBOX_IRQ, b + r->wrap_mask_clr);
	if (r->mirror_clr)
		writel(SEP_WRAP_INBOX_IRQ, b + r->mirror_clr);
	writel(SEP_WRAP_OUTBOX_IRQ, b + r->wrap_mask_clr);
	if (r->mirror_clr)
		writel(SEP_WRAP_OUTBOX_IRQ, b + r->mirror_clr);
	v = readl(b + r->outbox_ctl);
	writel(v | SEP_WRAP_OUTBOX_EN, b + r->outbox_ctl);
	/* flush the posted writes before any mailbox word can follow */
	readl(b + r->outbox_ctl);
	mb();

	sep->outbox_read = v;
	sep_wrap_snapshot(sep, sep->wrap_after);
	sep->armed_once = true;
	dev_info(sep->dev, "arm: wrote %x=%x %x=%x/%x %x=%08x (read %08x, mirror=%u)\n",
		 r->wrap_mask_set, SEP_WRAP_MASK_ALL,
		 r->wrap_mask_clr, SEP_WRAP_INBOX_IRQ, SEP_WRAP_OUTBOX_IRQ,
		 r->outbox_ctl, v | SEP_WRAP_OUTBOX_EN, v,
		 (unsigned int)(r->mirror_set != 0));
	sep_wrap_print(sep, line, sizeof(line), sep->wrap_after);
	dev_info(sep->dev, "arm: after %s (AP->SEP FIFO %s)\n", line,
		 sep_fifo_state(sep->wrap_after[4]));

	sep_core_snapshot(sep, post);
	sep_core_print(sep, line, sizeof(line), post);
	dev_info(sep->dev, "arm: core after %s\n", line);
	if (post->pmgr_ret || post->pmgr != ps)
		dev_warn(sep->dev, "arm: PMGR sep word changed during arm: %08x -> %08x\n",
			 ps, post->pmgr);
	if (pre->valid && post->valid) {
		if (pre->reg[1] != post->reg[1])
			dev_warn(sep->dev, "arm: CPU control +0x%x changed %08x -> %08x\n",
				 r->cpu_ctrl, pre->reg[1], post->reg[1]);
		if ((pre->reg[3] ^ post->reg[3]) & BIT(0))
			dev_warn(sep->dev, "arm: +0x%x bit 0 changed %08x -> %08x\n",
				 r->inbox_ctl, pre->reg[3], post->reg[3]);
		if (!(post->reg[4] & SEP_WRAP_OUTBOX_EN))
			dev_warn(sep->dev, "arm: +0x%x bit 0 clear after arm (%08x)\n",
				 r->outbox_ctl, post->reg[4]);
	}
	return 0;
}

/*
 * Observe the queue before a biometric client consumes it. Report only
 * host-side ordering, never the event payload or an inferred service state.
 */
static int sep_notify_summary_show(struct seq_file *s, void *unused)
{
	struct sep_a9 *sep = s->private;
	const char *phase = "none";
	int tag = -1;

	mutex_lock(&sep->lock);
	if (sep->notify_count) {
		const struct sep_notify *head = &sep->notify[sep->notify_head];

		tag = head->tag;
		if (head->init_pending)
			phase = "init_pending";
		else if (head->before_init)
			phase = "before_init";
		else
			phase = head->ready ? "ready" : "before_ready";
	}
	seq_printf(s, "notify_queued=%u notify_total=%llu notify_dropped=%u head_tag=%d head_phase=%s\n",
		   sep->notify_count, sep->notify_total, sep->notify_dropped,
		   tag, phase);
	mutex_unlock(&sep->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sep_notify_summary);

/*
 * Lifetime totals include arrivals dropped on overflow. Consumed means
 * dequeued by the host, independent of subsequent client processing.
 */
static int sep_notify_counts_show(struct seq_file *s, void *unused)
{
	struct sep_a9 *sep = s->private;
	const u64 *seen = sep->notify_seen;
	const u64 *consumed = sep->notify_consumed;

	mutex_lock(&sep->lock);
	seq_printf(s, "tag1_seen=%llu tag1_consumed=%llu tag2_seen=%llu tag2_consumed=%llu "
		   "tag3_seen=%llu tag3_consumed=%llu tag4_seen=%llu tag4_consumed=%llu "
		   "other_seen=%llu other_consumed=%llu queued=%u dropped=%u\n",
		   seen[1], consumed[1], seen[2], consumed[2],
		   seen[3], consumed[3], seen[4], consumed[4],
		   seen[0], consumed[0], sep->notify_count, sep->notify_dropped);
	mutex_unlock(&sep->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sep_notify_counts);

/*
 * cat notify: the last SEP_NOTIFY_ENTRIES words that arrived on the selected
 * async endpoint with a non-transport tag, raw. Read-only by construction: this
 * path never replies, never reads a payload and never synthesises lock state
 * from any tag. `len` is the 16-bit value/length field (bits 16..31) and
 * `data` the whole 32-bit info/data field (bits 32..63). Tags 1/2/3 are
 * self-contained service words; the readback states their fields without
 * interpreting them.
 */
static ssize_t sep_dbg_notify_read(struct file *file, char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct sep_a9 *sep = file->private_data;
	size_t size = SEP_NOTIFY_ENTRIES * 160 + 512;
	unsigned int i;
	char *buf;
	ssize_t len = 0;

	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	buf = kvzalloc(size, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&sep->lock);
	if (sep->xart_exclusive) {
		mutex_unlock(&sep->lock);
		kvfree(buf);
		return -EBUSY;
	}
	len += scnprintf(buf + len, size - len,
			 "# non-transport words on the selected async endpoint (raw; nothing replied, no state inferred)\n"
			 "sbio_ep=%d entries=%u captured=%llu dropped=%u len_is_bits16_31 data_is_bits32_63\n",
			 sep->sbio_ep, sep->notify_count, sep->notify_total,
			 sep->notify_dropped);
	for (i = 0; i < sep->notify_count; i++) {
		const struct sep_notify *n =
			&sep->notify[(sep->notify_head + i) % SEP_NOTIFY_ENTRIES];

		len += scnprintf(buf + len, size - len,
				 "t_us=%lld ep=%02x tag=%02x len=%u data=%08x raw=%016llx\n",
				 ktime_to_us(n->at), n->ep, n->tag, n->len,
				 n->data, n->msg);
	}
	mutex_unlock(&sep->lock);

	len = simple_read_from_buffer(ubuf, count, ppos, buf, len);
	kvfree(buf);
	return len;
}

static const struct file_operations sep_dbg_notify_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sep_dbg_notify_read,
};

/* One SEP per machine. Keep the attempt consumed across driver rebind. */
static bool sep_boot_attempted;

static bool sep_pwrstate_active(void)
{
	u32 ps = 0;

	return !sep_pwrstate_read(&ps) &&
	       FIELD_GET(SEP_PS_ACTUAL, ps) == SEP_PS_ACTIVE &&
	       !(ps & SEP_PS_RESET);
}

static int sep_boot_power(struct sep_a9 *sep)
{
	u32 ps = 0;
	int ret = sep_pwrstate_read(&ps);

	if (ret || FIELD_GET(SEP_PS_ACTUAL, ps) != SEP_PS_ACTIVE || (ps & SEP_PS_RESET)) {
		dev_err(sep->dev,
			"boot: SEP power or reset precludes mailbox access (pmgr=%08x ret=%d)\n",
			ps, ret);
		return ret ?: -EIO;
	}
	return 0;
}

/* sep_stat_cmd only reads the two status registers. */
static int sep_boot_stat(struct sep_a9 *sep, u32 *snd, u32 *rx)
{
	*snd = readl(sep->mbox + SEP_MBOX_SND_STS);
	*rx = readl(sep->mbox + SEP_MBOX_RECV_STS);
	return (*rx & SEP_BOOT_FAULT) ? -EIO : 0;
}

static int sep_boot_tx(struct sep_a9 *sep, u64 msg, enum sep_tx_mode mode)
{
	return sep_post_word(sep, msg, mode);
}

static int sep_boot_poll(struct sep_a9 *sep)
{
	struct sep_boot *b = sep->boot;
	int ret;

	if (readl(sep->mbox + SEP_MBOX_RECV_STS) & SEP_BOOT_FAULT) {
		dev_err(sep->dev, "boot: RX FIFO fault\n");
		return -EIO;
	}
	ret = sep_drain_capture(sep, b);
	if (ret < 0)
		return ret;
	/* sep_handle_msg_from_seprom: ROM panic is terminal. */
	if (test_bit(0xff, b->seen)) {
		dev_err(sep->dev, "boot: SEPROM panic (data=%#x)\n",
			b->data[0xff]);
		return -EIO;
	}
	return 0;
}

/* sep_wait_op / sep_xnu_cmd. -1 selects the separate ep0 boot notification. */
static int sep_boot_wait(struct sep_a9 *sep, int op, unsigned int ms)
{
	struct sep_boot *b = sep->boot;
	ktime_t deadline = ktime_add_ms(ktime_get(), ms);
	int ret;

	do {
		ret = sep_boot_poll(sep);
		if (ret)
			return ret;
		if (op < 0 ? b->booted : test_and_clear_bit(op, b->seen))
			return 0;
		if (b->booted && op == 0x66) {
			dev_err(sep->dev, "boot: sepOS already running\n");
			return -EBUSY;
		}
		usleep_range(1000, 1500); /* sep_wait_op: 1 ms sampling */
	} while (ktime_before(ktime_get(), deadline));
	if (op != 0xd2)
		dev_err(sep->dev, "boot: timeout waiting for %s %02x after %u ms\n",
			op < 0 ? "ep0" : "SEPROM", op < 0 ? 0x0d : op, ms);
	return -ETIMEDOUT;
}

/* sep_send_expect and sep_xnu_cmd: all ROM commands have ep ff/tag 1/mode 0. */
static int sep_boot_expect(struct sep_a9 *sep, u8 op, u8 ack, int data,
			   unsigned int ms)
{
	struct sep_boot *b = sep->boot;
	int ret;

	__clear_bit(ack, b->seen);
	ret = sep_boot_tx(sep, SEP_MSG(0xff, 1, op, 0, 0), SEP_TX_BOOT_SPLIT);
	if (ret)
		return ret;
	ret = sep_boot_wait(sep, ack, ms);
	if (!ret && data >= 0 && b->data[ack] != data) {
		dev_err(sep->dev, "boot: ROM ack %02x data=%x expected=%x\n",
			ack, b->data[ack], data);
		ret = -EBUSY;
	}
	return ret;
}

static int sep_boot_capture(struct sep_a9 *sep)
{
	struct sep_boot *b = sep->boot;
	ktime_t now = ktime_get(), quiet = now;
	/* sep_capture_postboot: sample at 10 ms, 3 s quiet, 10 s maximum. */
	ktime_t deadline = ktime_add_ms(now, 10000);
	unsigned int entries = 0, complete = 0, i, count;
	int ret;

	do {
		count = b->count;
		usleep_range(10000, 10500);
		ret = sep_boot_poll(sep);
		if (ret)
			return ret;
		now = ktime_get();
		if (b->count != count ||
		    !(readl(sep->mbox + SEP_MBOX_RECV_STS) & SEP_MBOX_STS_EMPTY))
			quiet = now;
	} while (ktime_ms_delta(now, quiet) < 3000 && ktime_before(now, deadline));

	mutex_lock(&sep->lock);
	for (i = 0; i < SEP_EP_COUNT; i++) {
		struct sep_ep *e = &sep->eps[i];

		if (!e->has_name && !e->has_ool)
			continue;
		entries++;
		complete += e->has_name && e->has_ool;
	}
	mutex_unlock(&sep->lock);
	dev_info(sep->dev,
		 "boot: discovery settled (%u endpoints, %u complete, %u rx words)\n",
		 entries, complete, b->count);
	return 0;
}

static int sep_boot_tz(struct sep_a9 *sep, u64 *tz_base, u64 *tz_size)
{
	struct resource r;
	void __iomem *tz = sep->tz_regs;
	void __iomem *fuse = sep->fuse_regs;
	u32 first, last, locked, v;
	u64 base, size;
	int ret;

	if (!tz) {
		dev_err(sep->dev, "boot: TZ register mapping unavailable\n");
		return -ENODEV;
	}
	/* tz0_base, tz0_size, tz0_is_locked: 4K page indices, inclusive end. */
	first = readl(tz);
	last = readl(tz + 4);
	locked = readl(tz + 16);
	base = sep->soc->dram_base + ((u64)first << 12);
	size = last < first ? 0 : ((u64)last - first + 1) << 12;
	if (!locked) {
		dev_err(sep->dev, "boot: TZ0 unlocked (base=%llx size=%llx)\n",
			base, size);
		return -EPERM;
	}
	/*
	 * iBoot chooses the TZ0 range (ibss route: 0x87ab5c000 + 0x1e00000; the
	 * Pongo route programmed 0x87bc64000 + 0xcf8000).  It only has to stay
	 * out of the memory Linux uses.
	 */
	*tz_base = base;
	*tz_size = size;
	ret = of_reserved_mem_region_to_resource_byname(sep->dev->of_node, "tz0", &r);
	if ((!ret && (r.start != base || resource_size(&r) != size)) ||
	    (ret && !sep->soc->alloc_root))
		dev_info(sep->dev,
			 "boot: TZ0 (%llx+%llx) differs from Linux reservation\n",
			 base, size);
	if (!size || region_intersects(base, size, IORESOURCE_SYSTEM_RAM,
				       IORES_DESC_NONE) != REGION_DISJOINT) {
		dev_err(sep->dev, "boot: TZ0 overlaps Linux system RAM\n");
		return -ERANGE;
	}
	if (!fuse) {
		dev_err(sep->dev, "boot: AP fuse lock mapping unavailable\n");
		return -ENODEV;
	}
	/* sep_xnu_cmd -> fuse_lock: AP fuse word 1 bit 31, independent of TZ. */
	v = readl(fuse);
	if (!(v & BIT(31)))
		writel(v | BIT(31), fuse);
	if (!(readl(fuse) & BIT(31))) {
		dev_err(sep->dev, "boot: AP fuse lock failed (val=%08x)\n",
			readl(fuse));
		return -EIO;
	}
	return 0;
}

static int sep_a9_cold_boot(struct sep_a9 *sep, const u8 *fw_data,
			    size_t fw_size)
{
	struct sep_boot *b = sep->boot;
	struct resource r;
	u64 tz_base = 0, tz_size = 0;
	dma_addr_t dma;
	struct page *fw, *root_page = NULL, *art_page = NULL;
	void *root;
	phys_addr_t pa;
	size_t size = PAGE_ALIGN(fw_size);
	u32 rx, snd, marker;
	bool submitted = false;
	int ret;

	lockdep_assert_held(&sep->cfg_lock);
	if (sep->running || sep->armed_once || sep->rx_count || sep->tx_count) {
		dev_err(sep->dev, "boot: existing mailbox owner or traffic\n");
		return -EBUSY;
	}
	ret = sep_boot_power(sep);
	if (ret)
		return ret;
	/*
	 * Everything board- or boot-specific comes from the device tree: the
	 * TZ0 and fuse-lock registers and the root shared-memory page.
	 */
	if (!sep->dev->of_node ||
	    of_property_match_string(sep->dev->of_node, "reg-names", "tz") < 0 ||
	    of_property_match_string(sep->dev->of_node, "reg-names", "fuse-lock") < 0 ||
	    (!sep->soc->alloc_root &&
	     of_property_match_string(sep->dev->of_node, "memory-region-names", "root") < 0)) {
		dev_err(sep->dev, "boot: missing tz, fuse-lock or root DT properties\n");
		return -ENODEV;
	}
	ret = sep_boot_stat(sep, &snd, &rx);
	if (ret || !(snd & rx & SEP_MBOX_STS_EMPTY)) {
		dev_err(sep->dev,
			"boot: inherited mailbox busy or faulted (snd=%#x rx=%#x)\n",
			snd, rx);
		return ret ?: -EBUSY;
	}
	if (!sep->soc->alloc_root) {
		ret = of_reserved_mem_region_to_resource_byname(sep->dev->of_node, "root", &r);
		if (ret || resource_size(&r) < SEP_BOOT_PAGE || !IS_ALIGNED(r.start, SEP_BOOT_PAGE) ||
		    upper_32_bits(r.start >> 12)) {
			dev_err(sep->dev, "boot: missing or unusable root shmem reservation\n");
			return ret ?: -ERANGE;
		}
		root = devm_memremap(sep->dev, r.start, SEP_BOOT_PAGE, MEMREMAP_WB);
		if (IS_ERR(root)) {
			dev_err(sep->dev, "boot: cannot map reserved root shmem\n");
			return PTR_ERR(root);
		}
		marker = get_unaligned_le32(root);
		if (marker == SEP_BOOT_NULL) {
			dev_err(sep->dev, "boot: Pongo root descriptor present; possible running sepOS\n");
			return -EBUSY;
		}
	}
	if (!size || !fw_data) {
		dev_err(sep->dev, "boot: complete firmware image required\n");
		return -ENODATA;
	}

	/* sep_adopt_uploaded_fw / sep_xnu_cmd require a 32-bit physical page
	 * number. dma_alloc_pages uses contiguous backing (CMA on this board).
	 */
	ret = dma_set_mask_and_coherent(sep->dev, DMA_BIT_MASK(32 + 12));
	if (ret) {
		dev_err(sep->dev, "boot: firmware DMA mask unavailable (%d)\n", ret);
		return ret;
	}
	fw = dma_alloc_pages(sep->dev, size, &dma, DMA_TO_DEVICE, GFP_KERNEL);
	if (!fw) {
		dev_err(sep->dev, "boot: contiguous firmware allocation failed\n");
		return -ENOMEM;
	}
	pa = page_to_phys(fw);
	if (dma != pa || !IS_ALIGNED(pa, SEP_BOOT_PAGE) ||
	    upper_32_bits((pa + size - 1) >> 12)) {
		dev_err(sep->dev, "boot: firmware requires identity-mapped physical pages\n");
		ret = -ERANGE;
		goto out;
	}
	memset(page_address(fw), 0, size);
	memcpy(page_address(fw), fw_data, fw_size);
	dma_sync_single_for_device(sep->dev, dma, size, DMA_TO_DEVICE);
	ret = sep_boot_tz(sep, &tz_base, &tz_size);
	if (ret)
		goto out;
	if (sep->soc->alloc_root ||
	    (r.start < tz_base + tz_size && r.start + SEP_BOOT_PAGE > tz_base)) {
		/*
		 * T8010 has no inherited page. A9 can inherit a page inside
		 * TZ0. Supply ordinary RAM to the SEP in either case.
		 */
		root_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!root_page || upper_32_bits(page_to_phys(root_page) >> 12)) {
			dev_err(sep->dev, "boot: no page for the root shmem\n");
			ret = -ENOMEM;
			goto out;
		}
		root = page_address(root_page);
		r.start = page_to_phys(root_page);
		r.end = r.start + SEP_BOOT_PAGE - 1;
	}

	/* sep_xnu_cmd(status split32), with no ping, ART, TMM or resume. */
	ret = sep_boot_expect(sep, 0x02, 0x66, 1, 50000);
	if (ret)
		goto out;
	__clear_bit(0xd2, b->seen);
	ret = sep_boot_expect(sep, 0x05, 0x69, -1, 60000);
	if (ret)
		goto out;
	ret = sep_boot_wait(sep, 0xd2, 3000);
	if (ret && ret != -ETIMEDOUT)
		goto out;
	if (!ret && b->data[0xd2] != 2) {
		dev_err(sep->dev, "boot: unexpected d2 data=%x\n", b->data[0xd2]);
		ret = -EPROTO;
		goto out;
	}
	ret = sep_boot_expect(sep, 0x02, 0x66, 2, 50000);
	if (ret)
		goto out;

	/*
	 * AppleSEPBooter::bootSEP sends the ART (LoadSEPART, op 7, ack 0x6b)
	 * page-aligned with only its page number; the ROM parses the DER.
	 */
	if (sep->art_size) {
		art_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!art_page || upper_32_bits(page_to_phys(art_page) >> 12)) {
			dev_err(sep->dev, "boot: no page for the ART\n");
			ret = -ENOMEM;
			goto out;
		}
		memcpy(page_address(art_page), sep->art, sep->art_size);
		dcache_clean_inval_poc((unsigned long)page_address(art_page),
				       (unsigned long)page_address(art_page) + PAGE_SIZE);
		mb();
		__clear_bit(0x6b, b->seen);
		ret = sep_boot_tx(sep, SEP_MSG(0xff, 1, 7, 0, page_to_phys(art_page) >> 12),
				  SEP_TX_BOOT_SPLIT);
		if (ret)
			goto out;
		ret = sep_boot_wait(sep, 0x6b, 60000);
		if (ret)
			goto out;
		dev_info(sep->dev, "boot: ART accepted (len=%zu data=%x)\n",
			 sep->art_size, b->data[0x6b]);
	}

	/* sep_xnu_cmd: zero one SEP page with the 'null' root terminator. */
	memset(root, 0, SEP_BOOT_PAGE);
	put_unaligned_le32(SEP_BOOT_NULL, root);
	dcache_clean_inval_poc((unsigned long)root, (unsigned long)root + SEP_BOOT_PAGE);
	mb();
	__clear_bit(0x6a, b->seen);
	ret = sep_boot_tx(sep, SEP_MSG(0xff, 1, 6, 0, pa >> 12), SEP_TX_BOOT_SPLIT);
	if (ret)
		goto out;
	submitted = true;
	ret = sep_boot_tx(sep, SEP_MSG(0xfe, 1, 1, 0, r.start >> 12), SEP_TX_BOOT_SPLIT);
	if (ret)
		goto out;
	ret = sep_boot_wait(sep, 0x6a, 60000);
	if (ret)
		goto out;
	ret = sep_boot_wait(sep, -1, 60000);
	if (ret)
		goto out;
	b->booted = true;
	ret = sep_boot_capture(sep);
	if (!ret)
		ret = sep_boot_stat(sep, &snd, &rx);
	b->discovered = !ret;
out:
	/* ROM gives no release fence for a submitted image, even on timeout. */
	if (!submitted) {
		if (root_page)
			__free_page(root_page);
		dma_free_pages(sep->dev, size, fw, dma, DMA_TO_DEVICE);
	}
	return ret;
}

/*
 * /dev/sep-a9: standard control character device for SEP bring-up, SKS
 * keybag exchange, ART SAVE persistence, and consent-gated A9/A10 xART
 * responder control. All operations require CAP_SYS_RAWIO. The sepOS firmware
 * image itself is loaded via request_firmware("apple/sep/sepos.img4") during
 * SEP_A9_BOOT.
 */

static size_t sep_ctrl_choose_ool_size(size_t preferred, u8 min_pg, u8 max_pg)
{
	size_t lo = (size_t)min_pg * SEP_BOOT_PAGE;
	size_t hi = (size_t)max_pg * SEP_BOOT_PAGE;

	if (preferred < lo)
		preferred = lo;
	if (preferred > hi)
		preferred = hi;
	return preferred;
}

static int sep_ctrl_get_status(struct sep_a9 *sep, struct sep_a9_status *st)
{
	struct sep_arts_save_record *rec;
	unsigned int i, eps = 0;
	u32 flags = 0;

	memset(st, 0, sizeof(*st));
	st->version = SEP_A9_IFACE_VERSION;

	mutex_lock(&sep->lock);
	for (i = 0; i <= SEP_EP_CLIENT_MAX; i++) {
		if (sep_ep_complete(&sep->eps[i]))
			eps++;
	}
	if (READ_ONCE(sep->running))
		flags |= SEP_A9_ST_RUNNING;
	if (READ_ONCE(sep_boot_attempted))
		flags |= SEP_A9_ST_BOOT_ATTEMPTED;
	if (sep->boot_ok)
		flags |= SEP_A9_ST_BOOT_OK;
	if (sep->sbio_ready)
		flags |= SEP_A9_ST_SBIO_READY;
	if (READ_ONCE(sep->xart_no_ios))
		flags |= SEP_A9_ST_XART_NO_IOS;
	if (sep->gl_mode != SEP_GL_OFF)
		flags |= SEP_A9_ST_XART_SHARED;
	if (sep->gl_mode == SEP_GL_RW && !sep->gl_demoted)
		flags |= SEP_A9_ST_XART_SHARED_RW;
	if (sep->gl_save_refused)
		flags |= SEP_A9_ST_XART_SAVE_REFUSED;
	if (sep->xart_enabled && !sep->xart_stopped)
		flags |= SEP_A9_ST_XART_SERVING;
	if (sep->arts_manifest_ok)
		flags |= SEP_A9_ST_ARTS_MANIFEST_OK;
	if (sep->arts_loaded)
		flags |= SEP_A9_ST_ARTS_LOADED;
	if (sep->arts_save.pending)
		flags |= SEP_A9_ST_SAVE_PENDING;
	if (sep->arts_save.aborted)
		flags |= SEP_A9_ST_SAVE_ABORTED;
	if (sep->arts_save.overflow)
		flags |= SEP_A9_ST_SAVE_OVERFLOW;
	rec = sep->arts_save.stored ?
	      &sep->arts_save.record[sep->arts_save.stored - 1] : NULL;
	if (rec && rec->valid)
		flags |= SEP_A9_ST_SAVE_VALID;
	if (rec && rec->exported)
		flags |= SEP_A9_ST_SAVE_EXPORTED;
	if (sep->arts_save.replied)
		flags |= SEP_A9_ST_SAVE_REPLY_SENT;
	if (sep->arts_save.reply_attempted)
		flags |= SEP_A9_ST_SAVE_REPLY_TRIED;

	st->flags = flags;
	st->boot_result = sep->boot_result;
	st->endpoint_count = eps;
	st->save_count = sep->arts_save.count;
	st->save_stored = sep->arts_save.stored;
	st->save_faults = sep->arts_save.faults;
	st->save_der_len = rec ? (u32)rec->der_len : 0;
	st->save_raw_len = rec ? (u32)rec->raw_len : 0;
	st->save_reply_ret = sep->arts_save.reply_ret;
	mutex_unlock(&sep->lock);
	return 0;
}

static int sep_ctrl_get_endpoints(struct sep_a9 *sep,
				  struct sep_a9_endpoints *out)
{
	unsigned int i, n = 0;

	memset(out, 0, sizeof(*out));
	mutex_lock(&sep->lock);
	for (i = 0; i <= SEP_EP_CLIENT_MAX && n < SEP_A9_MAX_ENDPOINTS; i++) {
		const struct sep_ep *e = &sep->eps[i];

		if (!sep_ep_complete(e))
			continue;
		out->ep[n].ep = i;
		put_unaligned_be32(e->name, out->ep[n].name);
		out->ep[n].published = e->published ? 1U : 0U;
		n++;
	}
	out->count = n;
	mutex_unlock(&sep->lock);
	return 0;
}

static int sep_ctrl_boot(struct sep_a9 *sep, const struct sep_a9_boot *arg)
{
	const struct firmware *fw = NULL;
	u8 *art_tmp = NULL;
	size_t der_len = 0;
	int ret;

	if (arg->flags)
		return -EINVAL;
	if (arg->art_len) {
		if (arg->art_len < SEP_ARTS_DER_MIN ||
		    arg->art_len > SEP_A9_ART_MAX || !arg->art_data)
			return -EINVAL;
		art_tmp = memdup_user(u64_to_user_ptr(arg->art_data),
				      arg->art_len);
		if (IS_ERR(art_tmp))
			return PTR_ERR(art_tmp);
		if (sep_arts_der_length(art_tmp, arg->art_len, &der_len) ||
		    der_len != arg->art_len ||
		    der_len < SEP_ARTS_DER_MIN || der_len > SEP_ARTS_DER_MAX) {
			kfree_sensitive(art_tmp);
			return -EBADMSG;
		}
	} else if (arg->art_data) {
		return -EINVAL;
	}

	mutex_lock(&sep->cfg_lock);
	if (sep_boot_attempted) {
		mutex_unlock(&sep->cfg_lock);
		kfree_sensitive(art_tmp);
		return -EALREADY;
	}
	mutex_unlock(&sep->cfg_lock);

	ret = request_firmware(&fw, "apple/sep/sepos.img4", sep->dev);
	if (ret) {
		kfree_sensitive(art_tmp);
		return ret;
	}
	if (!fw->size || fw->size > SEP_BOOT_MAX_FW) {
		release_firmware(fw);
		kfree_sensitive(art_tmp);
		return -EFBIG;
	}

	mutex_lock(&sep->cfg_lock);
	if (sep_boot_attempted) {
		ret = -EALREADY;
		goto out_unlock;
	}
	sep->boot = devm_kzalloc(sep->dev, sizeof(*sep->boot), GFP_KERNEL);
	if (!sep->boot) {
		ret = -ENOMEM;
		goto out_unlock;
	}
	memzero_explicit(sep->art, sizeof(sep->art));
	if (art_tmp) {
		memcpy(sep->art, art_tmp, der_len);
		sep->art_size = der_len;
	} else {
		sep->art_size = 0;
	}

	sep_boot_attempted = true;
	__module_get(THIS_MODULE);
	ret = sep_a9_cold_boot(sep, fw->data, fw->size);
	mutex_lock(&sep->lock);
	sep->boot_result = ret;
	sep->boot_ok = (!ret && sep->boot->booted && sep->boot->discovered);
	mutex_unlock(&sep->lock);
	if (ret)
		dev_err(sep->dev, "cold boot failed: %d\n", ret);
	else
		dev_info(sep->dev, "cold boot succeeded (SEPOS BOOTED)\n");
out_unlock:
	mutex_unlock(&sep->cfg_lock);
	release_firmware(fw);
	kfree_sensitive(art_tmp);
	return ret;
}

static int sep_ctrl_start(struct sep_a9 *sep)
{
	int ret = 0;

	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	mutex_lock(&sep->cfg_lock);
	if (sep->xart_exclusive) {
		ret = -EBUSY;
		goto out;
	}
	if (!sep->running) {
		ret = sep_arm(sep);
		if (!ret) {
			WRITE_ONCE(sep->running, true);
			schedule_delayed_work(&sep->poll, 0);
		}
	}
out:
	mutex_unlock(&sep->cfg_lock);
	return ret;
}

static int sep_ctrl_arts_init(struct sep_a9 *sep, const struct sep_a9_blob *arg)
{
	const bool manifest_only = arg->flags & SEP_A9_ARTS_MANIFEST_ONLY;
	struct sep_ep *e;
	u8 *im4m;
	int arts_ep, artr_ep, ret;

	if ((arg->flags & ~SEP_A9_ARTS_MANIFEST_ONLY) ||
	    arg->length < SEP_ARTS_DER_MIN ||
	    arg->length > SEP_A9_IM4M_MAX || !arg->data)
		return -EINVAL;
	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;
	/* Not after a refused record save: see sep_gl_shared_check(). */
	if (sep_gl_save_refused(sep))
		return -EPERM;

	im4m = memdup_user(u64_to_user_ptr(arg->data), arg->length);
	if (IS_ERR(im4m))
		return PTR_ERR(im4m);

	mutex_lock(&sep->cfg_lock);
	if (sep->xart_exclusive) {
		ret = -EBUSY;
		goto out;
	}
	if (!sep->running) {
		ret = -ENXIO;
		goto out;
	}
	if (sep->arts_ran) {
		/* The ticket is sent once per boot; there is no load to add. */
		if (manifest_only || !sep->arts_manifest_ok ||
		    sep->arts_load_ran) {
			ret = -EALREADY;
			goto out;
		}
		ret = sep_arts_load_start(sep);
		mutex_lock(&sep->lock);
		sep->arts_loaded = !ret;
		mutex_unlock(&sep->lock);
		goto out;
	}
	arts_ep = sep_find_named_ep(sep, SEP_NAME_ARTS);
	if (arts_ep < 0) {
		ret = arts_ep == -1 ? -ENOENT : arts_ep;
		goto out;
	}
	if (!sep->eps[arts_ep].published) {
		ret = sep_ep_alloc(sep, arts_ep, SEP_ARTS_OOL_SIZE,
				   SEP_ARTS_OOL_SIZE);
		if (ret)
			goto out;
	}
	artr_ep = sep_find_named_ep(sep, SEP_NAME_ARTR);
	if (artr_ep >= 0 && !sep->eps[artr_ep].published) {
		ret = sep_ep_alloc(sep, artr_ep, SEP_ARTS_OOL_SIZE,
				   SEP_ARTS_OOL_SIZE);
		if (ret)
			goto out;
	}
	e = &sep->eps[arts_ep];
	if (!e->published || !e->send || e->send_len != SEP_ARTS_OOL_SIZE ||
	    arg->length > e->send_len) {
		ret = -ENODEV;
		goto out;
	}
	memset(e->send, 0, e->send_len);
	memcpy(e->send, im4m, arg->length);
	dcache_clean_poc((unsigned long)e->send,
			 (unsigned long)e->send + arg->length);
	sep->arts_manifest_len = arg->length;

	ret = sep_arts_manifest_start(sep);
	mutex_lock(&sep->lock);
	sep->arts_manifest_ok = !ret;
	mutex_unlock(&sep->lock);
	/*
	 * With the store of iOS sepOS loads its record through xART, not from
	 * an ART of the caller: the ticket alone is the whole request, and
	 * its verdict the result.
	 */
	if (ret || manifest_only)
		goto out;

	ret = sep_arts_load_start(sep);
	mutex_lock(&sep->lock);
	sep->arts_loaded = !ret;
	mutex_unlock(&sep->lock);
out:
	mutex_unlock(&sep->cfg_lock);
	kfree_sensitive(im4m);
	return ret;
}

static int sep_ctrl_sbio_init(struct sep_a9 *sep)
{
	static const u8 init_payload[4] = { 0x01, 0x00, 0x00, 0x00 };
	size_t replylen = 0, send_sz, recv_sz;
	struct sep_ep adv;
	u32 status = 0;
	int ep, ret;

	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	mutex_lock(&sep->cfg_lock);
	if (sep->xart_exclusive) {
		ret = -EBUSY;
		goto out;
	}
	if (!sep->running) {
		ret = -ENXIO;
		goto out;
	}
	ep = sep_find_named_ep(sep, SEP_NAME_SBIO);
	if (ep < 0) {
		ret = ep == -1 ? -ENOENT : ep;
		goto out;
	}
	/* Not after a refused record save: see sep_gl_shared_check(). */
	ret = sep_gl_shared_check(sep, ep, SEP_CMD_SBIO_INIT);
	if (ret)
		goto out;
	mutex_lock(&sep->lock);
	if (sep->sbio_ready && sep->sbio_ep == ep) {
		mutex_unlock(&sep->lock);
		ret = 0;
		goto out;
	}
	sep->sbio_first_select = sep->sbio_ep < 0;
	sep->sbio_ep = ep;
	sep->sbio_ready = false;
	adv = sep->eps[ep];
	mutex_unlock(&sep->lock);

	if (!adv.published) {
		send_sz = sep_ctrl_choose_ool_size(0x4000, adv.in_min,
						   adv.in_max);
		recv_sz = sep_ctrl_choose_ool_size(0x4000, adv.out_min,
						   adv.out_max);
		ret = sep_ep_alloc(sep, ep, send_sz, recv_sz);
		if (ret)
			goto out;
	}

	ret = sep_gt_transfer(sep, ep, SEP_CMD_SBIO_INIT, init_payload,
			      sizeof(init_payload), sep->last_out,
			      SEP_GT_MAX_TOTAL, &replylen, &status, NULL);
	if (!ret) {
		mutex_lock(&sep->lock);
		sep->sbio_ready = true;
		mutex_unlock(&sep->lock);
		dev_info(sep->dev, "sbio ep %#04x: init (0x73) acknowledged\n",
			 ep);
	}
out:
	mutex_unlock(&sep->cfg_lock);
	return ret;
}

static int sep_ctrl_set_no_ios(struct sep_a9 *sep,
			       const struct sep_a9_no_ios *arg)
{
	int ret = 0;

	if (arg->reserved[0] || arg->reserved[1])
		return -EINVAL;
	if (memcmp(arg->confirm, SEP_A9_NO_IOS_CONFIRM, SEP_A9_NO_IOS_LEN))
		return -EINVAL;
	/*
	 * Without the override the Linux-owned xART store cannot be selected.
	 * On A8 no other store is implemented, so the override is always
	 * there.  Where the store of an installed iOS can be served instead,
	 * the override exists only in a kernel that was built for a device
	 * without iOS.
	 */
	if (sep->soc != &sep_t7000 &&
	    !IS_ENABLED(CONFIG_APPLE_SEP_A9_LINUX_STORE))
		return -EOPNOTSUPP;

	mutex_lock(&sep->cfg_lock);
	mutex_lock(&sep->lock);
	/* One store per boot: not once the iOS store was selected. */
	if (sep->gl_mode != SEP_GL_OFF ||
	    (sep->xart_ran && !sep->xart_no_ios)) {
		ret = -EBUSY;
	} else if (!sep->xart_no_ios) {
		WRITE_ONCE(sep->xart_no_ios, true);
		WRITE_ONCE(sep_a9_no_ios_flag, true);
		dev_warn(sep->dev,
			 "xart-no-ios: override set; a Linux-owned xART store makes an installed iOS unbootable\n");
	}
	mutex_unlock(&sep->lock);
	mutex_unlock(&sep->cfg_lock);
	return ret;
}

static int sep_ctrl_sks_xfer(struct sep_a9 *sep, struct sep_a9_sks_xfer *arg)
{
	struct sep_ep *e, adv;
	u8 *in_buf = NULL, *out_buf = NULL;
	size_t rlen = 0, send_sz, recv_sz;
	u64 reply_msg = 0;
	u32 before;
	int sks_ep, ret;

	if (arg->tag > 0x7f || arg->in_len > U16_MAX ||
	    arg->in_len > SEP_A9_SKS_MAX || arg->out_len > SEP_A9_SKS_MAX)
		return -EINVAL;
	if ((arg->in_len && !arg->in_data) || (arg->out_len && !arg->out_data))
		return -EINVAL;

	if (arg->in_len) {
		in_buf = memdup_user(u64_to_user_ptr(arg->in_data),
				     arg->in_len);
		if (IS_ERR(in_buf))
			return PTR_ERR(in_buf);
	}
	out_buf = kvzalloc(SEP_A9_SKS_MAX, GFP_KERNEL);
	if (!out_buf) {
		kfree_sensitive(in_buf);
		return -ENOMEM;
	}

	mutex_lock(&sep->cfg_lock);
	if (sep->xart_exclusive || sep->raw_busy) {
		ret = -EBUSY;
		goto out_unlock;
	}
	if (!sep->running) {
		ret = -ENXIO;
		goto out_unlock;
	}
	sep->raw_busy = true;
	sep->raw_reply = 0;

	sks_ep = sep_find_named_ep(sep, SEP_NAME_SKS);
	if (sks_ep < 0) {
		ret = sks_ep == -1 ? -ENOENT : sks_ep;
		goto out_busy;
	}
	ret = sep_ep_policy_check(sep, sks_ep, arg->in_len > 0,
				  arg->in_len ? in_buf[0] : 0, false);
	if (ret)
		goto out_busy;
	/* Not after a refused record save: see sep_gl_shared_check(). */
	ret = sep_gl_shared_check(sep, sks_ep, -1);
	if (ret)
		goto out_busy;

	ret = sep_arts_wait_pending(sep);
	if (ret)
		goto out_busy;

	mutex_lock(&sep->lock);
	adv = sep->eps[sks_ep];
	mutex_unlock(&sep->lock);
	if (!adv.published) {
		send_sz = sep_ctrl_choose_ool_size(0x8000, adv.in_min,
						   adv.in_max);
		recv_sz = sep_ctrl_choose_ool_size(0x8000, adv.out_min,
						   adv.out_max);
		ret = sep_ep_alloc(sep, sks_ep, send_sz, recv_sz);
		if (ret)
			goto out_busy;
	}
	e = &sep->eps[sks_ep];
	if (!e->published || !e->send || !e->recv || arg->in_len > e->send_len) {
		ret = -ENODEV;
		goto out_busy;
	}
	ret = sep_arts_wait_pending(sep);
	if (ret)
		goto out_busy;

	if (arg->in_len) {
		memcpy(e->send, in_buf, arg->in_len);
		dcache_clean_poc((unsigned long)e->send,
				 (unsigned long)e->send + arg->in_len);
	}
	before = readl(sep->mbox + SEP_MBOX_SND_STS);
	if (!(before & SEP_MBOX_STS_EMPTY)) {
		ret = -EBUSY;
		goto out_wipe;
	}
	reinit_completion(&sep->raw_done);
	mutex_lock(&sep->lock);
	sep->raw_ep = sks_ep;
	sep->raw_tag = (u8)arg->tag;
	sep->raw_seq++;
	sep->raw_waiting = true;
	mutex_unlock(&sep->lock);

	ret = sep_send_raw(sep, sks_ep, (u8)arg->tag, sep->raw_seq, 0,
			   (u32)arg->in_len << 16);
	if (!ret)
		ret = sep_tx_drain(sep, before, "sks ep %#04x tag %#04x",
				   sks_ep, arg->tag);
	if (!ret)
		ret = sep_raw_wait(sep);

	mutex_lock(&sep->lock);
	sep->raw_waiting = false;
	reply_msg = sep->raw_reply;
	mutex_unlock(&sep->lock);

	if (!ret) {
		size_t reported = SEP_MSG_GET_DATA(reply_msg) >> 16;

		if (reported > e->recv_len || reported > SEP_A9_SKS_MAX) {
			ret = -EPROTO;
		} else {
			rlen = reported;
			if (rlen) {
				dcache_inval_poc((unsigned long)e->recv,
						 (unsigned long)e->recv + rlen);
				memcpy(out_buf, e->recv, rlen);
			}
		}
	}
out_wipe:
	if (arg->in_len) {
		memzero_explicit(e->send, arg->in_len);
		dcache_clean_poc((unsigned long)e->send,
				 (unsigned long)e->send + arg->in_len);
	}
out_busy:
	sep->raw_busy = false;
out_unlock:
	mutex_unlock(&sep->cfg_lock);

	if (!ret) {
		if (rlen > arg->out_len) {
			ret = -ENOSPC;
		} else if (rlen &&
			   copy_to_user(u64_to_user_ptr(arg->out_data),
					out_buf, rlen)) {
			ret = -EFAULT;
		} else {
			arg->reply_msg = reply_msg;
			arg->result = 0;
			arg->out_len = (u32)rlen;
		}
	}
	kfree_sensitive(in_buf);
	kvfree_sensitive(out_buf, SEP_A9_SKS_MAX);
	return ret;
}

static int sep_ctrl_art_save_read(struct sep_a9 *sep,
				  struct sep_a9_art_save *arg,
				  struct sep_a9_art_save __user *uarg)
{
	struct sep_arts_save_record *rec;
	u32 gen, stored, der_len, raw_len, valid;
	size_t length;
	u8 *copy;
	int ret = 0;

	copy = kvzalloc(SEP_ARTS_SAVE_SLOTS * SEP_ARTS_OOL_SIZE, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	mutex_lock(&sep->lock);
	if (sep->arts_save.aborted) {
		ret = -ECANCELED;
		mutex_unlock(&sep->lock);
		goto out;
	}
	if (sep->arts_save.overflow) {
		ret = -EOVERFLOW;
		mutex_unlock(&sep->lock);
		goto out;
	}
	if (!sep->arts_save.pending || !sep->arts_save.stored) {
		ret = -ENODATA;
		mutex_unlock(&sep->lock);
		goto out;
	}
	gen = sep->arts_save.count;
	stored = sep->arts_save.stored;
	length = (size_t)stored * SEP_ARTS_OOL_SIZE;
	rec = &sep->arts_save.record[stored - 1];
	der_len = (u32)rec->der_len;
	raw_len = (u32)rec->raw_len;
	valid = rec->valid ? 1U : 0U;
	memcpy(copy, sep->arts_save.art, length);
	mutex_unlock(&sep->lock);

	if (arg->data_len < length) {
		ret = -ENOSPC;
		goto out;
	}
	if (!arg->data ||
	    copy_to_user(u64_to_user_ptr(arg->data), copy, length)) {
		ret = -EFAULT;
		goto out;
	}

	arg->generation = gen;
	arg->stored = stored;
	arg->der_len = der_len;
	arg->raw_len = raw_len;
	arg->valid = valid;
	arg->data_len = (u32)length;

	/*
	 * Copy both the payload and metadata struct to userspace before
	 * marking the generation exported so an EFAULT on either buffer can
	 * never make a subsequent SAVED reply eligible.
	 */
	if (copy_to_user(uarg, arg, sizeof(*arg))) {
		ret = -EFAULT;
		goto out;
	}

	mutex_lock(&sep->lock);
	if (sep->arts_save.aborted) {
		ret = -ECANCELED;
	} else if (sep->arts_save.overflow) {
		ret = -EOVERFLOW;
	} else if (!sep->arts_save.pending || sep->arts_save.count != gen ||
		   !sep_arts_save_mark_exported(&sep->arts_save, gen, length)) {
		ret = -ESTALE;
	}
	mutex_unlock(&sep->lock);
out:
	kvfree_sensitive(copy, SEP_ARTS_SAVE_SLOTS * SEP_ARTS_OOL_SIZE);
	return ret;
}

static int sep_ctrl_xart_start(struct sep_a9 *sep,
			       const struct sep_a9_xart_start *arg)
{
	struct sep_xart_word request;
	u64 raw = 0;
	u32 before;
	int ep, ret = 0;

	if (arg->flags || arg->tag > 0xff)
		return -EINVAL;
	if (sep_xart_blocks_unrelated_io(sep))
		return -EBUSY;

	mutex_lock(&sep->cfg_lock);
	if (sep->gl_mode == SEP_GL_OFF && !sep->xart_no_ios) {
		ret = -EPERM;
		goto out;
	}
	/*
	 * With the iOS store only a query that the kernel saw is answered:
	 * the caller cannot say which word of sepOS gets capability 1.
	 */
	if (sep->gl_mode != SEP_GL_OFF && arg->cap_query) {
		ret = -EINVAL;
		goto out;
	}
	if (!sep->running || sep->xart_ran) {
		ret = sep->running ? -EALREADY : -ENXIO;
		goto out;
	}
	ep = sep_find_named_ep(sep, SEP_NAME_XARM);
	if (ep < 0) {
		ret = ep == -1 ? -ENOENT : ep;
		goto out;
	}
	if (!sep->eps[ep].published) {
		size_t send_sz, recv_sz;
		struct sep_ep adv;

		mutex_lock(&sep->lock);
		adv = sep->eps[ep];
		mutex_unlock(&sep->lock);
		send_sz = sep_ctrl_choose_ool_size(SEP_XART_OOL_SIZE,
						   adv.in_min, adv.in_max);
		recv_sz = sep_ctrl_choose_ool_size(SEP_XART_OOL_SIZE,
						   adv.out_min, adv.out_max);
		ret = sep_ep_alloc(sep, ep, send_sz, recv_sz);
		if (ret)
			goto out;
	}

	mutex_lock(&sep->lock);
	if (!sep->eps[ep].published || !sep->eps[ep].send ||
	    !sep->eps[ep].recv ||
	    sep->eps[ep].send_len < SEP_XART_OOL_SIZE ||
	    sep->eps[ep].recv_len < SEP_XART_OOL_SIZE) {
		ret = -ENODEV;
		goto out_lock;
	}
	if (!sep->xart_cap_matches && arg->cap_query &&
	    sep_xart_is_capability_query(arg->cap_query, ep)) {
		sep->xart_cap_query = arg->cap_query;
		sep->xart_cap_matches = 1;
	}
	if (sep->xart_cap_matches != 1) {
		ret = sep->xart_cap_matches ? -EEXIST : -ENOENT;
		goto out_lock;
	}
	raw = sep->xart_cap_query;
	sep_xart_unpack(raw, &request);
	if (request.ep != ep || request.tag != arg->tag) {
		ret = -ENOENT;
		goto out_lock;
	}
	sep->xart_ep = ep;
	sep->xart_generation++;
	sep->xart_enabled = true;
	sep->xart_ran = true;
	sep->xart_stopped = false;
	sep->xart_phase = SEP_XART_EXPECT_MISS;
	sep->xart_saved_len = 0;
	sep->xart_final_len = 0;
	sep->xart_final_verified = false;
	sep->xart_cleanup_confirmed = false;
	sep_xart_scrub_log_locked(sep);
	sep->xart_cap_query = 0;
	sep->xart_cap_matches = 0;
out_lock:
	mutex_unlock(&sep->lock);
	if (ret)
		goto out;

	sep_xart_unpack(raw, &request);
	request.flags = 1;
	before = readl(sep->mbox + SEP_MBOX_SND_STS);
	ret = sep_send_word(sep, sep_xart_response(&request,
						   SEP_XART_RESULT_OK, 0));
	if (!ret)
		ret = sep_tx_drain(sep, before, "xart-ram capability-1");
	if (ret) {
		mutex_lock(&sep->lock);
		sep_xart_stop_locked(sep);
		mutex_unlock(&sep->lock);
	} else if (sep->gl_mode == SEP_GL_RW) {
		dev_info(sep->dev,
			 "xart-gl: capability 1 sent; serving the iOS store read-write\n");
	} else if (sep->gl_mode != SEP_GL_OFF) {
		dev_info(sep->dev,
			 "xart-gl: capability 1 sent; serving the iOS store read-only\n");
	} else {
		dev_info(sep->dev,
			 "xart: one-shot capability-1 responder enabled\n");
	}
out:
	memzero_explicit(&request, sizeof(request));
	memzero_explicit(&raw, sizeof(raw));
	mutex_unlock(&sep->cfg_lock);
	return ret;
}

/*
 * SEP_A9_XART_GET_INFO: what store this boot serves, whether the responder
 * still answers, and the counters of the store of iOS.  It changes nothing
 * and sends nothing.  The tag is that of the capability query the kernel
 * holds for SEP_A9_XART_START; the query itself is not given out.
 */
static void sep_ctrl_xart_get_info(struct sep_a9 *sep,
				   struct sep_a9_xart_info *info)
{
	struct sep_xart_word query;

	memset(info, 0, sizeof(*info));
	info->size = sizeof(*info);

	mutex_lock(&sep->lock);
	if (sep->gl_mode == SEP_GL_RW && !sep->gl_demoted)
		info->mode = SEP_A9_XART_MODE_SHARED_RW;
	else if (sep->gl_mode != SEP_GL_OFF)
		info->mode = SEP_A9_XART_MODE_SHARED_RO;
	else if (sep->xart_no_ios)
		info->mode = SEP_A9_XART_MODE_LINUX;
	else
		info->mode = SEP_A9_XART_MODE_NONE;

	if (!sep->xart_ran)
		info->state = SEP_A9_XART_STATE_IDLE;
	else if (sep->xart_enabled && !sep->xart_stopped)
		info->state = SEP_A9_XART_STATE_SERVING;
	else
		info->state = SEP_A9_XART_STATE_STOPPED;

	if (sep->gl_save_refused)
		info->flags |= SEP_A9_XART_INFO_SAVE_REFUSED;
	if (sep->gl_demoted)
		info->flags |= SEP_A9_XART_INFO_DEMOTED;
	if (sep->gl_vwc)
		info->flags |= SEP_A9_XART_INFO_WRITE_CACHE;
	if (sep->gl_fua)
		info->flags |= SEP_A9_XART_INFO_FUA;
	if (sep->xart_cap_matches == 1) {
		sep_xart_unpack(sep->xart_cap_query, &query);
		info->flags |= SEP_A9_XART_INFO_CAP_QUERY;
		info->cap_tag = query.tag;
		info->cap_ep = query.ep;
		memzero_explicit(&query, sizeof(query));
	} else if (sep->xart_cap_matches > 1) {
		info->flags |= SEP_A9_XART_INFO_CAP_AMBIGUOUS;
	}

	info->slots = sep->gl_slots;
	info->used = sep->gl_used;
	info->max_generation = sep->gl_max_generation;
	info->gets_served = sep->gl_gets_served;
	info->refused_saves = sep->gl_refused_saves;
	info->writes = sep->gl_writes;
	info->wipes = sep->gl_wipes;
	info->deletes = sep->gl_deletes;
	info->deletes_absent = sep->gl_deletes_absent;
	info->write_errors = sep->gl_write_errors;
	info->flush_errors = sep->gl_flush_errors;
	info->verify_errors = sep->gl_verify_errors;
	info->crc_refused = sep->gl_crc_refused;
	mutex_unlock(&sep->lock);
}

static int sep_ctrl_xart_store_load(struct sep_a9 *sep,
				    const struct sep_a9_blob *arg)
{
	u8 *new_lockers[ARRAY_SIZE(sep->xart_locker)] = { };
	unsigned int i, lockers = 0;
	size_t n = 4, lockers_start;
	int ret = -EINVAL;
	u8 *in;

	if (arg->flags || arg->length < 24 ||
	    arg->length > SEP_A9_XART_STORE_MAX || !arg->data)
		return -EINVAL;
	in = vmemdup_user(u64_to_user_ptr(arg->data), arg->length);
	if (IS_ERR(in))
		return PTR_ERR(in);

	/* Validate the whole XAS1 image and pre-allocate lockers outside locks. */
	if (memcmp(in, "XAS1", 4))
		goto out_free;
	for (i = 0; i < SEP_XART_NS_COUNT; i++) {
		u32 len;

		if (n + 8 > arg->length)
			goto out_free;
		len = get_unaligned_le32(in + n + 4);
		if (len > SEP_XART_MAX_PAYLOAD || n + 8 + len > arg->length)
			goto out_free;
		n += 8 + len;
	}
	if (n + 4 > arg->length)
		goto out_free;
	lockers = get_unaligned_le32(in + n);
	n += 4;
	if (lockers > ARRAY_SIZE(sep->xart_locker))
		goto out_free;
	lockers_start = n;
	for (i = 0; i < lockers; i++) {
		u32 len;

		if (n + 24 > arg->length)
			goto out_free;
		len = get_unaligned_le32(in + n + 20);
		if (get_unaligned_le32(in + n) > 1 ||
		    len > SEP_XART_MAX_PAYLOAD || n + 24 + len > arg->length)
			goto out_free;
		n += 24 + len;
	}
	if (n != arg->length)
		goto out_free;

	n = lockers_start;
	for (i = 0; i < lockers; i++) {
		u32 len = get_unaligned_le32(in + n + 20);

		if (len) {
			new_lockers[i] = kmemdup(in + n + 24, len, GFP_KERNEL);
			if (!new_lockers[i]) {
				ret = -ENOMEM;
				goto out_lockers;
			}
		}
		n += 24 + len;
	}

	mutex_lock(&sep->cfg_lock);
	mutex_lock(&sep->lock);
	if (!sep->xart_no_ios) {
		ret = -EPERM;
		goto out_unlock;
	}
	if (sep->xart_ran || sep->gl_mode != SEP_GL_OFF) {
		ret = -EBUSY;
		goto out_unlock;
	}
	n = 4;
	for (i = 0; i < SEP_XART_NS_COUNT; i++) {
		u32 valid = get_unaligned_le32(in + n);
		u32 len = get_unaligned_le32(in + n + 4);

		memzero_explicit(sep->xart_record[i], SEP_XART_MAX_PAYLOAD);
		memcpy(sep->xart_record[i], in + n + 8, len);
		sep->xart_record_len[i] = len;
		sep->xart_record_valid[i] = valid && len;
		n += 8 + len;
	}
	n += 4;
	for (i = 0; i < ARRAY_SIZE(sep->xart_locker); i++) {
		kfree_sensitive(sep->xart_locker[i].data);
		memset(&sep->xart_locker[i], 0, sizeof(sep->xart_locker[i]));
	}
	for (i = 0; i < lockers; i++) {
		u32 len = get_unaligned_le32(in + n + 20);

		sep->xart_locker[i].data = new_lockers[i];
		new_lockers[i] = NULL;
		sep->xart_locker[i].len = len;
		sep->xart_locker[i].ns = get_unaligned_le32(in + n);
		memcpy(sep->xart_locker[i].uuid, in + n + 4, 16);
		sep->xart_locker[i].used = true;
		n += 24 + len;
	}
	ret = 0;
	dev_info(sep->dev, "xart-store: loaded user=%u sep=%u lockers=%u\n",
		 sep->xart_record_valid[0], sep->xart_record_valid[1], lockers);
out_unlock:
	mutex_unlock(&sep->lock);
	mutex_unlock(&sep->cfg_lock);
out_lockers:
	for (i = 0; i < lockers; i++)
		kfree_sensitive(new_lockers[i]);
out_free:
	kvfree_sensitive(in, arg->length);
	return ret;
}

static int sep_ctrl_xart_store_save(struct sep_a9 *sep,
				    struct sep_a9_blob *arg)
{
	size_t cap = 16 + 2 * (8 + SEP_XART_MAX_PAYLOAD) +
		     ARRAY_SIZE(sep->xart_locker) * (24 + SEP_XART_MAX_PAYLOAD);
	unsigned int i, lockers = 0;
	size_t n = 0;
	u8 *out;
	int ret = 0;

	if (arg->flags || (arg->length && !arg->data))
		return -EINVAL;
	out = kvzalloc(cap, GFP_KERNEL);
	if (!out)
		return -ENOMEM;

	mutex_lock(&sep->lock);
	if (!sep->xart_no_ios) {
		ret = -EPERM;
		mutex_unlock(&sep->lock);
		goto out_free;
	}
	memcpy(out, "XAS1", 4);
	n = 4;
	for (i = 0; i < SEP_XART_NS_COUNT; i++) {
		size_t len = sep->xart_record_valid[i] ? sep->xart_record_len[i] : 0;

		put_unaligned_le32(sep->xart_record_valid[i], out + n);
		put_unaligned_le32(len, out + n + 4);
		memcpy(out + n + 8, sep->xart_record[i], len);
		n += 8 + len;
	}
	for (i = 0; i < ARRAY_SIZE(sep->xart_locker); i++)
		lockers += sep->xart_locker[i].used;
	put_unaligned_le32(lockers, out + n);
	n += 4;
	for (i = 0; i < ARRAY_SIZE(sep->xart_locker); i++) {
		if (!sep->xart_locker[i].used)
			continue;
		put_unaligned_le32(sep->xart_locker[i].ns, out + n);
		memcpy(out + n + 4, sep->xart_locker[i].uuid, 16);
		put_unaligned_le32(sep->xart_locker[i].len, out + n + 20);
		memcpy(out + n + 24, sep->xart_locker[i].data,
		       sep->xart_locker[i].len);
		n += 24 + sep->xart_locker[i].len;
	}
	mutex_unlock(&sep->lock);

	if (arg->length < n) {
		ret = -ENOSPC;
	} else if (copy_to_user(u64_to_user_ptr(arg->data), out, n)) {
		ret = -EFAULT;
	} else {
		arg->length = (u32)n;
	}
out_free:
	kvfree_sensitive(out, cap);
	return ret;
}

static int sep_ctrl_art_save_reply(struct sep_a9 *sep,
				   const struct sep_a9_art_reply *arg)
{
	/* Not after a refused record save: see sep_gl_shared_check(). */
	if (sep_gl_save_refused(sep))
		return -EPERM;

	switch (arg->action) {
	case SEP_A9_ART_REPLY_SAVED:
		if (!arg->generation)
			return -EINVAL;
		return sep_arts_save_answer(sep, arg->generation);
	case SEP_A9_ART_REPLY_REJECT:
		if (arg->generation)
			return -EINVAL;
		return sep_arts_save_answer(sep, 0);
	case SEP_A9_ART_REPLY_ABORT:
		return sep_arts_save_abort_locked(sep, arg->generation);
	default:
		return -EINVAL;
	}
}

static int sep_ctrl_open(struct inode *inode, struct file *file)
{
	int ret = 0;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	down_read(&sep_ctrl_rwsem);
	if (!sep_ctrl_sep)
		ret = -ENODEV;
	up_read(&sep_ctrl_rwsem);
	if (ret)
		return ret;
	return nonseekable_open(inode, file);
}

static __poll_t sep_ctrl_poll(struct file *file, poll_table *wait)
{
	__poll_t mask = 0;
	struct sep_a9 *sep;

	poll_wait(file, &sep_ctrl_wq, wait);

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (!sep) {
		mask = EPOLLHUP | EPOLLERR;
		goto out;
	}
	mutex_lock(&sep->lock);
	if (sep_arts_save_blocks_timeout(&sep->arts_save) ||
	    sep->arts_save.aborted || sep->arts_save.overflow)
		mask |= EPOLLIN | EPOLLRDNORM;
	if (sep->gl_save_refused)
		mask |= EPOLLPRI;
	mutex_unlock(&sep->lock);
out:
	up_read(&sep_ctrl_rwsem);
	return mask;
}

static long sep_ctrl_ioctl(struct file *file, unsigned int cmd,
			   unsigned long uarg)
{
	void __user *user = (void __user *)uarg;
	struct sep_a9 *sep;
	int ret;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (!sep) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case SEP_A9_GET_STATUS: {
		struct sep_a9_status st;

		ret = sep_ctrl_get_status(sep, &st);
		if (!ret && copy_to_user(user, &st, sizeof(st)))
			ret = -EFAULT;
		break;
	}
	case SEP_A9_GET_ENDPOINTS: {
		struct sep_a9_endpoints *eps;

		eps = kzalloc(sizeof(*eps), GFP_KERNEL);
		if (!eps) {
			ret = -ENOMEM;
			break;
		}
		ret = sep_ctrl_get_endpoints(sep, eps);
		if (!ret && copy_to_user(user, eps, sizeof(*eps)))
			ret = -EFAULT;
		kfree(eps);
		break;
	}
	case SEP_A9_BOOT: {
		struct sep_a9_boot arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_boot(sep, &arg);
		break;
	}
	case SEP_A9_START:
		ret = sep_ctrl_start(sep);
		break;
	case SEP_A9_ARTS_INIT: {
		struct sep_a9_blob arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_arts_init(sep, &arg);
		break;
	}
	case SEP_A9_SBIO_INIT:
		ret = sep_ctrl_sbio_init(sep);
		break;
	case SEP_A9_SET_NO_IOS: {
		struct sep_a9_no_ios arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_set_no_ios(sep, &arg);
		memzero_explicit(&arg, sizeof(arg));
		break;
	}
	case SEP_A9_SKS_XFER: {
		struct sep_a9_sks_xfer arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_sks_xfer(sep, &arg);
		if (!ret && copy_to_user(user, &arg, sizeof(arg)))
			ret = -EFAULT;
		break;
	}
	case SEP_A9_ART_SAVE_READ: {
		struct sep_a9_art_save arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_art_save_read(sep, &arg, user);
		break;
	}
	case SEP_A9_ART_SAVE_REPLY: {
		struct sep_a9_art_reply arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_art_save_reply(sep, &arg);
		break;
	}
	case SEP_A9_XART_START: {
		struct sep_a9_xart_start arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_xart_start(sep, &arg);
		memzero_explicit(&arg, sizeof(arg));
		break;
	}
	case SEP_A9_XART_GET_INFO: {
		struct sep_a9_xart_info info;

		sep_ctrl_xart_get_info(sep, &info);
		ret = copy_to_user(user, &info, sizeof(info)) ? -EFAULT : 0;
		break;
	}
	case SEP_A9_XART_SHARED_SELECT: {
		struct sep_a9_xart_shared arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		/* Not implemented for the A8 store layout: A8 is unchanged. */
		if (sep->soc == &sep_t7000)
			ret = -EOPNOTSUPP;
		else
			ret = sep_ctrl_xart_shared_select(sep, &arg);
		break;
	}
	case SEP_A9_XART_STORE_LOAD: {
		struct sep_a9_blob arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_xart_store_load(sep, &arg);
		break;
	}
	case SEP_A9_XART_STORE_SAVE: {
		struct sep_a9_blob arg;

		if (copy_from_user(&arg, user, sizeof(arg))) {
			ret = -EFAULT;
			break;
		}
		ret = sep_ctrl_xart_store_save(sep, &arg);
		if (!ret && copy_to_user(user, &arg, sizeof(arg)))
			ret = -EFAULT;
		break;
	}
	default:
		ret = -ENOTTY;
		break;
	}
out:
	up_read(&sep_ctrl_rwsem);
	return ret;
}

static const struct file_operations sep_ctrl_fops = {
	.owner = THIS_MODULE,
	.open = sep_ctrl_open,
	.poll = sep_ctrl_poll,
	.unlocked_ioctl = sep_ctrl_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static ssize_t running_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct sep_a9 *sep;
	unsigned int val = 0;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (sep)
		val = READ_ONCE(sep->running) ? 1U : 0U;
	up_read(&sep_ctrl_rwsem);
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(running);

static ssize_t xart_no_ios_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct sep_a9 *sep;
	unsigned int val = 0;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (sep)
		val = READ_ONCE(sep->xart_no_ios) ? 1U : 0U;
	up_read(&sep_ctrl_rwsem);
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(xart_no_ios);

static ssize_t xart_mode_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	const char *mode = "off";
	struct sep_a9 *sep;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (sep) {
		mutex_lock(&sep->lock);
		if (sep->gl_mode == SEP_GL_RW && !sep->gl_demoted)
			mode = "shared-rw";
		else if (sep->gl_mode != SEP_GL_OFF)
			mode = "shared-ro";
		else if (sep->xart_no_ios)
			mode = "no-ios";
		mutex_unlock(&sep->lock);
	}
	up_read(&sep_ctrl_rwsem);
	return sysfs_emit(buf, "%s\n", mode);
}
static DEVICE_ATTR_RO(xart_mode);

static ssize_t xart_save_refused_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct sep_a9 *sep;
	unsigned int val = 0;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (sep) {
		mutex_lock(&sep->lock);
		val = sep->gl_save_refused ? 1U : 0U;
		mutex_unlock(&sep->lock);
	}
	up_read(&sep_ctrl_rwsem);
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(xart_save_refused);

static ssize_t save_count_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct sep_a9 *sep;
	unsigned int val = 0;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (sep) {
		mutex_lock(&sep->lock);
		val = sep->arts_save.count;
		mutex_unlock(&sep->lock);
	}
	up_read(&sep_ctrl_rwsem);
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(save_count);

static ssize_t save_faults_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct sep_a9 *sep;
	unsigned int val = 0;

	down_read(&sep_ctrl_rwsem);
	sep = sep_ctrl_sep;
	if (sep) {
		mutex_lock(&sep->lock);
		val = sep->arts_save.faults;
		mutex_unlock(&sep->lock);
	}
	up_read(&sep_ctrl_rwsem);
	return sysfs_emit(buf, "%u\n", val);
}
static DEVICE_ATTR_RO(save_faults);

static struct attribute *sep_ctrl_attrs[] = {
	&dev_attr_running.attr,
	&dev_attr_xart_no_ios.attr,
	&dev_attr_xart_mode.attr,
	&dev_attr_xart_save_refused.attr,
	&dev_attr_save_count.attr,
	&dev_attr_save_faults.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sep_ctrl);

static struct miscdevice sep_ctrl_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "sep-a9",
	.mode = 0600,
	.fops = &sep_ctrl_fops,
	.groups = sep_ctrl_groups,
};

static ssize_t sep_dbg_tz_status_read(struct file *file, char __user *ubuf,
				      size_t count, loff_t *ppos)
{
	struct sep_a9 *sep = file->private_data;
	char buf[512];
	ssize_t len = 0;

	if (sep->tz_regs) {
		u32 tz0_first = readl(sep->tz_regs + 0x00);
		u32 tz0_last = readl(sep->tz_regs + 0x04);
		u32 tz1_first = readl(sep->tz_regs + 0x08);
		u32 tz1_last = readl(sep->tz_regs + 0x0c);
		u32 tz0_lock = readl(sep->tz_regs + 0x10);
		u32 tz1_lock = readl(sep->tz_regs + 0x14);
		u64 tz0_base = sep->soc->dram_base + ((u64)tz0_first << 12);
		u64 tz0_size = tz0_last < tz0_first ? 0 :
			((u64)tz0_last - tz0_first + 1) << 12;
		u64 tz1_base = sep->soc->dram_base + ((u64)tz1_first << 12);
		u64 tz1_size = tz1_last < tz1_first ? 0 :
			((u64)tz1_last - tz1_first + 1) << 12;
		int overlap = tz0_size ? region_intersects(tz0_base, tz0_size,
							   IORESOURCE_SYSTEM_RAM,
							   IORES_DESC_NONE) : -1;

		len += scnprintf(buf + len, sizeof(buf) - len,
				 "tz0 %s raw=%08x..%08x base=%llx size=%llx ram_disjoint=%d\n",
				 tz0_lock ? "locked" : "UNLOCKED",
				 tz0_first, tz0_last, tz0_base, tz0_size,
				 overlap == REGION_DISJOINT);
		len += scnprintf(buf + len, sizeof(buf) - len,
				 "tz1 %s raw=%08x..%08x base=%llx size=%llx\n",
				 tz1_lock ? "locked" : "UNLOCKED",
				 tz1_first, tz1_last, tz1_base, tz1_size);
	} else {
		len += scnprintf(buf + len, sizeof(buf) - len, "tz: unmapped\n");
	}

	if (sep->fuse_regs) {
		u32 v = readl(sep->fuse_regs);

		len += scnprintf(buf + len, sizeof(buf) - len,
				 "fuse_lock=%08x locked=%u\n",
				 v, (unsigned int)!!(v & BIT(31)));
	} else {
		len += scnprintf(buf + len, sizeof(buf) - len,
				 "fuse_lock: unmapped\n");
	}

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct file_operations sep_dbg_tz_status_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sep_dbg_tz_status_read,
};

/* Read-only diagnostic snapshots; operational control uses /dev/sep-a9 and sysfs. */
static void sep_debugfs_init(struct sep_a9 *sep)
{
	sep->dbg = debugfs_create_dir("sep-a9", NULL);
	if (IS_ERR_OR_NULL(sep->dbg)) {
		sep->dbg = NULL;
		return;
	}

	debugfs_create_file("tz-status", 0444, sep->dbg, sep,
			    &sep_dbg_tz_status_fops);
	debugfs_create_file("status", 0444, sep->dbg, sep, &sep_dbg_status_fops);
	debugfs_create_file("log", 0444, sep->dbg, sep, &sep_dbg_log_fops);
	debugfs_create_file("endpoints", 0444, sep->dbg, sep,
			    &sep_dbg_endpoints_fops);
	debugfs_create_file("fifo", 0444, sep->dbg, sep, &sep_dbg_fifo_fops);
	debugfs_create_file("notify_summary", 0400, sep->dbg, sep,
			    &sep_notify_summary_fops);
	debugfs_create_file("notify_counts", 0400, sep->dbg, sep,
			    &sep_notify_counts_fops);
	debugfs_create_file("notify", 0444, sep->dbg, sep, &sep_dbg_notify_fops);
}

/* Let the xART worker run again, and start it for a request that was kept. */
static bool sep_pm_xart_wake(struct sep_a9 *sep)
{
	bool deferred;

	mutex_lock(&sep->lock);
	deferred = sep->xart_deferred;
	sep->xart_sleeping = false;
	sep->xart_deferred = false;
	if (sep->xart_pending)
		queue_work(system_unbound_wq, &sep->xart_work);
	mutex_unlock(&sep->lock);
	return deferred;
}

/*
 * sepOS keeps running over s2idle and may ask for its store at any time, and
 * the worker that serves it is not freezable.  iOS orders the two: the NVMe
 * driver stops its controller only after the SEP has said that it may sleep,
 * and takes the SEP's storage traffic again only after the controller is
 * back.  The same order here, without a message to sepOS, whose power state
 * does not change: before anything is frozen the worker is stopped and what
 * it had begun is on the disk; a request that comes during the sleep is kept
 * and served after every device has resumed.
 *
 * The sleep is refused while a request is not answered, because sepOS waits
 * for it, and after a main record save was refused, because sepOS may then
 * hold a record that no store has.
 *
 * A notifier and not dev_pm_ops: this runs before the freezer, and the
 * resume half after the last device.  A notifier that refuses gets no
 * PM_POST_SUSPEND, so the refusal undoes its own half.
 */
static int sep_pm_notify(struct notifier_block *nb, unsigned long action,
			 void *data)
{
	struct sep_a9 *sep = container_of(nb, struct sep_a9, pm_nb);
	bool pending, refused;

	/* Only the store of iOS is on a disk that sleeps. */
	if (READ_ONCE(sep->gl_mode) == SEP_GL_OFF)
		return NOTIFY_DONE;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		mutex_lock(&sep->lock);
		sep->xart_sleeping = true;
		mutex_unlock(&sep->lock);
		flush_work(&sep->xart_work);
		/* Wait for a store operation that did not come from the worker. */
		mutex_lock(&sep->gl_io_lock);
		mutex_unlock(&sep->gl_io_lock);
		mutex_lock(&sep->lock);
		pending = sep->xart_pending;
		refused = sep->gl_save_refused;
		mutex_unlock(&sep->lock);
		if (!pending && !refused)
			return NOTIFY_OK;
		sep_pm_xart_wake(sep);
		if (pending)
			dev_warn(sep->dev,
				 "sleep refused: xART request pending\n");
		else
			dev_warn(sep->dev,
				 "sleep refused: a main record save was refused in this boot\n");
		return notifier_from_errno(-EBUSY);
	case PM_POST_SUSPEND:
		dev_info(sep->dev, "resumed, xART deferred=%d\n",
			 sep_pm_xart_wake(sep));
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

static int sep_probe(struct platform_device *pdev)
{
	struct sep_a9 *sep;
	struct resource *res;
	char line[192];

	sep = devm_kzalloc(&pdev->dev, sizeof(*sep), GFP_KERNEL);
	if (!sep)
		return -ENOMEM;
	sep->eps = devm_kcalloc(&pdev->dev, SEP_EP_COUNT, sizeof(*sep->eps),
				GFP_KERNEL);
	if (!sep->eps)
		return -ENOMEM;
	sep->xart_request_data = devm_kzalloc(&pdev->dev,
					      SEP_XART_MAX_PAYLOAD, GFP_KERNEL);
	sep->xart_record[0] = devm_kzalloc(&pdev->dev, SEP_XART_MAX_PAYLOAD,
					    GFP_KERNEL);
	sep->xart_record[1] = devm_kzalloc(&pdev->dev, SEP_XART_MAX_PAYLOAD,
					    GFP_KERNEL);
	sep->arts_save.art = devm_kzalloc(&pdev->dev,
					  SEP_ARTS_SAVE_SLOTS * SEP_ARTS_OOL_SIZE,
					  GFP_KERNEL);
	if (!sep->xart_request_data || !sep->xart_record[0] ||
	    !sep->xart_record[1] || !sep->arts_save.art)
		return -ENOMEM;

	sep->dev = &pdev->dev;
	sep->soc = device_get_match_data(sep->dev) ?: &sep_s800x;
	mutex_init(&sep->lock);
	mutex_init(&sep->tx_lock);
	mutex_init(&sep->cfg_lock);
	mutex_init(&sep->gl_io_lock);
	init_completion(&sep->gt_ev);
	init_completion(&sep->arts_done);
	init_completion(&sep->arts_load_done);
	init_completion(&sep->raw_done);
	sep->raw_ep = -1;
	INIT_DELAYED_WORK(&sep->poll, sep_poll_work);
	INIT_WORK(&sep->xart_work, sep_xart_work);
	sep->poll_us = 10000;
	sep->sbio_ep = -1;
	sep->last_ep = -1;
	sep->arts_ep = -1;
	sep->arts_result = SEP_ARTS_NEVER;
	sep->gt_ep = 0xff;

	/*
	 * Scratch buffer for one whole GenericTransfer reply, so the engine's
	 * own limit is what bounds a reply and not this buffer.
	 */
	sep->last_out = devm_kzalloc(&pdev->dev, SEP_GT_MAX_TOTAL, GFP_KERNEL);
	if (!sep->last_out)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	sep->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(sep->base))
		return PTR_ERR(sep->base);

	sep->mbox = sep->base + sep->soc->regs->mbox;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "tz");
	if (res) {
		/*
		 * The TZ0/TZ1 status registers sit inside the MCC MMIO block
		 * claimed by apple-mcc-s5l8960x, and sep-a9 only reads them.
		 * Map without requesting exclusive ownership of the region.
		 */
		sep->tz_regs = devm_ioremap(&pdev->dev, res->start,
					    resource_size(res));
	}
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "fuse-lock")) {
		void __iomem *fuse = devm_platform_ioremap_resource_byname(pdev, "fuse-lock");

		if (!IS_ERR(fuse))
			sep->fuse_regs = fuse;
	}

	/*
	 * No SEP write here; the mailbox is armed through SEP_A9_START. The
	 * only access is this read-only snapshot, and its SEP reads happen only
	 * if the PMGR word says on. sep-a9 probes before pmgr-pwrstate, so this
	 * PMGR word is the one the bootloader chain left.
	 */
	sep_core_snapshot(sep, &sep->probe_snap);
	sep_core_print(sep, line, sizeof(line), &sep->probe_snap);
	dev_info(&pdev->dev, "probe: %s\n", line);

	platform_set_drvdata(pdev, sep);

	BUILD_BUG_ON(SEP_ARTS_DER_MAX != SEP_BOOT_PAGE);
	down_write(&sep_ctrl_rwsem);
	sep_a9_instance = sep;
	sep_ctrl_sep = sep;
	WRITE_ONCE(sep_a9_no_ios_flag, false);
	WRITE_ONCE(sep_a9_single_user_store,
		   sep->soc == &sep_t8010 || sep->soc == &sep_t7000);
	up_write(&sep_ctrl_rwsem);

	if (misc_register(&sep_bio_dev)) {
		dev_warn(&pdev->dev, "could not register /dev/sep-bio\n");
	} else {
		mutex_lock(&sep_bio_event_lock);
		bio_event_dev = sep_bio_dev.this_device;
		mutex_unlock(&sep_bio_event_lock);
		mutex_lock(&sep_bio_lock);
		bio_online = true;
		mutex_unlock(&sep_bio_lock);
	}

	if (misc_register(&sep_ctrl_dev)) {
		dev_warn(&pdev->dev, "could not register /dev/sep-a9\n");
		down_write(&sep_ctrl_rwsem);
		sep_ctrl_sep = NULL;
		up_write(&sep_ctrl_rwsem);
	}
	sep_debugfs_init(sep);

	sep->pm_nb.notifier_call = sep_pm_notify;
	if (register_pm_notifier(&sep->pm_nb))
		dev_warn(&pdev->dev,
			 "no sleep notifier: xART is not ordered against system sleep\n");

	dev_info(&pdev->dev, "SEP mailbox probed (tx +0x%x, rx +0x%x), unarmed\n",
		 sep->soc->regs->mbox + SEP_MBOX_SND,
		 sep->soc->regs->mbox + SEP_MBOX_RECV);
	return 0;
}

static void sep_remove(struct platform_device *pdev)
{
	struct sep_a9 *sep = platform_get_drvdata(pdev);
	bool dereg_ctrl = false, sep_mmio_ok;
	unsigned int i;

	unregister_pm_notifier(&sep->pm_nb);
	debugfs_remove_recursive(sep->dbg);
	down_write(&sep_ctrl_rwsem);
	if (sep_ctrl_sep == sep) {
		sep_ctrl_sep = NULL;
		dereg_ctrl = true;
	}
	if (sep_a9_instance == sep) {
		sep_a9_instance = NULL;
		WRITE_ONCE(sep_a9_no_ios_flag, false);
		WRITE_ONCE(sep_a9_single_user_store, false);
	}
	wake_up_all(&sep_ctrl_wq);
	up_write(&sep_ctrl_rwsem);
	if (dereg_ctrl)
		misc_deregister(&sep_ctrl_dev);

	mutex_lock(&sep_bio_lock);
	bio_online = false;
	bio_detached = bio_opened;
	if (bio_ops)
		bio_ops->cancel(bio_priv, true);
	wake_up_interruptible(&sep_bio_wait);
	mutex_unlock(&sep_bio_lock);
	mutex_lock(&sep_bio_event_lock);
	if (bio_event_dev) {
		bio_event_dev = NULL;
		misc_deregister(&sep_bio_dev);
	}
	mutex_unlock(&sep_bio_event_lock);

	sep->running = false;
	cancel_delayed_work_sync(&sep->poll);
	cancel_work_sync(&sep->xart_work);
	sep_mmio_ok = sep->armed_once && sep_pwrstate_active();
	mutex_lock(&sep->lock);
	if (sep->xart_enabled)
		sep_xart_stop_locked(sep);
	else {
		sep_xart_wipe_private_locked(sep);
		sep_xart_scrub_log_locked(sep);
		if (sep_mmio_ok && sep->xart_exclusive &&
		    !sep->xart_cleanup_confirmed &&
		    (readl(sep->mbox + SEP_MBOX_SND_STS) & SEP_MBOX_STS_EMPTY)) {
			sep_xart_wipe_all_locked(sep);
			sep->xart_cleanup_confirmed = true;
		}
	}
	mutex_unlock(&sep->lock);
	memzero_explicit(sep->xart_request_data, SEP_XART_MAX_PAYLOAD);
	memzero_explicit(sep->xart_record[0], SEP_XART_MAX_PAYLOAD);
	memzero_explicit(sep->xart_record[1], SEP_XART_MAX_PAYLOAD);
	for (i = 0; i < ARRAY_SIZE(sep->xart_locker); i++) {
		kfree_sensitive(sep->xart_locker[i].data);
		memset(&sep->xart_locker[i], 0, sizeof(sep->xart_locker[i]));
	}
	memzero_explicit(sep->arts_save.art,
			 SEP_ARTS_SAVE_SLOTS * SEP_ARTS_OOL_SIZE);
	memzero_explicit(sep->art, sizeof(sep->art));
	if (sep_mmio_ok) {
		const struct sep_regs *r = sep->soc->regs;

		writel(SEP_WRAP_INBOX_IRQ | SEP_WRAP_OUTBOX_IRQ,
		       sep->base + r->wrap_mask_set);
		if (r->mirror_set)
			writel(SEP_WRAP_INBOX_IRQ | SEP_WRAP_OUTBOX_IRQ,
			       sep->base + r->mirror_set);
	}
	mutex_lock(&sep->gl_io_lock);
	if (sep->gl_bdev) {
		/* Every write was flushed before its answer; this one costs nothing. */
		if (sep->gl_mode == SEP_GL_RW &&
		    blkdev_issue_flush(file_bdev(sep->gl_bdev)))
			dev_err(sep->dev, "xart-gl: last flush failed\n");
		bdev_fput(sep->gl_bdev);
	}
	sep->gl_bdev = NULL;
	sep_gl_free_buf(sep->gl_slot_buf);
	sep_gl_free_buf(sep->gl_verify_buf);
	kfree_sensitive(sep->gl_req_buf);
	sep->gl_slot_buf = NULL;
	sep->gl_verify_buf = NULL;
	sep->gl_req_buf = NULL;
	mutex_unlock(&sep->gl_io_lock);
	kvfree(sep->gl_table);
	/* Published OOL buffers stay allocated: the SEP may still use them. */
}

static const struct of_device_id sep_of_match[] = {
	{ .compatible = "apple,t7000-sep", .data = &sep_t7000 },
	{ .compatible = "apple,s8000-sep", .data = &sep_s800x },
	{ .compatible = "apple,s8003-sep", .data = &sep_s800x },
	{ .compatible = "apple,t8010-sep", .data = &sep_t8010 },
	{ }
};
MODULE_DEVICE_TABLE(of, sep_of_match);

static struct platform_driver sep_driver = {
	.probe = sep_probe,
	.remove = sep_remove,
	.driver = {
		.name = "sep-a9",
		.of_match_table = sep_of_match,
		.suppress_bind_attrs = true,
	},
};

/*
 * Without a SEP node in the device tree, instantiate the device ourselves
 * with the SEP register window from Apple's device tree (the same on every
 * A9 iPad). The driver does not use the interrupts; the mailbox is polled.
 */
#define SEP_A9_BASE	0x20da00000ULL
#define SEP_A9_SIZE	0x10000

static struct platform_device *sep_pdev;

/*
 * Off by default: reading the SEP block while its power domain is down can
 * stall the AP, and on a checkm8 boot sepOS is usually not running at all.
 * Enable explicitly with sep_a9.enable=1 on the kernel command line.
 */
static bool enable;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Probe the A9 SEP mailbox (default: off)");

static int __init sep_init(void)
{
	struct resource res[] = {
		DEFINE_RES_MEM(SEP_A9_BASE, SEP_A9_SIZE),
	};
	struct device_node *np;
	int ret;

	if (!enable) {
		pr_info("sep-a9: disabled; pass sep_a9.enable=1 to probe\n");
		return 0;
	}

	/*
	 * If the device tree describes the SEP (apple,s8003-sep), the platform
	 * driver instantiates itself from it; registering our own device would
	 * create a second instance.
	 */
	np = of_find_matching_node(NULL, sep_of_match);
	if (np) {
		of_node_put(np);
		return platform_driver_register(&sep_driver);
	}

	/* Synthetic fallback device applies only to A9 (S8000/S8003) boards. */
	if (!of_machine_is_compatible("apple,s8000") &&
	    !of_machine_is_compatible("apple,s8003"))
		return platform_driver_register(&sep_driver);

	sep_pdev = platform_device_register_simple("sep-a9", -1, res,
						   ARRAY_SIZE(res));
	if (IS_ERR(sep_pdev))
		return PTR_ERR(sep_pdev);

	ret = platform_driver_register(&sep_driver);
	if (ret) {
		platform_device_unregister(sep_pdev);
		return ret;
	}

	return 0;
}

static void __exit sep_exit(void)
{
	platform_driver_unregister(&sep_driver);
	if (sep_pdev)
		platform_device_unregister(sep_pdev);
}

module_init(sep_init);
module_exit(sep_exit);

MODULE_DESCRIPTION("Apple A9 Secure Enclave mailbox");
MODULE_LICENSE("GPL");

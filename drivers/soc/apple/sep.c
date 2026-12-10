// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple T8010 Secure Enclave Processor generic-transfer client (skeleton)
 *
 * Speaks the AppleSEPGenericTransfer wire to the SEP firmware that iBoot
 * has already started (sepfw-booted=1 in the D111 ADT): 28-byte
 * gt_packet_t headers in two 0x4000 DMA windows plus a 64-bit doorbell
 * word per transact; any response doorbell wakes the waiter (AP-side
 * matching is by shmem echo, as in AppleSEPGenericTransfer).
 *
 * Provenance (all kernelcache/ADT static, no device traffic yet):
 *   doorbell = {seq:16, command:32, arg:8, 0:8} (gt_notify)
 *   packet   = {ver=1, total, offset, flags, 0, command, chunklen, data...}
 *   endpoint discovery is AP-side ("sep-endpoint,sbio" nub match), so no
 *   enable exchange is needed on the wire; the tag selects our DMA pair.
 *
 * Status: skeleton. Probe claims the mailbox and DMA windows but starts no
 * traffic. Transact/response matching is implemented; the 11-step Mesa
 * GetPatch session is tabulated but not executed (needs a device go).
 */

#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kstrtox.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include "mailbox.h"

/* One OOL window each way; requested size passed to the SEP manager. */
#define APPLE_SEP_OOL_SIZE		0x4000
/* Software cap on a single transfer; enforced by the SEP, not the window. */
#define APPLE_SEP_MAX_TRANSACT		0x4b000
/* Lock/event wait, mirroring the 0x2710 timeout in the AP driver. */
#define APPLE_SEP_TIMEOUT_MS		10000

#define APPLE_SEP_TAG_SBIO		0x7362696f /* "sbio" */

/* gt_packet_t: 28-byte header, payload follows at +0x1c. */
struct apple_sep_packet {
	__le32 version;		/* 1 */
	__le32 total_len;
	__le32 offset;
	__le32 flags;
	__le32 reserved;	/* zero; never read back */
	__le32 command;
	__le32 chunk_len;
	u8 data[];
} __packed;

#define APPLE_SEP_PACKET_HDRLEN		0x1c

/* sepTransact commands (AppleMesaSEPDriver order, type-2 path). */
enum apple_sep_cmd {
	APPLE_SEP_CMD_CHAN_INIT	= 0x73, /* in u32 1; once per session */
	APPLE_SEP_CMD_REG_SERIAL = 0x17, /* in 16 B sensor serial */
	APPLE_SEP_CMD_PROVISION	= 0x1b, /* conditional provision branch */
	APPLE_SEP_CMD_KEYEXCH	= 0x15, /* in u32 sessionType, out 40 B */
	APPLE_SEP_CMD_KEYCOMMIT	= 0x16, /* in 40 B transformed */
	APPLE_SEP_CMD_SEQREQ	= 0x42, /* out 64 B */
	APPLE_SEP_CMD_SEQCOMMIT	= 0x18, /* in 64 B transformed; state-3 setter */
	APPLE_SEP_CMD_GETPATCH	= 0x5f, /* in u16 type; 2 = main firmware */
	/* Cookie/provisioning-path only; not initiable from Linux. */
	APPLE_SEP_CMD_CKPT_A	= 0x14,
	APPLE_SEP_CMD_CKPT_B	= 0x51,
	APPLE_SEP_CMD_CKPT_C	= 0x52,
};

enum apple_sep_state {
	APPLE_SEP_IDLE = 0,
	APPLE_SEP_BUSY = 2,
};

struct apple_sep {
	struct device *dev;
	struct apple_mbox *mbox;

	void *tx_va;
	dma_addr_t tx_dma;
	void *rx_va;
	dma_addr_t rx_dma;

	/* Mirrors _gtContext.transfer at transfer+0x80. */
	struct mutex lock;
	/*
	 * rx_lock guards busy/resp_* against the mailbox IRQ.
	 * The rx callback runs in hard-IRQ context holding the
	 * mailbox rx spinlock, so it must never take the mutex:
	 * a sender holding the mutex while ringing the doorbell
	 * would deadlock against its own reply. Lock order anywhere
	 * else is lock -> rx_lock.
	 */
	spinlock_t rx_lock;
	bool busy;
	u16 seq;
	u32 pending_cmd;
	u16 pending_seq;
	u64 resp_word;
	bool resp_seen;
	struct completion resp;
	struct dentry *dbg;
	u16 cseq;
	void *rtx_va;
	dma_addr_t rtx_dma;
	void *rrx_va;
	dma_addr_t rrx_dma;
	void *rtx2_va;
	dma_addr_t rtx2_dma;
	void *rrx2_va;
	dma_addr_t rrx2_dma;
	enum apple_sep_state state;
};

/* Reassemble the doorbell word from the mailbox split (payload + top byte).
 * msg0 is the full low 56 bits — keep all of them: bits 32..55 carry
 * most of the command echo, which a u32 truncation silently dropped.
 */
static u64 apple_sep_word(u64 msg0, u32 msg1)
{
	return msg0 | ((u64)(msg1 & 0xff) << 56);
}

static void apple_sep_rx(struct apple_mbox *mbox, struct apple_mbox_msg msg,
			 void *cookie)
{
	struct apple_sep *sep = cookie;
	u64 word = apple_sep_word(msg.msg0, msg.msg1);
	u16 seq = (u16)(word >> 48);
	bool busy;

	spin_lock(&sep->rx_lock);
	busy = sep->busy;
	if (busy) {
		sep->resp_word = word;
		sep->resp_seen = true;
	}
	spin_unlock(&sep->rx_lock);

	if (busy) {
		dev_info(sep->dev, "rx word %#llx (word seq %u, pending %u)\n",
			 word, seq, sep->pending_seq);
		complete(&sep->resp);
	} else {
		dev_info_ratelimited(sep->dev, "spontaneous word %#llx\n", word);
	}
}

/* Begin a transact while holding sep->lock: arm the IRQ-side
 * completion. Lock order is lock -> rx_lock; the rx callback
 * takes only rx_lock, so this cannot deadlock.
 */
static void apple_sep_begin(struct apple_sep *sep)
{
	unsigned long flags;

	spin_lock_irqsave(&sep->rx_lock, flags);
	sep->busy = true;
	sep->resp_seen = false;
	spin_unlock_irqrestore(&sep->rx_lock, flags);
	reinit_completion(&sep->resp);
	sep->state = APPLE_SEP_BUSY;
}

/* End a transact while holding sep->lock. Copies the IRQ-side
 * result; returns true if a response doorbell arrived.
 */
static bool apple_sep_end(struct apple_sep *sep, u64 *word)
{
	unsigned long flags;
	bool seen;

	spin_lock_irqsave(&sep->rx_lock, flags);
	sep->busy = false;
	*word = sep->resp_word;
	seen = sep->resp_seen;
	spin_unlock_irqrestore(&sep->rx_lock, flags);
	sep->state = APPLE_SEP_IDLE;
	return seen;
}

/*
 * Scan every window for SEP-written data. Our own writes live in
 * tx[0,64) only (packet header + small payloads + stale tails);
 * anything non-zero elsewhere — or anywhere in the windows we
 * never write — came from SEP. Logs a single verdict line plus
 * the first few hits. Call after every transact while holding
 * sep->lock (DMA is coherent; no cache maintenance needed).
 */
static void apple_sep_scan(struct apple_sep *sep, const char *tag)
{
	static const struct {
		const char *name;
		size_t skip;
	} order[] = {
		{ "tx", 64 }, { "rx", 0 }, { "rtx", 0 },
		{ "rrx", 0 }, { "rtx2", 0 }, { "rrx2", 0 },
	};
	void *va[] = { sep->tx_va, sep->rx_va, sep->rtx_va,
		       sep->rrx_va, sep->rtx2_va, sep->rrx2_va };
	size_t len[] = { APPLE_SEP_OOL_SIZE, APPLE_SEP_OOL_SIZE,
			 APPLE_SEP_OOL_SIZE, APPLE_SEP_OOL_SIZE,
			 2 * APPLE_SEP_OOL_SIZE, 2 * APPLE_SEP_OOL_SIZE };
	unsigned int i, hits = 0;
	size_t off;

	for (i = 0; i < ARRAY_SIZE(order); i++) {
		u64 *p = va[i];

		for (off = order[i].skip; off < len[i]; off += 8) {
			u64 v;

			memcpy(&v, (u8 *)p + off, sizeof(v));
			if (v) {
				if (hits < 4)
					dev_info(sep->dev,
						 "SEP-WRITE %s: %s+%#zx = %#llx\n",
						 tag, order[i].name, off, v);
				hits++;
			}
		}
	}
	if (!hits)
		dev_info(sep->dev, "SEP-WRITE %s: none\n", tag);
}

/*
 * OOL window registration (AppleSEPDeviceService set-send/recv-OOL,
 * vtable +0x100/+0x108 → builders 0x6380818/0x6380904 → sync
 * transact 0x63804ec → sendRawMessage +0xe8 → deviceService+0x568).
 * Two mailbox transactions per window, 8-byte control message:
 *   word = arg<<32 | tag<<24 | opcode<<16 | seq<<8 | 0x00
 * send window: (0x04, len) then (0x02, base>>12);
 * recv window: (0x05, len) then (0x03, base>>12).
 * (Alternative reading swaps len/base;untested.) The tag byte is
 * the sep-endpoint id; 0 is tried first, programmable via the
 * debugfs write value. Each send waits up to 2 s for SEP's reply;
 * all four are attempted regardless, results reported.
 */
static int apple_sep_cmsg(struct apple_sep *sep, u8 opcode, u8 tag, u32 arg)
{
	struct apple_mbox_msg msg;
	u64 word = ((u64)arg << 32) | ((u64)tag << 24) |
		   ((u64)opcode << 16) | ((u64)(sep->cseq & 0xFF) << 8);
	u64 resp = 0;
	long left;
	bool seen;

	msg.msg0 = word & 0x00ffffffffffffffull;
	msg.msg1 = (u32)(word >> 56);

	mutex_lock(&sep->lock);
	sep->pending_cmd = ((u32)opcode << 16) | sep->cseq;
	sep->pending_seq = sep->cseq;
	sep->cseq++;
	apple_sep_begin(sep);

	if (apple_mbox_send(sep->mbox, msg, false)) {
		apple_sep_end(sep, &resp);
		mutex_unlock(&sep->lock);
		return -EIO;
	}
	mutex_unlock(&sep->lock);
	left = wait_for_completion_timeout(&sep->resp, 2 * HZ);
	mutex_lock(&sep->lock);
	seen = apple_sep_end(sep, &resp);
	if (!left || !seen)
		dev_info(sep->dev, "cmsg op %#x tag %u arg %#x: timeout\n",
			 opcode, tag, arg);
	else
		dev_info(sep->dev, "cmsg op %#x tag %u arg %#x: sent %#x resp %#llx\n",
			 opcode, tag, arg, (u32)word, resp);
	apple_sep_scan(sep, "cmsg");
	mutex_unlock(&sep->lock);
	return (left && seen) ? 0 : -ETIMEDOUT;
}

static int apple_sep_register(struct apple_sep *sep, u8 tag)
{
	u32 tx_page = (u32)(sep->tx_dma >> 12);
	u32 rx_page = (u32)(sep->rx_dma >> 12);
	int ret = 0;

	ret |= apple_sep_cmsg(sep, 0x04, tag, APPLE_SEP_OOL_SIZE);
	ret |= apple_sep_cmsg(sep, 0x02, tag, tx_page);
	ret |= apple_sep_cmsg(sep, 0x05, tag, APPLE_SEP_OOL_SIZE);
	ret |= apple_sep_cmsg(sep, 0x03, tag, rx_page);
	return ret;
}

static ssize_t apple_sep_register_write(struct file *f, const char __user *buf,
					size_t len, loff_t *off)
{
	struct apple_sep *sep = f->private_data;
	char kbuf[8];
	unsigned int tag;
	int ret;

	if (len == 0 || len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	ret = kstrtouint(kbuf, 0, &tag);
	if (ret || tag > 0xff)
		return -EINVAL;
	apple_sep_register(sep, tag);
	return len;
}

static const struct file_operations apple_sep_register_fops = {
	.write = apple_sep_register_write,
	.open = simple_open,
	.owner = THIS_MODULE,
};


/*
 * Raw 64-bit word send (covers every future cmsg/gt variant without
 * further rebuilds): write the word as hex, it goes out verbatim,
 * 2 s bounded wait, response word (if any) plus all six windows
 * dumped. No packet fill — for cmsg-shaped traffic.
 */
static ssize_t apple_sep_raw_write(struct file *f, const char __user *buf,
				   size_t len, loff_t *off)
{
	struct apple_sep *sep = f->private_data;
	char kbuf[24];
	struct apple_mbox_msg msg;
	u64 word;
	int ret;
	long left;

	if (len == 0 || len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	ret = kstrtou64(kbuf, 16, &word);
	if (ret)
		return ret;

	msg.msg0 = word & 0x00ffffffffffffffull;
	msg.msg1 = (u32)(word >> 56);

	mutex_lock(&sep->lock);
	sep->pending_cmd = (u32)(word >> 16);
	sep->pending_seq = sep->cseq++;
	apple_sep_begin(sep);
	if (apple_mbox_send(sep->mbox, msg, false)) {
		u64 dummy;

		apple_sep_end(sep, &dummy);
		mutex_unlock(&sep->lock);
		return -EIO;
	}
	mutex_unlock(&sep->lock);
	left = wait_for_completion_timeout(&sep->resp, 2 * HZ);
	mutex_lock(&sep->lock);
	{
		u64 resp = 0;
		bool seen = apple_sep_end(sep, &resp);
		int err = 0;

		if (!left || !seen) {
			dev_info(sep->dev, "raw %#llx: timeout\n", word);
			err = -ETIMEDOUT;
		} else {
			dev_info(sep->dev, "raw %#llx: resp %#llx\n",
				 word, resp);
		}
		apple_sep_scan(sep, "raw");
		mutex_unlock(&sep->lock);
		return err ? err : len;
	}
}

static const struct file_operations apple_sep_raw_fops = {
	.write = apple_sep_raw_write,
	.open = simple_open,
	.owner = THIS_MODULE,
};

/*
 * XART relay registration (AppleSEPManager notifyOSActive path:
 * setSend/ReceiveRelayBuffer EP, then DMA builders). Six sync
 * mailbox sends, same reply-wait semantics as OOL:
 *   send-relay: (0x1F, len) (0x1B, tx phys>>12) (0x1D, tx phys>>12)
 *   recv-relay: (0x20, len) (0x1C, rx phys>>12) (0x1E, rx phys>>12)
 * (virt page == phys page: coherent identity mapping; a byte3
 * reply error on a send identifies a bad field.) EP byte from
 * the write value (0xF = slave).
 */
static int apple_sep_relay_ep(struct apple_sep *sep, u8 ep, u32 len,
				dma_addr_t tx_dma, dma_addr_t rx_dma)
{
	u32 tx_page = (u32)(tx_dma >> 12);
	u32 rx_page = (u32)(rx_dma >> 12);
	int ret = 0;

	ret |= apple_sep_cmsg(sep, 0x1f, ep, len);
	ret |= apple_sep_cmsg(sep, 0x1b, ep, tx_page);
	ret |= apple_sep_cmsg(sep, 0x1d, ep, tx_page);
	ret |= apple_sep_cmsg(sep, 0x20, ep, len);
	ret |= apple_sep_cmsg(sep, 0x1c, ep, rx_page);
	ret |= apple_sep_cmsg(sep, 0x1e, ep, rx_page);
	return ret;
}

static int apple_sep_relay(struct apple_sep *sep, u8 ep)
{
	if (ep == 0x10)
		return apple_sep_relay_ep(sep, ep, 0x8000,
					  sep->rtx2_dma, sep->rrx2_dma);
	return apple_sep_relay_ep(sep, ep, APPLE_SEP_OOL_SIZE,
				  sep->rtx_dma, sep->rrx_dma);
}

static ssize_t apple_sep_relay_write(struct file *f, const char __user *buf,
				     size_t len, loff_t *off)
{
	struct apple_sep *sep = f->private_data;
	char kbuf[8];
	unsigned int ep;
	int ret;

	if (len == 0 || len >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	ret = kstrtouint(kbuf, 0, &ep);
	if (ret || ep > 0xff)
		return -EINVAL;
	apple_sep_relay(sep, ep);
	return len;
}

static const struct file_operations apple_sep_relay_fops = {
	.write = apple_sep_relay_write,
	.open = simple_open,
	.owner = THIS_MODULE,
};
static int apple_sep_doorbell(struct apple_sep *sep, u16 seq, u32 cmd, u8 arg)
{
	struct apple_mbox_msg msg;
	u64 word = ((u64)seq << 48) | ((u64)cmd << 16) | ((u64)arg << 8);

	msg.msg0 = word & 0x00ffffffffffffffull;
	msg.msg1 = (u32)(word >> 56);
	return apple_mbox_send(sep->mbox, msg, false);
}

/* Fill one gt_packet_t chunk header at the TX window base. */
static void apple_sep_fill(struct apple_sep *sep, u32 total, u32 offset,
			   u32 flags, u32 cmd, u32 chunk)
{
	struct apple_sep_packet *p = sep->tx_va;

	p->version = cpu_to_le32(1);
	p->total_len = cpu_to_le32(total);
	p->offset = cpu_to_le32(offset);
	p->flags = cpu_to_le32(flags);
	p->reserved = 0;
	p->command = cpu_to_le32(cmd);
	p->chunk_len = cpu_to_le32(chunk);
}

/*
 * Generic session transact (Apple transact shape): one gt_packet_t
 * with the caller's input, one doorbell, bounded 10 s wait for the
 * input, one doorbell, bounded 10 s wait for any response doorbell,
 * then report both windows' headers.
 * Single-chunk only (inlen <= 0x4000 - header). Name kept short for
 * the debugfs entry: write "cmd:hexin", e.g. "15:01000000" (UID
 * session), "42:" (64 B out expected), "17:<32 hex>" (serial in).
 */
static int apple_sep_run(struct apple_sep *sep, u32 cmd, const u8 *in,
			 size_t inlen)
{
	u16 seq;
	u64 resp = 0;
	long left;
	bool seen;

	if (inlen > APPLE_SEP_OOL_SIZE - APPLE_SEP_PACKET_HDRLEN)
		return -EINVAL;

	mutex_lock(&sep->lock);
	if (sep->state != APPLE_SEP_IDLE) {
		mutex_unlock(&sep->lock);
		return -EBUSY;
	}

	if (inlen)
		memcpy(sep->tx_va + APPLE_SEP_PACKET_HDRLEN, in, inlen);
	apple_sep_fill(sep, inlen, 0, 0, cmd, inlen);

	/*
	 * Order the packet stores before the doorbell: without this,
	 * SEP can sample stale window bytes (zeros) while still
	 * ACKing the mailbox word, which looks exactly like our
	 * symptom set (universal ACKs, zero shmem echoes).
	 */
	dma_wmb();

	seq = sep->seq++;
	sep->pending_cmd = cmd;
	sep->pending_seq = seq;
	apple_sep_begin(sep);

	if (apple_sep_doorbell(sep, seq, cmd, 0xfc)) {
		apple_sep_end(sep, &resp);
		mutex_unlock(&sep->lock);
		return -EIO;
	}

	/* Drop the lock while waiting; the IRQ completes us. */
	mutex_unlock(&sep->lock);
	left = wait_for_completion_timeout(&sep->resp, 10 * HZ);
	mutex_lock(&sep->lock);
	seen = apple_sep_end(sep, &resp);

	if (!left || !seen)
		dev_info(sep->dev, "cmd %#x: seq %u timeout, no response doorbell\n",
			 cmd, seq);
	else
		dev_info(sep->dev, "cmd %#x: seq %u resp word %#llx\n",
			 cmd, seq, resp);
	print_hex_dump(KERN_INFO, "sep tx: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->tx_va, 64, false);
	print_hex_dump(KERN_INFO, "sep rx: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->rx_va, 64, false);
	/* A wakeup alone proves only receipt; the verdict that
	 * matters is whether SEP wrote shared memory.
	 */
	apple_sep_scan(sep, "transact");
	mutex_unlock(&sep->lock);
	return (left && seen) ? 0 : -ETIMEDOUT;
}

/*
 * Channel-init (Apple initSbioCommunication): command 0x73, 4-byte
 * input u32 1, no output. First doorbell of a fresh session.
 */
static int apple_sep_chan73(struct apple_sep *sep)
{
	__le32 in = cpu_to_le32(1);

	return apple_sep_run(sep, APPLE_SEP_CMD_CHAN_INIT,
			     (const u8 *)&in, sizeof(in));
}

static ssize_t apple_sep_chan73_write(struct file *f, const char __user *buf,
				      size_t len, loff_t *off)
{
	struct apple_sep *sep = f->private_data;

	return apple_sep_chan73(sep) ? : len;
}

static const struct file_operations apple_sep_chan73_fops = {
	.write = apple_sep_chan73_write,
	.open = simple_open,
	.owner = THIS_MODULE,
};

static ssize_t apple_sep_transact_write(struct file *f, const char __user *buf,
					size_t len, loff_t *off)
{
	struct apple_sep *sep = f->private_data;
	char *kbuf, *colon, *p;
	u32 cmd;
	u8 *in;
	size_t inlen, i;
	int ret;

	if (len == 0 || len > 9000)
		return -EINVAL;
	kbuf = memdup_user_nul(buf, len);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	colon = strchr(kbuf, ':');
	if (!colon) {
		ret = -EINVAL;
		goto out;
	}
	*colon = '\0';
	ret = kstrtou32(kbuf, 16, &cmd);
	if (ret)
		goto out;

	inlen = (len - (colon + 1 - kbuf)) / 2;
	in = kzalloc(inlen ? inlen : 1, GFP_KERNEL);
	if (!in) {
		ret = -ENOMEM;
		goto out;
	}
	for (i = 0, p = colon + 1; i < inlen; i++, p += 2) {
		unsigned int byte;

		if (sscanf(p, "%2x", &byte) != 1) {
			ret = -EINVAL;
			goto out_free;
		}
		in[i] = byte;
	}

	ret = apple_sep_run(sep, cmd, in, inlen);
out_free:
	kfree(in);
out:
	kfree(kbuf);
	return ret ? ret : len;
}

static const struct file_operations apple_sep_transact_fops = {
	.write = apple_sep_transact_write,
	.open = simple_open,
	.owner = THIS_MODULE,
};

static ssize_t apple_sep_dump_write(struct file *f, const char __user *buf,
				    size_t len, loff_t *off)
{
	struct apple_sep *sep = f->private_data;

	guard(mutex)(&sep->lock);
	dev_info(sep->dev, "manual dump, state %d, resp_seen %d, last word %#llx\n",
		 sep->state, sep->resp_seen, sep->resp_word);
	print_hex_dump(KERN_INFO, "sep tx: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->tx_va, 64, false);
	print_hex_dump(KERN_INFO, "sep rx: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->rx_va, 64, false);
	print_hex_dump(KERN_INFO, "sep rtx: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->rtx_va, 64, false);
	print_hex_dump(KERN_INFO, "sep rrx: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->rrx_va, 64, false);
	print_hex_dump(KERN_INFO, "sep rtx2: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->rtx2_va, 64, false);
	print_hex_dump(KERN_INFO, "sep rrx2: ", DUMP_PREFIX_OFFSET,
		       16, 4, sep->rrx2_va, 64, false);
	apple_sep_scan(sep, "dump");
	return len;
}

static const struct file_operations apple_sep_dump_fops = {
	.write = apple_sep_dump_write,
	.open = simple_open,
	.owner = THIS_MODULE,
};

static int apple_sep_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_sep *sep;
	int ret;

	sep = devm_kzalloc(dev, sizeof(*sep), GFP_KERNEL);
	if (!sep)
		return -ENOMEM;

	sep->dev = dev;
	mutex_init(&sep->lock);
	spin_lock_init(&sep->rx_lock);
	sep->busy = false;
	init_completion(&sep->resp);
	sep->state = APPLE_SEP_IDLE;

	sep->mbox = apple_mbox_get_byname(dev, "mbox");
	if (IS_ERR(sep->mbox))
		return dev_err_probe(dev, PTR_ERR(sep->mbox), "no sep mailbox\n");

	/*
	 * SEP is a 32-bit core (sepOS/sbio are ARM, not ARM64) whose
	 * DRAM view may be capped at 4 GB: SEPFW itself lives at
	 * 0x806B8000, while plain coherent allocations land at
	 * 0x8_xxxxxxxx (invisible past a 32-bit MPU/MMU). Prefer
	 * sub-4GB windows (GFP_DMA32) so the registered phys is
	 * reachable under either view; fall back to 64-bit if low
	 * memory is exhausted. The range in use is logged.
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (!ret) {
		sep->tx_va = dma_alloc_coherent(dev, APPLE_SEP_OOL_SIZE,
						&sep->tx_dma, GFP_DMA32);
		if (sep->tx_va)
			sep->rx_va = dma_alloc_coherent(dev,
							APPLE_SEP_OOL_SIZE,
							&sep->rx_dma,
							GFP_DMA32);
		if (sep->tx_va && sep->rx_va)
			sep->rtx_va = dma_alloc_coherent(dev,
							 APPLE_SEP_OOL_SIZE,
							 &sep->rtx_dma,
							 GFP_DMA32);
		if (sep->tx_va && sep->rx_va && sep->rtx_va)
			sep->rrx_va = dma_alloc_coherent(dev,
							 APPLE_SEP_OOL_SIZE,
							 &sep->rrx_dma,
							 GFP_DMA32);
		if (sep->tx_va && sep->rx_va && sep->rtx_va && sep->rrx_va)
			sep->rtx2_va = dma_alloc_coherent(dev,
							  2 * APPLE_SEP_OOL_SIZE,
							  &sep->rtx2_dma,
							  GFP_DMA32);
		if (sep->tx_va && sep->rx_va && sep->rtx_va && sep->rrx_va &&
		    sep->rtx2_va)
			sep->rrx2_va = dma_alloc_coherent(dev,
							  2 * APPLE_SEP_OOL_SIZE,
							  &sep->rrx2_dma,
							  GFP_DMA32);
		if (sep->tx_va && sep->rx_va && sep->rtx_va && sep->rrx_va &&
		    sep->rtx2_va && sep->rrx2_va) {
			dev_info(dev, "windows-low: sub-4GB coherent won\n");
			goto windows_done;
		}
		if (sep->rrx2_va)
			dma_free_coherent(dev, 2 * APPLE_SEP_OOL_SIZE,
					  sep->rrx2_va, sep->rrx2_dma);
		if (sep->rtx2_va)
			dma_free_coherent(dev, 2 * APPLE_SEP_OOL_SIZE,
					  sep->rtx2_va, sep->rtx2_dma);
		if (sep->rrx_va)
			dma_free_coherent(dev, APPLE_SEP_OOL_SIZE,
					  sep->rrx_va, sep->rrx_dma);
		if (sep->rtx_va)
			dma_free_coherent(dev, APPLE_SEP_OOL_SIZE,
					  sep->rtx_va, sep->rtx_dma);
		if (sep->rx_va)
			dma_free_coherent(dev, APPLE_SEP_OOL_SIZE,
					  sep->rx_va, sep->rx_dma);
		if (sep->tx_va)
			dma_free_coherent(dev, APPLE_SEP_OOL_SIZE,
					  sep->tx_va, sep->tx_dma);
		sep->tx_va = NULL;
		dev_warn(dev, "sub-4GB coherent exhausted, trying 64-bit\n");
	}
	/*
	 * DRAM lives at 0x8_xxxxxxxx with no covering dma-ranges, so the
	 * default 32-bit mask rejects every coherent allocation from the
	 * CMA window (probe -ENOMEM). SEP addressing of plain DRAM is
	 * still the open +0x558 question; this only claims the windows.
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return dev_err_probe(dev, ret, "no 64-bit DMA\n");

	sep->tx_va = dma_alloc_coherent(dev, APPLE_SEP_OOL_SIZE, &sep->tx_dma,
					GFP_KERNEL);
	if (!sep->tx_va)
		return -ENOMEM;

	sep->rx_va = dma_alloc_coherent(dev, APPLE_SEP_OOL_SIZE, &sep->rx_dma,
					GFP_KERNEL);
	if (!sep->rx_va) {
		dma_free_coherent(dev, APPLE_SEP_OOL_SIZE, sep->tx_va,
				  sep->tx_dma);
		return -ENOMEM;
	}

	/*
	 * XART relay windows: small session payloads (key exchange,
	 * sequence counters) flow through these, not the OOL
	 * windows (bulk images). EP 0xF = slave, 0x4000 each way.
	 */
	sep->rtx_va = dma_alloc_coherent(dev, APPLE_SEP_OOL_SIZE,
					 &sep->rtx_dma, GFP_KERNEL);
	if (!sep->rtx_va) {
		ret = -ENOMEM;
		goto free_rx;
	}

	sep->rrx_va = dma_alloc_coherent(dev, APPLE_SEP_OOL_SIZE,
					 &sep->rrx_dma, GFP_KERNEL);
	if (!sep->rrx_va) {
		ret = -ENOMEM;
		goto free_rtx;
	}

	sep->rtx2_va = dma_alloc_coherent(dev, 2 * APPLE_SEP_OOL_SIZE,
					  &sep->rtx2_dma, GFP_KERNEL);
	if (!sep->rtx2_va) {
		ret = -ENOMEM;
		goto free_rrx;
	}

	sep->rrx2_va = dma_alloc_coherent(dev, 2 * APPLE_SEP_OOL_SIZE,
					  &sep->rrx2_dma, GFP_KERNEL);
	if (!sep->rrx2_va) {
		ret = -ENOMEM;
		goto free_rtx2;
	}
	dev_info(dev, "windows-high: 64-bit coherent fallback\n");
windows_done:

	sep->mbox->rx = apple_sep_rx;
	sep->mbox->cookie = sep;

	ret = apple_mbox_start(sep->mbox);
	if (ret)
		return dev_err_probe(dev, ret, "mailbox start failed\n");

	platform_set_drvdata(pdev, sep);
	sep->dbg = debugfs_create_dir("apple-sep", NULL);
	debugfs_create_file("chan73", 0200, sep->dbg, sep,
			    &apple_sep_chan73_fops);
	debugfs_create_file("transact", 0200, sep->dbg, sep,
			    &apple_sep_transact_fops);
	debugfs_create_file("register", 0200, sep->dbg, sep,
			    &apple_sep_register_fops);
	debugfs_create_file("relay", 0200, sep->dbg, sep,
			    &apple_sep_relay_fops);
	debugfs_create_file("raw", 0200, sep->dbg, sep,
			    &apple_sep_raw_fops);
	debugfs_create_file("dump", 0200, sep->dbg, sep,
			    &apple_sep_dump_fops);
	dev_info(dev, "skeleton: mailbox + windows ready, IRQ on, no traffic sent\n");
	dev_info(dev, "windows: tx=%pad rx=%pad rtx=%pad rrx=%pad rtx2=%pad rrx2=%pad\n",
		 &sep->tx_dma, &sep->rx_dma, &sep->rtx_dma, &sep->rrx_dma,
		 &sep->rtx2_dma, &sep->rrx2_dma);
	return 0;

free_rtx2:
	dma_free_coherent(dev, 2 * APPLE_SEP_OOL_SIZE, sep->rtx2_va,
			  sep->rtx2_dma);
free_rrx:
	dma_free_coherent(dev, APPLE_SEP_OOL_SIZE, sep->rrx_va,
			  sep->rrx_dma);
free_rtx:
	dma_free_coherent(dev, APPLE_SEP_OOL_SIZE, sep->rtx_va,
			  sep->rtx_dma);
free_rx:
	dma_free_coherent(dev, APPLE_SEP_OOL_SIZE, sep->rx_va, sep->rx_dma);
	dma_free_coherent(dev, APPLE_SEP_OOL_SIZE, sep->tx_va, sep->tx_dma);
	return ret;
}

static void apple_sep_remove(struct platform_device *pdev)
{
	struct apple_sep *sep = platform_get_drvdata(pdev);

	debugfs_remove_recursive(sep->dbg);
	apple_mbox_stop(sep->mbox);
	dma_free_coherent(sep->dev, 2 * APPLE_SEP_OOL_SIZE, sep->rrx2_va,
			  sep->rrx2_dma);
	dma_free_coherent(sep->dev, 2 * APPLE_SEP_OOL_SIZE, sep->rtx2_va,
			  sep->rtx2_dma);
	dma_free_coherent(sep->dev, APPLE_SEP_OOL_SIZE, sep->rrx_va,
			  sep->rrx_dma);
	dma_free_coherent(sep->dev, APPLE_SEP_OOL_SIZE, sep->rtx_va,
			  sep->rtx_dma);
	dma_free_coherent(sep->dev, APPLE_SEP_OOL_SIZE, sep->rx_va, sep->rx_dma);
	dma_free_coherent(sep->dev, APPLE_SEP_OOL_SIZE, sep->tx_va, sep->tx_dma);
}

static const struct of_device_id apple_sep_of_match[] = {
	{ .compatible = "apple,t8010-sep" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_sep_of_match);

static struct platform_driver apple_sep_driver = {
	.driver = {
		.name = "apple-sep",
		.of_match_table = apple_sep_of_match,
	},
	.probe = apple_sep_probe,
	.remove = apple_sep_remove,
};
module_platform_driver(apple_sep_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Manzana bring-up");
MODULE_DESCRIPTION("Apple T8010 SEP generic-transfer client (skeleton)");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple S5L8960X/T7000 H6ISP camera subsystem driver
 *
 * Phase 1: PMGR power domains, DART 32-bit DMA arena, firmware boot
 *          (Athena/H6ISP), 3-stage ISPCPU handshake, 7-channel IPC ring
 *          transport, TERMINAL logging, SHAREDMALLOC, sensor detection.
 * Phase 2: V4L2 capture devices (/dev/video0 rear, /dev/video1 front),
 *          BUF_H2T/BUF_T2H frame buffer streaming, and live CISP command hook.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#define H6ISP_DRV_NAME			"apple-h6isp"
#define H6ISP_FW_NAME			"apple/h6isp-t7000.bin"

/* MMIO register offsets */
#define H6ISP_REG_BUS_CFG0		0x000018
#define H6ISP_REG_BUS_CFG1		0x00001c
#define H6ISP_REG_BUS_CFG2		0x000020
#define H6ISP_REG_POWER_CTRL		0x020080
#define H6ISP_REG_FABRIC_CFG		0x021004
#define H6ISP_REG_IRQ_STATUS		0x040100
#define H6ISP_REG_IRQ_ENABLE		0x040104
#define H6ISP_REG_VERSION		0x0a0000
#define H6ISP_REG_GP0			0x0c0100
#define H6ISP_REG_GP1			0x0c0104
#define H6ISP_REG_GP2			0x0c0108
#define H6ISP_REG_GP3			0x0c010c
#define H6ISP_REG_GP7			0x0c011c
#define H6ISP_REG_DOORBELL		0x0c0500
#define H6ISP_REG_IRQ_ACK		0x0c050c
#define H6ISP_REG_FW_IOVA		0x100008
#define H6ISP_REG_CPU_CFG0		0x10000c
#define H6ISP_REG_CPU_CFG1		0x100010
#define H6ISP_REG_CPU_CFG2		0x100014
#define H6ISP_REG_CPU_CFG3		0x100018
#define H6ISP_REG_CPU_CFG4		0x10001c
#define H6ISP_REG_CPU_CFG5		0x100020
#define H6ISP_REG_CPU_RESET		0x100028
#define H6ISP_REG_CPU_V5_CFG3		0x100030
#define H6ISP_REG_CPU_V5_CFG4		0x10003c
#define H6ISP_REG_CPU_V5_CFG5		0x100040
#define H6ISP_REG_CPU_V5_RESET		0x100044
#define H6ISP_REG_CPU_V5_FABRIC		0x10080c

/* Handshake constants */
#define H6ISP_WAKE_SIGNAL		0x08042006U
#define H6ISP_BOOT_ACK			0xf7fbdff9U
#define H6ISP_APERTURE_SIZE		0x10000000U

/* Arena layout (single DART-mapped 96 MiB region so all offsets >= fw_iova) */
#define H6ISP_ARENA_SIZE		(96 * SZ_1M)
#define H6ISP_FW_MAX_SIZE		(4 * SZ_1M)
#define H6ISP_BOOT_ARGS_OFF		0x00400000U
#define H6ISP_CMD_BUF_OFF		0x00410000U
#define H6ISP_CMD_BUF_SIZE		0x00010000U
#define H6ISP_IPC_QUEUE_OFF		0x00420000U
#define H6ISP_IPC_QUEUE_MAX		0x000e0000U
#define H6ISP_BUF_PKT_OFF		0x00500000U
#define H6ISP_BUF_PKT_SIZE		0x00000180U
#define H6ISP_BUF_PKT_STRIDE		0x00000200U
#define H6ISP_BUF_PKT_COUNT		16
#define H6ISP_POOL_START_OFF		0x00510000U

/* IPC protocol constants */
#define H6ISP_MAX_CHANNELS		32
#define H6ISP_MAX_IRQS			4
#define H6ISP_CHAN_DESC_SIZE		256
#define H6ISP_RING_ENTRY_SIZE		64
#define H6ISP_CHAN_TYPE_H2T		0
#define H6ISP_CHAN_TYPE_T2H		1

/* CISP command opcodes */
#define CISP_CMD_START			0x0000
#define CISP_CMD_STOP			0x0001
#define CISP_CMD_PRINT_ENABLE		0x0004
#define CISP_CMD_DMAINFO_SHOW		0x000a
#define CISP_CMD_POWER_DOWN		0x0010
#define CISP_CMD_CH_START		0x0100
#define CISP_CMD_CH_STOP		0x0101
#define CISP_CMD_CH_CAMERA_CONFIG_SELECT 0x0107
#define CISP_CMD_CH_INFO_GET		0x010d
#define CISP_CMD_CH_BUFFER_POOL_GET	0x0116
#define CISP_CMD_CH_BUFFER_POOL_SET	0x0117
#define CISP_CMD_CH_AE_START		0x0200
#define CISP_CMD_CH_AWB_START		0x0300
#define CISP_CMD_CH_OUTPUT_CONFIG_SET	0x0b01
#define CISP_CMD_CH_PREVIEW_STREAM_SET	0x0b0d
#define CISP_CMD_CH_SET_FILE_LOAD	0x0111

/* V4L2 camera channels */
#define H6ISP_NUM_CAMS			2
#define H6ISP_FRAME_SLOTS		4
#define H6ISP_DEF_WIDTH			1280
#define H6ISP_DEF_HEIGHT		720
#define H6ISP_MIN_WIDTH			320
#define H6ISP_MIN_HEIGHT		240
#define H6ISP_MAX_WIDTH			3264
#define H6ISP_MAX_HEIGHT		2448

struct h6isp_boot_args {
	__le32 fw_iova;			/* +0x00 */
	__le32 ipc_queue_off;		/* +0x04 */
	__le32 fw_buf_size;		/* +0x08 */
	__le32 remaining_aperture;	/* +0x0c */
	__le32 heap_off;		/* +0x10 */
	__le32 heap_size;		/* +0x14 */
	__le32 shared_buf_size;		/* +0x18 */
	__le32 reserved0[8];		/* +0x1c..0x38 */
	__le32 unk_3c;			/* +0x3c = 0x0c */
	__le32 sensor_type;		/* +0x40 */
	__le32 reserved1[12];		/* +0x44..0x70 */
} __packed;

struct h6isp_chan_desc {
	char name[64];			/* +0x00 */
	__le32 type;			/* +0x40 (0=H2T, 1=T2H, 2=TERMINAL) */
	__le32 src;			/* +0x44 (IRQ/doorbell bit 0..3) */
	__le32 size;			/* +0x48 (ring entry count) */
	__le32 ring_off;		/* +0x4c (offset relative to fw_iova) */
	u8 reserved[176];		/* +0x50..0xff */
} __packed;

struct h6isp_ring_entry {
	__le32 arg0;
	__le32 arg1;
	__le32 arg2;
	u8 reserved[H6ISP_RING_ENTRY_SIZE - 12];
} __packed;

/* 40-byte buffer descriptor inside 0x180-byte BUF_H2T / BUF_T2H packet */
struct h6isp_buf_desc {
	__le32 plane_addr[3];		/* +0x00..0x08 (offset relative to fw_iova) */
	__le32 plane_flags[3];		/* +0x0c..0x14 */
	__le32 num_planes;		/* +0x18 */
	__le32 pool_id;			/* +0x1c */
	__le64 tag;			/* +0x20 */
} __packed;

struct h6isp_buf_pkt {
	__le32 msg_type;		/* +0x00 (1 = frame buffer) */
	__le32 count;			/* +0x04 (1..8) */
	struct h6isp_buf_desc desc[8];	/* +0x08..0x147 (8 * 40 = 320 bytes) */
	u8 reserved[H6ISP_BUF_PKT_SIZE - 8 - 8 * sizeof(struct h6isp_buf_desc)];
} __packed;

struct h6isp_channel {
	char name[64];
	u32 type;
	u32 is_h2t; /* 1 for H2T (desc->type == 0), 0 for T2H */
	u32 src;
	u32 size;
	u32 ring_off;
	struct h6isp_ring_entry *ring;
	int read_idx;
	int write_idx;
	spinlock_t lock;
};

struct h6isp_alloc_block {
	struct list_head node;
	u32 off;
	u32 size;
	bool used;
};

struct h6isp_vbuf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct h6isp_dev;

struct h6isp_cam {
	struct h6isp_dev *isp;
	unsigned int id;		/* 0 = rear, 1 = front */
	struct video_device vdev;
	struct vb2_queue vbq;
	struct mutex vlock;
	struct v4l2_pix_format pix;

	spinlock_t qlock;
	struct list_head buf_queue;
	bool streaming;
	u32 seq;

	/* Arena-backed frame & metadata slots for BUF_H2T/BUF_T2H */
	u32 slot_off[H6ISP_FRAME_SLOTS];
	u32 slot_size;
	u32 meta_off[H6ISP_FRAME_SLOTS];
	u32 meta_size;
	u32 preview_pool_id;
	u32 meta_pool_id;
	u32 pkt_idx;
};

struct h6isp_dev {
	struct device *dev;
	void __iomem *mmio;
	int irqs[H6ISP_MAX_IRQS];
	int num_irqs;

	/* Power domains */
	struct device *pd_isp;
	struct device *pd_sens0;
	struct device *pd_sens1;
	struct device_link *dl_isp;
	struct device_link *dl_sens0;
	struct device_link *dl_sens1;

	/* GPIOs */
	struct gpio_desc *gpio_avdd;
	struct gpio_desc *gpio_s0_shut;
	struct gpio_desc *gpio_s0_clk;
	struct gpio_desc *gpio_s1_shut;
	struct gpio_desc *gpio_s1_clk;
	struct gpio_desc *gpio_torch;

	u32 sensor_type;
	u32 isp_version;

	/* State lock */
	struct mutex lock;
	bool running;

	/* Single DART-mapped arena */
	void *arena_cpu;
	dma_addr_t arena_iova;
	size_t arena_size;
	struct mutex pool_lock;
	u32 pool_cursor;
	struct list_head allocs;
	u64 shared_alloc_count;
	u64 shared_free_count;

	/* IPC channels */
	u32 num_channels;
	struct h6isp_channel chans[H6ISP_MAX_CHANNELS];
	struct h6isp_channel *ch_io;
	struct h6isp_channel *ch_io_t2h;
	struct h6isp_channel *ch_debug;
	struct h6isp_channel *ch_terminal;
	struct h6isp_channel *ch_sharedmalloc;
	struct h6isp_channel *ch_buf_h2t;
	struct h6isp_channel *ch_buf_t2h;

	/* Command completion */
	struct mutex cmd_lock;
	struct completion cmd_done;
	u32 cmd_resp_arg0;
	u32 cmd_resp_arg1;
	u32 cmd_resp_arg2;

	/* IRQ tracking */
	atomic_t irq_pending;
	atomic64_t irq_count;

	/* Sensor detection cache */
	bool sensor_probed[H6ISP_NUM_CAMS];
	u32 sensor_detected[H6ISP_NUM_CAMS];

	/* V4L2 */
	struct v4l2_device v4l2_dev;
	struct h6isp_cam cams[H6ISP_NUM_CAMS];
};

static int h6isp_boot(struct h6isp_dev *isp);

static inline void h6isp_ring_doorbell(struct h6isp_dev *isp, u32 src)
{
	writel(BIT(src & 0x3), isp->mmio + H6ISP_REG_DOORBELL);
}

static int h6isp_ring_push(struct h6isp_dev *isp, struct h6isp_channel *ch,
			   u32 arg0, u32 arg1, u32 arg2)
{
	struct h6isp_ring_entry *entry;
	unsigned long flags;
	int r, w, next_w;

	if (!ch || !ch->ring || !ch->size)
		return -EINVAL;

	spin_lock_irqsave(&ch->lock, flags);
	w = ch->write_idx;
	if (w < 0) {
		spin_unlock_irqrestore(&ch->lock, flags);
		return -ENOSPC;
	}

	entry = &ch->ring[w];
	entry->arg1 = cpu_to_le32(arg1);
	entry->arg2 = cpu_to_le32(arg2);
	dma_wmb();
	entry->arg0 = cpu_to_le32((arg0 & ~3U) | ((ch->is_h2t & 1U) ^ 1U));
	dma_wmb();

	r = ch->read_idx;
	if (r < 0) {
		ch->read_idx = w;
		r = w;
	}

	next_w = (w + 1 == ch->size) ? 0 : (w + 1);
	ch->write_idx = (next_w == r) ? -1 : next_w;
	spin_unlock_irqrestore(&ch->lock, flags);

	h6isp_ring_doorbell(isp, ch->src);
	return 0;
}

static int h6isp_ring_pop(struct h6isp_channel *ch, u32 *arg0, u32 *arg1, u32 *arg2)
{
	struct h6isp_ring_entry *entry;
	unsigned long flags;
	u32 raw0;
	int r, w, next_r;

	if (!ch || !ch->ring || !ch->size)
		return -EINVAL;

	spin_lock_irqsave(&ch->lock, flags);
	r = ch->read_idx;
	if (r < 0) {
		spin_unlock_irqrestore(&ch->lock, flags);
		return -EAGAIN;
	}

	entry = &ch->ring[r];
	dma_rmb();
	raw0 = le32_to_cpu(entry->arg0);
	if (((raw0 ^ ch->is_h2t) & 1U) != 0) {
		spin_unlock_irqrestore(&ch->lock, flags);
		return -EAGAIN;
	}

	*arg0 = raw0 & ~3U;
	*arg1 = le32_to_cpu(entry->arg1);
	*arg2 = le32_to_cpu(entry->arg2);

	w = ch->write_idx;
	if (w < 0) {
		ch->write_idx = r;
		w = r;
	}

	next_r = (r + 1 == ch->size) ? 0 : (r + 1);
	ch->read_idx = (next_r == w) ? -1 : next_r;
	spin_unlock_irqrestore(&ch->lock, flags);
	return 0;
}

static u32 h6isp_pool_alloc(struct h6isp_dev *isp, u32 size)
{
	struct h6isp_alloc_block *blk, *best = NULL;
	u32 aligned = ALIGN(max_t(u32, size, SZ_4K), SZ_4K);
	u32 off = 0;

	mutex_lock(&isp->pool_lock);

	/* First-fit reuse of previously freed blocks */
	list_for_each_entry(blk, &isp->allocs, node) {
		if (!blk->used && blk->size >= aligned) {
			best = blk;
			break;
		}
	}

	if (best) {
		if (best->size > aligned) {
			struct h6isp_alloc_block *rem = kzalloc(sizeof(*rem), GFP_KERNEL);

			if (rem) {
				rem->off = best->off + aligned;
				rem->size = best->size - aligned;
				rem->used = false;
				best->size = aligned;
				list_add(&rem->node, &best->node);
			}
		}
		best->used = true;
		memset(isp->arena_cpu + best->off, 0, best->size);
		off = best->off;
		goto out;
	}

	if (isp->pool_cursor + aligned > isp->arena_size) {
		dev_err(isp->dev, "arena OOM: requested %u bytes (cursor 0x%x / 0x%zx)\n",
			aligned, isp->pool_cursor, isp->arena_size);
		goto out;
	}

	blk = kzalloc(sizeof(*blk), GFP_KERNEL);
	if (!blk)
		goto out;

	off = isp->pool_cursor;
	isp->pool_cursor += aligned;
	blk->off = off;
	blk->size = aligned;
	blk->used = true;
	list_add_tail(&blk->node, &isp->allocs);
	memset(isp->arena_cpu + off, 0, aligned);
out:
	mutex_unlock(&isp->pool_lock);
	return off;
}

static void h6isp_pool_free(struct h6isp_dev *isp, u32 off)
{
	struct h6isp_alloc_block *blk;

	mutex_lock(&isp->pool_lock);
	list_for_each_entry(blk, &isp->allocs, node) {
		if (blk->off == off && blk->used) {
			blk->used = false;
			/* Coalesce with next free block */
			if (!list_is_last(&blk->node, &isp->allocs)) {
				struct h6isp_alloc_block *next =
					list_next_entry(blk, node);

				if (!next->used && blk->off + blk->size == next->off) {
					blk->size += next->size;
					list_del(&next->node);
					kfree(next);
				}
			}
			/* Coalesce with previous free block */
			if (!list_is_first(&blk->node, &isp->allocs)) {
				struct h6isp_alloc_block *prev =
					list_prev_entry(blk, node);

				if (!prev->used && prev->off + prev->size == blk->off) {
					prev->size += blk->size;
					list_del(&blk->node);
					kfree(blk);
					blk = prev;
				}
			}
			/* Reclaim tail back to bump cursor */
			if (list_is_last(&blk->node, &isp->allocs) &&
			    blk->off + blk->size == isp->pool_cursor) {
				isp->pool_cursor = blk->off;
				list_del(&blk->node);
				kfree(blk);
			}
			break;
		}
	}
	mutex_unlock(&isp->pool_lock);
}

static void h6isp_pool_reset(struct h6isp_dev *isp)
{
	struct h6isp_alloc_block *blk, *tmp;

	mutex_lock(&isp->pool_lock);
	list_for_each_entry_safe(blk, tmp, &isp->allocs, node) {
		list_del(&blk->node);
		kfree(blk);
	}
	isp->pool_cursor = H6ISP_POOL_START_OFF;
	mutex_unlock(&isp->pool_lock);
}

static void h6isp_drain_buf_h2t(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	if (!isp->ch_buf_h2t)
		return;
	while (h6isp_ring_pop(isp->ch_buf_h2t, &arg0, &arg1, &arg2) == 0)
		;
}

static int h6isp_submit_slot(struct h6isp_cam *cam, unsigned int slot)
{
	struct h6isp_dev *isp = cam->isp;
	u32 pkt_off = H6ISP_BUF_PKT_OFF +
		      ((cam->id * 8 + (cam->pkt_idx++ & 7)) * H6ISP_BUF_PKT_STRIDE);
	struct h6isp_buf_pkt *pkt = isp->arena_cpu + pkt_off;
	u32 y_size = cam->pix.bytesperline * cam->pix.height;

	if (!isp->ch_buf_h2t || !cam->slot_off[slot] || !cam->preview_pool_id)
		return -EINVAL;

	h6isp_drain_buf_h2t(isp);

	memset(pkt, 0, sizeof(*pkt));
	pkt->msg_type = cpu_to_le32(1);
	pkt->count = cpu_to_le32(1);
	pkt->desc[0].plane_addr[0] = cpu_to_le32(cam->slot_off[slot]);
	pkt->desc[0].plane_addr[1] = cpu_to_le32(cam->slot_off[slot] + y_size);
	pkt->desc[0].num_planes = cpu_to_le32(2);
	pkt->desc[0].pool_id = cpu_to_le32(cam->preview_pool_id);
	pkt->desc[0].tag = cpu_to_le64(((u64)cam->id << 32) | (slot + 1));
	dma_wmb();

	return h6isp_ring_push(isp, isp->ch_buf_h2t, pkt_off, H6ISP_BUF_PKT_SIZE, 0x30000000);
}

static int h6isp_submit_meta(struct h6isp_cam *cam, unsigned int slot)
{
	struct h6isp_dev *isp = cam->isp;
	u32 pkt_off = H6ISP_BUF_PKT_OFF +
		      ((cam->id * 8 + (cam->pkt_idx++ & 7)) * H6ISP_BUF_PKT_STRIDE);
	struct h6isp_buf_pkt *pkt = isp->arena_cpu + pkt_off;

	if (!isp->ch_buf_h2t || !cam->meta_off[slot] || !cam->meta_pool_id)
		return -EINVAL;

	h6isp_drain_buf_h2t(isp);

	memset(pkt, 0, sizeof(*pkt));
	pkt->msg_type = cpu_to_le32(1);
	pkt->count = cpu_to_le32(1);
	pkt->desc[0].plane_addr[0] = cpu_to_le32(cam->meta_off[slot]);
	pkt->desc[0].num_planes = cpu_to_le32(1);
	pkt->desc[0].pool_id = cpu_to_le32(cam->meta_pool_id);
	pkt->desc[0].tag = cpu_to_le64(((u64)cam->id << 32) | 0x80000000U | (slot + 1));
	dma_wmb();

	return h6isp_ring_push(isp, isp->ch_buf_h2t, pkt_off, H6ISP_BUF_PKT_SIZE, 0x30000000);
}

static void h6isp_handle_buf_t2h(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_buf_t2h, &arg0, &arg1, &arg2) == 0) {
		if (arg0 + sizeof(struct h6isp_buf_pkt) <= isp->arena_size) {
			const struct h6isp_buf_pkt *pkt = isp->arena_cpu + arg0;
			u32 count = min_t(u32, le32_to_cpu(pkt->count), 8);
			u32 i;

			dma_rmb();
			dev_dbg(isp->dev,
				"BUF_T2H: off=0x%x msg=%u count=%u arg1=0x%x arg2=0x%x\n",
				arg0, le32_to_cpu(pkt->msg_type), count, arg1, arg2);
			for (i = 0; i < count; i++) {
				u64 tag = le64_to_cpu(pkt->desc[i].tag);
				u32 cam_id = (u32)(tag >> 32);
				u32 raw_slot = (u32)(tag & 0xffffffffU);
				bool is_meta = !!(raw_slot & 0x80000000U);
				u32 slot = raw_slot & ~0x80000000U;
				struct h6isp_cam *cam;
				struct h6isp_vbuf *vbuf = NULL;
				unsigned long flags;

				if (cam_id >= H6ISP_NUM_CAMS || slot == 0 ||
				    slot > H6ISP_FRAME_SLOTS)
					continue;
				slot--;
				cam = &isp->cams[cam_id];

				if (is_meta) {
					if (cam->streaming)
						h6isp_submit_meta(cam, slot);
					continue;
				}

				spin_lock_irqsave(&cam->qlock, flags);
				if (cam->streaming && !list_empty(&cam->buf_queue)) {
					vbuf = list_first_entry(&cam->buf_queue,
								struct h6isp_vbuf, list);
					list_del(&vbuf->list);
				}
				spin_unlock_irqrestore(&cam->qlock, flags);

				if (vbuf && cam->slot_off[slot]) {
					void *dst = vb2_plane_vaddr(&vbuf->vb.vb2_buf, 0);

					if (dst)
						memcpy(dst, isp->arena_cpu + cam->slot_off[slot],
						       cam->pix.sizeimage);
					vb2_set_plane_payload(&vbuf->vb.vb2_buf, 0,
							      cam->pix.sizeimage);
					vbuf->vb.vb2_buf.timestamp = ktime_get_ns();
					vbuf->vb.sequence = cam->seq++;
					vbuf->vb.field = V4L2_FIELD_NONE;
					vb2_buffer_done(&vbuf->vb.vb2_buf, VB2_BUF_STATE_DONE);
				}

				if (cam->streaming)
					h6isp_submit_slot(cam, slot);
			}
		}
		h6isp_ring_push(isp, isp->ch_buf_t2h, arg0, 0, 0);
	}
}

static void h6isp_handle_terminal(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_terminal, &arg0, &arg1, &arg2) == 0) {
		if (arg0 < isp->arena_size) {
			const char *msg = isp->arena_cpu + arg0;
			size_t maxlen = min_t(size_t, isp->arena_size - arg0, 256);

			dev_info(isp->dev, "ISPCPU: %.*s\n", (int)strnlen(msg, maxlen), msg);
		}
		h6isp_ring_push(isp, isp->ch_terminal, 0, 0, 0);
	}
}

static void h6isp_handle_sharedmalloc(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_sharedmalloc, &arg0, &arg1, &arg2) == 0) {
		u32 reply = 0;

		if (arg0 != 0) {
			dev_dbg(isp->dev, "SHAREDMALLOC free off=0x%x\n", arg0);
			h6isp_pool_free(isp, arg0);
			isp->shared_free_count++;
		} else {
			reply = h6isp_pool_alloc(isp, arg1);
			if (reply)
				isp->shared_alloc_count++;
			dev_dbg(isp->dev, "SHAREDMALLOC alloc size=%u tag=0x%x -> off=0x%x\n",
				arg1, arg2, reply);
		}
		h6isp_ring_push(isp, isp->ch_sharedmalloc, reply, 0, 0);
	}
}

static void h6isp_handle_io_t2h(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_io_t2h, &arg0, &arg1, &arg2) == 0) {
		dev_dbg(isp->dev, "IO_T2H msg off=0x%x arg1=0x%x arg2=0x%x\n",
			arg0, arg1, arg2);
		h6isp_ring_push(isp, isp->ch_io_t2h, arg0, 0, 0);
	}
}

static void h6isp_handle_io_reply(struct h6isp_dev *isp)
{
	u32 arg0, arg1, arg2;

	while (h6isp_ring_pop(isp->ch_io, &arg0, &arg1, &arg2) == 0) {
		isp->cmd_resp_arg0 = arg0;
		isp->cmd_resp_arg1 = arg1;
		isp->cmd_resp_arg2 = arg2;
		complete(&isp->cmd_done);
	}
}

static irqreturn_t h6isp_irq_hard(int irq, void *data)
{
	struct h6isp_dev *isp = data;
	u32 pending;

	if (!isp->running)
		return IRQ_NONE;

	pending = readl(isp->mmio + H6ISP_REG_IRQ_STATUS);
	if (!pending)
		return IRQ_NONE;

	writel(pending, isp->mmio + H6ISP_REG_IRQ_ACK);
	atomic_or(pending, &isp->irq_pending);
	atomic64_inc(&isp->irq_count);
	return IRQ_WAKE_THREAD;
}

static irqreturn_t h6isp_irq_thread(int irq, void *data)
{
	struct h6isp_dev *isp = data;

	atomic_xchg(&isp->irq_pending, 0);

	if (isp->ch_terminal)
		h6isp_handle_terminal(isp);
	if (isp->ch_sharedmalloc)
		h6isp_handle_sharedmalloc(isp);
	if (isp->ch_buf_h2t)
		h6isp_drain_buf_h2t(isp);
	if (isp->ch_buf_t2h)
		h6isp_handle_buf_t2h(isp);
	if (isp->ch_io_t2h)
		h6isp_handle_io_t2h(isp);
	if (isp->ch_io)
		h6isp_handle_io_reply(isp);

	return IRQ_HANDLED;
}

static int h6isp_send_cmd(struct h6isp_dev *isp, void *buf, u32 cmd_size,
			  u32 resp_size, unsigned int timeout_ms)
{
	void *cmd_cpu;
	u16 opcode;
	unsigned long left;
	int ret;

	if (!isp->ch_io)
		return -ENODEV;
	if (cmd_size > H6ISP_CMD_BUF_SIZE || resp_size > H6ISP_CMD_BUF_SIZE)
		return -EINVAL;

	mutex_lock(&isp->cmd_lock);
	cmd_cpu = isp->arena_cpu + H6ISP_CMD_BUF_OFF;
	memcpy(cmd_cpu, buf, cmd_size);
	memset(cmd_cpu + 6, 0, 2);
	opcode = le16_to_cpup((__le16 *)(cmd_cpu + 4));
	dma_wmb();

	reinit_completion(&isp->cmd_done);
	ret = h6isp_ring_push(isp, isp->ch_io, H6ISP_CMD_BUF_OFF, cmd_size, resp_size);
	if (ret) {
		mutex_unlock(&isp->cmd_lock);
		return ret;
	}

	left = wait_for_completion_timeout(&isp->cmd_done, msecs_to_jiffies(timeout_ms));
	if (!left) {
		dev_err(isp->dev, "command 0x%04x timed out (%u ms)\n", opcode, timeout_ms);
		mutex_unlock(&isp->cmd_lock);
		return -ETIMEDOUT;
	}

	dma_rmb();
	memcpy(buf, cmd_cpu, resp_size);
	mutex_unlock(&isp->cmd_lock);
	return 0;
}

static int h6isp_power_on_hw(struct h6isp_dev *isp)
{
	int ret;

	if (isp->gpio_avdd) {
		gpiod_set_value_cansleep(isp->gpio_avdd, 1);
		msleep(2);
	}
	if (isp->gpio_s0_clk)
		gpiod_set_value_cansleep(isp->gpio_s0_clk, 1);
	if (isp->gpio_s1_clk)
		gpiod_set_value_cansleep(isp->gpio_s1_clk, 1);
	if (isp->gpio_s0_shut)
		gpiod_set_value_cansleep(isp->gpio_s0_shut, 1);
	if (isp->gpio_s1_shut)
		gpiod_set_value_cansleep(isp->gpio_s1_shut, 1);
	msleep(5);

	ret = pm_runtime_resume_and_get(isp->pd_isp);
	if (ret) {
		dev_err(isp->dev, "failed to power on ps_isp: %d\n", ret);
		goto err_avdd;
	}
	if (isp->pd_sens0) {
		ret = pm_runtime_resume_and_get(isp->pd_sens0);
		if (ret)
			dev_warn(isp->dev, "ps_ispsens0 resume failed: %d\n", ret);
	}
	if (isp->pd_sens1) {
		ret = pm_runtime_resume_and_get(isp->pd_sens1);
		if (ret)
			dev_warn(isp->dev, "ps_ispsens1 resume failed: %d\n", ret);
	}

	writel(1, isp->mmio + H6ISP_REG_POWER_CTRL);
	return 0;

err_avdd:
	if (isp->gpio_s0_shut)
		gpiod_set_value_cansleep(isp->gpio_s0_shut, 0);
	if (isp->gpio_s1_shut)
		gpiod_set_value_cansleep(isp->gpio_s1_shut, 0);
	if (isp->gpio_s0_clk)
		gpiod_set_value_cansleep(isp->gpio_s0_clk, 0);
	if (isp->gpio_s1_clk)
		gpiod_set_value_cansleep(isp->gpio_s1_clk, 0);
	if (isp->gpio_avdd)
		gpiod_set_value_cansleep(isp->gpio_avdd, 0);
	return ret;
}

static void h6isp_power_off_hw(struct h6isp_dev *isp)
{
	if (isp->pd_sens1)
		pm_runtime_put_sync(isp->pd_sens1);
	if (isp->pd_sens0)
		pm_runtime_put_sync(isp->pd_sens0);
	pm_runtime_put_sync(isp->pd_isp);

	if (isp->gpio_s0_shut)
		gpiod_set_value_cansleep(isp->gpio_s0_shut, 0);
	if (isp->gpio_s1_shut)
		gpiod_set_value_cansleep(isp->gpio_s1_shut, 0);
	if (isp->gpio_s0_clk)
		gpiod_set_value_cansleep(isp->gpio_s0_clk, 0);
	if (isp->gpio_s1_clk)
		gpiod_set_value_cansleep(isp->gpio_s1_clk, 0);
	if (isp->gpio_avdd)
		gpiod_set_value_cansleep(isp->gpio_avdd, 0);
}

static int h6isp_parse_channels(struct h6isp_dev *isp, u32 table_off, u32 count)
{
	u32 i;

	if (count > H6ISP_MAX_CHANNELS) {
		dev_err(isp->dev, "invalid channel count %u\n", count);
		return -EINVAL;
	}
	if (table_off + count * H6ISP_CHAN_DESC_SIZE > isp->arena_size) {
		dev_err(isp->dev, "channel table out of bounds (0x%x, %u)\n", table_off, count);
		return -EINVAL;
	}

	isp->num_channels = count;
	isp->ch_io = NULL;
	isp->ch_io_t2h = NULL;
	isp->ch_debug = NULL;
	isp->ch_terminal = NULL;
	isp->ch_sharedmalloc = NULL;
	isp->ch_buf_h2t = NULL;
	isp->ch_buf_t2h = NULL;

	for (i = 0; i < count; i++) {
		const struct h6isp_chan_desc *desc =
			isp->arena_cpu + table_off + i * H6ISP_CHAN_DESC_SIZE;
		struct h6isp_channel *ch = &isp->chans[i];

		strscpy(ch->name, desc->name, sizeof(ch->name));
		ch->type = le32_to_cpu(desc->type);
		ch->src = le32_to_cpu(desc->src);
		ch->size = le32_to_cpu(desc->size);
		ch->ring_off = le32_to_cpu(desc->ring_off);
		spin_lock_init(&ch->lock);

		if (ch->ring_off + ch->size * H6ISP_RING_ENTRY_SIZE > isp->arena_size) {
			dev_err(isp->dev, "channel '%s' ring out of bounds (0x%x, %u)\n",
				ch->name, ch->ring_off, ch->size);
			return -EINVAL;
		}
		ch->ring = isp->arena_cpu + ch->ring_off;
		ch->is_h2t = (ch->type == H6ISP_CHAN_TYPE_H2T) ? 1 : 0;

		if (ch->is_h2t) {
			u32 j;

			ch->read_idx = -1;
			ch->write_idx = 0;
			for (j = 0; j < ch->size; j++) {
				ch->ring[j].arg0 = cpu_to_le32(1);
				ch->ring[j].arg1 = 0;
				ch->ring[j].arg2 = 0;
			}
		} else {
			ch->read_idx = 0;
			ch->write_idx = -1;
		}
		dma_wmb();

		dev_info(isp->dev, "IPC ch[%u]: %-14s type=%u src=%u entries=%u off=0x%x\n",
			 i, ch->name, ch->type, ch->src, ch->size, ch->ring_off);

		if (!strcmp(ch->name, "IO"))
			isp->ch_io = ch;
		else if (!strcmp(ch->name, "IO_T2H"))
			isp->ch_io_t2h = ch;
		else if (!strcmp(ch->name, "DEBUG"))
			isp->ch_debug = ch;
		else if (!strcmp(ch->name, "TERMINAL"))
			isp->ch_terminal = ch;
		else if (!strcmp(ch->name, "SHAREDMALLOC"))
			isp->ch_sharedmalloc = ch;
		else if (!strcmp(ch->name, "BUF_H2T"))
			isp->ch_buf_h2t = ch;
		else if (!strcmp(ch->name, "BUF_T2H"))
			isp->ch_buf_t2h = ch;
	}

	if (!isp->ch_io || !isp->ch_sharedmalloc) {
		dev_err(isp->dev, "missing required IPC channels (IO=%p SHAREDMALLOC=%p)\n",
			isp->ch_io, isp->ch_sharedmalloc);
		return -ENODEV;
	}
	return 0;
}

static void h6isp_query_sensors(struct h6isp_dev *isp)
{
	u8 buf[0xc4];
	int ch, ret;

	for (ch = 0; ch < H6ISP_NUM_CAMS; ch++) {
		memset(buf, 0, sizeof(buf));
		*(__le16 *)(buf + 0x04) = cpu_to_le16(CISP_CMD_CH_INFO_GET);
		*(__le32 *)(buf + 0x08) = cpu_to_le32(ch);

		ret = h6isp_send_cmd(isp, buf, sizeof(buf), sizeof(buf), 2000);
		if (ret) {
			dev_warn(isp->dev, "CH_INFO_GET(ch=%d) failed: %d\n", ch, ret);
			continue;
		}
		isp->sensor_probed[ch] = true;
		isp->sensor_detected[ch] = le32_to_cpup((__le32 *)(buf + 0x60));
		dev_info(isp->dev, "camera channel %d: detected=0x%x status=0x%x\n",
			 ch, isp->sensor_detected[ch],
			 le16_to_cpup((__le16 *)(buf + 0x06)));
	}
}

static void h6isp_soft_reset(struct h6isp_dev *isp)
{
	static const u32 drain_regs[] = {
		0x24, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x40,
		0x48, 0x4c, 0x50, 0x54, 0x58, 0x5c, 0x60, 0x64,
	};
	int i;

	writel(0, isp->mmio + (isp->isp_version == 5 ?
			       H6ISP_REG_CPU_V5_RESET : H6ISP_REG_CPU_RESET));
	msleep(50);

	if (isp->isp_version >= 4) {
		for (i = 0; i < ARRAY_SIZE(drain_regs); i++)
			writel(0xffff, isp->mmio + drain_regs[i]);
	}

	writel(0xffffffff, isp->mmio + 0x100a00);
	writel(0xffffffff, isp->mmio + 0x100a04);
	writel(0xffffffff, isp->mmio + 0x100a08);
	for (i = 0; i < 8; i++)
		readl(isp->mmio + 0x10081c);
	msleep(50);
}

static int h6isp_boot(struct h6isp_dev *isp)
{
	const struct firmware *fw = NULL;
	struct h6isp_boot_args *args;
	u32 val, fw_buf_size, num_ch, ipc_q_size, heap_size, heap_off, chan_table_off;
	u8 cmd_buf[16];
	int i, ret;

	if (isp->running)
		return 0;

	ret = request_firmware(&fw, H6ISP_FW_NAME, isp->dev);
	if (ret) {
		dev_err(isp->dev, "failed to load %s: %d\n", H6ISP_FW_NAME, ret);
		return ret;
	}
	if (fw->size > H6ISP_FW_MAX_SIZE) {
		dev_err(isp->dev, "firmware too large (%zu > %u)\n",
			fw->size, H6ISP_FW_MAX_SIZE);
		release_firmware(fw);
		return -EINVAL;
	}

	isp->arena_size = H6ISP_ARENA_SIZE;
	isp->arena_cpu = dma_alloc_coherent(isp->dev, isp->arena_size,
					    &isp->arena_iova, GFP_KERNEL);
	if (!isp->arena_cpu) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memset(isp->arena_cpu, 0, H6ISP_POOL_START_OFF);
	memcpy(isp->arena_cpu, fw->data, fw->size);
	dev_info(isp->dev, "loaded %s (%zu bytes) at IOVA %pad\n",
		 H6ISP_FW_NAME, fw->size, &isp->arena_iova);
	release_firmware(fw);

	h6isp_pool_reset(isp);
	isp->shared_alloc_count = 0;
	isp->shared_free_count = 0;
	for (i = 0; i < H6ISP_NUM_CAMS; i++) {
		isp->sensor_probed[i] = false;
		isp->sensor_detected[i] = 0;
	}

	ret = h6isp_power_on_hw(isp);
	if (ret)
		goto err_free_arena;

	isp->isp_version = readl(isp->mmio + H6ISP_REG_VERSION) >> 16;
	fw_buf_size = (isp->isp_version == 5) ? 0x400000U : 0x300000U;
	dev_info(isp->dev, "H6ISP hardware version %u (fw_buf_size=0x%x)\n",
		 isp->isp_version, fw_buf_size);

	h6isp_soft_reset(isp);

	for (i = 0; i < 8; i++)
		writel(0, isp->mmio + H6ISP_REG_GP0 + i * 4);

	if (isp->isp_version == 3) {
		writel(0x404, isp->mmio + H6ISP_REG_FABRIC_CFG);
		writel(0x240010, isp->mmio + H6ISP_REG_BUS_CFG0);
		writel(0x3030, isp->mmio + H6ISP_REG_BUS_CFG1);
		writel(0x4040, isp->mmio + H6ISP_REG_BUS_CFG2);
	} else if (isp->isp_version == 5) {
		writel(0x80550034, isp->mmio + H6ISP_REG_BUS_CFG2);
		writel(0x60000001, isp->mmio + H6ISP_REG_CPU_V5_FABRIC);
		writel(0xf0401, isp->mmio + H6ISP_REG_CPU_V5_CFG5);
	}

	dma_wmb();
	writel((u32)isp->arena_iova, isp->mmio + H6ISP_REG_FW_IOVA);
	if (isp->isp_version != 5) {
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG0);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG1);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG2);
		writel(0xfffff000, isp->mmio + H6ISP_REG_CPU_CFG3);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG4);
		writel(0x10, isp->mmio + H6ISP_REG_CPU_RESET);
	} else {
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG1);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG3);
		writel(0, isp->mmio + H6ISP_REG_CPU_CFG5);
		writel(0xfffff000, isp->mmio + H6ISP_REG_CPU_RESET);
		writel(0, isp->mmio + H6ISP_REG_CPU_V5_CFG3);
		writel(0, isp->mmio + H6ISP_REG_CPU_V5_CFG4);
		writel(0x30, isp->mmio + H6ISP_REG_CPU_V5_RESET);
	}

	ret = readl_poll_timeout(isp->mmio + H6ISP_REG_GP7, val,
				 val == H6ISP_WAKE_SIGNAL, 1000, 2000000);
	if (ret) {
		dev_err(isp->dev, "stage 1 boot timeout (GP7=0x%08x)\n", val);
		goto err_power_off;
	}

	num_ch = readl(isp->mmio + H6ISP_REG_GP0);
	ipc_q_size = readl(isp->mmio + H6ISP_REG_GP1) + 1;
	heap_size = max_t(u32, readl(isp->mmio + H6ISP_REG_GP3), SZ_4K);
	dev_info(isp->dev, "ISPCPU awake: num_ch=%u ipc_q_size=0x%x heap_size=0x%x\n",
		 num_ch, ipc_q_size, heap_size);

	if (ipc_q_size > H6ISP_IPC_QUEUE_MAX) {
		dev_err(isp->dev, "ipc_q_size 0x%x exceeds reserved 0x%x\n",
			ipc_q_size, H6ISP_IPC_QUEUE_MAX);
		ret = -ENOMEM;
		goto err_power_off;
	}

	heap_off = h6isp_pool_alloc(isp, heap_size);
	if (!heap_off) {
		ret = -ENOMEM;
		goto err_power_off;
	}

	args = isp->arena_cpu + H6ISP_BOOT_ARGS_OFF;
	memset(args, 0, sizeof(*args));
	args->fw_iova = cpu_to_le32((u32)isp->arena_iova);
	args->ipc_queue_off = cpu_to_le32(H6ISP_IPC_QUEUE_OFF);
	args->fw_buf_size = cpu_to_le32(fw_buf_size);
	args->remaining_aperture = cpu_to_le32(H6ISP_APERTURE_SIZE - fw_buf_size);
	args->heap_off = cpu_to_le32(heap_off);
	args->heap_size = cpu_to_le32(heap_size);
	args->shared_buf_size = cpu_to_le32(isp->arena_size - H6ISP_POOL_START_OFF);
	args->unk_3c = cpu_to_le32(0x0c);
	args->sensor_type = cpu_to_le32(isp->sensor_type);
	dma_wmb();

	writel(H6ISP_BOOT_ARGS_OFF, isp->mmio + H6ISP_REG_GP0);
	writel(H6ISP_BOOT_ACK, isp->mmio + H6ISP_REG_GP7);

	ret = readl_poll_timeout(isp->mmio + H6ISP_REG_GP7, val,
				 val == H6ISP_WAKE_SIGNAL, 1000, 2000000);
	if (ret) {
		dev_err(isp->dev, "stage 2 boot timeout (GP7=0x%08x)\n", val);
		goto err_power_off;
	}

	chan_table_off = readl(isp->mmio + H6ISP_REG_GP0);
	dma_rmb();
	ret = h6isp_parse_channels(isp, chan_table_off, num_ch);
	if (ret)
		goto err_power_off;

	writel(H6ISP_WAKE_SIGNAL, isp->mmio + H6ISP_REG_GP3);
	ret = readl_poll_timeout(isp->mmio + H6ISP_REG_GP3, val,
				 val == 0, 1000, 2000000);
	if (ret) {
		dev_err(isp->dev, "stage 3 boot timeout (GP0=0x%x GP3=0x%x GP7=0x%x IRQ=0x%x)\n",
			readl(isp->mmio + H6ISP_REG_GP0), val,
			readl(isp->mmio + H6ISP_REG_GP7),
			readl(isp->mmio + H6ISP_REG_IRQ_STATUS));
		goto err_power_off;
	}
	dev_info(isp->dev, "ISPCPU Stage 3 ready, enabling interrupts\n");

	isp->running = true;
	writel(0xf, isp->mmio + H6ISP_REG_IRQ_ENABLE);

	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_PRINT_ENABLE);
	*(__le32 *)(cmd_buf + 8) = cpu_to_le32(1);
	ret = h6isp_send_cmd(isp, cmd_buf, 12, 12, 2000);
	dev_info(isp->dev, "CISP_CMD_PRINT_ENABLE: ret=%d status=0x%x\n",
		 ret, le16_to_cpup((__le16 *)(cmd_buf + 6)));

	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_START);
	ret = h6isp_send_cmd(isp, cmd_buf, 8, 8, 5000);
	if (ret) {
		dev_err(isp->dev, "CISP_CMD_START failed: %d\n", ret);
		goto err_disable_irq;
	}
	dev_info(isp->dev, "CISP_CMD_START completed (status=0x%x)\n",
		 le16_to_cpup((__le16 *)(cmd_buf + 6)));

	h6isp_query_sensors(isp);
	return 0;

err_disable_irq:
	isp->running = false;
	writel(0, isp->mmio + H6ISP_REG_IRQ_ENABLE);
err_power_off:
	h6isp_power_off_hw(isp);
	h6isp_pool_reset(isp);
err_free_arena:
	dma_free_coherent(isp->dev, isp->arena_size, isp->arena_cpu, isp->arena_iova);
	isp->arena_cpu = NULL;
	isp->arena_iova = 0;
	return ret;
}

static void h6isp_stop(struct h6isp_dev *isp)
{
	u8 cmd_buf[8];
	u32 val;

	if (!isp->running)
		return;

	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_STOP);
	h6isp_send_cmd(isp, cmd_buf, 8, 8, 1000);

	writel(H6ISP_BOOT_ACK, isp->mmio + H6ISP_REG_GP0);
	memset(cmd_buf, 0, sizeof(cmd_buf));
	*(__le16 *)(cmd_buf + 4) = cpu_to_le16(CISP_CMD_POWER_DOWN);
	h6isp_send_cmd(isp, cmd_buf, 8, 8, 1000);
	readl_poll_timeout(isp->mmio + H6ISP_REG_GP0, val,
			   val == H6ISP_WAKE_SIGNAL, 1000, 500000);

	writel(0, isp->mmio + H6ISP_REG_IRQ_ENABLE);
	writel(0, isp->mmio + (isp->isp_version == 5 ?
			       H6ISP_REG_CPU_V5_RESET : H6ISP_REG_CPU_RESET));
	isp->running = false;

	h6isp_power_off_hw(isp);
	h6isp_pool_reset(isp);

	if (isp->arena_cpu) {
		dma_free_coherent(isp->dev, isp->arena_size,
				  isp->arena_cpu, isp->arena_iova);
		isp->arena_cpu = NULL;
		isp->arena_iova = 0;
	}
	isp->num_channels = 0;
	dev_info(isp->dev, "H6ISP stopped\n");
}

/* ==================== V4L2 Capture Implementation ==================== */

static void h6isp_fill_pix_format(struct v4l2_pix_format *pix, u32 w, u32 h)
{
	pix->width = clamp_t(u32, ALIGN(w, 16), H6ISP_MIN_WIDTH, H6ISP_MAX_WIDTH);
	pix->height = clamp_t(u32, ALIGN(h, 2), H6ISP_MIN_HEIGHT, H6ISP_MAX_HEIGHT);
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = ALIGN(pix->width, 64);
	pix->sizeimage = pix->bytesperline * pix->height * 3 / 2;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
}

static int h6isp_vb2_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				 unsigned int *nplanes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct h6isp_cam *cam = vb2_get_drv_priv(q);

	if (*nbuffers < 2)
		*nbuffers = 2;
	if (*nplanes)
		return sizes[0] < cam->pix.sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = cam->pix.sizeimage;
	return 0;
}

static int h6isp_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct h6isp_cam *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->pix.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, cam->pix.sizeimage);
	return 0;
}

static void h6isp_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct h6isp_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct h6isp_vbuf *vbuf = container_of(to_vb2_v4l2_buffer(vb),
					       struct h6isp_vbuf, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->qlock, flags);
	list_add_tail(&vbuf->list, &cam->buf_queue);
	spin_unlock_irqrestore(&cam->qlock, flags);
}

static void h6isp_return_all_buffers(struct h6isp_cam *cam, enum vb2_buffer_state state)
{
	struct h6isp_vbuf *vbuf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&cam->qlock, flags);
	list_for_each_entry_safe(vbuf, tmp, &cam->buf_queue, list) {
		list_del(&vbuf->list);
		vb2_buffer_done(&vbuf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&cam->qlock, flags);
}

static int h6isp_vb2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct h6isp_cam *cam = vb2_get_drv_priv(q);
	struct h6isp_dev *isp = cam->isp;
	u8 cmd[64];
	int i, ret;

	mutex_lock(&isp->lock);
	ret = h6isp_boot(isp);
	if (ret) {
		mutex_unlock(&isp->lock);
		h6isp_return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	cam->slot_size = ALIGN(cam->pix.sizeimage, SZ_4K);
	for (i = 0; i < H6ISP_FRAME_SLOTS; i++) {
		if (!cam->slot_off[i]) {
			cam->slot_off[i] = h6isp_pool_alloc(isp, cam->slot_size);
			if (!cam->slot_off[i]) {
				ret = -ENOMEM;
				goto err_unlock;
			}
		}
	}

	/* Select sensor camera config 0 (CISP_CMD_CH_CAMERA_CONFIG_SELECT) */
	memset(cmd, 0, sizeof(cmd));
	*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_CAMERA_CONFIG_SELECT);
	*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
	*(__le32 *)(cmd + 0x0c) = cpu_to_le32(0);
	ret = h6isp_send_cmd(isp, cmd, 0x10, 0x10, 2000);
	dev_info(isp->dev, "cam%u CAMERA_CONFIG_SELECT(0): ret=%d status=0x%x\n",
		 cam->id, ret, le16_to_cpup((__le16 *)(cmd + 6)));

	/* Configure channel output dimensions (CISP_CMD_CH_OUTPUT_CONFIG_SET) */
	memset(cmd, 0, sizeof(cmd));
	*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_OUTPUT_CONFIG_SET);
	*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
	*(__le32 *)(cmd + 0x0c) = cpu_to_le32(cam->pix.width);
	*(__le32 *)(cmd + 0x10) = cpu_to_le32(cam->pix.height);
	*(__le32 *)(cmd + 0x14) = cpu_to_le32(0); /* colorspace */
	*(__le32 *)(cmd + 0x18) = cpu_to_le32(0); /* format: 0 = 2-plane NV12 */
	*(__le32 *)(cmd + 0x1c) = cpu_to_le32(cam->pix.bytesperline);
	*(__le32 *)(cmd + 0x20) = cpu_to_le32(cam->pix.bytesperline);
	*(__le32 *)(cmd + 0x24) = cpu_to_le32(0);
	*(__le32 *)(cmd + 0x28) = cpu_to_le32(0);
	ret = h6isp_send_cmd(isp, cmd, 0x2c, 0x2c, 2000);
	dev_info(isp->dev, "cam%u OUTPUT_CONFIG_SET(%ux%u): ret=%d status=0x%x\n",
		 cam->id, cam->pix.width, cam->pix.height, ret,
		 le16_to_cpup((__le16 *)(cmd + 6)));

	/* Enable preview stream (CISP_CMD_CH_PREVIEW_STREAM_SET) */
	memset(cmd, 0, sizeof(cmd));
	*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_PREVIEW_STREAM_SET);
	*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
	*(__le32 *)(cmd + 0x0c) = cpu_to_le32(1);
	ret = h6isp_send_cmd(isp, cmd, 0x10, 0x10, 2000);
	dev_info(isp->dev, "cam%u PREVIEW_STREAM_SET(1): ret=%d status=0x%x\n",
		 cam->id, ret, le16_to_cpup((__le16 *)(cmd + 6)));

	cam->seq = 0;
	cam->streaming = true;

	/* Start camera channel (CISP_CMD_CH_START) */
	memset(cmd, 0, sizeof(cmd));
	*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_START);
	*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
	ret = h6isp_send_cmd(isp, cmd, 0x0c, 0x0c, 3000);
	dev_info(isp->dev, "cam%u CH_START: ret=%d status=0x%x\n",
		 cam->id, ret, le16_to_cpup((__le16 *)(cmd + 6)));
	if (ret) {
		cam->streaming = false;
		goto err_unlock;
	}

	/* Query buffer pool IDs (CISP_CMD_CH_BUFFER_POOL_CONFIG_GET) */
	{
		u8 pcmd[256];
		u32 n, j;

		memset(pcmd, 0, sizeof(pcmd));
		*(__le16 *)(pcmd + 0x04) = cpu_to_le16(CISP_CMD_CH_BUFFER_POOL_GET);
		*(__le32 *)(pcmd + 0x08) = cpu_to_le32(cam->id);
		*(__le32 *)(pcmd + 0x0c) = cpu_to_le32(12);
		ret = h6isp_send_cmd(isp, pcmd, sizeof(pcmd), sizeof(pcmd), 2000);
		n = min_t(u32, le32_to_cpup((__le32 *)(pcmd + 0x0c)), 12);
		cam->preview_pool_id = 0;
		cam->meta_pool_id = 0;
		cam->meta_size = 0x4000;
		for (j = 0; j < n; j++) {
			u32 off = 0x10 + j * 16;
			u32 w0 = le32_to_cpup((__le32 *)(pcmd + off));
			u32 w2 = le32_to_cpup((__le32 *)(pcmd + off + 8));
			u16 ptype = w0 & 0xffff;
			u16 pid = w0 >> 16;

			if (ptype == 0) {
				cam->meta_pool_id = pid;
				if (w2)
					cam->meta_size = ALIGN(w2, SZ_4K);
			} else if (ptype == 1) {
				cam->preview_pool_id = pid;
			}
		}
		dev_info(isp->dev, "cam%u pools: preview_id=%u meta_id=%u meta_size=0x%x\n",
			 cam->id, cam->preview_pool_id, cam->meta_pool_id, cam->meta_size);
	}

	for (i = 0; i < H6ISP_FRAME_SLOTS; i++) {
		if (cam->meta_pool_id && !cam->meta_off[i]) {
			cam->meta_off[i] = h6isp_pool_alloc(isp, cam->meta_size);
			if (!cam->meta_off[i]) {
				ret = -ENOMEM;
				goto err_unlock;
			}
		}
	}

	for (i = 0; i < H6ISP_FRAME_SLOTS; i++) {
		h6isp_submit_meta(cam, i);
		h6isp_submit_slot(cam, i);
	}

	/* Start Auto-Exposure and Auto-White-Balance */
	memset(cmd, 0, sizeof(cmd));
	*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_AE_START);
	*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
	h6isp_send_cmd(isp, cmd, 0x0c, 0x0c, 1000);

	memset(cmd, 0, sizeof(cmd));
	*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_AWB_START);
	*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
	h6isp_send_cmd(isp, cmd, 0x0c, 0x0c, 1000);

	mutex_unlock(&isp->lock);
	return 0;

err_unlock:
	mutex_unlock(&isp->lock);
	h6isp_return_all_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void h6isp_vb2_stop_streaming(struct vb2_queue *q)
{
	struct h6isp_cam *cam = vb2_get_drv_priv(q);
	struct h6isp_dev *isp = cam->isp;
	u8 cmd[16];

	cam->streaming = false;

	mutex_lock(&isp->lock);
	if (isp->running) {
		memset(cmd, 0, sizeof(cmd));
		*(__le16 *)(cmd + 0x04) = cpu_to_le16(CISP_CMD_CH_STOP);
		*(__le32 *)(cmd + 0x08) = cpu_to_le32(cam->id);
		h6isp_send_cmd(isp, cmd, 0x0c, 0x0c, 2000);
	}
	mutex_unlock(&isp->lock);

	h6isp_return_all_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops h6isp_vb2_ops = {
	.queue_setup = h6isp_vb2_queue_setup,
	.buf_prepare = h6isp_vb2_buf_prepare,
	.buf_queue = h6isp_vb2_buf_queue,
	.start_streaming = h6isp_vb2_start_streaming,
	.stop_streaming = h6isp_vb2_stop_streaming,
};

static int h6isp_vidioc_querycap(struct file *file, void *fh,
				 struct v4l2_capability *cap)
{
	struct h6isp_cam *cam = video_drvdata(file);

	strscpy(cap->driver, H6ISP_DRV_NAME, sizeof(cap->driver));
	snprintf(cap->card, sizeof(cap->card), "Apple H6ISP %s",
		 cam->id == 0 ? "Rear Camera" : "Front Camera");
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s.%u",
		 dev_name(cam->isp->dev), cam->id);
	return 0;
}

static int h6isp_vidioc_enum_fmt(struct file *file, void *fh,
				 struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int h6isp_vidioc_g_fmt(struct file *file, void *fh,
			      struct v4l2_format *f)
{
	struct h6isp_cam *cam = video_drvdata(file);

	f->fmt.pix = cam->pix;
	return 0;
}

static int h6isp_vidioc_try_fmt(struct file *file, void *fh,
				struct v4l2_format *f)
{
	h6isp_fill_pix_format(&f->fmt.pix, f->fmt.pix.width, f->fmt.pix.height);
	return 0;
}

static int h6isp_vidioc_s_fmt(struct file *file, void *fh,
			      struct v4l2_format *f)
{
	struct h6isp_cam *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->vbq))
		return -EBUSY;
	h6isp_fill_pix_format(&f->fmt.pix, f->fmt.pix.width, f->fmt.pix.height);
	cam->pix = f->fmt.pix;
	return 0;
}

static int h6isp_vidioc_enum_framesizes(struct file *file, void *fh,
					struct v4l2_frmsizeenum *fsize)
{
	static const struct { u32 w, h; } sizes[] = {
		{ 640, 480 },
		{ 1280, 720 },
		{ 1920, 1080 },
		{ 3264, 2448 },
	};
	struct h6isp_cam *cam = video_drvdata(file);
	unsigned int max_idx = (cam->id == 0) ? ARRAY_SIZE(sizes) : 2;

	if (fsize->pixel_format != V4L2_PIX_FMT_NV12 || fsize->index >= max_idx)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = sizes[fsize->index].w;
	fsize->discrete.height = sizes[fsize->index].h;
	return 0;
}

static const struct v4l2_ioctl_ops h6isp_ioctl_ops = {
	.vidioc_querycap = h6isp_vidioc_querycap,
	.vidioc_enum_fmt_vid_cap = h6isp_vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap = h6isp_vidioc_g_fmt,
	.vidioc_try_fmt_vid_cap = h6isp_vidioc_try_fmt,
	.vidioc_s_fmt_vid_cap = h6isp_vidioc_s_fmt,
	.vidioc_enum_framesizes = h6isp_vidioc_enum_framesizes,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations h6isp_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int h6isp_register_v4l2(struct h6isp_dev *isp)
{
	int i, ret;

	ret = v4l2_device_register(isp->dev, &isp->v4l2_dev);
	if (ret)
		return ret;

	for (i = 0; i < H6ISP_NUM_CAMS; i++) {
		struct h6isp_cam *cam = &isp->cams[i];
		struct vb2_queue *q = &cam->vbq;
		struct video_device *vdev = &cam->vdev;

		cam->isp = isp;
		cam->id = i;
		mutex_init(&cam->vlock);
		spin_lock_init(&cam->qlock);
		INIT_LIST_HEAD(&cam->buf_queue);
		h6isp_fill_pix_format(&cam->pix, H6ISP_DEF_WIDTH, H6ISP_DEF_HEIGHT);

		q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		q->io_modes = VB2_MMAP | VB2_READ;
		q->drv_priv = cam;
		q->buf_struct_size = sizeof(struct h6isp_vbuf);
		q->ops = &h6isp_vb2_ops;
		q->mem_ops = &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
		q->lock = &cam->vlock;
		q->dev = isp->dev;
		ret = vb2_queue_init(q);
		if (ret)
			goto err_unreg;

		snprintf(vdev->name, sizeof(vdev->name), "apple-h6isp-%s",
			 i == 0 ? "rear" : "front");
		vdev->v4l2_dev = &isp->v4l2_dev;
		vdev->fops = &h6isp_fops;
		vdev->ioctl_ops = &h6isp_ioctl_ops;
		vdev->release = video_device_release_empty;
		vdev->lock = &cam->vlock;
		vdev->queue = q;
		vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE |
				    V4L2_CAP_STREAMING |
				    V4L2_CAP_READWRITE;
		video_set_drvdata(vdev, cam);

		ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
		if (ret)
			goto err_unreg;

		dev_info(isp->dev, "registered /dev/video%d (%s)\n",
			 vdev->num, vdev->name);
	}
	return 0;

err_unreg:
	while (--i >= 0)
		video_unregister_device(&isp->cams[i].vdev);
	v4l2_device_unregister(&isp->v4l2_dev);
	return ret;
}

static void h6isp_unregister_v4l2(struct h6isp_dev *isp)
{
	int i;

	for (i = 0; i < H6ISP_NUM_CAMS; i++)
		video_unregister_device(&isp->cams[i].vdev);
	v4l2_device_unregister(&isp->v4l2_dev);
}

/* ==================== Sysfs Control / Status ==================== */

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct h6isp_dev *isp = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&isp->lock);
	if (sysfs_streq(buf, "boot")) {
		ret = h6isp_boot(isp);
	} else if (sysfs_streq(buf, "stop")) {
		h6isp_stop(isp);
	} else if (sysfs_streq(buf, "ch_info")) {
		if (!isp->running)
			ret = -ENODEV;
		else
			h6isp_query_sensors(isp);
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&isp->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct h6isp_dev *isp = dev_get_drvdata(dev);
	ssize_t len = 0;

	mutex_lock(&isp->lock);
	len += sysfs_emit_at(buf, len, "state: %s\n", isp->running ? "running" : "off");
	len += sysfs_emit_at(buf, len, "version: %u\n", isp->isp_version);
	len += sysfs_emit_at(buf, len, "sensor_type: 0x%x\n", isp->sensor_type);
	len += sysfs_emit_at(buf, len, "channels: %u\n", isp->num_channels);
	len += sysfs_emit_at(buf, len, "irqs: %lld\n",
			     (long long)atomic64_read(&isp->irq_count));
	len += sysfs_emit_at(buf, len, "shared_allocs: %llu frees: %llu\n",
			     isp->shared_alloc_count, isp->shared_free_count);
	len += sysfs_emit_at(buf, len, "sensor0: probed=%d detected=0x%x\n",
			     isp->sensor_probed[0], isp->sensor_detected[0]);
	len += sysfs_emit_at(buf, len, "sensor1: probed=%d detected=0x%x\n",
			     isp->sensor_probed[1], isp->sensor_detected[1]);
	mutex_unlock(&isp->lock);
	return len;
}
static DEVICE_ATTR_RO(status);

static struct attribute *h6isp_attrs[] = {
	&dev_attr_control.attr,
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(h6isp);

static void h6isp_detach_pds(struct h6isp_dev *isp)
{
	if (isp->dl_sens1)
		device_link_del(isp->dl_sens1);
	if (isp->dl_sens0)
		device_link_del(isp->dl_sens0);
	if (isp->dl_isp)
		device_link_del(isp->dl_isp);
	if (!IS_ERR_OR_NULL(isp->pd_sens1))
		dev_pm_domain_detach(isp->pd_sens1, true);
	if (!IS_ERR_OR_NULL(isp->pd_sens0))
		dev_pm_domain_detach(isp->pd_sens0, true);
	if (!IS_ERR_OR_NULL(isp->pd_isp))
		dev_pm_domain_detach(isp->pd_isp, true);
}

static int h6isp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct h6isp_dev *isp;
	struct resource *res;
	int i, ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->dev = dev;
	mutex_init(&isp->lock);
	mutex_init(&isp->cmd_lock);
	mutex_init(&isp->pool_lock);
	init_completion(&isp->cmd_done);
	INIT_LIST_HEAD(&isp->allocs);
	platform_set_drvdata(pdev, isp);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	isp->mmio = devm_ioremap(dev, res->start, resource_size(res));
	if (!isp->mmio)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	if (of_property_read_u32(dev->of_node, "apple,sensor-type", &isp->sensor_type))
		isp->sensor_type = 0x2a;

	isp->pd_isp = dev_pm_domain_attach_by_name(dev, "isp");
	if (IS_ERR(isp->pd_isp))
		return PTR_ERR(isp->pd_isp);
	isp->dl_isp = device_link_add(dev, isp->pd_isp, DL_FLAG_STATELESS);

	isp->pd_sens0 = dev_pm_domain_attach_by_name(dev, "sens0");
	if (IS_ERR(isp->pd_sens0))
		isp->pd_sens0 = NULL;
	else
		isp->dl_sens0 = device_link_add(dev, isp->pd_sens0, DL_FLAG_STATELESS);

	isp->pd_sens1 = dev_pm_domain_attach_by_name(dev, "sens1");
	if (IS_ERR(isp->pd_sens1))
		isp->pd_sens1 = NULL;
	else
		isp->dl_sens1 = device_link_add(dev, isp->pd_sens1, DL_FLAG_STATELESS);

	isp->gpio_avdd = devm_gpiod_get_optional(dev, "cam-avdd", GPIOD_OUT_LOW);
	if (IS_ERR(isp->gpio_avdd)) {
		ret = PTR_ERR(isp->gpio_avdd);
		goto err_pds;
	}
	isp->gpio_s0_shut = devm_gpiod_get_optional(dev, "sensor0-shutdown", GPIOD_OUT_LOW);
	isp->gpio_s0_clk = devm_gpiod_get_optional(dev, "sensor0-extclk", GPIOD_OUT_LOW);
	isp->gpio_s1_shut = devm_gpiod_get_optional(dev, "sensor1-shutdown", GPIOD_OUT_LOW);
	isp->gpio_s1_clk = devm_gpiod_get_optional(dev, "sensor1-extclk", GPIOD_OUT_LOW);
	isp->gpio_torch = devm_gpiod_get_optional(dev, "torch", GPIOD_OUT_LOW);

	isp->num_irqs = min(platform_irq_count(pdev), H6ISP_MAX_IRQS);
	if (isp->num_irqs <= 0) {
		ret = -ENODEV;
		goto err_pds;
	}
	for (i = 0; i < isp->num_irqs; i++) {
		isp->irqs[i] = platform_get_irq(pdev, i);
		if (isp->irqs[i] < 0) {
			ret = isp->irqs[i];
			goto err_pds;
		}
		ret = devm_request_threaded_irq(dev, isp->irqs[i],
						h6isp_irq_hard, h6isp_irq_thread,
						IRQF_SHARED, H6ISP_DRV_NAME, isp);
		if (ret)
			goto err_pds;
	}

	ret = h6isp_register_v4l2(isp);
	if (ret)
		goto err_pds;

	dev_info(dev, "Apple H6ISP probed (%d IRQs, sensor_type=0x%x)\n",
		 isp->num_irqs, isp->sensor_type);
	return 0;

err_pds:
	h6isp_detach_pds(isp);
	return ret;
}

static void h6isp_remove(struct platform_device *pdev)
{
	struct h6isp_dev *isp = platform_get_drvdata(pdev);

	h6isp_unregister_v4l2(isp);
	mutex_lock(&isp->lock);
	h6isp_stop(isp);
	mutex_unlock(&isp->lock);
	h6isp_detach_pds(isp);
}

static const struct of_device_id h6isp_of_match[] = {
	{ .compatible = "apple,t7000-h6isp" },
	{ .compatible = "apple,s5l8960x-h6isp" },
	{ }
};
MODULE_DEVICE_TABLE(of, h6isp_of_match);

static struct platform_driver h6isp_driver = {
	.probe = h6isp_probe,
	.remove = h6isp_remove,
	.driver = {
		.name = H6ISP_DRV_NAME,
		.of_match_table = h6isp_of_match,
		.dev_groups = h6isp_groups,
	},
};
module_platform_driver(h6isp_driver);

MODULE_DESCRIPTION("Apple S5L8960X/T7000 H6ISP camera subsystem driver");
MODULE_LICENSE("GPL");

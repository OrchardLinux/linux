// SPDX-License-Identifier: GPL-2.0
/*
 * Encoders whose firmware is the VCU daemon (vpud) of the MT8167, MT8168 and
 * MT8365-class Android BSPs (see drivers/media/platform/mediatek/vcu).
 *
 * The daemon writes the headers and drives the encoder for every codec it
 * knows, so one interface serves them all: the codec only selects the IPI
 * channel. The messages and the instance structure the daemon keeps in the
 * VCU's shared memory ("vsi") are its binary interface (the BSP's 4.14
 * kernel, venc_ipi_msg.h, built for arm64) and are kept here only.
 *
 * Where the BSP passed kernel pointers through the daemon (to find the
 * instance and the buffers again), this passes small handles, and the
 * buffers reach the daemon as dma-bufs lent through the VCU
 * (mtk_vcu_buf_lend()). While it encodes, the daemon asks for the encoder's
 * power and clocks and waits for its interrupt through the kernel; it
 * reports the encoded buffers in a ring of the instance structure.
 */

#include <linux/dma-buf.h>
#include <linux/idr.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../mtk_vcodec_enc.h"
#include "../mtk_vcodec_enc_drv.h"
#include "../mtk_vcodec_enc_pm.h"
#include "../venc_drv_base.h"
#include "../venc_drv_if.h"
#include "../../common/mtk_vcodec_intr.h"

/* ---- The daemon's interface ---- */

#define VCU_ENC_MAX_BUFS	32	/* VIDEO_MAX_FRAME of the BSP */
#define VCU_ENC_MAX_PLANES	8	/* VIDEO_MAX_PLANES */
#define VCU_ENC_IN_PLANES	3

enum venc_vcu_msg_id {
	AP_IPIMSG_ENC_INIT = 0xC000,
	AP_IPIMSG_ENC_SET_PARAM = 0xC001,
	AP_IPIMSG_ENC_ENCODE = 0xC002,
	AP_IPIMSG_ENC_DEINIT = 0xC003,

	VCU_IPIMSG_ENC_INIT_DONE = 0xD000,
	VCU_IPIMSG_ENC_SET_PARAM_DONE = 0xD001,
	VCU_IPIMSG_ENC_ENCODE_DONE = 0xD002,
	VCU_IPIMSG_ENC_DEINIT_DONE = 0xD003,
	VCU_IPIMSG_ENC_QUERY_CAP_ACK = 0xD004,
	VCU_IPIMSG_ENC_ENCODE_ACK = 0xD005,

	/* The daemon's own requests. */
	VCU_IPIMSG_ENC_POWER_ON = 0xE000,
	VCU_IPIMSG_ENC_POWER_OFF = 0xE001,
	VCU_IPIMSG_ENC_WAIT_ISR = 0xE002,
	VCU_IPIMSG_ENC_PUT_BUFFER = 0xE003,
};

/* venc_vcu_ap_encode.bs_mode */
enum venc_vcu_bs_mode {
	VCU_ENC_BS_MODE_SEQ_HDR = 2,
	VCU_ENC_BS_MODE_FRAME = 3,
};

struct venc_vcu_ap_init {
	u32 msg_id;
	u32 reserved;
	u64 ap_inst_addr;
};

struct venc_vcu_ap_set_param {
	u32 msg_id;
	u32 vcu_inst_addr;
	u32 param_id;		/* enum venc_set_param_type */
	u32 data_item;
	u32 data[8];
};

struct venc_vcu_ap_encode {
	u32 msg_id;
	u32 vcu_inst_addr;
	u32 input_addr[VCU_ENC_IN_PLANES];
	u32 input_size[VCU_ENC_IN_PLANES];
	u32 bs_addr;
	u32 bs_size;
	u32 data_offset[VCU_ENC_IN_PLANES];
	s16 input_fd[VCU_ENC_IN_PLANES];	/* VCU cookies */
	s16 bs_fd;
	u8 fb_num_planes;
	u8 bs_mode;
};

struct venc_vcu_ap_deinit {
	u32 msg_id;
	u32 vcu_inst_addr;
};

/* Every message from the daemon starts like this. */
struct venc_vcu_ack {
	u32 msg_id;
	s32 status;
	u64 ap_inst_addr;
};

struct venc_vcu_init_ack {
	u32 msg_id;
	s32 status;
	u64 ap_inst_addr;
	u32 vcu_inst_addr;
	u32 reserved;
};

struct venc_vcu_wait_isr {
	u32 msg_id;
	s32 status;
	u64 ap_inst_addr;
	u32 irq_status;		/* out */
	u32 timeout;		/* out: 1 if the interrupt did not come */
};

struct venc_vcu_config {
	u32 input_fourcc;	/* enum venc_yuv_fmt */
	u32 bitrate;
	u32 pic_w;
	u32 pic_h;
	u32 buf_w;
	u32 buf_h;
	u32 gop_size;
	u32 intra_period;
	u32 framerate;
	u32 profile;
	u32 level;
	u32 wfd;
	u32 operationrate;
	u32 scenario;
	u32 prependheader;
	u32 bitratemode;
	u32 roi_rc_qp;
	u32 roion;
};

/* The encoded buffers, as the daemon gives them back. */
struct venc_vcu_ring {
	u64 bs_va[VCU_ENC_MAX_BUFS];	/* venc_vcu_info.venc_bs_va */
	u64 fb_va[VCU_ENC_MAX_BUFS];	/* venc_vcu_info.venc_fb_va */
	u32 bs_size[VCU_ENC_MAX_BUFS];
	u32 is_key_frm[VCU_ENC_MAX_BUFS];
	s32 read_idx;
	s32 write_idx;
	s32 count;
	s32 reserved;
};

struct venc_vcu_info {
	u64 bs_dma;
	u64 bs_fd;
	u64 fb_dma[VCU_ENC_MAX_PLANES];
	u64 fb_fd[VCU_ENC_MAX_PLANES];
	u64 venc_bs_va;		/* the bitstream's handle */
	u64 venc_fb_va;		/* the frame's handle */
	u32 fb_num_planes;
	u32 index;
	u64 timestamp;
	u32 roimap;
	u32 reserved;
};

struct venc_vcu_vsi {
	struct venc_vcu_config config;
	u32 sizeimage[VCU_ENC_MAX_PLANES];
	struct venc_vcu_ring list_free;
	struct venc_vcu_info venc;
};

/* ---- Instances ---- */

/* The daemon names instances by these ids (its ap_inst_addr). */
static DEFINE_IDR(venc_vcu_insts);
static DEFINE_MUTEX(venc_vcu_lock);
static bool venc_vcu_registered;

struct venc_vcu_inst {
	struct kref ref;
	u32 id;
	struct mtk_vcodec_enc_ctx *ctx;
	struct platform_device *vcu;
	enum mtk_vcu_ipi_id ipi;

	/* The daemon's instance, after AP_IPIMSG_ENC_INIT. */
	u32 vcu_inst_addr;
	struct venc_vcu_vsi *vsi;

	/* The request in flight. */
	bool waiting;
	s32 status;

	/* The daemon's power requests (it may nest them). */
	unsigned int hw_users;
};

static void venc_vcu_inst_free(struct kref *ref)
{
	kfree(container_of(ref, struct venc_vcu_inst, ref));
}

static struct venc_vcu_inst *venc_vcu_inst_get(u64 id)
{
	struct venc_vcu_inst *inst;

	if (id > INT_MAX)
		return NULL;
	mutex_lock(&venc_vcu_lock);
	inst = idr_find(&venc_vcu_insts, id);
	if (inst)
		kref_get(&inst->ref);
	mutex_unlock(&venc_vcu_lock);
	return inst;
}

static void venc_vcu_inst_put(struct venc_vcu_inst *inst)
{
	kref_put(&inst->ref, venc_vcu_inst_free);
}

/*
 * The encoder on, for the daemon: venc_if_encode() powers it around an
 * encode, but the daemon may also use it while it is configured, and it
 * waits for the interrupt, which is enabled only meanwhile.
 */
static void venc_vcu_hw_get(struct venc_vcu_inst *inst)
{
	struct mtk_vcodec_enc_dev *dev = inst->ctx->dev;
	unsigned long flags;

	if (inst->hw_users++)
		return;
	if (mtk_vcodec_enc_pw_on(&dev->pm))
		mtk_v4l2_venc_err(inst->ctx, "cannot power the encoder");
	mtk_vcodec_enc_clock_on(&dev->pm);
	spin_lock_irqsave(&dev->irqlock, flags);
	dev->curr_ctx = inst->ctx;
	spin_unlock_irqrestore(&dev->irqlock, flags);
	enable_irq(dev->enc_irq);
}

static void venc_vcu_hw_put(struct venc_vcu_inst *inst)
{
	struct mtk_vcodec_enc_dev *dev = inst->ctx->dev;

	if (!inst->hw_users || --inst->hw_users)
		return;
	disable_irq(dev->enc_irq);
	mtk_vcodec_enc_clock_off(&dev->pm);
	mtk_vcodec_enc_pw_off(&dev->pm);
}

/* In the daemon's context, for each message it sends on an encoder channel. */
static int venc_vcu_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct venc_vcu_ack *msg = data;
	struct venc_vcu_inst *inst;
	int ret = 1;

	if (len < sizeof(*msg))
		return 1;
	inst = venc_vcu_inst_get(msg->ap_inst_addr);
	if (!inst) {
		pr_debug("venc-vcu: message %#x for a gone instance\n", msg->msg_id);
		return 1;
	}

	switch (msg->msg_id) {
	case VCU_IPIMSG_ENC_POWER_ON:
		venc_vcu_hw_get(inst);
		break;
	case VCU_IPIMSG_ENC_POWER_OFF:
		venc_vcu_hw_put(inst);
		break;
	case VCU_IPIMSG_ENC_WAIT_ISR:
		if (len >= sizeof(struct venc_vcu_wait_isr)) {
			struct venc_vcu_wait_isr *w = data;

			w->timeout = !!mtk_vcodec_wait_for_done_ctx(inst->ctx,
								    MTK_INST_IRQ_RECEIVED,
								    WAIT_INTR_TIMEOUT_MS, 0);
			w->irq_status = inst->ctx->irq_status;
		}
		break;
	case VCU_IPIMSG_ENC_PUT_BUFFER:
		/* Its secure and GCE modes only. */
		break;
	case VCU_IPIMSG_ENC_INIT_DONE:
	case VCU_IPIMSG_ENC_SET_PARAM_DONE:
	case VCU_IPIMSG_ENC_ENCODE_DONE:
	case VCU_IPIMSG_ENC_ENCODE_ACK:
	case VCU_IPIMSG_ENC_DEINIT_DONE:
		if (!inst->waiting) {
			mtk_v4l2_venc_err(inst->ctx, "late answer %#x", msg->msg_id);
			break;
		}
		inst->status = msg->status;
		if (!msg->status && msg->msg_id == VCU_IPIMSG_ENC_INIT_DONE) {
			struct venc_vcu_init_ack *ack = data;
			void *vsi = NULL;

			if (len >= sizeof(*ack)) {
				vsi = mtk_vcu_mapping_dm_addr(inst->vcu, ack->vcu_inst_addr);
				if (!mtk_vcu_mapping_dm_addr(inst->vcu, ack->vcu_inst_addr +
							     sizeof(*inst->vsi) - 1))
					vsi = NULL;
			}
			inst->vsi = vsi;
			inst->vcu_inst_addr = vsi ? ack->vcu_inst_addr : 0;
			if (!vsi)
				inst->status = -EINVAL;
		}
		inst->waiting = false;
		ret = 0;
		break;
	default:
		mtk_v4l2_venc_err(inst->ctx, "unknown message %#x", msg->msg_id);
		break;
	}

	venc_vcu_inst_put(inst);
	return ret;
}

static int venc_vcu_register_ipis(struct platform_device *vcu)
{
	int id, ret = 0;

	mutex_lock(&venc_vcu_lock);
	if (!venc_vcu_registered) {
		for (id = MTK_VCU_IPI_VENC_COMMON;
		     id <= MTK_VCU_IPI_VENC_H263 && !ret; id++)
			ret = mtk_vcu_ipi_register(vcu, id, venc_vcu_ipi_handler,
						   "venc", NULL);
		venc_vcu_registered = !ret;
	}
	mutex_unlock(&venc_vcu_lock);
	return ret;
}

static int venc_vcu_send(struct venc_vcu_inst *inst, void *msg, unsigned int len)
{
	int ret;

	inst->waiting = true;
	inst->status = 0;
	ret = mtk_vcu_ipi_send(inst->vcu, inst->ipi, msg, len, NULL);
	inst->waiting = false;
	if (ret) {
		mtk_v4l2_venc_err(inst->ctx, "message %#x: %d", *(u32 *)msg, ret);
		return ret == -ETIMEDOUT ? -EIO : ret;
	}
	if (inst->status) {
		mtk_v4l2_venc_err(inst->ctx, "message %#x: status %d",
				  *(u32 *)msg, inst->status);
		return -EINVAL;
	}
	return 0;
}

static enum mtk_vcu_ipi_id venc_vcu_ipi_of(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
		return MTK_VCU_IPI_VENC_H264;
	case V4L2_PIX_FMT_HEVC:
		return MTK_VCU_IPI_VENC_H265;
	case V4L2_PIX_FMT_VP8:
		return MTK_VCU_IPI_VENC_VP8;
	case V4L2_PIX_FMT_MPEG4:
		return MTK_VCU_IPI_VENC_MPEG4;
	case V4L2_PIX_FMT_H263:
		return MTK_VCU_IPI_VENC_H263;
	default:
		return MTK_VCU_IPI_INIT;
	}
}

static int venc_vcu_init(struct mtk_vcodec_enc_ctx *ctx)
{
	u32 fourcc = ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc;
	struct venc_vcu_ap_init msg = { .msg_id = AP_IPIMSG_ENC_INIT };
	enum mtk_vcu_ipi_id ipi = venc_vcu_ipi_of(fourcc);
	struct venc_vcu_inst *inst;
	int id, ret;

	if (ipi == MTK_VCU_IPI_INIT)
		return -EINVAL;
	ret = venc_vcu_register_ipis(ctx->dev->fw_handler->pdev);
	if (ret)
		return ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;
	kref_init(&inst->ref);
	inst->ctx = ctx;
	inst->vcu = ctx->dev->fw_handler->pdev;
	inst->ipi = ipi;

	mutex_lock(&venc_vcu_lock);
	id = idr_alloc(&venc_vcu_insts, inst, 1, 0, GFP_KERNEL);
	mutex_unlock(&venc_vcu_lock);
	if (id < 0) {
		kfree(inst);
		return id;
	}
	inst->id = id;

	msg.ap_inst_addr = inst->id;
	ret = venc_vcu_send(inst, &msg, sizeof(msg));
	if (ret) {
		mutex_lock(&venc_vcu_lock);
		idr_remove(&venc_vcu_insts, inst->id);
		mutex_unlock(&venc_vcu_lock);
		venc_vcu_inst_put(inst);
		return ret;
	}

	ctx->drv_handle = inst;
	mtk_v4l2_venc_dbg(0, ctx, "%p4cc encoder instance %u (daemon %#x)",
			  &fourcc, inst->id, inst->vcu_inst_addr);
	return 0;
}

static int venc_vcu_deinit(void *handle)
{
	struct venc_vcu_inst *inst = handle;
	struct venc_vcu_ap_deinit msg = {
		.msg_id = AP_IPIMSG_ENC_DEINIT,
		.vcu_inst_addr = inst->vcu_inst_addr,
	};
	int ret;

	ret = venc_vcu_send(inst, &msg, sizeof(msg));
	while (inst->hw_users)
		venc_vcu_hw_put(inst);

	mutex_lock(&venc_vcu_lock);
	idr_remove(&venc_vcu_insts, inst->id);
	mutex_unlock(&venc_vcu_lock);
	venc_vcu_inst_put(inst);
	return ret;
}

static int venc_vcu_set_param(void *handle, enum venc_set_param_type type,
			      struct venc_enc_param *in)
{
	struct venc_vcu_inst *inst = handle;
	struct venc_vcu_ap_set_param msg = {
		.msg_id = AP_IPIMSG_ENC_SET_PARAM,
		.vcu_inst_addr = inst->vcu_inst_addr,
		.param_id = type,
	};
	struct venc_vcu_config *cfg = &inst->vsi->config;
	int ret;

	switch (type) {
	case VENC_SET_PARAM_ENC:
		memset(cfg, 0, sizeof(*cfg));
		cfg->input_fourcc = in->input_yuv_fmt;
		cfg->bitrate = in->bitrate;
		cfg->pic_w = in->width;
		cfg->pic_h = in->height;
		cfg->buf_w = in->buf_width;
		cfg->buf_h = in->buf_height;
		cfg->gop_size = in->gop_size;
		cfg->intra_period = in->intra_period;
		cfg->framerate = in->frm_rate;
		if (inst->ipi == MTK_VCU_IPI_VENC_H264) {
			/* The daemon takes the V4L2 values. */
			cfg->profile = in->h264_profile;
			cfg->level = in->h264_level;
		}
		break;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		msg.data_item = 1;
		msg.data[0] = in->bitrate;
		break;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		msg.data_item = 1;
		msg.data[0] = in->frm_rate;
		break;
	case VENC_SET_PARAM_GOP_SIZE:
		msg.data_item = 1;
		msg.data[0] = in->gop_size;
		break;
	case VENC_SET_PARAM_INTRA_PERIOD:
		msg.data_item = 1;
		msg.data[0] = in->intra_period;
		break;
	case VENC_SET_PARAM_FORCE_INTRA:
	case VENC_SET_PARAM_SKIP_FRAME:
	case VENC_SET_PARAM_PREPEND_HEADER:
		break;
	default:
		return -EINVAL;
	}

	ret = venc_vcu_send(inst, &msg, sizeof(msg));
	if (!ret && type == VENC_SET_PARAM_ENC)
		mtk_v4l2_venc_dbg(1, inst->ctx, "daemon frame sizes %u %u %u",
				  inst->vsi->sizeimage[0], inst->vsi->sizeimage[1],
				  inst->vsi->sizeimage[2]);
	return ret;
}

/*
 * The vb2 buffer whose plane 0 is at @dma: the encoder's interface passes
 * addresses, the daemon needs the dma-bufs. The worker holds the buffer.
 */
static struct vb2_buffer *venc_vcu_find_vb(struct vb2_queue *q, dma_addr_t dma)
{
	unsigned int i;

	for (i = 0; i < vb2_get_num_buffers(q); i++) {
		struct vb2_buffer *vb = vb2_get_buffer(q, i);

		if (vb && vb2_dma_contig_plane_dma_addr(vb, 0) == dma)
			return vb;
	}
	return NULL;
}

/* Lends a plane of a vb2 buffer to the daemon for the next message. */
static int venc_vcu_lend(struct venc_vcu_inst *inst, struct vb2_buffer *vb,
			 unsigned int plane, s16 *cookie)
{
	struct dma_buf *dbuf;
	u32 c;
	int ret;

	switch (vb->memory) {
	case VB2_MEMORY_DMABUF:
		dbuf = vb->planes[plane].dbuf;
		get_dma_buf(dbuf);
		break;
	case VB2_MEMORY_MMAP:
		dbuf = vb->vb2_queue->mem_ops->get_dmabuf(vb, vb->planes[plane].mem_priv,
							  O_RDWR);
		if (!dbuf)
			return -ENOMEM;
		break;
	default:
		return -EINVAL;
	}
	ret = mtk_vcu_buf_lend(inst->vcu, MTK_VCU_VENC, dbuf,
			       vb2_dma_contig_plane_dma_addr(vb, plane), &c);
	dma_buf_put(dbuf);
	if (!ret)
		*cookie = c;
	return ret;
}

static int venc_vcu_encode(void *handle, enum venc_start_opt opt,
			   struct venc_frm_buf *frm_buf,
			   struct mtk_vcodec_mem *bs_buf,
			   struct venc_done_result *result)
{
	struct venc_vcu_inst *inst = handle;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	struct venc_vcu_vsi *vsi = inst->vsi;
	struct venc_vcu_ring *ring = &vsi->list_free;
	struct venc_vcu_ap_encode msg = {
		.msg_id = AP_IPIMSG_ENC_ENCODE,
		.vcu_inst_addr = inst->vcu_inst_addr,
	};
	struct vb2_buffer *bs_vb, *fb_vb = NULL;
	u64 bs_handle;
	bool found = false;
	unsigned int i;
	int ret;

	memset(result, 0, sizeof(*result));
	bs_vb = venc_vcu_find_vb(v4l2_m2m_get_dst_vq(ctx->m2m_ctx), bs_buf->dma_addr);
	if (!bs_vb)
		return -EINVAL;
	bs_handle = bs_vb->index + 1;

	msg.bs_addr = bs_buf->dma_addr;
	msg.bs_size = bs_buf->size;
	ret = venc_vcu_lend(inst, bs_vb, 0, &msg.bs_fd);
	if (ret)
		goto out;
	vsi->venc.venc_bs_va = bs_handle;
	vsi->venc.venc_fb_va = 0;
	vsi->venc.roimap = 0;

	switch (opt) {
	case VENC_START_OPT_ENCODE_SEQUENCE_HEADER:
		msg.bs_mode = VCU_ENC_BS_MODE_SEQ_HDR;
		break;
	case VENC_START_OPT_ENCODE_FRAME:
		fb_vb = venc_vcu_find_vb(v4l2_m2m_get_src_vq(ctx->m2m_ctx),
					 frm_buf->fb_addr[0].dma_addr);
		if (!fb_vb || fb_vb->num_planes > VCU_ENC_IN_PLANES) {
			ret = -EINVAL;
			goto out;
		}
		msg.bs_mode = VCU_ENC_BS_MODE_FRAME;
		msg.fb_num_planes = fb_vb->num_planes;
		/*
		 * A plane may start inside its dma-buf (data_offset), as when
		 * both planes of NV12M share one buffer (Android's V4L2 Codec2
		 * encoder): the daemon takes the plane's address and the offset.
		 */
		for (i = 0; i < fb_vb->num_planes && !ret; i++) {
			u32 offset = fb_vb->planes[i].data_offset;

			if (offset >= frm_buf->fb_addr[i].size) {
				ret = -EINVAL;
				break;
			}
			msg.input_addr[i] = frm_buf->fb_addr[i].dma_addr + offset;
			msg.input_size[i] = frm_buf->fb_addr[i].size - offset;
			msg.data_offset[i] = offset;
			ret = venc_vcu_lend(inst, fb_vb, i, &msg.input_fd[i]);
		}
		if (ret)
			goto out;
		vsi->venc.venc_fb_va = fb_vb->index + 1;
		vsi->venc.timestamp = fb_vb->timestamp;
		break;
	default:
		ret = -EINVAL;
		goto out;
	}

	venc_vcu_hw_get(inst);
	ret = venc_vcu_send(inst, &msg, sizeof(msg));
	venc_vcu_hw_put(inst);
	if (ret)
		goto out;

	/* The daemon has finished with what it gives back here. */
	while (READ_ONCE(ring->count) > 0) {
		s32 r = READ_ONCE(ring->read_idx);

		if (r < 0 || r >= VCU_ENC_MAX_BUFS)
			break;
		if (ring->bs_va[r] == bs_handle) {
			result->bs_size = ring->bs_size[r];
			result->is_key_frm = !!ring->is_key_frm[r];
			found = true;
		} else {
			mtk_v4l2_venc_err(ctx, "unexpected buffer %llu/%llu back",
					  ring->bs_va[r], ring->fb_va[r]);
		}
		ring->read_idx = (r + 1) % VCU_ENC_MAX_BUFS;
		ring->count--;
	}
	if (!found) {
		mtk_v4l2_venc_err(ctx, "the daemon kept the bitstream (mode %u)",
				  msg.bs_mode);
		ret = -EINVAL;
	}
	mtk_v4l2_venc_dbg(2, ctx, "mode %u: %u bytes%s", msg.bs_mode,
			  result->bs_size, result->is_key_frm ? ", key frame" : "");
out:
	mtk_vcu_buf_return_all(inst->vcu, MTK_VCU_VENC);
	return ret;
}

const struct venc_common_if venc_vcu_if = {
	.init = venc_vcu_init,
	.encode = venc_vcu_encode,
	.set_param = venc_vcu_set_param,
	.deinit = venc_vcu_deinit,
};

MODULE_IMPORT_NS("DMA_BUF");

// SPDX-License-Identifier: GPL-2.0
/*
 * Decoders whose firmware is the VCU daemon (vpud) of the MT8167, MT8168 and
 * MT8365-class Android BSPs (see drivers/media/platform/mediatek/vcu).
 *
 * The daemon parses the bitstream and drives the decoder for every codec it
 * knows, so one interface serves them all: the codec only selects the IPI
 * channel. The messages and the instance structure the daemon keeps in the
 * VCU's shared memory ("vsi") are its binary interface (the BSP's 4.14
 * kernel, vdec_ipi_msg.h, built for arm64) and are kept here only.
 *
 * Where the BSP passed kernel pointers through the daemon (to find the
 * instance and the buffers again in its answers), this passes small
 * handles, and the buffers reach the daemon as dma-bufs lent through the
 * VCU (mtk_vcu_buf_lend()).
 *
 * The daemon writes a two-plane frame (MM21) as if the chroma followed the
 * luma in one buffer, at the luma's address plus the luma size it reports
 * (pic.fb_sz[0]), whatever chroma address it is given. V4L2 gives each
 * plane its own buffer, so each frame is mapped for the decoder once more,
 * the luma pages followed by the chroma pages at one contiguous device
 * address (struct vdec_vcu_frame). Where the luma size is not a multiple of
 * the page size, the first bytes of the chroma land past the luma in its
 * last page: they are moved into place before the frame is displayed.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/idr.h>
#include <linux/iosys-map.h>
#include <linux/kref.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../mtk_vcodec_dec.h"
#include "../mtk_vcodec_dec_drv.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_drv_if.h"

/* ---- The daemon's interface ---- */

#define VCU_DEC_MAX_FB		32	/* VIDEO_MAX_FRAME of the BSP */
#define VCU_DEC_MAX_BS		32
#define VCU_DEC_MAX_PLANES	8	/* VIDEO_MAX_PLANES */
#define VCU_DEC_MAX_CODECS	128
#define VCU_DEC_NO_FB		0xff

enum vdec_vcu_msg_id {
	AP_IPIMSG_DEC_INIT = 0xA000,
	AP_IPIMSG_DEC_START = 0xA001,
	AP_IPIMSG_DEC_END = 0xA002,
	AP_IPIMSG_DEC_DEINIT = 0xA003,
	AP_IPIMSG_DEC_RESET = 0xA004,
	AP_IPIMSG_DEC_SET_PARAM = 0xA005,
	AP_IPIMSG_DEC_QUERY_CAP = 0xA006,

	VCU_IPIMSG_DEC_INIT_ACK = 0xB000,
	VCU_IPIMSG_DEC_START_ACK = 0xB001,
	VCU_IPIMSG_DEC_END_ACK = 0xB002,
	VCU_IPIMSG_DEC_DEINIT_ACK = 0xB003,
	VCU_IPIMSG_DEC_RESET_ACK = 0xB004,
	VCU_IPIMSG_DEC_SET_PARAM_ACK = 0xB005,
	VCU_IPIMSG_DEC_QUERY_CAP_ACK = 0xB006,

	/* The daemon's own requests. */
	VCU_IPIMSG_DEC_WAITISR = 0xC000,
	VCU_IPIMSG_DEC_GET_FRAME_BUFFER = 0xC001,
	VCU_IPIMSG_DEC_CLOCK_ON = 0xC002,
	VCU_IPIMSG_DEC_CLOCK_OFF = 0xC003,
};

/* vdec_vsi.dec.vdec_changed_info */
#define VCU_DEC_RES_CHANGE		BIT(0)
#define VCU_DEC_REALLOC_MV_BUF		BIT(1)
#define VCU_DEC_HW_NOT_SUPPORT		BIT(2)
#define VCU_DEC_NEED_SEQ_HEADER		BIT(3)
#define VCU_DEC_NEED_MORE_OUTPUT_BUF	BIT(4)
#define VCU_DEC_CROP_CHANGED		BIT(5)

/* The BSP's enum vdec_get_param_type and enum vdec_set_param_type. */
#define VCU_DEC_CAP_SUPPORTED_FORMATS	8
#define VCU_DEC_CAP_FRAME_SIZES		9
#define VCU_DEC_SET_FRAME_SIZE		1

struct vdec_vcu_ap_cmd {
	u32 msg_id;
	u32 vcu_inst_addr;
};

struct vdec_vcu_ap_init {
	u32 msg_id;
	u32 svp_mode;
	u64 ap_inst_addr;
};

struct vdec_vcu_ap_dec_start {
	u32 msg_id;
	u32 vcu_inst_addr;
	u32 data[3];		/* bytes used, buffer length, v4l2 buffer flags */
	u32 reserved;
};

struct vdec_vcu_ap_set_param {
	u32 msg_id;
	u32 vcu_inst_addr;
	u32 id;
	u32 data[8];
};

struct vdec_vcu_ap_query_cap {
	u32 msg_id;
	u32 id;
	u64 ap_inst_addr;
	u64 ap_data_addr;
};

/* Every message from the daemon starts like this. */
struct vdec_vcu_ack {
	u32 msg_id;
	s32 status;
	u64 ap_inst_addr;
};

struct vdec_vcu_init_ack {
	u32 msg_id;
	s32 status;
	u64 ap_inst_addr;
	u32 vcu_inst_addr;
};

struct vdec_vcu_query_cap_ack {
	u32 msg_id;
	s32 status;
	u64 ap_inst_addr;
	u32 id;
	u64 ap_data_addr;
	u32 vcu_data_addr;
};

struct vdec_vcu_fmt {
	u32 fourcc;
	u32 type;		/* enum mtk_fmt_type */
	u32 num_planes;
};

struct vdec_vcu_framesizes {
	u32 fourcc;
	u32 profile;
	u32 level;
	struct v4l2_frmsize_stepwise stepwise;
};

struct vdec_vcu_ring_fb {
	u64 vdec_fb_va;		/* our handle */
	u64 y_fb_dma;
	u64 c_fb_dma;
	s32 poc;
	u32 reserved;
};

struct vdec_vcu_ring_bs_list {
	u64 vdec_bs_va_list[VCU_DEC_MAX_BS];
	s32 read_idx;
	s32 write_idx;
	s32 count;
	s32 reserved;
};

struct vdec_vcu_ring_fb_list {
	struct vdec_vcu_ring_fb fb_list[VCU_DEC_MAX_FB];
	s32 read_idx;
	s32 write_idx;
	s32 count;
	s32 reserved;
};

struct vdec_vcu_dec_info {
	u32 dpb_sz;
	u32 vdec_changed_info;
	u64 bs_dma;
	u64 bs_fd;		/* a VCU buffer cookie */
	u64 fb_dma[VCU_DEC_MAX_PLANES];
	u64 fb_fd[VCU_DEC_MAX_PLANES];	/* VCU buffer cookies */
	u64 vdec_bs_va;		/* our handle */
	u64 vdec_fb_va;		/* our handle */
	u32 fb_num_planes;
	u32 index;
	u32 wait_key_frame;
	u32 error_map;
	u32 timestamp;
	u32 queued_frame_buf_count;
};

struct vdec_vcu_pic_info {
	u32 pic_w;
	u32 pic_h;
	u32 buf_w;
	u32 buf_h;
	u32 fb_sz[VCU_DEC_MAX_PLANES];
	u32 bitdepth;
	u32 layout_mode;
	u32 fourcc;
};

struct vdec_vcu_color_desc {
	u32 full_range;
	u32 color_primaries;
	u32 transform_character;
	u32 matrix_coeffs;
	u32 display_primaries_x[3];
	u32 display_primaries_y[3];
	u32 white_point_x;
	u32 white_point_y;
	u32 max_display_mastering_luminance;
	u32 min_display_mastering_luminance;
	u32 max_content_light_level;
	u32 max_pic_light_level;
	u32 is_hdr;
};

struct vdec_vcu_vsi {
	struct vdec_vcu_ring_bs_list list_free_bs;
	struct vdec_vcu_ring_fb_list list_free;
	struct vdec_vcu_ring_fb_list list_disp;
	struct vdec_vcu_dec_info dec;
	struct vdec_vcu_pic_info pic;
	struct vdec_vcu_color_desc color_desc;
	struct v4l2_rect crop;
	struct vdec_vcu_fmt video_formats[VCU_DEC_MAX_CODECS];
	struct vdec_vcu_framesizes vdec_framesizes[VCU_DEC_MAX_CODECS];
	u32 aspect_ratio;
	u32 fix_buffers;
	u32 fix_buffers_svp;
	u32 interlacing;
	u32 codec_type;
	u8 crc_path[256];
	u8 golden_path[256];
};

/* ---- Instances ---- */

/* The daemon names instances by these ids (its ap_inst_addr). */
static DEFINE_IDR(vdec_vcu_insts);
static DEFINE_MUTEX(vdec_vcu_lock);
static bool vdec_vcu_registered;

/* A two-plane frame buffer, mapped contiguously for the decoder. */
struct vdec_vcu_frame {
	void *key[2];			/* the vb2 planes' mem_priv */
	struct dma_buf *dbuf[2];
	struct dma_buf_attachment *att[2];
	struct sg_table *plane_sgt[2];
	struct sg_table sgt;
	dma_addr_t iova;
	size_t luma_span;		/* bytes of the luma buffer mapped */
	size_t luma_size;		/* pic.fb_sz[0] when mapped */
	bool mapped;
};

struct vdec_vcu_inst {
	struct kref ref;
	u32 id;
	struct mtk_vcodec_dec_ctx *ctx;
	struct platform_device *vcu;
	enum mtk_vcu_ipi_id ipi;

	/* The daemon's instance, after AP_IPIMSG_DEC_INIT. */
	u32 vcu_inst_addr;
	struct vdec_vcu_vsi *vsi;

	/* The request in flight. */
	bool waiting;
	s32 status;
	void *query_out;
	size_t query_size;

	/* Frame buffers by handle (vb2 index + 1). */
	struct vdec_fb *fb[VB2_MAX_FRAME];
	struct vdec_vcu_frame frame[VB2_MAX_FRAME];
};

static void vdec_vcu_inst_free(struct kref *ref)
{
	kfree(container_of(ref, struct vdec_vcu_inst, ref));
}

static struct vdec_vcu_inst *vdec_vcu_inst_get(u64 id)
{
	struct vdec_vcu_inst *inst;

	if (id > INT_MAX)
		return NULL;
	mutex_lock(&vdec_vcu_lock);
	inst = idr_find(&vdec_vcu_insts, id);
	if (inst)
		kref_get(&inst->ref);
	mutex_unlock(&vdec_vcu_lock);
	return inst;
}

static void vdec_vcu_inst_put(struct vdec_vcu_inst *inst)
{
	kref_put(&inst->ref, vdec_vcu_inst_free);
}

/* A daemon address that must hold @size bytes of the shared memory. */
static void *vdec_vcu_map(struct vdec_vcu_inst *inst, u32 addr, size_t size)
{
	void *start = mtk_vcu_mapping_dm_addr(inst->vcu, addr);

	if (!start || !mtk_vcu_mapping_dm_addr(inst->vcu, addr + size - 1))
		return NULL;
	return start;
}

/* In the daemon's context, for each message it sends on a decoder channel. */
static int vdec_vcu_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct vdec_vcu_ack *msg = data;
	struct vdec_vcu_inst *inst;
	int ret = 1;

	if (len < sizeof(*msg))
		return 1;
	inst = vdec_vcu_inst_get(msg->ap_inst_addr);
	if (!inst) {
		pr_debug("vdec-vcu: message %#x for a gone instance\n", msg->msg_id);
		return 1;
	}

	switch (msg->msg_id) {
	case VCU_IPIMSG_DEC_WAITISR:
		mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
					     WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE);
		break;
	case VCU_IPIMSG_DEC_CLOCK_ON:
	case VCU_IPIMSG_DEC_CLOCK_OFF:
		/* vdec_drv_if.c powers the decoder around every request. */
	case VCU_IPIMSG_DEC_GET_FRAME_BUFFER:
		break;
	case VCU_IPIMSG_DEC_INIT_ACK:
	case VCU_IPIMSG_DEC_START_ACK:
	case VCU_IPIMSG_DEC_END_ACK:
	case VCU_IPIMSG_DEC_DEINIT_ACK:
	case VCU_IPIMSG_DEC_RESET_ACK:
	case VCU_IPIMSG_DEC_SET_PARAM_ACK:
	case VCU_IPIMSG_DEC_QUERY_CAP_ACK:
		if (!inst->waiting) {
			mtk_v4l2_vdec_err(inst->ctx, "late answer %#x", msg->msg_id);
			break;
		}
		inst->status = msg->status;
		if (msg->status)
			goto answered;

		if (msg->msg_id == VCU_IPIMSG_DEC_INIT_ACK &&
		    len >= sizeof(struct vdec_vcu_init_ack)) {
			struct vdec_vcu_init_ack *ack = data;

			inst->vsi = vdec_vcu_map(inst, ack->vcu_inst_addr,
						 sizeof(*inst->vsi));
			inst->vcu_inst_addr = ack->vcu_inst_addr;
			if (!inst->vsi)
				inst->status = -EINVAL;
		} else if (msg->msg_id == VCU_IPIMSG_DEC_QUERY_CAP_ACK &&
			   len >= sizeof(struct vdec_vcu_query_cap_ack)) {
			struct vdec_vcu_query_cap_ack *ack = data;
			void *src = vdec_vcu_map(inst, ack->vcu_data_addr,
						 inst->query_size);

			if (src && inst->query_out)
				memcpy(inst->query_out, src, inst->query_size);
			else
				inst->status = -EINVAL;
		}
answered:
		inst->waiting = false;
		ret = 0;
		break;
	default:
		mtk_v4l2_vdec_err(inst->ctx, "unknown message %#x", msg->msg_id);
		break;
	}

	vdec_vcu_inst_put(inst);
	return ret;
}

static int vdec_vcu_register_ipis(struct platform_device *vcu)
{
	int id, ret = 0;

	mutex_lock(&vdec_vcu_lock);
	if (!vdec_vcu_registered) {
		for (id = MTK_VCU_IPI_VDEC_COMMON;
		     id <= MTK_VCU_IPI_VDEC_RV40 && !ret; id++)
			ret = mtk_vcu_ipi_register(vcu, id, vdec_vcu_ipi_handler,
						   "vdec", NULL);
		vdec_vcu_registered = !ret;
	}
	mutex_unlock(&vdec_vcu_lock);
	return ret;
}

static struct vdec_vcu_inst *vdec_vcu_inst_new(struct mtk_vcodec_dec_ctx *ctx,
					       enum mtk_vcu_ipi_id ipi)
{
	struct vdec_vcu_inst *inst;
	int id, ret;

	ret = vdec_vcu_register_ipis(ctx->dev->fw_handler->pdev);
	if (ret)
		return ERR_PTR(ret);

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return ERR_PTR(-ENOMEM);
	kref_init(&inst->ref);
	inst->ctx = ctx;
	inst->vcu = ctx->dev->fw_handler->pdev;
	inst->ipi = ipi;

	mutex_lock(&vdec_vcu_lock);
	id = idr_alloc(&vdec_vcu_insts, inst, 1, 0, GFP_KERNEL);
	mutex_unlock(&vdec_vcu_lock);
	if (id < 0) {
		kfree(inst);
		return ERR_PTR(id);
	}
	inst->id = id;
	return inst;
}

static void vdec_vcu_inst_del(struct vdec_vcu_inst *inst)
{
	mutex_lock(&vdec_vcu_lock);
	idr_remove(&vdec_vcu_insts, inst->id);
	mutex_unlock(&vdec_vcu_lock);
	vdec_vcu_inst_put(inst);
}

static int vdec_vcu_send(struct vdec_vcu_inst *inst, void *msg, unsigned int len)
{
	int ret;

	inst->waiting = true;
	inst->status = 0;
	ret = mtk_vcu_ipi_send(inst->vcu, inst->ipi, msg, len, NULL);
	inst->waiting = false;
	if (ret) {
		mtk_v4l2_vdec_err(inst->ctx, "message %#x: %d", *(u32 *)msg, ret);
		return ret == -ETIMEDOUT ? -EIO : ret;
	}
	if (inst->status) {
		mtk_v4l2_vdec_dbg(1, inst->ctx, "message %#x: status %d",
				  *(u32 *)msg, inst->status);
		return -EINVAL;
	}
	return 0;
}

static int vdec_vcu_send_cmd(struct vdec_vcu_inst *inst, u32 msg_id)
{
	struct vdec_vcu_ap_cmd msg = {
		.msg_id = msg_id,
		.vcu_inst_addr = inst->vcu_inst_addr,
	};

	return vdec_vcu_send(inst, &msg, sizeof(msg));
}

static int vdec_vcu_set_param(struct vdec_vcu_inst *inst, u32 id,
			      const u32 *data, unsigned int n)
{
	struct vdec_vcu_ap_set_param msg = {
		.msg_id = AP_IPIMSG_DEC_SET_PARAM,
		.vcu_inst_addr = inst->vcu_inst_addr,
		.id = id,
	};

	memcpy(msg.data, data, n * sizeof(*data));
	return vdec_vcu_send(inst, &msg, sizeof(msg));
}

/* ---- Codec capabilities ---- */

static enum mtk_vcu_ipi_id vdec_vcu_ipi_of(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
		return MTK_VCU_IPI_VDEC_H264;
	case V4L2_PIX_FMT_HEVC:
		return MTK_VCU_IPI_VDEC_H265;
	case V4L2_PIX_FMT_VP8:
		return MTK_VCU_IPI_VDEC_VP8;
	case V4L2_PIX_FMT_VP9:
		return MTK_VCU_IPI_VDEC_VP9;
	case V4L2_PIX_FMT_MPEG4:
		return MTK_VCU_IPI_VDEC_MPEG4;
	case V4L2_PIX_FMT_H263:
		return MTK_VCU_IPI_VDEC_H263;
	case V4L2_PIX_FMT_XVID:
		return MTK_VCU_IPI_VDEC_XVID;
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
		return MTK_VCU_IPI_VDEC_MPEG12;
	default:
		return MTK_VCU_IPI_INIT;
	}
}

/* The daemon's names for coded formats that V4L2 names otherwise. */
#define VCU_FOURCC_H265		v4l2_fourcc('H', '2', '6', '5')

static u32 vdec_vcu_v4l2_fourcc(u32 fourcc)
{
	return fourcc == VCU_FOURCC_H265 ? V4L2_PIX_FMT_HEVC : fourcc;
}

/*
 * The frame formats of the daemon that V4L2 defines: MM21, two planes. It
 * lists more of the BSP (M21S, MT21, NV12 and others), but it lays out the
 * frames itself by the number of planes the kernel gives it
 * (vsi.dec.fb_num_planes): two planes are MM21, one is M21S.
 */
static bool vdec_vcu_v4l2_frame_fmt(const struct vdec_vcu_fmt *f)
{
	return f->fourcc == V4L2_PIX_FMT_MM21 && f->num_planes == 2;
}

static int vdec_vcu_query(struct mtk_vcodec_dec_ctx *ctx, u32 id, void *out,
			  size_t size)
{
	struct vdec_vcu_ap_query_cap msg = {
		.msg_id = AP_IPIMSG_DEC_QUERY_CAP,
		.id = id,
	};
	struct vdec_vcu_inst *inst;
	int ret;

	inst = vdec_vcu_inst_new(ctx, MTK_VCU_IPI_VDEC_COMMON);
	if (IS_ERR(inst))
		return PTR_ERR(inst);
	inst->query_out = out;
	inst->query_size = size;
	msg.ap_inst_addr = inst->id;
	ret = vdec_vcu_send(inst, &msg, sizeof(msg));
	vdec_vcu_inst_del(inst);
	return ret;
}

/*
 * Fills @fmts (room for @max) with the coded formats the daemon decodes and
 * the frame formats it writes, the coded ones first: the daemon is the only
 * one to know them.
 */
int vdec_vcu_query_formats(struct mtk_vcodec_dec_ctx *ctx,
			   struct mtk_video_fmt *fmts, unsigned int max)
{
	struct vdec_vcu_fmt *vfmt;
	struct vdec_vcu_framesizes *vfs;
	unsigned int i, j, n = 0, pass;
	int ret;

	vfmt = kcalloc(VCU_DEC_MAX_CODECS, sizeof(*vfmt), GFP_KERNEL);
	vfs = kcalloc(VCU_DEC_MAX_CODECS, sizeof(*vfs), GFP_KERNEL);
	if (!vfmt || !vfs) {
		ret = -ENOMEM;
		goto out;
	}
	ret = vdec_vcu_query(ctx, VCU_DEC_CAP_SUPPORTED_FORMATS, vfmt,
			     VCU_DEC_MAX_CODECS * sizeof(*vfmt));
	if (!ret)
		ret = vdec_vcu_query(ctx, VCU_DEC_CAP_FRAME_SIZES, vfs,
				     VCU_DEC_MAX_CODECS * sizeof(*vfs));
	if (ret)
		goto out;

	for (i = 0; i < VCU_DEC_MAX_CODECS; i++) {
		if (vfmt[i].fourcc)
			mtk_v4l2_vdec_dbg(0, ctx, "daemon format %p4cc type %u planes %u",
					  &vfmt[i].fourcc, vfmt[i].type,
					  vfmt[i].num_planes);
		if (vfs[i].fourcc)
			mtk_v4l2_vdec_dbg(0, ctx, "daemon size %p4cc %ux%u..%ux%u",
					  &vfs[i].fourcc,
					  vfs[i].stepwise.min_width,
					  vfs[i].stepwise.min_height,
					  vfs[i].stepwise.max_width,
					  vfs[i].stepwise.max_height);
	}

	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < VCU_DEC_MAX_CODECS && n < max; i++) {
			struct mtk_video_fmt *f = &fmts[n];

			if (!vfmt[i].fourcc)
				continue;
			if (pass == 0 && (vfmt[i].type != MTK_FMT_DEC ||
					  vdec_vcu_ipi_of(vdec_vcu_v4l2_fourcc(vfmt[i].fourcc)) ==
					  MTK_VCU_IPI_INIT))
				continue;
			if (pass == 1 && (vfmt[i].type != MTK_FMT_FRAME ||
					  !vdec_vcu_v4l2_frame_fmt(&vfmt[i])))
				continue;

			memset(f, 0, sizeof(*f));
			f->fourcc = pass == 0 ? vdec_vcu_v4l2_fourcc(vfmt[i].fourcc) :
					   vfmt[i].fourcc;
			f->type = vfmt[i].type;
			f->num_planes = pass == 0 ? 1 : vfmt[i].num_planes;
			if (pass == 1) {
				n++;
				continue;
			}
			f->flags = V4L2_FMT_FLAG_DYN_RESOLUTION;
			f->frmsize = (struct v4l2_frmsize_stepwise){
				MTK_VDEC_MIN_W, MTK_VDEC_MAX_W, 16,
				MTK_VDEC_MIN_H, MTK_VDEC_MAX_H, 16 };
			for (j = 0; j < VCU_DEC_MAX_CODECS; j++) {
				if (vfs[j].fourcc != vfmt[i].fourcc ||
				    !vfs[j].stepwise.max_width)
					continue;
				f->frmsize = vfs[j].stepwise;
				break;
			}
			n++;
		}
	}
	ret = n;
out:
	kfree(vfs);
	kfree(vfmt);
	return ret;
}

/* ---- Decoding ---- */

static int vdec_vcu_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct mtk_q_data *src = &ctx->q_data[MTK_Q_DATA_SRC];
	struct vdec_vcu_ap_init msg = { .msg_id = AP_IPIMSG_DEC_INIT };
	enum mtk_vcu_ipi_id ipi = vdec_vcu_ipi_of(src->fmt->fourcc);
	struct vdec_vcu_inst *inst;
	u32 size[2];
	int ret;

	if (ipi == MTK_VCU_IPI_INIT)
		return -EINVAL;
	inst = vdec_vcu_inst_new(ctx, ipi);
	if (IS_ERR(inst))
		return PTR_ERR(inst);

	msg.ap_inst_addr = inst->id;
	ret = vdec_vcu_send(inst, &msg, sizeof(msg));
	if (ret)
		goto err;

	size[0] = src->coded_width;
	size[1] = src->coded_height;
	ret = vdec_vcu_set_param(inst, VCU_DEC_SET_FRAME_SIZE, size, 2);
	if (ret)
		goto err_deinit;

	ctx->drv_handle = inst;
	mtk_v4l2_vdec_dbg(0, ctx, "%p4cc decoder instance %u (daemon %#x)",
			  &src->fmt->fourcc, inst->id, inst->vcu_inst_addr);
	return 0;

err_deinit:
	vdec_vcu_send_cmd(inst, AP_IPIMSG_DEC_DEINIT);
err:
	vdec_vcu_inst_del(inst);
	return ret;
}

static void vdec_vcu_frame_unmap(struct vdec_vcu_inst *inst,
				 struct vdec_vcu_frame *f);

static void vdec_vcu_deinit(void *h_vdec)
{
	struct vdec_vcu_inst *inst = h_vdec;
	unsigned int i;

	vdec_vcu_send_cmd(inst, AP_IPIMSG_DEC_DEINIT);
	for (i = 0; i < VB2_MAX_FRAME; i++)
		vdec_vcu_frame_unmap(inst, &inst->frame[i]);
	vdec_vcu_inst_del(inst);
}

/* A new reference to the dma-buf behind a plane of a vb2 buffer. */
static struct dma_buf *vdec_vcu_plane_dmabuf(struct vb2_buffer *vb,
					     unsigned int plane)
{
	struct dma_buf *dbuf;

	switch (vb->memory) {
	case VB2_MEMORY_DMABUF:
		dbuf = vb->planes[plane].dbuf;
		get_dma_buf(dbuf);
		return dbuf;
	case VB2_MEMORY_MMAP:
		dbuf = vb->vb2_queue->mem_ops->get_dmabuf(vb, vb->planes[plane].mem_priv,
							  O_RDWR);
		return dbuf ?: ERR_PTR(-ENOMEM);
	default:
		return ERR_PTR(-EINVAL);
	}
}

static int vdec_vcu_lend(struct vdec_vcu_inst *inst, struct vb2_buffer *vb,
			 unsigned int plane, u64 *cookie)
{
	struct dma_buf *dbuf = vdec_vcu_plane_dmabuf(vb, plane);
	u32 c;
	int ret;

	if (IS_ERR(dbuf))
		return PTR_ERR(dbuf);
	ret = mtk_vcu_buf_lend(inst->vcu, MTK_VCU_VDEC, dbuf,
			       vb2_dma_contig_plane_dma_addr(vb, plane), &c);
	dma_buf_put(dbuf);
	if (!ret)
		*cookie = c;
	return ret;
}

/* ---- Two-plane frames, contiguous for the daemon ---- */

static struct device *vdec_vcu_dev(struct vdec_vcu_inst *inst)
{
	return &inst->ctx->dev->plat_dev->dev;
}

static void vdec_vcu_frame_unmap(struct vdec_vcu_inst *inst,
				 struct vdec_vcu_frame *f)
{
	unsigned int p;

	if (f->mapped) {
		dma_unmap_sgtable(vdec_vcu_dev(inst), &f->sgt, DMA_BIDIRECTIONAL,
				  DMA_ATTR_SKIP_CPU_SYNC);
		f->mapped = false;
	}
	sg_free_table(&f->sgt);
	for (p = 0; p < 2; p++) {
		if (f->plane_sgt[p])
			dma_buf_unmap_attachment_unlocked(f->att[p], f->plane_sgt[p],
							  DMA_BIDIRECTIONAL);
		if (f->att[p])
			dma_buf_detach(f->dbuf[p], f->att[p]);
		if (f->dbuf[p])
			dma_buf_put(f->dbuf[p]);
	}
	memset(f, 0, sizeof(*f));
}

/*
 * Maps the planes of vb, luma then chroma, at one device address, unless
 * they are mapped so already.
 */
static int vdec_vcu_frame_map(struct vdec_vcu_inst *inst, struct vb2_buffer *vb,
			      size_t luma_size)
{
	struct device *dev = vdec_vcu_dev(inst);
	struct vdec_vcu_frame *f = &inst->frame[vb->index];
	struct scatterlist *s, *d;
	unsigned int p, i, n = 0;
	dma_addr_t next;
	int ret;

	if (f->mapped && f->key[0] == vb->planes[0].mem_priv &&
	    f->key[1] == vb->planes[1].mem_priv && f->luma_size == luma_size)
		return 0;
	vdec_vcu_frame_unmap(inst, f);

	for (p = 0; p < 2; p++) {
		f->key[p] = vb->planes[p].mem_priv;
		f->dbuf[p] = vdec_vcu_plane_dmabuf(vb, p);
		if (IS_ERR(f->dbuf[p])) {
			ret = PTR_ERR(f->dbuf[p]);
			f->dbuf[p] = NULL;
			goto err;
		}
		f->att[p] = dma_buf_attach(f->dbuf[p], dev);
		if (IS_ERR(f->att[p])) {
			ret = PTR_ERR(f->att[p]);
			f->att[p] = NULL;
			goto err;
		}
		f->plane_sgt[p] = dma_buf_map_attachment_unlocked(f->att[p],
								  DMA_BIDIRECTIONAL);
		if (IS_ERR(f->plane_sgt[p])) {
			ret = PTR_ERR(f->plane_sgt[p]);
			f->plane_sgt[p] = NULL;
			goto err;
		}
		n += f->plane_sgt[p]->orig_nents;
	}

	ret = sg_alloc_table(&f->sgt, n, GFP_KERNEL);
	if (ret)
		goto err;
	d = f->sgt.sgl;
	for (p = 0; p < 2; p++) {
		for_each_sgtable_sg(f->plane_sgt[p], s, i) {
			/* Whole pages, or the planes would not abut. */
			if (s->offset || !PAGE_ALIGNED(s->length)) {
				ret = -EINVAL;
				goto err;
			}
			sg_set_page(d, sg_page(s), s->length, 0);
			if (!p)
				f->luma_span += s->length;
			d = sg_next(d);
		}
	}
	if (f->luma_span < luma_size) {
		ret = -EINVAL;
		goto err;
	}

	ret = dma_map_sgtable(dev, &f->sgt, DMA_BIDIRECTIONAL,
			      DMA_ATTR_SKIP_CPU_SYNC);
	if (ret)
		goto err;
	f->mapped = true;
	f->iova = sg_dma_address(f->sgt.sgl);
	next = f->iova;
	for_each_sgtable_dma_sg(&f->sgt, s, i) {
		if (sg_dma_address(s) != next) {
			ret = -EINVAL;
			goto err;
		}
		next += sg_dma_len(s);
	}
	f->luma_size = luma_size;
	return 0;

err:
	mtk_v4l2_vdec_err(inst->ctx, "cannot map frame %u contiguously (%d)",
			  vb->index, ret);
	vdec_vcu_frame_unmap(inst, f);
	return ret;
}

/*
 * The chroma the decoder wrote past the luma, in the luma buffer's last
 * page, goes to the start of the chroma buffer, after the rest.
 */
static void vdec_vcu_frame_fixup(struct vdec_vcu_inst *inst,
				 struct vdec_vcu_frame *f, size_t chroma_size)
{
	size_t gap = f->luma_span - f->luma_size;
	struct iosys_map y, c;

	if (!f->mapped || !gap)
		return;
	if (dma_buf_vmap_unlocked(f->dbuf[0], &y))
		goto err;
	if (dma_buf_vmap_unlocked(f->dbuf[1], &c)) {
		dma_buf_vunmap_unlocked(f->dbuf[0], &y);
		goto err;
	}
	dma_buf_begin_cpu_access(f->dbuf[0], DMA_FROM_DEVICE);
	dma_buf_begin_cpu_access(f->dbuf[1], DMA_BIDIRECTIONAL);
	if (gap < chroma_size) {
		memmove(c.vaddr + gap, c.vaddr, chroma_size - gap);
		memcpy(c.vaddr, y.vaddr + f->luma_size, gap);
	} else {
		memcpy(c.vaddr, y.vaddr + f->luma_size, chroma_size);
	}
	dma_buf_end_cpu_access(f->dbuf[1], DMA_BIDIRECTIONAL);
	dma_buf_end_cpu_access(f->dbuf[0], DMA_FROM_DEVICE);
	dma_buf_vunmap_unlocked(f->dbuf[1], &c);
	dma_buf_vunmap_unlocked(f->dbuf[0], &y);
	return;
err:
	mtk_v4l2_vdec_err(inst->ctx, "cannot move the chroma into place");
}

static void vdec_vcu_put_fb_to_free(struct vdec_vcu_inst *inst,
				    struct vdec_fb *fb, u32 handle)
{
	struct vdec_vcu_ring_fb_list *list = &inst->vsi->list_free;
	s32 w = READ_ONCE(list->write_idx);

	if (list->count >= VCU_DEC_MAX_FB || w < 0 || w >= VCU_DEC_MAX_FB) {
		mtk_v4l2_vdec_err(inst->ctx, "free frame list full");
		return;
	}
	list->fb_list[w].vdec_fb_va = handle;
	list->write_idx = (w + 1) % VCU_DEC_MAX_FB;
	list->count++;
}

static int vdec_vcu_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			   struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_vcu_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	struct vdec_vcu_vsi *vsi = inst->vsi;
	struct vdec_vcu_ap_dec_start msg = {
		.msg_id = AP_IPIMSG_DEC_START,
		.vcu_inst_addr = inst->vcu_inst_addr,
	};
	struct vb2_v4l2_buffer *src;
	struct vb2_buffer *dst = NULL;
	unsigned int i, planes = 0;
	u32 changed, fb_handle = 0;
	int ret;

	*res_chg = false;

	/* End of stream: the daemon moves what it still holds to list_disp. */
	if (!bs)
		return vdec_vcu_send_cmd(inst, AP_IPIMSG_DEC_RESET);

	src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src || vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0) != bs->dma_addr) {
		mtk_v4l2_vdec_err(ctx, "the bitstream is not the next source buffer");
		return -EINVAL;
	}

	/* The daemon chooses the frame layout by this, before any frame. */
	vsi->dec.fb_num_planes = ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes;
	memset(&vsi->dec.fb_dma, 0, sizeof(vsi->dec.fb_dma));
	memset(&vsi->dec.fb_fd, 0, sizeof(vsi->dec.fb_fd));
	vsi->dec.bs_dma = bs->dma_addr;
	vsi->dec.vdec_bs_va = src->vb2_buf.index + 1;
	ret = vdec_vcu_lend(inst, &src->vb2_buf, 0, &vsi->dec.bs_fd);
	if (ret)
		goto out;

	vsi->dec.index = VCU_DEC_NO_FB;
	vsi->dec.vdec_fb_va = 0;
	if (fb) {
		struct mtk_video_dec_buf *buf =
			container_of(fb, struct mtk_video_dec_buf, frame_buffer);

		dst = &buf->m2m_buf.vb.vb2_buf;
		planes = ctx->q_data[MTK_Q_DATA_DST].fmt->num_planes;
		fb_handle = dst->index + 1;
		inst->fb[dst->index] = fb;

		if (planes == 2) {
			struct vdec_vcu_frame *f = &inst->frame[dst->index];
			u32 cookie;

			ret = vdec_vcu_frame_map(inst, dst, vsi->pic.fb_sz[0]);
			if (ret)
				goto out;
			vsi->dec.fb_dma[0] = f->iova;
			vsi->dec.fb_dma[1] = f->iova + f->luma_size;
			ret = mtk_vcu_buf_lend(inst->vcu, MTK_VCU_VDEC, f->dbuf[0],
					       f->iova, &cookie);
			if (!ret) {
				vsi->dec.fb_fd[0] = cookie;
				ret = mtk_vcu_buf_lend(inst->vcu, MTK_VCU_VDEC,
						       f->dbuf[1],
						       f->iova + f->luma_span,
						       &cookie);
				vsi->dec.fb_fd[1] = cookie;
			}
		} else {
			vsi->dec.fb_dma[0] = fb->base_y.dma_addr;
			for (i = 0; i < planes && !ret; i++)
				ret = vdec_vcu_lend(inst, dst, i, &vsi->dec.fb_fd[i]);
		}
		if (ret)
			goto out;
		vsi->dec.index = dst->index;
		vsi->dec.vdec_fb_va = fb_handle;
	}

	msg.data[0] = bs->size;
	msg.data[1] = vb2_plane_size(&src->vb2_buf, 0);
	msg.data[2] = src->flags;
	ret = vdec_vcu_send(inst, &msg, sizeof(msg));

	changed = READ_ONCE(vsi->dec.vdec_changed_info);
	if (!ret && (changed & (VCU_DEC_HW_NOT_SUPPORT | VCU_DEC_NEED_SEQ_HEADER))) {
		mtk_v4l2_vdec_dbg(0, ctx, "cannot decode (%#x)", changed);
		ret = -EINVAL;
	}
	if (!ret)
		*res_chg = !!(changed & VCU_DEC_RES_CHANGE);

	/* The kernel returns the bitstream itself; the daemon is done with it. */
	vsi->list_free_bs.read_idx = vsi->list_free_bs.write_idx;
	vsi->list_free_bs.count = 0;
out:
	mtk_vcu_buf_return_all(inst->vcu, MTK_VCU_VDEC);
	if (ret && fb)
		vdec_vcu_put_fb_to_free(inst, fb, fb_handle);
	return ret;
}

static void vdec_vcu_get_fb(struct vdec_vcu_inst *inst,
			    struct vdec_vcu_ring_fb_list *list, bool disp,
			    struct vdec_fb **out)
{
	s32 r = READ_ONCE(list->read_idx);
	u64 handle;

	*out = NULL;
	if (READ_ONCE(list->count) <= 0)
		return;
	if (r < 0 || r >= VCU_DEC_MAX_FB) {
		mtk_v4l2_vdec_err(inst->ctx, "bad frame list index %d", r);
		return;
	}
	handle = READ_ONCE(list->fb_list[r].vdec_fb_va);
	list->read_idx = (r + 1) % VCU_DEC_MAX_FB;
	list->count--;

	if (!handle || handle > VB2_MAX_FRAME || !inst->fb[handle - 1]) {
		mtk_v4l2_vdec_err(inst->ctx, "bad frame handle %llu", handle);
		return;
	}
	*out = inst->fb[handle - 1];
	(*out)->status |= disp ? FB_ST_DISPLAY : FB_ST_FREE;
}

static int vdec_vcu_get_param(void *h_vdec, enum vdec_get_param_type type,
			      void *out)
{
	struct vdec_vcu_inst *inst = h_vdec;
	struct vdec_vcu_vsi *vsi = inst->vsi;

	switch (type) {
	case GET_PARAM_DISP_FRAME_BUFFER: {
		struct vdec_fb **fb = out;

		vdec_vcu_get_fb(inst, &vsi->list_disp, true, fb);
		if (*fb) {
			struct mtk_video_dec_buf *buf =
				container_of(*fb, struct mtk_video_dec_buf, frame_buffer);

			vdec_vcu_frame_fixup(inst,
					     &inst->frame[buf->m2m_buf.vb.vb2_buf.index],
					     vsi->pic.fb_sz[1]);
		}
		break;
	}
	case GET_PARAM_FREE_FRAME_BUFFER:
		vdec_vcu_get_fb(inst, &vsi->list_free, false, out);
		break;
	case GET_PARAM_PIC_INFO: {
		struct vdec_pic_info *pic = out;

		pic->pic_w = vsi->pic.pic_w;
		pic->pic_h = vsi->pic.pic_h;
		pic->buf_w = vsi->pic.buf_w;
		pic->buf_h = vsi->pic.buf_h;
		pic->fb_sz[0] = vsi->pic.fb_sz[0];
		pic->fb_sz[1] = vsi->pic.fb_sz[1];
		/*
		 * The daemon reports its own name for the layout (M21S for
		 * MM21); the frame format stays the one the queue has.
		 */
		pic->cap_fourcc = inst->ctx->q_data[MTK_Q_DATA_DST].fmt->fourcc;
		mtk_v4l2_vdec_dbg(1, inst->ctx, "pic %ux%u buf %ux%u sz %u/%u daemon %p4cc",
				  pic->pic_w, pic->pic_h, pic->buf_w, pic->buf_h,
				  pic->fb_sz[0], pic->fb_sz[1], &vsi->pic.fourcc);
		break;
	}
	case GET_PARAM_CROP_INFO:
		*(struct v4l2_rect *)out = vsi->crop;
		break;
	case GET_PARAM_DPB_SIZE: {
		/*
		 * The daemon fills dpb_sz from the H.264 and H.265 headers
		 * only; VP8 and VP9 hold up to their reference frames (as in
		 * vdec_vp8_if.c and vdec_vp9_if.c).
		 */
		unsigned int dpb = vsi->dec.dpb_sz + 1;

		switch (inst->ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc) {
		case V4L2_PIX_FMT_VP8:
			dpb = max(dpb, 4U);
			break;
		case V4L2_PIX_FMT_VP9:
			dpb = max(dpb, 9U);
			break;
		}
		*(unsigned int *)out = dpb;
		break;
	}
	default:
		return -EINVAL;
	}
	return 0;
}

const struct vdec_common_if vdec_vcu_if = {
	.init = vdec_vcu_init,
	.decode = vdec_vcu_decode,
	.get_param = vdec_vcu_get_param,
	.deinit = vdec_vcu_deinit,
};

MODULE_IMPORT_NS("DMA_BUF");

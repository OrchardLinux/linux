// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek Video Communication Unit (VCU)
 *
 * On MT8167/MT8168/MT8365-class SoCs the video codec "firmware" is a
 * userspace daemon, vpud, instead of a microcontroller (VPU on MT8173, SCP
 * on MT8183). The kernel's codec drivers exchange the same kind of IPI
 * messages with it as with a VPU or SCP, and the daemon programs the codec
 * registers itself, through its own mapping of them.
 *
 * This driver serves that daemon on /dev/vcu and gives the codec drivers the
 * IPI interface of mtk_vcu.h. The daemon is a prebuilt binary, so its
 * interface (the ioctls, the mmap offsets and the structures below) is kept
 * exactly as MediaTek's out-of-tree driver for its Linux (Genio 350) release
 * has it, in this file only. The 32-bit daemon of the Android BSPs speaks an
 * older version of the interface and does not work with this driver.
 * Everything behind the interface uses the kernel's own frameworks: the DMA
 * API (and so the MediaTek IOMMU) for memory, dma-bufs for the buffers.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/freezer.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

#include "mtk_vcu.h"

/* ---- The daemon's interface (vpud, include/uapi/linux/mtk_vcu_controls.h) ---- */

#define VCU_SHARE_BUF_SIZE	48
#define VCU_LOG_INFO_SIZE	1024
#define VCU_FW_VER_LEN		16

struct vcu_share_obj {
	__s32 id;
	__u32 len;
	__u8 share_buf[VCU_SHARE_BUF_SIZE];
};

/*
 * @iova: device address, @len: size, @va: an opaque cookie for the daemon
 * (it never dereferences it).
 */
struct vcu_mem_obj {
	__u64 iova;
	__u64 len;
	__u64 va;
};

/*
 * How the next mmaps of the open file are meant: @map_buf 1, the offsets are
 * device addresses of buffers, 0, they are the windows below; @map_type 1
 * asks for a cacheable mapping (which needs no more than a hint).
 */
struct vcu_map_obj {
	__u64 map_buf;
	__u64 map_type;
	__u64 reserved;
};

struct vcu_log_obj {
	char log_info[VCU_LOG_INFO_SIZE];
};

/* What the daemon sends on MTK_VCU_IPI_INIT; signaled 0 when it exits. */
struct vcu_run_obj {
	__u32 signaled;
	char fw_ver[VCU_FW_VER_LEN];
	__u32 dec_capability;
	__u32 enc_capability;
};

#define VCU_SET_OBJECT		_IOW('v', 0, struct vcu_share_obj)
#define VCU_MVA_ALLOCATION	_IOWR('v', 1, struct vcu_mem_obj)
#define VCU_MVA_FREE		_IOWR('v', 2, struct vcu_mem_obj)
#define VCU_CACHE_FLUSH_ALL	_IOWR('v', 3, struct vcu_mem_obj)
#define VCU_GET_OBJECT		_IOWR('v', 4, struct vcu_share_obj)
#define VCU_GET_LOG_OBJECT	_IOW('v', 5, struct vcu_log_obj)
#define VCU_MVA_MAP_CACHE	_IOWR('v', 6, struct vcu_mem_obj)
#define VCU_SET_MMAP_TYPE	_IOW('v', 8, struct vcu_map_obj)

/*
 * mmap offsets: the codec register windows (the reg entries, in order) and
 * the shared memory. The daemon moves the writable data of its codec library
 * there, and so the codec instances the kernel reads through
 * mtk_vcu_mapping_dm_addr(): it copies the data through the first window and
 * then maps the second one over the original. Buffers are mapped by their
 * device address (see struct vcu_map_obj).
 */
#define VCU_MAP_REG_VDEC	0x70000000UL
#define VCU_MAP_REG_VENC	0x71000000UL
#define VCU_MAP_REG_VENC_LT	0x72000000UL
#define VCU_SHMEM_SIZE		SZ_2M
#define VCU_MAP_SHMEM_ALLOC	0x80000000UL
#define VCU_MAP_SHMEM_COMMIT	0x88000000UL

#define VCU_MVA_MAX_SIZE	SZ_128M
#define VCU_MVA_MAX_COUNT	512

/* ---- Driver state ---- */

#define VCU_IPI_TIMEOUT		msecs_to_jiffies(4000)
#define VCU_REG_NUM		3

static const unsigned long vcu_map_reg[VCU_REG_NUM] = {
	VCU_MAP_REG_VDEC, VCU_MAP_REG_VENC, VCU_MAP_REG_VENC_LT,
};

struct mtk_vcu_ipi_desc {
	mtk_vcu_ipi_handler handler;
	const char *name;
	void *priv;
};

/* One per codec: a message channel to the daemon. */
struct mtk_vcu_chan {
	struct mtk_vcu *vcu;
	enum mtk_vcu_codec codec;

	/* Serialises the requests: one message in flight. */
	struct mutex send_lock;
	spinlock_t msg_lock;
	struct vcu_share_obj msg;
	bool msg_pending;	/* msg waits for the daemon */
	bool daemon_idle;	/* the daemon waits in VCU_GET_OBJECT */
	wait_queue_head_t get_wq;
	wait_queue_head_t ack_wq;

	void (*abort)(void *priv);
	void *abort_priv;
};

struct mtk_vcu {
	struct device *dev;
	struct miscdevice misc;
	struct resource *reg[VCU_REG_NUM];

	struct mutex lock;	/* open/release, run state */
	int open_cnt;
	struct pid *daemon;
	bool abort;

	spinlock_t ipi_lock;
	struct mtk_vcu_ipi_desc ipi[MTK_VCU_IPI_MAX];
	bool ack[MTK_VCU_IPI_MAX];

	struct vcu_run_obj run;

	void *shmem;
	unsigned long shmem_uaddr;	/* the daemon's commit mapping */

	struct mtk_vcu_chan chan[MTK_VCU_CODEC_MAX];

	struct vcu_log_obj *log;
	bool log_pending;
	wait_queue_head_t log_wq;

	struct mutex lent_lock;
	struct list_head lent;		/* struct mtk_vcu_lent */
	struct list_head maps;		/* struct mtk_vcu_map, in use */
	struct list_head stale;		/* struct mtk_vcu_map, to unmap */
};

/* A codec buffer lent to the daemon (mtk_vcu_buf_lend()). */
struct mtk_vcu_lent {
	struct list_head list;
	enum mtk_vcu_codec codec;
	struct dma_buf *dbuf;
	dma_addr_t iova;
	void *owner;
};

/*
 * The daemon's mapping of a lent buffer. Each codec instance of the daemon
 * keeps a table of these; in the end a decoder leaves them all behind, and an
 * encoder all but the first frame.
 */
struct mtk_vcu_map {
	struct list_head list;
	enum mtk_vcu_codec codec;
	struct dma_buf *dbuf;
	void *owner;
	unsigned long uaddr;
	unsigned long len;
	u64 off;
};

struct mtk_vcu_buf {
	struct list_head list;
	void *va;
	dma_addr_t dma;
	size_t size;
};

/* One per open file of the daemon. */
struct mtk_vcu_file {
	struct mtk_vcu *vcu;
	struct mutex lock;
	struct list_head mva;		/* VCU_MVA_ALLOCATION */
	unsigned int mva_count;
	bool map_buf;			/* VCU_SET_MMAP_TYPE */
};

static enum mtk_vcu_codec mtk_vcu_ipi_codec(int id)
{
	switch (id) {
	case MTK_VCU_IPI_VENC_H264:
	case MTK_VCU_IPI_VENC_VP8:
	case MTK_VCU_IPI_VENC_H265:
	case MTK_VCU_IPI_VENC_HYBRID_H264:
		return MTK_VCU_VENC;
	default:
		return MTK_VCU_VDEC;
	}
}

static u64 mtk_vcu_cookie(void *va)
{
	return ((unsigned long)va >> PAGE_SHIFT) & 0xffff;
}

/* ---- In-kernel interface ---- */

struct platform_device *mtk_vcu_get_plat_device(struct platform_device *pdev)
{
	struct device_node *np;
	struct platform_device *vcu_pdev;

	np = of_parse_phandle(pdev->dev.of_node, "mediatek,vcu", 0);
	if (!np) {
		dev_err(&pdev->dev, "no mediatek,vcu\n");
		return NULL;
	}
	vcu_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (vcu_pdev && !platform_get_drvdata(vcu_pdev)) {
		put_device(&vcu_pdev->dev);
		return NULL;
	}
	return vcu_pdev;
}
EXPORT_SYMBOL_GPL(mtk_vcu_get_plat_device);

int mtk_vcu_ipi_register(struct platform_device *pdev, enum mtk_vcu_ipi_id id,
			 mtk_vcu_ipi_handler handler, const char *name,
			 void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	if (!vcu)
		return -EPROBE_DEFER;
	if (id <= MTK_VCU_IPI_INIT || id >= MTK_VCU_IPI_MAX || !handler)
		return -EINVAL;

	spin_lock(&vcu->ipi_lock);
	vcu->ipi[id].handler = handler;
	vcu->ipi[id].name = name;
	vcu->ipi[id].priv = priv;
	spin_unlock(&vcu->ipi_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_ipi_register);

/*
 * Sends @buf to the daemon on @id and waits until it answers (the handler of
 * @id returns 0 for one of its messages). @priv replaces the handler's
 * private data, so that the answer reaches the instance that asked.
 */
int mtk_vcu_ipi_send(struct platform_device *pdev, enum mtk_vcu_ipi_id id,
		     void *buf, unsigned int len, void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct mtk_vcu_chan *chan;
	long left;
	int ret = 0;

	if (id <= MTK_VCU_IPI_INIT || id >= MTK_VCU_IPI_MAX ||
	    len > VCU_SHARE_BUF_SIZE || !buf)
		return -EINVAL;
	if (!READ_ONCE(vcu->run.signaled))
		return -EPERM;

	chan = &vcu->chan[mtk_vcu_ipi_codec(id)];
	mutex_lock(&chan->send_lock);
	if (READ_ONCE(vcu->abort)) {
		ret = -EIO;
		goto out;
	}

	spin_lock(&vcu->ipi_lock);
	vcu->ipi[id].priv = priv;
	vcu->ack[id] = false;
	spin_unlock(&vcu->ipi_lock);

	spin_lock(&chan->msg_lock);
	memset(&chan->msg, 0, sizeof(chan->msg));
	chan->msg.id = id;
	chan->msg.len = len;
	memcpy(chan->msg.share_buf, buf, len);
	chan->msg_pending = true;
	chan->daemon_idle = false;
	spin_unlock(&chan->msg_lock);
	wake_up(&chan->get_wq);

	left = wait_event_timeout(chan->ack_wq,
				  READ_ONCE(vcu->ack[id]) || READ_ONCE(vcu->abort),
				  VCU_IPI_TIMEOUT);
	if (READ_ONCE(vcu->abort)) {
		ret = -EIO;
		goto out;
	}
	if (!left) {
		dev_err(vcu->dev, "ipi %d: no answer from the daemon\n", id);
		ret = -ETIMEDOUT;
		goto out;
	}
	/*
	 * The daemon answers from the thread that took the message; wait for
	 * it to come back for the next one (normally microseconds).
	 */
	wait_event_timeout(chan->ack_wq,
			   READ_ONCE(chan->daemon_idle) || READ_ONCE(vcu->abort),
			   VCU_IPI_TIMEOUT);
out:
	mutex_unlock(&chan->send_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mtk_vcu_ipi_send);

/* The daemon passes addresses in its commit mapping of the shared memory. */
void *mtk_vcu_mapping_dm_addr(struct platform_device *pdev, u64 daemon_addr)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	unsigned long base = READ_ONCE(vcu->shmem_uaddr);
	u64 off = daemon_addr - base;

	if (!daemon_addr || !base || off >= VCU_SHMEM_SIZE) {
		dev_dbg(vcu->dev, "bad daemon address %#llx\n", daemon_addr);
		return NULL;
	}
	return vcu->shmem + off;
}
EXPORT_SYMBOL_GPL(mtk_vcu_mapping_dm_addr);

bool mtk_vcu_running(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return READ_ONCE(vcu->run.signaled) && !READ_ONCE(vcu->abort);
}
EXPORT_SYMBOL_GPL(mtk_vcu_running);

unsigned int mtk_vcu_get_vdec_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu->run.dec_capability;
}
EXPORT_SYMBOL_GPL(mtk_vcu_get_vdec_hw_capa);

unsigned int mtk_vcu_get_venc_hw_capa(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu->run.enc_capability;
}
EXPORT_SYMBOL_GPL(mtk_vcu_get_venc_hw_capa);

const char *mtk_vcu_get_fw_version(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	return vcu->run.fw_ver;
}
EXPORT_SYMBOL_GPL(mtk_vcu_get_fw_version);

void mtk_vcu_set_abort_handler(struct platform_device *pdev,
			       enum mtk_vcu_codec codec,
			       void (*abort)(void *priv), void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	mutex_lock(&vcu->lock);
	vcu->chan[codec].abort = abort;
	vcu->chan[codec].abort_priv = priv;
	mutex_unlock(&vcu->lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_set_abort_handler);

int mtk_vcu_buf_lend(struct platform_device *pdev, enum mtk_vcu_codec codec,
		     struct dma_buf *dbuf, dma_addr_t iova, void *owner)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct mtk_vcu_lent *lent;

	if (!dbuf || codec >= MTK_VCU_CODEC_MAX)
		return -EINVAL;
	lent = kzalloc(sizeof(*lent), GFP_KERNEL);
	if (!lent)
		return -ENOMEM;
	get_dma_buf(dbuf);
	lent->dbuf = dbuf;
	lent->iova = iova;
	lent->codec = codec;
	lent->owner = owner;

	mutex_lock(&vcu->lent_lock);
	list_add_tail(&lent->list, &vcu->lent);
	mutex_unlock(&vcu->lent_lock);

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcu_buf_lend);

void mtk_vcu_buf_return_all(struct platform_device *pdev,
			    enum mtk_vcu_codec codec)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct mtk_vcu_lent *lent, *tmp;
	LIST_HEAD(done);

	mutex_lock(&vcu->lent_lock);
	list_for_each_entry_safe(lent, tmp, &vcu->lent, list)
		if (lent->codec == codec)
			list_move(&lent->list, &done);
	mutex_unlock(&vcu->lent_lock);

	list_for_each_entry_safe(lent, tmp, &done, list) {
		dma_buf_put(lent->dbuf);
		kfree(lent);
	}
}
EXPORT_SYMBOL_GPL(mtk_vcu_buf_return_all);

/*
 * The next message ends the codec instance @owner in the daemon: when the
 * daemon has handled that one, drop its mappings of the buffers lent for
 * @owner.
 */
void mtk_vcu_buf_forget(struct platform_device *pdev, void *owner)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct mtk_vcu_map *map, *tmp;

	mutex_lock(&vcu->lent_lock);
	list_for_each_entry_safe(map, tmp, &vcu->maps, list)
		if (map->owner == owner)
			list_move(&map->list, &vcu->stale);
	mutex_unlock(&vcu->lent_lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_buf_forget);

static void mtk_vcu_map_free(struct mtk_vcu_map *map)
{
	dma_buf_put(map->dbuf);
	kfree(map);
}

/* In the daemon's thread for @codec, between two messages. */
static void mtk_vcu_unmap_stale(struct mtk_vcu *vcu, enum mtk_vcu_codec codec)
{
	struct mm_struct *mm = current->mm;
	struct mtk_vcu_map *map, *tmp;
	struct vm_area_struct *vma;
	LIST_HEAD(stale);
	bool same;

	mutex_lock(&vcu->lent_lock);
	list_for_each_entry_safe(map, tmp, &vcu->stale, list)
		if (map->codec == codec)
			list_move(&map->list, &stale);
	mutex_unlock(&vcu->lent_lock);

	list_for_each_entry_safe(map, tmp, &stale, list) {
		mmap_read_lock(mm);
		vma = find_vma(mm, map->uaddr);
		same = vma && vma->vm_start == map->uaddr &&
		       vma->vm_end == map->uaddr + map->len &&
		       vma->vm_file == map->dbuf->file;
		mmap_read_unlock(mm);
		if (same)
			vm_munmap(map->uaddr, map->len);
		mtk_vcu_map_free(map);
	}
}

/* The daemon has gone, and its mappings with it. */
static void mtk_vcu_drop_maps(struct mtk_vcu *vcu)
{
	struct mtk_vcu_map *map, *tmp;
	LIST_HEAD(gone);

	mutex_lock(&vcu->lent_lock);
	list_splice_init(&vcu->maps, &gone);
	list_splice_init(&vcu->stale, &gone);
	mutex_unlock(&vcu->lent_lock);

	list_for_each_entry_safe(map, tmp, &gone, list)
		mtk_vcu_map_free(map);
}

/* ---- IPI from the daemon ---- */

/* The daemon has gone (or said it is going): fail what waits for it. */
static void mtk_vcu_abort(struct mtk_vcu *vcu)
{
	int i;

	lockdep_assert_held(&vcu->lock);
	if (vcu->abort)
		return;
	WRITE_ONCE(vcu->abort, true);
	WRITE_ONCE(vcu->run.signaled, 0);
	for (i = 0; i < MTK_VCU_CODEC_MAX; i++) {
		struct mtk_vcu_chan *chan = &vcu->chan[i];

		/* Wake the daemon's threads once, with an empty message. */
		spin_lock(&chan->msg_lock);
		memset(&chan->msg, 0, sizeof(chan->msg));
		chan->msg_pending = true;
		spin_unlock(&chan->msg_lock);
		wake_up_all(&chan->get_wq);
		wake_up_all(&chan->ack_wq);
		if (chan->abort)
			chan->abort(chan->abort_priv);
	}
	vcu->log_pending = true;
	wake_up_all(&vcu->log_wq);
	dev_info(vcu->dev, "daemon stopped\n");
}

static void mtk_vcu_handle_init(struct mtk_vcu *vcu, struct vcu_share_obj *obj)
{
	struct vcu_run_obj run = {};

	memcpy(&run, obj->share_buf, min_t(u32, obj->len, sizeof(run)));
	mutex_lock(&vcu->lock);
	if (!run.signaled) {
		mtk_vcu_abort(vcu);
	} else {
		memcpy(vcu->run.fw_ver, run.fw_ver, sizeof(run.fw_ver));
		vcu->run.fw_ver[VCU_FW_VER_LEN - 1] = '\0';
		vcu->run.dec_capability = run.dec_capability;
		vcu->run.enc_capability = run.enc_capability;
		WRITE_ONCE(vcu->abort, false);
		WRITE_ONCE(vcu->run.signaled, 1);
		dev_info(vcu->dev, "daemon %s running (decoders %#x, encoders %#x)\n",
			 vcu->run.fw_ver, vcu->run.dec_capability,
			 vcu->run.enc_capability);
	}
	mutex_unlock(&vcu->lock);
}

static int mtk_vcu_set_object(struct mtk_vcu *vcu, void __user *arg)
{
	struct vcu_share_obj obj;
	mtk_vcu_ipi_handler handler;
	void *priv;
	int non_ack;

	if (copy_from_user(&obj, arg, sizeof(obj)))
		return -EFAULT;
	if (obj.id < MTK_VCU_IPI_INIT || obj.id >= MTK_VCU_IPI_MAX ||
	    obj.len > VCU_SHARE_BUF_SIZE)
		return -EINVAL;

	if (obj.id == MTK_VCU_IPI_INIT) {
		mtk_vcu_handle_init(vcu, &obj);
		return 0;
	}

	spin_lock(&vcu->ipi_lock);
	handler = vcu->ipi[obj.id].handler;
	priv = vcu->ipi[obj.id].priv;
	spin_unlock(&vcu->ipi_lock);
	if (!handler) {
		dev_err(vcu->dev, "no handler for ipi %d\n", obj.id);
		return -ENOENT;
	}

	non_ack = handler(obj.share_buf, obj.len, priv);
	if (!non_ack) {
		struct mtk_vcu_chan *chan = &vcu->chan[mtk_vcu_ipi_codec(obj.id)];

		WRITE_ONCE(vcu->ack[obj.id], true);
		wake_up(&chan->ack_wq);
	}

	if (copy_to_user(arg, &obj, sizeof(obj)))
		return -EFAULT;
	return 0;
}

/* A daemon thread waits for the next message of a codec. */
static int mtk_vcu_get_object(struct mtk_vcu *vcu, void __user *arg)
{
	struct vcu_share_obj obj;
	struct mtk_vcu_chan *chan;
	int ret;

	if (copy_from_user(&obj, arg, sizeof(obj)))
		return -EFAULT;
	if (obj.id < MTK_VCU_IPI_INIT)
		return -EINVAL;
	chan = &vcu->chan[mtk_vcu_ipi_codec(obj.id)];

	mtk_vcu_unmap_stale(vcu, chan->codec);

	WRITE_ONCE(chan->daemon_idle, true);
	wake_up(&chan->ack_wq);

	ret = wait_event_freezable(chan->get_wq, READ_ONCE(chan->msg_pending));
	if (ret)
		return ret;

	spin_lock(&chan->msg_lock);
	obj = chan->msg;
	chan->msg_pending = false;
	spin_unlock(&chan->msg_lock);

	if (copy_to_user(arg, &obj, sizeof(obj)))
		return -EFAULT;
	return 0;
}

/* The daemon's log control (nothing writes it here; kept for the ABI). */
static int mtk_vcu_get_log(struct mtk_vcu *vcu, void __user *arg)
{
	int ret;

	ret = wait_event_freezable(vcu->log_wq, READ_ONCE(vcu->log_pending));
	if (ret)
		return ret;
	vcu->log_pending = false;
	if (copy_to_user(arg, vcu->log, sizeof(*vcu->log)))
		return -EFAULT;
	return 0;
}

/* ---- Memory ---- */

static int mtk_vcu_mva_alloc(struct mtk_vcu_file *f, struct vcu_mem_obj *mem)
{
	struct mtk_vcu *vcu = f->vcu;
	struct mtk_vcu_buf *buf;

	if (!mem->len || mem->len > VCU_MVA_MAX_SIZE)
		return -EINVAL;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf->size = PAGE_ALIGN(mem->len);

	mutex_lock(&f->lock);
	if (f->mva_count >= VCU_MVA_MAX_COUNT) {
		mutex_unlock(&f->lock);
		kfree(buf);
		return -ENOSPC;
	}
	buf->va = dma_alloc_coherent(vcu->dev, buf->size, &buf->dma, GFP_KERNEL);
	if (!buf->va || upper_32_bits(buf->dma)) {
		if (buf->va)
			dma_free_coherent(vcu->dev, buf->size, buf->va, buf->dma);
		mutex_unlock(&f->lock);
		kfree(buf);
		return -ENOMEM;
	}
	list_add_tail(&buf->list, &f->mva);
	f->mva_count++;
	mutex_unlock(&f->lock);

	mem->iova = buf->dma;
	mem->va = mtk_vcu_cookie(buf->va);
	dev_dbg(vcu->dev, "alloc %#llx len %#llx\n", mem->iova, mem->len);
	return 0;
}

static struct mtk_vcu_buf *mtk_vcu_find_mva(struct mtk_vcu_file *f, u64 iova)
{
	struct mtk_vcu_buf *buf;

	lockdep_assert_held(&f->lock);
	list_for_each_entry(buf, &f->mva, list)
		if (buf->dma == iova)
			return buf;
	return NULL;
}

static int mtk_vcu_mva_free(struct mtk_vcu_file *f, struct vcu_mem_obj *mem)
{
	struct mtk_vcu_buf *buf;

	mutex_lock(&f->lock);
	buf = mtk_vcu_find_mva(f, mem->iova);
	if (!buf || mem->va != mtk_vcu_cookie(buf->va)) {
		mutex_unlock(&f->lock);
		dev_info(f->vcu->dev, "cannot free iova %#llx len %#llx\n",
			 mem->iova, mem->len);
		return -EINVAL;
	}
	list_del(&buf->list);
	f->mva_count--;
	mutex_unlock(&f->lock);
	dev_dbg(f->vcu->dev, "free %#llx len %#llx\n", mem->iova, mem->len);

	dma_free_coherent(f->vcu->dev, buf->size, buf->va, buf->dma);
	kfree(buf);
	memset(mem, 0, sizeof(*mem));
	return 0;
}

static void mtk_vcu_free_all(struct mtk_vcu_file *f)
{
	struct mtk_vcu_buf *buf, *tmp;

	list_for_each_entry_safe(buf, tmp, &f->mva, list) {
		dma_free_coherent(f->vcu->dev, buf->size, buf->va, buf->dma);
		kfree(buf);
	}
}

/* A buffer of the daemon's own, by its device address. */
static int mtk_vcu_mmap_mva(struct mtk_vcu_file *f, struct vm_area_struct *vma,
			    u64 iova, unsigned long len)
{
	struct mtk_vcu_buf *buf;
	int ret = -ENOENT;

	mutex_lock(&f->lock);
	buf = mtk_vcu_find_mva(f, iova);
	if (buf) {
		ret = -EINVAL;
		if (len <= buf->size) {
			vma->vm_pgoff = 0;
			ret = dma_mmap_coherent(f->vcu->dev, vma, buf->va,
						buf->dma, buf->size);
		}
	}
	mutex_unlock(&f->lock);
	return ret;
}

/*
 * A codec buffer lent to the daemon. The mapping holds the dma-buf, and so
 * its device address, for as long as the daemon keeps it: it finds its
 * mappings again by that address.
 */
static int mtk_vcu_mmap_lent(struct mtk_vcu *vcu, struct vm_area_struct *vma,
			     u64 iova, unsigned long len)
{
	struct mtk_vcu_map *map, *old, *tmp;
	struct mtk_vcu_lent *lent;
	struct dma_buf *dbuf = NULL;
	LIST_HEAD(gone);
	u64 off;
	int ret;

	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;

	mutex_lock(&vcu->lent_lock);
	list_for_each_entry(lent, &vcu->lent, list) {
		off = iova - lent->iova;
		if (iova >= lent->iova && off < lent->dbuf->size &&
		    len <= PAGE_ALIGN(lent->dbuf->size) - off) {
			dbuf = lent->dbuf;
			get_dma_buf(dbuf);
			map->owner = lent->owner;
			map->codec = lent->codec;
			break;
		}
	}
	mutex_unlock(&vcu->lent_lock);
	if (!dbuf) {
		kfree(map);
		return -ENOENT;
	}
	map->dbuf = dbuf;
	map->uaddr = vma->vm_start;
	map->len = len;
	map->off = off;
	ret = dma_buf_mmap(dbuf, vma, off >> PAGE_SHIFT);
	if (ret) {
		mtk_vcu_map_free(map);
		return ret;
	}

	mutex_lock(&vcu->lent_lock);
	list_for_each_entry_safe(old, tmp, &vcu->maps, list) {
		if (old->uaddr < map->uaddr + len &&
		    map->uaddr < old->uaddr + old->len) {
			/* The daemon has unmapped this one itself. */
			list_move(&old->list, &gone);
		} else if (map->codec == MTK_VCU_VDEC &&
			   old->owner == map->owner && old->dbuf == dbuf &&
			   old->off == off) {
			/*
			 * A decoder only maps a buffer again when its table
			 * (32 entries) had no room for the mapping before:
			 * nothing uses that one any more.
			 */
			list_move(&old->list, &vcu->stale);
		}
	}
	list_add_tail(&map->list, &vcu->maps);
	mutex_unlock(&vcu->lent_lock);

	list_for_each_entry_safe(old, tmp, &gone, list)
		mtk_vcu_map_free(old);
	return 0;
}

static int mtk_vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct mtk_vcu_file *f = file->private_data;
	struct mtk_vcu *vcu = f->vcu;
	unsigned long len = vma->vm_end - vma->vm_start;
	u64 off = (u64)vma->vm_pgoff << PAGE_SHIFT;
	int i, ret;

	if (READ_ONCE(f->map_buf)) {
		ret = mtk_vcu_mmap_mva(f, vma, off, len);
		if (ret == -ENOENT)
			ret = mtk_vcu_mmap_lent(vcu, vma, off, len);
		if (ret != -ENOENT)
			return ret;
	}

	for (i = 0; i < VCU_REG_NUM; i++) {
		if (off == vcu_map_reg[i] && len <= resource_size(vcu->reg[i])) {
			vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
			vma->vm_pgoff = 0;
			return vm_iomap_memory(vma, vcu->reg[i]->start, len);
		}
	}

	/* Both windows map the whole shared memory from its start. */
	if (off == VCU_MAP_SHMEM_ALLOC && len <= VCU_SHMEM_SIZE)
		return remap_vmalloc_range(vma, vcu->shmem, 0);
	if (off == VCU_MAP_SHMEM_COMMIT && len <= VCU_SHMEM_SIZE) {
		ret = remap_vmalloc_range(vma, vcu->shmem, 0);
		if (!ret)
			WRITE_ONCE(vcu->shmem_uaddr, vma->vm_start);
		return ret;
	}

	dev_dbg(vcu->dev, "bad mmap offset %#llx len %#lx\n", off, len);
	return -EINVAL;
}

static int mtk_vcu_set_mmap_type(struct mtk_vcu_file *f, void __user *arg)
{
	struct vcu_map_obj obj;

	if (copy_from_user(&obj, arg, sizeof(obj)))
		return -EFAULT;
	WRITE_ONCE(f->map_buf, obj.map_buf == 1);
	return 0;
}

/* ---- The device file ---- */

static int mtk_vcu_open(struct inode *inode, struct file *file)
{
	struct mtk_vcu *vcu = container_of(file->private_data, struct mtk_vcu, misc);
	struct mtk_vcu_file *f;
	int i;

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f->vcu = vcu;
	mutex_init(&f->lock);
	INIT_LIST_HEAD(&f->mva);

	/* One daemon (process) at a time. */
	mutex_lock(&vcu->lock);
	if (vcu->open_cnt && vcu->daemon != task_tgid(current)) {
		mutex_unlock(&vcu->lock);
		kfree(f);
		return -EBUSY;
	}
	if (!vcu->open_cnt++) {
		vcu->daemon = get_pid(task_tgid(current));
		WRITE_ONCE(vcu->abort, false);
		WRITE_ONCE(vcu->shmem_uaddr, 0);
		vcu->log_pending = false;
		for (i = 0; i < MTK_VCU_CODEC_MAX; i++) {
			vcu->chan[i].msg_pending = false;
			vcu->chan[i].daemon_idle = false;
		}
	}
	mutex_unlock(&vcu->lock);

	file->private_data = f;
	return 0;
}

static int mtk_vcu_release(struct inode *inode, struct file *file)
{
	struct mtk_vcu_file *f = file->private_data;
	struct mtk_vcu *vcu = f->vcu;

	mutex_lock(&vcu->lock);
	if (!--vcu->open_cnt) {
		mtk_vcu_abort(vcu);
		mtk_vcu_drop_maps(vcu);
		put_pid(vcu->daemon);
		vcu->daemon = NULL;
	}
	mutex_unlock(&vcu->lock);

	mtk_vcu_free_all(f);
	kfree(f);
	return 0;
}

static long mtk_vcu_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mtk_vcu_file *f = file->private_data;
	struct mtk_vcu *vcu = f->vcu;
	void __user *uarg = (void __user *)arg;
	struct vcu_mem_obj mem;
	int ret;

	switch (cmd) {
	case VCU_SET_OBJECT:
		return mtk_vcu_set_object(vcu, uarg);
	case VCU_GET_OBJECT:
		return mtk_vcu_get_object(vcu, uarg);
	case VCU_GET_LOG_OBJECT:
		return mtk_vcu_get_log(vcu, uarg);
	case VCU_SET_MMAP_TYPE:
		return mtk_vcu_set_mmap_type(f, uarg);
	case VCU_CACHE_FLUSH_ALL:
	case VCU_MVA_MAP_CACHE:
		/* The buffers are coherent. */
		return 0;
	case VCU_MVA_ALLOCATION:
	case VCU_MVA_FREE:
		break;
	default:
		dev_dbg(vcu->dev, "unknown ioctl %#x\n", cmd);
		return -ENOTTY;
	}

	if (copy_from_user(&mem, uarg, sizeof(mem)))
		return -EFAULT;
	if (cmd == VCU_MVA_ALLOCATION)
		ret = mtk_vcu_mva_alloc(f, &mem);
	else
		ret = mtk_vcu_mva_free(f, &mem);
	if (ret)
		return ret;
	if (copy_to_user(uarg, &mem, sizeof(mem)))
		return -EFAULT;
	return 0;
}

static const struct file_operations mtk_vcu_fops = {
	.owner = THIS_MODULE,
	.open = mtk_vcu_open,
	.release = mtk_vcu_release,
	.unlocked_ioctl = mtk_vcu_ioctl,
	.mmap = mtk_vcu_mmap,
};

/* ---- Probe ---- */

static int mtk_vcu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcu *vcu;
	int i, ret;

	vcu = devm_kzalloc(dev, sizeof(*vcu), GFP_KERNEL);
	if (!vcu)
		return -ENOMEM;
	vcu->dev = dev;
	mutex_init(&vcu->lock);
	spin_lock_init(&vcu->ipi_lock);
	init_waitqueue_head(&vcu->log_wq);
	mutex_init(&vcu->lent_lock);
	INIT_LIST_HEAD(&vcu->lent);
	INIT_LIST_HEAD(&vcu->maps);
	INIT_LIST_HEAD(&vcu->stale);

	for (i = 0; i < VCU_REG_NUM; i++) {
		vcu->reg[i] = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!vcu->reg[i])
			return dev_err_probe(dev, -EINVAL, "no reg %d\n", i);
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "no 32-bit DMA\n");

	vcu->log = devm_kzalloc(dev, sizeof(*vcu->log), GFP_KERNEL);
	vcu->shmem = vmalloc_user(VCU_SHMEM_SIZE);
	if (!vcu->log || !vcu->shmem) {
		vfree(vcu->shmem);
		return -ENOMEM;
	}

	for (i = 0; i < MTK_VCU_CODEC_MAX; i++) {
		struct mtk_vcu_chan *chan = &vcu->chan[i];

		chan->vcu = vcu;
		chan->codec = i;
		mutex_init(&chan->send_lock);
		spin_lock_init(&chan->msg_lock);
		init_waitqueue_head(&chan->get_wq);
		init_waitqueue_head(&chan->ack_wq);
	}

	platform_set_drvdata(pdev, vcu);

	vcu->misc.minor = MISC_DYNAMIC_MINOR;
	vcu->misc.name = "vcu";
	vcu->misc.fops = &mtk_vcu_fops;
	vcu->misc.parent = dev;
	ret = misc_register(&vcu->misc);
	if (ret)
		goto err_drvdata;

	dev_info(dev, "waiting for the daemon on /dev/vcu\n");
	return 0;

err_drvdata:
	platform_set_drvdata(pdev, NULL);
	vfree(vcu->shmem);
	return ret;
}

static void mtk_vcu_remove(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	misc_deregister(&vcu->misc);
	platform_set_drvdata(pdev, NULL);
	vfree(vcu->shmem);
}

static int mtk_vcu_suspend(struct device *dev)
{
	struct mtk_vcu *vcu = dev_get_drvdata(dev);
	int i;

	/* The daemon is frozen; it must not be in the middle of a frame. */
	for (i = 0; i < MTK_VCU_CODEC_MAX; i++)
		if (mutex_is_locked(&vcu->chan[i].send_lock))
			return -EBUSY;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_vcu_pm_ops, mtk_vcu_suspend, NULL);

static const struct of_device_id mtk_vcu_match[] = {
	{ .compatible = "mediatek,mt8365-vcu" },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_vcu_match);

static struct platform_driver mtk_vcu_driver = {
	.probe = mtk_vcu_probe,
	.remove = mtk_vcu_remove,
	.driver = {
		.name = "mtk-vcu",
		.of_match_table = mtk_vcu_match,
		.pm = pm_sleep_ptr(&mtk_vcu_pm_ops),
	},
};
module_platform_driver(mtk_vcu_driver);

MODULE_IMPORT_NS("DMA_BUF");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek Video Communication Unit (vpud) driver");

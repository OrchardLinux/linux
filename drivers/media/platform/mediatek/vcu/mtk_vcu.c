// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek Video Communication Unit (VCU)
 *
 * On the Android BSPs of MT8167/MT8168/MT8365-class SoCs the video codec
 * "firmware" is a userspace daemon, vpud, instead of a microcontroller (VPU
 * on MT8173, SCP on MT8183). The kernel's codec drivers exchange the same
 * kind of IPI messages with it as with a VPU or SCP, and the daemon programs
 * the codec registers itself, directly or through GCE command buffers that
 * the kernel checks and runs.
 *
 * This driver serves that daemon on /dev/vcu and gives the codec drivers the
 * IPI interface of mtk_vcu.h. The daemon is a prebuilt binary, so its
 * interface (the ioctls, the mmap offsets and the structures below) is kept
 * exactly as the BSP's 4.14 kernel had it, in this file only. Everything
 * behind it uses the kernel's own frameworks: the DMA API (and so the
 * MediaTek IOMMU) for memory, the GCE mailbox and its CMDQ helpers for the
 * command buffers.
 */

#include <linux/compat.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/freezer.h>
#include <linux/fs.h>
#include <linux/mailbox_controller.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "mtk_vcu.h"

/* ---- The daemon's interface (vpud, BSP include/uapi/linux/mtk_vcu_controls.h) ---- */

#define VCU_SHARE_BUF_SIZE	64
#define VCU_LOG_INFO_SIZE	1024
#define VCU_GCE_CMD_MAX		1024
#define VCU_FW_VER_LEN		16

struct vcu_share_obj {
	__s32 id;
	__u32 len;
	__u8 share_buf[VCU_SHARE_BUF_SIZE];
};

/*
 * @iova: device address, @len: size, @pa: physical address (GCE buffers),
 * @va: an opaque cookie for the daemon (it never dereferences it).
 */
struct vcu_mem_obj {
	__u32 iova;
	__u32 len;
	__u64 pa;
	__u64 va;
};

struct vcu_gce_cmds {
	__u8 cmd[VCU_GCE_CMD_MAX];
	__u64 addr[VCU_GCE_CMD_MAX];
	__u64 data[VCU_GCE_CMD_MAX];
	__u32 mask[VCU_GCE_CMD_MAX];
	__u32 cmd_cnt;
};

/* @codec_type: 1 for the decoder, 0 for the encoder. */
struct vcu_gce_cmdq_obj {
	__u64 cmds_user_ptr;
	__u64 gce_handle;
	__u32 flush_order;
	__u32 codec_type;
};

struct vcu_gce_obj {
	__u64 gce_handle;
	__u32 flush_order;
	__u32 codec_type;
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

enum vcu_gce_cmd_id {
	VCU_GCE_READ = 0,	/* read a register */
	VCU_GCE_WRITE,		/* write a register (masked) */
	VCU_GCE_POLL_REG,	/* poll a register for a value */
	VCU_GCE_WAIT_EVENT,	/* wait for a codec event and clear it */
	VCU_GCE_MEM_MV,		/* copy a word between physical addresses */
};

/* Index of the events in VCU_GCE_WAIT_EVENT (and mediatek,gce-events). */
#define VCU_GCE_EVENT_MAX	32

/*
 * All the structures have the same layout for 32-bit and 64-bit daemons
 * (the 64-bit members are naturally aligned on both), so the compat ioctls
 * are the native ones (the stock vpud is 32-bit).
 */
#define VCU_SET_OBJECT		_IOW('v', 0, struct vcu_share_obj)
#define VCU_MVA_ALLOCATION	_IOWR('v', 1, struct vcu_mem_obj)
#define VCU_MVA_FREE		_IOWR('v', 2, struct vcu_mem_obj)
#define VCU_CACHE_FLUSH_ALL	_IOWR('v', 3, struct vcu_mem_obj)
#define VCU_CACHE_FLUSH_BUFF	_IOWR('v', 4, struct vcu_mem_obj)
#define VCU_CACHE_INVALIDATE_BUFF _IOWR('v', 5, struct vcu_mem_obj)
#define VCU_PA_ALLOCATION	_IOWR('v', 6, struct vcu_mem_obj)
#define VCU_PA_FREE		_IOWR('v', 7, struct vcu_mem_obj)
#define VCU_GCE_SET_CMD_FLUSH	_IOW('v', 8, struct vcu_gce_cmdq_obj)
#define VCU_GCE_WAIT_CALLBACK	_IOW('v', 9, struct vcu_gce_obj)
#define VCU_GET_OBJECT		_IOWR('v', 10, struct vcu_share_obj)
#define VCU_GET_LOG_OBJECT	_IOW('v', 11, struct vcu_log_obj)

/*
 * Not in the BSP: the codec buffers. The BSP kernel installed the buffers'
 * ION fds into the daemon's file table from the codec driver's context; here
 * the codec driver puts a cookie where the daemon expects the fd, and the
 * daemon's ION calls (a small library, device/amazon/onyx/vcu-ion-shim)
 * exchange it for a dma-buf fd and the buffer's device address with this
 * ioctl, in the daemon's own context. The encoder's messages hold fds in 16
 * bits, so cookies are positive 16-bit values the daemon's fds do not reach
 * (VCU_BUF_COOKIE plus a 14-bit counter; it keeps a few dozen fds open).
 */
struct vcu_buffer_obj {
	__u32 cookie;		/* in */
	__s32 fd;		/* out: O_CLOEXEC dma-buf fd */
	__u64 iova;		/* out: device address */
	__u64 size;		/* out: dma-buf size */
};

#define VCU_GET_BUFFER		_IOWR('v', 64, struct vcu_buffer_obj)
#define VCU_BUF_COOKIE		0x4000U
#define VCU_BUF_COOKIE_MASK	0x3fffU

/*
 * mmap offsets: the codec register windows (the reg entries, in order), the
 * shared memory (where the daemon keeps the codec instances the kernel reads
 * through mtk_vcu_mapping_dm_addr()), the buffers of VCU_MVA_ALLOCATION by
 * device address, and the page of the last VCU_PA_ALLOCATION by physical
 * address.
 */
#define VCU_MAP_REG_VDEC	0x70000000UL
#define VCU_MAP_REG_VENC	0x71000000UL
#define VCU_MAP_REG_VENC_LT	0x72000000UL
#define VCU_SHMEM_SIZE		0x150000UL
#define VCU_MAP_SHMEM_ALLOC	0x80000000UL
#define VCU_MAP_SHMEM_COMMIT	0x88000000UL
#define VCU_MAP_MM		0x90000000UL
#define VCU_MAP_MM_CACHEABLE	0x190000000UL
#define VCU_MAP_MM_END		0x290000000UL

#define VCU_MVA_MAX_SIZE	SZ_128M
#define VCU_MVA_MAX_COUNT	512

/* ---- Driver state ---- */

#define VCU_IPI_TIMEOUT		msecs_to_jiffies(40000)
#define VCU_REG_NUM		3

static const unsigned long vcu_map_reg[VCU_REG_NUM] = {
	VCU_MAP_REG_VDEC, VCU_MAP_REG_VENC, VCU_MAP_REG_VENC_LT,
};

struct mtk_vcu_ipi_desc {
	mtk_vcu_ipi_handler handler;
	const char *name;
	void *priv;
};

/* One per codec: a message channel to the daemon and a GCE thread. */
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

	struct cmdq_client *gce;
	u8 gce_shift_pa;
	struct mutex gce_lock;
	unsigned int gce_jobs;	/* submitted, not yet finished */
	atomic_t gce_done;	/* finished, not yet waited for */
	wait_queue_head_t gce_wq;
	void (*prepare)(void *priv);
	void (*unprepare)(void *priv);
	void *hook_priv;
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
	struct device *gce_dev;		/* the GCE, for VCU_PA_ALLOCATION */
	int gce_event[VCU_GCE_EVENT_MAX];

	struct vcu_log_obj *log;
	bool log_pending;
	wait_queue_head_t log_wq;

	struct mutex lent_lock;
	struct list_head lent;		/* struct mtk_vcu_lent */
	u32 next_cookie;
};

/* A codec buffer lent to the daemon (mtk_vcu_buf_lend()). */
struct mtk_vcu_lent {
	struct list_head list;
	enum mtk_vcu_codec codec;
	u32 cookie;
	struct dma_buf *dbuf;
	dma_addr_t iova;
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
	struct list_head pa;		/* VCU_PA_ALLOCATION */
	phys_addr_t map_pa;		/* to map on the next mmap, or 0 */
	bool map_pa_pending;
};

struct mtk_vcu_gce_job {
	struct mtk_vcu_chan *chan;
	struct cmdq_pkt pkt;
	struct work_struct work;
	int sta;
};

static enum mtk_vcu_codec mtk_vcu_ipi_codec(int id)
{
	return id < MTK_VCU_IPI_VENC_COMMON ? MTK_VCU_VDEC : MTK_VCU_VENC;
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
void *mtk_vcu_mapping_dm_addr(struct platform_device *pdev, u32 daemon_addr)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	unsigned long base = READ_ONCE(vcu->shmem_uaddr);
	unsigned long off = (unsigned long)daemon_addr - base;

	if (!daemon_addr || !base || off >= VCU_SHMEM_SIZE) {
		dev_dbg(vcu->dev, "bad daemon address %#x\n", daemon_addr);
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

void mtk_vcu_set_gce_hooks(struct platform_device *pdev,
			   enum mtk_vcu_codec codec,
			   void (*prepare)(void *priv),
			   void (*unprepare)(void *priv), void *priv)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);
	struct mtk_vcu_chan *chan = &vcu->chan[codec];

	mutex_lock(&chan->gce_lock);
	chan->prepare = prepare;
	chan->unprepare = unprepare;
	chan->hook_priv = priv;
	mutex_unlock(&chan->gce_lock);
}
EXPORT_SYMBOL_GPL(mtk_vcu_set_gce_hooks);

/* A cookie no lent buffer holds (they are few: those of one message each). */
static u32 mtk_vcu_next_cookie(struct mtk_vcu *vcu)
{
	struct mtk_vcu_lent *lent;
	u32 cookie;
	bool used;

	lockdep_assert_held(&vcu->lent_lock);
	do {
		vcu->next_cookie = (vcu->next_cookie + 1) & VCU_BUF_COOKIE_MASK;
		cookie = VCU_BUF_COOKIE | vcu->next_cookie;
		used = false;
		list_for_each_entry(lent, &vcu->lent, list)
			used |= lent->cookie == cookie;
	} while (used);
	return cookie;
}

int mtk_vcu_buf_lend(struct platform_device *pdev, enum mtk_vcu_codec codec,
		     struct dma_buf *dbuf, dma_addr_t iova, u32 *cookie)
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

	mutex_lock(&vcu->lent_lock);
	lent->cookie = mtk_vcu_next_cookie(vcu);
	list_add_tail(&lent->list, &vcu->lent);
	mutex_unlock(&vcu->lent_lock);

	*cookie = lent->cookie;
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
		wake_up_all(&chan->gce_wq);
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

/* The daemon exchanges a cookie for a lent buffer's dma-buf fd. */
static int mtk_vcu_get_buffer(struct mtk_vcu *vcu, void __user *arg)
{
	struct vcu_buffer_obj obj;
	struct mtk_vcu_lent *lent;
	struct dma_buf *dbuf = NULL;
	int fd;

	if (copy_from_user(&obj, arg, sizeof(obj)))
		return -EFAULT;

	mutex_lock(&vcu->lent_lock);
	list_for_each_entry(lent, &vcu->lent, list) {
		if (lent->cookie == obj.cookie) {
			dbuf = lent->dbuf;
			get_dma_buf(dbuf);
			obj.iova = lent->iova;
			obj.size = dbuf->size;
			break;
		}
	}
	mutex_unlock(&vcu->lent_lock);
	if (!dbuf) {
		dev_dbg(vcu->dev, "no buffer %#x\n", obj.cookie);
		return -ENOENT;
	}

	fd = dma_buf_fd(dbuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dbuf);
		return fd;
	}
	obj.fd = fd;
	if (copy_to_user(arg, &obj, sizeof(obj))) {
		/* The fd is installed; the daemon closes what it does not know. */
		return -EFAULT;
	}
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
	mem->pa = 0;
	mem->va = mtk_vcu_cookie(buf->va);
	return 0;
}

static struct mtk_vcu_buf *mtk_vcu_find_mva(struct mtk_vcu_file *f, u32 iova)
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
		dev_info(f->vcu->dev, "cannot free iova %#x len %#x\n",
			 mem->iova, mem->len);
		return -EINVAL;
	}
	list_del(&buf->list);
	f->mva_count--;
	mutex_unlock(&f->lock);

	dma_free_coherent(f->vcu->dev, buf->size, buf->va, buf->dma);
	kfree(buf);
	memset(mem, 0, sizeof(*mem));
	return 0;
}

/* A page for GCE command data, which the GCE reads by physical address. */
static int mtk_vcu_pa_alloc(struct mtk_vcu_file *f, struct vcu_mem_obj *mem)
{
	struct device *gce = f->vcu->gce_dev;
	struct mtk_vcu_buf *buf;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf->size = PAGE_SIZE;
	buf->va = dma_alloc_coherent(gce, buf->size, &buf->dma, GFP_KERNEL);
	if (!buf->va) {
		kfree(buf);
		return -ENOMEM;
	}

	mutex_lock(&f->lock);
	list_add_tail(&buf->list, &f->pa);
	f->map_pa = buf->dma;
	f->map_pa_pending = true;
	mutex_unlock(&f->lock);

	mem->iova = 0;
	mem->pa = buf->dma;
	mem->va = mtk_vcu_cookie(buf->va);
	return 0;
}

static struct mtk_vcu_buf *mtk_vcu_find_pa(struct mtk_vcu_file *f, u64 addr,
					   u64 len)
{
	struct mtk_vcu_buf *buf;

	lockdep_assert_held(&f->lock);
	list_for_each_entry(buf, &f->pa, list)
		if (addr >= buf->dma && addr + len <= buf->dma + buf->size)
			return buf;
	return NULL;
}

static int mtk_vcu_pa_free(struct mtk_vcu_file *f, struct vcu_mem_obj *mem)
{
	struct mtk_vcu_buf *buf;

	mutex_lock(&f->lock);
	buf = mtk_vcu_find_pa(f, mem->pa, 1);
	if (!buf || buf->dma != mem->pa) {
		mutex_unlock(&f->lock);
		return -EINVAL;
	}
	list_del(&buf->list);
	mutex_unlock(&f->lock);

	dma_free_coherent(f->vcu->gce_dev, buf->size, buf->va, buf->dma);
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
	list_for_each_entry_safe(buf, tmp, &f->pa, list) {
		dma_free_coherent(f->vcu->gce_dev, buf->size, buf->va, buf->dma);
		kfree(buf);
	}
}

static int mtk_vcu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct mtk_vcu_file *f = file->private_data;
	struct mtk_vcu *vcu = f->vcu;
	unsigned long len = vma->vm_end - vma->vm_start;
	u64 off = (u64)vma->vm_pgoff << PAGE_SHIFT;
	struct mtk_vcu_buf *buf;
	int i, ret;

	/* Right after VCU_PA_ALLOCATION, the offset is that page's address. */
	mutex_lock(&f->lock);
	if (f->map_pa_pending) {
		f->map_pa_pending = false;
		buf = mtk_vcu_find_pa(f, off, len);
		if (!buf || off != buf->dma) {
			mutex_unlock(&f->lock);
			dev_info(vcu->dev, "cannot map pa %#llx\n", off);
			return -EINVAL;
		}
		vma->vm_pgoff = 0;
		ret = dma_mmap_coherent(vcu->gce_dev, vma, buf->va, buf->dma,
					buf->size);
		mutex_unlock(&f->lock);
		return ret;
	}
	mutex_unlock(&f->lock);

	for (i = 0; i < VCU_REG_NUM; i++) {
		if (off == vcu_map_reg[i] && len <= resource_size(vcu->reg[i])) {
			vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
			vma->vm_pgoff = 0;
			return vm_iomap_memory(vma, vcu->reg[i]->start, len);
		}
	}

	/* Both windows map the whole shared memory from its start. */
	if (off >= VCU_MAP_SHMEM_ALLOC && off + len <= VCU_MAP_SHMEM_COMMIT &&
	    off + len <= VCU_MAP_SHMEM_ALLOC + VCU_SHMEM_SIZE)
		return remap_vmalloc_range(vma, vcu->shmem, 0);
	if (off >= VCU_MAP_SHMEM_COMMIT &&
	    off + len <= VCU_MAP_SHMEM_COMMIT + VCU_SHMEM_SIZE) {
		ret = remap_vmalloc_range(vma, vcu->shmem, 0);
		if (!ret)
			WRITE_ONCE(vcu->shmem_uaddr, vma->vm_start);
		return ret;
	}

	if (off >= VCU_MAP_MM && off < VCU_MAP_MM_END) {
		u64 iova = off - (off >= VCU_MAP_MM_CACHEABLE ?
				  VCU_MAP_MM_CACHEABLE : VCU_MAP_MM);

		mutex_lock(&f->lock);
		buf = mtk_vcu_find_mva(f, iova);
		if (!buf || len > buf->size) {
			mutex_unlock(&f->lock);
			return -EINVAL;
		}
		vma->vm_pgoff = 0;
		ret = dma_mmap_coherent(vcu->dev, vma, buf->va, buf->dma,
					buf->size);
		mutex_unlock(&f->lock);
		return ret;
	}

	dev_dbg(vcu->dev, "bad mmap offset %#llx len %#lx\n", off, len);
	return -EINVAL;
}

/* ---- GCE command buffers ---- */

static bool mtk_vcu_in_regs(struct mtk_vcu *vcu, u64 addr)
{
	int i;

	for (i = 0; i < VCU_REG_NUM; i++)
		if (addr >= vcu->reg[i]->start && addr + 4 <= vcu->reg[i]->end + 1)
			return true;
	return false;
}

static int mtk_vcu_gce_cmd(struct mtk_vcu_file *f, struct cmdq_pkt *pkt,
			   u8 cmd, u64 addr, u64 data, u32 mask)
{
	struct mtk_vcu *vcu = f->vcu;
	int ret;

	switch (cmd) {
	case VCU_GCE_READ:
		if (!mtk_vcu_in_regs(vcu, addr))
			break;
		ret = cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_HIGH(addr));
		if (ret)
			return ret;
		return cmdq_pkt_read_s(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_LOW(addr),
				       CMDQ_THR_SPR_IDX1);
	case VCU_GCE_WRITE:
		if (!mtk_vcu_in_regs(vcu, addr))
			break;
		ret = cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_HIGH(addr));
		if (ret)
			return ret;
		if (mask == GENMASK(31, 0))
			return cmdq_pkt_write_s_value(pkt, CMDQ_THR_SPR_IDX0,
						      CMDQ_ADDR_LOW(addr), data);
		return cmdq_pkt_write_s_mask_value(pkt, CMDQ_THR_SPR_IDX0,
						   CMDQ_ADDR_LOW(addr), data, mask);
	case VCU_GCE_POLL_REG:
		if (!mtk_vcu_in_regs(vcu, addr))
			break;
		return cmdq_pkt_poll_addr(pkt, addr, data, mask);
	case VCU_GCE_WAIT_EVENT:
		if (data >= VCU_GCE_EVENT_MAX || vcu->gce_event[data] < 0)
			break;
		return cmdq_pkt_wfe(pkt, vcu->gce_event[data], true);
	case VCU_GCE_MEM_MV:
		mutex_lock(&f->lock);
		ret = (mtk_vcu_in_regs(vcu, addr) || mtk_vcu_find_pa(f, addr, 4)) &&
		      mtk_vcu_find_pa(f, data, 4);
		mutex_unlock(&f->lock);
		if (!ret)
			break;
		return cmdq_pkt_mem_move(pkt, addr, data);
	default:
		break;
	}
	dev_info(vcu->dev, "rejected gce command %u addr %#llx data %#llx\n",
		 cmd, addr, data);
	return -EINVAL;
}

static void mtk_vcu_gce_finish(struct work_struct *work)
{
	struct mtk_vcu_gce_job *job = container_of(work, struct mtk_vcu_gce_job, work);
	struct mtk_vcu_chan *chan = job->chan;

	if (job->sta)
		dev_err(chan->vcu->dev, "gce %d: error %d\n", chan->codec, job->sta);
	cmdq_pkt_destroy(chan->gce, &job->pkt);
	kfree(job);

	mutex_lock(&chan->gce_lock);
	if (!--chan->gce_jobs && chan->unprepare)
		chan->unprepare(chan->hook_priv);
	mutex_unlock(&chan->gce_lock);
	wake_up_all(&chan->gce_wq);
}

static void mtk_vcu_gce_done(struct mbox_client *cl, void *mssg)
{
	struct cmdq_cb_data *data = mssg;
	struct mtk_vcu_gce_job *job = container_of(data->pkt, struct mtk_vcu_gce_job, pkt);
	struct mtk_vcu_chan *chan = job->chan;

	job->sta = data->sta;
	atomic_inc(&chan->gce_done);
	wake_up_all(&chan->gce_wq);
	queue_work(system_wq, &job->work);
}

static int mtk_vcu_gce_flush(struct mtk_vcu_file *f, void __user *arg)
{
	struct mtk_vcu *vcu = f->vcu;
	struct vcu_gce_cmdq_obj obj;
	struct vcu_gce_cmds *cmds;
	struct mtk_vcu_gce_job *job;
	struct mtk_vcu_chan *chan;
	struct device *mbox_dev;
	u32 i;
	int ret;

	if (copy_from_user(&obj, arg, sizeof(obj)))
		return -EFAULT;
	chan = &vcu->chan[obj.codec_type ? MTK_VCU_VDEC : MTK_VCU_VENC];
	if (!chan->gce)
		return -ENODEV;

	cmds = kvmalloc(sizeof(*cmds), GFP_KERNEL);
	if (!cmds)
		return -ENOMEM;
	if (copy_from_user(cmds, u64_to_user_ptr(obj.cmds_user_ptr), sizeof(*cmds))) {
		ret = -EFAULT;
		goto free_cmds;
	}
	if (cmds->cmd_cnt > VCU_GCE_CMD_MAX) {
		ret = -EINVAL;
		goto free_cmds;
	}

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job) {
		ret = -ENOMEM;
		goto free_cmds;
	}
	job->chan = chan;
	INIT_WORK(&job->work, mtk_vcu_gce_finish);
	/* At most 6 instructions a command, the event clears and the end. */
	ret = cmdq_pkt_create(chan->gce, &job->pkt,
			      (cmds->cmd_cnt * 6 + VCU_GCE_EVENT_MAX + 4) *
			      CMDQ_INST_SIZE);
	if (ret)
		goto free_job;

	for (i = 0; i < VCU_GCE_EVENT_MAX && !ret; i++)
		if (vcu->gce_event[i] >= 0)
			ret = cmdq_pkt_clear_event(&job->pkt, vcu->gce_event[i]);
	for (i = 0; i < cmds->cmd_cnt && !ret; i++)
		ret = mtk_vcu_gce_cmd(f, &job->pkt, cmds->cmd[i], cmds->addr[i],
				      cmds->data[i], cmds->mask[i]);
	if (!ret)
		ret = cmdq_pkt_eoc(&job->pkt);
	if (!ret)
		ret = cmdq_pkt_jump_rel(&job->pkt, CMDQ_INST_SIZE, chan->gce_shift_pa);
	if (ret)
		goto destroy;

	mutex_lock(&chan->gce_lock);
	if (!chan->gce_jobs++ && chan->prepare)
		chan->prepare(chan->hook_priv);
	mutex_unlock(&chan->gce_lock);

	mbox_dev = chan->gce->chan->mbox->dev;
	dma_sync_single_for_device(mbox_dev, job->pkt.pa_base,
				   job->pkt.cmd_buf_size, DMA_TO_DEVICE);
	ret = mbox_send_message(chan->gce->chan, &job->pkt);
	if (ret < 0) {
		dev_err(vcu->dev, "gce %d: cannot send (%d)\n", chan->codec, ret);
		mutex_lock(&chan->gce_lock);
		if (!--chan->gce_jobs && chan->unprepare)
			chan->unprepare(chan->hook_priv);
		mutex_unlock(&chan->gce_lock);
		goto destroy;
	}
	mbox_client_txdone(chan->gce->chan, 0);
	kvfree(cmds);
	return 0;

destroy:
	cmdq_pkt_destroy(chan->gce, &job->pkt);
free_job:
	kfree(job);
free_cmds:
	kvfree(cmds);
	return ret;
}

static int mtk_vcu_gce_wait(struct mtk_vcu *vcu, void __user *arg)
{
	struct vcu_gce_obj obj;
	struct mtk_vcu_chan *chan;
	int ret;

	if (copy_from_user(&obj, arg, sizeof(obj)))
		return -EFAULT;
	chan = &vcu->chan[obj.codec_type ? MTK_VCU_VDEC : MTK_VCU_VENC];

	ret = wait_event_interruptible(chan->gce_wq,
				       atomic_add_unless(&chan->gce_done, -1, 0) ||
				       READ_ONCE(vcu->abort));
	if (ret)
		return ret;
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
	INIT_LIST_HEAD(&f->pa);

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
	int i;

	mutex_lock(&vcu->lock);
	if (!--vcu->open_cnt) {
		mtk_vcu_abort(vcu);
		put_pid(vcu->daemon);
		vcu->daemon = NULL;
	}
	mutex_unlock(&vcu->lock);

	/* The GCE may still read this file's pages. */
	for (i = 0; i < MTK_VCU_CODEC_MAX; i++)
		wait_event_timeout(vcu->chan[i].gce_wq, !READ_ONCE(vcu->chan[i].gce_jobs),
				   msecs_to_jiffies(1000));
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
	case VCU_GCE_SET_CMD_FLUSH:
		return mtk_vcu_gce_flush(f, uarg);
	case VCU_GCE_WAIT_CALLBACK:
		return mtk_vcu_gce_wait(vcu, uarg);
	case VCU_GET_BUFFER:
		return mtk_vcu_get_buffer(vcu, uarg);
	case VCU_CACHE_FLUSH_ALL:
		/* The buffers are coherent. */
		return 0;
	case VCU_MVA_ALLOCATION:
	case VCU_MVA_FREE:
	case VCU_PA_ALLOCATION:
	case VCU_PA_FREE:
	case VCU_CACHE_FLUSH_BUFF:
	case VCU_CACHE_INVALIDATE_BUFF:
		break;
	default:
		dev_dbg(vcu->dev, "unknown ioctl %#x\n", cmd);
		return -ENOTTY;
	}

	if (copy_from_user(&mem, uarg, sizeof(mem)))
		return -EFAULT;
	switch (cmd) {
	case VCU_MVA_ALLOCATION:
		ret = mtk_vcu_mva_alloc(f, &mem);
		break;
	case VCU_MVA_FREE:
		ret = mtk_vcu_mva_free(f, &mem);
		break;
	case VCU_PA_ALLOCATION:
		ret = mtk_vcu_pa_alloc(f, &mem);
		break;
	case VCU_PA_FREE:
		ret = mtk_vcu_pa_free(f, &mem);
		break;
	default:
		/* The buffers are coherent. */
		ret = 0;
		break;
	}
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
	.compat_ioctl = compat_ptr_ioctl,
	.mmap = mtk_vcu_mmap,
};

/* ---- Probe ---- */

static int mtk_vcu_init_gce(struct mtk_vcu *vcu)
{
	struct device *dev = vcu->dev;
	int i, n;

	for (i = 0; i < VCU_GCE_EVENT_MAX; i++)
		vcu->gce_event[i] = -1;
	n = of_property_count_u32_elems(dev->of_node, "mediatek,gce-events");
	if (n > VCU_GCE_EVENT_MAX)
		return dev_err_probe(dev, -EINVAL, "too many mediatek,gce-events\n");
	for (i = 0; i < n; i++) {
		u32 ev;

		of_property_read_u32_index(dev->of_node, "mediatek,gce-events", i, &ev);
		vcu->gce_event[i] = ev;
	}

	for (i = 0; i < MTK_VCU_CODEC_MAX; i++) {
		struct mtk_vcu_chan *chan = &vcu->chan[i];

		chan->gce = cmdq_mbox_create(dev, i);
		if (IS_ERR(chan->gce))
			return dev_err_probe(dev, PTR_ERR(chan->gce),
					     "no gce thread %d\n", i);
		chan->gce->client.rx_callback = mtk_vcu_gce_done;
		chan->gce_shift_pa = cmdq_get_shift_pa(chan->gce->chan);
	}
	vcu->gce_dev = vcu->chan[MTK_VCU_VDEC].gce->chan->mbox->dev;
	return 0;
}

static void mtk_vcu_destroy_gce(struct mtk_vcu *vcu)
{
	int i;

	for (i = 0; i < MTK_VCU_CODEC_MAX; i++)
		if (!IS_ERR_OR_NULL(vcu->chan[i].gce))
			cmdq_mbox_destroy(vcu->chan[i].gce);
}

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
		mutex_init(&chan->gce_lock);
		atomic_set(&chan->gce_done, 0);
		init_waitqueue_head(&chan->gce_wq);
	}

	ret = mtk_vcu_init_gce(vcu);
	if (ret)
		goto err;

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
err:
	mtk_vcu_destroy_gce(vcu);
	vfree(vcu->shmem);
	return ret;
}

static void mtk_vcu_remove(struct platform_device *pdev)
{
	struct mtk_vcu *vcu = platform_get_drvdata(pdev);

	misc_deregister(&vcu->misc);
	platform_set_drvdata(pdev, NULL);
	mtk_vcu_destroy_gce(vcu);
	vfree(vcu->shmem);
}

static int mtk_vcu_suspend(struct device *dev)
{
	struct mtk_vcu *vcu = dev_get_drvdata(dev);
	int i;

	/* The daemon is frozen; it must not be in the middle of a frame. */
	for (i = 0; i < MTK_VCU_CODEC_MAX; i++)
		if (READ_ONCE(vcu->chan[i].gce_jobs) ||
		    mutex_is_locked(&vcu->chan[i].send_lock))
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

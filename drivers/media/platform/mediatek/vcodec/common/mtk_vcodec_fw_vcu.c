// SPDX-License-Identifier: GPL-2.0
/*
 * The VCU (a userspace daemon, see drivers/media/platform/mediatek/vcu) as
 * the codec firmware of MT8167/MT8168/MT8365-class SoCs.
 *
 * Unlike a VPU or SCP, the daemon also sends requests of its own on an
 * instance's channel ("wait for the decode-done interrupt"), so the codec
 * layers built for it (decoder/vdec/vdec_vcu_if.c) use the IPI interface of
 * mtk_vcu.h directly, whose handlers tell those requests from answers. The
 * firmware operations here cover what the generic code needs.
 */

#include "../decoder/mtk_vcodec_dec.h"
#include "../decoder/mtk_vcodec_dec_drv.h"
#include "../encoder/mtk_vcodec_enc_drv.h"
#include "mtk_vcodec_fw_priv.h"

static int mtk_vcodec_vcu_load_firmware(struct mtk_vcodec_fw *fw)
{
	/* The daemon "loads" itself: the system starts it. */
	if (!mtk_vcu_running(fw->pdev)) {
		dev_err(&fw->pdev->dev, "the codec daemon (vpud) is not running\n");
		return -EAGAIN;
	}
	return 0;
}

/*
 * The daemon's capability bits have the BSP's meanings; keep the ones that
 * mean the same here (the others select hardware these SoCs do not have).
 */
static unsigned int mtk_vcodec_vcu_get_vdec_capa(struct mtk_vcodec_fw *fw)
{
	return mtk_vcu_get_vdec_hw_capa(fw->pdev) & VCODEC_CAPABILITY_4K_DISABLED;
}

static unsigned int mtk_vcodec_vcu_get_venc_capa(struct mtk_vcodec_fw *fw)
{
	return 0;
}

static void *mtk_vcodec_vcu_map_dm_addr(struct mtk_vcodec_fw *fw, u32 addr)
{
	return mtk_vcu_mapping_dm_addr(fw->pdev, addr);
}

static int mtk_vcodec_vcu_ipi_register(struct mtk_vcodec_fw *fw, int id,
				       mtk_vcodec_ipi_handler handler,
				       const char *name, void *priv)
{
	return -EOPNOTSUPP;
}

static int mtk_vcodec_vcu_ipi_send(struct mtk_vcodec_fw *fw, int id, void *buf,
				   unsigned int len, unsigned int wait)
{
	return -EOPNOTSUPP;
}

static void mtk_vcodec_vcu_release(struct mtk_vcodec_fw *fw)
{
	enum mtk_vcu_codec codec = fw->fw_use == ENCODER ? MTK_VCU_VENC : MTK_VCU_VDEC;

	mtk_vcu_set_abort_handler(fw->pdev, codec, NULL, NULL);
	put_device(&fw->pdev->dev);
}

/* The daemon has exited: the open instances cannot go on. */
static void mtk_vcodec_vcu_abort_dec(void *priv)
{
	struct mtk_vcodec_dec_dev *dev = priv;
	struct mtk_vcodec_dec_ctx *ctx;
	unsigned long flags;

	dev_err(&dev->plat_dev->dev, "the codec daemon stopped\n");
	spin_lock_irqsave(&dev->dev_ctx_lock, flags);
	list_for_each_entry(ctx, &dev->ctx_list, list)
		ctx->state = MTK_STATE_ABORT;
	spin_unlock_irqrestore(&dev->dev_ctx_lock, flags);
}

static void mtk_vcodec_vcu_abort_enc(void *priv)
{
	struct mtk_vcodec_enc_dev *dev = priv;
	struct mtk_vcodec_enc_ctx *ctx;
	unsigned long flags;

	dev_err(&dev->plat_dev->dev, "the codec daemon stopped\n");
	spin_lock_irqsave(&dev->dev_ctx_lock, flags);
	list_for_each_entry(ctx, &dev->ctx_list, list)
		ctx->state = MTK_STATE_ABORT;
	spin_unlock_irqrestore(&dev->dev_ctx_lock, flags);
}

static const struct mtk_vcodec_fw_ops mtk_vcodec_vcu_msg = {
	.load_firmware = mtk_vcodec_vcu_load_firmware,
	.get_vdec_capa = mtk_vcodec_vcu_get_vdec_capa,
	.get_venc_capa = mtk_vcodec_vcu_get_venc_capa,
	.map_dm_addr = mtk_vcodec_vcu_map_dm_addr,
	.ipi_register = mtk_vcodec_vcu_ipi_register,
	.ipi_send = mtk_vcodec_vcu_ipi_send,
	.release = mtk_vcodec_vcu_release,
};

struct mtk_vcodec_fw *mtk_vcodec_fw_vcu_init(void *priv, enum mtk_vcodec_fw_use fw_use)
{
	struct platform_device *plat_dev, *fw_pdev;
	struct mtk_vcodec_fw *fw;

	if (fw_use == ENCODER)
		plat_dev = ((struct mtk_vcodec_enc_dev *)priv)->plat_dev;
	else if (fw_use == DECODER)
		plat_dev = ((struct mtk_vcodec_dec_dev *)priv)->plat_dev;
	else
		return ERR_PTR(-EINVAL);

	fw_pdev = mtk_vcu_get_plat_device(plat_dev);
	if (!fw_pdev)
		return ERR_PTR(-EPROBE_DEFER);

	fw = devm_kzalloc(&plat_dev->dev, sizeof(*fw), GFP_KERNEL);
	if (!fw) {
		put_device(&fw_pdev->dev);
		return ERR_PTR(-ENOMEM);
	}
	fw->type = VCU;
	fw->ops = &mtk_vcodec_vcu_msg;
	fw->pdev = fw_pdev;
	fw->fw_use = fw_use;

	if (fw_use == ENCODER)
		mtk_vcu_set_abort_handler(fw_pdev, MTK_VCU_VENC,
					  mtk_vcodec_vcu_abort_enc, priv);
	else
		mtk_vcu_set_abort_handler(fw_pdev, MTK_VCU_VDEC,
					  mtk_vcodec_vcu_abort_dec, priv);
	return fw;
}

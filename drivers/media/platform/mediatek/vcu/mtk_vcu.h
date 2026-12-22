/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek Video Communication Unit (VCU): the in-kernel interface the video
 * codec drivers use to talk to the codec "firmware", which on
 * MT8167/MT8168/MT8365-class SoCs is a userspace daemon (vpud) instead of a
 * microcontroller. See mtk_vcu.c.
 */
#ifndef MTK_VCU_H
#define MTK_VCU_H

#include <linux/platform_device.h>
#include <linux/types.h>

struct dma_buf;

/*
 * IPI channel ids. The values are part of the daemon's binary interface and
 * must not change.
 */
enum mtk_vcu_ipi_id {
	MTK_VCU_IPI_INIT = 0,
	MTK_VCU_IPI_VDEC_H264 = 1,
	MTK_VCU_IPI_VDEC_H265 = 2,
	MTK_VCU_IPI_VDEC_VP8 = 3,
	MTK_VCU_IPI_VDEC_VP9 = 4,
	MTK_VCU_IPI_VDEC_MPEG4 = 5,
	MTK_VCU_IPI_VDEC_MPEG12 = 7,
	MTK_VCU_IPI_VENC_H264 = 11,
	MTK_VCU_IPI_VENC_VP8 = 12,
	MTK_VCU_IPI_VENC_H265 = 21,
	MTK_VCU_IPI_VENC_HYBRID_H264 = 25,
	MTK_VCU_IPI_MAX = 50,
};

/* The daemon serves the decoders and the encoders on separate threads. */
enum mtk_vcu_codec {
	MTK_VCU_VDEC = 0,
	MTK_VCU_VENC,
	MTK_VCU_CODEC_MAX
};

/*
 * Called in the daemon's context for each message it sends on @id. Return 0
 * when the message answers the request sent with mtk_vcu_ipi_send() (which
 * then returns), or 1 when it is a request of the daemon's own (for example
 * "wait for the decode-done interrupt"); the handler may change @data, which
 * is copied back to the daemon.
 */
typedef int (*mtk_vcu_ipi_handler)(void *data, unsigned int len, void *priv);

struct platform_device *mtk_vcu_get_plat_device(struct platform_device *pdev);
int mtk_vcu_ipi_register(struct platform_device *pdev, enum mtk_vcu_ipi_id id,
			 mtk_vcu_ipi_handler handler, const char *name,
			 void *priv);
int mtk_vcu_ipi_send(struct platform_device *pdev, enum mtk_vcu_ipi_id id,
		     void *buf, unsigned int len, void *priv);
void *mtk_vcu_mapping_dm_addr(struct platform_device *pdev, u64 daemon_addr);
bool mtk_vcu_running(struct platform_device *pdev);
unsigned int mtk_vcu_get_vdec_hw_capa(struct platform_device *pdev);
unsigned int mtk_vcu_get_venc_hw_capa(struct platform_device *pdev);
const char *mtk_vcu_get_fw_version(struct platform_device *pdev);

/*
 * @abort runs when the daemon exits or stops answering: pending and later
 * mtk_vcu_ipi_send() calls fail with -EIO until it starts again.
 */
void mtk_vcu_set_abort_handler(struct platform_device *pdev,
			       enum mtk_vcu_codec codec,
			       void (*abort)(void *priv), void *priv);

/*
 * Lends a codec buffer (a bitstream or a frame) to the daemon for the
 * message the codec driver sends next. The daemon gets the buffer's address
 * on the codec's IOMMU, @iova, in the message and maps the buffer by it when
 * it needs to read or write it itself. @owner stands for the codec instance
 * (see mtk_vcu_buf_forget()). The VCU holds a reference to @dbuf
 * until mtk_vcu_buf_return_all(), which the codec driver calls once the
 * daemon has answered; the daemon's mappings hold their own.
 */
int mtk_vcu_buf_lend(struct platform_device *pdev, enum mtk_vcu_codec codec,
		     struct dma_buf *dbuf, dma_addr_t iova, void *owner);
void mtk_vcu_buf_return_all(struct platform_device *pdev,
			    enum mtk_vcu_codec codec);

/*
 * To be called right before the message that ends the codec instance @owner
 * (as given to mtk_vcu_buf_lend()): the daemon leaves mappings of the
 * instance's buffers behind, the VCU takes them down after that message.
 */
void mtk_vcu_buf_forget(struct platform_device *pdev, void *owner);

#endif /* MTK_VCU_H */

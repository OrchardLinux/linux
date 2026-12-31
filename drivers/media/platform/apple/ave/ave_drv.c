// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple T8010 (A10) video encoder, AVE2, as a V4L2 stateful H.264 and HEVC
 * encoder.
 *
 * The encoder core is driven by Apple's firmware on a 32-bit ARM CPU of its
 * own (iOS's AppleAVE2 kext carries it; "apple/ave-t8010.bin" here). The AP
 * boots the CPU, talks to it over rings in shared memory (the protocol of the
 * H9 camera ISP's firmware) and hands it, per stream, the encoding parameters
 * and the SPS/PPS and slice header bits, which iOS's kext and user-space
 * encoder build; per picture, the frame, the references and the output
 * buffer. ave_hw.c does that, ave_v4l2.c the V4L2 side.
 */

#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include "ave.h"

static int ave_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ave_dev *ave;
	int ret;

	ave = devm_kzalloc(dev, sizeof(*ave), GFP_KERNEL);
	if (!ave)
		return -ENOMEM;
	ave->dev = dev;
	platform_set_drvdata(pdev, ave);
	mutex_init(&ave->lock);

	ret = ave_hw_init(ave, pdev);
	if (ret)
		return ret;
	ret = ave_v4l2_register(ave);
	if (ret) {
		ave_hw_remove(ave);
		return ret;
	}
	return 0;
}

static void ave_remove(struct platform_device *pdev)
{
	struct ave_dev *ave = platform_get_drvdata(pdev);

	ave_v4l2_unregister(ave);
	ave_hw_remove(ave);
}

static bool ave_busy(struct ave_dev *ave)
{
	bool busy;

	spin_lock_irq(&ave->irq_lock);
	busy = ave->running;
	spin_unlock_irq(&ave->irq_lock);
	return busy;
}

static void ave_quiesce(struct ave_dev *ave)
{
	bool busy;

	/*
	 * No new picture, those the firmware has done, then the encoder off.
	 * The mem2mem core waits for the job, which ends with the oldest
	 * picture; the firmware may still have a later one. It finishes, or
	 * the watchdog fails it.
	 */
	v4l2_m2m_suspend(ave->m2m);
	if (read_poll_timeout(ave_busy, busy, !busy, 1000,
			      2 * AVE_TIMEOUT_MS * USEC_PER_MSEC, false, ave))
		dev_warn(ave->dev, "still encoding\n");
	cancel_delayed_work_sync(&ave->watchdog);
	ave_hw_suspend(ave);
}

static void ave_shutdown(struct platform_device *pdev)
{
	ave_quiesce(platform_get_drvdata(pdev));
}

static int ave_suspend(struct device *dev)
{
	ave_quiesce(dev_get_drvdata(dev));
	return 0;
}

static int ave_resume(struct device *dev)
{
	struct ave_dev *ave = dev_get_drvdata(dev);

	v4l2_m2m_resume(ave->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ave_pm_ops, ave_suspend, ave_resume);

static const struct of_device_id ave_of_match[] = {
	{ .compatible = "apple,t7000-ave" },
	{ .compatible = "apple,t7001-ave" },
	{ .compatible = "apple,s8000-ave" },
	{ .compatible = "apple,t8010-ave" },
	{ .compatible = "apple,t8015-ave" },
	{}
};
MODULE_DEVICE_TABLE(of, ave_of_match);

static struct platform_driver ave_driver = {
	.driver = {
		.name = "apple-ave",
		.of_match_table = ave_of_match,
		.pm = pm_sleep_ptr(&ave_pm_ops),
	},
	.probe = ave_probe,
	.remove = ave_remove,
	.shutdown = ave_shutdown,
};
module_platform_driver(ave_driver);

MODULE_DESCRIPTION("Apple video encoder (AVE H7 / H8 / AVE2), V4L2 stateful H.264/HEVC");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_FIRMWARE("apple/ave-t7001.bin");
MODULE_FIRMWARE("apple/ave-s8000.bin");
MODULE_FIRMWARE("apple/ave-t8010.bin");
MODULE_FIRMWARE("apple/ave-t8015.bin");

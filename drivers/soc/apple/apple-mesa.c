// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple Mesa (Touch ID) sensor
 *
 * The sensor sits on its own SPI bus with two switchable supplies.
 * Sensor firmware normally comes from the Secure Enclave. By default this
 * driver checks that the sensor answers from its boot ROM and then switches
 * it off, which keeps it from drawing power while Linux runs.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/spi/spi.h>

/*
 * Get status: four command bytes, three bytes of padding, then the
 * 16-byte reply, all in one full-duplex transfer.
 */
#define MESA_STATUS_LEN		23
#define MESA_STATUS_REPLY	7

/* Power sequencing delays from Apple's device tree, in milliseconds */
#define MESA_ON_1V8_TO_3V0_MS	3
#define MESA_ON_SETTLE_MS	20
#define MESA_OFF_3V0_TO_1V8_MS	4
#define MESA_OFF_SETTLE_MS	6

static bool keep_powered;
module_param(keep_powered, bool, 0444);
MODULE_PARM_DESC(keep_powered, "Keep the identified sensor powered and log interrupt status");

static bool menu_pin_test;
module_param(menu_pin_test, bool, 0444);
MODULE_PARM_DESC(menu_pin_test, "Send one unencrypted menu-pin command (requires keep_powered; ROM replies skipped by default)");

/* ROM command support is unproven; retain the guard unless explicitly testing it. */
static bool menu_pin_bootrom;
module_param(menu_pin_bootrom, bool, 0444);
MODULE_PARM_DESC(menu_pin_bootrom, "Allow menu_pin_test once despite a boot-ROM identification reply");

struct apple_mesa {
	struct spi_device *spi;
	struct regulator *vdd18;
	struct regulator *vdd30;
	struct mutex lock; /* Serializes SPI status reads and the probe command. */
	bool powered;
	bool in_boot_rom;
	struct dentry *dbg;
};

/* GetSerialNumber (AppleMesa handleCMDSync cmd 0): TX the 64 B
 * {0x80,0x70,0x00,0x07} command, then put the sensor in Read Data
 * mode (TX 11 B {0x80,0x13,0x00,0x0b,0,0,0,len LE}), then clock the
 * 27 B reply out (MOSI zero). Serial = reply bytes 9..24.
 * The sensor IRQ stays masked throughout: the driver's status
 * handler would otherwise steal reply clocks.
 */
#define MESA_SERIAL_TXLEN	64
#define MESA_SERIAL_REPLY	27
#define MESA_SERIAL_OFF		9
#define MESA_SERIAL_LEN		16

static int apple_mesa_get_serial(struct apple_mesa *mesa, u8 serial[16])
{
	static const u8 hdr[] = { 0x80, 0x70, 0x00, 0x07 };
	static const u8 readmode[] = { 0x80, 0x13, 0x00, 0x0b,
				       0x00, 0x00, 0x00, 0x1b,
				       0x00, 0x00, 0x00 };
	struct device *dev = &mesa->spi->dev;
	struct spi_transfer xfer = { };
	u8 *buf;
	int ret;

	buf = kzalloc(2 * MESA_SERIAL_TXLEN, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy(buf, hdr, sizeof(hdr));

	/*
	 * Mask the sensor IRQ before taking the lock: disable_irq()
	 * waits for a running threaded handler, and the handler takes
	 * mesa->lock — locking first would deadlock the two against
	 * each other. With the IRQ masked up front, no handler can
	 * be in flight when we proceed.
	 */
	if (mesa->spi->irq > 0)
		disable_irq(mesa->spi->irq);
	mutex_lock(&mesa->lock);
	if (!mesa->powered) {
		ret = -ENODEV;
		goto out_unlock;
	}
	ret = spi_write(mesa->spi, buf, MESA_SERIAL_TXLEN);
	if (ret)
		goto out_unlock;
	msleep(100);
	ret = spi_write(mesa->spi, readmode, sizeof(readmode));
	if (ret)
		goto out_unlock;
	memset(buf, 0, 2 * MESA_SERIAL_TXLEN);
	xfer.tx_buf = buf;
	xfer.rx_buf = buf + MESA_SERIAL_TXLEN;
	xfer.len = MESA_SERIAL_TXLEN;
	ret = spi_sync_transfer(mesa->spi, &xfer, 1);
	if (ret)
		goto out_unlock;

	dev_info(dev, "serial raw rx: %*ph\n", 2 * MESA_SERIAL_TXLEN,
		 buf + MESA_SERIAL_TXLEN);
	/*
	 * Validate before trusting: byte 7 is the ResponseCode
	 * (0 required) and a fused serial is never all-zero, so
	 * either violation means the reply framing missed and the
	 * bytes must not be consumed as a serial.
	 */
	if (buf[MESA_SERIAL_TXLEN + 7]) {
		dev_info(dev, "serial reply ResponseCode %#x, rejecting\n",
			 buf[MESA_SERIAL_TXLEN + 7]);
		ret = -EBADMSG;
		goto out_unlock;
	}
	memcpy(serial, buf + MESA_SERIAL_TXLEN + MESA_SERIAL_OFF,
	       MESA_SERIAL_LEN);
	if (!memchr_inv(serial, 0, MESA_SERIAL_LEN)) {
		dev_info(dev, "serial reply all-zero, rejecting\n");
		ret = -EBADMSG;
		goto out_unlock;
	}
	dev_info(dev, "sensor serial: %*ph\n", MESA_SERIAL_LEN, serial);
	ret = 0;
out_unlock:
	mutex_unlock(&mesa->lock);
	if (mesa->spi->irq > 0)
		enable_irq(mesa->spi->irq);
	kfree(buf);
	return ret;
}

static ssize_t apple_mesa_serial_read(struct file *f, char __user *buf,
				      size_t len, loff_t *off)
{
	struct apple_mesa *mesa = f->private_data;
	u8 serial[MESA_SERIAL_LEN];
	int ret;

	ret = apple_mesa_get_serial(mesa, serial);
	if (ret)
		return ret;
	return simple_read_from_buffer(buf, len, off, serial, sizeof(serial));
}

static const struct file_operations apple_mesa_serial_fops = {
	.read = apple_mesa_serial_read,
	.open = simple_open,
	.owner = THIS_MODULE,
};

static int apple_mesa_power_on(struct apple_mesa *mesa)
{
	int ret;

	ret = regulator_enable(mesa->vdd18);
	if (ret)
		return ret;
	msleep(MESA_ON_1V8_TO_3V0_MS);

	ret = regulator_enable(mesa->vdd30);
	if (ret) {
		regulator_disable(mesa->vdd18);
		return ret;
	}
	msleep(MESA_ON_SETTLE_MS);
	mesa->powered = true;

	return 0;
}

static void apple_mesa_power_off(struct apple_mesa *mesa)
{
	if (!mesa->powered)
		return;

	regulator_disable(mesa->vdd30);
	msleep(MESA_OFF_3V0_TO_1V8_MS);
	regulator_disable(mesa->vdd18);
	msleep(MESA_OFF_SETTLE_MS);
	mesa->powered = false;
}

static void apple_mesa_cleanup(void *data)
{
	apple_mesa_power_off(data);
}

/* Caller serializes status reads and commands with mesa->lock. */
static int apple_mesa_get_status(struct apple_mesa *mesa, u8 *status)
{
	static const u8 cmd[] = { 0x80, 0x10, 0x00, 0x07 };
	struct device *dev = &mesa->spi->dev;
	struct spi_transfer xfer = { };
	const u8 *reply;
	u8 *buf;
	int ret;

	buf = kzalloc(2 * MESA_STATUS_LEN, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy(buf, cmd, sizeof(cmd));

	xfer.tx_buf = buf;
	xfer.rx_buf = buf + MESA_STATUS_LEN;
	xfer.len = MESA_STATUS_LEN;
	ret = spi_sync_transfer(mesa->spi, &xfer, 1);
	if (ret)
		goto out;

	reply = buf + MESA_STATUS_LEN + MESA_STATUS_REPLY;
	if (reply[0] != 0x80 || reply[1] != 0x20 || reply[3] != 0x10) {
		dev_err_ratelimited(dev, "no sensor status: %*ph\n", 16, reply);
		ret = -ENODEV;
		goto out;
	}

	memcpy(status, reply, 16);
out:
	kfree(buf);
	return ret;
}

static irqreturn_t apple_mesa_interrupt(int irq, void *data)
{
	struct apple_mesa *mesa = data;
	u8 status[16];
	int ret;

	mutex_lock(&mesa->lock);
	ret = apple_mesa_get_status(mesa, status);
	mutex_unlock(&mesa->lock);
	if (ret)
		dev_err_ratelimited(&mesa->spi->dev, "interrupt status failed: %d\n", ret);
	else
		dev_info_ratelimited(&mesa->spi->dev, "interrupt status: %*ph\n", 16, status);

	return IRQ_HANDLED;
}

static int apple_mesa_menu_pin_test(struct apple_mesa *mesa)
{
	static const u8 cmd[] = { 0x80, 0x43, 0x00, 0x07, 0x00, 0x00, 0x00 };
	u8 *buf, status[16];
	int ret;

	/* A ROM reply does not establish whether firmware implements this command. */
	if (mesa->in_boot_rom && !menu_pin_bootrom) {
		dev_info(&mesa->spi->dev, "menu-pin test skipped: sensor is in boot ROM\n");
		return 0;
	}
	if (mesa->in_boot_rom)
		dev_info(&mesa->spi->dev, "explicit boot-ROM menu-pin test; support unknown\n");

	buf = kmemdup(cmd, sizeof(cmd), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&mesa->lock);
	dev_info(&mesa->spi->dev, "menu-pin command: %*ph\n", (int)sizeof(cmd), cmd);
	ret = spi_write(mesa->spi, buf, sizeof(cmd));
	if (!ret) {
		/* SPI completion proves transport only, not command acceptance. */
		dev_info(&mesa->spi->dev, "menu-pin command transferred; acceptance unknown\n");
		msleep(20);
		ret = apple_mesa_get_status(mesa, status);
		if (!ret)
			dev_info(&mesa->spi->dev, "post-command status: %*ph\n", 16, status);
	}
	mutex_unlock(&mesa->lock);
	kfree(buf);
	return ret;
}

static int apple_mesa_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct apple_mesa *mesa;
	u8 status[16];
	int ret;

	mesa = devm_kzalloc(dev, sizeof(*mesa), GFP_KERNEL);
	if (!mesa)
		return -ENOMEM;
	mesa->spi = spi;
	mutex_init(&mesa->lock);
	spi_set_drvdata(spi, mesa);
	if (menu_pin_test && !keep_powered)
		return dev_err_probe(dev, -EINVAL, "menu_pin_test requires keep_powered\n");
	if (menu_pin_bootrom && !menu_pin_test)
		return dev_err_probe(dev, -EINVAL, "menu_pin_bootrom requires menu_pin_test\n");

	mesa->vdd18 = devm_regulator_get(dev, "vdd18");
	if (IS_ERR(mesa->vdd18))
		return dev_err_probe(dev, PTR_ERR(mesa->vdd18), "no 1.8 V supply\n");

	mesa->vdd30 = devm_regulator_get(dev, "vdd30");
	if (IS_ERR(mesa->vdd30))
		return dev_err_probe(dev, PTR_ERR(mesa->vdd30), "no 3 V supply\n");

	ret = apple_mesa_power_on(mesa);
	if (ret)
		return dev_err_probe(dev, ret, "power on failed\n");

	ret = devm_add_action_or_reset(dev, apple_mesa_cleanup, mesa);
	if (ret)
		return ret;

	ret = apple_mesa_get_status(mesa, status);
	if (ret)
		return ret;
	mesa->in_boot_rom = !status[7];
	dev_info(dev, "Touch ID sensor %04x%s\n", status[12] | status[13] << 8,
		 mesa->in_boot_rom ? ", in boot ROM" : "");
	if (!keep_powered) {
		apple_mesa_power_off(mesa);
		return 0;
	}

	dev_info(dev, "probe keeps sensor powered; status: %*ph\n", 16, status);
	mesa->dbg = debugfs_create_dir("apple-mesa", NULL);
	debugfs_create_file("serial", 0400, mesa->dbg, mesa,
			    &apple_mesa_serial_fops);
	if (spi->irq > 0) {
		ret = devm_request_threaded_irq(dev, spi->irq, NULL, apple_mesa_interrupt,
						IRQF_ONESHOT, dev_name(dev), mesa);
		if (ret)
			return dev_err_probe(dev, ret, "cannot request sensor interrupt\n");
	} else {
		dev_info(dev, "no sensor interrupt described\n");
	}
	if (menu_pin_test) {
		ret = apple_mesa_menu_pin_test(mesa);
		if (ret)
			return dev_err_probe(dev, ret, "menu-pin test failed\n");
	}

	return 0;
}

static void apple_mesa_remove(struct spi_device *spi)
{
	struct apple_mesa *mesa = spi_get_drvdata(spi);

	/*
	 * Drop the debugfs files before devm frees the driver state:
	 * the serial reader dereferences mesa, so the entries must not
	 * outlive it (stale dir on rebind, UAF on read after unbind).
	 */
	debugfs_remove_recursive(mesa->dbg);
	mesa->dbg = NULL;
}

static void apple_mesa_shutdown(struct spi_device *spi)
{
	struct apple_mesa *mesa = spi_get_drvdata(spi);

	if (spi->irq > 0 && keep_powered)
		disable_irq(spi->irq);
	apple_mesa_power_off(mesa);
}

static const struct of_device_id apple_mesa_of_match[] = {
	{ .compatible = "apple,mesa" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_mesa_of_match);

static const struct spi_device_id apple_mesa_spi_id[] = {
	{ "mesa" },
	{ }
};
MODULE_DEVICE_TABLE(spi, apple_mesa_spi_id);

static struct spi_driver apple_mesa_driver = {
	.driver = {
		.name = "apple-mesa",
		.of_match_table = apple_mesa_of_match,
	},
	.id_table = apple_mesa_spi_id,
	.probe = apple_mesa_probe,
	.remove = apple_mesa_remove,
	.shutdown = apple_mesa_shutdown,
};
module_spi_driver(apple_mesa_driver);

MODULE_DESCRIPTION("Apple Mesa (Touch ID) sensor power-off driver");
MODULE_LICENSE("Dual MIT/GPL");

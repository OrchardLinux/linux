// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple "Homer": the position sensor of the iPhone 7's Taptic Engine
 *
 * An STM32L0 that measures where the actuator's mass is and streams it to the
 * Maggie FPGA over a serial link of their own. Maggie only drives the
 * actuator, and only answers the AOP's haptics requests, while valid samples
 * arrive.
 *
 * Out of reset the chip stays in its boot loader until a host starts the main
 * program, which then streams by itself. The host's side is a UART: 1 Mbaud
 * with even parity for the loader (the STM32 bootloader's framing, with
 * Apple's own command numbers), 2 Mbaud without parity for the main program.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/serdev.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>

#define HOMER_LOADER_BAUD	1000000
#define HOMER_LOADER_SYNC	0x7f
#define HOMER_LOADER_GO		0x21
#define HOMER_LOADER_ACK	0x79
#define HOMER_MAIN_PROGRAM	0x08001000

#define HOMER_BAUD		2000000
/* A zero byte at this rate is the 300 us low that wakes the main program */
#define HOMER_WAKE_BAUD		30000
#define HOMER_WAKE_US		800

/*
 * A message: 0x0f, interface, transfer ID, be16 length, header checksum, then
 * that many bytes and their checksum. Each part adds up to zero.
 */
#define HOMER_MSG_START		0x0f
#define HOMER_MSG_HEADER	6
#define HOMER_MSG_HOST		BIT(7)	/* in the transfer ID */
#define HOMER_OP_SET		1
#define HOMER_OP_GET		2
#define HOMER_IFACE_CONTROL	0
#define HOMER_IFACE_POSITION	1
#define HOMER_PROP_INTERFACE	0xf0
#define HOMER_NAME		"homer-iface"
#define HOMER_NAME_OFFSET	4	/* in the reply's payload */

#define HOMER_TRIES		3

struct homer {
	struct serdev_device *serdev;
	struct gpio_desc *reset;
	struct completion done;
	spinlock_t lock;		/* the receive buffer */
	u8 rx[128];
	unsigned int rx_len;
	unsigned int rx_want;		/* 0: a message, its length is in it */
	u8 transfer;
};

static u8 homer_sum(const u8 *p, unsigned int len)
{
	u8 sum = 0;

	while (len--)
		sum += *p++;
	return sum;
}

static bool homer_rx_complete(struct homer *homer)
{
	if (homer->rx_want)
		return homer->rx_len >= homer->rx_want;
	return homer->rx_len >= HOMER_MSG_HEADER &&
	       homer->rx_len > HOMER_MSG_HEADER + get_unaligned_be16(homer->rx + 3);
}

static size_t homer_receive(struct serdev_device *serdev, const u8 *buf, size_t count)
{
	struct homer *homer = serdev_device_get_drvdata(serdev);
	size_t n;

	guard(spinlock_irqsave)(&homer->lock);
	n = min(count, sizeof(homer->rx) - homer->rx_len);
	memcpy(homer->rx + homer->rx_len, buf, n);
	homer->rx_len += n;
	if (homer_rx_complete(homer))
		complete(&homer->done);
	return count;
}

static const struct serdev_device_ops homer_ops = {
	.receive_buf = homer_receive,
	.write_wakeup = serdev_device_write_wakeup,
};

/* Send @tx and wait for @want bytes, or for a message if that is 0. */
static int homer_transfer(struct homer *homer, const u8 *tx, size_t len, unsigned int want)
{
	int ret;

	scoped_guard(spinlock_irqsave, &homer->lock) {
		homer->rx_len = 0;
		homer->rx_want = want;
		reinit_completion(&homer->done);
	}
	ret = serdev_device_write(homer->serdev, tx, len, HZ);
	if (ret < 0)
		return ret;
	if (ret != len)
		return -EIO;
	if (!wait_for_completion_timeout(&homer->done, msecs_to_jiffies(50)))
		return -ETIMEDOUT;
	return 0;
}

static int homer_line(struct homer *homer, unsigned int baud, enum serdev_parity parity)
{
	int ret;

	serdev_device_wait_until_sent(homer->serdev, HZ);
	ret = serdev_device_set_parity(homer->serdev, parity);
	if (ret)
		return ret;
	if (serdev_device_set_baudrate(homer->serdev, baud) != baud)
		return -EINVAL;
	return 0;
}

static int homer_loader_send(struct homer *homer, const u8 *tx, size_t len)
{
	int ret = homer_transfer(homer, tx, len, 1);

	if (ret)
		return ret;
	return homer->rx[0] == HOMER_LOADER_ACK ? 0 : -EPROTO;
}

/* From reset to the main program. Nothing in the chip's memory is changed. */
static int homer_boot(struct homer *homer)
{
	static const u8 sync = HOMER_LOADER_SYNC;
	static const u8 go[] = { HOMER_LOADER_GO, (u8)~HOMER_LOADER_GO };
	u8 addr[5];
	int ret;

	ret = homer_line(homer, HOMER_LOADER_BAUD, SERDEV_PARITY_EVEN);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(homer->reset, 1);
	msleep(100);
	gpiod_set_value_cansleep(homer->reset, 0);
	msleep(50);

	put_unaligned_be32(HOMER_MAIN_PROGRAM, addr);
	addr[4] = addr[0] ^ addr[1] ^ addr[2] ^ addr[3];
	ret = homer_loader_send(homer, &sync, 1);
	ret = ret ?: homer_loader_send(homer, go, sizeof(go));
	ret = ret ?: homer_loader_send(homer, addr, sizeof(addr));
	if (ret)
		return ret;

	msleep(100);
	return 0;
}

/* Returns the length of the reply's payload, which starts at *@reply. */
static int homer_message(struct homer *homer, u8 op, const u8 *payload, u8 len, const u8 **reply)
{
	static const u8 wake;
	const u8 *rx = homer->rx;
	unsigned int rlen;
	u8 tx[16];
	int ret;

	if (len + HOMER_MSG_HEADER + 3 > sizeof(tx))
		return -EINVAL;

	homer->transfer = (homer->transfer + 1) & ~HOMER_MSG_HOST;
	tx[0] = HOMER_MSG_START;
	tx[1] = HOMER_IFACE_CONTROL;
	tx[2] = homer->transfer | HOMER_MSG_HOST;
	put_unaligned_be16(len + 2, tx + 3);
	tx[5] = -homer_sum(tx, 5);
	tx[6] = op;
	tx[7] = 0;
	memcpy(tx + 8, payload, len);
	tx[8 + len] = -homer_sum(tx + HOMER_MSG_HEADER, len + 2);

	ret = homer_line(homer, HOMER_WAKE_BAUD, SERDEV_PARITY_NONE);
	if (ret)
		return ret;
	ret = serdev_device_write(homer->serdev, &wake, 1, HZ);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	ret = homer_line(homer, HOMER_BAUD, SERDEV_PARITY_NONE);
	if (ret)
		return ret;
	usleep_range(HOMER_WAKE_US, HOMER_WAKE_US + 200);

	ret = homer_transfer(homer, tx, len + 9, 0);
	if (ret)
		return ret;

	guard(spinlock_irqsave)(&homer->lock);
	rlen = get_unaligned_be16(rx + 3);
	if (rx[0] != HOMER_MSG_START || homer_sum(rx, HOMER_MSG_HEADER) || rlen < 2 ||
	    homer_sum(rx + HOMER_MSG_HEADER, rlen + 1))
		return -EBADMSG;
	if (rx[2] != tx[2] || rx[7])
		return -EPROTO;
	*reply = rx + 8;
	return rlen - 2;
}

/* The main program describes the interface that was selected before. */
static int homer_check(struct homer *homer)
{
	static const u8 select[] = { HOMER_PROP_INTERFACE, HOMER_IFACE_POSITION };
	static const u8 describe[] = { HOMER_PROP_INTERFACE };
	const u8 *reply;
	int ret;

	ret = homer_message(homer, HOMER_OP_SET, select, sizeof(select), &reply);
	if (ret < 0)
		return ret;
	ret = homer_message(homer, HOMER_OP_GET, describe, sizeof(describe), &reply);
	if (ret < 0)
		return ret;
	if (ret < HOMER_NAME_OFFSET + sizeof(HOMER_NAME) ||
	    memcmp(reply + HOMER_NAME_OFFSET, HOMER_NAME, sizeof(HOMER_NAME)))
		return -ENODEV;
	return 0;
}

static void homer_stop(void *data)
{
	struct homer *homer = data;

	gpiod_set_value_cansleep(homer->reset, 1);
}

static int homer_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct homer *homer;
	int ret, i;

	homer = devm_kzalloc(dev, sizeof(*homer), GFP_KERNEL);
	if (!homer)
		return -ENOMEM;
	homer->serdev = serdev;
	spin_lock_init(&homer->lock);
	init_completion(&homer->done);
	serdev_device_set_drvdata(serdev, homer);
	serdev_device_set_client_ops(serdev, &homer_ops);

	homer->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(homer->reset))
		return dev_err_probe(dev, PTR_ERR(homer->reset), "reset GPIO\n");

	/* The port stays open, so that its line to the chip stays driven. */
	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return dev_err_probe(dev, ret, "serial port\n");
	serdev_device_set_flow_control(serdev, false);

	ret = devm_add_action_or_reset(dev, homer_stop, homer);
	if (ret)
		return ret;

	for (i = 0; i < HOMER_TRIES; i++) {
		ret = homer_boot(homer);
		if (ret) {
			dev_dbg(dev, "boot loader: %d\n", ret);
			continue;
		}
		ret = homer_check(homer);
		if (!ret)
			break;
		dev_dbg(dev, "main program: %d\n", ret);
	}
	if (ret)
		return dev_err_probe(dev, ret, "the position sensor did not start\n");
	dev_info(dev, "position sensor running\n");
	return 0;
}

static const struct of_device_id homer_of_match[] = {
	{ .compatible = "apple,d111-homer" },
	{}
};
MODULE_DEVICE_TABLE(of, homer_of_match);

static struct serdev_device_driver homer_driver = {
	.driver = {
		.name = "apple-homer",
		.of_match_table = homer_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = homer_probe,
};
module_serdev_device_driver(homer_driver);

MODULE_DESCRIPTION("Apple Taptic Engine position sensor (iPhone 7)");
MODULE_LICENSE("Dual MIT/GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP 66V10 NFC controller of the Apple iPhone 6s Plus, reader only
 *
 * The 66V10 ("Stockholm" in Apple's device tree) is a PN548-class NCI
 * controller with an embedded secure element that holds Apple Pay. It sits
 * on a UART with RTS/CTS; its power input VEN is a PMIC GPIO and its
 * firmware-download strap DWL_REQ an SoC GPIO that the device tree holds
 * low. It runs the firmware in its own flash.
 *
 * The controller and its secure element have to come out of Linux as they
 * went in, so this driver only reads tags:
 *
 *  - Its NCI operations are open, close and send. There is no firmware
 *    download, no secure element (NFCEE) operation, no setup and no vendor
 *    command, and it does not advertise NFC-DEP, so the NCI core never
 *    configures a listen mode.
 *  - It never touches DWL_REQ.
 *  - VEN is high only while the NFC device is up, and so is device wake:
 *    with device wake low the controller goes into standby after a few
 *    seconds without RF activity and then answers nothing on the UART.
 *  - Every frame to the controller goes through stockholm_tx_filter(),
 *    which passes only what reading a tag needs (see there) and drops
 *    everything else.
 *  - Every frame from the controller goes through stockholm_rx_check(). A
 *    frame that cannot be NCI (a firmware-download frame, for one) or an
 *    activation in a listen mode switches the controller off until the
 *    driver is bound again; NFCEE and proprietary notifications are
 *    dropped.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <net/nfc/nci.h>
#include <net/nfc/nci_core.h>

#define STOCKHOLM_DEFAULT_SPEED	115200
#define STOCKHOLM_HDR_LEN	3
#define STOCKHOLM_MAX_FRAME	(STOCKHOLM_HDR_LEN + 255)
#define STOCKHOLM_TX_TIMEOUT	msecs_to_jiffies(500)
/* VEN low time before it rises again */
#define STOCKHOLM_VEN_OFF_MS	50
/*
 * After VEN rises the controller gets this long before the first command
 * and anything it sends meanwhile is discarded: the timing that the link
 * was brought up with. An NCI 1.0 controller says nothing at power-up; the
 * NCI core resets it right after open in any case.
 */
#define STOCKHOLM_POWER_UP_MS	500

/* No NFC-DEP: the NCI core then sets no listen parameters and general bytes. */
#define STOCKHOLM_PROTOCOLS	(NFC_PROTO_JEWEL_MASK | NFC_PROTO_MIFARE_MASK | \
				 NFC_PROTO_FELICA_MASK | NFC_PROTO_ISO14443_MASK | \
				 NFC_PROTO_ISO14443_B_MASK | NFC_PROTO_ISO15693_MASK)

/* Header byte 0: message type, packet boundary flag, GID or connection ID */
#define STOCKHOLM_MT(p)		((p)[0] >> 5)
#define STOCKHOLM_PBF		0x10
#define STOCKHOLM_GID(p)	((p)[0] & 0x0f)
/* Header byte 1: two RFU bits and the OID; all RFU in a data packet */
#define STOCKHOLM_RFU1		0xc0

/* Notifications that are not in include/net/nfc/nci.h */
#define STOCKHOLM_RF_FIELD_INFO_NTF		nci_opcode_pack(NCI_GID_RF_MGMT, 0x07)
#define STOCKHOLM_RF_NFCEE_DISCOVERY_REQ_NTF	nci_opcode_pack(NCI_GID_RF_MGMT, 0x0a)

/* The lowest RF technology and mode value of a listen mode */
#define STOCKHOLM_LISTEN_MODE	NCI_NFC_A_PASSIVE_LISTEN_MODE

enum stockholm_rx {
	STOCKHOLM_RX_PASS,
	STOCKHOLM_RX_DROP,
	STOCKHOLM_RX_TRIP,
};

struct stockholm {
	struct serdev_device *serdev;
	struct nci_dev *ndev;
	struct gpio_desc *enable;
	struct gpio_desc *wake;
	struct sk_buff *rx_skb;
	unsigned long rx_from;	/* jiffies: received bytes count from here */
	ktime_t ven_off;
	u32 speed;
	bool powered;
	atomic_t tripped;
};

/*
 * The TX filter. It passes these frames, and nothing else:
 *
 *  - CORE_RESET_CMD. A reset that would reset the configuration (type 1,
 *    which the NCI core sends) is turned into one that keeps it (type 0):
 *    the controller then keeps the configuration that iOS left in it.
 *  - CORE_INIT_CMD of NCI 1.x, or of NCI 2.x with no feature enabled.
 *  - RF_DISCOVER_MAP_CMD with poll mode set in every entry. Listen mode is
 *    cleared from each entry (the NCI core maps ISO-DEP and NFC-DEP for
 *    both).
 *  - RF_DISCOVER_CMD with poll modes only.
 *  - RF_DISCOVER_SELECT_CMD and RF_DEACTIVATE_CMD.
 *  - Data on the static RF connection (connection 0): tag commands, which
 *    go over the air to the tag.
 *
 * So it drops, among others: CORE_SET_CONFIG_CMD (which also carries the
 * controller's proprietary, partly non-volatile parameters),
 * CORE_GET_CONFIG_CMD, CORE_CONN_CREATE_CMD and CORE_CONN_CLOSE_CMD, all of
 * NFCEE management (GID 2), RF_SET_LISTEN_MODE_ROUTING_CMD and the other
 * RF management commands, every proprietary command (GID 0xf, and OIDs
 * outside the ones above in GIDs 0 and 1), data on any other connection,
 * and NXP firmware-download frames: the first header byte of one of those
 * is 0-7 and the second its payload length, which this filter takes only
 * as a data packet on connection 0 with no payload, a download frame that
 * carries no command.
 *
 * Returns 0 to send the frame, possibly changed in place, or -EPERM.
 */
static int stockholm_tx_filter(u8 *p, size_t n)
{
	size_t i, num;
	u8 *mode;

	if (n < STOCKHOLM_HDR_LEN || p[2] != n - STOCKHOLM_HDR_LEN)
		return -EPERM;

	switch (STOCKHOLM_MT(p)) {
	case NCI_MT_DATA_PKT:
		return STOCKHOLM_GID(p) == NCI_STATIC_RF_CONN_ID && !p[1] ? 0 : -EPERM;
	case NCI_MT_CMD_PKT:
		break;
	default:
		return -EPERM;
	}

	/* No segmented commands and no RFU bits */
	if ((p[0] & STOCKHOLM_PBF) || (p[1] & STOCKHOLM_RFU1))
		return -EPERM;

	switch (nci_opcode(p)) {
	case NCI_OP_CORE_RESET_CMD:
		if (n != 4 || p[3] > NCI_RESET_TYPE_RESET_CONFIG)
			return -EPERM;
		p[3] = NCI_RESET_TYPE_KEEP_CONFIG;
		return 0;
	case NCI_OP_CORE_INIT_CMD:
		return n == 3 || (n == 5 && !p[3] && !p[4]) ? 0 : -EPERM;
	case NCI_OP_RF_DISCOVER_MAP_CMD:
		/* number of entries, then (protocol, mode, interface) each */
		if (n < 4)
			return -EPERM;
		num = p[3];
		if (n != 4 + 3 * num)
			return -EPERM;
		for (i = 0; i < num; i++) {
			mode = &p[4 + 3 * i + 1];
			if (*mode & ~(NCI_DISC_MAP_MODE_POLL | NCI_DISC_MAP_MODE_LISTEN) ||
			    !(*mode & NCI_DISC_MAP_MODE_POLL))
				return -EPERM;
			*mode &= ~NCI_DISC_MAP_MODE_LISTEN;
		}
		return 0;
	case NCI_OP_RF_DISCOVER_CMD:
		/* number of entries, then (technology and mode, frequency) each */
		if (n < 4)
			return -EPERM;
		num = p[3];
		if (n != 4 + 2 * num)
			return -EPERM;
		for (i = 0; i < num; i++)
			if (p[4 + 2 * i] >= STOCKHOLM_LISTEN_MODE)
				return -EPERM;
		return 0;
	case NCI_OP_RF_DISCOVER_SELECT_CMD:
		/* discovery ID, protocol, interface */
		return n == 6 ? 0 : -EPERM;
	case NCI_OP_RF_DEACTIVATE_CMD:
		/* idle, sleep, sleep_af or discovery */
		return n == 4 && p[3] <= NCI_DEACTIVATE_TYPE_DISCOVERY ? 0 : -EPERM;
	}

	return -EPERM;
}

/*
 * Whether the first one or two bytes of a frame from the controller already
 * show that it is no NCI response, notification or data on connection 0.
 * NXP firmware-download frames (first byte 0-7, second byte the payload
 * length) fail here as soon as either byte is nonzero.
 */
static bool stockholm_rx_header_bad(const u8 *p, size_t n)
{
	switch (STOCKHOLM_MT(p)) {
	case NCI_MT_DATA_PKT:
		if (STOCKHOLM_GID(p) != NCI_STATIC_RF_CONN_ID)
			return true;
		return n >= 2 && p[1];
	case NCI_MT_RSP_PKT:
	case NCI_MT_NTF_PKT:
		return n >= 2 && (p[1] & STOCKHOLM_RFU1);
	default:
		return true;
	}
}

/* What to do with a complete frame from the controller */
static enum stockholm_rx stockholm_rx_check(const u8 *p, size_t n)
{
	if (stockholm_rx_header_bad(p, n))
		return STOCKHOLM_RX_TRIP;
	if (STOCKHOLM_MT(p) == NCI_MT_DATA_PKT)
		return STOCKHOLM_RX_PASS;
	/* The NCI core does not reassemble control packets. */
	if (p[0] & STOCKHOLM_PBF)
		return STOCKHOLM_RX_DROP;

	switch (STOCKHOLM_GID(p)) {
	case NCI_GID_NFCEE_MGMT:
	case NCI_GID_PROPRIETARY:
		return STOCKHOLM_RX_DROP;
	}

	if (STOCKHOLM_MT(p) != NCI_MT_NTF_PKT)
		return STOCKHOLM_RX_PASS;

	switch (nci_opcode(p)) {
	case STOCKHOLM_RF_FIELD_INFO_NTF:
	case NCI_OP_RF_NFCEE_ACTION_NTF:
	case STOCKHOLM_RF_NFCEE_DISCOVERY_REQ_NTF:
		return STOCKHOLM_RX_DROP;
	case NCI_OP_RF_INTF_ACTIVATED_NTF:
		/*
		 * discovery ID, interface, protocol, then the technology and
		 * mode: a listen mode was never configured.
		 */
		if (n > 6 && p[6] >= STOCKHOLM_LISTEN_MODE)
			return STOCKHOLM_RX_TRIP;
		break;
	}

	return STOCKHOLM_RX_PASS;
}

static void stockholm_trip(struct stockholm *st, const u8 *p, size_t n)
{
	if (atomic_xchg(&st->tripped, 1))
		return;
	gpiod_set_value_cansleep(st->enable, 0);
	dev_err(&st->serdev->dev,
		"unexpected frame %*ph: controller off until the driver is bound again\n",
		(int)min_t(size_t, n, 16), p);
}

static size_t stockholm_receive_buf(struct serdev_device *serdev, const u8 *data,
				    size_t count)
{
	struct stockholm *st = serdev_device_get_drvdata(serdev);
	struct sk_buff *skb;
	size_t i;

	if (atomic_read(&st->tripped))
		return count;

	if (time_before(jiffies, READ_ONCE(st->rx_from))) {
		dev_dbg(&serdev->dev, "discarded %zu bytes during power-up\n", count);
		return count;
	}

	for (i = 0; i < count; i++) {
		if (!st->rx_skb) {
			st->rx_skb = alloc_skb(STOCKHOLM_MAX_FRAME, GFP_KERNEL);
			if (!st->rx_skb)
				return i;
		}
		skb = st->rx_skb;
		skb_put_u8(skb, data[i]);

		if (skb->len <= 2 && stockholm_rx_header_bad(skb->data, skb->len))
			goto trip;
		if (skb->len < STOCKHOLM_HDR_LEN ||
		    skb->len < STOCKHOLM_HDR_LEN + skb->data[2])
			continue;

		st->rx_skb = NULL;
		switch (stockholm_rx_check(skb->data, skb->len)) {
		case STOCKHOLM_RX_PASS:
			nci_recv_frame(st->ndev, skb);
			break;
		case STOCKHOLM_RX_DROP:
			dev_warn_ratelimited(&serdev->dev, "dropped frame %*ph\n",
					     (int)min_t(unsigned int, skb->len, 16),
					     skb->data);
			kfree_skb(skb);
			break;
		case STOCKHOLM_RX_TRIP:
			st->rx_skb = skb;
			goto trip;
		}
	}
	return count;

trip:
	stockholm_trip(st, st->rx_skb->data, st->rx_skb->len);
	kfree_skb(st->rx_skb);
	st->rx_skb = NULL;
	return count;
}

static const struct serdev_device_ops stockholm_serdev_ops = {
	.receive_buf = stockholm_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

static void stockholm_power_off(struct stockholm *st)
{
	st->powered = false;
	gpiod_set_value_cansleep(st->wake, 0);
	gpiod_set_value_cansleep(st->enable, 0);
	st->ven_off = ktime_get();
}

static int stockholm_open(struct nci_dev *ndev)
{
	struct stockholm *st = nci_get_drvdata(ndev);
	s64 off_ms;
	int ret;

	if (atomic_read(&st->tripped))
		return -EIO;

	ret = serdev_device_open(st->serdev);
	if (ret)
		return ret;
	if (serdev_device_set_baudrate(st->serdev, st->speed) != st->speed) {
		ret = -EINVAL;
		goto err_close;
	}
	serdev_device_set_flow_control(st->serdev, true);

	off_ms = ktime_ms_delta(ktime_get(), st->ven_off);
	if (off_ms < STOCKHOLM_VEN_OFF_MS)
		msleep(STOCKHOLM_VEN_OFF_MS - off_ms);

	kfree_skb(st->rx_skb);
	st->rx_skb = NULL;
	WRITE_ONCE(st->rx_from, jiffies + msecs_to_jiffies(STOCKHOLM_POWER_UP_MS));
	gpiod_set_value_cansleep(st->enable, 1);
	/* keeps the controller out of standby while the device is up */
	gpiod_set_value_cansleep(st->wake, 1);
	st->powered = true;
	msleep(STOCKHOLM_POWER_UP_MS);

	if (atomic_read(&st->tripped)) {
		ret = -EIO;
		goto err_off;
	}
	return 0;

err_off:
	stockholm_power_off(st);
err_close:
	serdev_device_close(st->serdev);
	return ret;
}

static int stockholm_close(struct nci_dev *ndev)
{
	struct stockholm *st = nci_get_drvdata(ndev);

	stockholm_power_off(st);
	serdev_device_close(st->serdev);
	return 0;
}

static int stockholm_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct stockholm *st = nci_get_drvdata(ndev);
	ssize_t ret;

	if (atomic_read(&st->tripped) || !st->powered) {
		ret = -EIO;
		goto err;
	}
	if (stockholm_tx_filter(skb->data, skb->len)) {
		dev_warn_ratelimited(&st->serdev->dev, "refused frame %*ph\n",
				     (int)min_t(unsigned int, skb->len, 16), skb->data);
		ret = -EPERM;
		goto err;
	}

	ret = serdev_device_write(st->serdev, skb->data, skb->len, STOCKHOLM_TX_TIMEOUT);
	if (ret != skb->len) {
		ret = ret < 0 ? ret : -EIO;
		goto err;
	}
	consume_skb(skb);
	return 0;

err:
	kfree_skb(skb);
	return ret;
}

/* Nothing else: no fw_download, setup, secure element or vendor operations. */
static const struct nci_ops stockholm_nci_ops = {
	.open = stockholm_open,
	.close = stockholm_close,
	.send = stockholm_send,
};

static int stockholm_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct stockholm *st;
	int ret;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;
	st->serdev = serdev;
	st->speed = STOCKHOLM_DEFAULT_SPEED;
	device_property_read_u32(dev, "current-speed", &st->speed);

	/* The controller stays off until the NFC device is brought up. */
	st->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(st->enable))
		return dev_err_probe(dev, PTR_ERR(st->enable), "failed to get VEN\n");
	st->ven_off = ktime_get();

	/* Device wake follows VEN: asserted only while the device is up. */
	st->wake = devm_gpiod_get_optional(dev, "device-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(st->wake))
		return dev_err_probe(dev, PTR_ERR(st->wake),
				     "failed to get device wake\n");

	serdev_device_set_drvdata(serdev, st);
	serdev_device_set_client_ops(serdev, &stockholm_serdev_ops);

	st->ndev = nci_allocate_device(&stockholm_nci_ops, STOCKHOLM_PROTOCOLS, 0, 0);
	if (!st->ndev)
		return -ENOMEM;
	nci_set_parent_dev(st->ndev, dev);
	nci_set_drvdata(st->ndev, st);

	ret = nci_register_device(st->ndev);
	if (ret) {
		nci_free_device(st->ndev);
		return ret;
	}

	dev_info(dev, "reader only, %u baud\n", st->speed);
	return 0;
}

static void stockholm_remove(struct serdev_device *serdev)
{
	struct stockholm *st = serdev_device_get_drvdata(serdev);

	/* closes the device, and so drops VEN, if it is up */
	nci_unregister_device(st->ndev);
	nci_free_device(st->ndev);
	gpiod_set_value_cansleep(st->enable, 0);
	kfree_skb(st->rx_skb);
}

static const struct of_device_id stockholm_of_match[] = {
	{ .compatible = "nxp,66v10" },
	{ }
};
MODULE_DEVICE_TABLE(of, stockholm_of_match);

static struct serdev_device_driver stockholm_driver = {
	.probe = stockholm_probe,
	.remove = stockholm_remove,
	.driver = {
		.name = "apple-stockholm",
		.of_match_table = stockholm_of_match,
	},
};
module_serdev_device_driver(stockholm_driver);

MODULE_DESCRIPTION("NXP 66V10 NFC controller of the Apple iPhone 6s Plus, reader only");
MODULE_LICENSE("GPL");

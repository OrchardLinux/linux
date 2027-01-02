// SPDX-License-Identifier: GPL-2.0-only
/*
 * WWAN ports answered by userspace
 *
 * A process opens /dev/wwan_userport and, with WWAN_USERPORT_CREATE, adds an
 * AT or MBIM port to an existing WWAN device. It then takes the modem's side
 * of that port: each message the port's user writes comes out of read(), and
 * each write() reaches the port's user as one message. The port is removed
 * when the file is closed.
 *
 * This lets a userspace modem stack offer a standard control protocol for a
 * modem that does not speak one, next to the modem's own ports and network
 * links, so tools such as ModemManager find it like any other port.
 */

#include <linux/capability.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uio.h>
#include <linux/wait.h>
#include <linux/wwan.h>
#include <uapi/linux/wwan.h>

/* Messages the port's user may queue before its writes block */
#define USERPORT_TXQ_MAX	64
/* Largest message the process may write, well above MBIM's 4 KiB */
#define USERPORT_MSG_MAX	65536

struct wwan_userport {
	struct mutex lock;		/* serializes port creation */
	struct wwan_port *port;
	struct sk_buff_head txq;	/* messages from the port's user */
	wait_queue_head_t wait;
};

static int userport_start(struct wwan_port *port)
{
	return 0;
}

static void userport_stop(struct wwan_port *port)
{
}

static int userport_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct wwan_userport *up = wwan_port_get_drvdata(port);

	skb_queue_tail(&up->txq, skb);
	if (skb_queue_len(&up->txq) >= USERPORT_TXQ_MAX)
		wwan_port_txoff(port);
	wake_up_interruptible(&up->wait);

	return 0;
}

static const struct wwan_port_ops userport_ops = {
	.start = userport_start,
	.stop = userport_stop,
	.tx = userport_tx,
};

static int userport_open(struct inode *inode, struct file *filp)
{
	struct wwan_userport *up;

	up = kzalloc_obj(*up);
	if (!up)
		return -ENOMEM;

	mutex_init(&up->lock);
	skb_queue_head_init(&up->txq);
	init_waitqueue_head(&up->wait);
	filp->private_data = up;

	return 0;
}

static int userport_release(struct inode *inode, struct file *filp)
{
	struct wwan_userport *up = filp->private_data;

	if (up->port)
		wwan_remove_port(up->port);
	skb_queue_purge(&up->txq);
	mutex_destroy(&up->lock);
	kfree(up);

	return 0;
}

static long userport_create(struct wwan_userport *up, void __user *argp)
{
	struct wwan_userport_create req;
	enum wwan_port_type type;
	struct wwan_port *port;
	struct device *wwan;
	int ret = 0;

	if (copy_from_user(&req, argp, sizeof(req)))
		return -EFAULT;

	if (strnlen(req.wwan, sizeof(req.wwan)) == sizeof(req.wwan) ||
	    strnlen(req.type, sizeof(req.type)) == sizeof(req.type))
		return -EINVAL;

	if (!strcmp(req.type, "AT"))
		type = WWAN_PORT_AT;
	else if (!strcmp(req.type, "MBIM"))
		type = WWAN_PORT_MBIM;
	else
		return -EOPNOTSUPP;

	mutex_lock(&up->lock);
	if (up->port) {
		ret = -EBUSY;
		goto out_unlock;
	}

	wwan = wwan_get_dev_by_name(req.wwan);
	if (IS_ERR(wwan)) {
		ret = PTR_ERR(wwan);
		goto out_unlock;
	}

	port = wwan_create_port(wwan, type, &userport_ops, NULL, up);
	put_device(wwan);
	if (IS_ERR(port)) {
		ret = PTR_ERR(port);
		goto out_unlock;
	}
	WRITE_ONCE(up->port, port);

out_unlock:
	mutex_unlock(&up->lock);

	return ret;
}

static long userport_ioctl(struct file *filp, unsigned int cmd,
			   unsigned long arg)
{
	struct wwan_userport *up = filp->private_data;

	if (cmd != WWAN_USERPORT_CREATE)
		return -ENOTTY;

	if (!capable(CAP_NET_ADMIN))
		return -EPERM;

	return userport_create(up, (void __user *)arg);
}

/* One message per read; a buffer too small for it fails with -EMSGSIZE */
static ssize_t userport_read_iter(struct kiocb *iocb, struct iov_iter *to)
{
	struct wwan_userport *up = iocb->ki_filp->private_data;
	struct wwan_port *port = READ_ONCE(up->port);
	struct sk_buff *skb;
	ssize_t len;
	int ret;

	if (!port)
		return -ENOTCONN;

	while (!(skb = skb_dequeue(&up->txq))) {
		if (iocb->ki_filp->f_flags & O_NONBLOCK ||
		    iocb->ki_flags & IOCB_NOWAIT)
			return -EAGAIN;

		ret = wait_event_interruptible(up->wait,
					       !skb_queue_empty(&up->txq));
		if (ret)
			return ret;
	}

	len = skb->len;
	ret = len > iov_iter_count(to) ? -EMSGSIZE :
	      skb_copy_datagram_iter(skb, 0, to, len);
	if (ret) {
		skb_queue_head(&up->txq, skb);
		return ret;
	}
	consume_skb(skb);

	if (skb_queue_len(&up->txq) < USERPORT_TXQ_MAX / 2)
		wwan_port_txon(port);

	return len;
}

/* Each write is one message to the port's user */
static ssize_t userport_write_iter(struct kiocb *iocb, struct iov_iter *from)
{
	struct wwan_userport *up = iocb->ki_filp->private_data;
	struct wwan_port *port = READ_ONCE(up->port);
	size_t len = iov_iter_count(from);
	struct sk_buff *skb;

	if (!port)
		return -ENOTCONN;
	if (!len)
		return 0;
	if (len > USERPORT_MSG_MAX)
		return -EMSGSIZE;

	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	if (!copy_from_iter_full(skb_put(skb, len), len, from)) {
		kfree_skb(skb);
		return -EFAULT;
	}
	wwan_port_rx(port, skb);

	return len;
}

static __poll_t userport_poll(struct file *filp, poll_table *wait)
{
	struct wwan_userport *up = filp->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(filp, &up->wait, wait);
	if (!skb_queue_empty(&up->txq))
		mask |= EPOLLIN | EPOLLRDNORM;

	return mask;
}

static const struct file_operations userport_fops = {
	.owner = THIS_MODULE,
	.open = userport_open,
	.release = userport_release,
	.read_iter = userport_read_iter,
	.write_iter = userport_write_iter,
	.poll = userport_poll,
	.unlocked_ioctl = userport_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice userport_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "wwan_userport",
	.fops = &userport_fops,
};
module_misc_device(userport_misc);

MODULE_DESCRIPTION("WWAN ports answered by userspace");
MODULE_LICENSE("GPL");

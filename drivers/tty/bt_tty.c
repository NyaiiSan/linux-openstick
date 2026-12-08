// SPDX-License-Identifier: GPL-2.0-only
/*
 * Virtual Bluetooth serial console TTY.
 *
 * The openstick board has no physical serial port.  Userspace owns the
 * Bluetooth side (BlueZ handles pairing, SDP and the SPP/RFCOMM listener),
 * while this driver provides a regular tty for the console side, exactly like
 * a USB gadget ACM port provides ttyGS0.
 *
 * Layout:
 *
 *   /dev/ttyBT0    the serial console.  getty/login, applications and
 *                  (optionally) the kernel console write here.
 *   /dev/btlink0   the transport side.  The userspace bridge opens it while
 *                  an RFCOMM connection exists and moves bytes between this
 *                  device and the Bluetooth socket.
 *
 * Byte flow:
 *
 *   writer (getty, application, console) -> output fifo -> /dev/btlink0 read
 *   /dev/btlink0 write -> tty flip buffer -> reader of /dev/ttyBT0
 *
 * While no transport is attached, writes to ttyBT0 are accepted and dropped
 * ("output floats"), and bytes written to btlink0 are ignored because the
 * device cannot be opened.  This mirrors an unplugged USB serial adapter.
 *
 * The driver deliberately knows nothing about Bluetooth: it never touches
 * HCI, L2CAP or RFCOMM, and it does not register any SDP record.  Keeping the
 * transport userspace makes pairing and service discovery independent of
 * this driver.
 */

#include <linux/console.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_flip.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define BT_TTY_DRIVER_NAME	"bt_tty"
#define BT_TTY_NAME		"ttyBT"
#define BT_TTY_INDEX		0
#define BT_LINK_NAME		"btlink"
#define BT_LINK_MINOR		MISC_DYNAMIC_MINOR
#define BT_OUTPUT_FIFO_SIZE	8192
#define BT_LINK_CHUNK		1024

struct bt_tty {
	struct tty_port port;
	spinlock_t lock;	/* protects @output and @link_open */
	struct kfifo output;	/* tty/console -> userspace bridge */
	wait_queue_head_t read_wait;
	bool link_open;
};

static struct bt_tty bt_tty;
static struct tty_driver *bt_tty_driver;

/* ------------------------------------------------------------------------- */
/* tty side								   */
/* ------------------------------------------------------------------------- */

static int bt_tty_open(struct tty_struct *tty, struct file *filp)
{
	tty->driver_data = &bt_tty;
	return tty_port_open(&bt_tty.port, tty, filp);
}

static void bt_tty_close(struct tty_struct *tty, struct file *filp)
{
	tty_port_close(&bt_tty.port, tty, filp);
}

static void bt_tty_hangup(struct tty_struct *tty)
{
	tty_port_hangup(&bt_tty.port);
}

/*
 * The console side has no peer attached until userspace opens /dev/btlink0.
 * Writes are consumed and dropped in that case, just like writes to an
 * unplugged serial port.  Once a peer is attached, the bytes are queued for
 * the bridge and the reader is woken up.
 */
static ssize_t bt_tty_write(struct tty_struct *tty, const u8 *buf, size_t count)
{
	unsigned long flags;
	unsigned int copied = 0;

	if (!READ_ONCE(bt_tty.link_open))
		return count;

	spin_lock_irqsave(&bt_tty.lock, flags);
	if (bt_tty.link_open)
		copied = kfifo_in(&bt_tty.output, buf, count);
	spin_unlock_irqrestore(&bt_tty.lock, flags);

	if (copied)
		wake_up_interruptible(&bt_tty.read_wait);

	return copied;
}

static unsigned int bt_tty_write_room(struct tty_struct *tty)
{
	unsigned long flags;
	unsigned int room;

	if (!READ_ONCE(bt_tty.link_open))
		return BT_OUTPUT_FIFO_SIZE;

	spin_lock_irqsave(&bt_tty.lock, flags);
	room = kfifo_avail(&bt_tty.output);
	spin_unlock_irqrestore(&bt_tty.lock, flags);

	return room;
}

static unsigned int bt_tty_chars_in_buffer(struct tty_struct *tty)
{
	return kfifo_len(&bt_tty.output);
}

static void bt_tty_flush_buffer(struct tty_struct *tty)
{
	unsigned long flags;

	spin_lock_irqsave(&bt_tty.lock, flags);
	kfifo_reset(&bt_tty.output);
	spin_unlock_irqrestore(&bt_tty.lock, flags);
	tty_wakeup(tty);
}

static const struct tty_operations bt_tty_ops = {
	.open		= bt_tty_open,
	.close		= bt_tty_close,
	.write		= bt_tty_write,
	.write_room	= bt_tty_write_room,
	.chars_in_buffer = bt_tty_chars_in_buffer,
	.flush_buffer	= bt_tty_flush_buffer,
	.hangup		= bt_tty_hangup,
};

static bool bt_tty_carrier_raised(struct tty_port *port)
{
	/* A virtual line always has carrier, otherwise getty would wait for it. */
	return true;
}

/*
 * Wake a tty writer that throttled because the output fifo was full.  Take a
 * reference on the tty, it may be closed concurrently by getty exiting.
 */
static void bt_tty_wakeup(void)
{
	struct tty_struct *tty = tty_port_tty_get(&bt_tty.port);

	if (!tty)
		return;
	tty_wakeup(tty);
	tty_kref_put(tty);
}

static void bt_tty_port_shutdown(struct tty_port *port)
{
	unsigned long flags;

	spin_lock_irqsave(&bt_tty.lock, flags);
	kfifo_reset(&bt_tty.output);
	spin_unlock_irqrestore(&bt_tty.lock, flags);
	wake_up_interruptible(&bt_tty.read_wait);
}

static const struct tty_port_operations bt_tty_port_ops = {
	.carrier_raised	= bt_tty_carrier_raised,
	.shutdown	= bt_tty_port_shutdown,
};

/* ------------------------------------------------------------------------- */
/* transport side (/dev/btlink0)					   */
/* ------------------------------------------------------------------------- */

static bool bt_tty_link_is_open(void)
{
	return READ_ONCE(bt_tty.link_open);
}

static int bt_tty_link_open(struct inode *inode, struct file *filp)
{
	unsigned long flags;

	/*
	 * Only one bridge can own the transport at a time.  This is what makes
	 * the console exclusive on the kernel side as well.
	 */
	spin_lock_irqsave(&bt_tty.lock, flags);
	if (bt_tty.link_open) {
		spin_unlock_irqrestore(&bt_tty.lock, flags);
		return -EBUSY;
	}
	bt_tty.link_open = true;
	kfifo_reset(&bt_tty.output);
	spin_unlock_irqrestore(&bt_tty.lock, flags);

	bt_tty_wakeup();
	filp->private_data = &bt_tty;
	return 0;
}

static int bt_tty_link_release(struct inode *inode, struct file *filp)
{
	unsigned long flags;

	spin_lock_irqsave(&bt_tty.lock, flags);
	bt_tty.link_open = false;
	kfifo_reset(&bt_tty.output);
	spin_unlock_irqrestore(&bt_tty.lock, flags);

	wake_up_interruptible(&bt_tty.read_wait);
	bt_tty_wakeup();
	return 0;
}

static ssize_t bt_tty_link_read(struct file *filp, char __user *buf,
				size_t count, loff_t *ppos)
{
	unsigned long flags;
	unsigned int copied = 0;
	char *tmp;

	if (!count)
		return 0;
	count = min_t(size_t, count, BT_LINK_CHUNK);

	if ((filp->f_flags & O_NONBLOCK) &&
	    kfifo_is_empty(&bt_tty.output))
		return -EAGAIN;

	if (wait_event_interruptible(bt_tty.read_wait,
				     !kfifo_is_empty(&bt_tty.output) ||
				     !bt_tty_link_is_open()))
		return -ERESTARTSYS;

	if (!bt_tty_link_is_open() && kfifo_is_empty(&bt_tty.output))
		return 0;

	tmp = kmalloc(count, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	spin_lock_irqsave(&bt_tty.lock, flags);
	copied = kfifo_out(&bt_tty.output, tmp, count);
	spin_unlock_irqrestore(&bt_tty.lock, flags);

	/* Space became available again; let a blocked tty writer continue. */
	if (copied)
		bt_tty_wakeup();

	if (copied && copy_to_user(buf, tmp, copied))
		copied = -EFAULT;

	kfree(tmp);
	return copied;
}

static ssize_t bt_tty_link_write(struct file *filp, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	u8 tmp[BT_LINK_CHUNK];
	size_t done = 0;

	if (!bt_tty_link_is_open())
		return -ENODEV;

	while (done < count) {
		size_t chunk = min_t(size_t, count - done, sizeof(tmp));
		size_t inserted;

		if (copy_from_user(tmp, buf + done, chunk))
			return done ? done : -EFAULT;

		inserted = tty_insert_flip_string(&bt_tty.port, tmp, chunk);
		if (!inserted)
			break;
		done += inserted;
		tty_flip_buffer_push(&bt_tty.port);
	}

	if (!done && count)
		return -EAGAIN;
	return done;
}

static __poll_t bt_tty_link_poll(struct file *filp, poll_table *wait)
{
	__poll_t mask = 0;

	poll_wait(filp, &bt_tty.read_wait, wait);

	if (!kfifo_is_empty(&bt_tty.output))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (!bt_tty_link_is_open())
		mask |= EPOLLHUP;
	if (tty_buffer_space_avail(&bt_tty.port))
		mask |= EPOLLOUT | EPOLLWRNORM;

	return mask;
}

static const struct file_operations bt_tty_link_fops = {
	.owner		= THIS_MODULE,
	.open		= bt_tty_link_open,
	.release	= bt_tty_link_release,
	.read		= bt_tty_link_read,
	.write		= bt_tty_link_write,
	.poll		= bt_tty_link_poll,
};

static struct miscdevice bt_tty_link_misc = {
	.minor	= BT_LINK_MINOR,
	.name	= BT_LINK_NAME,
	.fops	= &bt_tty_link_fops,
	.mode	= 0600,
};

/* ------------------------------------------------------------------------- */
/* optional kernel console (console=ttyBT0)				   */
/* ------------------------------------------------------------------------- */

static void bt_tty_console_write(struct console *co, const char *s,
				 unsigned int count)
{
	unsigned long flags;
	unsigned int copied = 0;

	if (!bt_tty_link_is_open())
		return;

	spin_lock_irqsave(&bt_tty.lock, flags);
	if (bt_tty.link_open)
		copied = kfifo_in(&bt_tty.output, s, count);
	spin_unlock_irqrestore(&bt_tty.lock, flags);

	if (copied)
		wake_up_interruptible(&bt_tty.read_wait);
}

static struct tty_driver *bt_tty_console_device(struct console *co, int *index)
{
	*index = BT_TTY_INDEX;
	return bt_tty_driver;
}

static struct console bt_tty_console = {
	.name	= BT_TTY_NAME,
	.write	= bt_tty_console_write,
	.device	= bt_tty_console_device,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
};

/* ------------------------------------------------------------------------- */
/* init/exit								   */
/* ------------------------------------------------------------------------- */

static int __init bt_tty_init(void)
{
	int ret;

	spin_lock_init(&bt_tty.lock);
	init_waitqueue_head(&bt_tty.read_wait);

	ret = kfifo_alloc(&bt_tty.output, BT_OUTPUT_FIFO_SIZE, GFP_KERNEL);
	if (ret)
		return ret;

	tty_port_init(&bt_tty.port);
	bt_tty.port.ops = &bt_tty_port_ops;

	bt_tty_driver = tty_alloc_driver(1, TTY_DRIVER_REAL_RAW);
	if (IS_ERR(bt_tty_driver)) {
		ret = PTR_ERR(bt_tty_driver);
		bt_tty_driver = NULL;
		goto err_fifo;
	}

	bt_tty_driver->driver_name = BT_TTY_DRIVER_NAME;
	bt_tty_driver->name = BT_TTY_NAME;
	bt_tty_driver->major = 0;
	bt_tty_driver->minor_start = 0;
	bt_tty_driver->type = TTY_DRIVER_TYPE_SERIAL;
	bt_tty_driver->subtype = SERIAL_TYPE_NORMAL;
	bt_tty_driver->init_termios = tty_std_termios;
	bt_tty_driver->init_termios.c_cflag =
		B115200 | CS8 | CREAD | HUPCL | CLOCAL;
	bt_tty_driver->init_termios.c_ispeed = 115200;
	bt_tty_driver->init_termios.c_ospeed = 115200;
	tty_set_operations(bt_tty_driver, &bt_tty_ops);
	tty_port_link_device(&bt_tty.port, bt_tty_driver, BT_TTY_INDEX);

	ret = tty_register_driver(bt_tty_driver);
	if (ret)
		goto err_driver;

	ret = misc_register(&bt_tty_link_misc);
	if (ret)
		goto err_tty;

	register_console(&bt_tty_console);

	pr_info("bt_tty: /dev/%s0 console, bridge through /dev/%s understood\n",
		BT_TTY_NAME, BT_LINK_NAME);
	return 0;

err_tty:
	tty_unregister_driver(bt_tty_driver);
err_driver:
	tty_driver_kref_put(bt_tty_driver);
	bt_tty_driver = NULL;
err_fifo:
	tty_port_destroy(&bt_tty.port);
	kfifo_free(&bt_tty.output);
	return ret;
}

static void __exit bt_tty_exit(void)
{
	unregister_console(&bt_tty_console);
	misc_deregister(&bt_tty_link_misc);
	tty_unregister_driver(bt_tty_driver);
	tty_driver_kref_put(bt_tty_driver);
	bt_tty_driver = NULL;
	tty_port_destroy(&bt_tty.port);
	kfifo_free(&bt_tty.output);
}

module_init(bt_tty_init);
module_exit(bt_tty_exit);

MODULE_AUTHOR("openstick");
MODULE_DESCRIPTION("Virtual Bluetooth serial console tty (ttyBT0)");
MODULE_LICENSE("GPL");

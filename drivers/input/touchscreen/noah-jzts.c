// SPDX-License-Identifier: GPL-2.0
/*
 * noah-jzts: emulate the vendor Ingenic jz-ts touchscreen character
 * device so the vendor Qt's TPanel mouse protocol gets ABSOLUTE
 * coordinates on noah-virt machines.
 *
 * Protocol (liunx-2.6 drivers/char/jzchar/jz_ts.c, vendor 2.6.24):
 * misc device "jz-ts"; read() yields 8-byte struct ts_event
 * {status,x,y,pressure,pad} (status PENUP/PENDOWN); PENDOWN events at
 * the acquisition rate while the pen is down, one PENUP on release;
 * poll() POLLIN when queued; fasync() SIGIO; ioctl IOCTL_SET_MSG sets
 * the screen-space filter, IOCTL_SET_NUM sets the coordinate range.
 *
 * There is no touch controller here: an input handler captures the
 * QEMU USB tablet's BTN_TOUCH + ABS_X/ABS_Y and scales them into
 * [minx..maxx] x [miny..maxy] (defaults 320x240; boot params
 * jzts_minx/jzts_minx... as the vendor kernel took per-device boot
 * params). Qt's TPanel handler then drives the cursor absolutely.
 */
#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/input.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/fcntl.h>
#include <linux/spinlock.h>
#include <linux/init.h>
#include <linux/sched.h>
#include <linux/uaccess.h>

#define TS_NAME "jz-ts"

struct ts_event {
	u16 status;
	u16 x;
	u16 y;
	u16 pressure;
	u16 pad;
};

#define PENUP    0x00
#define PENDOWN  0x01
#define EVENT_BUFSIZE 64	/* power of two, as vendor */

#define IOCTL_SET_MSG 0
#define IOCTL_SET_NUM 1

struct txy {
	int minx;
	int miny;
	int maxx;
	int maxy;
};

static struct {
	struct ts_event event_buf[EVENT_BUFSIZE];
	int next_in, next_out, event_count;
	wait_queue_head_t wait;
	spinlock_t lock;
	struct fasync_struct *fasync;
	int minx, miny, maxx, maxy;
	int pen_is_down;
	int cur_x, cur_y;
	struct timer_list acq_timer;	/* 100Hz PENDOWN stream, as vendor */
} jzts = {
	.minx = 0, .miny = 0, .maxx = 319, .maxy = 239,
	.lock = __SPIN_LOCK_UNLOCKED(jzts.lock),
};

static int jzts_minx, jzts_miny, jzts_maxx, jzts_maxy;

/* temporary bring-up debug counters (see TOUCH-INPUT-NOTES) */
static int jzts_dbg_recs, jzts_dbg_abs, jzts_dbg_btn;

/* evdev touchscreen re-reported from the tablet so the vendor stack's
 * tslib-based mouse handler (QT_QWS_TSLIB) sees a real absolute touch
 * device (BTN_TOUCH + ABS_X/Y/PRESSURE), like the vendor kernel's
 * drivers/input/touchscreen/jz_ts.c. A mouse-class tablet (BTN_LEFT)
 * is not recognised as a touchscreen by tslib. */
static struct input_dev *tsdev;

static int to_adc(struct input_handle *handle, int code, int value)
{
	struct input_absinfo *ai = &handle->dev->absinfo[code];
	int span = ai->maximum - ai->minimum;

	if (span <= 0)
		return 0;
	return (value - ai->minimum) * 4095 / span;
}

static void event_add(struct ts_event *event)
{
	unsigned long flags;

	spin_lock_irqsave(&jzts.lock, flags);
	jzts.event_buf[jzts.next_in] = *event;
	jzts.next_in = (jzts.next_in + 1) & (EVENT_BUFSIZE - 1);
	if (jzts.event_count < EVENT_BUFSIZE)
		jzts.event_count++;
	else
		jzts.next_out = (jzts.next_out + 1) & (EVENT_BUFSIZE - 1);
	spin_unlock_irqrestore(&jzts.lock, flags);

	if (jzts.fasync)
		kill_fasync(&jzts.fasync, SIGIO, POLL_IN);
	if (waitqueue_active(&jzts.wait))
		wake_up_interruptible(&jzts.wait);
}

static int event_pull(struct ts_event *event)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&jzts.lock, flags);
	ret = jzts.event_count;
	if (jzts.event_count) {
		*event = jzts.event_buf[jzts.next_out];
		jzts.next_out = (jzts.next_out + 1) & (EVENT_BUFSIZE - 1);
		jzts.event_count--;
	}
	spin_unlock_irqrestore(&jzts.lock, flags);
	return ret;
}

/* Tablet abs value -> panel-space coordinate (0..maxx, 0..maxy).
 *
 * NOTE: emitting raw vendor ADC-range coords (0..4095, as the Ingenic
 * touch controller does) puts the cursor off-screen until a factory
 * /etc/pointercal maps ADC->screen; with none present we emit panel
 * pixels so the pointer is visible and 1:1 out of the box. Residual
 * offset is removed by the in-guest calibration tool. */
static int scale_axis(struct input_handle *handle, int code, int value)
{
	struct input_absinfo *ai = &handle->dev->absinfo[code];
	int span_ai = ai->maximum - ai->minimum;
	int span_scr;

	if (span_ai <= 0)
		return ai->minimum;
	if (code == ABS_X) {
		span_scr = jzts.maxx - jzts.minx;
		return jzts.minx +
			(value - ai->minimum) * span_scr / span_ai;
	}
	span_scr = jzts.maxy - jzts.miny;
	return jzts.miny +
		(value - ai->minimum) * span_scr / span_ai;
}

static void push_point(void)
{
	struct ts_event ev = {
		.status = PENDOWN,
		.x = jzts.cur_x,
		.y = jzts.cur_y,
		/* vendor Qt drops samples below QT_QWS_TP_PRESSURE_THRESHOLD
		 * (500); report a full-stick pressure so taps register */
		.pressure = 1023,
	};

	event_add(&ev);
	jzts_dbg_recs++;
}

/* Vendor-style acquisition: while the pen is down, stream PENDOWN at 100Hz
 * carrying the latest coords; a single PENUP on release. A lone per-move
 * PENDOWN is not what the vendor touch stack expects. */
static void jzts_acq_timer_fn(struct timer_list *t)
{
	if (jzts.pen_is_down) {
		push_point();
		mod_timer(&jzts.acq_timer, jiffies + HZ / 100);
	}
}

static void jzts_input_event(struct input_handle *handle, unsigned int type,
			     unsigned int code, int value)
{
	/* QEMU's usb-tablet is a mouse-class HID device, so hid-input maps
	 * its single button to BTN_LEFT rather than BTN_TOUCH; accept both. */
	if (type == EV_KEY && (code == BTN_TOUCH || code == BTN_LEFT)) {
		if (value == 1) {
			jzts.pen_is_down = 1;
			jzts_dbg_btn++;
			pr_info("jzts: pen down #%d at (%d,%d)\n",
				jzts_dbg_btn, jzts.cur_x, jzts.cur_y);
			mod_timer(&jzts.acq_timer, jiffies + HZ / 100);
			if (tsdev) {
				input_report_key(tsdev, BTN_TOUCH, 1);
				input_sync(tsdev);
			}
		} else if (value == 0 && jzts.pen_is_down) {
			jzts.pen_is_down = 0;
			timer_delete(&jzts.acq_timer);
			struct ts_event ev = { .status = PENUP };

			event_add(&ev);
			pr_info("jzts: pen up; recs=%d abs=%d last=(%d,%d)\n",
				jzts_dbg_recs, jzts_dbg_abs,
				jzts.cur_x, jzts.cur_y);
			if (tsdev) {
				input_report_key(tsdev, BTN_TOUCH, 0);
				input_sync(tsdev);
			}
		}
	} else if (type == EV_ABS && (code == ABS_X || code == ABS_Y)) {
		jzts_dbg_abs++;
		if (code == ABS_X)
			jzts.cur_x = scale_axis(handle, ABS_X, value);
		else
			jzts.cur_y = scale_axis(handle, ABS_Y, value);
		if (tsdev) {
			input_report_abs(tsdev, code, to_adc(handle, code, value));
			input_report_abs(tsdev, ABS_PRESSURE, 1023);
			input_sync(tsdev);
		}
	}
}

static int jzts_connect(struct input_handler *handler, struct input_dev *dev,
			const struct input_device_id *id)
{
	struct input_handle *handle;

	/* the emulated absolute pointer only */
	if (!strstr(dev->name, "Tablet"))
		return -ENODEV;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = TS_NAME;

	if (input_register_handle(handle)) {
		kfree(handle);
		return -EINVAL;
	}
	input_open_device(handle);
	return 0;
}

static void jzts_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id jzts_ids[] = {
	/* Match any USB input device; jzts_connect()'s name filter then
	 * binds only the emulated tablet. An empty (sentinel-only) table
	 * matches nothing and the handler would never be connected. */
	{
		.flags		= INPUT_DEVICE_ID_MATCH_BUS,
		.bustype	= BUS_USB,
	},
	{ },
};

static struct input_handler jzts_handler = {
	.name		= TS_NAME,
	.event		= jzts_input_event,
	.connect	= jzts_connect,
	.disconnect	= jzts_disconnect,
	.id_table	= jzts_ids,
};

static int jzts_open(struct inode *inode, struct file *filp)
{
	unsigned long flags;

	filp->private_data = &jzts;
	pr_info("jzts: open by pid %d\n", current->pid);
	spin_lock_irqsave(&jzts.lock, flags);
	jzts.pen_is_down = 0;
	jzts.next_in = jzts.next_out = jzts.event_count = 0;
	spin_unlock_irqrestore(&jzts.lock, flags);
	return 0;
}

static int jzts_release(struct inode *inode, struct file *filp)
{
	return 0;
}

static __poll_t jzts_poll(struct file *filp, poll_table *wait)
{
	__poll_t mask = 0;

	poll_wait(filp, &jzts.wait, wait);
	if (jzts.event_count)
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static ssize_t jzts_read(struct file *filp, char __user *buf, size_t count,
			 loff_t *ppos)
{
	DECLARE_WAITQUEUE(wait, current);
	struct ts_event event;
	ssize_t done = 0;
	int err;

	add_wait_queue(&jzts.wait, &wait);
	while (count >= sizeof(struct ts_event)) {
		err = -ERESTARTSYS;
		if (signal_pending(current))
			break;
		if (event_pull(&event)) {
			if (copy_to_user(buf + done, &event,
					 sizeof(event)))
				break;
			done += sizeof(event);
			count -= sizeof(event);
		} else {
			set_current_state(TASK_INTERRUPTIBLE);
			err = -EAGAIN;
			if (filp->f_flags & O_NONBLOCK)
				break;
			schedule();
		}
	}
	set_current_state(TASK_RUNNING);
	remove_wait_queue(&jzts.wait, &wait);
	if (done)
		pr_info_ratelimited("jzts: read %zd by pid %d\n",
				    done, current->pid);
	return done ? done : err;
}

static int jzts_fasync(int fd, struct file *filp, int on)
{
	return fasync_helper(fd, filp, on, &jzts.fasync);
}

static long jzts_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct txy ch;

	switch (cmd) {
	case IOCTL_SET_MSG:
		pr_info("jzts: ioctl SET_MSG\n");
		break;			/* filter: always on here */
	case IOCTL_SET_NUM:
		if (copy_from_user(&ch, (void __user *)arg, sizeof(ch)))
			return -EFAULT;
		pr_info("jzts: ioctl SET_NUM min=%d,%d max=%d,%d\n",
			ch.minx, ch.miny, ch.maxx, ch.maxy);
		jzts.minx = ch.minx;
		jzts.miny = ch.miny;
		jzts.maxx = ch.maxx;
		jzts.maxy = ch.maxy;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct file_operations jzts_fops = {
	.owner		= THIS_MODULE,
	.open		= jzts_open,
	.release	= jzts_release,
	.read		= jzts_read,
	.poll		= jzts_poll,
	.fasync		= jzts_fasync,
	.unlocked_ioctl	= jzts_ioctl,
};

static struct miscdevice jzts_misc = {
	.minor		= MISC_DYNAMIC_MINOR,
	.name		= TS_NAME,
	.fops		= &jzts_fops,
};

static int __init jzts_minx_setup(char *str)
{
	if (get_option(&str, &jzts_minx))
		jzts.minx = jzts_minx;
	return 0;
}

static int __init jzts_miny_setup(char *str)
{
	if (get_option(&str, &jzts_miny))
		jzts.miny = jzts_miny;
	return 0;
}

static int __init jzts_maxx_setup(char *str)
{
	if (get_option(&str, &jzts_maxx))
		jzts.maxx = jzts_maxx;
	return 0;
}

static int __init jzts_maxy_setup(char *str)
{
	if (get_option(&str, &jzts_maxy))
		jzts.maxy = jzts_maxy;
	return 0;
}

__setup("jzts_minx=", jzts_minx_setup);
__setup("jzts_miny=", jzts_miny_setup);
__setup("jzts_maxx=", jzts_maxx_setup);
__setup("jzts_maxy=", jzts_maxy_setup);

static int jzts_input_dev_register(void)
{
	tsdev = input_allocate_device();
	if (!tsdev)
		return -ENOMEM;
	tsdev->name = "noah-jzts-touchscreen";
	tsdev->phys = "noah-jzts/input0";
	__set_bit(EV_KEY, tsdev->evbit);
	__set_bit(EV_ABS, tsdev->evbit);
	__set_bit(BTN_TOUCH, tsdev->keybit);
	__set_bit(ABS_X, tsdev->absbit);
	__set_bit(ABS_Y, tsdev->absbit);
	__set_bit(ABS_PRESSURE, tsdev->absbit);
	input_set_abs_params(tsdev, ABS_X, 0, 4095, 0, 0);
	input_set_abs_params(tsdev, ABS_Y, 0, 4095, 0, 0);
	input_set_abs_params(tsdev, ABS_PRESSURE, 0, 1023, 0, 0);
	return input_register_device(tsdev);
}

static int __init jzts_init(void)
{
	int ret;

	init_waitqueue_head(&jzts.wait);
	timer_setup(&jzts.acq_timer, jzts_acq_timer_fn, 0);
	ret = input_register_handler(&jzts_handler);
	if (ret)
		return ret;
	/* evdev touchscreen for the tslib-based handler; non-fatal if it
	 * fails (the char path still works). */
	if (jzts_input_dev_register())
		pr_warn("noah-jzts: evdev touchscreen registration failed\n");
	ret = misc_register(&jzts_misc);
	if (ret) {
		input_unregister_handler(&jzts_handler);
		return ret;
	}
	pr_info("noah-jzts: %s emulated from USB tablet (%d..%d x %d..%d)\n",
		TS_NAME, jzts.minx, jzts.maxx, jzts.miny, jzts.maxy);
	return 0;
}

module_init(jzts_init);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("vendor jz-ts touchscreen emulation for noah-virt");
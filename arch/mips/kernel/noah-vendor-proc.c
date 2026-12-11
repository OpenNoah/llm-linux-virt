// SPDX-License-Identifier: GPL-2.0
/*
 * noah-virt: vendor HAL/battery proc compatibility.
 *
 * The vendor desktop (qpe Launcher / powermanager) draws the top-bar
 * battery icon from /proc/hal/battery (strings: BatteryMeter,
 * setBatteryIcon, "Battery status: ") and detects charging via
 * /proc/jz/udc (vendor kernel: "CONNECT_CABLE"/"CONNECT_POWER"/"REMOVE",
 * see liunx-2.6/arch/mips/jz4740/proc.c udc_read_proc).  Both files
 * come from the vendor HAL, which is not in any tree we have (the
 * OpenNoah wiki lists "Battery | ?" as unimplemented), so without them
 * the icon simply never appears on this stack.
 *
 * Emulate both:
 *   /proc/hal/battery — readable (current value, one integer per line)
 *                       and WRITABLE (kstrtoint) so the expected value
 *                       scale can be probed at runtime by echoing
 *                       candidates and watching the icon.  Defaults to
 *                       75 (the requested charge level).
 *   /proc/jz/udc      — static "REMOVE\n" (cable out => not charging,
 *                       plain battery icon path).
 *
 * Unconditional obj-y like noah-vendor-syscalls.o: the product kernel
 * always carries the vendor-compat surface.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

static int hal_battery_value = 75;

static int hal_battery_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", hal_battery_value);
	return 0;
}

static int hal_battery_open(struct inode *ino, struct file *file)
{
	return single_open(file, hal_battery_show, NULL);
}

static ssize_t hal_battery_write(struct file *file,
				 const char __user *buf, size_t count,
				 loff_t *pos)
{
	char kbuf[16];
	int val;

	if (count >= sizeof(kbuf))
		count = sizeof(kbuf) - 1;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';
	if (kstrtoint(kbuf, 10, &val))
		return -EINVAL;
	hal_battery_value = val;
	return count;
}

static const struct proc_ops hal_battery_proc_ops = {
	.proc_open	= hal_battery_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
	.proc_write	= hal_battery_write,
};

static int udc_show(struct seq_file *m, void *v)
{
	/* cable disconnected: not charging, plain battery icon */
	seq_puts(m, "REMOVE\n");
	return 0;
}

static int udc_open(struct inode *ino, struct file *file)
{
	return single_open(file, udc_show, NULL);
}

static const struct proc_ops udc_proc_ops = {
	.proc_open	= udc_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

/*
 * usbfs-shaped /proc/bus/usb/devices view.  Mainline kernels have no
 * usbfs and procfs cannot be mkdir'd from userspace, so the vendor
 * runOpie (greps /proc/bus/usb/devices for "Cls=03(HID  ) Sub=01
 * Prot=02 Driver=usbhid" to pick its mouse protocol) and qpe itself
 * (same grep for its pointer handling) used to see nothing.  The
 * initramfs used to synthesize this view with tmpfs/bind-mount
 * acrobatics; now it is a plain proc entry.  Multi-level proc_mkdir
 * attaches under the existing "bus" dir, same pattern as
 * drivers/input/input.c's proc_mkdir("bus/input", NULL).  The lines
 * describe the device set the noah-virt machine provides (usb-kbd +
 * usb-tablet, HID boot/mouse protocol lines).
 */
static const char *const usb_devices_lines[] = {
	"I:  If#=00 Alt=00 Cls=03(HID  ) Sub=01 Prot=01 Driver=usbhid\n",
	"I:  If#=00 Alt=00 Cls=03(HID  ) Sub=01 Prot=00 Driver=usbhid\n",
	"I:  If#=00 Alt=00 Cls=03(HID  ) Sub=01 Prot=02 Driver=usbhid\n",
};

static int usb_devices_show(struct seq_file *m, void *v)
{
	unsigned i;

	for (i = 0; i < ARRAY_SIZE(usb_devices_lines); i++)
		seq_puts(m, usb_devices_lines[i]);
	return 0;
}

static int usb_devices_open(struct inode *ino, struct file *file)
{
	return single_open(file, usb_devices_show, NULL);
}

static const struct proc_ops usb_devices_proc_ops = {
	.proc_open	= usb_devices_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init noah_vendor_proc_init(void)
{
	struct proc_dir_entry *hal = proc_mkdir("hal", NULL);
	struct proc_dir_entry *jz = proc_mkdir("jz", NULL);
	struct proc_dir_entry *usb = proc_mkdir("bus/usb", NULL);

	if (!hal || !jz || !usb)
		return -ENOMEM;
	if (!proc_create("battery", 0644, hal, &hal_battery_proc_ops))
		return -ENOMEM;
	if (!proc_create("udc", 0444, jz, &udc_proc_ops))
		return -ENOMEM;
	if (!proc_create("devices", 0444, usb, &usb_devices_proc_ops))
		return -ENOMEM;
	pr_info("noah-vendor-proc: /proc/hal/battery + /proc/jz/udc up "
		"(battery default %d%%)\n", hal_battery_value);
	return 0;
}

module_init(noah_vendor_proc_init);
MODULE_LICENSE("GPL");
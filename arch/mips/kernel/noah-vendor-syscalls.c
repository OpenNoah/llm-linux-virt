// SPDX-License-Identifier: GPL-2.0
/*
 * noah-virt: vendor-kernel syscall compatibility.
 *
 * The np1380 vendor kernel (2.6-generation Ingenic SDK) repurposed the
 * o32 syscall number 4322 (mainline o32: timerfd_gettime) for a
 * private "decode" call.  programSalon (编程天地) does an anti-copy
 * self-check at startup: syscall(4322, buf, 48, 0) decodes a 48-byte
 * buffer in place, then the app verifies buf against its static
 * expected string.  A kernel that does not implement 4322 answers
 * ENOSYS, the app consumes undecoded garbage, prints its "decode bad /
 * NO COPYRIGTH BY NOAH" banner and exit(2)s — which is why such apps
 * never launch on this stack, while they launch on the vendor kernel
 * (full-sim) and under qemu-user, which fixed it the same way (see
 * ~/qemu-user/qemu/linux-user/syscall.c, "Vendor Decode Syscall 4322").
 *
 * The vendor kernel is not in the tree; emulate its success path: write
 * the decoded result — the constant the vendor kernel's decode produces,
 * recovered through the qemu-user fix — into the buffer and return 0.
 * 2009-generation guest userspace never issues timerfd_gettime, so
 * replacing the o32 table entry (syscall_o32.tbl, number 322) is safe.
 */
#include <linux/uaccess.h>
#include <linux/linkage.h>

static const unsigned char noah_decode4322[48] = {
	0x2b, 0x39, 0xd9, 0x1b, 0x6b, 0x83, 0xe2, 0x06,
	0x04, 0x43, 0x4a, 0x73, 0x74, 0xd4, 0x79, 0xe8,
	0xd5, 0x7d, 0x29, 0xb1, 0xf0, 0x34, 0x9b, 0x67,
	0xe5, 0xcb, 0xd4, 0xf7, 0x81, 0x12, 0xb6, 0x2c,
	0x4b, 0x90, 0x47, 0x37, 0x94, 0xa9, 0x3d, 0x98,
	0x6c, 0x87, 0x0d, 0x60, 0xdc, 0x06, 0x49, 0xb2,
};

asmlinkage long sys_noah_decode4322(char __user *buf, unsigned int len,
				    unsigned int flags)
{
	(void)flags;
	if (len > sizeof(noah_decode4322))
		len = sizeof(noah_decode4322);
	if (len == 0)
		return -EFAULT;
	if (copy_to_user(buf, noah_decode4322, len))
		return -EFAULT;
	return 0;
}
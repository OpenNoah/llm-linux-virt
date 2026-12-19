// SPDX-License-Identifier: GPL-2.0
/*
 * /proc/jz/imem: IPU frame memory of the Ingenic JZ4740 vendor kernel
 *
 * The Noah (JZ4740) vendor 2.6.24 kernel reserves 4 MiB of physically
 * contiguous memory at boot for the IPU (Image Process Unit) and hands it
 * out through /proc/jz/imem. The vendor MPlayer allocates its frame
 * buffers there, maps them through /dev/mem and points the IPU (whose
 * registers it also maps through /dev/mem) at their physical addresses.
 *
 * Interface, as in the vendor arch/mips/jz4740/proc.c:
 *   echo n  > /proc/jz/imem    n = 0..10: allocate 2^n pages
 *   echo FF > /proc/jz/imem    free all buffers
 *   echo xxxxxxxx > /proc/jz/imem    free the buffer at physical xxxxxxxx
 *   read: two native u32s, the address the last allocation returned (0 if
 *         it failed) and the largest free order (0xffffffff if none)
 * The written value is parsed as hex. Allocation is first fit in the
 * gaps between the allocated buffers, which are kept sorted by address.
 *
 * The driver binds to the IPU device node, so the memory is only reserved
 * on machines that have the IPU.
 */

#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define IMEM_MAX_ORDER	10	/* 2^10 pages: 4 MiB with 4 KiB pages */
#define IMEM_SIZE	((1UL << IMEM_MAX_ORDER) * PAGE_SIZE)
#define IMEM_FREE_ALL	0xff

struct imem_buf {
	struct list_head node;
	phys_addr_t start;
	phys_addr_t end;	/* inclusive */
};

static DEFINE_MUTEX(imem_lock);
static LIST_HEAD(imem_list);		/* sorted by start */
static phys_addr_t imem_base;
static u32 imem_allocated;		/* result of the last allocation */

static void imem_alloc(unsigned int order)
{
	phys_addr_t size = (phys_addr_t)PAGE_SIZE << order;
	phys_addr_t start = imem_base;
	struct imem_buf *buf, *nb;
	struct list_head *pos = &imem_list;

	imem_allocated = 0;

	list_for_each_entry(buf, &imem_list, node) {
		if (buf->start - start >= size) {
			pos = &buf->node;
			goto found;
		}
		start = buf->end + 1;
	}
	if (imem_base + IMEM_SIZE - start < size)
		return;
found:
	nb = kmalloc(sizeof(*nb), GFP_KERNEL);
	if (!nb)
		return;
	nb->start = start;
	nb->end = start + size - 1;
	list_add_tail(&nb->node, pos);	/* before the buffer after the gap */
	imem_allocated = start;
}

static void imem_free(phys_addr_t addr)
{
	struct imem_buf *buf;

	list_for_each_entry(buf, &imem_list, node) {
		if (buf->start == addr) {
			list_del(&buf->node);
			kfree(buf);
			return;
		}
	}
}

static void imem_free_all(void)
{
	struct imem_buf *buf, *tmp;

	list_for_each_entry_safe(buf, tmp, &imem_list, node) {
		list_del(&buf->node);
		kfree(buf);
	}
	imem_allocated = 0;
}

static u32 imem_max_free_order(void)
{
	phys_addr_t start = imem_base, max_size = 0;
	struct imem_buf *buf;
	unsigned int order;

	list_for_each_entry(buf, &imem_list, node) {
		max_size = max(max_size, buf->start - start);
		start = buf->end + 1;
	}
	max_size = max(max_size, imem_base + IMEM_SIZE - start);

	if (max_size < PAGE_SIZE)
		return 0xffffffff;	/* no free buffer at all */
	order = get_order(max_size);
	if (((phys_addr_t)PAGE_SIZE << order) > max_size)
		order--;
	return order;
}

static ssize_t imem_proc_read(struct file *file, char __user *ubuf,
			      size_t count, loff_t *ppos)
{
	u32 val[2];

	mutex_lock(&imem_lock);
	val[0] = imem_allocated;
	val[1] = imem_max_free_order();
	mutex_unlock(&imem_lock);

	return simple_read_from_buffer(ubuf, count, ppos, val, sizeof(val));
}

static ssize_t imem_proc_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	char kbuf[24];
	size_t len = min(count, sizeof(kbuf) - 1);
	unsigned long val;

	if (copy_from_user(kbuf, ubuf, len))
		return -EFAULT;
	kbuf[len] = '\0';
	/* like the vendor simple_strtoul(buffer, 0, 16): stop at non-hex */
	val = simple_strtoul(skip_spaces(kbuf), NULL, 16);

	mutex_lock(&imem_lock);
	if (val == IMEM_FREE_ALL)
		imem_free_all();
	else if (val <= IMEM_MAX_ORDER)
		imem_alloc(val);
	else
		imem_free(val);
	mutex_unlock(&imem_lock);

	return count;
}

static const struct proc_ops imem_proc_ops = {
	.proc_read	= imem_proc_read,
	.proc_write	= imem_proc_write,
	.proc_lseek	= default_llseek,
};

/*
 * /proc/noah/ipu_addr: the physical address of the IPU frame memory, as
 * text "0x%08x" (the vendor libAbstractLayer get_ipu_addr_from_proc parses
 * it; a binary value reads back as 0). Without it the scaler falls back to
 * its software path, which faults on the eye-exercise movies.
 */
static ssize_t ipu_addr_proc_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	char buf[16];
	int len = scnprintf(buf, sizeof(buf), "0x%08x\n", (u32)imem_base);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct proc_ops ipu_addr_proc_ops = {
	.proc_read	= ipu_addr_proc_read,
	.proc_lseek	= default_llseek,
};

static int jz4740_imem_probe(struct platform_device *pdev)
{
	unsigned long virt;

	/* lowmem, so the buffers are plain RAM pages with a linear address */
	virt = __get_free_pages(GFP_KERNEL, IMEM_MAX_ORDER);
	if (!virt)
		return -ENOMEM;
	imem_base = virt_to_phys((void *)virt);

	/*
	 * /proc/jz normally exists already (arch/mips/kernel/noah-vendor-proc.c
	 * puts udc there); create it only if it does not.
	 */
	if (!proc_create("jz/imem", 0644, NULL, &imem_proc_ops)) {
		struct proc_dir_entry *dir = proc_mkdir("jz", NULL);

		if (!dir || !proc_create("imem", 0644, dir, &imem_proc_ops)) {
			free_pages(virt, IMEM_MAX_ORDER);
			return -ENOMEM;
		}
	}

	/* /proc/noah: the vendor NP6800 userland's IPU address node */
	if (!proc_create("noah/ipu_addr", 0444, NULL, &ipu_addr_proc_ops)) {
		struct proc_dir_entry *dir = proc_mkdir("noah", NULL);

		if (!dir || !proc_create("ipu_addr", 0444, dir,
					 &ipu_addr_proc_ops)) {
			dev_warn(&pdev->dev, "no /proc/noah/ipu_addr\n");
		}
	}

	dev_info(&pdev->dev, "%lu MiB at %pa reserved for the IPU (/proc/jz/imem)\n",
		 IMEM_SIZE >> 20, &imem_base);
	return 0;
}

static const struct of_device_id jz4740_imem_of_match[] = {
	{ .compatible = "ingenic,jz4740-ipu" },
	{ }
};
MODULE_DEVICE_TABLE(of, jz4740_imem_of_match);

static struct platform_driver jz4740_imem_driver = {
	.probe = jz4740_imem_probe,
	.driver = {
		.name = "jz4740-imem",
		.of_match_table = jz4740_imem_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(jz4740_imem_driver);

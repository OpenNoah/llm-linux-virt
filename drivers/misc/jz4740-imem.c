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
 *
 * The JZ4750 (NP6800) vendor kernel has a second pool of 2 MiB with the same
 * interface in /proc/jz/imem1. MPlayer needs both for 800x480 video.
 */

#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define IMEM_MAX_ORDER	10	/* 2^10 pages: 4 MiB with 4 KiB pages */
#define IMEM1_MAX_ORDER	9
#define IMEM_FREE_ALL	0xff

struct imem_buf {
	struct list_head node;
	phys_addr_t start;
	phys_addr_t end;	/* inclusive */
};

struct imem_pool {
	const char *name;		/* in /proc/jz */
	unsigned int max_order;
	struct list_head list;		/* sorted by start */
	phys_addr_t base;
	u32 allocated;			/* result of the last allocation */
};

static struct imem_pool imem_pools[] = {
	{
		.name = "imem",
		.max_order = IMEM_MAX_ORDER,
		.list = LIST_HEAD_INIT(imem_pools[0].list),
	}, {
		.name = "imem1",
		.max_order = IMEM1_MAX_ORDER,
		.list = LIST_HEAD_INIT(imem_pools[1].list),
	},
};

static DEFINE_MUTEX(imem_lock);

static phys_addr_t imem_size(const struct imem_pool *pool)
{
	return (phys_addr_t)PAGE_SIZE << pool->max_order;
}

static void imem_alloc(struct imem_pool *pool, unsigned int order)
{
	phys_addr_t size = (phys_addr_t)PAGE_SIZE << order;
	phys_addr_t start = pool->base;
	struct imem_buf *buf, *nb;
	struct list_head *pos = &pool->list;

	pool->allocated = 0;

	list_for_each_entry(buf, &pool->list, node) {
		if (buf->start - start >= size) {
			pos = &buf->node;
			goto found;
		}
		start = buf->end + 1;
	}
	if (pool->base + imem_size(pool) - start < size)
		return;
found:
	nb = kmalloc(sizeof(*nb), GFP_KERNEL);
	if (!nb)
		return;
	nb->start = start;
	nb->end = start + size - 1;
	list_add_tail(&nb->node, pos);	/* before the buffer after the gap */
	pool->allocated = start;
}

static void imem_free(struct imem_pool *pool, phys_addr_t addr)
{
	struct imem_buf *buf;

	list_for_each_entry(buf, &pool->list, node) {
		if (buf->start == addr) {
			list_del(&buf->node);
			kfree(buf);
			return;
		}
	}
}

static void imem_free_all(struct imem_pool *pool)
{
	struct imem_buf *buf, *tmp;

	list_for_each_entry_safe(buf, tmp, &pool->list, node) {
		list_del(&buf->node);
		kfree(buf);
	}
	pool->allocated = 0;
}

static u32 imem_max_free_order(const struct imem_pool *pool)
{
	phys_addr_t start = pool->base, max_size = 0;
	struct imem_buf *buf;
	unsigned int order;

	list_for_each_entry(buf, &pool->list, node) {
		max_size = max(max_size, buf->start - start);
		start = buf->end + 1;
	}
	max_size = max(max_size, pool->base + imem_size(pool) - start);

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
	struct imem_pool *pool = pde_data(file_inode(file));
	u32 val[2];

	mutex_lock(&imem_lock);
	val[0] = pool->allocated;
	val[1] = imem_max_free_order(pool);
	mutex_unlock(&imem_lock);

	return simple_read_from_buffer(ubuf, count, ppos, val, sizeof(val));
}

static ssize_t imem_proc_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct imem_pool *pool = pde_data(file_inode(file));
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
		imem_free_all(pool);
	else if (val <= pool->max_order)
		imem_alloc(pool, val);
	else
		imem_free(pool, val);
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
	int len = scnprintf(buf, sizeof(buf), "0x%08x\n", (u32)imem_pools[0].base);

	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static const struct proc_ops ipu_addr_proc_ops = {
	.proc_read	= ipu_addr_proc_read,
	.proc_lseek	= default_llseek,
};

static int imem_add_pool(struct device *dev, struct imem_pool *pool)
{
	char path[16];
	unsigned long virt;

	/* lowmem, so the buffers are plain RAM pages with a linear address */
	virt = __get_free_pages(GFP_KERNEL, pool->max_order);
	if (!virt)
		return -ENOMEM;
	pool->base = virt_to_phys((void *)virt);

	/*
	 * /proc/jz normally exists already (arch/mips/kernel/noah-vendor-proc.c
	 * puts udc there); create it only if it does not.
	 */
	snprintf(path, sizeof(path), "jz/%s", pool->name);
	if (!proc_create_data(path, 0644, NULL, &imem_proc_ops, pool)) {
		struct proc_dir_entry *dir = proc_mkdir("jz", NULL);

		if (!dir || !proc_create_data(pool->name, 0644, dir,
					      &imem_proc_ops, pool)) {
			free_pages(virt, pool->max_order);
			return -ENOMEM;
		}
	}

	dev_info(dev, "%lu MiB at %pa reserved for the IPU (/proc/jz/%s)\n",
		 (unsigned long)imem_size(pool) >> 20, &pool->base, pool->name);
	return 0;
}

static int jz4740_imem_probe(struct platform_device *pdev)
{
	int err;

	err = imem_add_pool(&pdev->dev, &imem_pools[0]);
	if (err)
		return err;
	if (of_device_is_compatible(pdev->dev.of_node, "ingenic,jz4750-ipu") &&
	    imem_add_pool(&pdev->dev, &imem_pools[1]))
		dev_warn(&pdev->dev, "no /proc/jz/imem1\n");

	/* /proc/noah: the vendor NP6800 userland's IPU address node */
	if (!proc_create("noah/ipu_addr", 0444, NULL, &ipu_addr_proc_ops)) {
		struct proc_dir_entry *dir = proc_mkdir("noah", NULL);

		if (!dir || !proc_create("ipu_addr", 0444, dir,
					 &ipu_addr_proc_ops)) {
			dev_warn(&pdev->dev, "no /proc/noah/ipu_addr\n");
		}
	}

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

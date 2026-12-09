// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple M2 scaler and colour space converter ("MSR"), bring-up driver
 *
 * The S8000/S8003 (A9) scaler is the block iOS drives with
 * AppleM2ScalerCSCDriver through its AppleM2ScalerCSCHalMSR4 HAL (ADT
 * "scaler,s8000", hardware-version 3). It reads a source surface and writes a
 * destination surface through its own DART, scaling, converting colour space
 * and rotating on the way. There is no firmware: the host programs the source
 * and destination registers and starts a frame.
 *
 * This first driver only exposes debugfs files to check what is understood of
 * the block: the version register, a register dump, a soft reset, and one
 * NV12 to NV12 frame between two buffers it allocates. The register map comes
 * from reading the iOS 15 driver and is not documented anywhere else, so every
 * name here is a working name.
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

/* Global control. Write 1 then 0, and the read returns the version. */
#define MSR_VERSION		0x000
#define MSR_RESET		0x004
#define MSR_STATUS		0x00c
#define  MSR_STATUS_BUSY	BIT(0)
#define MSR_STATE		0x018
#define MSR_IRQ_EN		0x01c
#define  MSR_IRQ_DONE		BIT(0)
#define  MSR_IRQ_DEBUG		BIT(1)
#define  MSR_IRQ_RDWR_ERR	(BIT(3) | BIT(4))
#define  MSR_IRQ_ALL		(MSR_IRQ_DONE | MSR_IRQ_DEBUG | MSR_IRQ_RDWR_ERR)
#define MSR_IRQ_STATUS		0x020
#define MSR_FRAME_COUNT		0x024
#define MSR_START		0x080
#define MSR_ALPHA		0x090
#define MSR_DMA_CFG		0x094
#define MSR_UPDATE_MASK		0x098
#define MSR_DEBUG_STATUS	0x09c
#define MSR_INIT_A0		0x0a0
#define MSR_INIT_C00		0xc00

/* One window per surface, source at 0x100 and destination at 0x200 */
#define MSR_SRC			0x100
#define MSR_DST			0x200
#define  MSR_PL_FORMAT		0x00
#define  MSR_PL_ADDR_Y		0x04
#define  MSR_PL_ADDR_C		0x08
#define  MSR_PL_PITCH_Y		0x0c
#define  MSR_PL_PITCH_C		0x10
#define  MSR_PL_OFFSET_Y	0x14
#define  MSR_PL_OFFSET_C	0x18
#define  MSR_PL_RANGE		0x24
#define  MSR_PL_SIZE		0x28
#define   MSR_PL_SIZE_W		GENMASK(14, 0)
#define   MSR_PL_SIZE_H		GENMASK(30, 16)

#define MSR_ROTATION		0x300
#define MSR_CSC_CTRL		0x600
#define MSR_DITHER_CTRL		0xa00
#define MSR_SCALE0		0x1000
#define MSR_SCALE1		0x2000
#define  MSR_SCALE_EN		0x00
#define  MSR_SCALE_STEP_A	0x0c
#define  MSR_SCALE_STEP_B	0x10

/* Hardware format codes of 8-bit YCbCr in two planes, measured on the A9 */
#define MSR_FMT_NV12		0x10	/* 4:2:0 semi-planar */
#define MSR_FMT_NV16		0x11	/* 4:2:2 semi-planar */
/* The scale steps are unsigned 3.19 fixed point, shifted up by one */
#define MSR_STEP_FRAC		19

#define MSR_TIMEOUT_MS		500

/* The register windows iOS dumps for this HAL, [start, last] */
static const u32 msr_dump_ranges[][2] = {
	{ 0x0000, 0x0048 }, { 0x0080, 0x00e0 }, { 0x0100, 0x0128 },
	{ 0x0200, 0x0228 }, { 0x0300, 0x0300 }, { 0x0600, 0x063c },
	{ 0x0900, 0x0900 }, { 0x0a00, 0x0a7c }, { 0x0b00, 0x0b0c },
	{ 0x1000, 0x1010 }, { 0x1400, 0x187c }, { 0x2000, 0x2010 },
	{ 0x2400, 0x2b7c }, { 0x3000, 0x3300 }, { 0x3400, 0x342c },
	{ 0x3500, 0x353c }, { 0x3600, 0x363c }, { 0x3700, 0x37fc },
	{ 0x3800, 0x3ffc },
};

struct apple_msr {
	struct device *dev;
	void __iomem *regs;
	int irq;
	struct mutex lock;
	struct completion done;
	u32 irq_status;
	struct dentry *debugfs;
	char result[512];
};

static unsigned int fmt_code = MSR_FMT_NV12;
module_param(fmt_code, uint, 0644);
MODULE_PARM_DESC(fmt_code, "hardware format code for both surfaces (default 0x10, NV12; 0x11 is NV16)");

static void msr_write(struct apple_msr *msr, u32 reg, u32 val)
{
	writel(val, msr->regs + reg);
}

static u32 msr_read(struct apple_msr *msr, u32 reg)
{
	return readl(msr->regs + reg);
}

static irqreturn_t apple_msr_irq(int irq, void *data)
{
	struct apple_msr *msr = data;
	u32 status;

	status = msr_read(msr, MSR_IRQ_STATUS);
	if (!status)
		return IRQ_NONE;

	msr_write(msr, MSR_IRQ_EN, 0);
	msr_write(msr, MSR_IRQ_STATUS, status);
	msr->irq_status = status;
	complete(&msr->done);

	return IRQ_HANDLED;
}

/* The soft reset and the two writes iOS follows it with */
static void apple_msr_reset(struct apple_msr *msr)
{
	msr_write(msr, MSR_RESET, 1);
	msr_write(msr, MSR_RESET, 0);
	msr_write(msr, MSR_INIT_C00, 0x3ff);
	msr_write(msr, MSR_INIT_A0, 1);
}

static int apple_msr_get(struct apple_msr *msr)
{
	return pm_runtime_resume_and_get(msr->dev);
}

static void apple_msr_put(struct apple_msr *msr)
{
	pm_runtime_put_autosuspend(msr->dev);
}

static int apple_msr_info_show(struct seq_file *s, void *unused)
{
	struct apple_msr *msr = s->private;
	int ret;

	mutex_lock(&msr->lock);
	ret = apple_msr_get(msr);
	if (ret)
		goto out;

	msr_write(msr, MSR_VERSION, 1);
	msr_write(msr, MSR_VERSION, 0);
	seq_printf(s, "version     %#010x\n", msr_read(msr, MSR_VERSION));
	seq_printf(s, "status      %#010x\n", msr_read(msr, MSR_STATUS));
	seq_printf(s, "state       %#010x\n", msr_read(msr, MSR_STATE));
	seq_printf(s, "irq_en      %#010x\n", msr_read(msr, MSR_IRQ_EN));
	seq_printf(s, "irq_status  %#010x\n", msr_read(msr, MSR_IRQ_STATUS));
	seq_printf(s, "frames      %#010x\n", msr_read(msr, MSR_FRAME_COUNT));
	seq_printf(s, "debug       %#010x\n", msr_read(msr, MSR_DEBUG_STATUS));

	apple_msr_put(msr);
out:
	mutex_unlock(&msr->lock);
	return ret;
}
DEFINE_SHOW_ATTRIBUTE(apple_msr_info);

static int apple_msr_regs_show(struct seq_file *s, void *unused)
{
	struct apple_msr *msr = s->private;
	unsigned int i;
	u32 reg;
	int ret;

	mutex_lock(&msr->lock);
	ret = apple_msr_get(msr);
	if (ret)
		goto out;

	for (i = 0; i < ARRAY_SIZE(msr_dump_ranges); i++) {
		for (reg = msr_dump_ranges[i][0]; reg <= msr_dump_ranges[i][1];
		     reg += 4) {
			if (!(reg & 0xf))
				seq_printf(s, "%s%04x:", reg == msr_dump_ranges[i][0] ? "" : "\n",
					   reg);
			else if (reg == msr_dump_ranges[i][0])
				seq_printf(s, "%04x:%*s", reg & ~0xf, (reg & 0xf) / 4 * 9, "");
			seq_printf(s, " %08x", msr_read(msr, reg));
		}
		seq_puts(s, "\n");
	}

	apple_msr_put(msr);
out:
	mutex_unlock(&msr->lock);
	return ret;
}
DEFINE_SHOW_ATTRIBUTE(apple_msr_regs);

static ssize_t apple_msr_reset_write(struct file *file, const char __user *buf,
				     size_t count, loff_t *ppos)
{
	struct apple_msr *msr = file->private_data;
	int ret;

	mutex_lock(&msr->lock);
	ret = apple_msr_get(msr);
	if (!ret) {
		apple_msr_reset(msr);
		dev_info(msr->dev, "reset, frame count %u\n",
			 msr_read(msr, MSR_FRAME_COUNT));
		apple_msr_put(msr);
	}
	mutex_unlock(&msr->lock);

	return ret ? ret : count;
}

static const struct file_operations apple_msr_reset_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = apple_msr_reset_write,
};

struct msr_surface {
	u32 width, height, pitch;
	size_t size;
	void *cpu;
	dma_addr_t iova;
};

static int msr_surface_alloc(struct apple_msr *msr, struct msr_surface *surf,
			     u32 width, u32 height)
{
	surf->width = width;
	surf->height = height;
	surf->pitch = ALIGN(width, 64);
	/*
	 * Room for a chroma plane of full height, so that the 4:2:2 and other
	 * format codes tried with fmt_code stay inside the buffer.
	 */
	surf->size = surf->pitch * height * 2;
	surf->cpu = dma_alloc_coherent(msr->dev, surf->size, &surf->iova,
				       GFP_KERNEL);
	return surf->cpu ? 0 : -ENOMEM;
}

static void msr_surface_free(struct apple_msr *msr, struct msr_surface *surf)
{
	if (surf->cpu)
		dma_free_coherent(msr->dev, surf->size, surf->cpu, surf->iova);
}

static void msr_program_surface(struct apple_msr *msr, u32 base,
				const struct msr_surface *surf)
{
	u32 chroma = surf->iova + surf->pitch * surf->height;

	msr_write(msr, base + MSR_PL_FORMAT, fmt_code & 0x3f);
	msr_write(msr, base + MSR_PL_ADDR_Y, surf->iova);
	msr_write(msr, base + MSR_PL_ADDR_C, chroma);
	msr_write(msr, base + MSR_PL_PITCH_Y, surf->pitch);
	msr_write(msr, base + MSR_PL_PITCH_C, surf->pitch);
	msr_write(msr, base + MSR_PL_OFFSET_Y, 0);
	msr_write(msr, base + MSR_PL_OFFSET_C, 0);
	msr_write(msr, base + MSR_PL_RANGE, BIT(31));
	msr_write(msr, base + MSR_PL_SIZE,
		  FIELD_PREP(MSR_PL_SIZE_W, surf->width) |
		  FIELD_PREP(MSR_PL_SIZE_H, surf->height));
}

static u32 msr_step(u32 in, u32 out)
{
	return (u32)(((u64)in << MSR_STEP_FRAC) / out) << 1;
}

static void msr_fill_source(struct msr_surface *src)
{
	u8 *p = src->cpu;
	u32 x, y;

	for (y = 0; y < src->height; y++)
		for (x = 0; x < src->width; x++)
			p[y * src->pitch + x] = (x + 3 * y) & 0xff;

	p += src->pitch * src->height;
	for (y = 0; y < src->height / 2; y++)
		for (x = 0; x < src->width; x += 2) {
			p[y * src->pitch + x] = 0x40 + ((x / 2 + y) & 0x7f);
			p[y * src->pitch + x + 1] = 0xc0 - ((x / 2 + y) & 0x7f);
		}
}

/* Count the bytes of the visible area that differ, report the first one */
static u32 msr_compare(const struct msr_surface *a, const struct msr_surface *b,
		       u32 *first)
{
	const u8 *pa = a->cpu, *pb = b->cpu;
	u32 rows = a->height + a->height / 2;
	u32 x, y, bad = 0;

	*first = U32_MAX;
	for (y = 0; y < rows; y++)
		for (x = 0; x < a->width; x++)
			if (pa[y * a->pitch + x] != pb[y * b->pitch + x]) {
				if (!bad)
					*first = y << 16 | x;
				bad++;
			}
	return bad;
}

static u32 msr_count_untouched(const struct msr_surface *s, u8 fill)
{
	const u8 *p = s->cpu;
	u32 rows = s->height + s->height / 2;
	u32 x, y, n = 0;

	for (y = 0; y < rows; y++)
		for (x = 0; x < s->width; x++)
			n += p[y * s->pitch + x] == fill;
	return n;
}

static int apple_msr_run(struct apple_msr *msr, u32 sw, u32 sh, u32 dw, u32 dh)
{
	struct msr_surface src = {}, dst = {};
	bool scale = sw != dw || sh != dh;
	unsigned long left;
	u32 bad = 0, first = U32_MAX, untouched, below = 0, i;
	const u8 *tail;
	int ret;

	ret = msr_surface_alloc(msr, &src, sw, sh);
	if (!ret)
		ret = msr_surface_alloc(msr, &dst, dw, dh);
	if (ret)
		goto free;

	msr_fill_source(&src);
	memset(dst.cpu, 0x5a, dst.size);
	/* the buffers are coherent; make sure the CPU writes are out */
	wmb();

	ret = apple_msr_get(msr);
	if (ret)
		goto free;

	apple_msr_reset(msr);
	reinit_completion(&msr->done);
	msr->irq_status = 0;

	msr_program_surface(msr, MSR_SRC, &src);
	msr_program_surface(msr, MSR_DST, &dst);
	msr_write(msr, MSR_ROTATION, 0);
	msr_write(msr, MSR_CSC_CTRL, 0);
	msr_write(msr, MSR_DITHER_CTRL, 0);
	msr_write(msr, MSR_ALPHA, 0x3ff);
	msr_write(msr, MSR_DMA_CFG, 0xe0);

	if (scale) {
		msr_write(msr, MSR_SCALE0 + MSR_SCALE_STEP_A, msr_step(sh, dh));
		msr_write(msr, MSR_SCALE0 + MSR_SCALE_STEP_B, msr_step(sh, dh));
		msr_write(msr, MSR_SCALE0 + MSR_SCALE_EN, 1);
		msr_write(msr, MSR_SCALE1 + MSR_SCALE_STEP_A, msr_step(sw, dw));
		msr_write(msr, MSR_SCALE1 + MSR_SCALE_STEP_B, msr_step(sw, dw));
		msr_write(msr, MSR_SCALE1 + MSR_SCALE_EN, 1);
	} else {
		msr_write(msr, MSR_SCALE0 + MSR_SCALE_EN, 0);
		msr_write(msr, MSR_SCALE1 + MSR_SCALE_EN, 0);
	}

	msr_write(msr, MSR_IRQ_EN, MSR_IRQ_ALL);
	msr_write(msr, MSR_UPDATE_MASK, 0xfffffffe);
	msr_write(msr, MSR_START, 1);

	left = wait_for_completion_timeout(&msr->done,
					   msecs_to_jiffies(MSR_TIMEOUT_MS));
	/* order the buffer reads after the completion */
	rmb();

	if (!left) {
		snprintf(msr->result, sizeof(msr->result),
			 "timeout: irq_status %#x status %#x state %#x frames %u debug %#x\n",
			 msr_read(msr, MSR_IRQ_STATUS), msr_read(msr, MSR_STATUS),
			 msr_read(msr, MSR_STATE), msr_read(msr, MSR_FRAME_COUNT),
			 msr_read(msr, MSR_DEBUG_STATUS));
		msr_write(msr, MSR_IRQ_EN, 0);
		apple_msr_reset(msr);
		ret = -ETIMEDOUT;
		goto put;
	}

	untouched = msr_count_untouched(&dst, 0x5a);
	/* bytes written below the NV12 chroma rows: a 4:2:2 or larger layout */
	tail = (const u8 *)dst.cpu + dst.pitch * (dh + dh / 2);
	for (i = 0; i < dst.pitch * (dh - dh / 2); i++)
		below += tail[i] != 0x5a;
	if (!scale)
		bad = msr_compare(&src, &dst, &first);

	snprintf(msr->result, sizeof(msr->result),
		 "%ux%u -> %ux%u fmt %#x: irq_status %#x frames %u debug %#x, %u bytes left at fill, %u differ (first at y %u x %u), %u written below the NV12 chroma\n",
		 sw, sh, dw, dh, fmt_code, msr->irq_status,
		 msr_read(msr, MSR_FRAME_COUNT), msr_read(msr, MSR_DEBUG_STATUS),
		 untouched, bad, first >> 16, first & 0xffff, below);
	if (!(msr->irq_status & MSR_IRQ_DONE) || bad)
		ret = -EIO;

put:
	dev_info(msr->dev, "%s", msr->result);
	apple_msr_put(msr);
free:
	msr_surface_free(msr, &dst);
	msr_surface_free(msr, &src);
	return ret;
}

static ssize_t apple_msr_frame_write(struct file *file, const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct apple_msr *msr = file->private_data;
	u32 sw, sh, dw, dh;
	char buf[64];
	int n, ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	n = sscanf(buf, "%u %u %u %u", &sw, &sh, &dw, &dh);
	if (n == 2) {
		dw = sw;
		dh = sh;
	} else if (n != 4) {
		return -EINVAL;
	}
	if (sw < 16 || sh < 16 || dw < 16 || dh < 16 || sw > 4096 ||
	    sh > 4096 || dw > 4096 || dh > 4096 || (sw | sh | dw | dh) & 1)
		return -EINVAL;

	mutex_lock(&msr->lock);
	ret = apple_msr_run(msr, sw, sh, dw, dh);
	mutex_unlock(&msr->lock);

	return ret ? ret : count;
}

static ssize_t apple_msr_frame_read(struct file *file, char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct apple_msr *msr = file->private_data;

	return simple_read_from_buffer(ubuf, count, ppos, msr->result,
				       strnlen(msr->result, sizeof(msr->result)));
}

static const struct file_operations apple_msr_frame_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = apple_msr_frame_read,
	.write = apple_msr_frame_write,
};

static int apple_msr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_msr *msr;
	int ret;

	msr = devm_kzalloc(dev, sizeof(*msr), GFP_KERNEL);
	if (!msr)
		return -ENOMEM;

	msr->dev = dev;
	mutex_init(&msr->lock);
	init_completion(&msr->done);
	platform_set_drvdata(pdev, msr);

	msr->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(msr->regs))
		return PTR_ERR(msr->regs);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	msr->irq = platform_get_irq(pdev, 0);
	if (msr->irq < 0)
		return msr->irq;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, msr->irq, apple_msr_irq, 0, dev_name(dev),
			       msr);
	if (ret)
		return ret;

	msr->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("info", 0400, msr->debugfs, msr, &apple_msr_info_fops);
	debugfs_create_file("regs", 0400, msr->debugfs, msr, &apple_msr_regs_fops);
	debugfs_create_file("reset", 0200, msr->debugfs, msr, &apple_msr_reset_fops);
	debugfs_create_file("frame", 0600, msr->debugfs, msr, &apple_msr_frame_fops);

	dev_info(dev, "M2 scaler bring-up driver, debugfs %s\n", dev_name(dev));
	return 0;
}

static void apple_msr_remove(struct platform_device *pdev)
{
	struct apple_msr *msr = platform_get_drvdata(pdev);

	debugfs_remove_recursive(msr->debugfs);
}

static const struct of_device_id apple_msr_of_match[] = {
	{ .compatible = "apple,s8000-scaler" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_msr_of_match);

static struct platform_driver apple_msr_driver = {
	.driver = {
		.name = "apple-msr",
		.of_match_table = apple_msr_of_match,
	},
	.probe = apple_msr_probe,
	.remove = apple_msr_remove,
};
module_platform_driver(apple_msr_driver);

MODULE_DESCRIPTION("Apple M2 scaler bring-up driver");
MODULE_LICENSE("Dual MIT/GPL");

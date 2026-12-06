// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A8 (T7000) VXD video decoder: hardware core.
 *
 * Copyright (c) 2026 Jeroen Trappers
 *
 * The A8's decoder is an Imagination MSVDX core with an MTX microcontroller running firmware the user extracts
 * from their own iOS kernelcache (tools/video/vxd-fw-extract.py -> apple/vxd-t7000.bin). The sequences below follow
 * AppleVXD393 3.28.7 (iOS 12.5.8), which in turn follows Imagination's MSVDX code as found in Intel's Cedarview
 * driver; see re/VIDEO-A8.md for the derivation.
 *
 * Probing touches no hardware. The firmware boots when the first V4L2 context starts streaming (or through debugfs
 * apple-vxd-t7000/boot) and stays up, with the power domain on, while a context streams. Decode jobs run one at a
 * time: one RENDER message (0x81) per slice segment, the last one answered by a completion message (0xc0) through
 * the MTX interrupt; a watchdog fails a job that gets no answer within a second and restarts the firmware.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "apple-vxd-t7000.h"

/* MTX */
#define VXD_MTX_ENABLE			0x000
#define VXD_MTX_KICK			0x080
#define VXD_MTX_RW_DATA			0x0f8
#define VXD_MTX_RW_REQUEST		0x0fc
#define  VXD_MTX_RW_DREADY		BIT(31)
#define  VXD_MTX_RW_RNW			BIT(16)
#define  VXD_MTX_REG_PC			5
#define VXD_MTX_RAM_ACCESS_CONTROL	0x108
#define VXD_MTX_SOFT_RESET		0x200
#define VXD_MTX_SYSC_TIMERDIV		0x208
#define VXD_MTX_SYSC_CDMAC		0x340
#define VXD_MTX_SYSC_CDMAA		0x344
#define VXD_MTX_SYSC_CDMAS0		0x348
#define VXD_MTX_SYSC_CDMAT		0x350
/* DMAC channel 0 */
#define VXD_DMAC_SETUP			0x500
#define VXD_DMAC_COUNT			0x504
#define  VXD_DMAC_COUNT_EN		BIT(16)
#define VXD_DMAC_PERIPH			0x508
#define VXD_DMAC_IRQ_STAT		0x50c
#define  VXD_DMAC_TRANSFER_FIN		BIT(17)
#define VXD_DMAC_PERIPH_ADDR		0x514
/* core */
#define VXD_CONTROL			0x600
#define  VXD_CONTROL_SOFT_RESET		BIT(8)
#define  VXD_CONTROL_DMAC_CH0_SEL	BIT(12)
#define  VXD_CONTROL_RESETS		0x11310000
#define VXD_INTERRUPT_STATUS		0x608
#define VXD_INTERRUPT_CLEAR		0x60c
#define VXD_HOST_INTERRUPT_ENABLE	0x610
#define  VXD_IRQ_MTX			BIT(14)
#define  VXD_IRQ_MMU_FAULT		GENMASK(11, 8)
#define VXD_MAN_CLK_ENABLE		0x620
#define VXD_CORE_ID			0x630
#define VXD_CORE_REV			0x640
#define VXD_MMU_CONTROL0		0x680
#define  VXD_MMU_PAUSE			2
#define VXD_MMU_BANK_INDEX		0x688
#define VXD_MMU_STATUS			0x68c
#define VXD_MMU_A8_690			0x690	/* AppleVXD393 writes 4; not in Intel's headers */
#define VXD_MMU_DIR_LIST_BASE0		0x694
#define VXD_MMU_MEM_REQ			0x6d0
#define VXD_MMU_TILE_BASE0		0x6d4	/* AppleVXD393 writes 4 */
#define VXD_MTX_DEBUG			0x6f0
#define VXD_RENDEC_CONTROL1		0x86c
/* comms area in the MTX data RAM window */
#define VXD_RAM			0x2000
#define VXD_COMMS_FW_STATUS		0x2fd0
#define VXD_COMMS_MSG_COUNTER		0x2fdc
#define VXD_COMMS_SIGNATURE		0x2fe0
#define  VXD_SIGNATURE_UP		0xa5a5a5a5
#define VXD_COMMS_TO_HOST_BUF		0x2fe4
#define VXD_COMMS_TO_HOST_RD		0x2fe8
#define VXD_COMMS_TO_HOST_WR		0x2fec
#define VXD_COMMS_TO_MTX_BUF		0x2ff0
#define VXD_COMMS_TO_MTX_RD		0x2ff4
#define VXD_COMMS_OFFSET_FLAGS		0x2ff8
#define VXD_COMMS_TO_MTX_WR		0x2ffc

#define VXD_MSG_INIT			0x80
#define VXD_MSG_RENDER			0x81
#define VXD_MSG_PADDING			0x00
#define VXD_MSG_COMPLETED		0xc0
#define VXD_MSG_HW_PANIC		0xc7
#define VXD_COMPLETED_ERROR		BIT(27)	/* completion word 2 */

#define VXD_FW_NAME			"apple/vxd-t7000.bin"
#define VXD_VLC_NAME			"apple/vxd-t7000-vlc.bin"
#define VXD_VLC_SIZE			0x440
#define VXD_JOB_MAX			SZ_1M
#define VXD_FW_SIZE			0xe000
#define VXD_FW_PC			0x80900000
#define VXD_RENDEC_A_SIZE		0x100000
#define VXD_RENDEC_B_SIZE		0x40000
#define VXD_NALU_SIZE			0x400
#define VXD_INTRA_SIZE			SZ_64K
#define VXD_PRELOAD_SIZE		SZ_4K

static unsigned int dmac_periph_addr = VXD_MTX_SYSC_CDMAT | 0x7f0000;
module_param(dmac_periph_addr, uint, 0644);
MODULE_PARM_DESC(dmac_periph_addr, "DMAC peripheral address for the firmware upload (AppleVXD393: CDMAT | core bits)");
static bool bridge = true;
module_param(bridge, bool, 0644);
MODULE_PARM_DESC(bridge, "write the ADT bridge-settings-5 values after power-on, as ApplePMGR does");
static bool keep_powered;
module_param(keep_powered, bool, 0644);
MODULE_PARM_DESC(keep_powered, "keep the firmware running (and the decoder powered) after the last stream stops");
static unsigned int mmu_inval;
module_param(mmu_inval, uint, 0644);
MODULE_PARM_DESC(mmu_inval, "after page-table changes set bit 0 of the RENDER page-directory word (psb's MMU invalidate; unverified on the A8)");

/* ------------------------------------------------------------------------------------------------------------ */

static u32 vxd_rd(struct apple_vxd *v, u32 off)
{
	return readl(v->regs + off);
}

static void vxd_wr(struct apple_vxd *v, u32 off, u32 val)
{
	writel(val, v->regs + off);
}

static int vxd_poll(struct apple_vxd *v, u32 off, u32 mask, u32 val, unsigned int tries, unsigned int delay_us)
{
	u32 r = 0;

	while (tries--) {
		r = vxd_rd(v, off);
		if ((r & mask) == val)
			return 0;
		fsleep(delay_us);
	}
	dev_err(v->dev, "poll 0x%x & 0x%x == 0x%x timed out (0x%08x)\n", off, mask, val, r);
	return -ETIMEDOUT;
}

/* ---- decoder MMU ---------------------------------------------------------------------------------------------- */

/* PTE / PDE: ((pa >> 8) & 0xfffffff0) | valid (40-bit physical addresses) */
static u32 vxd_mmu_entry(dma_addr_t pa)
{
	return (lower_32_bits(pa >> 8) & 0xfffffff0) | 1;
}

static int vxd_alloc(struct apple_vxd *v, struct vxd_buf *b, size_t size)
{
	b->size = size;
	b->va = 0;
	b->cpu = dma_alloc_coherent(v->dev, size, &b->dma, GFP_KERNEL);
	return b->cpu ? 0 : -ENOMEM;
}

static void vxd_free(struct apple_vxd *v, struct vxd_buf *b)
{
	if (b->cpu)
		dma_free_coherent(v->dev, b->size, b->cpu, b->dma);
	b->cpu = NULL;
}

static int vxd_mmu_init(struct apple_vxd *v)
{
	u32 *pd;
	int i, ret;

	ret = vxd_alloc(v, &v->pd, SZ_64K);
	ret = ret ?: vxd_alloc(v, &v->pt, VXD_MMU_NPT * SZ_4K);
	ret = ret ?: vxd_alloc(v, &v->dummy, SZ_4K);
	if (ret)
		return ret;
	if (v->pd.dma & (SZ_64K - 1))
		dev_warn(v->dev, "page directory at %pad is not 64 KB aligned\n", &v->pd.dma);
	pd = v->pd.cpu;
	for (i = 0; i < 1024; i++)
		pd[i] = vxd_mmu_entry(i < VXD_MMU_NPT ? v->pt.dma + i * SZ_4K : v->dummy.dma);
	v->va_map = bitmap_zalloc(VXD_MMU_PAGES, GFP_KERNEL);
	if (!v->va_map)
		return -ENOMEM;
	set_bit(0, v->va_map);	/* VA page 0 reserved */
	v->va_next = 1;
	wmb();	/* page tables in memory before the decoder walks them */
	return 0;
}

/*
 * Map @size bytes of physically contiguous memory at @dma (4 KB aligned) into the decoder MMU. VA ranges are
 * handed out next-fit, so a freed range comes back only after the allocator went once around the 1 GB space: the
 * A8 has no known host-side MMU invalidate, and this keeps stale translations of a freed range from mattering.
 */
int vxd_mmu_map(struct apple_vxd *v, dma_addr_t dma, size_t size, u32 *va)
{
	u32 *pt = v->pt.cpu, n = DIV_ROUND_UP(size, SZ_4K), i;
	unsigned long start;

	if (!n || dma & (SZ_4K - 1))
		return -EINVAL;
	mutex_lock(&v->mmu_lock);
	start = bitmap_find_next_zero_area(v->va_map, VXD_MMU_PAGES, v->va_next, n, 0);
	if (start >= VXD_MMU_PAGES)
		start = bitmap_find_next_zero_area(v->va_map, VXD_MMU_PAGES, 1, n, 0);
	if (start >= VXD_MMU_PAGES) {
		mutex_unlock(&v->mmu_lock);
		dev_err(v->dev, "decoder MMU: no room for %u pages\n", n);
		return -ENOSPC;
	}
	bitmap_set(v->va_map, start, n);
	v->va_next = start + n;
	for (i = 0; i < n; i++)
		pt[start + i] = vxd_mmu_entry(dma + (dma_addr_t)i * SZ_4K);
	wmb();	/* PTEs in memory before the VA is handed to a job */
	v->mmu_dirty = true;
	mutex_unlock(&v->mmu_lock);
	*va = start << 12;
	return 0;
}

void vxd_mmu_unmap(struct apple_vxd *v, u32 va, size_t size)
{
	u32 *pt = v->pt.cpu, n = DIV_ROUND_UP(size, SZ_4K), first = va >> 12, i;

	if (!va || !n || first + n > VXD_MMU_PAGES)
		return;
	mutex_lock(&v->mmu_lock);
	for (i = 0; i < n; i++)
		pt[first + i] = 0;
	wmb();	/* PTEs cleared before the range can be reused */
	bitmap_clear(v->va_map, first, n);
	v->mmu_dirty = true;
	mutex_unlock(&v->mmu_lock);
}

/* a zeroed coherent buffer, mapped into the decoder MMU */
int vxd_buf_new(struct apple_vxd *v, struct vxd_buf *b, size_t size)
{
	int ret = vxd_alloc(v, b, PAGE_ALIGN(size));

	if (ret)
		return ret;
	memset(b->cpu, 0, b->size);
	ret = vxd_mmu_map(v, b->dma, b->size, &b->va);
	if (ret)
		vxd_free(v, b);
	return ret;
}

void vxd_buf_del(struct apple_vxd *v, struct vxd_buf *b)
{
	if (!b->cpu)
		return;
	vxd_mmu_unmap(v, b->va, b->size);
	vxd_free(v, b);
	b->va = 0;
}

/* ---- reset, firmware upload and start ------------------------------------------------------------------------- */

/* MSVDXReset (AppleVXD393, = cdv psb_msvdx_reset) */
static int vxd_reset(struct apple_vxd *v)
{
	int ret;

	vxd_wr(v, VXD_MAN_CLK_ENABLE, 1);
	if (vxd_rd(v, VXD_MAN_CLK_ENABLE) != 1)
		dev_warn(v->dev, "MAN_CLK_ENABLE reads 0x%08x\n", vxd_rd(v, VXD_MAN_CLK_ENABLE));
	vxd_wr(v, VXD_MAN_CLK_ENABLE, 0x7f);
	vxd_wr(v, VXD_MTX_ENABLE, 0);
	ret = vxd_poll(v, VXD_MTX_ENABLE, 1, 0, 99, 1000);
	if (ret)
		return ret;
	vxd_wr(v, VXD_MMU_CONTROL0, VXD_MMU_PAUSE);
	ret = vxd_poll(v, VXD_MMU_MEM_REQ, 0xff, 0, 1000, 1000);
	if (ret)
		return ret;
	vxd_wr(v, VXD_RENDEC_CONTROL1, vxd_rd(v, VXD_RENDEC_CONTROL1) | 0x08000000);
	vxd_wr(v, VXD_CONTROL, VXD_CONTROL_RESETS);
	vxd_rd(v, VXD_CONTROL);
	vxd_wr(v, VXD_CONTROL, 0);
	ret = vxd_poll(v, VXD_MMU_MEM_REQ, 0xff, 0, 100, 1000);
	if (ret)
		return ret;
	vxd_wr(v, VXD_CONTROL, VXD_CONTROL_SOFT_RESET);
	ret = vxd_poll(v, VXD_CONTROL, VXD_CONTROL_SOFT_RESET, 0, 1000, 1000);
	if (ret)
		return ret;
	vxd_wr(v, VXD_CONTROL, 0);
	vxd_rd(v, VXD_CONTROL);
	vxd_wr(v, VXD_HOST_INTERRUPT_ENABLE, 0);
	vxd_wr(v, VXD_INTERRUPT_CLEAR, 0xffffffff);
	return 0;
}

/* the MTX's register bus taken from the debug interface (AppleVXD393 0x…6c55f0 / 0x…6c4de0) */
static int vxd_mtx_bus_take(struct apple_vxd *v)
{
	vxd_wr(v, VXD_MTX_DEBUG, 6);
	return vxd_poll(v, VXD_MTX_DEBUG, 0x18, 0, 100, 100);
}

static void vxd_mtx_bus_release(struct apple_vxd *v)
{
	vxd_wr(v, VXD_MTX_DEBUG, 4);
}

static int vxd_mtx_upload(struct apple_vxd *v)
{
	u32 words = VXD_FW_SIZE / 4, saved;
	int ret;

	ret = vxd_mtx_bus_take(v);
	if (ret)
		return ret;
	saved = vxd_rd(v, VXD_MTX_RAM_ACCESS_CONTROL);
	vxd_wr(v, VXD_MTX_SYSC_CDMAA, 0);
	vxd_wr(v, VXD_MTX_SYSC_CDMAC, 0x10000 | words);
	vxd_wr(v, VXD_CONTROL, vxd_rd(v, VXD_CONTROL) & ~VXD_CONTROL_DMAC_CH0_SEL);
	vxd_wr(v, VXD_DMAC_IRQ_STAT, 0);
	vxd_wr(v, VXD_MMU_BANK_INDEX, 0);
	vxd_wr(v, VXD_MMU_DIR_LIST_BASE0, lower_32_bits(v->pd.dma >> 8));
	vxd_wr(v, VXD_DMAC_SETUP, v->fw.va);
	vxd_wr(v, VXD_DMAC_COUNT, words);
	vxd_wr(v, VXD_DMAC_PERIPH, 0x01000000);
	vxd_wr(v, VXD_DMAC_PERIPH_ADDR, dmac_periph_addr);
	vxd_wr(v, VXD_DMAC_COUNT, VXD_DMAC_COUNT_EN | words);
	ret = vxd_poll(v, VXD_DMAC_IRQ_STAT, VXD_DMAC_TRANSFER_FIN, VXD_DMAC_TRANSFER_FIN, 1000, 1000);
	if (!ret && !(vxd_rd(v, VXD_MTX_SYSC_CDMAS0) & 1))
		dev_warn(v->dev, "CDMAS0 0x%08x after the upload\n", vxd_rd(v, VXD_MTX_SYSC_CDMAS0));
	vxd_wr(v, VXD_MTX_RAM_ACCESS_CONTROL, saved);
	vxd_mtx_bus_release(v);
	if (ret)
		dev_err(v->dev, "firmware DMA: DMAC_IRQ_STAT 0x%08x COUNT 0x%08x CDMAS0 0x%08x MMU_STATUS 0x%08x\n",
			vxd_rd(v, VXD_DMAC_IRQ_STAT), vxd_rd(v, VXD_DMAC_COUNT), vxd_rd(v, VXD_MTX_SYSC_CDMAS0),
			vxd_rd(v, VXD_MMU_STATUS));
	return ret;
}

static int vxd_mtx_set_pc(struct apple_vxd *v, u32 pc)
{
	int ret = vxd_mtx_bus_take(v);

	if (ret)
		return ret;
	vxd_wr(v, VXD_MTX_RW_DATA, pc);
	vxd_wr(v, VXD_MTX_RW_REQUEST, VXD_MTX_REG_PC);
	ret = vxd_poll(v, VXD_MTX_RW_REQUEST, VXD_MTX_RW_DREADY, VXD_MTX_RW_DREADY, 100, 100);
	if (!ret) {
		vxd_wr(v, VXD_MTX_RW_REQUEST, VXD_MTX_REG_PC | VXD_MTX_RW_RNW);
		ret = vxd_poll(v, VXD_MTX_RW_REQUEST, VXD_MTX_RW_DREADY, VXD_MTX_RW_DREADY, 100, 100);
		if (!ret && vxd_rd(v, VXD_MTX_RW_DATA) != pc)
			dev_warn(v->dev, "MTX PC reads 0x%08x\n", vxd_rd(v, VXD_MTX_RW_DATA));
	}
	vxd_mtx_bus_release(v);
	return ret;
}

/* MTXMsgSend: words into the to-MTX ring, the write index, a kick. Waits up to 100 ms for room. */
static int vxd_send(struct apple_vxd *v, const u32 *msg)
{
	u32 nw = ((msg[0] & 0x7f) + 3) / 4, rd, wr, i;
	unsigned int tries = 200;

	wr = vxd_rd(v, VXD_COMMS_TO_MTX_WR);
	if (wr + nw > v->to_mtx_size) {
		u32 pad = (v->to_mtx_size - wr) * 4;

		while (vxd_rd(v, VXD_COMMS_TO_MTX_RD) > wr || !vxd_rd(v, VXD_COMMS_TO_MTX_RD)) {
			if (!tries--)
				return -EBUSY;
			fsleep(500);
		}
		vxd_wr(v, VXD_RAM + v->to_mtx_off + wr * 4, (pad & 0x7f) | VXD_MSG_PADDING << 8);
		vxd_wr(v, VXD_COMMS_TO_MTX_WR, 0);
		vxd_wr(v, VXD_MTX_KICK, 1);
		wr = 0;
	}
	for (;;) {
		rd = vxd_rd(v, VXD_COMMS_TO_MTX_RD);
		if (rd <= wr || rd > wr + nw)
			break;
		if (!tries--)
			return -EBUSY;
		fsleep(500);
	}
	for (i = 0; i < nw; i++)
		vxd_wr(v, VXD_RAM + v->to_mtx_off + (wr + i) * 4, msg[i]);
	vxd_wr(v, VXD_COMMS_TO_MTX_WR, (wr + nw) % v->to_mtx_size);
	vxd_wr(v, VXD_MTX_KICK, 1);
	return 0;
}

/* ---- jobs ------------------------------------------------------------------------------------------------------ */

static bool vxd_fence_in(const struct vxd_job *job, u16 fence)
{
	return (u16)(fence - job->fence_first) <= (u16)(job->fence_last - job->fence_first);
}

/* a message of type >= 0xc0 from the firmware (interrupt context) */
static void vxd_job_msg(struct apple_vxd *v, const u32 *w)
{
	u32 type = (w[0] >> 8) & 0xff;
	u16 fence = w[0] >> 16;
	struct vxd_job *job;
	unsigned long flags;
	int err;

	spin_lock_irqsave(&v->job_lock, flags);
	job = v->job;
	if (!job || !vxd_fence_in(job, fence) || (type == VXD_MSG_COMPLETED && fence != job->fence_last)) {
		spin_unlock_irqrestore(&v->job_lock, flags);
		dev_dbg(v->dev, "fw msg 0x%02x fence %u: no job waits for it\n", type, fence);
		return;
	}
	v->job = NULL;
	spin_unlock_irqrestore(&v->job_lock, flags);
	cancel_delayed_work(&v->watchdog);

	memcpy(job->reply, w, sizeof(job->reply));
	job->us = ktime_us_delta(ktime_get(), job->t0);
	err = 0;
	if (type != VXD_MSG_COMPLETED) {
		dev_err(v->dev, "fence %u: firmware message 0x%02x %08x %08x %08x %08x; restarting the firmware\n",
			fence, type, w[0], w[1], w[2], w[3]);
		v->need_restart = true;
		err = -EIO;
	} else if (w[2] & VXD_COMPLETED_ERROR) {
		dev_warn_ratelimited(v->dev, "fence %u: decode error, last MB 0x%x, flags 0x%08x\n", fence, w[1],
				     w[2]);
		err = -EIO;
	}
	job->done(v, job, err);
}

static void vxd_drain(struct apple_vxd *v)
{
	u32 rd = vxd_rd(v, VXD_COMMS_TO_HOST_RD), wr = vxd_rd(v, VXD_COMMS_TO_HOST_WR);

	while (rd != wr && v->to_host_size) {
		u32 w0 = vxd_rd(v, VXD_RAM + v->to_host_off + rd * 4), nw = ((w0 & 0x7f) + 3) / 4, i;
		u32 w[8] = { w0 };

		for (i = 1; i < nw && i < ARRAY_SIZE(w); i++)
			w[i] = vxd_rd(v, VXD_RAM + v->to_host_off + ((rd + i) % v->to_host_size) * 4);
		dev_dbg(v->dev, "fw msg 0x%02x (%u bytes): %08x %08x %08x %08x %08x\n", (w0 >> 8) & 0xff, w0 & 0x7f,
			w[0], w[1], w[2], w[3], w[4]);
		v->msgs++;
		rd = (rd + (nw ? nw : 1)) % v->to_host_size;
		vxd_wr(v, VXD_COMMS_TO_HOST_RD, rd);
		if (((w0 >> 8) & 0xff) >= VXD_MSG_COMPLETED)	/* CMD_COMPLETED / FAILED / HW_PANIC ... */
			vxd_job_msg(v, w);
		wr = vxd_rd(v, VXD_COMMS_TO_HOST_WR);
	}
}

static irqreturn_t vxd_irq(int irq, void *data)
{
	struct apple_vxd *v = data;
	u32 st;

	if (!READ_ONCE(v->up))
		return IRQ_NONE;
	st = vxd_rd(v, VXD_INTERRUPT_STATUS);
	if (!(st & (VXD_IRQ_MTX | VXD_IRQ_MMU_FAULT)))
		return IRQ_NONE;
	vxd_wr(v, VXD_INTERRUPT_CLEAR, st & (VXD_IRQ_MTX | VXD_IRQ_MMU_FAULT));
	if (st & VXD_IRQ_MMU_FAULT)
		dev_err_ratelimited(v->dev, "MMU fault at 0x%08x (status 0x%08x)\n",
				    vxd_rd(v, VXD_MMU_STATUS) & 0xfffff000, st);
	if (st & VXD_IRQ_MTX)
		vxd_drain(v);
	return IRQ_HANDLED;
}

/* ---- power and firmware state --------------------------------------------------------------------------------- */

static void vxd_bridge_setup(struct apple_vxd *v)
{
	int i;

	if (!bridge || !v->bridge)
		return;
	for (i = 0; i + 1 < v->bridge_n; i += 2)
		writel(v->bridge_cfg[i + 1], v->bridge + v->bridge_cfg[i]);
}

/* the buffers the firmware and every job need, allocated once */
static int vxd_bufs_init(struct apple_vxd *v)
{
	const struct firmware *fw;
	int ret;

	if (!v->fw.cpu) {
		ret = vxd_buf_new(v, &v->fw, VXD_FW_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->rendec_a, VXD_RENDEC_A_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->rendec_b, VXD_RENDEC_B_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->nalu, VXD_NALU_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->intra, VXD_INTRA_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->preload, VXD_PRELOAD_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->cmd, VXD_MAX_SLICES * VXD_SEG_SIZE);
		if (ret)
			return ret;
	}
	if (!v->vlc.cpu) {
		ret = request_firmware(&fw, VXD_VLC_NAME, v->dev);
		if (ret)
			return ret;
		ret = fw->size == VXD_VLC_SIZE ? vxd_buf_new(v, &v->vlc, SZ_4K) : -EINVAL;
		if (!ret)
			memcpy(v->vlc.cpu, fw->data, fw->size);
		else
			dev_err(v->dev, "%s: %zu bytes, expected %u\n", VXD_VLC_NAME, fw->size, VXD_VLC_SIZE);
		release_firmware(fw);
		if (ret)
			return ret;
	}
	return 0;
}

/* MSVDXStart + MTXStart + INIT, with the decoder powered; v->lock held */
static int vxd_fw_start(struct apple_vxd *v)
{
	const struct firmware *fw;
	u32 init[5];
	int ret;

	ret = request_firmware(&fw, VXD_FW_NAME, v->dev);
	if (ret)
		return ret;
	if (fw->size != VXD_FW_SIZE) {
		dev_err(v->dev, "%s: %zu bytes, expected %u\n", VXD_FW_NAME, fw->size, VXD_FW_SIZE);
		release_firmware(fw);
		return -EINVAL;
	}
	memcpy(v->fw.cpu, fw->data, VXD_FW_SIZE);
	release_firmware(fw);
	wmb();	/* firmware image in memory before the DMA upload */

	vxd_bridge_setup(v);
	dev_dbg(v->dev, "powered: CORE_ID 0x%08x CORE_REV 0x%08x MTX_DEBUG 0x%08x\n", vxd_rd(v, VXD_CORE_ID),
		vxd_rd(v, VXD_CORE_REV), vxd_rd(v, VXD_MTX_DEBUG));

	/* MSVDXStart */
	ret = vxd_reset(v);
	if (ret)
		return ret;
	vxd_wr(v, VXD_MAN_CLK_ENABLE, 1);
	vxd_wr(v, VXD_MAN_CLK_ENABLE, 0x7f);
	vxd_wr(v, VXD_INTERRUPT_CLEAR, VXD_IRQ_MTX);
	vxd_wr(v, VXD_MMU_CONTROL0, 0);
	vxd_wr(v, VXD_MMU_TILE_BASE0, 4);
	vxd_wr(v, VXD_MMU_A8_690, 4);
	vxd_wr(v, VXD_COMMS_MSG_COUNTER, 0);

	/* MTXStart */
	vxd_wr(v, VXD_MTX_SOFT_RESET, 1);
	vxd_wr(v, VXD_COMMS_SIGNATURE, 0);
	vxd_wr(v, VXD_COMMS_TO_HOST_RD, 0);
	vxd_wr(v, VXD_COMMS_TO_HOST_WR, 0);
	vxd_wr(v, VXD_COMMS_TO_MTX_RD, 0);
	vxd_wr(v, VXD_COMMS_TO_MTX_WR, 0);
	vxd_wr(v, VXD_COMMS_OFFSET_FLAGS, 0x50);
	vxd_wr(v, VXD_MTX_SYSC_TIMERDIV, 0xc7);
	ret = vxd_mtx_upload(v);
	if (ret)
		return ret;
	ret = vxd_mtx_set_pc(v, VXD_FW_PC);
	if (ret)
		return ret;
	vxd_wr(v, VXD_MTX_ENABLE, 1);
	ret = vxd_poll(v, VXD_COMMS_SIGNATURE, 0xffffffff, VXD_SIGNATURE_UP, 100, 1000);
	if (ret) {
		dev_err(v->dev, "firmware not up: FW_STATUS 0x%08x MTX_ENABLE 0x%08x\n", vxd_rd(v, VXD_COMMS_FW_STATUS),
			vxd_rd(v, VXD_MTX_ENABLE));
		return ret;
	}
	v->to_mtx_off = vxd_rd(v, VXD_COMMS_TO_MTX_BUF) >> 16;
	v->to_mtx_size = vxd_rd(v, VXD_COMMS_TO_MTX_BUF) & 0xffff;
	v->to_host_off = vxd_rd(v, VXD_COMMS_TO_HOST_BUF) >> 16;
	v->to_host_size = vxd_rd(v, VXD_COMMS_TO_HOST_BUF) & 0xffff;
	if (!v->to_mtx_size || !v->to_host_size) {
		dev_err(v->dev, "firmware rings: to-MTX 0x%08x to-host 0x%08x\n", vxd_rd(v, VXD_COMMS_TO_MTX_BUF),
			vxd_rd(v, VXD_COMMS_TO_HOST_BUF));
		return -EIO;
	}
	dev_dbg(v->dev, "firmware up: to-MTX ring +0x%x (%u words), to-host ring +0x%x (%u words), FW_STATUS 0x%08x\n",
		v->to_mtx_off, v->to_mtx_size, v->to_host_off, v->to_host_size, vxd_rd(v, VXD_COMMS_FW_STATUS));
	WRITE_ONCE(v->up, true);
	vxd_wr(v, VXD_HOST_INTERRUPT_ENABLE, VXD_IRQ_MTX);

	/* INIT: RendecA / RendecB / NALU-extract buffers */
	init[0] = 0x14 | VXD_MSG_INIT << 8;	/* +2 core 0 */
	init[1] = v->rendec_a.va;
	init[2] = v->rendec_b.va;
	init[3] = (VXD_RENDEC_A_SIZE >> 12) | (VXD_RENDEC_B_SIZE >> 12) << 16;
	init[4] = v->nalu.va;
	ret = vxd_send(v, init);
	if (ret)
		return ret;
	msleep(20);
	dev_info(v->dev, "firmware up (CORE_ID 0x%08x), INIT taken: to-MTX rd %u wr %u, FW_STATUS 0x%08x\n",
		 vxd_rd(v, VXD_CORE_ID), vxd_rd(v, VXD_COMMS_TO_MTX_RD), vxd_rd(v, VXD_COMMS_TO_MTX_WR),
		 vxd_rd(v, VXD_COMMS_FW_STATUS));
	v->need_restart = false;
	return 0;
}

/* stop the firmware (interrupts off, core reset); the power stays as it is; v->lock held */
static void vxd_fw_stop(struct apple_vxd *v)
{
	if (!v->up)
		return;
	vxd_wr(v, VXD_HOST_INTERRUPT_ENABLE, 0);
	WRITE_ONCE(v->up, false);
	synchronize_irq(v->irq);
	vxd_reset(v);
}

/* power up and boot the firmware; v->lock held */
static int vxd_power_up(struct apple_vxd *v)
{
	int ret;

	if (v->up)
		return 0;
	ret = vxd_bufs_init(v);
	if (ret)
		return ret;
	if (!v->pm_held) {
		ret = pm_runtime_resume_and_get(v->dev);
		if (ret)
			return ret;
		v->pm_held = true;
	}
	ret = vxd_fw_start(v);
	if (ret) {
		WRITE_ONCE(v->up, false);
		synchronize_irq(v->irq);
		vxd_reset(v);
		pm_runtime_put(v->dev);
		v->pm_held = false;
	}
	return ret;
}

/* stop the firmware and drop the power; v->lock held */
static void vxd_power_down(struct apple_vxd *v)
{
	vxd_fw_stop(v);
	if (v->pm_held) {
		pm_runtime_put(v->dev);
		v->pm_held = false;
	}
	dev_dbg(v->dev, "firmware stopped, decoder unpowered\n");
}

/* restart a hung or failed firmware in place (power kept); v->lock held */
static int vxd_fw_restart(struct apple_vxd *v)
{
	int ret;

	vxd_fw_stop(v);
	if (!v->pm_held)
		return -ENODEV;
	ret = vxd_fw_start(v);
	if (ret) {
		WRITE_ONCE(v->up, false);
		synchronize_irq(v->irq);
		vxd_reset(v);
		dev_err(v->dev, "firmware restart failed: %d\n", ret);
	}
	return ret;
}

/* a V4L2 context starts streaming: the firmware runs from now on */
int vxd_get(struct apple_vxd *v)
{
	int ret;

	mutex_lock(&v->lock);
	if (v->dbg_busy) {
		mutex_unlock(&v->lock);
		return -EBUSY;
	}
	ret = vxd_power_up(v);
	if (!ret)
		v->users++;
	mutex_unlock(&v->lock);
	return ret;
}

void vxd_put(struct apple_vxd *v)
{
	mutex_lock(&v->lock);
	if (!WARN_ON(!v->users))
		v->users--;
	if (!v->users && !v->dbg_hold && !keep_powered)
		vxd_power_down(v);
	mutex_unlock(&v->lock);
}

/* before a job: the firmware must run; one that failed is restarted first */
int vxd_prepare_job(struct apple_vxd *v)
{
	int ret = 0;

	mutex_lock(&v->lock);
	if (v->need_restart || (!v->up && v->pm_held))
		ret = vxd_fw_restart(v);
	else if (!v->up)
		ret = -ENODEV;
	mutex_unlock(&v->lock);
	return ret;
}

static void vxd_watchdog(struct work_struct *work)
{
	struct apple_vxd *v = container_of(to_delayed_work(work), struct apple_vxd, watchdog);
	struct vxd_job *job;
	unsigned long flags;
	s64 ms;

	spin_lock_irqsave(&v->job_lock, flags);
	job = v->job;
	if (!job) {
		spin_unlock_irqrestore(&v->job_lock, flags);
		return;
	}
	ms = ktime_ms_delta(ktime_get(), job->t0);
	if (ms < VXD_JOB_TIMEOUT_MS) {	/* a later job than the one this work was armed for */
		spin_unlock_irqrestore(&v->job_lock, flags);
		schedule_delayed_work(&v->watchdog, msecs_to_jiffies(VXD_JOB_TIMEOUT_MS - ms) + 1);
		return;
	}
	v->job = NULL;
	spin_unlock_irqrestore(&v->job_lock, flags);

	mutex_lock(&v->lock);
	if (v->up)
		dev_err(v->dev,
			"fences %u..%u: no completion in %lld ms; to-MTX rd %u wr %u, to-host rd %u wr %u, FW_STATUS 0x%08x, IRQ 0x%08x, MMU 0x%08x; restarting the firmware\n",
			job->fence_first, job->fence_last, ms, vxd_rd(v, VXD_COMMS_TO_MTX_RD),
			vxd_rd(v, VXD_COMMS_TO_MTX_WR), vxd_rd(v, VXD_COMMS_TO_HOST_RD), vxd_rd(v, VXD_COMMS_TO_HOST_WR),
			vxd_rd(v, VXD_COMMS_FW_STATUS), vxd_rd(v, VXD_INTERRUPT_STATUS), vxd_rd(v, VXD_MMU_STATUS));
	vxd_fw_restart(v);
	mutex_unlock(&v->lock);

	job->us = ktime_us_delta(ktime_get(), job->t0);
	job->done(v, job, -ETIMEDOUT);
}

/*
 * Submit a job: one RENDER message per segment, each with the next fence. The job is armed (and the watchdog with
 * it) before the first message goes out, so a completion can never be missed; from here on @job->done is called
 * exactly once, also when a message cannot be sent (the watchdog then fails the job).
 */
int vxd_job_submit(struct apple_vxd *v, struct vxd_job *job, const struct vxd_render *r, unsigned int n,
		   u32 opmode)
{
	unsigned long flags;
	u32 msg[5], ptd;
	unsigned int i;
	int ret;

	if (!n || !READ_ONCE(v->up))
		return -ENODEV;
	job->fence_first = v->fence + 1;
	job->fence_last = v->fence + n;
	job->t0 = ktime_get();
	spin_lock_irqsave(&v->job_lock, flags);
	if (v->job) {
		spin_unlock_irqrestore(&v->job_lock, flags);
		return -EBUSY;
	}
	v->job = job;
	spin_unlock_irqrestore(&v->job_lock, flags);
	mod_delayed_work(system_wq, &v->watchdog, msecs_to_jiffies(VXD_JOB_TIMEOUT_MS));

	ptd = lower_32_bits(v->pd.dma >> 8);
	mutex_lock(&v->mmu_lock);
	if (mmu_inval && v->mmu_dirty)
		ptd |= 1;
	v->mmu_dirty = false;
	mutex_unlock(&v->mmu_lock);
	for (i = 0; i < n; i++) {
		v->fence++;
		msg[0] = 0x14 | VXD_MSG_RENDER << 8 | (u32)v->fence << 16;
		msg[1] = r[i].flags | (u32)r[i].ncmd << 16;
		msg[2] = r[i].cmd_va;
		msg[3] = i ? ptd & ~1 : ptd;
		msg[4] = opmode;
		ret = vxd_send(v, msg);
		if (ret) {
			dev_err(v->dev, "RENDER %u/%u (fence %u): to-MTX ring full (rd %u wr %u)\n", i + 1, n, v->fence,
				vxd_rd(v, VXD_COMMS_TO_MTX_RD), vxd_rd(v, VXD_COMMS_TO_MTX_WR));
			v->fence += n - i - 1;	/* keep fence_last unused */
			break;
		}
	}
	return 0;
}

/* ---- debugfs ------------------------------------------------------------------------------------------------- */

static ssize_t vxd_boot_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
	struct apple_vxd *v = file_inode(f)->i_private;
	int ret;

	mutex_lock(&v->lock);
	ret = vxd_power_up(v);
	if (!ret)
		v->dbg_hold = true;
	mutex_unlock(&v->lock);
	return ret ?: len;
}

static const struct file_operations vxd_boot_fops = {
	.write = vxd_boot_write,
	.open = simple_open,
};

/* a decode job from tools/video/h264-job.py: header, relocations, command words, slice bytes */
struct vxd_job_hdr {
	char magic[4];
	u32 version, width, height, ncmd, nreloc, slice_len, render_flags, opmode, stride, uv_off, surface, coloc;
	u32 pic;	/* version 2: picture slot this job decodes into (references: relocations 8 / 9 / 10, add = slot) */
};

static void vxd_dbg_free(struct apple_vxd *v)
{
	int i;

	vxd_buf_del(v, &v->job_cmd);
	vxd_buf_del(v, &v->job_slice);
	for (i = 0; i < VXD_PICS; i++) {
		vxd_buf_del(v, &v->pic_out[i]);
		vxd_buf_del(v, &v->pic_coloc[i]);
	}
}

/* the picture slot's buffers, allocated on first use with the job's sizes */
static int vxd_pic_get(struct apple_vxd *v, u32 pic, u32 surface, u32 coloc)
{
	int ret = 0;

	if (v->pic_out[pic].cpu && (v->pic_out[pic].size < PAGE_ALIGN(surface) ||
				    v->pic_coloc[pic].size < PAGE_ALIGN(coloc))) {
		vxd_buf_del(v, &v->pic_out[pic]);
		vxd_buf_del(v, &v->pic_coloc[pic]);
	}
	if (!v->pic_out[pic].cpu) {
		ret = vxd_buf_new(v, &v->pic_out[pic], surface);
		ret = ret ?: vxd_buf_new(v, &v->pic_coloc[pic], coloc);
		if (!ret)
			memset(v->pic_out[pic].cpu, 0x80, v->pic_out[pic].size);
	}
	return ret;
}

static void vxd_dbg_job_done(struct apple_vxd *v, struct vxd_job *job, int err)
{
	WRITE_ONCE(v->dbg_done, true);
	wake_up(&v->dbg_wq);
}

static int vxd_dbg_job_run(struct apple_vxd *v)
{
	const struct vxd_job_hdr *h = (const void *)v->job_in;
	struct vxd_job *job = &v->dbg_job;
	const u32 *rel, *cmd;
	struct vxd_render r;
	const u8 *slice;
	u32 *c, i, pic;
	size_t hsz;
	int ret;

	if (v->job_len < sizeof(*h) - 4 || memcmp(h->magic, "VXDJ", 4) || h->version < 1 || h->version > 2)
		return -EINVAL;
	hsz = sizeof(*h) - (h->version == 1 ? 4 : 0);
	pic = h->version >= 2 ? h->pic : 0;
	if (pic >= VXD_PICS || h->ncmd > 0x10000 || h->nreloc > 64 || h->surface > SZ_16M || h->coloc > SZ_16M ||
	    hsz + h->nreloc * 12 + h->ncmd * 4 + h->slice_len != v->job_len)
		return -EINVAL;
	rel = (const u32 *)((const u8 *)h + hsz);
	cmd = rel + h->nreloc * 3;
	slice = (const u8 *)(cmd + h->ncmd);

	vxd_buf_del(v, &v->job_cmd);
	vxd_buf_del(v, &v->job_slice);
	ret = vxd_buf_new(v, &v->job_cmd, h->ncmd * 4);
	ret = ret ?: vxd_buf_new(v, &v->job_slice, h->slice_len + 64);
	ret = ret ?: vxd_pic_get(v, pic, h->surface, h->coloc);
	if (ret)
		return ret;
	memset(v->intra.cpu, 0, v->intra.size);
	memset(v->preload.cpu, 0, v->preload.size);
	memset(v->pic_coloc[pic].cpu, 0, v->pic_coloc[pic].size);
	memcpy(v->job_slice.cpu, slice, h->slice_len);
	c = v->job_cmd.cpu;
	memcpy(c, cmd, h->ncmd * 4);
	for (i = 0; i < h->nreloc; i++) {
		u32 word = rel[i * 3], kind = rel[i * 3 + 1], add = rel[i * 3 + 2], va;

		if (word >= h->ncmd)
			return -EINVAL;
		switch (kind) {
		case 1:
			va = v->job_slice.va;
			break;
		case 2:
			va = v->vlc.va;
			break;
		case 3:
			va = v->intra.va;
			break;
		case 4:
			va = v->preload.va;
			break;
		case 5:
			va = v->pic_coloc[pic].va;
			break;
		case 6:
			va = v->pic_out[pic].va;
			break;
		case 7:
			va = v->pic_out[pic].va + h->uv_off;
			break;
		case 8:	/* reference picture slot add: luma, chroma, colocated */
		case 9:
		case 10:
			if (add >= VXD_PICS || !v->pic_out[add].cpu)
				return -EINVAL;
			va = kind == 8 ? v->pic_out[add].va : kind == 9 ? v->pic_out[add].va + h->uv_off :
			     v->pic_coloc[add].va;
			add = 0;
			break;
		default:
			return -EINVAL;
		}
		c[word] = va + add;
	}
	wmb();	/* command and slice buffers in memory before the RENDER message */

	ret = vxd_prepare_job(v);
	if (ret)
		return ret;
	r.flags = h->render_flags & 0xffff;
	r.ncmd = h->ncmd;
	r.cmd_va = v->job_cmd.va;
	job->done = vxd_dbg_job_done;
	WRITE_ONCE(v->dbg_done, false);
	ret = vxd_job_submit(v, job, &r, 1, h->opmode);
	if (ret)
		return ret;
	wait_event(v->dbg_wq, READ_ONCE(v->dbg_done));	/* the watchdog ends it within a second */
	v->out_size = h->surface;
	v->last_pic = pic;
	dev_info(v->dev, "job %u (%ux%u): %lld us, reply 0x%02x %08x %08x %08x %08x\n", job->fence_last, h->width,
		 h->height, job->us, (job->reply[0] >> 8) & 0xff, job->reply[0], job->reply[1], job->reply[2],
		 job->reply[3]);
	return 0;
}

static ssize_t vxd_job_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
	struct apple_vxd *v = file_inode(f)->i_private;

	if (*ppos + len > VXD_JOB_MAX)
		return -EFBIG;
	mutex_lock(&v->dbg_lock);
	if (!v->job_in)
		v->job_in = vzalloc(VXD_JOB_MAX);
	if (!v->job_in || copy_from_user(v->job_in + *ppos, buf, len)) {
		mutex_unlock(&v->dbg_lock);
		return -EFAULT;
	}
	*ppos += len;
	v->job_len = *ppos;
	mutex_unlock(&v->dbg_lock);
	return len;
}

static int vxd_job_release(struct inode *inode, struct file *f)
{
	struct apple_vxd *v = inode->i_private;
	int ret;

	if (!(f->f_mode & FMODE_WRITE))
		return 0;
	mutex_lock(&v->dbg_lock);
	mutex_lock(&v->lock);
	ret = !v->up ? -ENODEV : v->users ? -EBUSY : 0;
	if (!ret)
		v->dbg_busy = true;
	mutex_unlock(&v->lock);
	if (!ret) {
		ret = vxd_dbg_job_run(v);
		mutex_lock(&v->lock);
		v->dbg_busy = false;
		mutex_unlock(&v->lock);
	}
	if (ret)
		dev_err(v->dev, "job: %d%s\n", ret, ret == -EBUSY ? " (a V4L2 stream is running)" : "");
	mutex_unlock(&v->dbg_lock);
	return 0;
}

static const struct file_operations vxd_job_fops = {
	.open = simple_open,
	.write = vxd_job_write,
	.release = vxd_job_release,
};

static ssize_t vxd_out_read(struct file *f, char __user *buf, size_t len, loff_t *ppos)
{
	struct apple_vxd *v = file_inode(f)->i_private;
	ssize_t ret;

	mutex_lock(&v->dbg_lock);
	ret = v->pic_out[v->last_pic].cpu ?
	      simple_read_from_buffer(buf, len, ppos, v->pic_out[v->last_pic].cpu, v->out_size) : 0;
	mutex_unlock(&v->dbg_lock);
	return ret;
}

static const struct file_operations vxd_out_fops = {
	.open = simple_open,
	.read = vxd_out_read,
};

static int vxd_regs_show(struct seq_file *s, void *unused)
{
	struct apple_vxd *v = s->private;
	static const u32 regs[] = { 0x000, 0x108, 0x200, 0x208, 0x348, 0x50c, 0x600, 0x608, 0x610, 0x620, 0x630, 0x640,
				    0x680, 0x68c, 0x690, 0x694, 0x6d0, 0x6d4, 0x6f0, 0x2fd0, 0x2fdc, 0x2fe0, 0x2fe4,
				    0x2fe8, 0x2fec, 0x2ff0, 0x2ff4, 0x2ff8, 0x2ffc };
	int i;

	mutex_lock(&v->lock);
	if (!v->up) {
		seq_puts(s, "not up\n");
	} else {
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			seq_printf(s, "0x%04x: 0x%08x\n", regs[i], vxd_rd(v, regs[i]));
		seq_printf(s, "users %u, fence %u, %u firmware messages\n", v->users, v->fence, v->msgs);
	}
	mutex_unlock(&v->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vxd_regs);

/* ---- probe -------------------------------------------------------------------------------------------------- */

static int apple_vxd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_vxd *v;
	int ret, n;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;
	v->dev = dev;
	mutex_init(&v->lock);
	mutex_init(&v->mmu_lock);
	mutex_init(&v->dbg_lock);
	mutex_init(&v->vdev_lock);
	spin_lock_init(&v->job_lock);
	init_waitqueue_head(&v->dbg_wq);
	INIT_DELAYED_WORK(&v->watchdog, vxd_watchdog);
	v->regs = devm_platform_ioremap_resource_byname(pdev, "vxd");
	if (IS_ERR(v->regs))
		return PTR_ERR(v->regs);
	v->bridge = devm_platform_ioremap_resource_byname(pdev, "bridge");
	if (IS_ERR(v->bridge))
		v->bridge = NULL;
	n = of_property_count_u32_elems(dev->of_node, "apple,bridge-settings");
	if (n > 0) {
		v->bridge_cfg = devm_kcalloc(dev, n, sizeof(u32), GFP_KERNEL);
		if (!v->bridge_cfg)
			return -ENOMEM;
		of_property_read_u32_array(dev->of_node, "apple,bridge-settings", v->bridge_cfg, n);
		v->bridge_n = n;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return ret;
	v->irq = platform_get_irq(pdev, 0);
	if (v->irq < 0)
		return v->irq;
	ret = devm_request_irq(dev, v->irq, vxd_irq, IRQF_SHARED, dev_name(dev), v);
	if (ret)
		return ret;
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	/* page tables only: memory, no register access */
	ret = vxd_mmu_init(v);
	if (ret)
		goto err_mmu;
	platform_set_drvdata(pdev, v);
	ret = vxd_v4l2_init(v);
	if (ret)
		goto err_mmu;
	v->dbg = debugfs_create_dir("apple-vxd-t7000", NULL);
	debugfs_create_file("boot", 0200, v->dbg, v, &vxd_boot_fops);
	debugfs_create_file("regs", 0400, v->dbg, v, &vxd_regs_fops);
	debugfs_create_file("job", 0200, v->dbg, v, &vxd_job_fops);
	debugfs_create_file("out", 0400, v->dbg, v, &vxd_out_fops);
	dev_info(dev, "A8 VXD decoder: V4L2 stateless H.264 node %s, firmware boots on first use\n",
		 video_device_node_name(&v->vdev));
	return 0;

err_mmu:
	bitmap_free(v->va_map);
	vxd_free(v, &v->dummy);
	vxd_free(v, &v->pt);
	vxd_free(v, &v->pd);
	return ret;
}

static void apple_vxd_remove(struct platform_device *pdev)
{
	struct apple_vxd *v = platform_get_drvdata(pdev);

	debugfs_remove_recursive(v->dbg);
	vxd_v4l2_cleanup(v);
	mutex_lock(&v->lock);
	vxd_power_down(v);
	mutex_unlock(&v->lock);
	cancel_delayed_work_sync(&v->watchdog);
	vxd_dbg_free(v);
	vfree(v->job_in);
	vxd_buf_del(v, &v->cmd);
	vxd_buf_del(v, &v->preload);
	vxd_buf_del(v, &v->intra);
	vxd_buf_del(v, &v->vlc);
	vxd_buf_del(v, &v->nalu);
	vxd_buf_del(v, &v->rendec_b);
	vxd_buf_del(v, &v->rendec_a);
	vxd_buf_del(v, &v->fw);
	bitmap_free(v->va_map);
	vxd_free(v, &v->dummy);
	vxd_free(v, &v->pt);
	vxd_free(v, &v->pd);
}

static const struct of_device_id apple_vxd_of_match[] = {
	{ .compatible = "apple,t7000-vxd" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_vxd_of_match);

static struct platform_driver apple_vxd_driver = {
	.probe = apple_vxd_probe,
	.remove = apple_vxd_remove,
	.driver = {
		.name = VXD_DRV_NAME,
		.of_match_table = apple_vxd_of_match,
	},
};
module_platform_driver(apple_vxd_driver);

MODULE_AUTHOR("Jeroen Trappers <jeroen.trappers@gmail.com>");
MODULE_DESCRIPTION("Apple A8 (T7000) VXD video decoder (V4L2 stateless H.264)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(VXD_FW_NAME);
MODULE_FIRMWARE(VXD_VLC_NAME);

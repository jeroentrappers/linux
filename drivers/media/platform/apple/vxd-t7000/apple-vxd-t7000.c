// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A8 (T7000) VXD video decoder: bring-up driver (stage 1: firmware boot).
 *
 * The A8's decoder is an Imagination MSVDX core with an MTX microcontroller running firmware the user extracts
 * from their own iOS kernelcache (tools/video/vxd-fw-extract.py -> apple/vxd-t7000.bin). The sequences below follow
 * AppleVXD393 3.28.7 (iOS 12.5.8), which in turn follows Imagination's MSVDX code as found in Intel's Cedarview
 * driver; see re/VIDEO-A8.md for the derivation.
 *
 * Probing touches no hardware. Writing 1 to debugfs apple-vxd-t7000/boot powers the decoder up, resets it, builds
 * the decoder MMU's page tables, DMAs the firmware into the MTX, starts it, waits for its signature and sends the
 * INIT message; messages from the firmware are logged. No V4L2 interface yet.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>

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

#define VXD_FW_NAME			"apple/vxd-t7000.bin"
#define VXD_VLC_NAME			"apple/vxd-t7000-vlc.bin"
#define VXD_JOB_MAX			SZ_1M
#define VXD_FW_SIZE			0xe000
#define VXD_FW_PC			0x80900000
#define VXD_MMU_NPT			0x100	/* 1 GB of decoder VA (AppleVXD393 for < 2 GB of RAM) */
#define VXD_RENDEC_A_SIZE		0x100000
#define VXD_RENDEC_B_SIZE		0x40000
#define VXD_NALU_SIZE			0x400

static unsigned int dmac_periph_addr = VXD_MTX_SYSC_CDMAT | 0x7f0000;
module_param(dmac_periph_addr, uint, 0644);
MODULE_PARM_DESC(dmac_periph_addr, "DMAC peripheral address for the firmware upload (AppleVXD393: CDMAT | core bits)");
static bool bridge = true;
module_param(bridge, bool, 0644);
MODULE_PARM_DESC(bridge, "write the ADT bridge-settings-5 values after power-on, as ApplePMGR does");

struct vxd_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	u32 va;		/* decoder MMU address */
};

struct apple_vxd {
	struct device *dev;
	void __iomem *regs;
	void __iomem *bridge;
	u32 *bridge_cfg;
	int bridge_n;
	int irq;
	struct dentry *dbg;
	struct mutex lock;
	bool up;

	struct vxd_buf pd;	/* page directory (64 KB allocated: 64 KB aligned) */
	struct vxd_buf pt;	/* VXD_MMU_NPT page-table pages */
	struct vxd_buf dummy;
	u32 next_page;		/* VA allocator (page 0 reserved) */

	struct vxd_buf fw, rendec_a, rendec_b, nalu;
	u32 to_mtx_off, to_mtx_size, to_host_off, to_host_size;
	u32 msgs;

	/* decode jobs (debugfs job / out, tools/video/h264-job.py) */
	struct vxd_buf vlc, intra, preload;
	struct vxd_buf job_cmd, job_slice;
	/* pictures kept across jobs (references): output surface + colocated buffer per picture slot */
#define VXD_PICS 16
	struct vxd_buf pic_out[VXD_PICS], pic_coloc[VXD_PICS];
	int last_pic;
	u8 *job_in;
	size_t job_len;
	u32 fence;
	u32 last_msg[8];
	bool msg_done;
	wait_queue_head_t msg_wq;
	u32 out_size;
};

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

static int vxd_alloc(struct apple_vxd *v, struct vxd_buf *b, size_t size)
{
	b->size = size;
	b->cpu = dma_alloc_coherent(v->dev, size, &b->dma, GFP_KERNEL);
	return b->cpu ? 0 : -ENOMEM;
}

static void vxd_free(struct apple_vxd *v, struct vxd_buf *b)
{
	if (b->cpu)
		dma_free_coherent(v->dev, b->size, b->cpu, b->dma);
	b->cpu = NULL;
}

/* PTE / PDE: ((pa >> 8) & 0xfffffff0) | valid (40-bit physical addresses) */
static u32 vxd_mmu_entry(dma_addr_t pa)
{
	return (lower_32_bits(pa >> 8) & 0xfffffff0) | 1;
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
	v->next_page = 1;
	return 0;
}

/* map a buffer into the decoder MMU (contiguous allocations: dma_alloc_coherent) */
static int vxd_mmu_map(struct apple_vxd *v, struct vxd_buf *b)
{
	u32 *pt = v->pt.cpu, n = DIV_ROUND_UP(b->size, SZ_4K), i;

	if (v->next_page + n > VXD_MMU_NPT * 1024)
		return -ENOSPC;
	b->va = v->next_page << 12;
	for (i = 0; i < n; i++)
		pt[v->next_page + i] = vxd_mmu_entry(b->dma + i * SZ_4K);
	v->next_page += n;
	wmb();
	return 0;
}

static int vxd_buf_new(struct apple_vxd *v, struct vxd_buf *b, size_t size)
{
	int ret = vxd_alloc(v, b, size);

	return ret ?: vxd_mmu_map(v, b);
}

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

/* MTXMsgSend: words into the to-MTX ring, the write index, a kick */
static int vxd_send(struct apple_vxd *v, const u32 *msg)
{
	u32 nw = ((msg[0] & 0x7f) + 3) / 4, rd, wr, i;
	unsigned int tries = 25;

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

static void vxd_drain(struct apple_vxd *v)
{
	u32 rd = vxd_rd(v, VXD_COMMS_TO_HOST_RD), wr = vxd_rd(v, VXD_COMMS_TO_HOST_WR);

	while (rd != wr && v->to_host_size) {
		u32 w0 = vxd_rd(v, VXD_RAM + v->to_host_off + rd * 4), nw = ((w0 & 0x7f) + 3) / 4, i;
		u32 w[8] = { w0 };

		for (i = 1; i < nw && i < ARRAY_SIZE(w); i++)
			w[i] = vxd_rd(v, VXD_RAM + v->to_host_off + ((rd + i) % v->to_host_size) * 4);
		dev_info(v->dev, "fw msg 0x%02x (%u bytes): %08x %08x %08x %08x %08x\n", (w0 >> 8) & 0xff, w0 & 0x7f,
			 w[0], w[1], w[2], w[3], w[4]);
		v->msgs++;
		if (((w0 >> 8) & 0xff) >= 0xc0) {	/* CMD_COMPLETED / FAILED / HW_PANIC ... */
			memcpy(v->last_msg, w, sizeof(v->last_msg));
			v->msg_done = true;
			wake_up(&v->msg_wq);
		}
		rd = (rd + (nw ? nw : 1)) % v->to_host_size;
		vxd_wr(v, VXD_COMMS_TO_HOST_RD, rd);
		wr = vxd_rd(v, VXD_COMMS_TO_HOST_WR);
	}
}

static irqreturn_t vxd_irq(int irq, void *data)
{
	struct apple_vxd *v = data;
	u32 st;

	if (!v->up)
		return IRQ_NONE;
	st = vxd_rd(v, VXD_INTERRUPT_STATUS);
	if (!(st & (VXD_IRQ_MTX | VXD_IRQ_MMU_FAULT)))
		return IRQ_NONE;
	vxd_wr(v, VXD_INTERRUPT_CLEAR, st & (VXD_IRQ_MTX | VXD_IRQ_MMU_FAULT));
	if (st & VXD_IRQ_MMU_FAULT)
		dev_err(v->dev, "MMU fault at 0x%08x (status 0x%08x)\n", vxd_rd(v, VXD_MMU_STATUS) & 0xfffff000, st);
	if (st & VXD_IRQ_MTX)
		vxd_drain(v);
	return IRQ_HANDLED;
}

static void vxd_bridge_setup(struct apple_vxd *v)
{
	int i;

	if (!bridge || !v->bridge)
		return;
	for (i = 0; i + 1 < v->bridge_n; i += 2)
		writel(v->bridge_cfg[i + 1], v->bridge + v->bridge_cfg[i]);
}

static int vxd_boot(struct apple_vxd *v)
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
	if (!v->pd.cpu) {
		ret = vxd_mmu_init(v);
		ret = ret ?: vxd_buf_new(v, &v->fw, VXD_FW_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->rendec_a, VXD_RENDEC_A_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->rendec_b, VXD_RENDEC_B_SIZE);
		ret = ret ?: vxd_buf_new(v, &v->nalu, VXD_NALU_SIZE);
		if (ret) {
			release_firmware(fw);
			return ret;
		}
	}
	memcpy(v->fw.cpu, fw->data, VXD_FW_SIZE);
	release_firmware(fw);
	wmb();

	ret = pm_runtime_resume_and_get(v->dev);
	if (ret)
		return ret;
	vxd_bridge_setup(v);
	dev_info(v->dev, "powered: CORE_ID 0x%08x CORE_REV 0x%08x MTX_DEBUG 0x%08x\n", vxd_rd(v, VXD_CORE_ID),
		 vxd_rd(v, VXD_CORE_REV), vxd_rd(v, VXD_MTX_DEBUG));

	/* MSVDXStart */
	ret = vxd_reset(v);
	if (ret)
		goto fail;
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
		goto fail;
	ret = vxd_mtx_set_pc(v, VXD_FW_PC);
	if (ret)
		goto fail;
	vxd_wr(v, VXD_MTX_ENABLE, 1);
	ret = vxd_poll(v, VXD_COMMS_SIGNATURE, 0xffffffff, VXD_SIGNATURE_UP, 100, 1000);
	if (ret) {
		dev_err(v->dev, "firmware not up: FW_STATUS 0x%08x MTX_ENABLE 0x%08x\n", vxd_rd(v, VXD_COMMS_FW_STATUS),
			vxd_rd(v, VXD_MTX_ENABLE));
		goto fail;
	}
	v->to_mtx_off = vxd_rd(v, VXD_COMMS_TO_MTX_BUF) >> 16;
	v->to_mtx_size = vxd_rd(v, VXD_COMMS_TO_MTX_BUF) & 0xffff;
	v->to_host_off = vxd_rd(v, VXD_COMMS_TO_HOST_BUF) >> 16;
	v->to_host_size = vxd_rd(v, VXD_COMMS_TO_HOST_BUF) & 0xffff;
	dev_info(v->dev, "firmware up: to-MTX ring +0x%x (%u words), to-host ring +0x%x (%u words), FW_STATUS 0x%08x\n",
		 v->to_mtx_off, v->to_mtx_size, v->to_host_off, v->to_host_size, vxd_rd(v, VXD_COMMS_FW_STATUS));
	v->up = true;
	vxd_wr(v, VXD_HOST_INTERRUPT_ENABLE, VXD_IRQ_MTX);

	/* INIT: RendecA / RendecB / NALU-extract buffers */
	init[0] = 0x14 | VXD_MSG_INIT << 8;	/* +2 core 0 */
	init[1] = v->rendec_a.va;
	init[2] = v->rendec_b.va;
	init[3] = (VXD_RENDEC_A_SIZE >> 12) | (VXD_RENDEC_B_SIZE >> 12) << 16;
	init[4] = v->nalu.va;
	ret = vxd_send(v, init);
	if (ret)
		goto fail;
	msleep(20);
	vxd_drain(v);
	dev_info(v->dev, "INIT sent: to-MTX rd %u wr %u, %u firmware messages so far, FW_STATUS 0x%08x\n",
		 vxd_rd(v, VXD_COMMS_TO_MTX_RD), vxd_rd(v, VXD_COMMS_TO_MTX_WR), v->msgs, vxd_rd(v, VXD_COMMS_FW_STATUS));
	return 0;
fail:
	v->up = false;
	vxd_reset(v);
	pm_runtime_put(v->dev);
	return ret;
}

static ssize_t vxd_boot_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
	struct apple_vxd *v = file_inode(f)->i_private;
	int ret;

	mutex_lock(&v->lock);
	ret = v->up ? -EBUSY : vxd_boot(v);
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

static void vxd_job_free(struct apple_vxd *v)
{
	int i;

	vxd_free(v, &v->job_cmd);
	vxd_free(v, &v->job_slice);
	for (i = 0; i < VXD_PICS; i++) {
		vxd_free(v, &v->pic_out[i]);
		vxd_free(v, &v->pic_coloc[i]);
	}
}

/* the picture slot's buffers, allocated on first use with the job's sizes */
static int vxd_pic_get(struct apple_vxd *v, u32 pic, u32 surface, u32 coloc)
{
	int ret = 0;

	if (v->pic_out[pic].cpu && (v->pic_out[pic].size < PAGE_ALIGN(surface) ||
				    v->pic_coloc[pic].size < PAGE_ALIGN(coloc))) {
		/* a larger stream: a new buffer (its old decoder VA range is not reused until a reload) */
		vxd_free(v, &v->pic_out[pic]);
		vxd_free(v, &v->pic_coloc[pic]);
	}
	if (!v->pic_out[pic].cpu) {
		ret = vxd_buf_new(v, &v->pic_out[pic], PAGE_ALIGN(surface));
		ret = ret ?: vxd_buf_new(v, &v->pic_coloc[pic], PAGE_ALIGN(coloc));
		if (!ret)
			memset(v->pic_out[pic].cpu, 0x80, v->pic_out[pic].size);
	}
	return ret;
}

static int vxd_job_run(struct apple_vxd *v)
{
	const struct vxd_job_hdr *h = (const void *)v->job_in;
	const u32 *rel, *cmd;
	const u8 *slice;
	u32 *c, msg[5], i;
	ktime_t t0;
	int ret;

	size_t hsz = sizeof(*h) - (h->version == 1 ? 4 : 0);
	u32 pic;

	if (v->job_len < sizeof(*h) || memcmp(h->magic, "VXDJ", 4) || h->version < 1 || h->version > 2)
		return -EINVAL;
	pic = h->version >= 2 ? h->pic : 0;
	if (pic >= VXD_PICS || h->ncmd > 0x10000 || h->nreloc > 64 || h->surface > SZ_16M || h->coloc > SZ_16M ||
	    hsz + h->nreloc * 12 + h->ncmd * 4 + h->slice_len != v->job_len)
		return -EINVAL;
	rel = (const u32 *)((const u8 *)h + hsz);
	cmd = rel + h->nreloc * 3;
	slice = (const u8 *)(cmd + h->ncmd);

	if (!v->vlc.cpu) {
		const struct firmware *fw;

		ret = request_firmware(&fw, VXD_VLC_NAME, v->dev);
		if (ret)
			return ret;
		ret = fw->size == 0x440 ? vxd_buf_new(v, &v->vlc, SZ_4K) : -EINVAL;
		if (!ret)
			memcpy(v->vlc.cpu, fw->data, fw->size);
		release_firmware(fw);
		ret = ret ?: vxd_buf_new(v, &v->intra, SZ_64K);
		ret = ret ?: vxd_buf_new(v, &v->preload, SZ_4K);
		if (ret)
			return ret;
	}
	/* command and slice buffers per job (bring-up: decoder VA space is only reused after a reload) */
	vxd_free(v, &v->job_cmd);
	vxd_free(v, &v->job_slice);
	ret = vxd_buf_new(v, &v->job_cmd, PAGE_ALIGN(h->ncmd * 4));
	ret = ret ?: vxd_buf_new(v, &v->job_slice, PAGE_ALIGN(h->slice_len + 64));
	ret = ret ?: vxd_pic_get(v, pic, h->surface, h->coloc);
	if (ret)
		return ret;
	memset(v->intra.cpu, 0, SZ_64K);
	memset(v->preload.cpu, 0, SZ_4K);
	memset(v->pic_coloc[pic].cpu, 0, v->pic_coloc[pic].size);
	memset(v->job_slice.cpu, 0, v->job_slice.size);
	memcpy(v->job_slice.cpu, slice, h->slice_len);
	c = v->job_cmd.cpu;
	memcpy(c, cmd, h->ncmd * 4);
	for (i = 0; i < h->nreloc; i++) {
		u32 word = rel[i * 3], kind = rel[i * 3 + 1], add = rel[i * 3 + 2], va;

		if (word >= h->ncmd)
			return -EINVAL;
		switch (kind) {
		case 1: va = v->job_slice.va; break;
		case 2: va = v->vlc.va; break;
		case 3: va = v->intra.va; break;
		case 4: va = v->preload.va; break;
		case 5: va = v->pic_coloc[pic].va; break;
		case 6: va = v->pic_out[pic].va; break;
		case 7: va = v->pic_out[pic].va + h->uv_off; break;
		case 8:	/* reference picture slot add: luma, chroma, colocated */
		case 9:
		case 10:
			if (add >= VXD_PICS || !v->pic_out[add].cpu)
				return -EINVAL;
			va = kind == 8 ? v->pic_out[add].va : kind == 9 ? v->pic_out[add].va + h->uv_off :
			     v->pic_coloc[add].va;
			add = 0;
			break;
		default: return -EINVAL;
		}
		c[word] = va + add;
	}
	wmb();

	v->fence = (v->fence + 1) & 0xffff;
	msg[0] = 0x14 | VXD_MSG_RENDER << 8 | v->fence << 16;
	msg[1] = (h->render_flags & 0xffff) | h->ncmd << 16;
	msg[2] = v->job_cmd.va;
	msg[3] = lower_32_bits(v->pd.dma >> 8);
	msg[4] = h->opmode;
	v->msg_done = false;
	t0 = ktime_get();
	ret = vxd_send(v, msg);
	if (ret)
		return ret;
	if (!wait_event_timeout(v->msg_wq, v->msg_done, msecs_to_jiffies(1000))) {
		vxd_drain(v);	/* in case the interrupt did not come */
		if (!v->msg_done) {
			dev_err(v->dev, "job %u: no completion; to-MTX rd %u wr %u, FW_STATUS 0x%08x, IRQ 0x%08x, MMU 0x%08x\n",
				v->fence, vxd_rd(v, VXD_COMMS_TO_MTX_RD), vxd_rd(v, VXD_COMMS_TO_MTX_WR),
				vxd_rd(v, VXD_COMMS_FW_STATUS), vxd_rd(v, VXD_INTERRUPT_STATUS), vxd_rd(v, VXD_MMU_STATUS));
			return -ETIMEDOUT;
		}
	}
	v->out_size = h->surface;
	v->last_pic = pic;
	dev_info(v->dev, "job %u (%ux%u): %lld us, reply 0x%02x %08x %08x %08x %08x\n", v->fence, h->width, h->height,
		 ktime_us_delta(ktime_get(), t0), (v->last_msg[0] >> 8) & 0xff, v->last_msg[0], v->last_msg[1],
		 v->last_msg[2], v->last_msg[3]);
	return 0;
}

static ssize_t vxd_job_write(struct file *f, const char __user *buf, size_t len, loff_t *ppos)
{
	struct apple_vxd *v = file_inode(f)->i_private;

	if (*ppos + len > VXD_JOB_MAX)
		return -EFBIG;
	mutex_lock(&v->lock);
	if (!v->job_in)
		v->job_in = vzalloc(VXD_JOB_MAX);
	if (!v->job_in || copy_from_user(v->job_in + *ppos, buf, len)) {
		mutex_unlock(&v->lock);
		return -EFAULT;
	}
	*ppos += len;
	v->job_len = *ppos;
	mutex_unlock(&v->lock);
	return len;
}

static int vxd_job_release(struct inode *inode, struct file *f)
{
	struct apple_vxd *v = inode->i_private;
	int ret;

	if (!(f->f_mode & FMODE_WRITE))
		return 0;
	mutex_lock(&v->lock);
	ret = v->up ? vxd_job_run(v) : -ENODEV;
	if (ret)
		dev_err(v->dev, "job: %d\n", ret);
	mutex_unlock(&v->lock);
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

	mutex_lock(&v->lock);
	ret = v->pic_out[v->last_pic].cpu ?
	      simple_read_from_buffer(buf, len, ppos, v->pic_out[v->last_pic].cpu, v->out_size) : 0;
	mutex_unlock(&v->lock);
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

	if (!v->up) {
		seq_puts(s, "not up\n");
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		seq_printf(s, "0x%04x: 0x%08x\n", regs[i], vxd_rd(v, regs[i]));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vxd_regs);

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
	init_waitqueue_head(&v->msg_wq);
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
	platform_set_drvdata(pdev, v);
	v->dbg = debugfs_create_dir("apple-vxd-t7000", NULL);
	debugfs_create_file("boot", 0200, v->dbg, v, &vxd_boot_fops);
	debugfs_create_file("regs", 0400, v->dbg, v, &vxd_regs_fops);
	debugfs_create_file("job", 0200, v->dbg, v, &vxd_job_fops);
	debugfs_create_file("out", 0400, v->dbg, v, &vxd_out_fops);
	dev_info(dev, "A8 VXD decoder: bring-up driver, nothing touched until debugfs apple-vxd-t7000/boot\n");
	return 0;
}

static void apple_vxd_remove(struct platform_device *pdev)
{
	struct apple_vxd *v = platform_get_drvdata(pdev);

	debugfs_remove_recursive(v->dbg);
	if (v->up) {
		v->up = false;
		vxd_wr(v, VXD_HOST_INTERRUPT_ENABLE, 0);
		vxd_reset(v);
		pm_runtime_put_sync(v->dev);
	}
	vxd_job_free(v);
	vxd_free(v, &v->preload);
	vxd_free(v, &v->intra);
	vxd_free(v, &v->vlc);
	vfree(v->job_in);
	vxd_free(v, &v->nalu);
	vxd_free(v, &v->rendec_b);
	vxd_free(v, &v->rendec_a);
	vxd_free(v, &v->fw);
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
		.name = "apple-vxd-t7000",
		.of_match_table = apple_vxd_of_match,
	},
};
module_platform_driver(apple_vxd_driver);

MODULE_DESCRIPTION("Apple A8 (T7000) VXD video decoder bring-up driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(VXD_FW_NAME);
MODULE_FIRMWARE(VXD_VLC_NAME);

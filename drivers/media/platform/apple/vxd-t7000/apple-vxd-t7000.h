/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple A8 (T7000) VXD video decoder (Imagination MSVDX + MTX firmware): shared definitions.
 *
 * Copyright (c) 2026 Jeroen Trappers
 *
 * The core (apple-vxd-t7000-core.c) owns the hardware: power, reset, the decoder MMU, the MTX firmware, the
 * host <-> firmware rings and one decode job at a time. The V4L2 stateless node (apple-vxd-t7000-v4l2.c) and the
 * H.264 unit (apple-vxd-t7000-h264.c, apple-vxd-t7000-h264-parse.c) are adapted from OrchardLinux's apple-vxd
 * (A9 / PVDEC generation, Copyright (c) 2026 Berkay Kösebay) for the A8's MSVDX command format.
 */
#ifndef __APPLE_VXD_T7000_H__
#define __APPLE_VXD_T7000_H__

#include <linux/bitmap.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include "apple-vxd-t7000-h264-parse.h"

#define VXD_DRV_NAME			"apple-vxd-t7000"

#define VXD_MMU_NPT			0x100	/* 1 GB of decoder VA (AppleVXD393 for < 2 GB of RAM) */
#define VXD_MMU_PAGES			(VXD_MMU_NPT * 1024)

/* H.264 limits of this driver (level 4.2 frame size, as AppleVXD393 advertises) */
#define VXD_MAX_W			1920
#define VXD_MAX_H			1088
#define VXD_MAX_SLICES			APPLE_VXD_H264_MAX_SLICES
#define VXD_SEG_SIZE			SZ_4K	/* command buffer bytes per slice segment */
#define VXD_JOB_TIMEOUT_MS		1000

/* a coherent buffer mapped into the decoder MMU */
struct vxd_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	u32 va;		/* decoder MMU address */
};

/* one RENDER message of a job */
struct vxd_render {
	u16 flags;
	u16 ncmd;	/* command words */
	u32 cmd_va;
};

struct apple_vxd;

/*
 * One picture on the hardware: one RENDER message per slice segment, each with its own fence; the last one asks for
 * the completion message (0xc0). @done runs exactly once: from the interrupt handler (completion or failure message)
 * or from the watchdog (after the firmware was restarted), with 0 or a negative error.
 */
struct vxd_job {
	u16 fence_first, fence_last;
	ktime_t t0;
	s64 us;			/* submit -> completion */
	u32 reply[4];		/* the completion message */
	void (*done)(struct apple_vxd *v, struct vxd_job *job, int err);
};

struct apple_vxd {
	struct device *dev;
	void __iomem *regs;
	void __iomem *bridge;
	u32 *bridge_cfg;
	int bridge_n;
	int irq;
	struct dentry *dbg;

	/*
	 * lock: firmware state (up, users, power), boot / restart / shutdown. Never held while waiting for a job.
	 * job_lock (spinlock, IRQ): the job in flight.
	 */
	struct mutex lock;
	bool up;		/* firmware running, interrupts on */
	bool pm_held;		/* runtime PM reference for the firmware */
	bool need_restart;	/* the firmware reported a failure: restart it before the next job */
	bool dbg_hold;		/* booted through debugfs: stays up */
	bool dbg_busy;		/* a debugfs job runs: no V4L2 stream may start */
	unsigned int users;	/* streaming V4L2 contexts */

	/* decoder MMU: page directory, VXD_MMU_NPT page tables, dummy page, VA bitmap (next fit) */
	struct mutex mmu_lock;
	struct vxd_buf pd, pt, dummy;
	unsigned long *va_map;
	u32 va_next;
	bool mmu_dirty;

	/* firmware and its buffers */
	struct vxd_buf fw, rendec_a, rendec_b, nalu;
	u32 to_mtx_off, to_mtx_size, to_host_off, to_host_size;
	u32 msgs;
	u16 fence;

	/* decode buffers shared by every job (one job at a time) */
	struct vxd_buf vlc, intra, preload, cmd;

	spinlock_t job_lock;
	struct vxd_job *job;
	struct delayed_work watchdog;

	/* debugfs jobs (tools/video/h264-job.py) */
	struct mutex dbg_lock;
	struct vxd_buf job_cmd, job_slice;
#define VXD_PICS 16
	struct vxd_buf pic_out[VXD_PICS], pic_coloc[VXD_PICS];
	int last_pic;
	u8 *job_in;
	size_t job_len;
	u32 out_size;
	struct vxd_job dbg_job;
	bool dbg_done;
	wait_queue_head_t dbg_wq;

	/* V4L2 */
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex vdev_lock;
};

/* a V4L2 buffer with its decoder MMU mapping; CAPTURE buffers carry the picture's colocated buffer */
struct vxd_vbuf {
	struct v4l2_m2m_buffer base;
	u32 va;			/* plane 0's first byte */
	u32 map_va;		/* page-aligned mapping */
	size_t map_size;
	struct vxd_buf coloc;
	/*
	 * CAPTURE: what the colocated chunk of a later B picture needs about the picture decoded here: its structure
	 * and POCs, and which reference picture (by CAPTURE timestamp) each hardware DPB slot held, since the motion
	 * stored in @coloc names references by those slots.
	 */
	bool decoded;
	bool field_pic, mbaff;	/* always false for now (progressive only) */
	s32 top_poc, bottom_poc;
	u16 slot_valid;
	u64 slot_ts[V4L2_H264_NUM_DPB_ENTRIES];
};

static inline struct vxd_vbuf *to_vxd_vbuf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct vxd_vbuf, base.vb);
}

struct vxd_ctx {
	struct v4l2_fh fh;
	struct apple_vxd *v;
	struct v4l2_format coded_fmt;
	struct v4l2_format decoded_fmt;
	struct v4l2_ctrl_handler hdl;
	bool powered;		/* holds vxd_get() while the OUTPUT queue streams */
	struct vxd_buf bounce;	/* slices copied here when not 4-byte aligned (allocated on first use) */
	struct vxd_job job;
	struct vb2_v4l2_buffer *src, *dst;
	unsigned int nslices;
	u32 opmode;		/* RENDER OPERATING_MODE of the built picture */
	u32 frames;
	struct apple_vxd_h264_slice slices[VXD_MAX_SLICES];
	u8 list0[VXD_MAX_SLICES][V4L2_H264_REF_LIST_LEN];	/* hardware DPB slot per RefPicList0 entry */
	u8 list1[VXD_MAX_SLICES][V4L2_H264_REF_LIST_LEN];	/* ... and RefPicList1 entry (B slices) */
	struct vxd_render render[VXD_MAX_SLICES];
};

/* core */
int vxd_buf_new(struct apple_vxd *v, struct vxd_buf *b, size_t size);
void vxd_buf_del(struct apple_vxd *v, struct vxd_buf *b);
int vxd_mmu_map(struct apple_vxd *v, dma_addr_t dma, size_t size, u32 *va);
void vxd_mmu_unmap(struct apple_vxd *v, u32 va, size_t size);
int vxd_get(struct apple_vxd *v);
void vxd_put(struct apple_vxd *v);
int vxd_prepare_job(struct apple_vxd *v);
int vxd_job_submit(struct apple_vxd *v, struct vxd_job *job, const struct vxd_render *r, unsigned int n,
		   u32 opmode);

/* v4l2 */
int vxd_v4l2_init(struct apple_vxd *v);
void vxd_v4l2_cleanup(struct apple_vxd *v);

/* h264 */
extern const struct v4l2_ctrl_ops vxd_h264_ctrl_ops;
int vxd_h264_run(struct vxd_ctx *ctx);
size_t vxd_h264_coloc_size(u32 width, u32 height);

#endif /* __APPLE_VXD_T7000_H__ */

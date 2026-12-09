// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple M2 scaler and colour space converter ("MSR"): a V4L2 mem2mem scaler
 *
 * The S8000/S8003 (A9) scaler is the block iOS drives with
 * AppleM2ScalerCSCDriver through its AppleM2ScalerCSCHalMSR4 HAL (ADT
 * "scaler,s8000", hardware-version 3, version register 0x50000). It reads a
 * source surface and writes a destination surface through its own DART,
 * scaling with two polyphase filters on the way (9 taps vertically, 15
 * horizontally, 32 phases). There is no firmware: the host programs the two
 * surfaces and the scalers, starts a frame, and one interrupt ends it.
 *
 * This driver scales and converts between 8-bit YCbCr in two planes: NV12,
 * NV16 and NV24. The source can be cropped. It computes each filter for the
 * exact scale ratio and uses all 15 horizontal taps. The block's colour space converter,
 * dither, rotation and RGB formats are not used yet, so the pictures keep
 * their colorimetry.
 *
 * The register names are working names, read from the iOS driver; see
 * re/SCALER-6S.md in the linux-on-iphone6 tree for what is known of them.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "apple-msr-filters.h"

#define MSR_NAME		"apple-msr"

/* Global control. Write 1, then 0, and the version reads back. */
#define MSR_VERSION		0x000
#define MSR_RESET		0x004
#define MSR_IRQ_EN		0x01c
#define  MSR_IRQ_DONE		BIT(0)
#define  MSR_IRQ_DEBUG		BIT(1)
#define  MSR_IRQ_RD_ERR		BIT(3)
#define  MSR_IRQ_WR_ERR		BIT(4)
#define  MSR_IRQ_ERRORS		(MSR_IRQ_DEBUG | MSR_IRQ_RD_ERR | MSR_IRQ_WR_ERR)
#define  MSR_IRQ_ALL		(MSR_IRQ_DONE | MSR_IRQ_ERRORS)
#define MSR_IRQ_STATUS		0x020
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

/*
 * The vertical scaler at 0x1000, the horizontal one at 0x2000. Each scales
 * luma and chroma with steps and initial phases of their own; the filter
 * registers hold the chroma coefficient in the high half and the luma one in
 * the low half.
 */
#define MSR_SCALE_V		0x1000
#define MSR_SCALE_H		0x2000
#define  MSR_SC_ENABLE		0x00
#define  MSR_SC_INIT_Y		0x04
#define  MSR_SC_INIT_C		0x08
#define  MSR_SC_STEP_Y		0x0c
#define  MSR_SC_STEP_C		0x10
#define  MSR_SC_FILTER		0x400
#define MSR_TAPS_V		9
#define MSR_TAPS_H		15
#define MSR_FILTER_PHASES	32

/* Steps: source/destination in unsigned 3.19, shifted up by one */
#define MSR_STEP_FRAC		19
#define MSR_STEP_ONE		BIT(MSR_STEP_FRAC)
/* Initial phases: signed 1.20 in 21 bits */
#define MSR_INIT_ONE		BIT(20)
#define MSR_INIT_MASK		GENMASK(20, 0)

#define MSR_MIN_SIZE		16
#define MSR_MAX_SIZE		4096
/* the largest downscale; the filters are made for 4:1 at most */
#define MSR_MAX_RATIO		4
#define MSR_PITCH_ALIGN		64
#define MSR_TIMEOUT_MS		1000

static bool center = true;
module_param(center, bool, 0644);
MODULE_PARM_DESC(center, "align pixel centres when scaling (1, default) or top-left corners (0)");

struct msr_fmt {
	u32 fourcc;
	u8 code;	/* hardware format code */
	u8 hsub, vsub;	/* chroma subsampling */
};

/* 8-bit YCbCr in two planes; the codes are the A9's */
static const struct msr_fmt msr_formats[] = {
	{ V4L2_PIX_FMT_NV12, 0x10, 2, 2 },
	{ V4L2_PIX_FMT_NV16, 0x11, 2, 1 },
	{ V4L2_PIX_FMT_NV24, 0x12, 1, 1 },
};

struct msr_dev {
	struct device *dev;
	void __iomem *regs;
	int irq;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m;
	struct video_device vdev;
	struct mutex lock;		/* the ioctls and vb2 queues */
	struct msr_ctx *cur;		/* the running job's */
	u32 irq_status;			/* the interrupt's reading */
	bool armed;			/* a frame was started and has not interrupted yet */
	ktime_t started;
	struct delayed_work watchdog;
};

/* one scaler's filter words, chroma << 16 | luma, tap-major, and their steps */
struct msr_filter {
	u32 step_y, step_c;
	u32 w[MSR_TAPS_H * MSR_FILTER_PHASES];
};

struct msr_ctx {
	struct v4l2_fh fh;
	struct msr_dev *msr;
	struct v4l2_pix_format_mplane out_fmt;	/* OUTPUT: the source */
	struct v4l2_pix_format_mplane cap_fmt;	/* CAPTURE: the destination */
	const struct msr_fmt *src, *dst;
	struct v4l2_rect crop;			/* of the source */
	u32 osequence, csequence;
	struct msr_filter filt_v, filt_h;	/* vertical, horizontal */
};

static inline void msr_w(struct msr_dev *msr, u32 reg, u32 val)
{
	writel_relaxed(val, msr->regs + reg);
}

static inline u32 msr_r(struct msr_dev *msr, u32 reg)
{
	return readl_relaxed(msr->regs + reg);
}

static struct msr_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct msr_ctx, fh);
}

static struct msr_ctx *file_to_ctx(struct file *file)
{
	return fh_to_ctx(file->private_data);
}

static const struct msr_fmt *msr_find_fmt(u32 fourcc)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(msr_formats); i++)
		if (msr_formats[i].fourcc == fourcc)
			return &msr_formats[i];
	return NULL;
}

/* ---- geometry ---- */

static u32 msr_pitch_c(const struct msr_fmt *f, u32 bpl)
{
	return bpl * 2 / f->hsub;
}

static u32 msr_raw_size(const struct v4l2_pix_format_mplane *pix, const struct msr_fmt *f)
{
	u32 bpl = pix->plane_fmt[0].bytesperline;

	return bpl * pix->height + msr_pitch_c(f, bpl) * (pix->height / f->vsub);
}

/* the destination sizes a source length scales to */
static u32 msr_dst_min(u32 src)
{
	return max_t(u32, ALIGN(DIV_ROUND_UP(src, MSR_MAX_RATIO), 2), MSR_MIN_SIZE);
}

static u32 msr_dst_max(u32 src)
{
	return min_t(u32, src * MSR_MAX_RATIO, MSR_MAX_SIZE);
}

static bool msr_ratio_ok(u32 src, u32 dst)
{
	return dst * MSR_MAX_RATIO >= src && dst <= src * MSR_MAX_RATIO;
}

/*
 * The block passes the samples through: without its colour space converter
 * the destination has the source's colorimetry. The client says what that
 * is; only an unset colour space is filled in.
 */
static void msr_colorimetry(struct v4l2_pix_format_mplane *pix)
{
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT ||
	    pix->colorspace > V4L2_COLORSPACE_DCI_P3)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	if (pix->xfer_func > V4L2_XFER_FUNC_SMPTE2084)
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	if (pix->ycbcr_enc > V4L2_YCBCR_ENC_SMPTE240M)
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	if (pix->quantization > V4L2_QUANTIZATION_LIM_RANGE)
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
}

static void msr_copy_colorimetry(struct v4l2_pix_format_mplane *to,
				 const struct v4l2_pix_format_mplane *from)
{
	to->colorspace = from->colorspace;
	to->xfer_func = from->xfer_func;
	to->ycbcr_enc = from->ycbcr_enc;
	to->quantization = from->quantization;
}

static void msr_fill(struct v4l2_pix_format_mplane *pix, const struct msr_fmt *f)
{
	u32 w = ALIGN(clamp_t(u32, pix->width, MSR_MIN_SIZE, MSR_MAX_SIZE), 2);
	u32 h = ALIGN(clamp_t(u32, pix->height, MSR_MIN_SIZE, MSR_MAX_SIZE), 2);
	u32 bpl = ALIGN(w, MSR_PITCH_ALIGN);

	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt[0].reserved, 0, sizeof(pix->plane_fmt[0].reserved));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = f->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;
	pix->plane_fmt[0].bytesperline = bpl;
	pix->plane_fmt[0].sizeimage = bpl * h + msr_pitch_c(f, bpl) * (h / f->vsub);
}

/* a crop rectangle inside the source, that scales to the destination */
static void msr_adjust_crop(struct msr_ctx *ctx, struct v4l2_rect *r)
{
	u32 sw = ctx->out_fmt.width, sh = ctx->out_fmt.height;
	u32 dw = ctx->cap_fmt.width, dh = ctx->cap_fmt.height;
	u32 w, h;

	w = clamp_t(u32, ALIGN(r->width, 2), MSR_MIN_SIZE, sw);
	h = clamp_t(u32, ALIGN(r->height, 2), MSR_MIN_SIZE, sh);
	w = clamp_t(u32, w, DIV_ROUND_UP(dw, MSR_MAX_RATIO), dw * MSR_MAX_RATIO);
	h = clamp_t(u32, h, DIV_ROUND_UP(dh, MSR_MAX_RATIO), dh * MSR_MAX_RATIO);
	w = min(ALIGN(w, 2), sw);
	h = min(ALIGN(h, 2), sh);
	r->left = clamp_t(s32, r->left, 0, sw - w) & ~1;
	r->top = clamp_t(s32, r->top, 0, sh - h) & ~1;
	r->width = w;
	r->height = h;
}

/* ---- the block ---- */

/* the soft reset and the two writes iOS follows it with */
static void msr_reset(struct msr_dev *msr)
{
	msr_w(msr, MSR_RESET, 1);
	msr_w(msr, MSR_RESET, 0);
	msr_w(msr, MSR_INIT_C00, 0x3ff);
	msr_w(msr, MSR_INIT_A0, 1);
}

static void msr_program_surface(struct msr_dev *msr, u32 base, const struct msr_fmt *f,
				u32 bpl, u32 addr_y, u32 addr_c, u32 w, u32 h)
{
	msr_w(msr, base + MSR_PL_FORMAT, f->code);
	msr_w(msr, base + MSR_PL_ADDR_Y, addr_y);
	msr_w(msr, base + MSR_PL_ADDR_C, addr_c);
	msr_w(msr, base + MSR_PL_PITCH_Y, bpl);
	msr_w(msr, base + MSR_PL_PITCH_C, msr_pitch_c(f, bpl));
	msr_w(msr, base + MSR_PL_OFFSET_Y, 0);
	msr_w(msr, base + MSR_PL_OFFSET_C, 0);
	msr_w(msr, base + MSR_PL_RANGE, BIT(31));
	msr_w(msr, base + MSR_PL_SIZE,
	      FIELD_PREP(MSR_PL_SIZE_W, w) | FIELD_PREP(MSR_PL_SIZE_H, h));
}

/* source/destination in 3.19 */
static u32 msr_step(u32 src, u32 dst)
{
	return div_u64((u64)src << MSR_STEP_FRAC, dst);
}

/*
 * The phase of the first output sample. With centres aligned, the first
 * output pixel's centre lies (step - 1) / 2 input pixels past the first input
 * pixel's; the register takes less than one pixel, which covers steps up to
 * 3, and larger steps keep the largest phase it takes.
 */
static u32 msr_init_phase(u32 step)
{
	s32 init;

	if (!center)
		return 0;
	/* (step - 1) / 2 in 3.19 is step - 1 in 1.20 */
	init = (s32)step - MSR_STEP_ONE;
	init = clamp_t(s32, init, -(s32)MSR_INIT_ONE, (s32)MSR_INIT_ONE - 1);
	return (u32)init & MSR_INIT_MASK;
}

/*
 * The filters: a sinc cut off at the destination's Nyquist frequency (the
 * source's when upscaling), under a Kaiser window (beta 4) spanning the
 * taps, computed for the exact ratio. Each phase is scaled to sum to 4096
 * (4.12) and the rounding remainder goes to its largest tap, so flat areas
 * come through unchanged. The vertical scaler has 9 taps, the horizontal one
 * 15; phase p puts the output sample ((p + 16) % 32 - 16) / 32 of an input
 * pixel past the centre tap.
 */
static s32 msr_lerp(const s16 *tab, unsigned int len, u64 pos)
{
	u32 i = pos >> 16, f = pos & 0xffff;

	if (i >= len - 1)
		return tab[len - 1];
	return tab[i] + (((tab[i + 1] - tab[i]) * (s32)f) >> 16);
}

static void msr_filter_phase(u32 step, unsigned int taps, unsigned int p, s16 *out)
{
	/* sinc table positions (Q16) per 1/32 pixel of distance */
	u64 sfac = step <= MSR_STEP_ONE ? (MSR_SINC_RES << 16) / 32 :
		   div_u64((u64)MSR_SINC_RES << (16 + MSR_STEP_FRAC), 32 * step);
	s32 off32 = (p + 16) % MSR_FILTER_PHASES - 16;
	s32 c = taps / 2, v[MSR_TAPS_H];
	s64 sum = 0;
	unsigned int t, big = 0;
	s32 left = 4096;

	for (t = 0; t < taps; t++) {
		u32 ax = abs(32 * ((s32)t - c) - off32);
		s32 w = msr_lerp(msr_window, MSR_WIN_RES + 1,
				 div_u64((u64)ax * MSR_WIN_RES << 16, 16 * taps));

		v[t] = msr_lerp(msr_sinc, MSR_SINC_LEN, ax * sfac) * w;
		sum += v[t];
	}
	for (t = 0; t < taps; t++) {
		s64 x = (s64)v[t] * 4096;

		out[t] = div64_s64(x + (x >= 0 ? sum / 2 : -(sum / 2)), sum);
		left -= out[t];
		if (abs(out[t]) > abs(out[big]))
			big = t;
	}
	out[big] += left;
}

static void msr_filter_update(struct msr_filter *f, unsigned int taps,
			      u32 step_y, u32 step_c)
{
	s16 y[MSR_TAPS_H], c[MSR_TAPS_H];
	unsigned int t, p;

	if (f->step_y == step_y && f->step_c == step_c)
		return;
	for (p = 0; p < MSR_FILTER_PHASES; p++) {
		msr_filter_phase(step_y, taps, p, y);
		if (step_c == step_y)
			memcpy(c, y, sizeof(c));
		else
			msr_filter_phase(step_c, taps, p, c);
		for (t = 0; t < taps; t++)
			f->w[t * MSR_FILTER_PHASES + p] = (u16)c[t] << 16 | (u16)y[t];
	}
	f->step_y = step_y;
	f->step_c = step_c;
}

static void msr_scaler_steps(u32 src, u32 dst, u8 src_sub, u8 dst_sub,
			     u32 *step_y, u32 *step_c)
{
	*step_y = msr_step(src, dst);
	*step_c = msr_step(src / src_sub, dst / dst_sub);
}

/* compute both scalers' filters for the context's sizes, if they changed */
static void msr_filters_prepare(struct msr_ctx *ctx)
{
	const struct v4l2_rect *c = &ctx->crop;
	u32 sy, sc;

	if (!msr_ratio_ok(c->width, ctx->cap_fmt.width) ||
	    !msr_ratio_ok(c->height, ctx->cap_fmt.height))
		return;
	msr_scaler_steps(c->height, ctx->cap_fmt.height, ctx->src->vsub, ctx->dst->vsub, &sy, &sc);
	msr_filter_update(&ctx->filt_v, MSR_TAPS_V, sy, sc);
	msr_scaler_steps(c->width, ctx->cap_fmt.width, ctx->src->hsub, ctx->dst->hsub, &sy, &sc);
	msr_filter_update(&ctx->filt_h, MSR_TAPS_H, sy, sc);
}

/*
 * Filter experiments: debugfs "filters" takes the words of both scalers as
 * they go to the registers (vertical 9 x 32, then horizontal 15 x 32, each
 * chroma << 16 | luma, tap-major), and every frame uses them instead of the
 * computed filters until anything shorter is written.
 */
static u32 msr_ovr[(MSR_TAPS_V + MSR_TAPS_H) * MSR_FILTER_PHASES];
static bool msr_ovr_on;
static struct dentry *msr_debugfs;

static ssize_t msr_filters_write(struct file *file, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	if (count != sizeof(msr_ovr)) {
		WRITE_ONCE(msr_ovr_on, false);
		return count;
	}
	if (copy_from_user(msr_ovr, buf, count))
		return -EFAULT;
	WRITE_ONCE(msr_ovr_on, true);
	return count;
}

static const struct file_operations msr_filters_fops = {
	.owner = THIS_MODULE,
	.write = msr_filters_write,
	.llseek = noop_llseek,
};

static void msr_program_scaler(struct msr_dev *msr, struct msr_filter *f, u32 base,
			       unsigned int taps, u32 src, u32 dst, u8 src_sub, u8 dst_sub)
{
	u32 step_y, step_c;
	unsigned int i;

	msr_scaler_steps(src, dst, src_sub, dst_sub, &step_y, &step_c);
	if (step_y == MSR_STEP_ONE && step_c == MSR_STEP_ONE) {
		msr_w(msr, base + MSR_SC_ENABLE, 0);
		return;
	}
	/* normally ready from the ioctls; computed here if not */
	msr_filter_update(f, taps, step_y, step_c);
	for (i = 0; i < taps * MSR_FILTER_PHASES; i++)
		msr_w(msr, base + MSR_SC_FILTER + 4 * i, !READ_ONCE(msr_ovr_on) ? f->w[i] :
		      msr_ovr[(taps == MSR_TAPS_V ? 0 : MSR_TAPS_V * MSR_FILTER_PHASES) + i]);
	msr_w(msr, base + MSR_SC_INIT_Y, msr_init_phase(step_y));
	msr_w(msr, base + MSR_SC_INIT_C, msr_init_phase(step_c));
	msr_w(msr, base + MSR_SC_STEP_Y, step_y << 1);
	msr_w(msr, base + MSR_SC_STEP_C, step_c << 1);
	msr_w(msr, base + MSR_SC_ENABLE, 1);
}

static void msr_run_frame(struct msr_ctx *ctx, struct vb2_v4l2_buffer *src,
			  struct vb2_v4l2_buffer *dst)
{
	struct msr_dev *msr = ctx->msr;
	const struct msr_fmt *sf = ctx->src, *df = ctx->dst;
	const struct v4l2_rect *c = &ctx->crop;
	u32 sbpl = ctx->out_fmt.plane_fmt[0].bytesperline;
	u32 dbpl = ctx->cap_fmt.plane_fmt[0].bytesperline;
	u32 dw = ctx->cap_fmt.width, dh = ctx->cap_fmt.height;
	dma_addr_t s = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t d = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	dma_addr_t sc = s + sbpl * ctx->out_fmt.height;
	dma_addr_t dc = d + dbpl * dh;

	/* the crop moves the plane addresses: left and top are even */
	s += c->top * sbpl + c->left;
	sc += c->top / sf->vsub * msr_pitch_c(sf, sbpl) + c->left / sf->hsub * 2;

	msr_program_surface(msr, MSR_SRC, sf, sbpl, s, sc, c->width, c->height);
	msr_program_surface(msr, MSR_DST, df, dbpl, d, dc, dw, dh);
	msr_w(msr, MSR_ROTATION, 0);
	msr_w(msr, MSR_CSC_CTRL, 0);
	msr_w(msr, MSR_DITHER_CTRL, 0);
	msr_w(msr, MSR_ALPHA, 0x3ff);
	msr_w(msr, MSR_DMA_CFG, 0xe0);
	msr_program_scaler(msr, &ctx->filt_v, MSR_SCALE_V, MSR_TAPS_V, c->height, dh,
			   sf->vsub, df->vsub);
	msr_program_scaler(msr, &ctx->filt_h, MSR_SCALE_H, MSR_TAPS_H, c->width, dw,
			   sf->hsub, df->hsub);

	msr_w(msr, MSR_IRQ_STATUS, MSR_IRQ_ALL);
	msr_w(msr, MSR_IRQ_EN, MSR_IRQ_ALL);
	msr_w(msr, MSR_UPDATE_MASK, 0xfffffffe);
	WRITE_ONCE(msr->armed, true);
	msr->started = ktime_get();
	/* the buffers' and the registers' writes before the start */
	writel(1, msr->regs + MSR_START);
}

/* ---- jobs ---- */

static void msr_job_end(struct msr_dev *msr, bool ok, bool powered)
{
	struct msr_ctx *ctx = msr->cur;
	struct vb2_v4l2_buffer *src, *dst;
	enum vb2_buffer_state state = ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	if (!ctx)
		return;
	msr->cur = NULL;
	if (powered) {
		msr_reset(msr);
		pm_runtime_mark_last_busy(msr->dev);
		pm_runtime_put_autosuspend(msr->dev);
	}
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src && dst)
		v4l2_m2m_buf_copy_metadata(src, dst);
	if (src) {
		src->sequence = ctx->osequence++;
		v4l2_m2m_buf_done(src, state);
	}
	if (dst) {
		dst->sequence = ctx->csequence++;
		vb2_set_plane_payload(&dst->vb2_buf, 0, msr_raw_size(&ctx->cap_fmt, ctx->dst));
		v4l2_m2m_buf_done(dst, state);
	}
	v4l2_m2m_job_finish(msr->m2m, ctx->fh.m2m_ctx);
}

static void msr_device_run(void *priv)
{
	struct msr_ctx *ctx = priv;
	struct msr_dev *msr = ctx->msr;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	msr->cur = ctx;
	msr->irq_status = 0;
	/* a format or crop set while the other queue streamed can be out of range */
	if (!msr_ratio_ok(ctx->crop.width, ctx->cap_fmt.width) ||
	    !msr_ratio_ok(ctx->crop.height, ctx->cap_fmt.height)) {
		dev_dbg(msr->dev, "cannot scale %ux%u to %ux%u\n", ctx->crop.width,
			ctx->crop.height, ctx->cap_fmt.width, ctx->cap_fmt.height);
		msr_job_end(msr, false, false);
		return;
	}
	if (pm_runtime_resume_and_get(msr->dev)) {
		msr_job_end(msr, false, false);
		return;
	}
	msr_reset(msr);
	msr_run_frame(ctx, src, dst);
	schedule_delayed_work(&msr->watchdog, msecs_to_jiffies(MSR_TIMEOUT_MS));
}

static irqreturn_t msr_irq(int irq, void *data)
{
	struct msr_dev *msr = data;
	u32 status = msr_r(msr, MSR_IRQ_STATUS);

	if (!status)
		return IRQ_NONE;
	msr_w(msr, MSR_IRQ_EN, 0);
	msr_w(msr, MSR_IRQ_STATUS, status);
	if (!READ_ONCE(msr->armed))
		return IRQ_HANDLED;
	WRITE_ONCE(msr->armed, false);
	msr->irq_status = status;
	return IRQ_WAKE_THREAD;
}

static irqreturn_t msr_irq_thread(int irq, void *data)
{
	struct msr_dev *msr = data;
	u32 st = msr->irq_status;
	bool ok = (st & MSR_IRQ_DONE) && !(st & MSR_IRQ_ERRORS);
	struct msr_ctx *ctx = msr->cur;

	cancel_delayed_work(&msr->watchdog);
	if (!ctx)
		return IRQ_HANDLED;
	if (ok)
		dev_dbg(msr->dev, "%ux%u %p4cc -> %ux%u %p4cc: %lld us\n",
			ctx->crop.width, ctx->crop.height, &ctx->src->fourcc,
			ctx->cap_fmt.width, ctx->cap_fmt.height, &ctx->dst->fourcc,
			ktime_us_delta(ktime_get(), msr->started));
	else
		dev_warn_ratelimited(msr->dev, "frame failed: irq status %#x, debug %#x\n",
				     st, msr_r(msr, MSR_DEBUG_STATUS));
	msr_job_end(msr, ok, true);
	return IRQ_HANDLED;
}

/* a frame takes milliseconds; the block has no timeout of its own */
static void msr_watchdog(struct work_struct *work)
{
	struct msr_dev *msr = container_of(work, struct msr_dev, watchdog.work);

	disable_irq(msr->irq); /* and wait for a handler that runs */
	/* a late run for a frame that ended, while the next one runs */
	if (ktime_ms_delta(ktime_get(), msr->started) < MSR_TIMEOUT_MS) {
		enable_irq(msr->irq);
		return;
	}
	WRITE_ONCE(msr->armed, false);
	if (msr->cur) {
		dev_err(msr->dev, "frame timed out: irq status %#x, debug %#x\n",
			msr_r(msr, MSR_IRQ_STATUS), msr_r(msr, MSR_DEBUG_STATUS));
		msr_w(msr, MSR_IRQ_EN, 0);
		msr_job_end(msr, false, true);
	}
	enable_irq(msr->irq);
}

/* ---- queues ---- */

static int msr_queue_setup(struct vb2_queue *vq, unsigned int *nbufs, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct msr_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
					     &ctx->out_fmt : &ctx->cap_fmt;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= pix->plane_fmt[0].sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = pix->plane_fmt[0].sizeimage;
	return 0;
}

static int msr_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int msr_buf_prepare(struct vb2_buffer *vb)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool out = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);

	if (out)
		return vb2_plane_size(vb, 0) < msr_raw_size(&ctx->out_fmt, ctx->src) ? -EINVAL : 0;
	return vb2_plane_size(vb, 0) < msr_raw_size(&ctx->cap_fmt, ctx->dst) ? -EINVAL : 0;
}

static void msr_buf_queue(struct vb2_buffer *vb)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int msr_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->osequence = 0;
	else
		ctx->csequence = 0;
	return 0;
}

static void msr_stop_streaming(struct vb2_queue *q)
{
	struct msr_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;

	for (;;) {
		vb = V4L2_TYPE_IS_OUTPUT(q->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)
						   : v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vb)
			break;
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops msr_qops = {
	.queue_setup = msr_queue_setup,
	.buf_out_validate = msr_buf_out_validate,
	.buf_prepare = msr_buf_prepare,
	.buf_queue = msr_buf_queue,
	.start_streaming = msr_start_streaming,
	.stop_streaming = msr_stop_streaming,
};

static int msr_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct msr_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &msr_qops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->msr->lock;
	src->dev = ctx->msr->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &msr_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->msr->lock;
	dst->dev = ctx->msr->dev;
	return vb2_queue_init(dst);
}

/* ---- ioctls ---- */

static int msr_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	strscpy(cap->driver, MSR_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Apple S8000 M2 scaler", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(ctx->msr->dev));
	return 0;
}

static int msr_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(msr_formats))
		return -EINVAL;
	f->pixelformat = msr_formats[f->index].fourcc;
	return 0;
}

static int msr_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	if (fs->index || !msr_find_fmt(fs->pixel_format))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){
		MSR_MIN_SIZE, MSR_MAX_SIZE, 2, MSR_MIN_SIZE, MSR_MAX_SIZE, 2
	};
	return 0;
}

static int msr_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->out_fmt : ctx->cap_fmt;
	return 0;
}

static const struct msr_fmt *msr_try(struct msr_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct msr_fmt *fmt = msr_find_fmt(pix->pixelformat);

	if (!fmt)
		fmt = &msr_formats[0];
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		msr_fill(pix, fmt);
		msr_colorimetry(pix);
	} else {
		/* a size the source crop scales to */
		pix->width = clamp_t(u32, pix->width, msr_dst_min(ctx->crop.width),
				     msr_dst_max(ctx->crop.width));
		pix->height = clamp_t(u32, pix->height, msr_dst_min(ctx->crop.height),
				      msr_dst_max(ctx->crop.height));
		msr_fill(pix, fmt);
		msr_copy_colorimetry(pix, &ctx->out_fmt);
	}
	return fmt;
}

static int msr_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	msr_try(file_to_ctx(file), f);
	return 0;
}

static int msr_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	const struct msr_fmt *fmt;

	if (vb2_is_busy(vq))
		return -EBUSY;
	fmt = msr_try(ctx, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->out_fmt = f->fmt.pix_mp;
		ctx->src = fmt;
		ctx->crop = (struct v4l2_rect){ 0, 0, ctx->out_fmt.width, ctx->out_fmt.height };
		msr_copy_colorimetry(&ctx->cap_fmt, &ctx->out_fmt);
		/* the destination follows into the range the new source scales to */
		if (!vb2_is_busy(cap_vq)) {
			struct v4l2_format cf = {
				.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
				.fmt.pix_mp = ctx->cap_fmt,
			};

			msr_try(ctx, &cf);
			ctx->cap_fmt = cf.fmt.pix_mp;
		}
	} else {
		ctx->cap_fmt = f->fmt.pix_mp;
		ctx->dst = fmt;
	}
	msr_filters_prepare(ctx);
	return 0;
}

static int msr_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ 0, 0, ctx->out_fmt.width, ctx->out_fmt.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int msr_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct msr_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	msr_adjust_crop(ctx, &s->r);
	ctx->crop = s->r;
	msr_filters_prepare(ctx);
	return 0;
}

static const struct v4l2_ioctl_ops msr_ioctl_ops = {
	.vidioc_querycap = msr_querycap,
	.vidioc_enum_fmt_vid_cap = msr_enum_fmt,
	.vidioc_enum_fmt_vid_out = msr_enum_fmt,
	.vidioc_enum_framesizes = msr_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = msr_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = msr_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = msr_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = msr_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = msr_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = msr_s_fmt,
	.vidioc_g_selection = msr_g_selection,
	.vidioc_s_selection = msr_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

/* ---- files ---- */

static const struct v4l2_m2m_ops msr_m2m_ops = {
	.device_run = msr_device_run,
};

static int msr_open(struct file *file)
{
	struct msr_dev *msr = video_drvdata(file);
	struct msr_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->msr = msr;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->src = &msr_formats[0];
	ctx->dst = &msr_formats[0];
	ctx->out_fmt.width = 640;
	ctx->out_fmt.height = 480;
	msr_fill(&ctx->out_fmt, ctx->src);
	msr_colorimetry(&ctx->out_fmt);
	ctx->cap_fmt = ctx->out_fmt;
	ctx->crop = (struct v4l2_rect){ 0, 0, 640, 480 };
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(msr->m2m, ctx, msr_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int msr_release(struct file *file)
{
	struct msr_ctx *ctx = file_to_ctx(file);
	struct msr_dev *msr = ctx->msr;

	mutex_lock(&msr->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&msr->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations msr_fops = {
	.owner = THIS_MODULE,
	.open = msr_open,
	.release = msr_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- device ---- */

static int msr_runtime_resume(struct device *dev)
{
	return 0; /* each frame begins with a soft reset */
}

static int msr_runtime_suspend(struct device *dev)
{
	return 0;
}

static const struct dev_pm_ops msr_pm_ops = {
	RUNTIME_PM_OPS(msr_runtime_suspend, msr_runtime_resume, NULL)
};

static int msr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msr_dev *msr;
	u32 version;
	int ret;

	msr = devm_kzalloc(dev, sizeof(*msr), GFP_KERNEL);
	if (!msr)
		return -ENOMEM;
	msr->dev = dev;
	msr->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(msr->regs))
		return PTR_ERR(msr->regs);
	msr->irq = platform_get_irq(pdev, 0);
	if (msr->irq < 0)
		return msr->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mutex_init(&msr->lock);
	msr_debugfs = debugfs_create_dir("apple-msr", NULL);
	debugfs_create_file("filters", 0200, msr_debugfs, NULL, &msr_filters_fops);
	INIT_DELAYED_WORK(&msr->watchdog, msr_watchdog);
	platform_set_drvdata(pdev, msr);

	pm_runtime_set_autosuspend_delay(dev, 200);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;
	msr_w(msr, MSR_VERSION, 1);
	msr_w(msr, MSR_VERSION, 0);
	version = msr_r(msr, MSR_VERSION);
	msr_reset(msr);
	msr_w(msr, MSR_IRQ_EN, 0);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	ret = devm_request_threaded_irq(dev, msr->irq, msr_irq, msr_irq_thread, IRQF_ONESHOT,
					dev_name(dev), msr);
	if (ret)
		return ret;
	ret = v4l2_device_register(dev, &msr->v4l2_dev);
	if (ret)
		return ret;
	msr->m2m = v4l2_m2m_init(&msr_m2m_ops);
	if (IS_ERR(msr->m2m)) {
		ret = PTR_ERR(msr->m2m);
		goto err_v4l2;
	}

	msr->vdev.fops = &msr_fops;
	msr->vdev.ioctl_ops = &msr_ioctl_ops;
	msr->vdev.release = video_device_release_empty;
	msr->vdev.lock = &msr->lock;
	msr->vdev.v4l2_dev = &msr->v4l2_dev;
	msr->vdev.vfl_dir = VFL_DIR_M2M;
	msr->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(msr->vdev.name, MSR_NAME, sizeof(msr->vdev.name));
	video_set_drvdata(&msr->vdev, msr);
	ret = video_register_device(&msr->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	dev_info(dev, "M2 scaler, version %#x: %s\n", version,
		 video_device_node_name(&msr->vdev));
	return 0;

err_m2m:
	v4l2_m2m_release(msr->m2m);
err_v4l2:
	v4l2_device_unregister(&msr->v4l2_dev);
	return ret;
}

static void msr_remove(struct platform_device *pdev)
{
	struct msr_dev *msr = platform_get_drvdata(pdev);

	debugfs_remove_recursive(msr_debugfs);
	video_unregister_device(&msr->vdev);
	cancel_delayed_work_sync(&msr->watchdog);
	v4l2_m2m_release(msr->m2m);
	v4l2_device_unregister(&msr->v4l2_dev);
}

static const struct of_device_id msr_of_match[] = {
	{ .compatible = "apple,s8000-scaler" },
	{}
};
MODULE_DEVICE_TABLE(of, msr_of_match);

static struct platform_driver msr_driver = {
	.probe = msr_probe,
	.remove = msr_remove,
	.driver = {
		.name = MSR_NAME,
		.of_match_table = msr_of_match,
		.pm = pm_ptr(&msr_pm_ops),
	},
};
module_platform_driver(msr_driver);

MODULE_DESCRIPTION("Apple M2 scaler V4L2 mem2mem driver");
MODULE_LICENSE("Dual MIT/GPL");

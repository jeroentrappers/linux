// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A8 (T7000) VXD video decoder: V4L2 stateless m2m node.
 *
 * Copyright (c) 2026 Berkay Kösebay
 * Copyright (c) 2026 Jeroen Trappers
 *
 * Adapted from OrchardLinux's apple-vxd (apple-vxd-v4l2.c, itself following the rkvdec stateless template) for the
 * A8's MSVDX: one video node with a media controller (request API mandatory on OUTPUT), mplane queues of one plane,
 * OUTPUT V4L2_PIX_FMT_H264_SLICE (frame based, Annex-B), CAPTURE V4L2_PIX_FMT_NV12 (CbCr right after Y, rows
 * aligned to 64 bytes, height a multiple of 16). One job at a time (single pipe): device_run() builds the picture
 * and submits it; the firmware's completion message (or the watchdog) finishes both buffers.
 */

#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "apple-vxd-t7000.h"

#define VXD_MIN_BITSTREAM_SIZE		SZ_1M
#define VXD_NV12_STRIDE_ALIGN		64

static const struct v4l2_frmsize_stepwise vxd_frmsize = {
	.min_width = 16,
	.max_width = VXD_MAX_W,
	.step_width = 16,
	.min_height = 16,
	.max_height = VXD_MAX_H,
	.step_height = 16,
};

static struct vxd_ctx *file_to_vxd_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct vxd_ctx, fh);
}

/* ---- formats ------------------------------------------------------------------------------------------------- */

static void vxd_reset_fmt(struct v4l2_format *f, u32 type, u32 fourcc)
{
	memset(f, 0, sizeof(*f));
	f->type = type;
	f->fmt.pix_mp.pixelformat = fourcc;
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_REC709;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	f->fmt.pix_mp.num_planes = 1;
}

/* NV12, one plane: stride align64(width) (EXT_ROW_STRIDE counts 64-byte units), CbCr at stride * height */
static void vxd_fill_nv12(struct v4l2_pix_format_mplane *pix)
{
	u32 stride;

	v4l2_apply_frmsize_constraints(&pix->width, &pix->height, &vxd_frmsize);
	stride = ALIGN(pix->width, VXD_NV12_STRIDE_ALIGN);
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->num_planes = 1;
	pix->field = V4L2_FIELD_NONE;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = stride * pix->height * 3 / 2;
}

static void vxd_fill_coded(struct v4l2_pix_format_mplane *pix)
{
	u32 size = pix->plane_fmt[0].sizeimage;

	v4l2_apply_frmsize_constraints(&pix->width, &pix->height, &vxd_frmsize);
	pix->pixelformat = V4L2_PIX_FMT_H264_SLICE;
	pix->num_planes = 1;
	pix->field = V4L2_FIELD_NONE;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	/* one access unit per buffer; one byte per pixel covers a level 4.2 intra picture */
	pix->plane_fmt[0].sizeimage = max3(size, (u32)VXD_MIN_BITSTREAM_SIZE,
					   (u32)PAGE_ALIGN(pix->width * pix->height));
}

static void vxd_reset_decoded_fmt(struct vxd_ctx *ctx)
{
	struct v4l2_format *f = &ctx->decoded_fmt;

	vxd_reset_fmt(f, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, V4L2_PIX_FMT_NV12);
	f->fmt.pix_mp.width = ctx->coded_fmt.fmt.pix_mp.width;
	f->fmt.pix_mp.height = ctx->coded_fmt.fmt.pix_mp.height;
	vxd_fill_nv12(&f->fmt.pix_mp);
}

static void vxd_reset_coded_fmt(struct vxd_ctx *ctx)
{
	struct v4l2_format *f = &ctx->coded_fmt;

	vxd_reset_fmt(f, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, V4L2_PIX_FMT_H264_SLICE);
	f->fmt.pix_mp.width = vxd_frmsize.min_width;
	f->fmt.pix_mp.height = vxd_frmsize.min_height;
	vxd_fill_coded(&f->fmt.pix_mp);
}

static int vxd_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, VXD_DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Apple A8 VXD decoder", sizeof(cap->card));
	return 0;
}

static int vxd_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || fsize->pixel_format != V4L2_PIX_FMT_H264_SLICE)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = vxd_frmsize;
	return 0;
}

static int vxd_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_H264_SLICE;
	return 0;
}

static int vxd_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int vxd_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	*f = file_to_vxd_ctx(file)->coded_fmt;
	return 0;
}

static int vxd_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	*f = file_to_vxd_ctx(file)->decoded_fmt;
	return 0;
}

static int vxd_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	vxd_fill_coded(&f->fmt.pix_mp);
	return 0;
}

/* CAPTURE follows the coded size; userspace may ask for a larger surface, not a smaller one */
static int vxd_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vxd_ctx *ctx = file_to_vxd_ctx(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	pix->width = max(pix->width, ctx->coded_fmt.fmt.pix_mp.width);
	pix->height = max(pix->height, ctx->coded_fmt.fmt.pix_mp.height);
	vxd_fill_nv12(pix);
	return 0;
}

static int vxd_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vxd_ctx *ctx = file_to_vxd_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct v4l2_format *cap;

	if (vb2_is_busy(v4l2_m2m_get_vq(m2m, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(m2m, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	vxd_fill_coded(&f->fmt.pix_mp);
	ctx->coded_fmt = *f;
	/* the CAPTURE format follows; userspace sets it again after this */
	vxd_reset_decoded_fmt(ctx);
	cap = &ctx->decoded_fmt;
	cap->fmt.pix_mp.colorspace = f->fmt.pix_mp.colorspace;
	cap->fmt.pix_mp.xfer_func = f->fmt.pix_mp.xfer_func;
	cap->fmt.pix_mp.ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	cap->fmt.pix_mp.quantization = f->fmt.pix_mp.quantization;
	return 0;
}

static int vxd_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vxd_ctx *ctx = file_to_vxd_ctx(file);
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	ret = vxd_try_fmt_cap(file, priv, f);
	if (ret)
		return ret;
	ctx->decoded_fmt = *f;
	return 0;
}

static const struct v4l2_ioctl_ops vxd_ioctl_ops = {
	.vidioc_querycap = vxd_querycap,
	.vidioc_enum_framesizes = vxd_enum_framesizes,

	.vidioc_enum_fmt_vid_out = vxd_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = vxd_enum_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = vxd_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane = vxd_g_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = vxd_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = vxd_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = vxd_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = vxd_s_fmt_cap,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_decoder_cmd = v4l2_m2m_ioctl_stateless_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
};

/* ---- controls ------------------------------------------------------------------------------------------------ */

static const struct v4l2_ctrl_config vxd_ctrls[] = {
	{ .id = V4L2_CID_STATELESS_H264_DECODE_PARAMS },
	{ .id = V4L2_CID_STATELESS_H264_SPS, .ops = &vxd_h264_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_H264_PPS, .ops = &vxd_h264_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_H264_SCALING_MATRIX, .ops = &vxd_h264_ctrl_ops },
	{
		.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_H264_START_CODE,
		.min = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
		.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
		.menu_skip_mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
		.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.max = V4L2_MPEG_VIDEO_H264_LEVEL_4_2,
		.def = V4L2_MPEG_VIDEO_H264_LEVEL_4_2,
	},
};

static int vxd_init_ctrls(struct vxd_ctx *ctx)
{
	unsigned int i;
	int ret;

	v4l2_ctrl_handler_init(&ctx->hdl, ARRAY_SIZE(vxd_ctrls));
	for (i = 0; i < ARRAY_SIZE(vxd_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->hdl, &vxd_ctrls[i], ctx);
	ret = ctx->hdl.error;
	if (!ret)
		ret = v4l2_ctrl_handler_setup(&ctx->hdl);
	if (ret) {
		v4l2_ctrl_handler_free(&ctx->hdl);
		return ret;
	}
	ctx->fh.ctrl_handler = &ctx->hdl;
	return 0;
}

/* ---- vb2 ----------------------------------------------------------------------------------------------------- */

static struct v4l2_format *vxd_q_fmt(struct vxd_ctx *ctx, struct vb2_queue *q)
{
	return V4L2_TYPE_IS_OUTPUT(q->type) ? &ctx->coded_fmt : &ctx->decoded_fmt;
}

static int vxd_queue_setup(struct vb2_queue *q, unsigned int *nbufs, unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct v4l2_format *f = vxd_q_fmt(vb2_get_drv_priv(q), q);
	u32 size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

/*
 * Every buffer is mapped into the decoder MMU for its whole life: the slice data is DMAed from OUTPUT buffers and
 * the surfaces of CAPTURE buffers are written and read as references by address. dma-contig buffers are physically
 * contiguous here (no IOMMU in front of the decoder). Memory only: safe with the decoder unpowered.
 */
static int vxd_buf_init(struct vb2_buffer *vb)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vxd_vbuf *buf = to_vxd_vbuf(to_vb2_v4l2_buffer(vb));
	dma_addr_t dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	dma_addr_t start = ALIGN_DOWN(dma, SZ_4K);
	size_t len = vb2_plane_size(vb, 0);
	int ret;

	buf->map_size = ALIGN(dma + len, SZ_4K) - start;
	ret = vxd_mmu_map(ctx->v, start, buf->map_size, &buf->map_va);
	if (ret)
		return ret;
	buf->va = buf->map_va + (u32)(dma - start);
	if (V4L2_TYPE_IS_CAPTURE(vb->type)) {
		const struct v4l2_pix_format_mplane *pix = &ctx->decoded_fmt.fmt.pix_mp;

		ret = vxd_buf_new(ctx->v, &buf->coloc, vxd_h264_coloc_size(pix->width, pix->height));
		if (ret) {
			vxd_mmu_unmap(ctx->v, buf->map_va, buf->map_size);
			buf->va = buf->map_va = 0;
			return ret;
		}
	}
	return 0;
}

static void vxd_buf_cleanup(struct vb2_buffer *vb)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vxd_vbuf *buf = to_vxd_vbuf(to_vb2_v4l2_buffer(vb));

	vxd_buf_del(ctx->v, &buf->coloc);
	vxd_mmu_unmap(ctx->v, buf->map_va, buf->map_size);
	buf->va = buf->map_va = 0;
}

static int vxd_buf_prepare(struct vb2_buffer *vb)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_format *f = vxd_q_fmt(ctx, vb->vb2_queue);
	u32 size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (V4L2_TYPE_IS_CAPTURE(vb->type))
		vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void vxd_buf_queue(struct vb2_buffer *vb)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int vxd_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void vxd_buf_request_complete(struct vb2_buffer *vb)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->hdl);
}

/* OUTPUT streaming: the firmware runs (booted on first use) and the decoder stays powered until it stops */
static int vxd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(q);
	int ret;

	if (V4L2_TYPE_IS_CAPTURE(q->type))
		return 0;
	ret = vxd_get(ctx->v);
	if (ret) {
		struct vb2_v4l2_buffer *vbuf;

		dev_err(ctx->v->dev, "cannot start decoding: %d\n", ret);
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx))) {
			v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req, &ctx->hdl);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
		}
		return ret;
	}
	ctx->powered = true;
	ctx->frames = 0;
	return 0;
}

static void vxd_stop_streaming(struct vb2_queue *q)
{
	struct vxd_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	/* v4l2_m2m_streamoff() waited for this context's job: nothing of it is on the hardware */
	for (;;) {
		vbuf = V4L2_TYPE_IS_OUTPUT(q->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
						      v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req, &ctx->hdl);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
	if (V4L2_TYPE_IS_OUTPUT(q->type) && ctx->powered) {
		ctx->powered = false;
		vxd_put(ctx->v);
		vxd_buf_del(ctx->v, &ctx->bounce);
	}
}

static const struct vb2_ops vxd_qops = {
	.queue_setup = vxd_queue_setup,
	.buf_init = vxd_buf_init,
	.buf_cleanup = vxd_buf_cleanup,
	.buf_prepare = vxd_buf_prepare,
	.buf_queue = vxd_buf_queue,
	.buf_out_validate = vxd_buf_out_validate,
	.buf_request_complete = vxd_buf_request_complete,
	.start_streaming = vxd_start_streaming,
	.stop_streaming = vxd_stop_streaming,
};

static int vxd_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct vxd_ctx *ctx = priv;
	struct apple_vxd *v = ctx->v;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->ops = &vxd_qops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->buf_struct_size = sizeof(struct vxd_vbuf);
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &v->vdev_lock;
	src->dev = v->dev;
	src->supports_requests = true;
	src->requires_requests = true;
	/*
	 * The decoder is not cache coherent: buffers are uncached for the CPU unless userspace asks for cacheable
	 * ones (V4L2_MEMORY_FLAG_NON_COHERENT; vb2 then cleans / invalidates at QBUF / DQBUF). The slice walk reads
	 * the whole access unit, so cacheable OUTPUT buffers are much faster.
	 */
	src->allow_cache_hints = 1;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->ops = &vxd_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->buf_struct_size = sizeof(struct vxd_vbuf);
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &v->vdev_lock;
	dst->dev = v->dev;
	dst->allow_cache_hints = 1;
	return vb2_queue_init(dst);
}

/* ---- m2m ----------------------------------------------------------------------------------------------------- */

/* the firmware answered (interrupt context) or the watchdog gave up */
static void vxd_ctx_job_done(struct apple_vxd *v, struct vxd_job *job, int err)
{
	struct vxd_ctx *ctx = container_of(job, struct vxd_ctx, job);

	dev_dbg(v->dev, "picture %u: %lld us, reply %08x %08x %08x %08x, %d\n", ctx->frames, job->us, job->reply[0],
		job->reply[1], job->reply[2], job->reply[3], err);
	ctx->frames++;
	v4l2_m2m_buf_done_and_job_finish(v->m2m_dev, ctx->fh.m2m_ctx,
					 err ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void vxd_device_run(void *priv)
{
	struct vxd_ctx *ctx = priv;
	struct apple_vxd *v = ctx->v;
	struct media_request *req;
	int ret;

	ctx->src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	ctx->dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	req = ctx->src->vb2_buf.req_obj.req;
	if (req)
		v4l2_ctrl_request_setup(req, &ctx->hdl);
	v4l2_m2m_buf_copy_metadata(ctx->src, ctx->dst);
	ctx->job.done = vxd_ctx_job_done;

	ret = vxd_h264_run(ctx);
	/* the controls were only read while building: complete the request before the job can finish */
	if (req)
		v4l2_ctrl_request_complete(req, &ctx->hdl);
	if (!ret)
		ret = vxd_job_submit(v, &ctx->job, ctx->render, ctx->nslices, ctx->opmode);
	if (ret) {
		ctx->frames++;
		v4l2_m2m_buf_done_and_job_finish(v->m2m_dev, ctx->fh.m2m_ctx, VB2_BUF_STATE_ERROR);
	}
}

static const struct v4l2_m2m_ops vxd_m2m_ops = {
	.device_run = vxd_device_run,
};

/* ---- media / file -------------------------------------------------------------------------------------------- */

static int vxd_request_validate(struct media_request *req)
{
	unsigned int count = vb2_request_buffer_cnt(req);

	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EINVAL;
	return vb2_request_validate(req);
}

static const struct media_device_ops vxd_media_ops = {
	.req_validate = vxd_request_validate,
	.req_queue = v4l2_m2m_request_queue,
};

/* opening the node powers nothing: the firmware boots when OUTPUT starts streaming */
static int vxd_open(struct file *file)
{
	struct apple_vxd *v = video_drvdata(file);
	struct vxd_ctx *ctx;
	int ret;

	ctx = kvzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->v = v;
	ctx->opmode = 0;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	vxd_reset_coded_fmt(ctx);
	vxd_reset_decoded_fmt(ctx);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(v->m2m_dev, ctx, vxd_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err;
	}
	ret = vxd_init_ctrls(ctx);
	if (ret) {
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
		goto err;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
err:
	v4l2_fh_exit(&ctx->fh);
	kvfree(ctx);
	return ret;
}

static int vxd_release(struct file *file)
{
	struct vxd_ctx *ctx = file_to_vxd_ctx(file);
	struct apple_vxd *v = ctx->v;

	mutex_lock(&v->vdev_lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&v->vdev_lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	kvfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vxd_fops = {
	.owner = THIS_MODULE,
	.open = vxd_open,
	.release = vxd_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

int vxd_v4l2_init(struct apple_vxd *v)
{
	int ret;

	ret = v4l2_device_register(v->dev, &v->v4l2_dev);
	if (ret)
		return ret;
	v->m2m_dev = v4l2_m2m_init(&vxd_m2m_ops);
	if (IS_ERR(v->m2m_dev)) {
		ret = PTR_ERR(v->m2m_dev);
		v->m2m_dev = NULL;
		goto err_v4l2;
	}

	v->vdev.lock = &v->vdev_lock;
	v->vdev.v4l2_dev = &v->v4l2_dev;
	v->vdev.fops = &vxd_fops;
	v->vdev.release = video_device_release_empty;
	v->vdev.vfl_dir = VFL_DIR_M2M;
	v->vdev.device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	v->vdev.ioctl_ops = &vxd_ioctl_ops;
	video_set_drvdata(&v->vdev, v);
	strscpy(v->vdev.name, VXD_DRV_NAME, sizeof(v->vdev.name));

	v->mdev.dev = v->dev;
	strscpy(v->mdev.model, VXD_DRV_NAME, sizeof(v->mdev.model));
	media_device_init(&v->mdev);
	v->mdev.ops = &vxd_media_ops;
	v->v4l2_dev.mdev = &v->mdev;

	ret = video_register_device(&v->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_mc;
	ret = v4l2_m2m_register_media_controller(v->m2m_dev, &v->vdev, MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_vdev;
	ret = media_device_register(&v->mdev);
	if (ret)
		goto err_m2m_mc;
	return 0;

err_m2m_mc:
	v4l2_m2m_unregister_media_controller(v->m2m_dev);
err_vdev:
	video_unregister_device(&v->vdev);
err_mc:
	v->v4l2_dev.mdev = NULL;
	media_device_cleanup(&v->mdev);
	v4l2_m2m_release(v->m2m_dev);
	v->m2m_dev = NULL;
err_v4l2:
	v4l2_device_unregister(&v->v4l2_dev);
	dev_err(v->dev, "V4L2 registration failed: %d\n", ret);
	return ret;
}

void vxd_v4l2_cleanup(struct apple_vxd *v)
{
	if (!v->m2m_dev)
		return;
	media_device_unregister(&v->mdev);
	v4l2_m2m_unregister_media_controller(v->m2m_dev);
	video_unregister_device(&v->vdev);
	media_device_cleanup(&v->mdev);
	v4l2_m2m_release(v->m2m_dev);
	v->m2m_dev = NULL;
	v4l2_device_unregister(&v->v4l2_dev);
}

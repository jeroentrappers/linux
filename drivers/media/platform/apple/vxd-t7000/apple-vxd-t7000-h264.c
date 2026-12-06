// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple A8 (T7000) VXD video decoder: H.264 (V4L2 stateless, frame based, Annex-B).
 *
 * Copyright (c) 2026 Berkay Kösebay
 * Copyright (c) 2026 Jeroen Trappers
 *
 * Control validation, reference-list and DPB handling adapted from OrchardLinux's apple-vxd (apple-vxd-h264.c, for
 * the A9's PVDEC); the command buffer is the A8 MSVDX's, ported from tools/video/h264-job.py (bit-exact on hardware
 * for baseline / main I and P pictures up to 1080p) and var/video-re/H264-CMDBUF.md (AppleVXD393 3.28.7, a close
 * relative of psb_video's psb_H264.c).
 *
 * Per picture: the OUTPUT buffer holds one Annex-B access unit; the slices are found and their headers parsed here
 * (apple-vxd-t7000-h264-parse.c). Each slice becomes one command segment (picture header, VLC table, slice data,
 * front-end and back-end registers, IQ, list0, DPB, surfaces, completion) and one RENDER message: one slice 0x4005;
 * several: first 0x2001, middle 0x2000, last 0x4004 (only the last one is answered).
 *
 * Scope: I and P slices, progressive, 4:2:0 8-bit, up to 1920x1088, no 8x8 transform and no scaling lists (flat
 * IQ only); explicit weighted prediction of P slices is written as psb_video does (module parameter wp).
 */

#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/string.h>

#include <media/v4l2-h264.h>
#include <media/videobuf2-dma-contig.h>

#include "apple-vxd-t7000.h"

static bool wp = true;
module_param(wp, bool, 0644);
MODULE_PARM_DESC(wp, "decode P slices with explicit weighted prediction (psb_video's weight chunk; unverified on the A8)");
static unsigned int slice_copy = 1;
module_param(slice_copy, uint, 0644);
MODULE_PARM_DESC(slice_copy, "slice data: 0 DMA from the OUTPUT buffer always (bit offset absorbs misalignment), 1 copy slices whose NAL header is not 4-byte aligned, 2 copy every slice");
static bool clear_coloc = true;
module_param(clear_coloc, bool, 0644);
MODULE_PARM_DESC(clear_coloc, "zero the picture's colocated buffer before decoding it (as the verified debugfs path does)");

#define VXD_NO_REF		0xff
#define VXD_UNUSED_VA		0xdeadbeef
#define VXD_SLICE_TYPE_P	0
#define VXD_SLICE_TYPE_I	2

/* Apple's "high" decode mode (P 3) for every stream: FE / BE_CTRL 0x11, flat IQ, OPERATING_MODE profile 2 */
#define VXD_H264_P		3
#define VXD_H264_FE_CTRL	0x11
#define VXD_H264_OPMODE		(0x10000000 | 0x00010000 | 2 << 20 | 1 << 12)	/* EXT_ROW_STRIDE, H.264, 4:2:0 */

#define VXD_RENDER_FIRST	0x0001
#define VXD_RENDER_LAST		0x0004
#define VXD_RENDER_NO_RESPONSE	0x2000
#define VXD_RENDER_HOST_INT	0x4000

static const u32 vxd_vlc_regs[] = {
	0x00026000, 0x000738a0, 0x000828f4, 0x000a312d, 0x000b5959, 0x000c517b, 0x000d1196, 0x000db1ad,
	0x000e21be, 0x000e59c8, 0x000e79cd, 0x000eb1d3, 0x000ed1d8, 0x000f09dd, 0x000f71e7, 0x001041f6,
	0x1256a4dd, 0x01489292, 0x11248050, 0x000022a2, 0x00002a02, 0x8108282a, 0x00000012,
};

static const u32 vxd_vlc_regs2[] = { 0x0010920e, 0x0010d216, 0x0010f21c };

size_t vxd_h264_coloc_size(u32 width, u32 height)
{
	return (DIV_ROUND_UP(width, 16) * DIV_ROUND_UP(height, 16) * 128 + 0x41ff) & ~0xfffU;
}

/* ---- controls ------------------------------------------------------------------------------------------------ */

static const char *vxd_h264_sps_why(const struct v4l2_ctrl_h264_sps *sps)
{
	if (sps->profile_idc != 66 && sps->profile_idc != 77 && sps->profile_idc != 100)
		return "profile: baseline, main and high only";
	if (V4L2_H264_SPS_HAS_CHROMA_FORMAT(sps) && sps->chroma_format_idc != 1)
		return "chroma format: 4:2:0 only";
	if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8)
		return "bit depth: 8 only";
	if (sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE)
		return "separate colour planes";
	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY))
		return "interlaced (field / MBAFF) streams: progressive only";
	if ((sps->pic_width_in_mbs_minus1 + 1) * 16 > VXD_MAX_W ||
	    (sps->pic_height_in_map_units_minus1 + 1) * 16 > VXD_MAX_H)
		return "picture larger than 1920x1088";
	if (sps->max_num_ref_frames > V4L2_H264_NUM_DPB_ENTRIES)
		return "max_num_ref_frames > 16";
	return NULL;
}

static const char *vxd_h264_pps_why(const struct v4l2_ctrl_h264_pps *pps)
{
	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		return "8x8 transform (High profile tool) not supported yet";
	if (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)
		return "scaling lists not supported yet";
	if (pps->num_slice_groups_minus1)
		return "slice groups (FMO)";
	return NULL;
}

static bool vxd_h264_matrix_flat(const struct v4l2_ctrl_h264_scaling_matrix *m)
{
	return !memchr_inv(m->scaling_list_4x4, 16, sizeof(m->scaling_list_4x4)) &&
	       !memchr_inv(m->scaling_list_8x8, 16, sizeof(m->scaling_list_8x8));
}

/*
 * The defaults (all-zero SPS / PPS before userspace sets them) must pass, or TRY_EXT_CTRLS on the current values
 * fails: an SPS is checked once it names a profile.
 */
static int vxd_h264_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vxd_ctx *ctx = container_of(ctrl->handler, struct vxd_ctx, hdl);
	const char *why = NULL;

	switch (ctrl->id) {
	case V4L2_CID_STATELESS_H264_SPS:
		if (ctrl->p_new.p_h264_sps->profile_idc)
			why = vxd_h264_sps_why(ctrl->p_new.p_h264_sps);
		break;
	case V4L2_CID_STATELESS_H264_PPS:
		why = vxd_h264_pps_why(ctrl->p_new.p_h264_pps);
		break;
	case V4L2_CID_STATELESS_H264_SCALING_MATRIX:
		if (!vxd_h264_matrix_flat(ctrl->p_new.p_h264_scaling_matrix))
			why = "scaling lists not supported yet (flat matrix only)";
		break;
	}
	if (why) {
		dev_warn_ratelimited(ctx->v->dev, "H.264 stream refused: %s\n", why);
		return -EINVAL;
	}
	return 0;
}

const struct v4l2_ctrl_ops vxd_h264_ctrl_ops = {
	.try_ctrl = vxd_h264_try_ctrl,
};

/* ---- command buffer ------------------------------------------------------------------------------------------ */

struct vxd_cmdbuf {
	u32 *w;
	unsigned int n, max;
};

static void cw(struct vxd_cmdbuf *c, u32 v)
{
	if (c->n < c->max)
		c->w[c->n] = v;
	c->n++;
}

/* the picture-level values every segment repeats */
struct vxd_h264_pic {
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	u32 w_mb, h_mb, stride;
	u32 luma, chroma, coloc;
	u32 nslots;			/* DPB chunk pairs: max(max_num_ref_frames, references) */
	u32 slot_luma[V4L2_H264_NUM_DPB_ENTRIES], slot_chroma[V4L2_H264_NUM_DPB_ENTRIES];
	u32 lt_flags;			/* long-term reference slots */
	u8 slot_of_dpb[V4L2_H264_NUM_DPB_ENTRIES];
};

/* where the slice's bits are: data_va 4-byte aligned, data_bits from there to slice_data(), data_size to NAL end */
struct vxd_h264_data {
	u32 va, bits, size;
};

static void vxd_h264_segment(struct vxd_cmdbuf *c, struct apple_vxd *v, const struct vxd_h264_pic *p,
			     const struct apple_vxd_h264_slice *sl, const u8 *list0, unsigned int index,
			     const struct vxd_h264_data *d)
{
	const struct v4l2_ctrl_h264_sps *sps = p->sps;
	const struct v4l2_ctrl_h264_pps *pps = p->pps;
	bool is_p = sl->slice_type == VXD_SLICE_TYPE_P;
	u32 code_type = is_p ? 1 : 0, field_type = 2;
	u32 w_mb = p->w_mb, h_mb = p->h_mb, W = w_mb * 16, H = h_mb * 16;
	u32 first_x = sl->first_mb_in_slice % w_mb, first_y = sl->first_mb_in_slice / w_mb;
	u32 weighted_pred = !!(pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED);
	u32 constrained_intra = !!(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED);
	u32 entropy = !!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE);
	u32 direct_8x8 = !!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE);
	u32 dbf = sl->disable_deblocking_filter_idc;
	u32 alpha = sl->slice_alpha_c0_offset_div2 & 0xf, beta = sl->slice_beta_offset_div2 & 0xf;
	u32 l0 = is_p ? sl->num_ref_idx_l0_active_minus1 : 0;
	u32 qp = 26 + pps->pic_init_qp_minus26 + sl->slice_qp_delta;
	u32 slice_params, sps0, pps0, cur_pic0, slice0, slice1, size_reg, skip, i, k, n;
	bool wtab = is_p && weighted_pred && sl->has_pred_weight_table;

	slice_params = constrained_intra << 23 | (weighted_pred | pps->weighted_bipred_idc << 1) << 17 | dbf << 12 |
		       alpha << 8 | beta << 4 | field_type << 2 | code_type;
	sps0 = ((w_mb - 1) & 0xff) | 1 << 8 /* frame_mbs_only */ | 1 << 9 /* 4:2:0 */ | direct_8x8 << 10 |
	       (sps->level_idc >= 31) << 11 | VXD_H264_P << 12 | 1 << 14;
	pps0 = constrained_intra << 1 | entropy << 2 | pps->weighted_bipred_idc << 8 |
	       (pps->chroma_qp_index_offset & 0x1f) << 16 | (pps->second_chroma_qp_index_offset & 0x1f) << 24;
	cur_pic0 = (w_mb * h_mb - 1) << 16 | (h_mb - 1) << 8 | (sl->nal_ref_idc ? 1 : 0) << 3;
	slice0 = dbf << 28 | alpha << 24 | beta << 20 | field_type << 18 | code_type << 16 |
		 sl->cabac_init_idc << 14 | index;
	slice1 = first_y << 24 | first_x << 16 | (qp & 0x3f) << 10 | l0;
	skip = 4 * (d->bits >> 5);

	/* picture header */
	cw(c, 0x90000000);
	cw(c, slice_params);
	cw(c, v->preload.va);
	cw(c, p->stride | p->stride << 16);
	cw(c, first_y << 24 | first_x << 16 | (h_mb - 1) << 8 | (w_mb - 1));
	cw(c, p->luma);
	cw(c, p->chroma);
	cw(c, 0);
	cw(c, 1);				/* chroma_format_idc, 8-bit */
	/* VLC table and registers */
	cw(c, 0xE0000440);
	cw(c, v->vlc.va);
	cw(c, 0x10000000 | ARRAY_SIZE(vxd_vlc_regs) << 16 | 0x08ec);
	for (i = 0; i < ARRAY_SIZE(vxd_vlc_regs); i++)
		cw(c, vxd_vlc_regs[i]);
	cw(c, 0x10000000 | ARRAY_SIZE(vxd_vlc_regs2) << 16 | 0x09c0);
	for (i = 0; i < ARRAY_SIZE(vxd_vlc_regs2); i++)
		cw(c, vxd_vlc_regs2[i]);
	/* slice data: SR_SETUP (RBDU extraction) + LLDMA */
	cw(c, 0xB0000001);
	cw(c, d->bits & 31);
	cw(c, d->size - skip);
	cw(c, 0xA0000000 | (d->size - skip));
	cw(c, d->va + skip);
	/* front end */
	cw(c, 0x10010000 | 0x080c);
	cw(c, VXD_H264_FE_CTRL);
	cw(c, 0x10050000 | 0x0a00);
	cw(c, sps0);
	cw(c, pps0);
	cw(c, cur_pic0);
	cw(c, slice0);
	cw(c, slice1);
	cw(c, 0x10010000 | 0x0a18);
	cw(c, sl->first_mb_in_slice << 16);
	/* back end (rendec) */
	cw(c, 0x50010810);
	cw(c, VXD_H264_FE_CTRL);
	cw(c, 0x50070ad8);
	cw(c, sps0);
	cw(c, pps0);
	cw(c, cur_pic0);
	cw(c, slice0);
	cw(c, slice1);
	cw(c, p->coloc);
	cw(c, p->lt_flags);
	/* IQ RAM: 8x8 inter / intra Y (16 words each), then six 4x4 lists (4 words each), flat 16 */
	cw(c, 0x50380700);
	for (i = 0; i < 56; i++)
		cw(c, 0x10101010);
	if (is_p) {	/* list0: DPB slot per entry, 0xff unused */
		n = (l0 + 4) >> 2;
		cw(c, 0x50000000 | n << 16 | 0x0b3c);
		for (k = 0; k < n; k++) {
			u32 word = 0;

			for (i = 0; i < 4; i++) {
				u32 e = 4 * k + i;

				word |= (u32)(e <= l0 ? list0[e] : VXD_NO_REF) << (8 * i);
			}
			cw(c, word);
		}
	}
	if (p->nslots) {	/* DPB: (luma, chroma) per slot */
		cw(c, 0x58000000 | (2 * p->nslots) << 16 | 0x1100);
		for (i = 0; i < p->nslots; i++) {
			cw(c, p->slot_luma[i]);
			cw(c, p->slot_chroma[i]);
		}
	}
	if (wtab) {	/* H264_WEIGHTED_FACTORS_A / OFFSET_A (psb_video): 32 weights, 32 offsets */
		cw(c, 0x50000000 | 64 << 16 | 0x1200);
		for (i = 0; i < 32; i++) {
			const struct apple_vxd_h264_weight *wt = &sl->weights[0][i];

			cw(c, i <= l0 ? ((u32)wt->weight[2] & 0x1ff) << 18 | ((u32)wt->weight[1] & 0x1ff) << 9 |
				       ((u32)wt->weight[0] & 0x1ff) : 0);
		}
		for (i = 0; i < 32; i++) {
			const struct apple_vxd_h264_weight *wt = &sl->weights[0][i];

			cw(c, i <= l0 ? (u32)(u8)wt->offset[2] << 16 | (u32)(u8)wt->offset[1] << 8 |
				       (u8)wt->offset[0] : 0);
		}
	}
	size_reg = (H - 1) << 12 | (W - 1);
	cw(c, 0x50051000);
	cw(c, size_reg);
	cw(c, size_reg);
	cw(c, VXD_H264_OPMODE);
	cw(c, p->luma);
	cw(c, p->chroma);
	cw(c, 0x50011018);
	cw(c, v->intra.va);
	cw(c, 0x50011024);	/* weight denominators */
	cw(c, wtab ? (sl->chroma_log2_weight_denom & 7) << 4 | (sl->luma_log2_weight_denom & 7) : 0);
	cw(c, 0x50011040);
	cw(c, p->stride & ~0x3f);
	cw(c, 0x500111b4);
	cw(c, 1);		/* chroma_format_idc */
	cw(c, 0x60000000);
}

/* ---- per picture --------------------------------------------------------------------------------------------- */

static const void *vxd_h264_ctrl(struct vxd_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->hdl, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

/* RefPicList0 of every P slice as hardware DPB slots (Orchard's apple_vxd_h264_ref_lists, P only) */
static const char *vxd_h264_ref_lists(struct vxd_ctx *ctx, const struct vxd_h264_pic *p,
				      const struct v4l2_ctrl_h264_decode_params *dp)
{
	struct v4l2_h264_reference init[V4L2_H264_REF_LIST_LEN], list[V4L2_H264_REF_LIST_LEN];
	struct v4l2_h264_reflist_builder b;
	bool have_p = false;
	unsigned int i, k, len;

	v4l2_h264_init_reflist_builder(&b, dp, p->sps, dp->dpb);
	for (i = 0; i < ctx->nslices; i++) {
		const struct apple_vxd_h264_slice *sl = &ctx->slices[i];

		memset(ctx->list0[i], VXD_NO_REF, sizeof(ctx->list0[i]));
		if (sl->slice_type != VXD_SLICE_TYPE_P)
			continue;
		if (!have_p) {
			v4l2_h264_build_p_ref_list(&b, init);
			have_p = true;
		}
		len = sl->num_ref_idx_l0_active_minus1 + 1;
		for (k = 0; k < V4L2_H264_REF_LIST_LEN; k++) {
			list[k] = init[k];
			if (k >= b.num_valid)
				list[k].index = VXD_NO_REF;
		}
		if (apple_vxd_h264_modify_ref_list(sl, 0, p->sps, dp, list, len))
			return "a reference-list modification names a picture not in the DPB";
		for (k = 0; k < len; k++) {
			u8 idx = list[k].index;

			if (idx >= V4L2_H264_NUM_DPB_ENTRIES)
				continue;
			if (p->slot_of_dpb[idx] == VXD_NO_REF)
				return "a reference picture has no CAPTURE buffer";
			ctx->list0[i][k] = p->slot_of_dpb[idx];
		}
		if (ctx->list0[i][0] == VXD_NO_REF)
			return "P slice without a reference picture";
	}
	return NULL;
}

/*
 * Build one picture: ctx->src / ctx->dst are the m2m buffers, the request's controls are applied. On success the
 * RENDER messages are in ctx->render[0 .. ctx->nslices - 1] and the command segments in the device's command buffer,
 * ready for vxd_job_submit(); on error nothing was handed to the hardware.
 */
int vxd_h264_run(struct vxd_ctx *ctx)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->decoded_fmt.fmt.pix_mp;
	const struct v4l2_ctrl_h264_decode_params *dp;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	struct apple_vxd *v = ctx->v;
	struct vxd_render *r = ctx->render;
	struct vxd_h264_pic p = { };
	struct vxd_vbuf *dst = to_vxd_vbuf(ctx->dst);
	struct vb2_queue *cap_q;
	const char *why = NULL;
	u32 src_va, mbs, bounce_off = 0;
	unsigned int i, nrefs = 0;
	size_t len;
	const u8 *buf;
	int ret;

	sps = vxd_h264_ctrl(ctx, V4L2_CID_STATELESS_H264_SPS);
	pps = vxd_h264_ctrl(ctx, V4L2_CID_STATELESS_H264_PPS);
	dp = vxd_h264_ctrl(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	if (!sps || !pps || !dp)
		return -EINVAL;
	why = vxd_h264_sps_why(sps) ?: vxd_h264_pps_why(pps);
	if (why)
		goto refuse;
	if (dp->flags & (V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC | V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD)) {
		why = "field pictures";
		goto refuse;
	}
	p.sps = sps;
	p.pps = pps;
	p.w_mb = sps->pic_width_in_mbs_minus1 + 1;
	p.h_mb = sps->pic_height_in_map_units_minus1 + 1;
	mbs = p.w_mb * p.h_mb;
	if (p.w_mb * 16 > pix->width || p.h_mb * 16 > pix->height) {
		why = "picture larger than the CAPTURE format";
		goto refuse;
	}
	if (!dst->coloc.cpu || dst->coloc.size < vxd_h264_coloc_size(p.w_mb * 16, p.h_mb * 16)) {
		why = "CAPTURE buffer without a large enough colocated buffer";
		goto refuse;
	}

	len = vb2_get_plane_payload(&ctx->src->vb2_buf, 0);
	buf = vb2_plane_vaddr(&ctx->src->vb2_buf, 0);
	if (!buf) {
		why = "OUTPUT buffer has no kernel mapping";
		goto refuse;
	}
	ret = apple_vxd_h264_find_slices(buf, len, sps, pps, ctx->slices, VXD_MAX_SLICES, &ctx->nslices, &why);
	if (ret)
		goto refuse_ret;
	for (i = 0; i < ctx->nslices; i++) {
		const struct apple_vxd_h264_slice *sl = &ctx->slices[i];

		if (sl->slice_type != VXD_SLICE_TYPE_P && sl->slice_type != VXD_SLICE_TYPE_I) {
			why = "B / SP / SI slices not supported yet (I and P only)";
			goto refuse;
		}
		if (sl->first_mb_in_slice >= mbs) {
			why = "first_mb_in_slice beyond the picture";
			goto refuse;
		}
		if (sl->slice_type == VXD_SLICE_TYPE_P && (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED) && !wp) {
			why = "explicit weighted prediction (module parameter wp=0)";
			goto refuse;
		}
		if (8 + sl->header_bits_raw >= 8 * sl->nal_size) {
			why = "slice without slice data";
			goto refuse;
		}
	}

	/* the CAPTURE surface and the DPB: reference pictures get hardware slots 0.. in dpb[] order */
	p.stride = pix->plane_fmt[0].bytesperline;
	p.luma = dst->va;
	p.chroma = dst->va + p.stride * pix->height;
	p.coloc = dst->coloc.va;
	memset(p.slot_of_dpb, VXD_NO_REF, sizeof(p.slot_of_dpb));
	cap_q = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		const struct v4l2_h264_dpb_entry *e = &dp->dpb[i];
		struct vb2_buffer *ref;
		struct vxd_vbuf *rb;

		if (!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))	/* a reference (the list builder's test) */
			continue;
		ref = vb2_find_buffer(cap_q, e->reference_ts);
		if (!ref) {
			dev_dbg(v->dev, "dpb[%u] ts %llu has no CAPTURE buffer\n", i, e->reference_ts);
			continue;
		}
		rb = to_vxd_vbuf(to_vb2_v4l2_buffer(ref));
		p.slot_luma[nrefs] = rb->va;
		p.slot_chroma[nrefs] = rb->va + p.stride * pix->height;
		if (e->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
			p.lt_flags |= BIT(nrefs);
		p.slot_of_dpb[i] = nrefs++;
	}
	p.nslots = max_t(u32, sps->max_num_ref_frames, nrefs);
	for (i = nrefs; i < p.nslots; i++)
		p.slot_luma[i] = p.slot_chroma[i] = VXD_UNUSED_VA;
	why = vxd_h264_ref_lists(ctx, &p, dp);
	if (why)
		goto refuse;

	ret = vxd_prepare_job(v);
	if (ret)
		return ret;
	memset(v->intra.cpu, 0, v->intra.size);
	memset(v->preload.cpu, 0, v->preload.size);
	if (clear_coloc)
		memset(dst->coloc.cpu, 0, dst->coloc.size);

	src_va = to_vxd_vbuf(ctx->src)->va;
	for (i = 0; i < ctx->nslices; i++) {
		const struct apple_vxd_h264_slice *sl = &ctx->slices[i];
		struct vxd_cmdbuf c = {
			.w = v->cmd.cpu + i * VXD_SEG_SIZE,
			.max = VXD_SEG_SIZE / 4,
		};
		struct vxd_h264_data d;
		u32 bits = 8 + sl->header_bits_raw, mis = (src_va + sl->nal_offset) & 3;

		if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)	/* cabac_alignment_one_bit */
			bits = ALIGN(bits, 8);
		if (slice_copy == 2 || (slice_copy == 1 && mis)) {
			if (!ctx->bounce.cpu) {	/* first use: sized for the largest access unit */
				ret = vxd_buf_new(v, &ctx->bounce, ctx->coded_fmt.fmt.pix_mp.plane_fmt[0].sizeimage +
						  64 * VXD_MAX_SLICES);
				if (ret) {
					why = "no memory for the slice copy buffer";
					goto refuse_ret;
				}
			}
			if (bounce_off + sl->nal_size > ctx->bounce.size) {
				why = "slice copy buffer too small";
				goto refuse;
			}
			memcpy(ctx->bounce.cpu + bounce_off, buf + sl->nal_offset, sl->nal_size);
			d.va = ctx->bounce.va + bounce_off;
			d.bits = bits;
			d.size = sl->nal_size;
			bounce_off = ALIGN(bounce_off + sl->nal_size, 64);
		} else {
			d.va = src_va + sl->nal_offset - mis;
			d.bits = bits + 8 * mis;
			d.size = sl->nal_size + mis;
		}
		vxd_h264_segment(&c, v, &p, sl, ctx->list0[i], i, &d);
		if (c.n > c.max) {
			why = "command segment overflow";
			goto refuse;
		}
		r[i].ncmd = c.n;
		r[i].cmd_va = v->cmd.va + i * VXD_SEG_SIZE;
		if (ctx->nslices == 1)
			r[i].flags = VXD_RENDER_HOST_INT | VXD_RENDER_LAST | VXD_RENDER_FIRST;
		else if (i == ctx->nslices - 1)
			r[i].flags = VXD_RENDER_HOST_INT | VXD_RENDER_LAST;
		else
			r[i].flags = VXD_RENDER_NO_RESPONSE | (i ? 0 : VXD_RENDER_FIRST);
	}
	wmb();	/* command segments and slice copies in memory before the RENDER messages */

	dev_dbg(v->dev,
		"picture %u: %ux%u %u slice(s), first %c qp %d header %u bits, NAL +%u (%u bytes), %u refs (%u slots), dst Y %#x UV %#x coloc %#x, %u words\n",
		ctx->frames, p.w_mb * 16, p.h_mb * 16, ctx->nslices, ctx->slices[0].slice_type ? 'I' : 'P',
		26 + pps->pic_init_qp_minus26 + ctx->slices[0].slice_qp_delta, 8 + ctx->slices[0].header_bits_raw,
		ctx->slices[0].nal_offset, ctx->slices[0].nal_size, nrefs, p.nslots, p.luma, p.chroma, p.coloc,
		r[0].ncmd);
	ctx->opmode = VXD_H264_OPMODE;
	return 0;

refuse:
	ret = -EINVAL;
refuse_ret:
	dev_warn_ratelimited(v->dev, "picture %u refused (%d): %s\n", ctx->frames, ret, why ?: "?");
	return ret;
}

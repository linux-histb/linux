// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH H.264 stateless decoder (Baseline, Main, High).
 *
 * Hardware message serialization for H.264 / AVC decode:
 *   hal_h264_write_slice_msg_ref_pic_frame/field, hal_h264_make_apc_2_idx_list0.
 */

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

/* Picture word 0 bitfields (hal_h264_write_pic_msg) */
#define GK_H264_PIC_WIDTH		GENMASK(13, 0)
#define GK_H264_PIC_STRUCTURE		GENMASK(15, 14)
#define GK_H264_PIC_HEIGHT		GENMASK(24, 16)
#define GK_H264_PIC_420			BIT(25)
#define GK_H264_PIC_CONSTRAINED_INTRA	BIT(26)
#define GK_H264_PIC_ENTROPY_CODING	BIT(27)
#define GK_H264_PIC_TRANSFORM_8X8	BIT(28)
#define GK_H264_PIC_REFERENCE		BIT(31)

/* Slice word 6 bitfields */
#define GK_H264_SLICE_FIRST_MB		GENMASK(19, 0)
#define GK_H264_SLICE_CABAC_INIT	GENMASK(25, 24)
#define GK_H264_SLICE_QP		GENMASK(31, 26)

/* Slice word 7 bitfields */
#define GK_H264_SLICE_HW_TYPE		GENMASK(1, 0)
#define GK_H264_SLICE_TYPE_I		0U
#define GK_H264_SLICE_TYPE_P		1U
#define GK_H264_SLICE_TYPE_B		2U
#define GK_H264_SLICE_LIST0_SIZE	GENMASK(7, 2)
#define GK_H264_SLICE_LIST1_SIZE	GENMASK(13, 8)
#define GK_H264_SLICE_DIRECT_8X8	BIT(14)
#define GK_H264_SLICE_DIRECT_SPATIAL	BIT(15)
#define GK_H264_SLICE_LIST0_ACTIVE	GENMASK(20, 16)
#define GK_H264_SLICE_LIST1_ACTIVE	GENMASK(25, 21)

/* Slice word 10 bitfields */
#define GK_H264_SLICE_CHROMA_QP2	GENMASK(4, 0)
#define GK_H264_SLICE_CHROMA_QP1	GENMASK(9, 5)
#define GK_H264_SLICE_WEIGHT		GENMASK(17, 16)

/* Slice word 11 bitfields */
#define GK_H264_SLICE_DEBLOCK		GENMASK(1, 0)
#define GK_H264_SLICE_BETA		GENMASK(11, 8)
#define GK_H264_SLICE_ALPHA		GENMASK(19, 16)

/* Reference flags nibble in slice words 12..19 */
#define GK_H264_REF_MBAFF		BIT(0)
#define GK_H264_REF_PAIR		BIT(1)
#define GK_H264_REF_TOP			BIT(2)
#define GK_H264_REF_LONG_TERM		BIT(3)

void gk_vdec_h264_reset_apc(struct gk_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (ctx->apc[i]) {
			ctx->apc[i]->apc_slot = GK_VDEC_APC_INVALID;
			ctx->apc[i] = NULL;
		}
	}
}

void gk_vdec_h264_reset_state(struct gk_vdec_ctx *ctx)
{
	ctx->h264_controls_valid = false;
	ctx->h264_partial = false;
	ctx->h264_partial_dst = NULL;
	ctx->h264_partial_ts = 0;
	ctx->h264_partial_repair.valid = false;
	ctx->h264_slices = 0;
	ctx->h264_stream_bytes = 0;
	ctx->h264_total_mbs = 0;
	ctx->h264_last_first_mb = 0;
	ctx->h264_cur_frame = NULL;
	ctx->h264_pending_dst = NULL;
	ctx->h264_pending_field = false;
	ctx->h264_pending_bottom = false;
	ctx->h264_pending_ts = 0;
}

static bool gk_h264_self_field(struct gk_vdec_ctx *ctx,
			       struct vb2_v4l2_buffer *dst,
			       const struct gk_vdec_frame_buf *cur,
			       bool field_pic, bool bottom_field,
			       const struct v4l2_h264_dpb_entry *entry)
{
	return field_pic &&
	       ctx->h264_pending_field &&
	       ctx->h264_pending_dst == dst &&
	       bottom_field != ctx->h264_pending_bottom &&
	       cur->recon_valid &&
	       entry->reference_ts == ctx->h264_pending_ts;
}

static int gk_h264_plan_apc(struct gk_vdec_ctx *ctx,
			    struct vb2_v4l2_buffer *dst,
			    struct gk_vdec_frame_buf *cur,
			    bool field_pic, bool bottom_field,
			    const struct v4l2_ctrl_h264_decode_params *decode,
			    struct gk_vdec_frame_buf *planned_apc[GK_VDEC_H264_DPB_SIZE],
			    s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE])
{
	struct gk_vdec_frame_buf *active[GK_VDEC_H264_DPB_SIZE] = {};
	unsigned int i, j, slot;

	memset(planned_apc, 0, sizeof(*planned_apc) * GK_VDEC_H264_DPB_SIZE);
	memset(dpb_to_apc, GK_VDEC_APC_INVALID, GK_VDEC_H264_DPB_SIZE);

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (!(decode->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;

		if (gk_h264_self_field(ctx, dst, cur, field_pic, bottom_field,
				       &decode->dpb[i])) {
			active[i] = cur;
		} else {
			active[i] = gk_vdec_find_ref_by_ts(ctx,
						decode->dpb[i].reference_ts);
			if (active[i] == cur)
				return -EINVAL;
		}

		if (!active[i] || !active[i]->recon_valid)
			return -EINVAL;

		for (j = 0; j < i; j++)
			if (active[j] == active[i])
				return -EINVAL;

		if (active[i]->apc_slot >= 0 &&
		    active[i]->apc_slot < GK_VDEC_H264_DPB_SIZE &&
		    ctx->apc[active[i]->apc_slot] == active[i]) {
			planned_apc[active[i]->apc_slot] = active[i];
			dpb_to_apc[i] = active[i]->apc_slot;
		}
	}

	/* Assign newly active DPB entries to free APC slots without mutating ctx->apc */
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (!active[i] || dpb_to_apc[i] >= 0)
			continue;
		for (slot = 0; slot < GK_VDEC_H264_DPB_SIZE; slot++) {
			if (!planned_apc[slot]) {
				planned_apc[slot] = active[i];
				dpb_to_apc[i] = (s8)slot;
				break;
			}
		}
		if (dpb_to_apc[i] < 0)
			return -ENOSPC;
	}

	return 0;
}

static void gk_h264_commit_apc(
	struct gk_vdec_ctx *ctx,
	struct gk_vdec_frame_buf *const planned_apc[GK_VDEC_H264_DPB_SIZE])
{
	unsigned int slot;

	for (slot = 0; slot < GK_VDEC_H264_DPB_SIZE; slot++) {
		if (ctx->apc[slot] && ctx->apc[slot] != planned_apc[slot]) {
			ctx->apc[slot]->apc_slot = GK_VDEC_APC_INVALID;
			ctx->apc[slot] = NULL;
		}
	}

	for (slot = 0; slot < GK_VDEC_H264_DPB_SIZE; slot++) {
		ctx->apc[slot] = planned_apc[slot];
		if (planned_apc[slot])
			planned_apc[slot]->apc_slot = (s8)slot;
	}
}

static int gk_h264_map_apc_readonly(struct gk_vdec_ctx *ctx,
				    struct vb2_v4l2_buffer *dst,
				    struct gk_vdec_frame_buf *cur,
				    bool field_pic, bool bottom_field,
				    const struct v4l2_ctrl_h264_decode_params *decode,
				    s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE])
{
	struct gk_vdec_frame_buf *active[GK_VDEC_H264_DPB_SIZE] = {};
	unsigned int i, j;

	memset(dpb_to_apc, GK_VDEC_APC_INVALID, GK_VDEC_H264_DPB_SIZE);

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (!(decode->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;

		if (gk_h264_self_field(ctx, dst, cur, field_pic, bottom_field,
				       &decode->dpb[i])) {
			active[i] = cur;
		} else {
			active[i] = gk_vdec_find_ref_by_ts(ctx,
						decode->dpb[i].reference_ts);
			if (active[i] == cur)
				return -EINVAL;
		}

		if (!active[i] || !active[i]->recon_valid)
			return -EINVAL;

		for (j = 0; j < i; j++)
			if (active[j] == active[i])
				return -EINVAL;

		if (active[i]->apc_slot < 0 ||
		    active[i]->apc_slot >= GK_VDEC_H264_DPB_SIZE ||
		    ctx->apc[active[i]->apc_slot] != active[i])
			return -EINVAL;

		dpb_to_apc[i] = active[i]->apc_slot;
	}

	return 0;
}

static void gk_h264_write_qmatrix(__le32 *pic,
				  const struct v4l2_ctrl_h264_scaling_matrix *sc,
				  bool custom)
{
	unsigned int list, w, dst = 64;

	if (!custom) {
		for (; dst < 64 + 56; dst++)
			pic[dst] = cpu_to_le32(0x10101010U);
		return;
	}

	for (list = 0; list < 6; list++) {
		const u8 *m = sc->scaling_list_4x4[list];

		for (w = 0; w < 16; w += 4)
			pic[dst++] = cpu_to_le32(m[w] |
						 ((u32)m[w + 2] << 8) |
						 ((u32)m[w + 1] << 16) |
						 ((u32)m[w + 3] << 24));
	}

	/* 4:2:0 uses Intra Y (0) and Inter Y (1) 8x8 scaling lists */
	for (list = 0; list < 2; list++) {
		const u8 *m = sc->scaling_list_8x8[list];

		for (w = 0; w < 64; w += 8) {
			pic[dst++] = cpu_to_le32(m[w] |
						 ((u32)m[w + 2] << 8) |
						 ((u32)m[w + 4] << 16) |
						 ((u32)m[w + 6] << 24));
			pic[dst++] = cpu_to_le32(m[w + 1] |
						 ((u32)m[w + 3] << 8) |
						 ((u32)m[w + 5] << 16) |
						 ((u32)m[w + 7] << 24));
		}
	}
}

static u32 gk_h264_ref_flags(const struct v4l2_h264_dpb_entry *entry,
			     const struct v4l2_h264_reference *ref,
			     bool field_pic, bool sps_mbaff)
{
	u32 flags = 0;

	if (entry->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
		flags |= GK_H264_REF_LONG_TERM;
	if (field_pic) {
		if (entry->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD)
			flags |= GK_H264_REF_PAIR;
		else if (sps_mbaff)
			flags |= GK_H264_REF_MBAFF;
		if (ref->fields == V4L2_H264_TOP_FIELD_REF)
			flags |= GK_H264_REF_TOP;
	} else if (entry->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD) {
		flags |= GK_H264_REF_PAIR;
		if (entry->fields != V4L2_H264_FRAME_REF)
			flags |= GK_H264_REF_MBAFF;
	} else if (sps_mbaff) {
		flags |= GK_H264_REF_MBAFF;
	}
	return flags;
}

static u32 gk_h264_weight_word(s16 weight, s16 offset, u16 denom)
{
	return (((u32)weight & 0x1ffU) << 3) |
	       (((u32)offset & 0xffU) << 12) |
	       (denom & 0x7U);
}

static u32 gk_h264_chroma_v_word(s16 weight, s16 offset)
{
	return ((u32)weight & 0x1ffU) |
	       (((u32)offset & 0xffU) << 9);
}

static void gk_h264_write_weights(__le32 *slice_msg,
				  const struct v4l2_ctrl_h264_pred_weights *pw,
				  unsigned int list, unsigned int refs)
{
	const struct v4l2_h264_weight_factors *f = &pw->weight_factors[list];
	unsigned int luma_base = list ? 96 : 64;
	unsigned int cu_base = list ? 160 : 128;
	unsigned int cv_base = list ? 224 : 192;
	unsigned int i;

	for (i = 0; i < refs; i++) {
		slice_msg[luma_base + i] = cpu_to_le32(gk_h264_weight_word(
			f->luma_weight[i], f->luma_offset[i],
			pw->luma_log2_weight_denom));
		slice_msg[cu_base + i] = cpu_to_le32(gk_h264_weight_word(
			f->chroma_weight[i][0], f->chroma_offset[i][0],
			pw->chroma_log2_weight_denom));
		slice_msg[cv_base + i] = cpu_to_le32(gk_h264_chroma_v_word(
			f->chroma_weight[i][1], f->chroma_offset[i][1]));
	}
}

static void gk_h264_set_slice_mb_coords(__le32 *slice_msg, u32 width_mbs,
					bool mbaff, u32 first_mb, u32 last_mb)
{
	u32 q1 = first_mb / width_mbs;
	u32 r1 = first_mb % width_mbs;
	u32 q2 = last_mb / width_mbs;
	u32 r2 = last_mb % width_mbs;

	slice_msg[44] = cpu_to_le32(last_mb);
	slice_msg[61] = cpu_to_le32((r1 & 0xffffU) | ((q1 << mbaff) << 16));
	slice_msg[62] = cpu_to_le32((r2 & 0xffffU) |
				    (((q2 << mbaff) + mbaff) << 16));
}

/* Strip optional Annex-B start code prefix if START_CODE_ANNEX_B is active */
static int gk_h264_strip_start_code(struct gk_vdec_ctx *ctx, const u8 *data,
				    size_t len, size_t *offset_out,
				    size_t *len_out)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_handler,
					V4L2_CID_STATELESS_H264_START_CODE);
	bool annex_b = ctrl &&
		       v4l2_ctrl_g_ctrl(ctrl) == V4L2_STATELESS_H264_START_CODE_ANNEX_B;

	if (!annex_b) {
		*offset_out = 0;
		*len_out = len;
		return 0;
	}

	if (len >= 4 && !data[0] && !data[1] && !data[2] && data[3] == 1) {
		*offset_out = 4;
		*len_out = len - 4;
		return 0;
	}
	if (len >= 3 && !data[0] && !data[1] && data[2] == 1) {
		*offset_out = 3;
		*len_out = len - 3;
		return 0;
	}

	*offset_out = 0;
	*len_out = len;
	return 0;
}

static int gk_h264_append_slice_rbsp(struct gk_vdec_ctx *ctx,
				     struct vb2_v4l2_buffer *src,
				     size_t nal_off, size_t nal_len,
				     bool cabac, dma_addr_t *slice_dma,
				     size_t *rbsp_len_out, u32 *tail_bits_out)
{
	const u8 *src_cpu;
	size_t off, required, rbsp_len, tail_bytes;
	u8 *dst_cpu;
	u32 tail_bits;
	int ret;

	off = ALIGN(ctx->h264_stream_bytes, 16);
	if (check_add_overflow(off, nal_len, &required) ||
	    check_add_overflow(required, GK_VDEC_STREAM_GUARD, &required) ||
	    required > GK_VDEC_MAX_BITSTREAM)
		return -E2BIG;

	ret = gk_vdec_ensure_bitstream(ctx, required, ctx->h264_stream_bytes);
	if (ret)
		return ret;

	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!src_cpu)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset + nal_off;

	dst_cpu = ctx->bitstream.cpu;
	if (off > ctx->h264_stream_bytes)
		memset(dst_cpu + ctx->h264_stream_bytes, 0,
		       off - ctx->h264_stream_bytes);

	if (nal_len >= 4U && (src_cpu[0] & 0x1fU) == 20U &&
	    !(src_cpu[1] & 0x80U)) {
		/*
		 * ITU-T H.264 7.3.1: NAL unit type 20 (MVC coded slice
		 * extension) carries a 4-byte NAL + MVC extension header
		 * before emulation-prevention byte removal.
		 */
		memcpy(dst_cpu + off, src_cpu, 4U);
		rbsp_len = 4U + gk_vdec_ebsp_to_rbsp(dst_cpu + off + 4U,
						     src_cpu + 4U,
						     nal_len - 4U);
	} else {
		rbsp_len = gk_vdec_ebsp_to_rbsp(dst_cpu + off, src_cpu, nal_len);
	}
	/* Keep speculative VDH reads inside zeroed padding */
	memset(dst_cpu + off + rbsp_len, 0,
	       min_t(size_t, GK_VDEC_STREAM_GUARD, ctx->bitstream.size - off - rbsp_len));

	tail_bytes = rbsp_len;
	while (tail_bytes && !dst_cpu[off + tail_bytes - 1])
		tail_bytes--;
	if (!tail_bytes)
		return -EINVAL;

	tail_bits = (rbsp_len - tail_bytes) * 8U +
		    __ffs(dst_cpu[off + tail_bytes - 1]) + 1U;
	if (cabac)
		tail_bits--;

	*slice_dma = ctx->bitstream.dma + off;
	*rbsp_len_out = rbsp_len;
	*tail_bits_out = tail_bits;
	ctx->h264_stream_bytes = off + rbsp_len;
	return 0;
}

/* The cached picture message contains absolute reconstruction and PMV addresses. */
static bool gk_h264_partial_valid(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_frame_buf *frame)
{
	unsigned int i;

	lockdep_assert_held(&ctx->cap_buf_lock);
	if (!frame->pmv.cpu || !gk_vdec_frame_dma(frame))
		return false;
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		struct gk_vdec_frame_buf *ref = ctx->apc[i];

		if (!ctx->h264_apc_gen[i])
			continue;
		if (!gk_vdec_ref_valid(ref) || ref->decode_gen != ctx->h264_apc_gen[i])
			return false;
	}
	return true;
}

static int gk_h264_submit_partial(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_frame_buf *frame)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	void *down = ctx->down_msg.cpu;
	struct gk_vdec_hw_result res;
	unsigned int i;
	int ret;

	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, ctx->h264_slices);
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (ctx->apc[i] && ctx->apc[i] != frame &&
		    !ctx->apc[i]->direct_capture && ctx->apc[i]->recon_valid)
			gk_vdec_dma_sync_for_device(vdec, &ctx->apc[i]->recon);
	}

	ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma, ctx->h264_inner_ram,
				&res);
	if (ret) {
		ctx->h264_partial_repair.valid = false;
		return ret;
	}

	frame->recon_valid = true;
	ctx->job_repair = ctx->h264_partial_repair;
	ctx->h264_partial_repair.valid = false;
	if (ctx->job_repair.valid) {
		struct gk_vdec_frame_buf *ref = ctx->job_repair.ref;
		bool ref_ok = false;

		if (ctx->job_repair.cur == frame && ref && ref != frame &&
		    ref->recon_valid) {
			for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
				if (ctx->apc[i] == ref) {
					ref_ok = true;
					break;
				}
			}
		}
		if (!ref_ok)
			ctx->job_repair.valid = false;
	}
	ret = gk_vdec_mdma_repair(ctx, &res);
	ctx->job_repair.valid = false;
	if (ret)
		return ret;

	gk_vdec_h264_check_report(ctx, &res);
	frame->ref_ts = ctx->h264_partial_ts;
	return 0;
}

static int gk_h264_flush_partial_field(struct gk_vdec_ctx *ctx,
				       struct vb2_v4l2_buffer *dst,
				       struct gk_vdec_frame_buf *frame)
{
	int ret = gk_h264_submit_partial(ctx, frame);

	if (ret)
		return ret;
	ctx->h264_pending_field = true;
	ctx->h264_pending_bottom = !!(ctx->h264_decode.flags &
				      V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD);
	ctx->h264_pending_dst = dst;
	ctx->h264_pending_ts = ctx->h264_partial_ts;
	ctx->h264_partial = false;
	ctx->h264_partial_dst = NULL;
	ctx->h264_partial_ts = 0;
	ctx->h264_slices = 0;
	ctx->h264_stream_bytes = 0;
	return 0;
}

/* A timestamp boundary or FLUSH can be the only end marker for a picture. */
int gk_vdec_h264_finish_held(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *dst)
{
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	int ret;

	if (!gk_h264_partial_valid(ctx, frame))
		return -EINVAL;

	dst->flags &= ~V4L2_BUF_FLAG_ERROR;
	ret = gk_h264_submit_partial(ctx, frame);
	if (ret)
		return ret;
	if ((ctx->h264_decode.flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC) &&
	    !ctx->h264_pending_field)
		return -EINVAL;
	return gk_vdec_present_frame(ctx, frame, dst);
}

static void gk_h264_write_pic_msg(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_frame_buf *frame,
				  const struct v4l2_ctrl_h264_decode_params *decode,
				  const struct v4l2_ctrl_h264_sps *sps,
				  const struct v4l2_ctrl_h264_pps *pps,
				  const struct v4l2_ctrl_h264_scaling_matrix *scaling,
				  const s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE],
				  dma_addr_t recon_dma, dma_addr_t cur_pmv,
				  u32 width_mbs, u32 pic_h_mbs,
				  u32 width, u32 height,
				  bool field_pic, bool bottom_field,
				  bool mbaff, bool cabac, bool is_ref,
				  bool hfbc_en, bool linear_en, bool inner_ram)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	void *down = ctx->down_msg.cpu;
	__le32 *pic = down + GK_VDEC_DOWN_PIC_OFF;
	dma_addr_t ext_dma = vdec->ext_mem.dma;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t fallback_dma = recon_dma;
	u32 pitch = frame->pitch;
	u32 padded_h = ALIGN(height, 64U);
	u32 y_bytes = frame->y_bytes;
	u32 field_gap = pitch * (padded_h - height) + frame->head_y_size;
	u32 frame_end_w = lower_32_bits(recon_dma + y_bytes * 3U / 2U) >> 4;
	u32 pub_cfg1, pic_struct = 0, pic0;
	unsigned int i;

	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 16U);

	/* Public DOWN message */
	gk_vdec_down_put(down, 0x08,
			 0x41000000U | (width_mbs * pic_h_mbs - 1U));

	pub_cfg1 = 0x00030000U;
	if (!field_pic || !bottom_field)
		pub_cfg1 |= BIT(14);
	if (is_ref && cur_pmv)
		pub_cfg1 |= BIT(15);
	if (linear_en)
		pub_cfg1 |= BIT(29);
	if (hfbc_en)
		pub_cfg1 |= BIT(30);
	gk_vdec_down_put(down, 0x0c, pub_cfg1);

	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18,
			 lower_32_bits(round_down(ctx->bitstream.dma, 16)) >> 4);

	gk_vdec_down_put(down, 0x20, gk_vdec_uv_order(ctx, linear_en, hfbc_en));
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon_dma) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x34, frame->head_y_size);
	gk_vdec_down_put(down, 0x50, frame_end_w);
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_PMV_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x64,
			 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_CABAC_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c,
			 (width_mbs - 1U) | ((pic_h_mbs - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* Core table (GK_VDEC_DOWN_CORE_OFF) */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);

	/* 16 DPB reference triplets + GK_PIC[10..25] */
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (ctx->apc[i] && ctx->apc[i]->recon_valid) {
			fallback_dma = gk_vdec_frame_dma(ctx->apc[i]);
			break;
		}
	}

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		struct gk_vdec_frame_buf *ref = ctx->apc[i];
		dma_addr_t rdma = fallback_dma;
		u32 rend_w;

		if (ref && ref->recon_valid)
			rdma = gk_vdec_frame_dma(ref);
		rend_w = lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4;

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 rend_w);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma) >> 4);
		pic[10 + i] = cpu_to_le32(lower_32_bits(rdma) >> 4);
	}

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 width | (height << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614, frame_end_w);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon_dma) >> 4);

	/* Picture message (GK_VDEC_DOWN_PIC_OFF) */
	if (field_pic)
		pic_struct = bottom_field ? 2U : 1U;
	else if (mbaff)
		pic_struct = 3U;

	pic0 = FIELD_PREP(GK_H264_PIC_WIDTH, width_mbs - 1U) |
	       FIELD_PREP(GK_H264_PIC_HEIGHT, pic_h_mbs - 1U) |
	       FIELD_PREP(GK_H264_PIC_STRUCTURE, pic_struct);
	if (sps->chroma_format_idc == 1)
		pic0 |= GK_H264_PIC_420;
	if (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
		pic0 |= GK_H264_PIC_CONSTRAINED_INTRA;
	if (cabac)
		pic0 |= GK_H264_PIC_ENTROPY_CODING;
	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		pic0 |= GK_H264_PIC_TRANSFORM_8X8;
	if (is_ref)
		pic0 |= GK_H264_PIC_REFERENCE;
	pic[0] = cpu_to_le32(pic0);

	if (field_pic)
		pic[2] = cpu_to_le32((u32)(bottom_field ?
			decode->bottom_field_order_cnt :
			decode->top_field_order_cnt));
	else
		pic[2] = cpu_to_le32((u32)min(decode->top_field_order_cnt,
					      decode->bottom_field_order_cnt));
	if (mbaff) {
		pic[3] = cpu_to_le32((u32)decode->top_field_order_cnt);
		pic[4] = cpu_to_le32((u32)decode->bottom_field_order_cnt);
	}

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		s8 slot = dpb_to_apc[i];

		if (slot < 0)
			continue;
		pic[27 + slot * 2] =
			cpu_to_le32((u32)decode->dpb[i].top_field_order_cnt);
		pic[28 + slot * 2] =
			cpu_to_le32((u32)decode->dpb[i].bottom_field_order_cnt);
	}

	gk_h264_write_qmatrix(pic, scaling,
			      !!(pps->flags &
				 V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT));
}

static int gk_h264_write_slice_msg(struct gk_vdec_ctx *ctx,
				   const struct v4l2_ctrl_h264_decode_params *decode,
				   const struct v4l2_ctrl_h264_sps *sps,
				   const struct v4l2_ctrl_h264_pps *pps,
				   const struct v4l2_ctrl_h264_slice_params *slice,
				   const struct v4l2_ctrl_h264_pred_weights *pred_weights,
				   const s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE],
				   dma_addr_t slice_rbsp_dma, s64 header_bits,
				   u64 valid_bits, u32 width_mbs, u32 last_mb,
				   u32 qp, u32 refs_l0, u32 refs_l1,
				   unsigned int slice_idx,
				   bool pframe, bool bframe, bool field_pic,
				   bool sps_mbaff, bool mbaff)
{
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	__le32 *slice_msg = down + GK_VDEC_DOWN_SLICE_OFF +
			    slice_idx * GK_VDEC_SLICE_SLOT_SIZE;
	dma_addr_t slice_msg_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
				   slice_idx * GK_VDEC_SLICE_SLOT_SIZE;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	dma_addr_t bytes_pos = slice_rbsp_dma + (u32)(header_bits >> 3);
	u32 val;
	unsigned int i;

	/* Build slice message slot (refresh stream base in case bitstream reallocated) */
	memset(slice_msg, 0, GK_VDEC_SLICE_SLOT_SIZE);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);

	slice_msg[0] = cpu_to_le32(
		lower_32_bits(round_down(bytes_pos, 16) - stream_base) >> 4);
	slice_msg[1] = cpu_to_le32(
		((lower_32_bits(bytes_pos) << 3) + (u32)(header_bits & 7)) & 0x7fU);
	slice_msg[2] = cpu_to_le32((u32)valid_bits);

	val = FIELD_PREP(GK_H264_SLICE_FIRST_MB, slice->first_mb_in_slice) |
	      FIELD_PREP(GK_H264_SLICE_CABAC_INIT, slice->cabac_init_idc) |
	      FIELD_PREP(GK_H264_SLICE_QP, qp);
	slice_msg[6] = cpu_to_le32(val);

	val = FIELD_PREP(GK_H264_SLICE_HW_TYPE,
			 bframe ? GK_H264_SLICE_TYPE_B :
			 pframe ? GK_H264_SLICE_TYPE_P :
			 GK_H264_SLICE_TYPE_I);
	if (pframe || bframe) {
		val |= FIELD_PREP(GK_H264_SLICE_LIST0_SIZE, refs_l0) |
		       FIELD_PREP(GK_H264_SLICE_LIST0_ACTIVE,
				  refs_l0 ? refs_l0 - 1U : 0U);
	}
	if (bframe) {
		val |= FIELD_PREP(GK_H264_SLICE_LIST1_SIZE, refs_l1) |
		       FIELD_PREP(GK_H264_SLICE_LIST1_ACTIVE,
				  refs_l1 ? refs_l1 - 1U : 0U);
		if (slice->flags & V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED)
			val |= GK_H264_SLICE_DIRECT_SPATIAL;
	}
	if (sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)
		val |= GK_H264_SLICE_DIRECT_8X8;
	slice_msg[7] = cpu_to_le32(val);

	/* Reference lists L0 and L1 */
	for (i = 0; i < refs_l0; i++) {
		const struct v4l2_h264_reference *ref = &slice->ref_pic_list0[i];
		const struct v4l2_h264_dpb_entry *ent;
		s8 slot;
		u32 rcode, rflags, w;

		if (ref->index >= GK_VDEC_H264_DPB_SIZE)
			return -EINVAL;
		ent = &decode->dpb[ref->index];
		slot = dpb_to_apc[ref->index];
		if (slot < 0 || !ctx->apc[slot])
			return -EINVAL;

		rcode = ((u32)slot << 1) |
			((field_pic && ref->fields == V4L2_H264_BOTTOM_FIELD_REF) ? 1U : 0U);
		w = le32_to_cpu(slice_msg[20 + i / 4]);
		w |= rcode << (5U * (i % 4U));
		slice_msg[20 + i / 4] = cpu_to_le32(w);

		rflags = gk_h264_ref_flags(ent, ref, field_pic, sps_mbaff);
		w = le32_to_cpu(slice_msg[12 + i / 8]);
		w |= rflags << (4U * (i % 8U));
		slice_msg[12 + i / 8] = cpu_to_le32(w);
	}

	for (i = 0; i < refs_l1; i++) {
		const struct v4l2_h264_reference *ref = &slice->ref_pic_list1[i];
		const struct v4l2_h264_dpb_entry *ent;
		s8 slot;
		u32 rcode, rflags, w;

		if (ref->index >= GK_VDEC_H264_DPB_SIZE)
			return -EINVAL;
		ent = &decode->dpb[ref->index];
		slot = dpb_to_apc[ref->index];
		if (slot < 0 || !ctx->apc[slot])
			return -EINVAL;

		rcode = ((u32)slot << 1) |
			((field_pic && ref->fields == V4L2_H264_BOTTOM_FIELD_REF) ? 1U : 0U);
		w = le32_to_cpu(slice_msg[28 + i / 4]);
		w |= rcode << (5U * (i % 4U));
		slice_msg[28 + i / 4] = cpu_to_le32(w);

		rflags = gk_h264_ref_flags(ent, ref, field_pic, sps_mbaff);
		w = le32_to_cpu(slice_msg[16 + i / 8]);
		w |= rflags << (4U * (i % 8U));
		slice_msg[16 + i / 8] = cpu_to_le32(w);
	}

	/* Co-located PMV address for B slices (words 8..9, shifted >> 4) */
	if (bframe && refs_l1 > 0) {
		const struct v4l2_h264_reference *ref = &slice->ref_pic_list1[0];
		const struct v4l2_h264_dpb_entry *ent = &decode->dpb[ref->index];
		s8 slot = dpb_to_apc[ref->index];
		struct gk_vdec_frame_buf *col = ctx->apc[slot];
		dma_addr_t col_pmv = round_down(col->pmv.dma, 16);

		if (field_pic &&
		    (ent->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD) &&
		    ref->fields == V4L2_H264_BOTTOM_FIELD_REF)
			col_pmv += col->pmv.size / 2;
		slice_msg[8] = cpu_to_le32(lower_32_bits(col_pmv) >> 4);
		if (!field_pic &&
		    (ent->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD) &&
		    ent->fields == V4L2_H264_FRAME_REF)
			slice_msg[9] = cpu_to_le32(
				lower_32_bits(round_down(col->pmv.dma, 16) +
					      col->pmv.size / 2) >> 4);
	}

	/* APC -> L0 index reverse map (words 36..43, hal_h264_make_apc_2_idx_list0) */
	if (pframe || bframe) {
		for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
			unsigned int pol;

			for (pol = 0; pol < 2; pol++) {
				u32 map = 0, entry_idx = i * 2 + pol, w;
				unsigned int j;

				for (j = 0; j < refs_l0; j++) {
					const struct v4l2_h264_reference *r =
						&slice->ref_pic_list0[j];

					if (dpb_to_apc[r->index] != (s8)i)
						continue;
					if (field_pic && r->fields !=
					    (pol ? V4L2_H264_BOTTOM_FIELD_REF :
						   V4L2_H264_TOP_FIELD_REF))
						continue;
					map = j;
					break;
				}
				w = le32_to_cpu(slice_msg[36 + entry_idx / 4]);
				w |= (map & 0x1fU) << (5U * (entry_idx % 4U));
				slice_msg[36 + entry_idx / 4] = cpu_to_le32(w);
			}
		}
	}

	/* Chroma QP offsets + weighted pred mode (word 10) */
	val = FIELD_PREP(GK_H264_SLICE_CHROMA_QP1,
			 pps->chroma_qp_index_offset & 0x1f) |
	      FIELD_PREP(GK_H264_SLICE_CHROMA_QP2,
			 pps->second_chroma_qp_index_offset & 0x1f);
	if (pframe && (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED))
		val |= FIELD_PREP(GK_H264_SLICE_WEIGHT, 1U);
	else if (bframe)
		val |= FIELD_PREP(GK_H264_SLICE_WEIGHT, pps->weighted_bipred_idc);
	slice_msg[10] = cpu_to_le32(val);

	/* Deblocking filter control (word 11) */
	val = FIELD_PREP(GK_H264_SLICE_DEBLOCK, slice->disable_deblocking_filter_idc) |
	      FIELD_PREP(GK_H264_SLICE_BETA, slice->slice_beta_offset_div2 & 0xf) |
	      FIELD_PREP(GK_H264_SLICE_ALPHA, slice->slice_alpha_c0_offset_div2 & 0xf);
	slice_msg[11] = cpu_to_le32(val);

	/* Weighted prediction tables (words 64..255) */
	if (pred_weights && V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, slice)) {
		gk_h264_write_weights(slice_msg, pred_weights, 0, refs_l0);
		if (bframe)
			gk_h264_write_weights(slice_msg, pred_weights, 1, refs_l1);
	}

	/* Final MB & slice chaining (words 44, 61, 62, 63) */
	gk_h264_set_slice_mb_coords(slice_msg, width_mbs, mbaff,
				    slice->first_mb_in_slice, last_mb);
	slice_msg[63] = 0;

	if (slice_idx > 0) {
		__le32 *prev = down + GK_VDEC_DOWN_SLICE_OFF +
			       (slice_idx - 1U) * GK_VDEC_SLICE_SLOT_SIZE;
		u32 prev_first = FIELD_GET(GK_H264_SLICE_FIRST_MB,
					   le32_to_cpu(prev[6]));

		gk_h264_set_slice_mb_coords(prev, width_mbs, mbaff,
					    prev_first,
					    slice->first_mb_in_slice - 1U);
		prev[63] = cpu_to_le32(lower_32_bits(slice_msg_dma) >> 4);
	}
	return 0;
}

static enum v4l2_field gk_h264_field_order(const struct gk_vdec_ctx *ctx)
{
	const struct v4l2_ctrl_h264_decode_params *decode = &ctx->h264_decode;

	if (decode->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC)
		return gk_vdec_field_order(ctx->h264_pending_field, !ctx->h264_pending_bottom);

	/* Frame pictures have no TFF flag. Use display order, top first on a tie. */
	return gk_vdec_field_order(!(ctx->h264_sps.flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY),
				   decode->top_field_order_cnt <= decode->bottom_field_order_cnt);
}

int gk_vdec_h264_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw,
		     enum v4l2_field *field)
{
	const struct v4l2_ctrl_h264_decode_params *decode;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_scaling_matrix *scaling;
	const struct v4l2_ctrl_h264_slice_params *slice;
	const struct v4l2_ctrl_h264_pred_weights *pred_weights;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	struct gk_vdec_frame_buf *repair_ref = NULL;
	struct gk_vdec_dev *vdec = ctx->vdec;
	void *down = ctx->down_msg.cpu;
	dma_addr_t slice_rbsp_dma, recon_dma, cur_pmv;
	const u8 *src_cpu;
	size_t payload, nal_off, nal_len, rbsp_len;
	s64 header_bits;
	u64 valid_bits;
	u32 width_mbs, map_h, frame_h_mbs, pic_h_mbs, width, height, last_mb;
	u32 qp, tail_bits, refs_l0 = 0, refs_l1 = 0;
	s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE];
	bool new_frame, last_slice, new_surface;
	bool pframe, bframe, field_pic, bottom_field, sps_mbaff, mbaff;
	bool cabac, is_ref, seq_prog, hfbc_en, linear_en, inner_ram;
	unsigned int i, slice_idx;
	int ret;

	*run_hw = false;

	decode = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	sps = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_SPS);
	pps = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_PPS);
	scaling = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	slice = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_SLICE_PARAMS);
	pred_weights = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_PRED_WEIGHTS);

	/* The SPS persists across pictures. Only a held picture can supply
	 * its first slice's PPS and reference lists to a later slice.
	 */
	if (!sps && ctx->h264_controls_valid)
		sps = &ctx->h264_sps;
	if (!sps || !slice)
		return -EINVAL;
	if (slice->first_mb_in_slice && ctx->h264_partial && ctx->h264_controls_valid &&
	    ctx->h264_partial_dst == dst && dst->is_held &&
	    ctx->h264_partial_ts == src->vb2_buf.timestamp) {
		pps = pps ?: &ctx->h264_pps;
		decode = decode ?: &ctx->h264_decode;
	}
	if (!decode || !pps ||
	    (!slice->first_mb_in_slice &&
	     (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT) && !scaling) ||
	    (V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, slice) && !pred_weights))
		return -EINVAL;

	if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8) {
		dev_err_ratelimited(vdec->dev, "H.264 10-bit not supported by GK6323 VDH\n");
		return -EINVAL;
	}
	if (sps->chroma_format_idc > 1)
		return -EINVAL;

	width_mbs = sps->pic_width_in_mbs_minus1 + 1U;
	map_h = sps->pic_height_in_map_units_minus1 + 1U;
	frame_h_mbs = map_h * ((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ? 1U : 2U);
	width = width_mbs * 16U;
	height = frame_h_mbs * 16U;
	if (width < GK_VDEC_MIN_WIDTH || height < GK_VDEC_MIN_HEIGHT ||
	    width > GK_VDEC_MAX_WIDTH || height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;

	field_pic = !!(decode->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC);
	bottom_field = !!(decode->flags & V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD);
	sps_mbaff = !!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
	if (((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) &&
	     (field_pic || sps_mbaff)) ||
	    (!field_pic && bottom_field))
		return -EINVAL;
	mbaff = !field_pic && sps_mbaff;
	pic_h_mbs = field_pic ? map_h : frame_h_mbs;
	cabac = !!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE);
	is_ref = !!decode->nal_ref_idc;

	/* Derive slice type from slice->slice_type (mod 5) */
	switch (slice->slice_type % 5U) {
	case V4L2_H264_SLICE_TYPE_P:
	case V4L2_H264_SLICE_TYPE_SP:
		pframe = true;
		bframe = false;
		break;
	case V4L2_H264_SLICE_TYPE_B:
		pframe = false;
		bframe = true;
		break;
	default:
		pframe = false;
		bframe = false;
		break;
	}

	if (pframe || bframe)
		refs_l0 = slice->num_ref_idx_l0_active_minus1 + 1U;
	if (bframe)
		refs_l1 = slice->num_ref_idx_l1_active_minus1 + 1U;
	if (refs_l0 > 32 || refs_l1 > 32)
		return -EINVAL;

	qp = (u32)(26 + pps->pic_init_qp_minus26 + slice->slice_qp_delta);
	if (qp > 51)
		return -EINVAL;

	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!src_cpu || payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	payload -= src->vb2_buf.planes[0].data_offset;

	ret = gk_h264_strip_start_code(ctx,
		src_cpu + src->vb2_buf.planes[0].data_offset,
		payload, &nal_off, &nal_len);
	if (ret || !nal_len)
		return -EINVAL;

	if (ctx->h264_partial &&
	    (ctx->h264_partial_dst != dst || !dst->is_held)) {
		ctx->h264_partial = false;
		ctx->h264_partial_dst = NULL;
		ctx->h264_partial_ts = 0;
		ctx->h264_partial_repair.valid = false;
		ctx->h264_slices = 0;
		ctx->h264_stream_bytes = 0;
		ctx->h264_controls_valid = false;
	}
	if (ctx->h264_partial && !gk_h264_partial_valid(ctx, frame))
		return -EINVAL;
	if (ctx->h264_pending_field &&
	    (ctx->h264_pending_dst != dst || !dst->is_held ||
	     !field_pic || bottom_field == ctx->h264_pending_bottom)) {
		if (ctx->h264_partial && ctx->h264_partial_dst == dst)
			return -EINVAL;
		ctx->h264_pending_field = false;
		ctx->h264_pending_dst = NULL;
	}

	/*
	 * Standard V4L2 SLICE_BASED field-coded streams keep HOLD_CAPTURE_BUF
	 * asserted across all slices of the first field, so the first field
	 * terminates when the complementary field starts at MB 0 on the same
	 * held CAPTURE buffer. Submit the cached first field now so the second
	 * field decodes into (and may self-reference) the same surface.
	 */
	if (ctx->h264_partial && !ctx->h264_pending_field &&
	    ctx->h264_controls_valid && field_pic &&
	    (ctx->h264_decode.flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC) &&
	    bottom_field !=
		!!(ctx->h264_decode.flags & V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD) &&
	    slice->first_mb_in_slice == 0) {
		if (sps->pic_width_in_mbs_minus1 !=
			ctx->h264_sps.pic_width_in_mbs_minus1 ||
		    sps->pic_height_in_map_units_minus1 !=
			ctx->h264_sps.pic_height_in_map_units_minus1 ||
		    sps->chroma_format_idc != ctx->h264_sps.chroma_format_idc ||
		    ((sps->flags ^ ctx->h264_sps.flags) &
		     (V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
		      V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD)))
			return -EINVAL;
		ret = gk_h264_flush_partial_field(ctx, dst, frame);
		if (ret)
			return ret;
	}

	new_frame = !ctx->h264_partial;
	last_slice = !(READ_ONCE(src->flags) & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF);
	last_mb = (width_mbs * pic_h_mbs - 1U) / (mbaff ? 2U : 1U);
	if (slice->first_mb_in_slice > last_mb)
		return -EINVAL;

	if (new_frame) {
		if (slice->first_mb_in_slice != 0)
			return -EINVAL;
		ctx->h264_slices = 0;
		ctx->h264_stream_bytes = 0;
		ctx->h264_decode = *decode;
		ctx->h264_sps = *sps;
		ctx->h264_pps = *pps;
		ctx->h264_controls_valid = true;
	} else {
		if (!ctx->h264_controls_valid ||
		    ctx->h264_slices >= GK_VDEC_H264_MAX_SLICES ||
		    slice->first_mb_in_slice <= ctx->h264_last_first_mb ||
		    sps->pic_width_in_mbs_minus1 !=
			ctx->h264_sps.pic_width_in_mbs_minus1 ||
		    sps->pic_height_in_map_units_minus1 !=
			ctx->h264_sps.pic_height_in_map_units_minus1 ||
		    sps->chroma_format_idc != ctx->h264_sps.chroma_format_idc ||
		    ((sps->flags ^ ctx->h264_sps.flags) &
		     (V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
		      V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD)) ||
		    ((decode->flags ^ ctx->h264_decode.flags) &
		     (V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC |
		      V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD)) ||
		    ((pps->flags ^ ctx->h264_pps.flags) &
		     V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE))
			return -EINVAL;
	}

	/* Second field of an interlaced pair reuses the same surface */
	new_surface = new_frame &&
		      !(field_pic && ctx->h264_pending_field &&
			ctx->h264_pending_dst == dst &&
			bottom_field != ctx->h264_pending_bottom);

	{
		struct gk_vdec_frame_buf *planned_apc[GK_VDEC_H264_DPB_SIZE];
		u32 exp_pitch, exp_y_bytes;

		if (new_frame) {
			ret = gk_h264_plan_apc(ctx, dst, frame, field_pic,
					       bottom_field, decode,
					       planned_apc, dpb_to_apc);
			if (ret)
				return ret;
		} else {
			ret = gk_h264_map_apc_readonly(ctx, dst, frame,
						       field_pic, bottom_field,
						       decode, dpb_to_apc);
			if (ret)
				return ret;
			memcpy(planned_apc, ctx->apc, sizeof(planned_apc));
		}

		for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
			struct gk_vdec_frame_buf *ref = planned_apc[i];

			if (!ref || ref == frame || !ref->recon_valid)
				continue;
			if (ref->width != width || ref->height != height ||
			    ref->ten_bit)
				return -EINVAL;
			if (!repair_ref) {
				repair_ref = ref;
			} else if (ref->hfbc != repair_ref->hfbc ||
				   ref->linear != repair_ref->linear) {
				return -EINVAL;
			}
		}

		seq_prog = !!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY);
		hfbc_en = gk_vdec_want_hfbc(ctx, width, height,
					    seq_prog && sps->chroma_format_idc != 0);
		linear_en = gk_vdec_want_linear(ctx, width, height, false,
						seq_prog, hfbc_en);
		if (repair_ref) {
			hfbc_en = repair_ref->hfbc;
			linear_en = repair_ref->linear;
			if (hfbc_en &&
			    !gk_vdec_can_hfbc(ctx, width, height,
					      seq_prog && sps->chroma_format_idc != 0))
				return -EINVAL;
			if (linear_en && (hfbc_en || !seq_prog))
				return -EINVAL;
		}

		if (new_surface) {
			exp_pitch = gk_vdec_vdh_pitch(width);
			exp_y_bytes = exp_pitch *
				(linear_en ? ALIGN(height, 2U) : ALIGN(height, 64U)) +
				(hfbc_en ? gk_vdec_hfbc_head_y_size(width, height) : 0U);
		} else {
			bool buf_ready = new_frame ? frame->recon_valid :
					 (frame->pmv.cpu &&
					  (frame->direct_capture || frame->recon.cpu));

			if (!buf_ready || frame->width != width ||
			    frame->height != height || frame->ten_bit ||
			    frame->monochrome != !sps->chroma_format_idc)
				return -EINVAL;
			if (repair_ref && (repair_ref->hfbc != frame->hfbc ||
					   repair_ref->linear != frame->linear))
				return -EINVAL;
			hfbc_en = frame->hfbc;
			linear_en = frame->linear;
			if (hfbc_en &&
			    !gk_vdec_can_hfbc(ctx, width, height,
					      seq_prog && sps->chroma_format_idc != 0))
				return -EINVAL;
			if (linear_en && (hfbc_en || !seq_prog))
				return -EINVAL;
			exp_pitch = frame->pitch;
			exp_y_bytes = frame->y_bytes;
		}

		for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
			struct gk_vdec_frame_buf *ref = planned_apc[i];

			if (ref && ref != frame && ref->recon_valid &&
			    (ref->pitch != exp_pitch || ref->y_bytes != exp_y_bytes))
				return -EINVAL;
		}

		for (i = 0; i < refs_l0; i++) {
			u8 idx = slice->ref_pic_list0[i].index;
			s8 slot;

			if (idx >= GK_VDEC_H264_DPB_SIZE)
				return -EINVAL;
			slot = dpb_to_apc[idx];
			if (slot < 0 || !planned_apc[slot])
				return -EINVAL;
			gk_vdec_use_ref(ctx, planned_apc[slot]);
		}
		for (i = 0; i < refs_l1; i++) {
			u8 idx = slice->ref_pic_list1[i].index;
			s8 slot;

			if (idx >= GK_VDEC_H264_DPB_SIZE)
				return -EINVAL;
			slot = dpb_to_apc[idx];
			if (slot < 0 || !planned_apc[slot])
				return -EINVAL;
			gk_vdec_use_ref(ctx, planned_apc[slot]);
		}

		ret = gk_h264_append_slice_rbsp(ctx, src, nal_off, nal_len, cabac,
						&slice_rbsp_dma, &rbsp_len,
						&tail_bits);
		if (ret)
			return ret;

		header_bits = slice->header_bit_size;
		if (cabac)
			header_bits = ALIGN(header_bits, 8);
		if (header_bits < 0 || (u64)header_bits >= (u64)rbsp_len * 8ULL)
			return -EINVAL;

		valid_bits = (u64)rbsp_len * 8ULL - (u64)header_bits;
		if (tail_bits >= valid_bits || valid_bits - tail_bits > U32_MAX)
			return -EINVAL;
		valid_bits -= tail_bits;

		/*
		 * Commit APC slots only after every reference, layout, ref-list,
		 * and RBSP check succeeds so a malformed request never evicts
		 * or renumbers live GOP APC slots, while ensuring newly active
		 * references are pinned before surface allocation / CMA reclaim.
		 */
		if (new_frame)
			gk_h264_commit_apc(ctx, planned_apc);

		if (new_surface) {
			ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width,
						       height, linear_en,
						       false, hfbc_en);
			if (ret)
				return ret;
			frame->monochrome = !sps->chroma_format_idc;
			if (field_pic) {
				if (!frame->direct_capture) {
					gk_vdec_dma_sync_for_cpu(vdec, &frame->recon);
					memset(frame->recon.cpu, 0, frame->recon.size);
					gk_vdec_dma_sync_for_device(vdec, &frame->recon);
				}
				memset(frame->pmv.cpu, 0, frame->pmv.size);
			}
		}
	}

	recon_dma = gk_vdec_frame_dma(frame);
	cur_pmv = frame->pmv.dma;
	if (field_pic && bottom_field)
		cur_pmv += frame->pmv.size / 2;
	inner_ram = (width_mbs <= 256U) && !(width_mbs > 119U && mbaff);
	slice_idx = ctx->h264_slices;

	if (new_frame)
		gk_h264_write_pic_msg(ctx, frame, decode, sps, pps, scaling,
				      dpb_to_apc, recon_dma, cur_pmv,
				      width_mbs, pic_h_mbs, width, height,
				      field_pic, bottom_field, mbaff, cabac,
				      is_ref, hfbc_en, linear_en, inner_ram);

	ret = gk_h264_write_slice_msg(ctx, decode, sps, pps, slice,
				      pred_weights, dpb_to_apc, slice_rbsp_dma,
				      header_bits, valid_bits, width_mbs,
				      last_mb, qp, refs_l0, refs_l1, slice_idx,
				      pframe, bframe, field_pic, sps_mbaff,
				      mbaff);
	if (ret)
		return ret;

	ctx->h264_slices = slice_idx + 1U;
	ctx->h264_last_first_mb = slice->first_mb_in_slice;
	ctx->h264_total_mbs = width_mbs * pic_h_mbs;
	ctx->h264_inner_ram = inner_ram;
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = ctx->h264_total_mbs;
	ctx->h264_cur_frame = frame;

	gk_vdec_set_job_repair(ctx, frame, repair_ref, width_mbs, frame_h_mbs,
			       4U, field_pic ? (bottom_field ? 2U : 1U) : 0U);
	ctx->job_repair.h264_mbaff = mbaff;

	*field = gk_h264_field_order(ctx);
	if (!last_slice) {
		if (new_frame) {
			for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
				struct gk_vdec_frame_buf *ref = ctx->apc[i];

				ctx->h264_apc_gen[i] = ref ? ref->decode_gen : 0;
			}
		}
		ctx->h264_partial_repair = ctx->job_repair;
		if (!ctx->h264_pending_field)
			frame->recon_valid = false;
		ctx->h264_partial = true;
		ctx->h264_partial_dst = dst;
		ctx->h264_partial_ts = src->vb2_buf.timestamp;
		return 0;
	}

	/* Final slice of picture: finalize slice count & sync DMA buffers */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, ctx->h264_slices);

	/* Sync current recon & all active APC reference surfaces for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (ctx->apc[i] && ctx->apc[i] != frame &&
		    !ctx->apc[i]->direct_capture && ctx->apc[i]->recon_valid)
			gk_vdec_dma_sync_for_device(vdec, &ctx->apc[i]->recon);
	}

	/* Track pending field pair state */
	if (field_pic) {
		if (!ctx->h264_pending_field) {
			ctx->h264_pending_field = true;
			ctx->h264_pending_bottom = bottom_field;
			ctx->h264_pending_dst = dst;
			ctx->h264_pending_ts = src->vb2_buf.timestamp;
		} else {
			ctx->h264_pending_field = false;
			ctx->h264_pending_dst = NULL;
		}
	} else {
		ctx->h264_pending_field = false;
		ctx->h264_pending_dst = NULL;
	}

	frame->recon_valid = true;
	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->h264_partial = false;
	ctx->h264_partial_dst = NULL;
	ctx->h264_partial_ts = 0;
	ctx->h264_partial_repair.valid = false;
	*run_hw = true;
	return 0;
}

/*
 * MBAFF UP addresses visit both MBs in a pair before the next column.
 * Dropping the low bit for x and emitting both raster rows expands the
 * reported endpoints to whole pairs, including an odd start or even end.
 */
static u32 gk_h264_mbaff_report_ranges(u32 width, u32 first, u32 last,
				      struct gk_vdec_mb_range *parts)
{
	u32 pair_width = 2 * width;
	u32 first_base = rounddown(first, pair_width);
	u32 last_base = rounddown(last, pair_width);
	u32 first_col = (first - first_base) / 2;
	u32 last_col = (last - last_base) / 2;
	u32 count, i, out = 0;

	parts[0].first = first_base + first_col;
	if (first_base == last_base) {
		parts[0].last = first_base + last_col;
		parts[1].first = first_base + width + first_col;
		parts[1].last = first_base + width + last_col;
		count = 2;
	} else {
		parts[0].last = first_base + width - 1;
		parts[1].first = first_base + width + first_col;
		parts[1].last = last_base + last_col;
		parts[2].first = last_base + width;
		parts[2].last = last_base + width + last_col;
		count = 3;
	}

	for (i = 1; i < count; i++) {
		if (parts[out].last + 1 == parts[i].first)
			parts[out].last = parts[i].last;
		else
			parts[++out] = parts[i];
	}

	return out + 1;
}

int gk_vdec_h264_mbaff_repair_ranges(u32 width, u32 height, const __le32 *report,
				    u32 count, struct gk_vdec_mb_range *ranges)
{
	const u32 max_normalized = GK_VDEC_MDMA_MAX_RANGES - 1;
	s32 prev_first = -1, prev_last = -1;
	u32 total, i, used = 0, out = 0;

	/* MDMA coordinates are 11 bits per axis. UP indexes are 20 bits. */
	if (!width || width > BIT(11) || !height || height > BIT(11) ||
	    (height & 1) || width * height > BIT(20) ||
	    count > GK_VDEC_MAX_UP_REPORTS)
		return -EINVAL;

	total = width * height;
	for (i = 0; i < count; i++) {
		struct gk_vdec_mb_range parts[3];
		u32 first = le32_to_cpu(report[4 * i + 1]) & GENMASK(19, 0);
		u32 last = le32_to_cpu(report[4 * i + 2]) & GENMASK(19, 0);
		u32 j, num;

		if (first > last || last >= total)
			continue;

		num = gk_h264_mbaff_report_ranges(width, first, last, parts);
		/* Ref802 substitutes a full-coverage report on expansion overflow. */
		if (num > max_normalized - used)
			return 0;

		for (j = 0; j < num; j++) {
			u32 pos = used++;

			/* Stable ordering matches the normalized factory report. */
			while (pos && ranges[pos - 1].first > parts[j].first) {
				ranges[pos] = ranges[pos - 1];
				pos--;
			}
			ranges[pos] = parts[j];
		}
	}

	/* Preserve full-reference concealment when there is no usable UP data. */
	if (!used) {
		ranges[0] = (struct gk_vdec_mb_range) { 0, total - 1 };
		return 1;
	}

	/* There is at most one repair group per report, plus the tail. */
	for (i = 0; i < used; i++) {
		s32 first = ranges[i].first;
		s32 last = ranges[i].last;
		s32 edge = first < prev_last ? prev_first : prev_last;

		if (first > edge + 1) {
			/* Ref802 includes up to 100 preceding decoded MBs. */
			ranges[out].first = max3(prev_first, edge - 100, 0);
			ranges[out++].last = first - 1;
		}
		prev_first = first;
		prev_last = last;
	}
	if (prev_last < (s32)total - 1)
		ranges[out++] = (struct gk_vdec_mb_range) { prev_last, total - 1 };

	return out;
}

int gk_vdec_h264_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "H.264 UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_mb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_mb > last_end)
			last_end = end_mb;
	}

	if (last_end + 1U < ctx->h264_total_mbs) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "H.264 short decode: end_mb=%u expected=%u reports=%u\n",
				     last_end, ctx->h264_total_mbs - 1U, count);
	}
	return 0;
}

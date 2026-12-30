// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH VP8 stateless video decoder.
 *
 * Hardware message layout and register programming for VP8 decode.
 */

#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_VP8_SEG_ID_SIZE		SZ_32K
#define GK_VP8_PROB_TAB_SIZE		2752U

void gk_vdec_vp8_reset_state(struct gk_vdec_ctx *ctx)
{
	ctx->vp8_have_state = false;
	ctx->vp8_pending_valid = false;
	ctx->vp8_last_frame_type = 0;
	ctx->vp8_last_filter_type = 0;
	ctx->vp8_last_sharpness = 0;
	if (ctx->fh.m2m_ctx &&
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP8_FRAME) {
		struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
		unsigned int i;

		for (i = 0; i < cap_vq->max_num_buffers; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(cap_vq, i);
			struct gk_vdec_frame_buf *cand;

			if (!vb)
				continue;
			cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
			cand->recon_valid = false;
			cand->decode_gen = 0;
		}
	}
	if (ctx->vp8_seg_id.cpu)
		memset(ctx->vp8_seg_id.cpu, 0, ctx->vp8_seg_id.size);
}

void gk_vdec_vp8_free_bufs(struct gk_vdec_ctx *ctx)
{
	gk_vdec_dma_free(ctx->vdec, &ctx->vp8_seg_id);
	gk_vdec_dma_free(ctx->vdec, &ctx->vp8_prob_tab);
}

void gk_vdec_vp8_commit_state(struct gk_vdec_ctx *ctx)
{
	if (!ctx->vp8_pending_valid)
		return;
	ctx->vp8_last_frame_type = ctx->vp8_pending_frame_type;
	ctx->vp8_last_filter_type = ctx->vp8_pending_filter_type;
	ctx->vp8_last_sharpness = ctx->vp8_pending_sharpness;
	ctx->vp8_have_state = true;
	ctx->vp8_pending_valid = false;
}

static inline __le32 gk_vp8_pack4(u8 b0, u8 b1, u8 b2, u8 b3)
{
	return cpu_to_le32((u32)b0 | ((u32)b1 << 8) |
			   ((u32)b2 << 16) | ((u32)b3 << 24));
}

static u32 gk_vp8_quant_deltas(const struct v4l2_vp8_quantization *q)
{
	const s8 deltas[5] = {
		q->y_dc_delta, q->y2_dc_delta, q->y2_ac_delta,
		q->uv_dc_delta, q->uv_ac_delta,
	};
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(deltas); i++) {
		u32 mag = abs((int)deltas[i]) & 0xfU;

		val |= (u32)(deltas[i] < 0) << (i * 5U);
		val |= mag << (i * 5U + 1U);
	}
	return val;
}

/* Matches factory dps_vp8_make_dps_pic 2752-byte probability table layout */
static void gk_vp8_pack_probabilities(u8 *table,
				      const struct v4l2_ctrl_vp8_frame *f)
{
	const struct v4l2_vp8_entropy *e = &f->entropy;
	unsigned int blk, band, ctx_idx;

	memset(table, 0, GK_VP8_PROB_TAB_SIZE);
	table[0] = f->prob_skip_false;
	memcpy(table + 1, f->segment.segment_probs, 3);
	table[4] = f->prob_intra;
	table[5] = f->prob_last;
	table[6] = f->prob_gf;
	memcpy(table + 16, e->y_mode_probs, sizeof(e->y_mode_probs));
	memcpy(table + 20, e->uv_mode_probs, sizeof(e->uv_mode_probs));

	for (blk = 0; blk < ARRAY_SIZE(e->mv_probs); blk++) {
		u8 *first = table + 704 + blk * 32;
		u8 *second = first + 16;

		first[0] = e->mv_probs[blk][1];
		first[1] = e->mv_probs[blk][0];
		memcpy(first + 2, &e->mv_probs[blk][2], 7);
		second[0] = e->mv_probs[blk][1];
		memcpy(second + 1, &e->mv_probs[blk][9], 10);
	}

	for (blk = 0; blk < ARRAY_SIZE(e->coeff_probs); blk++) {
		for (band = 0; band < ARRAY_SIZE(e->coeff_probs[blk]); band++) {
			for (ctx_idx = 0;
			     ctx_idx < ARRAY_SIZE(e->coeff_probs[blk][band]);
			     ctx_idx++) {
				u8 *row = table + 768 +
					  ((blk * 8 + band) * 3 + ctx_idx) * 16;

				memcpy(row, e->coeff_probs[blk][band][ctx_idx],
				       V4L2_VP8_COEFF_PROB_CNT);
			}
		}
	}
}

static int gk_vp8_ensure_chan_bufs(struct gk_vdec_ctx *ctx)
{
	int ret;

	if (!ctx->vp8_seg_id.cpu) {
		ret = gk_vdec_dma_alloc(ctx->vdec, &ctx->vp8_seg_id,
					GK_VP8_SEG_ID_SIZE, false);
		if (ret)
			return ret;
		memset(ctx->vp8_seg_id.cpu, 0, ctx->vp8_seg_id.size);
	}
	if (!ctx->vp8_prob_tab.cpu) {
		ret = gk_vdec_dma_alloc(ctx->vdec, &ctx->vp8_prob_tab,
					ALIGN(GK_VP8_PROB_TAB_SIZE, 64U), false);
		if (ret)
			return ret;
	}
	return 0;
}

static int gk_vp8_resolve_ref(struct gk_vdec_ctx *ctx, u64 ts,
			      struct gk_vdec_frame_buf **out)
{
	struct gk_vdec_frame_buf *ref;

	*out = NULL;
	ref = gk_vdec_find_ref_by_ts(ctx, ts);
	if (!ref || !ref->recon_valid)
		return -EINVAL;
	*out = ref;
	return 0;
}

struct gk_vp8_pic_cfg {
	struct gk_vdec_frame_buf *frame;
	dma_addr_t stream_base;
	dma_addr_t recon_dma;
	dma_addr_t pmv_dma;
	dma_addr_t last_dma;
	dma_addr_t gold_dma;
	dma_addr_t alt_dma;
	u32 height;
	u32 w_mb;
	u32 h_mb;
	u32 total_mbs;
	u32 frame_type;
	u32 ctrl_bit_off;
	u32 ctrl_bit_len;
	u32 ctrl_byte_off;
	bool linear_en;
	bool inner_ram;
};

static void gk_vp8_write_pub_core_msg(struct gk_vdec_ctx *ctx,
				      const struct gk_vp8_pic_cfg *cfg)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = cfg->frame;
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t scratch_dma = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	dma_addr_t slot_dma[3] = { cfg->last_dma, cfg->gold_dma, cfg->alt_dma };
	u32 pitch = frame->pitch;
	u32 padded_h = ALIGN(cfg->height, 64U);
	u32 y_bytes = frame->y_bytes;
	u32 field_gap = pitch * (padded_h - ALIGN(cfg->height, 2U));
	u32 frame_end_off = y_bytes * 3U / 2U;
	u32 pub_cfg1, uv_order, i;

	/* PUB message */
	gk_vdec_down_put(down, 0x08, (cfg->total_mbs - 1U) & 0xfffffU);

	pub_cfg1 = 12U | 0x0000c000U;
	if (cfg->linear_en)
		pub_cfg1 |= BIT(29);
	gk_vdec_down_put(down, 0x0c, pub_cfg1);

	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(cfg->stream_base) >> 4);

	uv_order = gk_vdec_uv_order(ctx, cfg->linear_en, false);
	gk_vdec_down_put(down, 0x20, uv_order);
	gk_vdec_down_put(down, 0x24, lower_32_bits(cfg->recon_dma) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(cfg->recon_dma + frame_end_off) >> 4);

	/* Base external scratch pointers */
	gk_vdec_down_put(down, 0x54, cfg->inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_PMV_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cfg->pmv_dma) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c,
			 (cfg->w_mb - 1U) | ((cfg->h_mb - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE message table */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, 1U);

	/* Reference slots: 0=last, 1=golden, 2..15=alt (hal_vp8_write_msg) */
	for (i = 0; i < 16; i++) {
		dma_addr_t rdma = slot_dma[i < 3 ? i : 2];

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + frame_end_off) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma) >> 4);
	}

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (cfg->w_mb << 4) | (cfg->h_mb << 20));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(cfg->recon_dma + frame_end_off) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(cfg->recon_dma) >> 4);
}

static void gk_vp8_write_pic_msg(struct gk_vdec_ctx *ctx,
				 const struct v4l2_ctrl_vp8_frame *f,
				 const struct gk_vp8_pic_cfg *cfg)
{
	__le32 *pic = ctx->down_msg.cpu + GK_VDEC_DOWN_PIC_OFF;
	dma_addr_t down_dma = ctx->down_msg.dma;
	u32 val;

	/* PIC message (hal_vp8_write_pic_msg) */
	pic[0] = cpu_to_le32(cfg->frame_type |
			     (ctx->vp8_have_state ?
			      ((u32)ctx->vp8_last_frame_type << 1) : 0U));
	pic[1] = cpu_to_le32((f->flags & V4L2_VP8_FRAME_FLAG_EXPERIMENTAL) ? 1U :
			     f->version == 0 ? 1U : f->version == 3 ? 2U : 0U);
	pic[2] = cpu_to_le32((cfg->w_mb - 1U) | ((cfg->h_mb - 1U) << 16));
	pic[3] = cpu_to_le32(f->prob_skip_false |
			     (!!(f->flags & V4L2_VP8_FRAME_FLAG_MB_NO_SKIP_COEFF) << 8) |
			     ((u32)ilog2(f->num_dct_parts) << 9));

	val = (!!(f->segment.flags & V4L2_VP8_SEGMENT_FLAG_ENABLED)) |
	      (!!(f->segment.flags & V4L2_VP8_SEGMENT_FLAG_UPDATE_MAP) << 1) |
	      (!(f->segment.flags & V4L2_VP8_SEGMENT_FLAG_DELTA_VALUE_MODE) << 2) |
	      (!!(f->lf.flags & V4L2_VP8_LF_ADJ_ENABLE) << 3);
	pic[4] = cpu_to_le32(val);

	val = (!!(f->lf.flags & V4L2_VP8_LF_FILTER_TYPE_SIMPLE)) |
	      ((ctx->vp8_have_state ? (u32)ctx->vp8_last_filter_type : 0U) << 1) |
	      ((u32)(f->lf.level & 0x3fU) << 3) |
	      ((u32)(f->lf.sharpness_level & 0x7U) << 9) |
	      ((ctx->vp8_have_state ? (u32)ctx->vp8_last_sharpness : 0U) << 12);
	pic[5] = cpu_to_le32(val);

	pic[6] = cpu_to_le32(gk_vp8_quant_deltas(&f->quant));
	pic[7] = cpu_to_le32(f->quant.y_ac_qi & 0x7fU);
	pic[8] = cpu_to_le32((u32)f->coder_state.value << 16);
	pic[9] = cpu_to_le32(f->coder_state.range);

	pic[16] = cpu_to_le32(cfg->ctrl_bit_len |
			      ((cfg->ctrl_bit_off & 0x7fU) << 25));
	pic[17] = cpu_to_le32(cfg->ctrl_byte_off >> 4);

	pic[20] = gk_vp8_pack4((u8)f->segment.quant_update[0],
			       (u8)f->segment.quant_update[1],
			       (u8)f->segment.quant_update[2],
			       (u8)f->segment.quant_update[3]);
	pic[21] = gk_vp8_pack4((u8)f->segment.lf_update[0],
			       (u8)f->segment.lf_update[1],
			       (u8)f->segment.lf_update[2],
			       (u8)f->segment.lf_update[3]);
	pic[22] = gk_vp8_pack4((u8)f->lf.ref_frm_delta[0],
			       (u8)f->lf.ref_frm_delta[1],
			       (u8)f->lf.ref_frm_delta[2],
			       (u8)f->lf.ref_frm_delta[3]);
	pic[23] = gk_vp8_pack4((u8)f->lf.mb_mode_delta[0],
			       (u8)f->lf.mb_mode_delta[1],
			       (u8)f->lf.mb_mode_delta[2],
			       (u8)f->lf.mb_mode_delta[3]);
	pic[24] = gk_vp8_pack4(0, 0,
			       !!(f->flags & V4L2_VP8_FRAME_FLAG_SIGN_BIAS_GOLDEN),
			       !!(f->flags & V4L2_VP8_FRAME_FLAG_SIGN_BIAS_ALT));

	pic[25] = cpu_to_le32(lower_32_bits(ctx->vp8_seg_id.dma) >> 4);
	pic[32] = cpu_to_le32(lower_32_bits(cfg->recon_dma) >> 4);
	pic[33] = cpu_to_le32(lower_32_bits(cfg->alt_dma) >> 4);
	pic[34] = cpu_to_le32(lower_32_bits(cfg->gold_dma) >> 4);
	pic[35] = cpu_to_le32(lower_32_bits(cfg->last_dma) >> 4);
	pic[39] = cpu_to_le32(lower_32_bits(ctx->vp8_prob_tab.dma) >> 4);
	pic[63] = cpu_to_le32(lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
}

int gk_vdec_vp8_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	struct gk_vdec_frame_buf *last_ref = NULL, *gold_ref = NULL, *alt_ref = NULL;
	struct gk_vdec_frame_buf *refs[3];
	const struct v4l2_ctrl_vp8_frame *f;
	struct gk_vp8_pic_cfg cfg = {};
	const u8 *src_cpu;
	size_t payload;
	u32 width, hdr_bytes, i;
	u64 ctrl_start_bits, ctrl_end_bits, token_offset, cumulative = 0;
	bool is_key;
	dma_addr_t src_dma, ctrl_dma, ctrl_aligned;
	void *down;
	__le32 *slc;
	int ret;

	*run_hw = false;
	ctx->vp8_pending_valid = false;

	f = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_VP8_FRAME);
	if (!f)
		return -EINVAL;

	if (!f->width || !f->height ||
	    !f->num_dct_parts || f->num_dct_parts > 8 ||
	    !is_power_of_2(f->num_dct_parts))
		return -EINVAL;

	cfg.frame = frame;
	width = ALIGN(f->width, 16U);
	cfg.height = ALIGN(f->height, 16U);
	if (width < GK_VDEC_MIN_WIDTH || width > GK_VDEC_MAX_WIDTH ||
	    cfg.height < GK_VDEC_MIN_HEIGHT || cfg.height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;

	cfg.w_mb = width / 16U;
	cfg.h_mb = cfg.height / 16U;
	cfg.total_mbs = cfg.w_mb * cfg.h_mb;
	is_key = V4L2_VP8_FRAME_IS_KEY_FRAME(f);
	cfg.frame_type = is_key ? 0U : 1U;
	hdr_bytes = is_key ? 10U : 3U;

	if (!is_key) {
		if (!ctx->vp8_have_state)
			return -EINVAL;
		if (gk_vp8_resolve_ref(ctx, f->last_frame_ts, &last_ref) ||
		    gk_vp8_resolve_ref(ctx, f->golden_frame_ts, &gold_ref) ||
		    gk_vp8_resolve_ref(ctx, f->alt_frame_ts, &alt_ref))
			return -EINVAL;
		if (last_ref == frame || gold_ref == frame || alt_ref == frame)
			return -EINVAL;
	}

	refs[0] = last_ref;
	refs[1] = gold_ref;
	refs[2] = alt_ref;

	cfg.linear_en = gk_vdec_want_linear(ctx, width, cfg.height, false,
					    true, false);
	{
		struct gk_vdec_frame_buf *first_ref = NULL;
		u32 exp_pitch, exp_y_bytes;

		for (i = 0; i < 3; i++) {
			if (!refs[i] || refs[i] == frame)
				continue;
			gk_vdec_use_ref(ctx, refs[i]);
			if (refs[i]->width != width ||
			    refs[i]->height != cfg.height ||
			    refs[i]->hfbc || refs[i]->ten_bit)
				return -EINVAL;
			if (!first_ref) {
				first_ref = refs[i];
				cfg.linear_en = first_ref->linear;
			} else if (refs[i]->linear != first_ref->linear) {
				return -EINVAL;
			}
		}
		exp_pitch = gk_vdec_vdh_pitch(width);
		exp_y_bytes = exp_pitch *
			      (cfg.linear_en ? ALIGN(cfg.height, 2U) :
			       ALIGN(cfg.height, 64U));
		for (i = 0; i < 3; i++) {
			if (refs[i] && refs[i] != frame &&
			    (refs[i]->pitch != exp_pitch ||
			     refs[i]->y_bytes != exp_y_bytes))
				return -EINVAL;
		}
	}

	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!src_cpu || payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset;
	payload -= src->vb2_buf.planes[0].data_offset;
	if (payload < hdr_bytes ||
	    payload > GK_VDEC_MAX_BITSTREAM - 16U - GK_VDEC_STREAM_GUARD)
		return -EINVAL;

	/*
	 * Place raw VP8 frame at +16 so stream_base = src_dma - 16 stays inside
	 * ctx->bitstream (matches factory stream_base = aligned - 16 convention).
	 */
	ret = gk_vdec_ensure_bitstream(ctx, payload + 16U + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memset(ctx->bitstream.cpu, 0, 16U);
	memcpy(ctx->bitstream.cpu + 16U, src_cpu, payload);
	memset(ctx->bitstream.cpu + 16U + payload, 0, GK_VDEC_STREAM_GUARD);

	cfg.stream_base = ctx->bitstream.dma;
	src_dma = cfg.stream_base + 16U;

	/* Validate control partition & token partitions before mutating APC or CMA */
	ctrl_start_bits = (u64)hdr_bytes * 8ULL + f->first_part_header_bits + 8ULL;
	ctrl_end_bits = (u64)hdr_bytes * 8ULL + (u64)f->first_part_size * 8ULL;
	if ((u64)hdr_bytes + f->first_part_size > payload ||
	    ctrl_end_bits < ctrl_start_bits)
		return -EINVAL;

	ctrl_dma = src_dma + ctrl_start_bits / 8ULL;
	ctrl_aligned = round_down(ctrl_dma, 16);
	cfg.ctrl_bit_off = (u32)((ctrl_dma - ctrl_aligned) * 8ULL +
				 (ctrl_start_bits & 7ULL));
	cfg.ctrl_bit_len = (u32)(ctrl_end_bits - ctrl_start_bits);
	cfg.ctrl_byte_off = (u32)(ctrl_aligned - cfg.stream_base);
	if (cfg.ctrl_bit_len > GENMASK(24, 0) ||
	    cfg.ctrl_bit_off > GENMASK(6, 0) ||
	    cfg.ctrl_byte_off > GENMASK(27, 0))
		return -EINVAL;

	token_offset = (u64)hdr_bytes + f->first_part_size +
		       (u64)(f->num_dct_parts - 1U) * 3ULL;
	if (token_offset > payload)
		return -EINVAL;

	down = ctx->down_msg.cpu;

	/* Clear PUB + CORE + PIC + SLICE (256B) + UP report areas */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF + 256U);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	/* Token partitions (hal_vp8_write_slice_lst) */
	slc = down + GK_VDEC_DOWN_SLICE_OFF;
	for (i = 0; i < f->num_dct_parts; i++) {
		dma_addr_t tok = src_dma + token_offset + cumulative;
		dma_addr_t aligned = round_down(tok, 16);
		u64 bit_len = (u64)f->dct_part_sizes[i] * 8ULL;
		u32 bit_off = (u32)((tok - aligned) * 8ULL);
		u32 byte_off = (u32)(aligned - cfg.stream_base);

		if (bit_len > GENMASK(24, 0) || byte_off > GENMASK(27, 0))
			return -EINVAL;

		slc[i * 4 + 0] = cpu_to_le32((u32)bit_len | ((bit_off & 0x7fU) << 25));
		slc[i * 4 + 1] = cpu_to_le32(byte_off >> 4);
		cumulative += f->dct_part_sizes[i];
	}
	if (token_offset + cumulative > payload)
		return -EINVAL;
	slc[63] = 0;

	/*
	 * All request, reference, and partition checks passed; now allocate
	 * channel/surface buffers and pin active references transactionally.
	 */
	ret = gk_vp8_ensure_chan_bufs(ctx);
	if (ret)
		return ret;

	gk_vdec_reset_apc(ctx);
	for (i = 0; i < 3; i++) {
		if (refs[i] && refs[i] != frame &&
		    refs[i]->apc_slot == GK_VDEC_APC_INVALID) {
			ctx->apc[i] = refs[i];
			refs[i]->apc_slot = (s8)i;
		}
	}

	ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width, cfg.height,
				       cfg.linear_en, false, false);
	if (ret)
		return ret;
	frame->monochrome = false;

	cfg.inner_ram = (width <= 4096U);
	cfg.recon_dma = gk_vdec_frame_dma(frame);
	cfg.pmv_dma = frame->pmv.dma;
	cfg.last_dma = last_ref ? gk_vdec_frame_dma(last_ref) : cfg.recon_dma;
	cfg.gold_dma = gold_ref ? gk_vdec_frame_dma(gold_ref) : cfg.recon_dma;
	cfg.alt_dma = alt_ref ? gk_vdec_frame_dma(alt_ref) : cfg.recon_dma;

	if (is_key)
		memset(ctx->vp8_seg_id.cpu, 0, ctx->vp8_seg_id.size);
	gk_vp8_pack_probabilities(ctx->vp8_prob_tab.cpu, f);

	gk_vp8_write_pub_core_msg(ctx, &cfg);
	gk_vp8_write_pic_msg(ctx, f, &cfg);

	/* Sync recon & reference buffers for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < 3; i++) {
		if (refs[i] && refs[i] != frame && !refs[i]->direct_capture)
			gk_vdec_dma_sync_for_device(vdec, &refs[i]->recon);
	}

	ctx->vp8_pending_frame_type = (u8)cfg.frame_type;
	ctx->vp8_pending_filter_type = !!(f->lf.flags & V4L2_VP8_LF_FILTER_TYPE_SIMPLE);
	ctx->vp8_pending_sharpness = f->lf.sharpness_level & 0x7U;
	ctx->vp8_pending_valid = true;

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->job_inner_ram = cfg.inner_ram;
	ctx->job_total_units = cfg.total_mbs;
	gk_vdec_set_job_repair(ctx, frame,
			       (last_ref && last_ref != frame) ? last_ref :
			       (gold_ref && gold_ref != frame) ? gold_ref :
			       (alt_ref && alt_ref != frame) ? alt_ref : NULL,
			       cfg.w_mb, cfg.h_mb, 4U, 0U);
	*run_hw = true;
	return 0;
}

int gk_vdec_vp8_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "VP8 UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_mb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_mb > last_end)
			last_end = end_mb;
	}

	if (last_end + 1U < ctx->job_total_units) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "VP8 short decode: end_mb=%u expected=%u reports=%u\n",
				     last_end, ctx->job_total_units - 1U, count);
	}
	return 0;
}

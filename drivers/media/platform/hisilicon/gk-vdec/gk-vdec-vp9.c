// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH VP9 stateless decoder (Profile 0 8-bit & Profile 2 10-bit).
 *
 * Hardware message layout and register programming for VP9 decode.
 *
 * Unlike earlier HiSilicon CV200/MV310 VDH cores, GK6323 VDH parses the VP9
 * compressed header (pic[41..43]) and maintains/adapts all 4 probability
 * contexts in hardware inside VP9ProbTab (pic[37..40], 4 x 4608 bytes).
 */

#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_VP9_SEG_ID_SIZE		147456U
#define GK_VP9_SEG_STRIDE		2048U
#define GK_VP9_PROB_TAB_SIZE		18432U	/* 4 x 4608 bytes */
#define GK_VP9_PROB_CTX_SIZE		4608U
#define GK_VP9_MAX_TILES		200U

void gk_vdec_vp9_reset_state(struct gk_vdec_ctx *ctx)
{
	ctx->vp9_have_state = false;
	ctx->vp9_last_flags = 0;
	ctx->vp9_prev_w = 0;
	ctx->vp9_prev_h = 0;
	ctx->vp9_pending_valid = false;
	ctx->vp9_pending_refresh_valid = false;
	ctx->vp9_pending_refresh = 0;
	ctx->vp9_pending_frame = NULL;
	ctx->vp9_next_slot_id = 0;
	ctx->vp9_pmv_idx = 0;
	memset(ctx->vp9_dpb, 0, sizeof(ctx->vp9_dpb));
	memset(ctx->vp9_pending_dpb, 0, sizeof(ctx->vp9_pending_dpb));
	memset(&ctx->vp9_seg, 0, sizeof(ctx->vp9_seg));

	if (ctx->fh.m2m_ctx) {
		struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
		bool vp9 = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP9_FRAME;
		unsigned int i;

		for (i = 0; i < cap_vq->max_num_buffers; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(cap_vq, i);
			struct gk_vdec_frame_buf *cand;

			if (!vb)
				continue;
			cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
			cand->vp9_slot_id = GK_VDEC_APC_INVALID;
			if (vp9) {
				cand->recon_valid = false;
				cand->decode_gen = 0;
			}
		}
	}

	if (ctx->vp9_seg_id.cpu)
		memset(ctx->vp9_seg_id.cpu, 0, ctx->vp9_seg_id.size);
	if (ctx->vp9_prob_tab.cpu)
		memset(ctx->vp9_prob_tab.cpu, 0, ctx->vp9_prob_tab.size);
	if (ctx->vp9_pmv.cpu)
		memset(ctx->vp9_pmv.cpu, 0, ctx->vp9_pmv.size);
}

void gk_vdec_vp9_free_bufs(struct gk_vdec_ctx *ctx)
{
	gk_vdec_dma_free(ctx->vdec, &ctx->vp9_seg_id);
	gk_vdec_dma_free(ctx->vdec, &ctx->vp9_prob_tab);
	gk_vdec_dma_free(ctx->vdec, &ctx->vp9_pmv);
}

/* The linear reference table counts unused rows in the final 8x8 block. */
static u32 gk_vp9_row_padding(u32 height)
{
	return (ALIGN(height, 8) - ALIGN(height, 2)) << 16;
}

static int gk_vp9_ensure_chan_bufs(struct gk_vdec_ctx *ctx, u32 width, u32 height)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	size_t half_pmv = ALIGN((size_t)ALIGN(width, 64U) * ALIGN(height, 64U) / 4U + 256U, 256U);
	size_t pmv_size = half_pmv * 2U;
	int ret;

	if (!ctx->vp9_seg_id.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &ctx->vp9_seg_id,
					GK_VP9_SEG_ID_SIZE, false);
		if (ret)
			return ret;
		memset(ctx->vp9_seg_id.cpu, 0, ctx->vp9_seg_id.size);
	}

	if (!ctx->vp9_prob_tab.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &ctx->vp9_prob_tab,
					GK_VP9_PROB_TAB_SIZE, false);
		if (ret)
			return ret;
		memset(ctx->vp9_prob_tab.cpu, 0, ctx->vp9_prob_tab.size);
	}

	if (ctx->vp9_pmv.size < pmv_size) {
		struct gk_vdec_dma_buf repl;

		ret = gk_vdec_dma_alloc(vdec, &repl, pmv_size, false);
		if (ret)
			return ret;
		memset(repl.cpu, 0, repl.size);
		gk_vdec_dma_free(vdec, &ctx->vp9_pmv);
		ctx->vp9_pmv = repl;
		ctx->vp9_pmv_idx = 0;
	}

	return 0;
}

static u32 gk_vp9_sign_mag5(s32 val)
{
	u32 mag = min_t(u32, abs(val), 15U);

	return mag | (val < 0 ? BIT(4) : 0U);
}

static u32 gk_vp9_scale_fp(u32 ref_size, u32 cur_size)
{
	return (u32)(((u64)ref_size << 14) / cur_size);
}

/* Matches factory vp9_decode @ 0xc075584c (loop filter LUT per segment/ref/mode) */
static void gk_vp9_build_lf_lut(const struct v4l2_ctrl_vp9_frame *vp9,
				const struct v4l2_vp9_segmentation *seg,
				u8 levels[8][4][2])
{
	const struct v4l2_vp9_loop_filter *lf = &vp9->lf;
	u32 shift = lf->level >> 5;
	unsigned int s, ref, mode;

	memset(levels, 0, 8 * 4 * 2);
	if (!lf->level)
		return;

	for (s = 0; s < 8; s++) {
		s32 base = lf->level;

		if ((seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED) &&
		    (seg->feature_enabled[s] & BIT(V4L2_VP9_SEG_LVL_ALT_L))) {
			s32 alt = seg->feature_data[s][V4L2_VP9_SEG_LVL_ALT_L];

			if (seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE)
				base = alt;
			else
				base += alt;
		}
		base = clamp_t(s32, base, 0, 63);

		if (!(lf->flags & V4L2_VP9_LOOP_FILTER_FLAG_DELTA_ENABLED)) {
			memset(levels[s], (u8)base, sizeof(levels[s]));
			continue;
		}

		levels[s][0][0] = clamp_t(s32, base + ((s32)lf->ref_deltas[0] << shift),
					  0, 63);
		for (ref = 1; ref < 4; ref++) {
			for (mode = 0; mode < 2; mode++) {
				s32 v = base + ((s32)lf->ref_deltas[ref] << shift) +
					((s32)lf->mode_deltas[mode] << shift);
				levels[s][ref][mode] = clamp_t(s32, v, 0, 63);
			}
		}
	}
}

static int gk_vp9_write_tiles(struct gk_vdec_ctx *ctx,
			      const struct v4l2_ctrl_vp9_frame *vp9,
			      size_t payload, u32 width, u32 height,
			      dma_addr_t stream_base, u32 *num_tiles_out)
{
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	const u8 *stream = ctx->bitstream.cpu;
	u32 mi_cols = DIV_ROUND_UP(width, 8U);
	u32 mi_rows = DIV_ROUND_UP(height, 8U);
	u32 sb_cols = DIV_ROUND_UP(mi_cols, 8U);
	u32 sb_rows = DIV_ROUND_UP(mi_rows, 8U);
	u32 tcols = BIT(vp9->tile_cols_log2);
	u32 trows = BIT(vp9->tile_rows_log2);
	u32 total = tcols * trows;
	u32 tile_sb_off = 0;
	size_t offset = (size_t)vp9->uncompressed_header_size +
			(size_t)vp9->compressed_header_size;
	u32 row, col, idx = 0;

	if (!total || total > GK_VP9_MAX_TILES || offset >= payload)
		return -EINVAL;

	for (row = 0; row < trows; row++) {
		u32 r_start = min_t(u32, ((row * sb_rows) >> vp9->tile_rows_log2) * 8U,
				    mi_rows);
		u32 r_end = min_t(u32, (((row + 1U) * sb_rows) >> vp9->tile_rows_log2) * 8U,
				  mi_rows);
		u32 sb_r_start = DIV_ROUND_UP(r_start, 8U);
		u32 sb_r_end = DIV_ROUND_UP(r_end, 8U);

		for (col = 0; col < tcols; col++, idx++) {
			__le32 *tm = down + GK_VDEC_DOWN_SLICE_OFF +
				     idx * GK_VDEC_SLICE_SLOT_SIZE;
			u32 c_start = min_t(u32, ((col * sb_cols) >> vp9->tile_cols_log2) * 8U,
					    mi_cols);
			u32 c_end = min_t(u32, (((col + 1U) * sb_cols) >> vp9->tile_cols_log2) * 8U,
					  mi_cols);
			u32 sb_c_start = DIV_ROUND_UP(c_start, 8U);
			u32 sb_c_end = DIV_ROUND_UP(c_end, 8U);
			u32 tile_sb_rows, tile_sb_cols;
			size_t tile_size;
			dma_addr_t data_dma, aligned;

			if (r_start >= r_end || c_start >= c_end)
				return -EINVAL;

			tile_sb_rows = sb_r_end - sb_r_start;
			tile_sb_cols = sb_c_end - sb_c_start;

			if (idx + 1U < total) {
				if (payload - offset < 4U)
					return -EINVAL;
				tile_size = get_unaligned_be32(stream + offset);
				offset += 4U;
				if (!tile_size || tile_size > payload - offset)
					return -EINVAL;
			} else {
				tile_size = payload - offset;
				if (!tile_size)
					return -EINVAL;
			}

			data_dma = ctx->bitstream.dma + offset;
			aligned = round_down(data_dma, 16);
			if ((u64)tile_size * 8ULL + 128ULL > U32_MAX)
				return -E2BIG;

			memset(tm, 0, GK_VDEC_SLICE_SLOT_SIZE);
			tm[0] = cpu_to_le32(lower_32_bits(aligned - stream_base) >> 4);
			tm[1] = cpu_to_le32((u32)((data_dma - aligned) * 8U) & 0x7fU);
			tm[2] = cpu_to_le32((u32)tile_size * 8U + 128U);
			tm[6] = cpu_to_le32(((sb_r_end - 1U) & 0x7fU) |
					    ((sb_r_start & 0x7fU) << 16));
			tm[7] = cpu_to_le32(((sb_c_end - 1U) & 0x7fU) |
					    ((sb_c_start & 0x7fU) << 16));
			tm[8] = cpu_to_le32(((sb_r_end - 1U) * sb_cols +
					     (sb_c_end - 1U)) & 0x1ffffU);
			tm[9] = cpu_to_le32((tile_sb_off +
					     tile_sb_rows * tile_sb_cols - 1U) & 0x1ffffU);
			tm[10] = cpu_to_le32((sb_r_start * sb_cols +
					      sb_c_start) & 0x1ffffU);
			tm[11] = cpu_to_le32(tile_sb_off & 0x1ffffU);
			/* Tile coordinates packed as (row << 8) | col */
			tm[12] = cpu_to_le32(((row & 0xffU) << 8) | (col & 0xffU));
			if (idx + 1U < total) {
				dma_addr_t next_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
						      (idx + 1U) * GK_VDEC_SLICE_SLOT_SIZE;
				tm[63] = cpu_to_le32(lower_32_bits(next_dma) >> 4);
			}

			tile_sb_off += tile_sb_rows * tile_sb_cols;
			offset += tile_size;
		}
	}

	if (offset != payload)
		return -EINVAL;

	*num_tiles_out = total;
	return 0;
}

#define GK_VP9_SLOT_IDS			15U

struct gk_vp9_bits {
	const u8 *data;
	size_t bytes;
	size_t pos;
};

static bool gk_vp9_read_bits(struct gk_vp9_bits *br, unsigned int n, u32 *out)
{
	u32 val = 0;

	if (br->pos + n > br->bytes * 8U)
		return false;
	while (n--) {
		val = (val << 1) |
		      ((br->data[br->pos >> 3] >> (7U - (br->pos & 7U))) & 1U);
		br->pos++;
	}
	*out = val;
	return true;
}

/*
 * Parse VP9 6.2 uncompressed_header() just far enough to obtain the 8-bit
 * refresh_frame_flags mask (Profile 0 8-bit and Profile 2 10-bit).
 */
static bool gk_vp9_parse_refresh_flags(const u8 *data, size_t size,
				       const struct v4l2_ctrl_vp9_frame *vp9,
				       u8 *refresh_out)
{
	struct gk_vp9_bits br = { .data = data, .bytes = size, .pos = 0 };
	u32 marker, prof_lo, prof_hi, profile, show_existing;
	u32 non_key, show_frame, err_res, intra_only = 0, dummy, flags;

	if (vp9->flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME) {
		*refresh_out = 0xffU;
		return true;
	}
	if (!size)
		return false;
	if (!gk_vp9_read_bits(&br, 2, &marker) || marker != 2U ||
	    !gk_vp9_read_bits(&br, 1, &prof_lo) ||
	    !gk_vp9_read_bits(&br, 1, &prof_hi))
		return false;
	profile = prof_lo | (prof_hi << 1);
	if (profile == 3U && !gk_vp9_read_bits(&br, 1, &dummy))
		return false;
	if (profile != vp9->profile)
		return false;
	if (!gk_vp9_read_bits(&br, 1, &show_existing) || show_existing)
		return false;
	if (!gk_vp9_read_bits(&br, 1, &non_key) || !non_key ||
	    !gk_vp9_read_bits(&br, 1, &show_frame) ||
	    !gk_vp9_read_bits(&br, 1, &err_res))
		return false;
	if (!show_frame && !gk_vp9_read_bits(&br, 1, &intra_only))
		return false;
	if (!!intra_only != !!(vp9->flags & V4L2_VP9_FRAME_FLAG_INTRA_ONLY))
		return false;
	if (!err_res && !gk_vp9_read_bits(&br, 2, &dummy))
		return false;
	if (intra_only) {
		u32 sync;

		if (!gk_vp9_read_bits(&br, 24, &sync) || sync != 0x498342U)
			return false;
		if (profile > 0U) {
			u32 cs;

			/* VP9 6.2.2 color_config() for Profile 2 (4:2:0) */
			if (profile >= 2U && !gk_vp9_read_bits(&br, 1, &dummy))
				return false;
			if (!gk_vp9_read_bits(&br, 3, &cs) || cs == 7U)
				return false;
			if (!gk_vp9_read_bits(&br, 1, &dummy))
				return false;
		}
	}
	if (!gk_vp9_read_bits(&br, 8, &flags))
		return false;
	*refresh_out = (u8)flags;
	return true;
}

static void gk_vp9_mark_required_slots(struct gk_vdec_ctx *ctx,
				       struct gk_vdec_frame_buf *frame,
				       struct gk_vdec_frame_buf *const refs[3],
				       bool key_frame,
				       bool used[GK_VP9_SLOT_IDS])
{
	unsigned int i;

	if (!key_frame) {
		for (i = 0; i < ARRAY_SIZE(ctx->vp9_dpb); i++) {
			struct gk_vdec_frame_buf *dpb = ctx->vp9_dpb[i];

			if (dpb != frame && gk_vdec_ref_valid(dpb) &&
			    dpb->vp9_slot_id >= 0 &&
			    dpb->vp9_slot_id < GK_VP9_SLOT_IDS)
				used[dpb->vp9_slot_id] = true;
		}
	}
	for (i = 0; i < 3; i++) {
		if (refs[i] && refs[i] != frame &&
		    refs[i]->vp9_slot_id >= 0 &&
		    refs[i]->vp9_slot_id < GK_VP9_SLOT_IDS)
			used[refs[i]->vp9_slot_id] = true;
	}
	if (frame->vp9_slot_id >= 0 && frame->vp9_slot_id < GK_VP9_SLOT_IDS)
		used[frame->vp9_slot_id] = true;
}

static s8 gk_vp9_pick_slot_id(struct gk_vdec_ctx *ctx,
			      struct gk_vdec_frame_buf *frame,
			      struct gk_vdec_frame_buf *const refs[3],
			      bool key_frame)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	bool used[GK_VP9_SLOT_IDS] = { };
	unsigned int i, start = ctx->vp9_next_slot_id % GK_VP9_SLOT_IDS;

	gk_vp9_mark_required_slots(ctx, frame, refs, key_frame, used);
	if (!key_frame) {
		for (i = 0; i < cap_vq->max_num_buffers; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(cap_vq, i);
			struct gk_vdec_frame_buf *cand;

			if (!vb)
				continue;
			cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
			if (cand == frame || !gk_vdec_ref_valid(cand))
				continue;
			if (cand->vp9_slot_id >= 0 &&
			    cand->vp9_slot_id < GK_VP9_SLOT_IDS)
				used[cand->vp9_slot_id] = true;
		}
	}
	for (i = 0; i < GK_VP9_SLOT_IDS; i++) {
		unsigned int id = (start + i) % GK_VP9_SLOT_IDS;

		if (!used[id])
			return (s8)id;
	}

	/*
	 * Fallback if >14 CAPTURE buffers still hold legacy IDs: strictly
	 * exclude all <=8 live VP9 DPB slots, active refs[0..2], and self
	 * (at most 12 of 15 IDs, guaranteeing >=3 conflict-free IDs).
	 */
	memset(used, 0, sizeof(used));
	gk_vp9_mark_required_slots(ctx, frame, refs, key_frame, used);
	for (i = 0; i < GK_VP9_SLOT_IDS; i++) {
		unsigned int id = (start + i) % GK_VP9_SLOT_IDS;

		if (!used[id])
			return (s8)id;
	}
	return 0;
}

struct gk_vp9_pic_cfg {
	struct gk_vdec_frame_buf *frame;
	struct gk_vdec_frame_buf *refs[3];
	dma_addr_t stream_base;
	dma_addr_t recon_dma;
	dma_addr_t cur_pmv;
	dma_addr_t col_pmv;
	u32 width;
	u32 height;
	u32 mi_cols;
	u32 mi_rows;
	u32 sb_cols;
	u32 sb_rows;
	u32 total_sbs;
	u32 num_tiles;
	bool key_frame;
	bool intra_only;
	bool intra;
	bool err_res;
	bool linear_en;
	bool hfbc_en;
	bool inner_ram;
	bool size_changed;
	s8 slot_id;
};

static void gk_vp9_write_pub_core_msg(struct gk_vdec_ctx *ctx,
				      const struct v4l2_ctrl_vp9_frame *vp9,
				      const struct gk_vp9_pic_cfg *cfg)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = cfg->frame;
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t scratch_dma = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	u32 pitch = frame->pitch;
	u32 padded_h = ALIGN(cfg->height, 64U);
	u32 y_bytes = frame->y_bytes;
	u32 field_gap = pitch * (padded_h - ALIGN(cfg->height, 2U)) +
			frame->head_y_size;
	u32 stride_2b = frame->stride_2b;
	u32 offset_2b = frame->offset_2b;
	u32 y_bytes_2b = frame->y_bytes_2b;
	u32 frame_end_off = (y_bytes + y_bytes_2b) * 3U / 2U;
	u32 pub_cfg1, uv_order, i;

	/* PUB message */
	gk_vdec_down_put(down, 0x08, (cfg->total_sbs - 1U) & 0xfffffU);

	pub_cfg1 = 14U | (cfg->cur_pmv ? 0x8100U : 0x0100U) | 0x00030000U;
	if (cfg->linear_en)
		pub_cfg1 |= BIT(29);
	if (cfg->hfbc_en)
		pub_cfg1 |= BIT(30);
	gk_vdec_down_put(down, 0x0c, pub_cfg1);

	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(cfg->stream_base) >> 4);

	uv_order = gk_vdec_uv_order(ctx, cfg->linear_en, cfg->hfbc_en);
	gk_vdec_down_put(down, 0x20, uv_order);
	gk_vdec_down_put(down, 0x24, lower_32_bits(cfg->recon_dma) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x34, frame->head_y_size);
	gk_vdec_down_put(down, 0x38, stride_2b);
	gk_vdec_down_put(down, 0x3c, offset_2b);
	gk_vdec_down_put(down, 0x40, y_bytes_2b);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(cfg->recon_dma + frame_end_off) >> 4);

	/* VP9 external scratch pointers */
	gk_vdec_down_put(down, 0x54, cfg->inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_PMV_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cfg->cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x70,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_SAO_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_DBLK_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c,
			 (cfg->sb_cols - 1U) | ((cfg->sb_rows - 1U) << 16));
	/* dps_vp9_make_dps_pic: (num_tile_cols - 1) | ((num_tile_rows - 1) << 16) */
	gk_vdec_down_put(down, 0x80,
			 ((BIT(vp9->tile_cols_log2) - 1U) & 0xffU) |
			 (((BIT(vp9->tile_rows_log2) - 1U) & 0xffU) << 16));
	gk_vdec_down_put(down, 0x88,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_PUB34_OFF) >> 4);
	gk_vdec_down_put(down, 0x8c, 0x00043800U);

	/* CORE message table */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x4c,
			 lower_32_bits(cfg->col_pmv) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x50, 0);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_CORE60_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, cfg->num_tiles);

	for (i = 0; i < 3; i++) {
		struct gk_vdec_frame_buf *r = cfg->refs[i];
		dma_addr_t rdma = gk_vdec_frame_dma(r);
		u32 rw = r->width;
		u32 rh = r->height;
		u32 rpitch = r->pitch;
		u32 rpadded_h = ALIGN(rh, 64U);
		u32 ry_bytes = r->y_bytes;
		u32 r_off_2b = r->offset_2b ?: (ry_bytes * 3U / 2U);
		u32 r_yb_2b = r->y_bytes_2b ?: ((rpitch * rpadded_h) >> 2);
		u32 r_fgap = rpitch * (rpadded_h - ALIGN(rh, 2U)) +
			     r->head_y_size;

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + ry_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma + r_off_2b) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5c0 + i * 4,
				 cfg->linear_en ? gk_vp9_row_padding(rh) : 0);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 rw | (rh << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 ry_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 r_fgap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4,
				 r_yb_2b);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 rpitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4,
				 rpitch >> 2);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(cfg->recon_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(cfg->recon_dma + offset_2b) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620,
			 cfg->linear_en ? gk_vp9_row_padding(cfg->height) : 0);
}

static void gk_vp9_write_pic_msg(struct gk_vdec_ctx *ctx,
				 const struct v4l2_ctrl_vp9_frame *vp9,
				 const struct v4l2_vp9_segmentation *seg,
				 const struct gk_vp9_pic_cfg *cfg)
{
	__le32 *pic = ctx->down_msg.cpu + GK_VDEC_DOWN_PIC_OFF;
	u8 lf_levels[8][4][2];
	dma_addr_t comp_dma, comp_aligned;
	u32 raw_reset, val, i;
	bool lossless, allow_comp;
	u8 sb;

	/* Convert V4L2 reset_frame_context (0=NONE,1=SPEC,2=ALL) to VP9 raw (0,2,3) */
	if (cfg->key_frame || cfg->err_res)
		raw_reset = 0U;
	else
		raw_reset = vp9->reset_frame_context ?
			    (vp9->reset_frame_context + 1U) : 0U;

	lossless = (vp9->quant.base_q_idx == 0 &&
		    vp9->quant.delta_q_y_dc == 0 &&
		    vp9->quant.delta_q_uv_dc == 0 &&
		    vp9->quant.delta_q_uv_ac == 0);
	sb = vp9->ref_frame_sign_bias & 7U;
	allow_comp = !cfg->intra && (sb != 0 && sb != 7U);

	val = (!cfg->key_frame ? 1U : 0U) |
	      (((ctx->vp9_have_state &&
		 !(ctx->vp9_last_flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME)) ? 1U : 0U) << 1) |
	      (((ctx->vp9_have_state &&
		 (ctx->vp9_last_flags & V4L2_VP9_FRAME_FLAG_SHOW_FRAME)) ? 1U : 0U) << 3) |
	      ((u32)cfg->err_res << 4) |
	      (1U << 5) |
	      (1U << 6) |
	      ((u32)cfg->intra_only << 7) |
	      (!!(vp9->flags & V4L2_VP9_FRAME_FLAG_REFRESH_FRAME_CTX) << 8) |
	      (!!(vp9->flags & V4L2_VP9_FRAME_FLAG_PARALLEL_DEC_MODE) << 9) |
	      (0U << 10) | /* tx_mode parsed by HW from compressed hdr */
	      (2U << 13) | /* reference_mode default=2 (SELECT), parsed by HW */
	      ((vp9->bit_depth & 0xfU) << 15) |
	      ((raw_reset & 3U) << 19) |
	      ((vp9->frame_context_idx & 3U) << 21) |
	      ((u32)lossless << 23) |
	      ((u32)allow_comp << 24) |
	      (cfg->key_frame ? BIT(31) : 0U);
	pic[0] = cpu_to_le32(val);

	val = (cfg->intra ? 0U : (vp9->interpolation_filter & 7U)) |
	      (!!(vp9->flags & V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV) << 3) |
	      ((u32)sb << 5) |
	      (((u32)(cfg->refs[0] == cfg->frame ? cfg->slot_id :
		      cfg->refs[0]->vp9_slot_id) & 0xfU) << 8) |
	      (((u32)(cfg->refs[1] == cfg->frame ? cfg->slot_id :
		      cfg->refs[1]->vp9_slot_id) & 0xfU) << 12) |
	      (((u32)(cfg->refs[2] == cfg->frame ? cfg->slot_id :
		      cfg->refs[2]->vp9_slot_id) & 0xfU) << 16) |
	      ((u32)cfg->size_changed << 20);
	pic[1] = cpu_to_le32(val);

	pic[2] = cpu_to_le32((cfg->mi_cols - 1U) | ((cfg->mi_rows - 1U) << 16));
	pic[3] = cpu_to_le32((vp9->lf.sharpness & 7U) |
			     ((vp9->lf.level & 0x3fU) << 8));

	gk_vp9_build_lf_lut(vp9, seg, lf_levels);
	for (i = 0; i < 16; i++) {
		u32 s = i / 2U;
		u32 r0 = (i % 2U) * 2U;

		pic[4 + i] = cpu_to_le32(
			(u32)lf_levels[s][r0][0] |
			((u32)lf_levels[s][r0][1] << 8) |
			((u32)lf_levels[s][r0 + 1U][0] << 16) |
			((u32)lf_levels[s][r0 + 1U][1] << 24));
	}

	pic[20] = cpu_to_le32(
		(u32)vp9->quant.base_q_idx |
		(gk_vp9_sign_mag5(vp9->quant.delta_q_y_dc) << 8) |
		(gk_vp9_sign_mag5(vp9->quant.delta_q_uv_dc) << 16) |
		(gk_vp9_sign_mag5(vp9->quant.delta_q_uv_ac) << 24));

	pic[21] = cpu_to_le32(
		(!!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED)) |
		(!!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_MAP) << 1) |
		(!!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE) << 2) |
		(!!(seg->flags & V4L2_VP9_SEGMENTATION_FLAG_TEMPORAL_UPDATE) << 3));

	val = 0;
	for (i = 0; i < 8; i++)
		val |= (u32)(seg->feature_enabled[i] & 0xfU) << (i * 4U);
	pic[22] = cpu_to_le32(val);

	for (i = 0; i < 8; i++) {
		pic[23 + i / 3U] |= cpu_to_le32(
			((u32)seg->feature_data[i][V4L2_VP9_SEG_LVL_ALT_Q] & 0x1ffU) <<
			((i % 3U) * 9U));
		pic[26 + i / 4U] |= cpu_to_le32(
			((u32)seg->feature_data[i][V4L2_VP9_SEG_LVL_ALT_L] & 0xffU) <<
			((i % 4U) * 8U));
	}

	val = 0;
	for (i = 0; i < 8; i++) {
		val |= ((u32)seg->feature_data[i][V4L2_VP9_SEG_LVL_REF_FRAME] & 3U) <<
		       (i * 2U);
		if (seg->feature_enabled[i] & BIT(V4L2_VP9_SEG_LVL_SKIP))
			val |= BIT(16 + i);
	}
	pic[28] = cpu_to_le32(val);

	pic[29] = cpu_to_le32(lower_32_bits(ctx->vp9_seg_id.dma) >> 4);
	pic[30] = cpu_to_le32(GK_VP9_SEG_STRIDE);

	/* D[33]=ALTREF, D[34]=GOLDEN, D[35]=LAST */
	for (i = 0; i < 3; i++) {
		struct gk_vdec_frame_buf *r = cfg->refs[2 - i];
		dma_addr_t rdma = gk_vdec_frame_dma(r);

		pic[33 + i] = cpu_to_le32(lower_32_bits(rdma) >> 4);
	}

	pic[36] = cpu_to_le32(lower_32_bits(cfg->col_pmv) >> 4);
	for (i = 0; i < 4; i++)
		pic[37 + i] = cpu_to_le32(
			lower_32_bits(ctx->vp9_prob_tab.dma +
				      i * GK_VP9_PROB_CTX_SIZE) >> 4);

	/* Compressed header location & bit size (D[41..43]) */
	comp_dma = ctx->bitstream.dma + vp9->uncompressed_header_size;
	comp_aligned = round_down(comp_dma, 16);
	pic[41] = cpu_to_le32(lower_32_bits(comp_aligned - cfg->stream_base) >> 4);
	pic[42] = cpu_to_le32((u32)vp9->compressed_header_size * 8U);
	pic[43] = cpu_to_le32((u32)((comp_dma - comp_aligned) * 8U) & 0x7fU);

	/* Reference scale factors, dimensions, and plane strides (D[45..72]) */
	for (i = 0; i < 3; i++) {
		struct gk_vdec_frame_buf *r = cfg->refs[i];
		u32 rw = r->width;
		u32 rh = r->height;
		u32 rpitch = r->pitch;
		u32 rpadded_h = ALIGN(rh, 64U);
		u32 xscale = gk_vp9_scale_fp(rw, cfg->width);
		u32 yscale = gk_vp9_scale_fp(rh, cfg->height);
		u32 xstep = (xscale * 16U) >> 14;
		u32 ystep = (yscale * 16U) >> 14;
		u32 head_sz = r->hfbc ? r->head_y_size :
			      ((rpadded_h >> 6) * (ALIGN(rw, 2048U) >> 2));

		pic[45 + i] = cpu_to_le32((yscale & 0xffffU) | (xscale << 16));
		pic[48] |= cpu_to_le32((ystep & 0x3fU) << (i * 8U));
		pic[49] |= cpu_to_le32((xstep & 0x3fU) << (i * 8U));
		pic[50 + i] = cpu_to_le32((rw & 0xffffU) | (rh << 16));

		pic[54 + i * 3] = cpu_to_le32(rpitch * 16U);
		pic[55 + i * 3] = cpu_to_le32(r->y_bytes);
		pic[56 + i * 3] = cpu_to_le32(head_sz);

		/* 10-bit 2-bit plane geometry (D[64..72]) */
		pic[64 + i * 3] = cpu_to_le32((rpitch >> 2) << 4);
		pic[65 + i * 3] = cpu_to_le32(r->offset_2b ?:
					      (r->y_bytes * 3U / 2U));
		pic[66 + i * 3] = cpu_to_le32(r->y_bytes_2b ?:
					      ((rpitch * rpadded_h) >> 2));
	}
	pic[53] = cpu_to_le32((ctx->vp9_prev_w & 0xffffU) |
			      (ctx->vp9_prev_h << 16));

	/* Segmentation tree & prediction probabilities (D[76..78]) */
	pic[76] = cpu_to_le32((u32)seg->tree_probs[0] |
			      ((u32)seg->tree_probs[1] << 8) |
			      ((u32)seg->tree_probs[2] << 16) |
			      ((u32)seg->tree_probs[3] << 24));
	pic[77] = cpu_to_le32((u32)seg->tree_probs[4] |
			      ((u32)seg->tree_probs[5] << 8) |
			      ((u32)seg->tree_probs[6] << 16));
	pic[78] = cpu_to_le32((u32)seg->pred_probs[0] |
			      ((u32)seg->pred_probs[1] << 8) |
			      ((u32)seg->pred_probs[2] << 16));
}

int gk_vdec_vp9_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	const struct v4l2_ctrl_vp9_frame *vp9;
	struct v4l2_vp9_segmentation seg;
	struct gk_vp9_pic_cfg cfg = {};
	struct gk_vdec_frame_buf *repair_ref = NULL;
	const u64 *ref_ts;
	const u8 *src_cpu;
	size_t payload;
	u32 i, apc_slot;
	bool ten_bit, refresh_parsed;
	u8 refresh_flags = 0;
	void *down;
	int ret;

	*run_hw = false;

	vp9 = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_VP9_FRAME);
	if (!vp9)
		return -EINVAL;

	if (!gk_vdec_vp9_bit_depth(vp9) ||
	    !(vp9->flags & V4L2_VP9_FRAME_FLAG_X_SUBSAMPLING) ||
	    !(vp9->flags & V4L2_VP9_FRAME_FLAG_Y_SUBSAMPLING) ||
	    vp9->tile_cols_log2 > 6 || vp9->tile_rows_log2 > 2)
		return -EINVAL;

	ten_bit = (vp9->bit_depth == 10);
	if ((ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 ||
	     ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) && !ten_bit)
		return -EINVAL;

	cfg.frame = frame;
	cfg.width = vp9->frame_width_minus_1 + 1U;
	cfg.height = vp9->frame_height_minus_1 + 1U;
	if (cfg.width < GK_VDEC_MIN_WIDTH || cfg.width > GK_VDEC_MAX_WIDTH ||
	    cfg.height < GK_VDEC_MIN_HEIGHT || cfg.height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10 &&
	    (ctx->dst_fmt.bytesperline != gk_vdec_vdh_pitch(cfg.width) ||
	     ALIGN(ctx->dst_fmt.height, 64U) != ALIGN(cfg.height, 64U)))
		return -EINVAL;

	cfg.key_frame = !!(vp9->flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME);
	cfg.intra_only = !!(vp9->flags & V4L2_VP9_FRAME_FLAG_INTRA_ONLY);
	cfg.intra = cfg.key_frame || cfg.intra_only;
	cfg.err_res = !!(vp9->flags & V4L2_VP9_FRAME_FLAG_ERROR_RESILIENT);
	if (!cfg.intra && !ctx->vp9_have_state)
		return -EINVAL;

	/* Resolve 3 active reference frames (0=LAST, 1=GOLDEN, 2=ALTREF) */
	{
		const u64 ts_list[3] = {
			vp9->last_frame_ts,
			vp9->golden_frame_ts,
			vp9->alt_frame_ts,
		};
		ref_ts = ts_list;

		for (i = 0; i < 3; i++) {
			if (cfg.intra) {
				cfg.refs[i] = NULL;
			} else {
				cfg.refs[i] = gk_vdec_find_ref_by_ts(ctx, ref_ts[i]);
				if (!cfg.refs[i] || cfg.refs[i] == frame ||
				    !cfg.refs[i]->recon_valid ||
				    cfg.refs[i]->ten_bit != ten_bit)
					return -EINVAL;
				gk_vdec_use_ref(ctx, cfg.refs[i]);
				if (2ULL * cfg.width < cfg.refs[i]->width ||
				    2ULL * cfg.height < cfg.refs[i]->height ||
				    cfg.width > 16ULL * cfg.refs[i]->width ||
				    cfg.height > 16ULL * cfg.refs[i]->height)
					return -EINVAL;
			}
		}
	}

	/*
	 * GK6323 VDH PUB+0x0c has single global linear_en (BIT(29)) and
	 * hfbc_en (BIT(30)) flags covering both recon and all active refs.
	 * Reject heterogeneous reference layouts before programming hardware.
	 */
	for (i = 0; i < 3; i++) {
		if (cfg.refs[i] && cfg.refs[i] != frame) {
			if (cfg.refs[i]->vp9_slot_id < 0 ||
			    cfg.refs[i]->vp9_slot_id >= GK_VP9_SLOT_IDS)
				return -EINVAL;
			if (!repair_ref)
				repair_ref = cfg.refs[i];
			else if (cfg.refs[i]->hfbc != repair_ref->hfbc ||
				 cfg.refs[i]->linear != repair_ref->linear)
				return -EINVAL;
		}
	}

	cfg.hfbc_en = gk_vdec_want_hfbc(ctx, cfg.width, cfg.height, true);
	cfg.linear_en = gk_vdec_want_linear(ctx, cfg.width, cfg.height, ten_bit,
					    true, cfg.hfbc_en);
	if (repair_ref) {
		cfg.hfbc_en = repair_ref->hfbc;
		cfg.linear_en = repair_ref->linear;
	} else if (cfg.intra_only && !cfg.key_frame && ctx->vp9_have_state) {
		/*
		 * INTRA_ONLY retains older DPB slots; preserve the active GOP
		 * surface layout when VPSS/VDH-compatible so later inter-frames
		 * referencing both this frame and earlier slots stay homogeneous.
		 */
		if (ctx->vp9_gop_hfbc &&
		    gk_vdec_can_hfbc(ctx, cfg.width, cfg.height, true)) {
			cfg.hfbc_en = true;
			cfg.linear_en = false;
		} else if (!ctx->vp9_gop_hfbc) {
			cfg.hfbc_en = false;
			cfg.linear_en = cfg.linear_en && ctx->vp9_gop_linear;
		}
	}
	if (cfg.hfbc_en && !gk_vdec_can_hfbc(ctx, cfg.width, cfg.height, true))
		return -EINVAL;

	/* Validate raw VP9 frame bitstream, tiles, and channel buffers before mutating APC or CMA */
	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!src_cpu || payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset;
	payload -= src->vb2_buf.planes[0].data_offset;
	if (payload > GK_VDEC_MAX_BITSTREAM - GK_VDEC_STREAM_GUARD)
		return -E2BIG;
	if ((size_t)vp9->uncompressed_header_size + (size_t)vp9->compressed_header_size >= payload)
		return -EINVAL;

	refresh_parsed = gk_vp9_parse_refresh_flags(src_cpu,
						    vp9->uncompressed_header_size,
						    vp9, &refresh_flags);

	ret = gk_vdec_ensure_bitstream(ctx, payload + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, src_cpu, payload);
	memset(ctx->bitstream.cpu + payload, 0, GK_VDEC_STREAM_GUARD);

	down = ctx->down_msg.cpu;
	cfg.stream_base = round_down(ctx->bitstream.dma, 16);

	/* Clear PUB + CORE + PIC + UP report area */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	ret = gk_vp9_write_tiles(ctx, vp9, payload, cfg.width, cfg.height,
				 cfg.stream_base, &cfg.num_tiles);
	if (ret)
		return ret;

	/*
	 * All fallible request/bitstream/tile checks passed; grow channel
	 * buffers, pin every live VP9 8-slot DPB entry plus active refs[0..2]
	 * into ctx->apc[], and allocate the destination surface so malformed
	 * requests never unpin or evict live GOP references.
	 */
	ret = gk_vp9_ensure_chan_bufs(ctx, cfg.width, cfg.height);
	if (ret)
		return ret;

	gk_vdec_reset_apc(ctx);
	apc_slot = 0;
	if (!cfg.key_frame) {
		for (i = 0; i < ARRAY_SIZE(ctx->vp9_dpb); i++) {
			struct gk_vdec_frame_buf *dpb = ctx->vp9_dpb[i];

			if (dpb == frame || !gk_vdec_ref_valid(dpb) ||
			    dpb->apc_slot != GK_VDEC_APC_INVALID)
				continue;
			ctx->apc[apc_slot] = dpb;
			dpb->apc_slot = (s8)apc_slot++;
		}
	}
	for (i = 0; i < 3; i++) {
		if (cfg.refs[i] && cfg.refs[i] != frame &&
		    cfg.refs[i]->apc_slot == GK_VDEC_APC_INVALID &&
		    apc_slot < GK_VDEC_DPB_SIZE) {
			ctx->apc[apc_slot] = cfg.refs[i];
			cfg.refs[i]->apc_slot = (s8)apc_slot++;
		}
	}

	ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, cfg.width, cfg.height,
				       cfg.linear_en, ten_bit, cfg.hfbc_en);
	if (ret)
		return ret;
	frame->monochrome = false;

	cfg.slot_id = gk_vp9_pick_slot_id(ctx, frame, cfg.refs, cfg.key_frame);
	for (i = 0; i < 3; i++) {
		if (!cfg.refs[i])
			cfg.refs[i] = frame;
	}

	/* Persist segmentation data when UPDATE_DATA is clear */
	seg = vp9->seg;
	if (!(seg.flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_DATA)) {
		if (cfg.intra || cfg.err_res) {
			memset(seg.feature_data, 0, sizeof(seg.feature_data));
			memset(seg.feature_enabled, 0, sizeof(seg.feature_enabled));
			seg.flags &= ~V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE;
		} else if (!memchr_inv(seg.feature_enabled, 0, sizeof(seg.feature_enabled)) &&
			   memchr_inv(ctx->vp9_seg.feature_enabled, 0,
				      sizeof(ctx->vp9_seg.feature_enabled))) {
			memcpy(seg.feature_data, ctx->vp9_seg.feature_data,
			       sizeof(seg.feature_data));
			memcpy(seg.feature_enabled, ctx->vp9_seg.feature_enabled,
			       sizeof(seg.feature_enabled));
			seg.flags = (seg.flags & ~V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE) |
				    (ctx->vp9_seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE);
		}
	}

	cfg.size_changed = ctx->vp9_have_state ?
		(ctx->vp9_prev_w != cfg.width || ctx->vp9_prev_h != cfg.height) : true;
	cfg.mi_cols = DIV_ROUND_UP(cfg.width, 8U);
	cfg.mi_rows = DIV_ROUND_UP(cfg.height, 8U);
	cfg.sb_cols = DIV_ROUND_UP(cfg.mi_cols, 8U);
	cfg.sb_rows = DIV_ROUND_UP(cfg.mi_rows, 8U);
	cfg.total_sbs = cfg.sb_cols * cfg.sb_rows;
	cfg.inner_ram = (cfg.width <= 4096U);
	cfg.recon_dma = gk_vdec_frame_dma(frame);

	if (cfg.intra || cfg.err_res || cfg.size_changed) {
		memset(ctx->vp9_seg_id.cpu, 0, ctx->vp9_seg_id.size);
		memset(ctx->vp9_pmv.cpu, 0, ctx->vp9_pmv.size);
	}
	{
		dma_addr_t pmv_base = round_down(ctx->vp9_pmv.dma, 16);
		size_t pmv_half = round_down(ctx->vp9_pmv.size >> 1, 16);

		cfg.cur_pmv = pmv_base + ((ctx->vp9_pmv_idx & 1U) ? pmv_half : 0U);
		cfg.col_pmv = pmv_base + ((ctx->vp9_pmv_idx & 1U) ? 0U : pmv_half);
	}

	gk_vp9_write_pub_core_msg(ctx, vp9, &cfg);
	gk_vp9_write_pic_msg(ctx, vp9, &seg, &cfg);

	/* Sync current recon & reference surfaces for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < 3; i++) {
		if (cfg.refs[i] && cfg.refs[i] != frame &&
		    !cfg.refs[i]->direct_capture && cfg.refs[i]->recon_valid)
			gk_vdec_dma_sync_for_device(vdec, &cfg.refs[i]->recon);
	}

	/* Stage state & 8-slot DPB to commit on HW completion */
	if (cfg.key_frame) {
		for (i = 0; i < ARRAY_SIZE(ctx->vp9_pending_dpb); i++)
			ctx->vp9_pending_dpb[i] = frame;
	} else {
		for (i = 0; i < ARRAY_SIZE(ctx->vp9_pending_dpb); i++) {
			if (refresh_parsed && (refresh_flags & BIT(i)))
				ctx->vp9_pending_dpb[i] = frame;
			else if (ctx->vp9_dpb[i] == frame)
				ctx->vp9_pending_dpb[i] = NULL;
			else
				ctx->vp9_pending_dpb[i] = ctx->vp9_dpb[i];
		}
	}
	ctx->vp9_pending_refresh = refresh_flags;
	ctx->vp9_pending_refresh_valid = refresh_parsed;
	ctx->vp9_pending_flags = vp9->flags;
	ctx->vp9_pending_w = cfg.width;
	ctx->vp9_pending_h = cfg.height;
	ctx->vp9_pending_hfbc = cfg.hfbc_en;
	ctx->vp9_pending_linear = cfg.linear_en;
	ctx->vp9_pending_seg = seg;
	ctx->vp9_pending_frame = frame;
	ctx->vp9_pending_slot_id = cfg.slot_id;
	ctx->vp9_pending_valid = true;

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->job_inner_ram = cfg.inner_ram;
	ctx->job_total_units = cfg.total_sbs;
	gk_vdec_set_job_repair(ctx, frame, repair_ref, cfg.sb_cols, cfg.sb_rows,
			       6U, 0U);
	*run_hw = true;
	return 0;
}

void gk_vdec_vp9_commit_state(struct gk_vdec_ctx *ctx)
{
	unsigned int i, j;

	if (!ctx->vp9_pending_valid)
		return;
	if (ctx->vp9_pending_flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME) {
		struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

		for (i = 0; i < cap_vq->max_num_buffers; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(cap_vq, i);
			struct gk_vdec_frame_buf *cand;

			if (!vb)
				continue;
			cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
			if (cand != ctx->vp9_pending_frame) {
				cand->vp9_slot_id = GK_VDEC_APC_INVALID;
				cand->recon_valid = false;
				cand->decode_gen = 0;
			}
		}
	} else if (ctx->vp9_pending_refresh_valid) {
		for (i = 0; i < ARRAY_SIZE(ctx->vp9_dpb); i++) {
			struct gk_vdec_frame_buf *old = ctx->vp9_dpb[i];

			if (!old || old == ctx->vp9_pending_frame)
				continue;
			for (j = 0; j < ARRAY_SIZE(ctx->vp9_pending_dpb); j++) {
				if (ctx->vp9_pending_dpb[j] == old)
					break;
			}
			if (j == ARRAY_SIZE(ctx->vp9_pending_dpb))
				old->vp9_slot_id = GK_VDEC_APC_INVALID;
		}
	}
	memcpy(ctx->vp9_dpb, ctx->vp9_pending_dpb, sizeof(ctx->vp9_dpb));
	memset(ctx->vp9_pending_dpb, 0, sizeof(ctx->vp9_pending_dpb));
	if (ctx->vp9_pending_frame) {
		if (!ctx->vp9_pending_refresh_valid || ctx->vp9_pending_refresh)
			ctx->vp9_pending_frame->vp9_slot_id =
				ctx->vp9_pending_slot_id;
		else
			ctx->vp9_pending_frame->vp9_slot_id =
				GK_VDEC_APC_INVALID;
	}
	ctx->vp9_next_slot_id = (ctx->vp9_pending_slot_id + 1U) % GK_VP9_SLOT_IDS;
	if (!ctx->vp9_have_state ||
	    (ctx->vp9_pending_flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME) ||
	    (ctx->vp9_pending_refresh_valid && ctx->vp9_pending_refresh)) {
		ctx->vp9_gop_hfbc = ctx->vp9_pending_hfbc;
		ctx->vp9_gop_linear = ctx->vp9_pending_linear;
	}
	ctx->vp9_last_flags = ctx->vp9_pending_flags;
	ctx->vp9_prev_w = ctx->vp9_pending_w;
	ctx->vp9_prev_h = ctx->vp9_pending_h;
	ctx->vp9_seg = ctx->vp9_pending_seg;
	ctx->vp9_pmv_idx ^= 1U;
	ctx->vp9_have_state = true;
	ctx->vp9_pending_frame = NULL;
	ctx->vp9_pending_refresh = 0;
	ctx->vp9_pending_refresh_valid = false;
	ctx->vp9_pending_valid = false;
}

int gk_vdec_vp9_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "VP9 UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_sb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_sb > last_end)
			last_end = end_sb;
	}

	if (last_end + 1U < ctx->job_total_units) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "VP9 short decode: end_sb=%u expected=%u reports=%u\n",
				     last_end, ctx->job_total_units - 1U, count);
	}
	return 0;
}

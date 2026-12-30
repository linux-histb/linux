// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH AVS2 (Main 8-bit & Main10 10-bit) stateful M2M decoder.
 *
 * Hardware message layout, surface lifecycle, and stateful V4L2 integration.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec-avs2-internal.h"

static void gk_avs2_free_slot_buf(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_frame_buf *fb)
{
	gk_vdec_dma_free(ctx->vdec, &fb->recon);
	gk_vdec_dma_free(ctx->vdec, &fb->pmv);
	fb->recon_valid = false;
}

static void gk_avs2_free_all_surfaces(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_avs2 *avs)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++)
		gk_avs2_free_slot_buf(ctx, &avs->surface[i]);
}

static int gk_avs2_ensure_slot_buf(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_avs2 *avs,
				   u8 slot, u32 width, u32 height,
				   bool linear, bool ten_bit, bool hfbc)
{
	struct gk_vdec_frame_buf *fb = &avs->surface[slot];
	u32 pitch = gk_vdec_vdh_pitch(width);
	u32 padded_h = ALIGN(height, 64U);
	u32 head_stride = hfbc ? gk_vdec_hfbc_head_stride(width) : 0U;
	u32 head_y_size = hfbc ? gk_vdec_hfbc_head_y_size(width, height) : 0U;
	u32 y_bytes = pitch * (linear ? ALIGN(height, 2U) : padded_h) + head_y_size;
	u32 stride_2b = ten_bit ? (pitch >> 2) : 0U;
	u32 offset_2b = ten_bit ? (y_bytes * 3U / 2U) : 0U;
	u32 y_bytes_2b = ten_bit ? ((pitch * padded_h) >> 2) : 0U;
	size_t recon_size = gk_vdec_recon_size_hfbc(pitch, width, height,
						    ten_bit, hfbc);
	size_t pmv_size = ALIGN((size_t)ALIGN(width, 64U) * padded_h / 4U + 256U, 128U);
	u32 uv_order = gk_vdec_uv_order(ctx, linear, hfbc);
	u16 busy = gk_avs2_busy_slots(&avs->dpb) | BIT(slot);
	unsigned int i;
	int ret;

	if (fb->recon_valid && fb->width == width && fb->height == height &&
	    fb->pitch == pitch && fb->linear == linear &&
	    fb->ten_bit == ten_bit && fb->hfbc == hfbc &&
	    fb->uv_order_nv12 == (uv_order == 0U) &&
	    fb->recon.size >= recon_size && fb->pmv.size >= pmv_size) {
		fb->decode_error = false;
		return 0;
	}

	gk_avs2_free_slot_buf(ctx, fb);

	/* Reuse or reclaim idle DPB slots to minimize CMA footprint */
	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		struct gk_vdec_frame_buf *cand = &avs->surface[i];

		if (busy & BIT(i))
			continue;
		if (!cand->recon.cpu && !cand->pmv.cpu)
			continue;
		if (!fb->recon.cpu && !fb->pmv.cpu &&
		    cand->recon.cpu && cand->recon.size >= recon_size &&
		    cand->pmv.cpu && cand->pmv.size >= pmv_size) {
			fb->recon = cand->recon;
			fb->pmv = cand->pmv;
			memset(&cand->recon, 0, sizeof(cand->recon));
			memset(&cand->pmv, 0, sizeof(cand->pmv));
			cand->recon_valid = false;
			continue;
		}
		gk_avs2_free_slot_buf(ctx, cand);
	}

	if (!fb->recon.cpu) {
		ret = gk_vdec_dma_alloc(ctx->vdec, &fb->recon, recon_size, true);
		if (ret)
			return ret;
	}
	if (!fb->pmv.cpu) {
		ret = gk_vdec_dma_alloc(ctx->vdec, &fb->pmv, pmv_size, false);
		if (ret) {
			gk_avs2_free_slot_buf(ctx, fb);
			return ret;
		}
	}

	fb->width = width;
	fb->height = height;
	fb->pitch = pitch;
	fb->y_bytes = y_bytes;
	fb->stride_2b = stride_2b;
	fb->offset_2b = offset_2b;
	fb->y_bytes_2b = y_bytes_2b;
	fb->head_stride = head_stride;
	fb->head_y_size = head_y_size;
	fb->linear = linear;
	fb->ten_bit = ten_bit;
	fb->hfbc = hfbc;
	fb->uv_order_nv12 = (uv_order == 0U);
	fb->direct_capture = false;
	fb->monochrome = false;
	fb->decode_error = false;
	fb->recon_valid = true;
	return 0;
}

static void gk_avs2_pack_alf(__le32 *dest, const s16 *coeff)
{
	u32 w0 = ((u32)coeff[0] & 0x7fU) |
		 (((u32)coeff[1] & 0x7fU) << 7) |
		 (((u32)coeff[2] & 0x7fU) << 14) |
		 (((u32)coeff[3] & 0x7fU) << 21) |
		 ((u32)coeff[8] << 28);
	u32 w1 = ((u32)coeff[4] & 0x7fU) |
		 (((u32)coeff[5] & 0x7fU) << 7) |
		 (((u32)coeff[6] & 0x7fU) << 14) |
		 (((u32)coeff[7] & 0x7fU) << 21) |
		 (((u32)coeff[8] & 0x70U) << 24);

	dest[0] = cpu_to_le32(w0);
	dest[1] = cpu_to_le32(w1);
}

static void gk_avs2_fill_pub_core_msg(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_avs2 *avs,
				      const struct gk_avs2_job *job,
				      struct gk_vdec_frame_buf *cur,
				      bool linear_en, bool inner_ram,
				      u32 lcu_w, u32 lcu_h)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	const struct gk_avs2_au *au = job->au;
	const struct gk_avs2_sequence *s = &au->sequence;
	u32 width = s->width;
	u32 height = s->height;
	u32 total_lcus = lcu_w * lcu_h;
	u32 pitch = cur->pitch;
	u32 padded_h = ALIGN(height, 64U);
	u32 y_bytes = cur->y_bytes;
	u32 field_gap = pitch * (padded_h - height) + cur->head_y_size;
	u32 stride_2b = cur->stride_2b;
	u32 offset_2b = cur->offset_2b;
	u32 y_bytes_2b = cur->y_bytes_2b;
	u32 frame_end_off = (y_bytes + y_bytes_2b) * 3U / 2U;
	u32 pad_h_field = linear_en ? ((ALIGN(height, 8U) - height) << 16) : 0U;
	u32 pub_cfg0, pub_cfg1;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t scratch_dma = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	dma_addr_t recon_dma = cur->recon.dma;
	dma_addr_t cur_pmv = cur->pmv.dma;
	void *down = ctx->down_msg.cpu;
	unsigned int i;

	/* PUB message */
	pub_cfg0 = 0x41000000U | ((total_lcus - 1U) & 0xfffffU);
	gk_vdec_down_put(down, 0x08, pub_cfg0);

	pub_cfg1 = 15U | (cur_pmv ? 0x8000U : 0U) | 0x00030000U;
	if (linear_en)
		pub_cfg1 |= BIT(29);
	if (cur->hfbc)
		pub_cfg1 |= BIT(30);
	gk_vdec_down_put(down, 0x0c, pub_cfg1);

	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);

	gk_vdec_down_put(down, 0x20, gk_vdec_uv_order(ctx, linear_en, cur->hfbc));
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon_dma) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x34, cur->head_y_size);
	gk_vdec_down_put(down, 0x38, stride_2b);
	gk_vdec_down_put(down, 0x3c, offset_2b);
	gk_vdec_down_put(down, 0x40, y_bytes_2b);
	gk_vdec_down_put(down, 0x44, 0);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);

	/* AVS2 external scratch pointers */
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_PMV_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x70,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_SAO_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x74,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_SAO_LEFT_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_DBLK_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (lcu_w - 1U) | ((lcu_h - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE message */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x50, 0);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, au->slice_count);

	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		dma_addr_t rdma = (i < job->ref_count) ?
				  avs->surface[job->ref[i]].recon.dma : recon_dma;

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma + offset_2b) >> 4);
	}

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5c0 + i * 4,
				 pad_h_field);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 width | (height << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4,
				 y_bytes_2b);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4,
				 stride_2b);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon_dma + offset_2b) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620, pad_h_field);
}

static void gk_avs2_fill_pic_msg(struct gk_vdec_avs2 *avs,
				 const struct gk_avs2_job *job,
				 struct gk_vdec_frame_buf *cur,
				 __le32 *pic, u32 lcu_w, u32 lcu_h)
{
	const struct gk_avs2_sequence *s = &job->au->sequence;
	const struct gk_avs2_picture *p = &job->au->picture;
	u32 width = s->width;
	u32 height = s->height;
	u32 structure = s->field_coded ? (p->top_field ? 1U : 2U) : 0U;
	dma_addr_t recon_dma = cur->recon.dma;
	dma_addr_t cur_pmv = cur->pmv.dma;
	dma_addr_t col_pmv;
	u32 val;
	unsigned int i;

	pic[0] = cpu_to_le32(((lcu_w - 1U) & 0x1ffU) |
			     (((lcu_h - 1U) & 0x1ffU) << 16));
	pic[1] = cpu_to_le32(((u32)p->top_field << 20) |
			     (((u32)s->bit_depth & 0xfU) << 16) |
			     (((u32)p->qp & 0x7fU) << 9) |
			     ((u32)p->fixed_qp << 8) |
			     (((u32)p->type & 7U) << 3) |
			     ((structure & 3U) << 1));
	pic[2] = cpu_to_le32(((u32)s->cross_slice_filter << 19) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_NSQT) << 18) |
			     (((u32)s->chroma_format & 3U) << 16) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_NSIP) << 15) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_MH_SKIP) << 14) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_W_SKIP) << 13) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_DH_PRED) << 12) |
			     (((u32)job->ref_count & 7U) << 9) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_AMP) << 8) |
			     (((u32)p->alf_enable[0] |
			       ((u32)p->alf_enable[1] << 1) |
			       ((u32)p->alf_enable[2] << 2)) << 5) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_SAO) << 4) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_ALF) << 3) |
			     ((u32)s->lcu_log2 & 7U));
	pic[3] = cpu_to_le32(((u32)gk_avs2_tool(s, GK_AVS2_SECONDARY) << 15) |
			     ((u32)s->weight_quant << 14) |
			     (((u32)p->chroma_cr & 0x3fU) << 8) |
			     (((u32)p->chroma_cb & 0x3fU) << 2) |
			     ((u32)p->chroma_disable << 1) |
			     (u32)p->weight_quant);
	pic[4] = cpu_to_le32((((u32)p->beta & 0x1fU) << 7) |
			     (((u32)p->alpha & 0x1fU) << 2) |
			     ((u32)p->loop_parameters << 1) |
			     (u32)p->loop_disable);

	val = ((u32)p->top_field << 3) | (u32)p->top_first;
	for (i = 0; i < GK_AVS2_REFS; i++) {
		dma_addr_t raddr = (p->intra && !i) ? recon_dma : 0;

		if (i < job->ref_count)
			raddr = avs->surface[job->ref[i]].recon.dma;
		pic[6 + i] = cpu_to_le32(lower_32_bits(raddr) >> 4);
		if (i < job->ref_count || (p->intra && !i)) {
			u32 rf = p->intra ?
				 ((u32)p->top_field | ((u32)p->structure << 1) |
				  ((u32)p->top_first << 3)) :
				 job->ref_flags[i];

			val |= ((rf & 1U) << (7 + 4 * i)) |
			       (((rf >> 1) & 3U) << (5 + 4 * i)) |
			       (((rf >> 3) & 1U) << (4 + 4 * i));
		}
	}
	pic[5] = cpu_to_le32(val);

	pic[13] = cpu_to_le32((width & 0x3fffU) | ((height & 0x3fffU) << 16));
	pic[14] = cpu_to_le32(((DIV_ROUND_UP(width, 8U) - 1U) & 0x3ffU) |
			      (((DIV_ROUND_UP(height, 8U) - 1U) & 0x3ffU) << 16));

	col_pmv = job->ref_count ? avs->surface[job->ref[0]].pmv.dma : cur_pmv;
	if (!col_pmv)
		col_pmv = cur_pmv;
	pic[21] = cpu_to_le32(lower_32_bits(col_pmv) >> 4);

	for (i = 0; i < 16; i++)
		gk_avs2_pack_alf(&pic[0x16 + i * 2], p->alf_luma[i]);
	for (i = 0; i < 2; i++)
		gk_avs2_pack_alf(&pic[0x36 + i * 2], p->alf_chroma[i]);

	for (i = 0; i < 4; i++) {
		u32 d0 = job->distance[2 * i] & 0x3ffU;
		u32 d1 = (2 * i + 1 < GK_AVS2_REFS) ?
			 (job->distance[2 * i + 1] & 0x3ffU) : 0;
		u32 cd0 = job->col_distance[2 * i] & 0x3ffU;
		u32 cd1 = (2 * i + 1 < GK_AVS2_REFS) ?
			  (job->col_distance[2 * i + 1] & 0x3ffU) : 0;
		u32 r0 = job->reciprocal[2 * i] & 0x7fffU;
		u32 r1 = (2 * i + 1 < GK_AVS2_REFS) ?
			 (job->reciprocal[2 * i + 1] & 0x7fffU) : 0;
		u32 cr0 = job->col_reciprocal[2 * i] & 0x7fffU;
		u32 cr1 = (2 * i + 1 < GK_AVS2_REFS) ?
			  (job->col_reciprocal[2 * i + 1] & 0x7fffU) : 0;

		pic[0x40 + i] = cpu_to_le32(d0 | (d1 << 16));
		pic[0x44 + i] = cpu_to_le32(cd0 | (cd1 << 16));
		pic[0x48 + i] = cpu_to_le32(r0 | (r1 << 16));
		pic[0x4c + i] = cpu_to_le32(cr0 | (cr1 << 16));
	}

	val = (((u32)p->wq_shift & 3U) << 9) |
	      ((u32)gk_avs2_tool(s, GK_AVS2_PMVR) << 8) |
	      ((u32)p->scene_reference << 7);
	for (i = 0; i < GK_AVS2_REFS; i++)
		val |= ((u32)job->col_top_field[i] & 1U) << i;
	pic[0x59] = cpu_to_le32(val);

	for (i = 0; i < 4; i++) {
		pic[0x5a + i * 2] = cpu_to_le32(p->wq4[i] |
						((u32)p->wq4[i + 8] << 8));
		pic[0x5b + i * 2] = cpu_to_le32(p->wq4[i + 4] |
						((u32)p->wq4[i + 12] << 8));
	}
	for (i = 0; i < 8; i++) {
		pic[0x62 + i * 4] = cpu_to_le32(p->wq8[i] |
						((u32)p->wq8[i + 16] << 8));
		pic[0x63 + i * 4] = cpu_to_le32(p->wq8[i + 32] |
						((u32)p->wq8[i + 48] << 8));
		pic[0x64 + i * 4] = cpu_to_le32(p->wq8[i + 8] |
						((u32)p->wq8[i + 24] << 8));
		pic[0x65 + i * 4] = cpu_to_le32(p->wq8[i + 40] |
						((u32)p->wq8[i + 56] << 8));
		pic[0x82 + i * 4] = cpu_to_le32(p->wq8[i] |
						((u32)p->wq8[i + 8] << 8));
		pic[0x83 + i * 4] = cpu_to_le32(p->wq8[i + 16] |
						((u32)p->wq8[i + 24] << 8));
		pic[0x84 + i * 4] = cpu_to_le32(p->wq8[i + 32] |
						((u32)p->wq8[i + 40] << 8));
		pic[0x85 + i * 4] = cpu_to_le32(p->wq8[i + 48] |
						((u32)p->wq8[i + 56] << 8));
	}
	memcpy(&pic[0xc0], &pic[0x5a], 0x120);
}

static int gk_avs2_fill_slice_msgs(struct gk_vdec_ctx *ctx,
				   const struct gk_avs2_au *au,
				   u32 lcu_w, u32 lcu_h)
{
	u32 total_lcus = lcu_w * lcu_h;
	dma_addr_t down_dma = ctx->down_msg.dma;
	void *down = ctx->down_msg.cpu;
	unsigned int i;

	for (i = 0; i < au->slice_count; i++) {
		const struct gk_avs2_slice *sl = &au->slice[i];
		__le32 *sm = down + GK_VDEC_DOWN_SLICE_OFF +
			     i * GK_AVS2_SLICE_MSG_SIZE;
		u32 end_lcu = (i + 1U < au->slice_count) ?
			      (au->slice[i + 1U].first_lcu - 1U) :
			      (total_lcus - 1U);
		u32 end_x = end_lcu % lcu_w;
		u32 end_y = end_lcu / lcu_w;
		dma_addr_t next_dma = (i + 1U < au->slice_count) ?
			(down_dma + GK_VDEC_DOWN_SLICE_OFF +
			 (i + 1U) * GK_AVS2_SLICE_MSG_SIZE) : 0;

		if (sl->offset > au->size || sl->size < 3 ||
		    sl->size > au->size - sl->offset ||
		    sl->offset > U32_MAX - 3 ||
		    sl->size - 3 > U32_MAX / 8 ||
		    sl->x >= lcu_w || sl->y >= lcu_h ||
		    sl->first_lcu != sl->y * lcu_w + sl->x ||
		    end_lcu < sl->first_lcu)
			return -EINVAL;

		memset(sm, 0, GK_AVS2_SLICE_MSG_SIZE);
		sm[0] = cpu_to_le32((sl->offset + 3U) >> 4);
		sm[1] = cpu_to_le32(((sl->offset + 3U) & 15U) << 3);
		sm[2] = cpu_to_le32((sl->size - 3U) * 8U);
		sm[7] = cpu_to_le32(sl->first_lcu & 0x3ffffU);
		sm[8] = cpu_to_le32((sl->x & 0x1ffU) | ((sl->y & 0x1ffU) << 16));
		sm[9] = cpu_to_le32(end_lcu & 0x3ffffU);
		sm[62] = cpu_to_le32((end_x & 0x3ffU) | ((end_y & 0x3ffU) << 16));
		sm[63] = cpu_to_le32(lower_32_bits(next_dma) >> 4);
	}
	return 0;
}

static int gk_avs2_build_hw_msg(struct gk_vdec_ctx *ctx,
				struct gk_vdec_avs2 *avs,
				const struct gk_avs2_job *job,
				bool linear_en)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	const struct gk_avs2_au *au = job->au;
	const struct gk_avs2_sequence *s = &au->sequence;
	struct gk_vdec_frame_buf *cur = &avs->surface[job->slot];
	u32 lcu_w = DIV_ROUND_UP(s->width, 1U << s->lcu_log2);
	u32 lcu_h = DIV_ROUND_UP(s->height, 1U << s->lcu_log2);
	u32 total_lcus = lcu_w * lcu_h;
	bool inner_ram = (s->width <= 4096U);
	void *down = ctx->down_msg.cpu;
	unsigned int i;
	int ret;

	if (!au->slice_count || au->slice_count > GK_AVS2_SLICES ||
	    !total_lcus || (ctx->bitstream.dma & 15) ||
	    (cur->recon.dma & 15) || (cur->pmv.dma & 15))
		return -EINVAL;

	gk_vdec_dma_sync_for_device(vdec, &cur->recon);
	for (i = 0; i < job->ref_count; i++) {
		struct gk_vdec_frame_buf *rf = &avs->surface[job->ref[i]];

		cur->decode_error |= rf->decode_error;

		if (!rf->recon_valid || (rf->recon.dma & 15) || (rf->pmv.dma & 15))
			return -EINVAL;
		gk_vdec_dma_sync_for_device(vdec, &rf->recon);
	}

	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	gk_avs2_fill_pub_core_msg(ctx, avs, job, cur, linear_en, inner_ram,
				  lcu_w, lcu_h);
	gk_avs2_fill_pic_msg(avs, job, cur, down + GK_VDEC_DOWN_PIC_OFF,
			     lcu_w, lcu_h);
	ret = gk_avs2_fill_slice_msgs(ctx, au, lcu_w, lcu_h);
	if (ret)
		return ret;

	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = total_lcus;
	/* Standalone per-field surface spans all lcu_w * lcu_h LCUs (non-woven). */
	gk_vdec_set_job_repair(ctx, cur,
			       job->ref_count ? &avs->surface[job->ref[0]] : NULL,
			       lcu_w, lcu_h, s->lcu_log2, 0U);
	return 0;
}

static int gk_avs2_check_report(struct gk_vdec_ctx *ctx,
				const struct gk_vdec_hw_result *res)
{
	u32 reports = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 expected_last = ctx->job_total_units ? ctx->job_total_units - 1U : 0;
	u32 i;
	bool covered = false;

	for (i = 0; i < reports; i++) {
		u32 off = GK_VDEC_DOWN_REPORT_OFF + i * 16U;
		u32 w2 = gk_vdec_down_get(ctx->down_msg.cpu, off + 8U);
		u32 end = w2 & 0xfffffU;

		if (end >= expected_last)
			covered = true;
	}
	if (!covered && reports) {
		dev_dbg(ctx->vdec->dev,
			"AVS2 UP reports=%u did not reach last LCU %u\n",
			reports, expected_last);
	}
	return 0;
}

/* ---------- V4L2 Stateful M2M Lifecycle ---------- */

int gk_vdec_avs2_alloc(struct gk_vdec_ctx *ctx)
{
	if (ctx->avs2)
		return 0;

	ctx->avs2 = kzalloc(sizeof(*ctx->avs2), GFP_KERNEL);
	if (!ctx->avs2)
		return -ENOMEM;

	mutex_init(&ctx->avs2->lock);
	gk_vdec_sf_init(&ctx->avs2->sf, 8U, false, true);
	gk_avs2_dpb_init(&ctx->avs2->dpb);
	return 0;
}

void gk_vdec_avs2_free(struct gk_vdec_ctx *ctx)
{
	if (!ctx->avs2)
		return;
	gk_avs2_free_all_surfaces(ctx, ctx->avs2);
	kfree(ctx->avs2);
	ctx->avs2 = NULL;
}

static void gk_avs2_on_clear_seq(struct gk_vdec_ctx *ctx, void *priv)
{
	struct gk_vdec_avs2 *avs = priv;

	avs->dpb.sequence_valid = false;
	avs->dpb.first_field = V4L2_FIELD_NONE;
}

u8 gk_vdec_avs2_bit_depth(struct gk_vdec_ctx *ctx)
{
	const struct gk_vdec_avs2 *avs = ctx->avs2;

	guard(spinlock_irqsave)(&ctx->state_lock);
	if (!avs || !avs->sf.seq_valid)
		return 0;
	return avs->sf.ten_bit ? 10 : 8;
}

void gk_vdec_avs2_try_cap_fmt(struct gk_vdec_ctx *ctx,
			      struct v4l2_pix_format *pix)
{
	gk_vdec_sf_try_cap_fmt(ctx, ctx->avs2 ? &ctx->avs2->sf : NULL, pix);
}

void gk_vdec_avs2_s_cap_fmt(struct gk_vdec_ctx *ctx,
			    struct v4l2_pix_format *pix)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;

	gk_vdec_sf_s_cap_fmt(ctx, avs ? &avs->sf : NULL,
			     avs ? &avs->lock : NULL, pix,
			     gk_avs2_on_clear_seq, avs);
}

bool gk_vdec_avs2_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h)
{
	return gk_vdec_sf_get_display_size(ctx,
					   ctx->avs2 ? &ctx->avs2->sf : NULL,
					   w, h);
}

int gk_vdec_avs2_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	int ret = 0;

	if (!avs)
		return 0;
	mutex_lock(&avs->lock);
	if (!output)
		ret = gk_vdec_sf_start_cap(ctx, &avs->sf);
	mutex_unlock(&avs->lock);
	return ret;
}

void gk_vdec_avs2_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	unsigned long flags;

	if (!avs)
		return;
	mutex_lock(&avs->lock);
	if (output) {
		gk_avs2_dpb_clear(&avs->dpb);
		avs->has_pending_seq = false;
		spin_lock_irqsave(&ctx->state_lock, flags);
		avs->au_valid = false;
		avs->output_valid = false;
		avs->source_change = false;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		gk_vdec_sf_stop_out(ctx, &avs->sf);
	} else {
		avs->dpb.first_field = V4L2_FIELD_NONE;
		gk_vdec_sf_stop_cap(ctx, &avs->sf);
	}
	mutex_unlock(&avs->lock);
}

int gk_vdec_avs2_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	bool has_frame;

	if (!avs)
		return 0;
	guard(spinlock_irqsave)(&ctx->state_lock);
	has_frame = avs->output_valid;
	if (avs->sf.stop == GK_STOP_DRAINING)
		has_frame |= gk_avs2_has_pending_output(&avs->dpb);
	return gk_vdec_sf_job_ready_locked(ctx, &avs->sf, avs->au_valid, has_frame);
}

static void gk_avs2_on_geom_change(struct gk_vdec_ctx *ctx, void *priv,
				   const struct gk_vdec_sf_geom_res *res)
{
	struct gk_vdec_avs2 *avs = priv;

	if (res->reconf)
		gk_avs2_free_all_surfaces(ctx, avs);
}

static void gk_avs2_apply_seq_format(struct gk_vdec_ctx *ctx,
				      struct vb2_v4l2_buffer *last)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	const struct gk_avs2_sequence *seq = &avs->dpb.sequence;
	struct gk_vdec_sf_geom geom = {
		.coded_width = seq->width,
		.coded_height = seq->height,
		.display_width = seq->display_width,
		.display_height = seq->display_height,
		.src_width = seq->width,
		.src_height = seq->height,
		.ten_bit = seq->bit_depth == 10,
		.field = seq->field_coded ? V4L2_FIELD_ALTERNATE :
			 seq->progressive ? V4L2_FIELD_NONE : V4L2_FIELD_INTERLACED,
	};

	avs->source_change = false;
	gk_vdec_sf_apply_geometry(ctx, &avs->sf, &geom,
				  gk_avs2_on_geom_change, avs, last);
}

static void gk_avs2_commit_pending_seq(struct gk_vdec_ctx *ctx,
				      struct vb2_v4l2_buffer *last)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;

	if (!avs->has_pending_seq)
		return;
	avs->dpb.sequence = avs->pending_sequence;
	avs->dpb.sequence_valid = true;
	avs->has_pending_seq = false;
	gk_avs2_apply_seq_format(ctx, last);
}

static int gk_avs2_parse_source(struct gk_vdec_ctx *ctx,
				struct vb2_v4l2_buffer *src)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	u32 used = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 offset = src->vb2_buf.planes[0].data_offset;
	u8 *data;
	int ret;

	if (offset > used || used - offset > GK_VDEC_MAX_BITSTREAM - SZ_4K)
		return -EINVAL;
	used -= offset;
	if (!used) {
		gk_vdec_sf_start_eos(ctx, &avs->sf);
		return 0;
	}
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;

	ret = gk_vdec_ensure_bitstream(ctx, used + SZ_4K, 0);
	if (ret)
		return ret;
	ret = gk_vdec_vb2_begin_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, data + offset, used);
	gk_vdec_vb2_end_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	memset(ctx->bitstream.cpu + used, 0, SZ_4K);

	ret = gk_avs2_parse_au(&avs->dpb, ctx->bitstream.cpu, used, &avs->au);
	if (ret < 0)
		return ret;

	/* OUTPUT seek retains the sequence, but may invalidate its CAPTURE layout. */
	if (avs->au.sequence_present || (avs->au.picture_present && !avs->sf.format_reported)) {
		const struct gk_avs2_sequence *seq = &avs->au.sequence;
		bool seq_10bit = seq->bit_depth == 10;
		bool fmt_changed = gk_vdec_sf_needs_reconf(
			ctx, &avs->sf, seq->width, seq->height,
			seq->display_width, seq->display_height, seq_10bit);
		unsigned long flags;

		if (gk_avs2_has_pending_output(&avs->dpb) &&
		    (fmt_changed || avs->au.reset_before)) {
			avs->pending_sequence = *seq;
			avs->has_pending_seq = true;
			if (fmt_changed)
				avs->source_change = true;
			spin_lock_irqsave(&ctx->state_lock, flags);
			avs->sf.reorder = true;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		} else {
			if (fmt_changed || avs->au.reset_before)
				gk_avs2_dpb_clear(&avs->dpb);
			avs->dpb.sequence = *seq;
			avs->dpb.sequence_valid = true;
			avs->has_pending_seq = false;
			gk_avs2_apply_seq_format(ctx, NULL);
		}
	}
	if (ret) {
		unsigned long flags;

		if (avs->au.reset_before &&
		    !gk_avs2_has_pending_output(&avs->dpb))
			gk_avs2_dpb_clear(&avs->dpb);
		spin_lock_irqsave(&ctx->state_lock, flags);
		avs->au_valid = true;
		if (avs->au.reset_before &&
		    gk_avs2_has_pending_output(&avs->dpb)) {
			avs->sf.reorder = true;
		}
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	} else if (avs->au.sequence_end || avs->au.video_edit) {
		unsigned long flags;

		if (gk_avs2_has_pending_output(&avs->dpb)) {
			spin_lock_irqsave(&ctx->state_lock, flags);
			avs->sf.reorder = true;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		} else {
			gk_avs2_dpb_clear(&avs->dpb);
		}
	}
	return ret;
}

static bool gk_avs2_end_drain(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *last)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;

	if (avs->sf.reorder)
		gk_avs2_dpb_clear(&avs->dpb);
	avs->dpb.first_field = V4L2_FIELD_NONE;
	if (avs->has_pending_seq)
		gk_avs2_commit_pending_seq(ctx, last);
	else if (avs->source_change)
		gk_avs2_apply_seq_format(ctx, last);
	return gk_vdec_sf_end_drain(ctx, &avs->sf, last);
}

static void gk_avs2_emit(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	struct gk_avs2_dpb *dpb = &avs->dpb;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	struct gk_vdec_frame_buf *surface;
	bool decode_err;
	int pret;

	if (!dst || !avs->output_valid)
		return;

	surface = &avs->surface[avs->output.slot];
	decode_err = surface->decode_error;
	dst = v4l2_m2m_dst_buf_remove(m2m);
	pret = gk_vdec_present_frame(ctx, surface, dst);
	if (pret) {
		dst->flags |= V4L2_BUF_FLAG_ERROR;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	}
	dst->vb2_buf.timestamp = avs->output.timestamp;
	dst->field = !avs->output.structure ?
		(avs->output.top_field ? V4L2_FIELD_TOP : V4L2_FIELD_BOTTOM) :
		avs->output.progressive ? V4L2_FIELD_NONE :
		(avs->output.top_first ? V4L2_FIELD_INTERLACED_TB :
		 V4L2_FIELD_INTERLACED_BT);
	/* Opposite fields in display order share one frame sequence. */
	if (!avs->output.structure && V4L2_FIELD_HAS_T_OR_B(dpb->first_field) &&
	    dpb->first_field != dst->field) {
		dst->sequence = dpb->field_seq;
		dpb->first_field = V4L2_FIELD_NONE;
	} else {
		dst->sequence = ctx->dst_seq++;
		dpb->first_field = avs->output.structure ? V4L2_FIELD_NONE : dst->field;
		dpb->field_seq = dst->sequence;
	}
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME);
	dst->flags |= avs->output.type == GK_AVS2_I ? V4L2_BUF_FLAG_KEYFRAME :
		      avs->output.type == GK_AVS2_B ? V4L2_BUF_FLAG_BFRAME :
		      V4L2_BUF_FLAG_PFRAME;

	{
		unsigned long flags;
		bool next_out = gk_avs2_next_output(&avs->dpb, gk_vdec_sf_draining(&avs->sf),
						    &avs->output) > 0;

		spin_lock_irqsave(&ctx->state_lock, flags);
		avs->output_valid = next_out;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	gk_vdec_sf_finish_dst(ctx, dst, pret || decode_err,
			      gk_vdec_sf_draining(&avs->sf) && !avs->output_valid &&
			      gk_avs2_end_drain(ctx, dst));
}

void gk_vdec_avs2_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_avs2 *avs = ctx->avs2;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct gk_vdec_hw_result res;
	bool prepared = false;
	bool seq_prog, hfbc_en, linear_en, ten_bit;
	u16 busy;
	unsigned int slot;
	int ret = 0;

	if (!avs) {
		v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
		return;
	}

	mutex_lock(&avs->lock);
	if (avs->output_valid) {
		gk_avs2_emit(ctx);
		goto finish;
	}
	if (gk_vdec_sf_draining(&avs->sf)) {
		unsigned long flags;
		bool next_out = gk_avs2_next_output(&avs->dpb, true,
						    &avs->output) > 0;

		spin_lock_irqsave(&ctx->state_lock, flags);
		avs->output_valid = next_out;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		if (avs->output_valid) {
			gk_avs2_emit(ctx);
			goto finish;
		}
		gk_avs2_end_drain(ctx, NULL);
		goto finish;
	}
	if (!src)
		goto finish;
	if (!avs->au_valid) {
		ret = gk_avs2_parse_source(ctx, src);
		if (ret <= 0)
			goto source_done;
	}
	if (gk_vdec_sf_draining(&avs->sf) || !gk_vdec_sf_capture_ready(ctx, &avs->sf))
		goto finish;

	ten_bit = (avs->au.sequence.bit_depth == 10);
	if (!ten_bit && gk_vdec_sf_is_10bit_pixfmt(ctx->dst_fmt.pixelformat)) {
		ret = -EINVAL;
		goto source_done;
	}
	seq_prog = avs->au.sequence.progressive && !avs->au.sequence.field_coded;
	hfbc_en = gk_vdec_want_hfbc(ctx, avs->au.sequence.width,
				    avs->au.sequence.height, seq_prog);
	linear_en = gk_vdec_want_linear(ctx, avs->au.sequence.width,
					avs->au.sequence.height, ten_bit,
					seq_prog, hfbc_en);

	busy = gk_avs2_busy_slots(&avs->dpb);
	for (slot = 0; slot < GK_AVS2_SLOTS; slot++)
		if (!(busy & BIT(slot)))
			break;
	if (slot == GK_AVS2_SLOTS)
		slot = 0; /* prepare_job can still reuse an existing GB slot */

	ret = gk_avs2_prepare_job(&avs->dpb, &avs->au, slot,
				  src->vb2_buf.timestamp, &avs->job);
	if (ret == -EPIPE) {
		unsigned long flags;

		spin_lock_irqsave(&ctx->state_lock, flags);
		avs->sf.reorder = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		goto finish;
	}
	if (ret)
		goto source_done;
	prepared = true;

	if (avs->job.ref_count > 0) {
		const struct gk_vdec_frame_buf *ref0 = NULL;
		unsigned int j;

		for (j = 0; j < avs->job.ref_count; j++) {
			const struct gk_vdec_frame_buf *ref =
				&avs->surface[avs->job.ref[j]];

			if (!ref->recon_valid ||
			    ref->width != avs->au.sequence.width ||
			    ref->height != avs->au.sequence.height ||
			    ref->ten_bit != ten_bit) {
				ret = -EINVAL;
				goto source_done;
			}
			if (!ref0) {
				ref0 = ref;
			} else if (ref->hfbc != ref0->hfbc ||
				   ref->linear != ref0->linear) {
				ret = -EINVAL;
				goto source_done;
			}
		}
		if (ref0) {
			hfbc_en = ref0->hfbc;
			linear_en = ref0->linear;
			if (hfbc_en &&
			    !gk_vdec_can_hfbc(ctx, avs->au.sequence.width,
					      avs->au.sequence.height,
					      seq_prog)) {
				ret = -EINVAL;
				goto source_done;
			}
			if (linear_en && (hfbc_en || ten_bit || !seq_prog)) {
				ret = -EINVAL;
				goto source_done;
			}
		}
	}

	ret = gk_avs2_ensure_slot_buf(ctx, avs, avs->job.slot,
				      avs->au.sequence.width,
				      avs->au.sequence.height,
				      linear_en, ten_bit, hfbc_en);
	if (ret)
		goto source_done;
	if (avs->job.ref_count > 0) {
		const struct gk_vdec_frame_buf *cur = &avs->surface[avs->job.slot];
		unsigned int j;

		for (j = 0; j < avs->job.ref_count; j++) {
			const struct gk_vdec_frame_buf *ref =
				&avs->surface[avs->job.ref[j]];

			if (ref->pitch != cur->pitch ||
			    ref->y_bytes != cur->y_bytes ||
			    ref->y_bytes_2b != cur->y_bytes_2b ||
			    ref->stride_2b != cur->stride_2b ||
			    ref->offset_2b != cur->offset_2b) {
				ret = -EINVAL;
				goto source_done;
			}
		}
	}

	ret = gk_avs2_build_hw_msg(ctx, avs, &avs->job, linear_en);
	if (ret)
		goto source_done;

	ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma, ctx->job_inner_ram, &res);
	if (!ret && res.needs_repair)
		ret = gk_vdec_mdma_repair(ctx, &res);
	else if (!ret)
		gk_avs2_check_report(ctx, &res);

source_done:
	if (ret)
		dev_err_ratelimited(vdec->dev, "AVS2 AU decode failed: %d\n", ret);
	if (prepared)
		gk_avs2_complete_job(&avs->dpb, &avs->job, !ret);
	if (ret || prepared) {
		bool seq_barrier = avs->au_valid && avs->au.end_after_pic;
		unsigned long flags;

		if (seq_barrier && !gk_avs2_has_pending_output(&avs->dpb))
			gk_avs2_dpb_clear(&avs->dpb);
		spin_lock_irqsave(&ctx->state_lock, flags);
		if (seq_barrier && gk_avs2_has_pending_output(&avs->dpb))
			avs->sf.reorder = true;
		avs->au_valid = false;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	if (src)
		gk_vdec_sf_finish_src(ctx, &avs->sf, src, ret);
	{
		unsigned long flags;
		bool next_out = gk_avs2_next_output(&avs->dpb, gk_vdec_sf_draining(&avs->sf),
						    &avs->output) > 0;

		spin_lock_irqsave(&ctx->state_lock, flags);
		avs->output_valid = next_out;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	if (avs->output_valid && gk_vdec_sf_capture_ready(ctx, &avs->sf))
		gk_avs2_emit(ctx);

finish:
	mutex_unlock(&avs->lock);
	v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
}

int gk_vdec_avs2_decoder_cmd(struct gk_vdec_ctx *ctx,
				struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;

	return gk_vdec_sf_decoder_cmd(ctx, avs ? &avs->sf : NULL,
				      avs ? &avs->lock : NULL, dc->cmd);
}

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C Stateful VP6 / VP6F decoder.
 *
 * Syntax, probability-model and 4KiB worker packing are the reviewed
 * CV200 implementation.  The launch-side message is the GK VDH VP6 wire
 * contract: PUB/PIC, MDMA/reference slots, and the common CORE geometry are
 * populated here; no VP6 register programming is duplicated in this file.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec-stateful.h"
#include "../histb-vdec-vp6.h"

#define GK_VP6_SLOTS		3U
#define GK_VP6_PREFIX		16U
#define GK_VP6_MAX_PACKET	(SZ_4M - 1U)

struct gk_vdec_vp6 {
	struct mutex lock;
	struct cv200_vp6_pending model[2];
	struct gk_vdec_dma_buf worker;
	struct gk_vdec_frame_buf surface[GK_VP6_SLOTS];
	struct gk_vdec_sf sf;
	unsigned int committed;
	s8 previous;
	s8 golden;
	s8 display_slot;
	bool have_model;
	bool staged;
	bool output_valid;
	bool bottom_up;
};

static void gk_vp6_free_surface(struct gk_vdec_ctx *ctx,
				struct gk_vdec_frame_buf *surface)
{
	gk_vdec_dma_free(ctx->vdec, &surface->recon);
	gk_vdec_dma_free(ctx->vdec, &surface->pmv);
	memset(surface, 0, sizeof(*surface));
	surface->apc_slot = GK_VDEC_APC_INVALID;
	surface->vp9_slot_id = GK_VDEC_APC_INVALID;
}

static void gk_vp6_free_surfaces(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_vp6 *vp6)
{
	unsigned int i;

	for (i = 0; i < GK_VP6_SLOTS; i++)
		gk_vp6_free_surface(ctx, &vp6->surface[i]);
	vp6->previous = -1;
	vp6->golden = -1;
	vp6->display_slot = -1;
	vp6->have_model = false;
}

static void gk_vp6_reset_state(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_vp6 *vp6)
{
	unsigned long flags;

	gk_vp6_free_surfaces(ctx, vp6);
	memset(vp6->model, 0, sizeof(vp6->model));
	vp6->committed = 0;
	vp6->bottom_up = false;
	spin_lock_irqsave(&ctx->state_lock, flags);
	vp6->staged = false;
	vp6->output_valid = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

static int gk_vp6_ensure_surface(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_vp6 *vp6, unsigned int slot,
				  u32 coded_width, u32 coded_height,
				  u32 display_width, u32 display_height)
{
	struct gk_vdec_frame_buf *surface = &vp6->surface[slot];
	u32 pitch = gk_vdec_vdh_pitch(coded_width);
	u32 padded_h = ALIGN(coded_height, 64U);
	u32 y_bytes;
	size_t recon_size;
	int ret;

	if (check_mul_overflow(pitch, padded_h, &y_bytes) ||
	    check_add_overflow((size_t)y_bytes * 3U / 2U, (size_t)0x420U,
			       &recon_size))
		return -EOVERFLOW;
	if (surface->recon_valid && surface->width == display_width &&
	    surface->height == display_height && surface->pitch == pitch &&
	    surface->recon.size >= recon_size) {
		surface->decode_error = false;
		return 0;
	}

	gk_vp6_free_surface(ctx, surface);
	ret = gk_vdec_dma_alloc(ctx->vdec, &surface->recon, recon_size, true);
	if (ret)
		return ret;

	surface->width = display_width;
	surface->height = display_height;
	surface->pitch = pitch;
	surface->y_bytes = y_bytes;
	surface->stride_2b = 0;
	surface->offset_2b = 0;
	surface->y_bytes_2b = 0;
	surface->linear = false;
	surface->ten_bit = false;
	surface->direct_capture = false;
	surface->recon_valid = true;
	surface->monochrome = false;
	surface->decode_error = false;
	return 0;
}

static int gk_vp6_copy_source(struct gk_vdec_ctx *ctx,
			       struct vb2_v4l2_buffer *src, size_t *used)
{
	size_t payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	size_t offset = src->vb2_buf.planes[0].data_offset;
	const u8 *data;
	int ret;

	if (payload > vb2_plane_size(&src->vb2_buf, 0) ||
	    offset > payload || payload - offset > GK_VP6_MAX_PACKET ||
	    payload - offset > GK_VDEC_MAX_BITSTREAM - GK_VP6_PREFIX -
			    GK_VDEC_STREAM_GUARD)
		return -EINVAL;
	*used = payload - offset;
	if (!*used)
		return 0;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;
	ret = gk_vdec_vb2_begin_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	/*
	 * Factory stm_raw_adjust_vp6a (0x0069ab60): FLV/FFmpeg VP6A packets
	 * begin with a 24-bit big-endian alpha_offset followed by the YUV
	 * VP6F frame and the trailing alpha VP6F plane. Strip the 3-byte
	 * header and clamp to the YUV payload for VDH decode.
	 */
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A) {
		u32 alpha_off;

		if (*used <= 3U) {
			gk_vdec_vb2_end_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
			return -EINVAL;
		}
		alpha_off = ((u32)data[offset] << 16) |
			    ((u32)data[offset + 1] << 8) |
			    ((u32)data[offset + 2]);
		offset += 3U;
		*used -= 3U;
		if (alpha_off > 0U && alpha_off <= *used)
			*used = alpha_off;
	}
	ret = gk_vdec_ensure_bitstream(ctx, GK_VP6_PREFIX + *used +
				      GK_VDEC_STREAM_GUARD, 0);
	if (ret) {
		gk_vdec_vb2_end_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
		return ret;
	}
	memset(ctx->bitstream.cpu, 0, GK_VP6_PREFIX);
	memcpy(ctx->bitstream.cpu + GK_VP6_PREFIX, data + offset, *used);
	gk_vdec_vb2_end_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	memset(ctx->bitstream.cpu + GK_VP6_PREFIX + *used, 0,
	       GK_VDEC_STREAM_GUARD);
	return 0;
}

static int gk_vp6_stage(struct gk_vdec_ctx *ctx, struct gk_vdec_vp6 *vp6,
			struct vb2_v4l2_buffer *src)
{
	struct cv200_vp6_pending *pending = &vp6->model[vp6->committed ^ 1U];
	const struct cv200_vp6_model *previous = vp6->have_model ?
		&vp6->model[vp6->committed].model : NULL;
	size_t used;
	int ret;

	ret = gk_vp6_copy_source(ctx, src, &used);
	if (ret)
		return ret;
	if (!used) {
		gk_vdec_sf_start_eos(ctx, &vp6->sf);
		return 0;
	}
	ret = cv200_vp6_prepare(ctx->bitstream.cpu + GK_VP6_PREFIX, used,
				previous, pending, vp6->worker.cpu);
	if (ret)
		return ret == -EPIPE ? -EINVAL : ret;
	if ((u32)pending->model.coded_cols * 16U > GK_VDEC_MAX_WIDTH ||
	    (u32)pending->model.coded_rows * 16U > GK_VDEC_MAX_HEIGHT ||
	    (u32)pending->model.coded_cols * 16U < GK_VDEC_MIN_WIDTH ||
	    (u32)pending->model.coded_rows * 16U < GK_VDEC_MIN_HEIGHT)
		return -EINVAL;
	if (!pending->model.display_cols ||
	    pending->model.display_cols > pending->model.coded_cols)
		pending->model.display_cols = pending->model.coded_cols;
	if (!pending->model.display_rows ||
	    pending->model.display_rows > pending->model.coded_rows)
		pending->model.display_rows = pending->model.coded_rows;
	{
		unsigned long flags;

		spin_lock_irqsave(&ctx->state_lock, flags);
		vp6->staged = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	return 1;
}

struct gk_vp6_geom_cb_ctx {
	struct gk_vdec_vp6 *vp6;
	u32 display_width;
	u32 display_height;
};

static void gk_vp6_on_geom_change(struct gk_vdec_ctx *ctx, void *priv,
				  const struct gk_vdec_sf_geom_res *res)
{
	struct gk_vp6_geom_cb_ctx *cb = priv;
	struct gk_vdec_vp6 *vp6 = cb->vp6;
	unsigned int i;

	if (res->coded_changed) {
		gk_vp6_free_surfaces(ctx, vp6);
	} else if (res->display_changed) {
		for (i = 0; i < GK_VP6_SLOTS; i++) {
			vp6->surface[i].width = cb->display_width;
			vp6->surface[i].height = cb->display_height;
		}
	}
}

static void gk_vp6_set_geometry(struct gk_vdec_ctx *ctx,
				struct gk_vdec_vp6 *vp6,
				const struct cv200_vp6_pending *pending)
{
	u32 coded_width = (u32)pending->model.coded_cols * 16U;
	u32 coded_height = (u32)pending->model.coded_rows * 16U;
	u32 display_width = min((u32)pending->model.display_cols * 16U,
				coded_width);
	u32 display_height = min((u32)pending->model.display_rows * 16U,
				 coded_height);
	struct gk_vdec_sf_geom geom = {
		.coded_width = coded_width,
		.coded_height = coded_height,
		.display_width = display_width,
		.display_height = display_height,
		.src_width = coded_width,
		.src_height = coded_height,
	};
	struct gk_vp6_geom_cb_ctx cb = {
		.vp6 = vp6,
		.display_width = display_width,
		.display_height = display_height,
	};

	gk_vdec_sf_apply_geometry(ctx, &vp6->sf, &geom,
				  gk_vp6_on_geom_change, &cb, NULL);
}

static void gk_vp6_write_common(struct gk_vdec_ctx *ctx,
				struct gk_vdec_vp6 *vp6,
				const struct cv200_vp6_pending *pending,
				unsigned int slot)
{
	const struct cv200_vp6_model *model = &pending->model;
	const struct cv200_vp6_picture *pic = &pending->picture;
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *cur = &vp6->surface[slot];
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t stream = ctx->bitstream.dma + GK_VP6_PREFIX;
	dma_addr_t packet = stream;
	dma_addr_t cursor = packet + pic->cursor;
	dma_addr_t aligned = round_down(cursor, 16);
	dma_addr_t coeff = packet + pic->first_end;
	dma_addr_t stream_base = aligned - 16;
	dma_addr_t recon = cur->recon.dma;
	dma_addr_t golden = vp6->golden < 0 ? recon :
		vp6->surface[vp6->golden].recon.dma;
	dma_addr_t previous = vp6->previous < 0 ? recon :
		vp6->surface[vp6->previous].recon.dma;
	void *down = ctx->down_msg.cpu;
	__le32 *pic_msg = down + GK_VDEC_DOWN_PIC_OFF;
	u32 pitch = cur->pitch;
	u32 y_bytes = cur->y_bytes;
	u32 coded_cols = model->coded_cols;
	u32 coded_rows = model->coded_rows;
	u32 coded_h = coded_rows * 16U;
	u32 total_mbs = coded_cols * coded_rows;
	u32 field_gap = pitch * (ALIGN(coded_h, 64U) - coded_h);
	u32 local = (u32)((cursor & 15) * 8);
	u32 rewind = pic->count + 8;
	unsigned int i;

	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));
	memset(down + GK_VDEC_DOWN_PIC_OFF, 0, 0x200U);
	/* Common GK PUB (hal_vp6_write_pub_msg). */
	gk_vdec_down_put(down, 0x08, 0x41000000U | ((total_mbs - 1U) & 0xfffffU));
	gk_vdec_down_put(down, 0x0c, 0x0000c00aU);
	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);
	gk_vdec_down_put(down, 0x20,
			 (gk_vdec_uv_order_override >= 0) ?
			 (u32)gk_vdec_uv_order_override : 1U);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, 0x54, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_PMV_OFF) >> 4);
	/* VP6 has context-level top banks, not a per-surface PMV. */
	gk_vdec_down_put(down, 0x5c, 0);
	gk_vdec_down_put(down, 0x60, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x78, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (coded_cols - 1U) |
					 ((coded_rows - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* Common CORE and the VP6 MDMA/slot planes. */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, 1U);
	for (i = 0; i < 16; i++) {
		dma_addr_t rdma = i == 0 ? previous : golden;

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma) >> 4);
	}
	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5c0 + i * 4, 0);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (coded_cols << 4) | (coded_rows << 20));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4, 0);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4, 0);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620, 0);

	/* VP6 PIC fields (hal_vp6_write_pic_msg). */
	pic_msg[0] = cpu_to_le32(!pic->key);
	pic_msg[1] = cpu_to_le32((coded_cols - 1U) |
				 ((coded_rows - 1U) << 16));
	pic_msg[2] = cpu_to_le32(model->version | ((u32)model->profile << 5) |
					 ((u32)pic->separated << 7) |
					 ((u32)pic->huffman << 8) |
					 ((u32)((model->deblock & 2U) >> 1) << 9));
	pic_msg[3] = cpu_to_le32(model->filter_selection |
					 ((u32)model->vector << 5) |
					 ((u32)model->variance << 8) |
					 ((u32)model->filter_mode << 18));
	pic_msg[4] = cpu_to_le32((pic->quant & 0xfU) |
					 ((u32)pic->dc_quant << 4) |
					 ((u32)pic->ac_quant << 12));
	pic_msg[8] = cpu_to_le32(pic->value);
	pic_msg[9] = cpu_to_le32(pic->range | ((u32)pic->count << 16));
	pic_msg[16] = cpu_to_le32(pic->first_bits |
					 (((local + 128U - rewind) & 127U) << 25));
	pic_msg[17] = cpu_to_le32(local < rewind ? 0U : 1U);
	if (pic->second_bits) {
		pic_msg[20] = cpu_to_le32(pic->second_bits |
					 (((u32)coeff & 15U) << 28));
		pic_msg[21] = cpu_to_le32(lower_32_bits(round_down(coeff, 16) -
							stream_base) >> 4);
	}
	pic_msg[32] = cpu_to_le32(lower_32_bits(recon) >> 4);
	pic_msg[34] = cpu_to_le32(lower_32_bits(golden) >> 4);
	pic_msg[35] = cpu_to_le32(lower_32_bits(previous) >> 4);
	pic_msg[39] = cpu_to_le32(lower_32_bits(vp6->worker.dma) >> 4);
}

static int gk_vp6_check_report(struct gk_vdec_ctx *ctx,
				const struct gk_vdec_hw_result *res)
{
	const __le32 *report = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 covered = 0;
	unsigned int i;

	if (!count)
		return -EIO;
	for (i = 0; i < count; i++) {
		u32 status = le32_to_cpu(report[i * 4U]);
		u32 start = le32_to_cpu(report[i * 4U + 1U]) & U16_MAX;
		u32 end = le32_to_cpu(report[i * 4U + 2U]) & U16_MAX;

		if ((status & U16_MAX) || start != covered || end < start ||
		    end >= ctx->job_total_units)
			return -EIO;
		covered = end + 1U;
	}
	return covered == ctx->job_total_units ? 0 : -EIO;
}

static int gk_vp6_flip_capture(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *surface,
			       struct vb2_v4l2_buffer *dst)
{
	u8 *base = vb2_plane_vaddr(&dst->vb2_buf, 0);
	u32 stride = ctx->dst_fmt.bytesperline;
	u32 height = min(surface->height, ctx->dst_fmt.height);
	u32 chroma_height = DIV_ROUND_UP(height, 2U);
	size_t needed = (size_t)stride * (ctx->dst_fmt.height + chroma_height);
	u32 y, x;

	if (!base || !stride || !height ||
	    vb2_plane_size(&dst->vb2_buf, 0) < needed)
		return -EFAULT;
	if (gk_vdec_vb2_begin_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL))
		return -EIO;
	for (y = 0; y < height / 2U; y++) {
		u8 *top = base + (size_t)y * stride;
		u8 *bottom = base + (size_t)(height - 1U - y) * stride;

		for (x = 0; x < stride; x++)
			swap(top[x], bottom[x]);
	}
	base += (size_t)stride * ctx->dst_fmt.height;
	for (y = 0; y < chroma_height / 2U; y++) {
		u8 *top = base + (size_t)y * stride;
		u8 *bottom = base + (size_t)(chroma_height - 1U - y) * stride;

		for (x = 0; x < stride; x++)
			swap(top[x], bottom[x]);
	}
	gk_vdec_vb2_end_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL);
	return 0;
}

static void gk_vp6_emit(struct gk_vdec_ctx *ctx, struct gk_vdec_vp6 *vp6)
{
	struct vb2_v4l2_buffer *dst;
	struct gk_vdec_frame_buf *surface;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int pret;

	dst = v4l2_m2m_next_dst_buf(m2m);
	if (!dst || !vp6->output_valid || vp6->display_slot < 0)
		return;
	surface = &vp6->surface[vp6->display_slot];
	dst = v4l2_m2m_dst_buf_remove(m2m);
	pret = gk_vdec_present_frame(ctx, surface, dst);
	if (!pret && vp6->bottom_up)
		pret = gk_vp6_flip_capture(ctx, surface, dst);
	if (pret) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->flags |= V4L2_BUF_FLAG_ERROR;
	}
	dst->vb2_buf.timestamp = surface->ref_ts;
	dst->sequence = ctx->dst_seq++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	dst->flags |= vp6->model[vp6->committed].picture.key ?
		V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	{
		unsigned long flags;

		spin_lock_irqsave(&ctx->state_lock, flags);
		vp6->output_valid = false;
		vp6->display_slot = -1;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	gk_vdec_sf_finish_dst(ctx, dst, pret || surface->decode_error,
			      gk_vdec_sf_end_drain(ctx, &vp6->sf, dst));
}

int gk_vdec_vp6_alloc(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6;
	int ret;

	if (ctx->vp6)
		return 0;
	vp6 = kzalloc(sizeof(*vp6), GFP_KERNEL);
	if (!vp6)
		return -ENOMEM;
	mutex_init(&vp6->lock);
	gk_vdec_sf_init(&vp6->sf, 16U, true, false);
	vp6->previous = -1;
	vp6->golden = -1;
	vp6->display_slot = -1;
	vp6->bottom_up = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6;
	ctx->vp6 = vp6;
	ret = gk_vdec_dma_alloc(ctx->vdec, &vp6->worker,
				CV200_VP6_WORKER_SIZE, false);
	if (ret) {
		gk_vdec_vp6_free(ctx);
		return ret;
	}
	return 0;
}

void gk_vdec_vp6_free(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	if (!vp6)
		return;
	gk_vp6_free_surfaces(ctx, vp6);
	gk_vdec_dma_free(ctx->vdec, &vp6->worker);
	kfree(vp6);
	ctx->vp6 = NULL;
}

void gk_vdec_vp6_try_cap_fmt(struct gk_vdec_ctx *ctx,
			     struct v4l2_pix_format *pix)
{
	gk_vdec_sf_try_cap_fmt(ctx, ctx->vp6 ? &ctx->vp6->sf : NULL, pix);
}

void gk_vdec_vp6_s_cap_fmt(struct gk_vdec_ctx *ctx,
			   struct v4l2_pix_format *pix)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	gk_vdec_sf_s_cap_fmt(ctx, vp6 ? &vp6->sf : NULL,
			     vp6 ? &vp6->lock : NULL, pix, NULL, NULL);
}

bool gk_vdec_vp6_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h)
{
	return gk_vdec_sf_get_display_size(ctx,
					   ctx->vp6 ? &ctx->vp6->sf : NULL,
					   w, h);
}

int gk_vdec_vp6_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;
	int ret = 0;

	if (!vp6)
		return 0;
	mutex_lock(&vp6->lock);
	if (output)
		vp6->bottom_up = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6;
	else
		ret = gk_vdec_sf_start_cap(ctx, &vp6->sf);
	mutex_unlock(&vp6->lock);
	return ret;
}

void gk_vdec_vp6_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	if (!vp6)
		return;
	mutex_lock(&vp6->lock);
	if (output) {
		gk_vp6_reset_state(ctx, vp6);
		gk_vdec_sf_stop_out(ctx, &vp6->sf);
	} else {
		gk_vdec_sf_stop_cap(ctx, &vp6->sf);
	}
	mutex_unlock(&vp6->lock);
}

int gk_vdec_vp6_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	if (!vp6)
		return 0;
	guard(spinlock_irqsave)(&ctx->state_lock);
	return gk_vdec_sf_job_ready_locked(ctx, &vp6->sf, vp6->staged, vp6->output_valid);
}

void gk_vdec_vp6_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct gk_vdec_hw_result res;
	struct vb2_v4l2_buffer *src;
	const struct cv200_vp6_pending *pending;
	unsigned long flags;
	unsigned int slot;
	bool prepared = false;
	int ret = 0;

	if (!vp6) {
		v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
		return;
	}
	mutex_lock(&vp6->lock);
	if (vp6->output_valid) {
		gk_vp6_emit(ctx, vp6);
		goto finish;
	}
	if (gk_vdec_sf_draining(&vp6->sf)) {
		gk_vdec_sf_end_drain(ctx, &vp6->sf, NULL);
		goto finish;
	}
	src = v4l2_m2m_next_src_buf(m2m);
	if (!src)
		goto finish;
	if (!vp6->staged) {
		ret = gk_vp6_stage(ctx, vp6, src);
		if (ret <= 0)
			goto source_done;
		pending = &vp6->model[vp6->committed ^ 1U];
		gk_vp6_set_geometry(ctx, vp6, pending);
	}
	if (!gk_vdec_sf_capture_ready(ctx, &vp6->sf))
		goto finish;
	pending = &vp6->model[vp6->committed ^ 1U];
	for (slot = 0; slot < GK_VP6_SLOTS; slot++)
		if ((s8)slot != vp6->previous && (s8)slot != vp6->golden &&
		    (s8)slot != vp6->display_slot)
			break;
	if (slot == GK_VP6_SLOTS) {
		ret = -EBUSY;
		goto source_done;
	}
	ret = gk_vp6_ensure_surface(ctx, vp6, slot, vp6->sf.coded_width,
				    vp6->sf.coded_height,
				    vp6->sf.display_width,
				    vp6->sf.display_height);
	if (ret)
		goto source_done;
	if (!pending->picture.key)
		vp6->surface[slot].decode_error =
			(vp6->previous >= 0 && vp6->surface[vp6->previous].decode_error) ||
			(vp6->golden >= 0 && vp6->surface[vp6->golden].decode_error);
	gk_vp6_write_common(ctx, vp6, pending, slot);
	gk_vdec_dma_sync_for_device(ctx->vdec, &vp6->surface[slot].recon);
	gk_vdec_dma_sync_for_device(ctx->vdec, &vp6->worker);
	ctx->job_inner_ram = false;
	ctx->job_total_units = (u32)pending->model.coded_cols *
			       pending->model.coded_rows;
	gk_vdec_set_job_repair(ctx, &vp6->surface[slot],
			       vp6->previous >= 0 ? &vp6->surface[vp6->previous] :
			       vp6->golden >= 0 ? &vp6->surface[vp6->golden] : NULL,
			       pending->model.coded_cols,
			       pending->model.coded_rows, 4U, 0U);
	ret = gk_vdec_hw_submit(ctx->vdec, ctx->down_msg.dma,
				ctx->job_inner_ram, &res);
	if (!ret && res.needs_repair)
		ret = gk_vdec_mdma_repair(ctx, &res);
	else if (!ret)
		ret = gk_vp6_check_report(ctx, &res);
	prepared = true;
source_done:
	if (!ret && prepared) {
		vp6->committed ^= 1U;
		vp6->have_model = true;
		vp6->previous = slot;
		if (pending->picture.golden_refresh)
			vp6->golden = slot;
		vp6->surface[slot].ref_ts = src->vb2_buf.timestamp;
		spin_lock_irqsave(&ctx->state_lock, flags);
		vp6->display_slot = slot;
		vp6->output_valid = true;
		vp6->staged = false;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	} else if (ret) {
		/* Pending syntax/model state is scratch; retain the last commit. */
		spin_lock_irqsave(&ctx->state_lock, flags);
		vp6->staged = false;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}
	if (src)
		gk_vdec_sf_finish_src(ctx, &vp6->sf, src, ret);
	if (vp6->output_valid && gk_vdec_sf_capture_ready(ctx, &vp6->sf))
		gk_vp6_emit(ctx, vp6);
finish:
	{
		struct gk_vdec_dev *vdec = ctx->vdec;

		mutex_unlock(&vp6->lock);
		v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
	}
}

int gk_vdec_vp6_decoder_cmd(struct gk_vdec_ctx *ctx,
				struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	return gk_vdec_sf_decoder_cmd(ctx, vp6 ? &vp6->sf : NULL,
				      vp6 ? &vp6->lock : NULL, dc->cmd);
}

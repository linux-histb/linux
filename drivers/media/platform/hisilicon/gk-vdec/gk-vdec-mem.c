// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDEC DMA/CMA buffer pool, reference lookup, and
 * frame detiling / VPSS / RESPIC presentation helpers.
 */

#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

/* ---------- DMA & frame buffer management ---------- */

int gk_vdec_dma_alloc(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf,
		      size_t size, bool noncoherent)
{
	memset(buf, 0, sizeof(*buf));
	if (!size)
		return -EINVAL;

	if (noncoherent)
		buf->cpu = dma_alloc_noncoherent(vdec->dev, size, &buf->dma,
						 DMA_BIDIRECTIONAL, GFP_KERNEL);
	else
		buf->cpu = dma_alloc_coherent(vdec->dev, size, &buf->dma, GFP_KERNEL);
	if (!buf->cpu)
		return -ENOMEM;

	if (!gk_vdec_dma_ok(buf->dma, size)) {
		dev_err(vdec->dev, "DMA allocation %pad+%#zx exceeds 2 GiB SMMU range\n",
			&buf->dma, size);
		buf->size = size;
		buf->noncoherent = noncoherent;
		gk_vdec_dma_free(vdec, buf);
		return -ERANGE;
	}

	buf->size = size;
	buf->noncoherent = noncoherent;
	return 0;
}

void gk_vdec_dma_free(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf)
{
	if (!buf->cpu)
		return;
	if (buf->noncoherent)
		dma_free_noncoherent(vdec->dev, buf->size, buf->cpu, buf->dma,
				     DMA_BIDIRECTIONAL);
	else
		dma_free_coherent(vdec->dev, buf->size, buf->cpu, buf->dma);
	memset(buf, 0, sizeof(*buf));
}

void gk_vdec_dma_sync_for_device(struct gk_vdec_dev *vdec,
				 struct gk_vdec_dma_buf *buf)
{
	if (buf->noncoherent && buf->cpu)
		dma_sync_single_for_device(vdec->dev, buf->dma, buf->size,
					   DMA_BIDIRECTIONAL);
}

void gk_vdec_dma_sync_for_cpu(struct gk_vdec_dev *vdec,
			      struct gk_vdec_dma_buf *buf)
{
	if (buf->noncoherent && buf->cpu)
		dma_sync_single_for_cpu(vdec->dev, buf->dma, buf->size,
					DMA_BIDIRECTIONAL);
}

int gk_vdec_ensure_bitstream(struct gk_vdec_ctx *ctx, size_t required,
			     size_t preserve)
{
	struct gk_vdec_dma_buf repl;
	size_t alloc_size;
	int ret;

	if (ctx->bitstream.size >= required)
		return 0;

	alloc_size = ALIGN(required, SZ_64K);
	ret = gk_vdec_dma_alloc(ctx->vdec, &repl, alloc_size, false);
	if (ret)
		return ret;

	if (ctx->bitstream.cpu && preserve)
		memcpy(repl.cpu, ctx->bitstream.cpu, preserve);
	gk_vdec_dma_free(ctx->vdec, &ctx->bitstream);
	ctx->bitstream = repl;
	return 0;
}

size_t gk_vdec_ebsp_to_rbsp(u8 *dst, const u8 *src, size_t size)
{
	size_t i, start = 0, written = 0;

	for (i = 2; i + 1 < size; i++) {
		if (src[i] != 3 || src[i - 1] || src[i - 2] || src[i + 1] > 3)
			continue;
		memcpy(dst + written, src + start, i - start);
		written += i - start;
		start = i + 1;
		i += 2;
	}
	memcpy(dst + written, src + start, size - start);
	return written + size - start;
}

static bool gk_vdec_can_reclaim_frame(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_frame_buf *target,
				      struct vb2_buffer *vb,
				      struct gk_vdec_frame_buf *cand)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (cand == target || cand->apc_slot != GK_VDEC_APC_INVALID ||
	    vbuf->is_held || vbuf == ctx->h264_pending_dst ||
	    vbuf == ctx->h264_partial_dst ||
	    vbuf == ctx->mpeg2_pending_dst)
		return false;
	if (!cand->recon.cpu && !cand->pmv.cpu)
		return false;
	/* Open-GOP anchors may be live even when absent from the current APC. */
	if (cand->recon_valid || cand->decode_gen)
		return false;
	return true;
}

static void gk_vdec_steal_or_release_frame(struct gk_vdec_ctx *ctx,
					   struct gk_vdec_frame_buf *target,
					   struct gk_vdec_frame_buf *cand,
					   size_t recon_size, size_t pmv_size,
					   bool want_direct)
{
	/* Steal matching recon+pmv directly into target to avoid CMA churn */
	if (!want_direct && !target->recon.cpu && !target->pmv.cpu &&
	    cand->recon.cpu && cand->recon.size >= recon_size &&
	    cand->pmv.cpu && cand->pmv.size >= pmv_size) {
		target->recon = cand->recon;
		target->pmv = cand->pmv;
		memset(&cand->recon, 0, sizeof(cand->recon));
		memset(&cand->pmv, 0, sizeof(cand->pmv));
		cand->vp9_slot_id = GK_VDEC_APC_INVALID;
		gk_vdec_vp9_drop_dpb_ref(ctx, cand);
		cand->avs.valid = false;
		cand->recon_valid = false;
		cand->decode_gen = 0;
		cand->direct_capture = false;
		cand->hfbc = false;
		cand->head_stride = 0;
		cand->head_y_size = 0;
		cand->uv_order_nv12 = false;
		cand->decode_error = false;
		return;
	}

	gk_vdec_release_frame_buf(ctx, cand);
}

static void gk_vdec_reclaim_invalid_bufs(struct gk_vdec_ctx *ctx,
					 struct gk_vdec_frame_buf *target,
					 size_t recon_size, size_t pmv_size,
					 bool want_direct)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	unsigned int i;

	for (i = 0; i < cap_vq->max_num_buffers; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(cap_vq, i);
		struct gk_vdec_frame_buf *cand;

		if (!vb)
			continue;
		cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
		if (!gk_vdec_can_reclaim_frame(ctx, target, vb, cand))
			continue;
		gk_vdec_steal_or_release_frame(ctx, target, cand, recon_size,
					       pmv_size, want_direct);
	}
}

int gk_vdec_ensure_frame_buf(struct gk_vdec_ctx *ctx,
			     struct gk_vdec_frame_buf *frame,
			     struct vb2_v4l2_buffer *dst,
			     u32 width, u32 height, bool linear,
			     bool ten_bit, bool hfbc)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	u32 pitch = gk_vdec_vdh_pitch(width);
	u32 padded_h = ALIGN(height, 64U);
	u32 head_stride = hfbc ? gk_vdec_hfbc_head_stride(width) : 0U;
	u32 head_y_size = hfbc ? gk_vdec_hfbc_head_y_size(width, height) : 0U;
	u32 y_bytes = pitch * (linear ? ALIGN(height, 2U) : padded_h) +
		      head_y_size;
	u32 stride_2b = ten_bit ? (pitch >> 2) : 0U;
	u32 offset_2b = ten_bit ? (y_bytes * 3U / 2U) : 0U;
	u32 y_bytes_2b = ten_bit ? ((pitch * padded_h) >> 2) : 0U;
	size_t recon_size = gk_vdec_recon_size_hfbc(pitch, width, height,
						    ten_bit, hfbc);
	size_t pmv_size = ALIGN((size_t)ALIGN(width, 64U) * padded_h / 4U + 256U, 128U);
	dma_addr_t dst_dma = gk_vdec_capture_dma(&dst->vb2_buf);
	size_t dst_size = vb2_plane_size(&dst->vb2_buf, 0);
	u32 uv_order = gk_vdec_uv_order(ctx, linear, hfbc);
	bool want_direct;
	int ret;

	if (!dst_dma)
		return -EINVAL;

	/*
	 * Direct zero-copy decode into CAPTURE vb2 buffer when either:
	 *  - 8-bit uncompressed linear output matching CAPTURE pitch & UV order, or
	 *  - 10-bit uncompressed tiled output for V4L2_PIX_FMT_HISTB_TILED_10.
	 */
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) {
		want_direct = !linear && ten_bit && !hfbc &&
			      ctx->dst_fmt.bytesperline == pitch &&
			      ALIGN(ctx->dst_fmt.height, 64U) == padded_h &&
			      dst_size >= recon_size &&
			      gk_vdec_dma_ok(dst_dma, dst_size) &&
			      IS_ALIGNED(dst_dma, 16);
	} else {
		want_direct = linear && !ten_bit && !hfbc &&
			      ctx->dst_fmt.bytesperline == pitch &&
			      ctx->dst_fmt.height == ALIGN(height, 2U) &&
			      dst_size >= recon_size &&
			      gk_vdec_dma_ok(dst_dma, dst_size) &&
			      IS_ALIGNED(dst_dma, 16) &&
			      ((ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV21 &&
				uv_order != 0U) ||
			       (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV12 &&
				uv_order == 0U));
	}

	if (frame->recon_valid &&
	    frame->width == width && frame->height == height &&
	    frame->pitch == pitch && frame->linear == linear &&
	    frame->ten_bit == ten_bit && frame->hfbc == hfbc &&
	    frame->uv_order_nv12 == (uv_order == 0U) &&
	    frame->direct_capture == want_direct &&
	    frame->pmv.size >= pmv_size &&
	    (want_direct || frame->recon.size >= recon_size)) {
		frame->decode_error = false;
		frame->decode_gen = 0;
		gk_vdec_reclaim_invalid_bufs(ctx, frame, recon_size, pmv_size,
					     want_direct);
		return 0;
	}

	gk_vdec_release_frame_buf(ctx, frame);
	gk_vdec_reclaim_invalid_bufs(ctx, frame, recon_size, pmv_size,
				     want_direct);

	if (!want_direct && !frame->recon.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &frame->recon, recon_size, true);
		if (ret)
			return ret;
	}
	if (!frame->pmv.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &frame->pmv, pmv_size, false);
		if (ret) {
			gk_vdec_dma_free(vdec, &frame->recon);
			return ret;
		}
	}

	frame->width = width;
	frame->height = height;
	frame->pitch = pitch;
	frame->y_bytes = y_bytes;
	frame->stride_2b = stride_2b;
	frame->offset_2b = offset_2b;
	frame->y_bytes_2b = y_bytes_2b;
	frame->head_stride = head_stride;
	frame->head_y_size = head_y_size;
	frame->linear = linear;
	frame->ten_bit = ten_bit;
	frame->hfbc = hfbc;
	frame->uv_order_nv12 = (uv_order == 0U);
	frame->direct_capture = want_direct;
	frame->recon_valid = true;
	frame->decode_gen = 0;
	frame->decode_error = false;
	return 0;
}

void gk_vdec_release_frame_buf(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame)
{
	if (frame->apc_slot >= 0 && frame->apc_slot < GK_VDEC_DPB_SIZE &&
	    ctx->apc[frame->apc_slot] == frame)
		ctx->apc[frame->apc_slot] = NULL;
	frame->apc_slot = GK_VDEC_APC_INVALID;
	frame->vp9_slot_id = GK_VDEC_APC_INVALID;
	gk_vdec_vp9_drop_dpb_ref(ctx, frame);
	frame->avs.valid = false;
	frame->recon_valid = false;
	frame->decode_gen = 0;
	frame->direct_capture = false;
	frame->hfbc = false;
	frame->head_stride = 0;
	frame->head_y_size = 0;
	frame->uv_order_nv12 = false;
	frame->decode_error = false;
	gk_vdec_dma_free(ctx->vdec, &frame->recon);
	gk_vdec_dma_free(ctx->vdec, &frame->pmv);
}


void gk_vdec_reset_apc(struct gk_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		if (ctx->apc[i]) {
			ctx->apc[i]->apc_slot = GK_VDEC_APC_INVALID;
			ctx->apc[i] = NULL;
		}
	}
}

/* Fast 64-bit SWAR byte-pair swap (VU <-> UV) */
static void gk_vdec_copy_swap_uv(u8 *dst, const u8 *src, size_t bytes)
{
	size_t i = 0;

	if (IS_ALIGNED((uintptr_t)dst | (uintptr_t)src, 8)) {
		u64 *d64 = (u64 *)dst;
		const u64 *s64 = (const u64 *)src;
		size_t n = bytes >> 3;

		for (i = 0; i < n; i++) {
			u64 v = s64[i];

			d64[i] = ((v & 0x00ff00ff00ff00ffULL) << 8) |
				 ((v >> 8) & 0x00ff00ff00ff00ffULL);
		}
		i <<= 3;
	}
	for (; i + 1 < bytes; i += 2) {
		dst[i] = src[i + 1];
		dst[i + 1] = src[i];
	}
}

/*
 * Detile GK6323 VDH 64x16 Y / 64x8 C bank-swizzled tiles (factory g_row_map_table_y/c):
 *   Y tile (tx, ty): mapped_row = (y & 15) ^ ((tx & 3) << 2)
 *   C tile (tx, ty): mapped_row = (yc & 7) ^ ((tx & 1) << 2)
 */
static void gk_vdec_detile_y(u8 *dst, u32 dst_stride, const u8 *src,
			     u32 src_pitch, u32 width, u32 height)
{
	u32 tiles_x = width >> 6;
	u32 tail = width & 63U;
	u32 y, tx;

	for (y = 0; y < height; y++) {
		u32 ty = y >> 4;
		u32 ry = y & 15U;
		const u8 *trow = src + (size_t)ty * src_pitch * 16U;
		u8 *drow = dst + (size_t)y * dst_stride;

		for (tx = 0; tx < tiles_x; tx++) {
			u32 mr = ry ^ ((tx & 3U) << 2);

			memcpy(drow + (tx << 6),
			       trow + ((size_t)tx << 10) + (mr << 6), 64);
		}
		if (tail) {
			u32 mr = ry ^ ((tiles_x & 3U) << 2);

			memcpy(drow + (tiles_x << 6),
			       trow + ((size_t)tiles_x << 10) + (mr << 6), tail);
		}
	}
}

static void gk_vdec_detile_uv(u8 *dst, u32 dst_stride, const u8 *src,
			      u32 src_pitch, u32 width, u32 c_height,
			      bool swap_uv)
{
	u32 tiles_x = width >> 6;
	u32 tail = width & 63U;
	u32 yc, tx;

	for (yc = 0; yc < c_height; yc++) {
		u32 ty = yc >> 3;
		u32 ry = yc & 7U;
		const u8 *trow = src + (size_t)ty * src_pitch * 8U;
		u8 *drow = dst + (size_t)yc * dst_stride;

		for (tx = 0; tx < tiles_x; tx++) {
			u32 mr = ry ^ ((tx & 1U) << 2);
			const u8 *s = trow + ((size_t)tx << 9) + (mr << 6);

			if (swap_uv)
				gk_vdec_copy_swap_uv(drow + (tx << 6), s, 64);
			else
				memcpy(drow + (tx << 6), s, 64);
		}
		if (tail) {
			u32 mr = ry ^ ((tiles_x & 1U) << 2);
			const u8 *s = trow + ((size_t)tiles_x << 9) + (mr << 6);

			if (swap_uv)
				gk_vdec_copy_swap_uv(drow + (tiles_x << 6), s, tail);
			else
				memcpy(drow + (tiles_x << 6), s, tail);
		}
	}
}

/*
 * Detile GK6323 VDH 10-bit 8+2b tiled NV21 -> linear P010 (16-bit LE, upper 10 bits, NV12 UV).
 * High 8-bit plane uses 64x16 Y / 64x8 C bank-swizzled tiles; low 2-bit plane uses
 * 64x2 (32-byte) blocks matching factory pdt_get_ynb_data / pdt_get_cnb_data.
 */
static void gk_vdec_detile_p010(__le16 *dst, u32 dst_stride_u16, u32 dst_h,
				const struct gk_vdec_frame_buf *frame,
				u32 copy_w, u32 copy_h, bool swap_uv)
{
	const u8 *src = frame->recon.cpu;
	const u8 *src_c = src + frame->y_bytes;
	const u8 *low_y = src + frame->offset_2b;
	const u8 *low_c = low_y + frame->y_bytes_2b;
	u32 pitch = frame->pitch;
	u32 s2b = frame->stride_2b;
	__le16 *dst_uv = dst + (size_t)dst_stride_u16 * dst_h;
	u32 y, yc, col, k;

	for (y = 0; y < copy_h; y++) {
		u32 ty = y >> 4;
		u32 ry = y & 15U;
		const u8 *htrow = src + (size_t)ty * pitch * 16U;
		const u8 *ltrow = low_y + (size_t)(y >> 1) * s2b * 2U + ((y & 1U) << 4);
		__le16 *drow = dst + (size_t)y * dst_stride_u16;

		for (col = 0; col < copy_w; col += 64U) {
			u32 tx = col >> 6;
			u32 mr = ry ^ ((tx & 3U) << 2);
			const u8 *hi = htrow + ((size_t)tx << 10) + (mr << 6);
			const u8 *lo = ltrow + ((size_t)tx << 5);
			u32 len = min_t(u32, copy_w - col, 64U);

			for (k = 0; k + 4U <= len; k += 4U) {
				u8 l = lo[k >> 2];

				drow[col + k + 0] = cpu_to_le16(((u16)hi[k + 0] << 8) |
								((u16)(l & 3U) << 6));
				drow[col + k + 1] = cpu_to_le16(((u16)hi[k + 1] << 8) |
								((u16)((l >> 2) & 3U) << 6));
				drow[col + k + 2] = cpu_to_le16(((u16)hi[k + 2] << 8) |
								((u16)((l >> 4) & 3U) << 6));
				drow[col + k + 3] = cpu_to_le16(((u16)hi[k + 3] << 8) |
								((u16)((l >> 6) & 3U) << 6));
			}
			for (; k < len; k++) {
				u8 l = (lo[k >> 2] >> ((k & 3U) * 2U)) & 3U;

				drow[col + k] = cpu_to_le16(((u16)hi[k] << 8) | ((u16)l << 6));
			}
		}
	}

	for (yc = 0; yc < DIV_ROUND_UP(copy_h, 2U); yc++) {
		u32 ty = yc >> 3;
		u32 ry = yc & 7U;
		const u8 *htrow = src_c + (size_t)ty * pitch * 8U;
		const u8 *ltrow = low_c + (size_t)(yc >> 1) * s2b * 2U + ((yc & 1U) << 4);
		__le16 *drow = dst_uv + (size_t)yc * dst_stride_u16;
		u32 c_w = ALIGN(copy_w, 2U);

		for (col = 0; col < c_w; col += 64U) {
			u32 tx = col >> 6;
			u32 mr = ry ^ ((tx & 1U) << 2);
			const u8 *hi = htrow + ((size_t)tx << 9) + (mr << 6);
			const u8 *lo = ltrow + ((size_t)tx << 5);
			u32 len = min_t(u32, c_w - col, 64U);

			for (k = 0; k + 2U <= len; k += 2U) {
				u8 l = lo[k >> 2];
				u32 sh = (k & 3U) * 2U;
				u16 s0 = ((u16)hi[k + 0] << 8) | ((u16)((l >> sh) & 3U) << 6);
				u16 s1 = ((u16)hi[k + 1] << 8) | ((u16)((l >> (sh + 2U)) & 3U) << 6);

				if (swap_uv) {
					drow[col + k + 0] = cpu_to_le16(s1);
					drow[col + k + 1] = cpu_to_le16(s0);
				} else {
					drow[col + k + 0] = cpu_to_le16(s0);
					drow[col + k + 1] = cpu_to_le16(s1);
				}
			}
		}
	}
}

static void gk_vdec_scale_plane_nearest(u8 *plane, u32 stride,
					u32 src_w, u32 src_h,
					u32 dst_w, u32 dst_h,
					u32 bytes_per_sample)
{
	u32 y, x;

	for (y = dst_h; y--;) {
		u32 sy = div_u64((u64)y * src_h, dst_h);
		u8 *out = plane + (size_t)y * stride;
		const u8 *in = plane + (size_t)sy * stride;

		for (x = dst_w; x--;) {
			u32 sx = div_u64((u64)x * src_w, dst_w);

			memcpy(out + (size_t)x * bytes_per_sample,
			       in + (size_t)sx * bytes_per_sample,
			       bytes_per_sample);
		}
	}
}

static int gk_vdec_vpss_detile(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame,
			       struct vb2_v4l2_buffer *dst,
			       u32 in_w, u32 in_h,
			       u32 copy_w, u32 copy_h,
			       bool crop_top_left)
{
	struct histb_vpss_frame vframe = {};
	dma_addr_t dst_dma = gk_vdec_capture_dma(&dst->vb2_buf);
	size_t dst_size = vb2_plane_size(&dst->vb2_buf, 0);
	u64 out_c_off = (u64)ctx->dst_fmt.bytesperline * ctx->dst_fmt.height;

	if (!ctx->vdec->vpss || !dst_dma || !frame->recon.dma)
		return -ENODEV;
	if (out_c_off > U32_MAX)
		return -EINVAL;

	vframe.input_dma = frame->recon.dma;
	vframe.input_size = frame->recon.size;
	vframe.output_dma = dst_dma;
	vframe.output_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
	vframe.output_size = dst_size;
	vframe.input_width = in_w;
	vframe.input_height = in_h;
	vframe.width = copy_w;
	vframe.height = copy_h;
	vframe.input_stride = frame->pitch;
	vframe.input_height_align = 64U;
	vframe.output_stride = ctx->dst_fmt.bytesperline;
	vframe.output_c_offset = (u32)out_c_off;
	vframe.input_crop_top_left = crop_top_left;
	vframe.input_ten_bit = frame->ten_bit;
	vframe.output_ten_bit = (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010);
	vframe.input_layout = HISTB_VPSS_INPUT_GK6323_TILE;
	vframe.input_c_stride = frame->pitch;
	vframe.input_nv21 = !frame->uv_order_nv12;
	vframe.output_nv21 = (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV21);

	/*
	 * Verified against 802 vdec_convert_frm (0x007793e0):
	 *   HFBC Y header @ +0, Y payload @ +head_y_size,
	 *   C header @ +y_bytes, C payload @ +y_bytes + head_y_size/2.
	 */
	if (frame->hfbc) {
		vframe.input_hfbc = true;
		vframe.input_head_y_offset = 0U;
		vframe.input_head_c_offset = frame->y_bytes;
		vframe.input_head_stride = frame->head_stride;
		vframe.input_y_offset = frame->head_y_size;
		vframe.input_c_offset = frame->y_bytes +
					(frame->head_y_size >> 1);
	} else {
		vframe.input_y_offset = 0U;
		vframe.input_c_offset = frame->y_bytes;
	}

	if (frame->ten_bit) {
		vframe.input_low_y_offset = frame->offset_2b;
		vframe.input_low_c_offset = frame->offset_2b +
					    frame->y_bytes_2b;
		vframe.input_low_stride = frame->stride_2b;
	}

	return histb_vpss_detile(ctx->vdec->vpss, &vframe);
}

int gk_vdec_present_frame_rect(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame,
			       struct vb2_v4l2_buffer *dst,
			       u32 src_w, u32 src_h,
			       u32 dst_w, u32 dst_h, bool scale)
{
	u32 dst_stride = ctx->dst_fmt.bytesperline;
	u32 cap_h = ctx->dst_fmt.height;
	size_t payload;
	u32 copy_w, copy_h;
	u8 *dst_cpu, *src_cpu, *src_uv, *dst_uv;
	u32 y;
	bool swap_uv;

	if (frame->decode_error)
		dst->flags |= V4L2_BUF_FLAG_ERROR;

	if (!src_w || !src_h || !dst_w || !dst_h ||
	    src_w > frame->width || src_h > frame->height ||
	    dst_w > ctx->dst_fmt.width || dst_h > cap_h) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -EINVAL;
	}
	copy_w = scale ? dst_w : min(src_w, dst_w);
	copy_h = scale ? dst_h : min(src_h, dst_h);

	if (!frame->ten_bit &&
	    (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 ||
	     ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10)) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -EINVAL;
	}

	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10)
		payload = ctx->dst_fmt.sizeimage;
	else
		payload = (size_t)dst_stride * (cap_h + DIV_ROUND_UP(cap_h, 2U));

	if (vb2_plane_size(&dst->vb2_buf, 0) < payload) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -ENOSPC;
	}

	if (frame->direct_capture) {
		if (scale) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -EINVAL;
		}
		if (frame->monochrome) {
			dst_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
			if (!dst_cpu) {
				vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
				return -EFAULT;
			}
			if (gk_vdec_vb2_begin_cpu_access(&dst->vb2_buf,
							 DMA_BIDIRECTIONAL)) {
				vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
				return -EIO;
			}
			dst_uv = dst_cpu + (size_t)dst_stride * cap_h;
			memset(dst_uv, 0x80,
			       (size_t)dst_stride * DIV_ROUND_UP(cap_h, 2U));
			gk_vdec_vb2_end_cpu_access(&dst->vb2_buf,
						   DMA_BIDIRECTIONAL);
		}
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return 0;
	}

	/* Native 10-bit tiled output from internal DPB slot (e.g. AVS2) */
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10 &&
	    frame->ten_bit && !frame->linear && !frame->hfbc) {
		size_t dst_size = vb2_plane_size(&dst->vb2_buf, 0);
		size_t frame_bytes = gk_vdec_recon_size_hfbc(frame->pitch,
							     frame->width,
							     frame->height,
							     frame->ten_bit,
							     frame->hfbc);
		dma_addr_t dst_dma = gk_vdec_capture_dma(&dst->vb2_buf);
		int ret;

		if (scale || ctx->dst_fmt.bytesperline != frame->pitch ||
		    ALIGN(cap_h, 64U) != ALIGN(frame->height, 64U)) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -EINVAL;
		}
		if (dst_size < frame_bytes || frame->recon.size < frame_bytes) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -ENOSPC;
		}
		ret = gk_vdec_mdma_copy_to_dma(ctx, dst_dma, frame, 6U, 0U);
		if (ret == -EIO) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return ret;
		}
		if (!ret) {
			vb2_set_plane_payload(&dst->vb2_buf, 0,
					      min_t(size_t, payload, dst_size));
			return 0;
		}
		dst_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
		if (!dst_cpu || !frame->recon.cpu) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -EIO;
		}
		if (gk_vdec_vb2_begin_cpu_access(&dst->vb2_buf,
						 DMA_BIDIRECTIONAL)) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -EIO;
		}
		gk_vdec_dma_sync_for_cpu(ctx->vdec, &frame->recon);
		memcpy(dst_cpu, frame->recon.cpu, frame_bytes);
		gk_vdec_vb2_end_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL);
		vb2_set_plane_payload(&dst->vb2_buf, 0,
				      min_t(size_t, payload, frame_bytes));
		return 0;
	}

	/* Hardware detile / HFBC decompress / RESPIC upscale via VPSS */
	if ((!frame->linear || frame->hfbc) && ctx->vdec->vpss &&
	    !frame->monochrome) {
		int vret = gk_vdec_vpss_detile(ctx, frame, dst,
					       scale ? src_w : frame->width,
					       scale ? src_h : frame->height,
					       copy_w, copy_h, !scale);

		if (!vret) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
			return 0;
		}
		if (frame->hfbc) {
			if (vret == -EOPNOTSUPP && !frame->ten_bit &&
			    ctx->dst_fmt.pixelformat != V4L2_PIX_FMT_P010) {
				ctx->vdec->hfbc_vpss_broken = true;
				dev_warn_once(ctx->vdec->dev,
					      "VPSS rejected HFBC input (%d), disabling HFBC\n",
					      vret);
			}
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return vret;
		}
	}

	/* Never attempt CPU detile on HFBC-compressed recon buffers */
	if (frame->hfbc) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -EOPNOTSUPP;
	}

	dst_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!dst_cpu || !frame->recon.cpu) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -EFAULT;
	}
	if (gk_vdec_vb2_begin_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL)) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -EIO;
	}

	gk_vdec_dma_sync_for_cpu(ctx->vdec, &frame->recon);

	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 && frame->ten_bit) {
		if (scale) {
			gk_vdec_vb2_end_cpu_access(&dst->vb2_buf,
						   DMA_BIDIRECTIONAL);
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -EOPNOTSUPP;
		}
		swap_uv = !frame->uv_order_nv12;
		gk_vdec_detile_p010((__le16 *)dst_cpu, dst_stride / sizeof(__le16),
				    cap_h, frame, copy_w, copy_h, swap_uv);
		gk_vdec_vb2_end_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL);
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return 0;
	}

	src_cpu = frame->recon.cpu;
	src_uv = src_cpu + frame->y_bytes;
	dst_uv = dst_cpu + (size_t)dst_stride * cap_h;
	swap_uv = (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV12) ?
		  !frame->uv_order_nv12 : frame->uv_order_nv12;

	if (!frame->linear) {
		if (scale) {
			if (src_w > copy_w || src_h > copy_h) {
				gk_vdec_vb2_end_cpu_access(&dst->vb2_buf,
							   DMA_BIDIRECTIONAL);
				vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
				return -EOPNOTSUPP;
			}
			gk_vdec_detile_y(dst_cpu, dst_stride, src_cpu,
					 frame->pitch, src_w, src_h);
			gk_vdec_scale_plane_nearest(dst_cpu, dst_stride,
						    src_w, src_h,
						    copy_w, copy_h, 1U);
			if (frame->monochrome) {
				memset(dst_uv, 0x80,
				       (size_t)dst_stride *
				       DIV_ROUND_UP(cap_h, 2U));
			} else {
				gk_vdec_detile_uv(dst_uv, dst_stride, src_uv,
						  frame->pitch,
						  ALIGN(src_w, 2U),
						  DIV_ROUND_UP(src_h, 2U),
						  swap_uv);
				gk_vdec_scale_plane_nearest(
					dst_uv, dst_stride,
					DIV_ROUND_UP(src_w, 2U),
					DIV_ROUND_UP(src_h, 2U),
					DIV_ROUND_UP(copy_w, 2U),
					DIV_ROUND_UP(copy_h, 2U), 2U);
			}
		} else {
			gk_vdec_detile_y(dst_cpu, dst_stride, src_cpu,
					 frame->pitch, copy_w, copy_h);
			if (frame->monochrome)
				memset(dst_uv, 0x80,
				       (size_t)dst_stride *
				       DIV_ROUND_UP(cap_h, 2U));
			else
				gk_vdec_detile_uv(dst_uv, dst_stride, src_uv,
						  frame->pitch,
						  ALIGN(copy_w, 2U),
						  DIV_ROUND_UP(copy_h, 2U),
						  swap_uv);
		}
		gk_vdec_vb2_end_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL);
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return 0;
	}

	if (scale) {
		gk_vdec_vb2_end_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL);
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return -EOPNOTSUPP;
	}

	if (dst_stride == frame->pitch && copy_w == frame->width &&
	    copy_h == frame->height) {
		memcpy(dst_cpu, src_cpu, (size_t)dst_stride * copy_h);
	} else {
		for (y = 0; y < copy_h; y++)
			memcpy(dst_cpu + (size_t)y * dst_stride,
			       src_cpu + (size_t)y * frame->pitch,
			       copy_w);
	}

	copy_w = ALIGN(copy_w, 2);
	if (frame->monochrome) {
		memset(dst_uv, 0x80, (size_t)dst_stride * DIV_ROUND_UP(cap_h, 2));
	} else if (dst_stride == frame->pitch && copy_w >= frame->width &&
		   copy_h == frame->height) {
		size_t uv_bytes = (size_t)dst_stride * DIV_ROUND_UP(copy_h, 2);

		if (swap_uv)
			gk_vdec_copy_swap_uv(dst_uv, src_uv, uv_bytes);
		else
			memcpy(dst_uv, src_uv, uv_bytes);
	} else {
		for (y = 0; y < DIV_ROUND_UP(copy_h, 2); y++) {
			if (swap_uv)
				gk_vdec_copy_swap_uv(dst_uv + (size_t)y * dst_stride,
						     src_uv + (size_t)y * frame->pitch,
						     copy_w);
			else
				memcpy(dst_uv + (size_t)y * dst_stride,
				       src_uv + (size_t)y * frame->pitch,
				       copy_w);
		}
	}

	gk_vdec_vb2_end_cpu_access(&dst->vb2_buf, DMA_BIDIRECTIONAL);
	vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
	return 0;
}

int gk_vdec_present_frame(struct gk_vdec_ctx *ctx,
			  struct gk_vdec_frame_buf *frame,
			  struct vb2_v4l2_buffer *dst)
{
	return gk_vdec_present_frame_rect(ctx, frame, dst,
					  frame->width, frame->height,
					  min(frame->width, ctx->dst_fmt.width),
					  min(frame->height, ctx->dst_fmt.height),
					  false);
}

struct gk_vdec_frame_buf *gk_vdec_find_ref_by_ts(struct gk_vdec_ctx *ctx,
						 u64 ts)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct gk_vdec_frame_buf *best = NULL;
	unsigned int i;

	/*
	 * Include ACTIVE/QUEUED buffers per V4L2 stateless FIFO CAPTURE
	 * reference re-queueing rules and select the newest completed decode
	 * generation so pre-seek buffers at lower indices never shadow post-seek
	 * frames reusing the same timestamp.
	 */
	for (i = 0; i < cap_vq->max_num_buffers; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(cap_vq, i);
		struct gk_vdec_frame_buf *frame;

		if (!vb || !vb->copied_timestamp || vb->timestamp != ts)
			continue;
		frame = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
		if (!gk_vdec_ref_valid(frame))
			continue;
		if (!best || frame->decode_gen > best->decode_gen)
			best = frame;
	}
	/* A forced linear intra frame cannot serve as a VDH prediction reference. */
	return best && best->linear ? NULL : best;
}


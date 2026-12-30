// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDEC MDMA0 hardware copy / error concealment and
 * linear-mode CPU repair fallback (GK6323 MDMA0 d7 BIT(30)=1 erratum).
 */

#include <linux/bitmap.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

/* ---------- Hardware MDMA0 Copy & Error Concealment ---------- */

static void gk_vdec_mdma_write_hdr(__le32 *msg, dma_addr_t src_dma,
				   dma_addr_t dst_dma,
				   const struct gk_vdec_frame_buf *fmt,
				   u32 units_w, u32 units_h,
				   u32 num_ranges, u8 log2_unit, u8 pic_struct)
{
	u32 bit_depth = fmt->ten_bit ? 10U : 8U;
	u32 d7;

	msg[0] = cpu_to_le32(lower_32_bits(src_dma) >> 4);
	msg[1] = cpu_to_le32(lower_32_bits(src_dma + fmt->y_bytes) >> 4);
	msg[2] = cpu_to_le32(lower_32_bits(dst_dma) >> 4);
	msg[3] = cpu_to_le32(lower_32_bits(dst_dma + fmt->y_bytes) >> 4);
	msg[4] = cpu_to_le32(fmt->pitch);
	msg[5] = cpu_to_le32(fmt->head_y_size);
	msg[6] = cpu_to_le32(((units_w - 1U) & 0x7ffU) |
			     (((units_h - 1U) & 0x7ffU) << 16));

	/* Verified against 802 mdma_repair_hal_write_msg (0x006afe68) */
	d7 = ((num_ranges - 1U) & 0x7ffffU) |
	     (fmt->hfbc ? BIT(19) : 0U) |
	     (((u32)pic_struct & 3U) << 20) |
	     (((u32)pic_struct & 3U) << 22) |
	     (((u32)log2_unit & 3U) << 24) |
	     ((bit_depth & 0xfU) << 26) |
	     (fmt->linear ? BIT(30) : 0U);
	msg[7] = cpu_to_le32(d7);
	msg[8] = cpu_to_le32(fmt->stride_2b);
	msg[9] = cpu_to_le32(fmt->offset_2b);
	msg[10] = cpu_to_le32(fmt->y_bytes_2b);
	msg[11] = cpu_to_le32(fmt->pitch);
}

/*
 * GK6323V100C MDMA0 silicon erratum (verified live on CM311-5):
 * Hardware MDMA0 with d7 BIT(30)=1 (linear_en) reads linear coordinates
 * accurately but writes destination 64-byte bursts with an internal row/bank
 * swizzle (+64 B/row + 256 B bank XOR), corrupting linear frames.
 * Keep hardware MDMA0 (BIT(30)=0) for tiled/HFBC surfaces and perform exact
 * linear raster concealment/copy on CPU for uncompressed linear surfaces.
 */
static u8 *gk_vdec_frame_cpu(struct gk_vdec_frame_buf *frame)
{
	if (!frame || !frame->recon_valid)
		return NULL;
	if (frame->direct_capture)
		return vb2_plane_vaddr(&frame->m2m_buf.vb.vb2_buf, 0);
	return frame->recon.cpu;
}

static size_t gk_vdec_frame_cpu_size(struct gk_vdec_frame_buf *frame)
{
	if (!frame || !frame->recon_valid)
		return 0;
	if (frame->direct_capture)
		return vb2_plane_size(&frame->m2m_buf.vb.vb2_buf, 0);
	return frame->recon.size;
}

static int gk_vdec_linear_copy_ranges(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_frame_buf *dst,
				      struct gk_vdec_frame_buf *src,
				      const __le32 *msg, u32 num_ranges,
				      u32 units_w, u8 log2_unit, u8 pic_struct)
{
	u8 *src_cpu, *dst_cpu, *src_uv, *dst_uv;
	size_t src_size, dst_size, need_size;
	u32 pitch = dst->pitch;
	u32 width = dst->width;
	u32 height = dst->height;
	u32 chroma_h = DIV_ROUND_UP(height, 2U);
	u32 y_bytes = dst->y_bytes;
	bool field_mode = (pic_struct == 1U || pic_struct == 2U);
	u32 parity = (pic_struct == 2U) ? 1U : 0U;
	u32 r;

	if (!dst->linear || !src->linear || dst->hfbc || src->hfbc ||
	    dst->ten_bit || src->ten_bit || !pitch || !width || !height ||
	    width > pitch || log2_unit < 4U || log2_unit > 6U)
		return -EOPNOTSUPP;

	src_cpu = gk_vdec_frame_cpu(src);
	dst_cpu = gk_vdec_frame_cpu(dst);
	src_size = gk_vdec_frame_cpu_size(src);
	dst_size = gk_vdec_frame_cpu_size(dst);
	need_size = (size_t)y_bytes + (size_t)chroma_h * pitch;
	if (!src_cpu || !dst_cpu || src_size < need_size || dst_size < need_size)
		return -EOPNOTSUPP;

	if (!src->direct_capture)
		gk_vdec_dma_sync_for_cpu(ctx->vdec, &src->recon);
	else if (gk_vdec_vb2_begin_cpu_access(&src->m2m_buf.vb.vb2_buf,
					      DMA_FROM_DEVICE))
		return -EIO;
	if (!dst->direct_capture) {
		gk_vdec_dma_sync_for_cpu(ctx->vdec, &dst->recon);
	} else if (dst != src &&
		   gk_vdec_vb2_begin_cpu_access(&dst->m2m_buf.vb.vb2_buf,
						DMA_BIDIRECTIONAL)) {
		if (src->direct_capture)
			gk_vdec_vb2_end_cpu_access(&src->m2m_buf.vb.vb2_buf,
						   DMA_FROM_DEVICE);
		return -EIO;
	}

	src_uv = src_cpu + y_bytes;
	dst_uv = dst_cpu + y_bytes;

	for (r = 0; r < num_ranges; r++) {
		u32 w0 = le32_to_cpu(msg[12U + r * 2U]);
		u32 w1 = le32_to_cpu(msg[12U + r * 2U + 1U]);
		u32 sx = w0 & 0x7ffU;
		u32 sy = (w0 >> 16) & 0x7ffU;
		u32 ex = w1 & 0x7ffU;
		u32 ey = (w1 >> 16) & 0x7ffU;
		u32 uy;

		if (sy > ey || (sy == ey && sx > ex) ||
		    sx >= units_w || ex >= units_w)
			continue;

		for (uy = sy; uy <= ey; uy++) {
			u32 ux0 = (uy == sy) ? sx : 0U;
			u32 ux1 = (uy == ey) ? ex : (units_w - 1U);
			u32 x0 = ux0 << log2_unit;
			u32 x1 = min_t(u32, (ux1 + 1U) << log2_unit, width);
			u32 cx0, cx1;
			u32 y0 = uy << log2_unit;
			u32 y1 = (uy + 1U) << log2_unit;
			u32 y, cy, cy0, cy1;

			if (x0 >= x1)
				continue;
			cx0 = x0 & ~1U;
			cx1 = min_t(u32, ALIGN(x1, 2U), pitch);

			if (!field_mode) {
				u32 lim_y = min_t(u32, y1, height);

				for (y = y0; y < lim_y; y++)
					memcpy(dst_cpu + (size_t)y * pitch + x0,
					       src_cpu + (size_t)y * pitch + x0,
					       x1 - x0);
				cy0 = y0 >> 1;
				cy1 = min_t(u32, ALIGN(lim_y, 2U) >> 1, chroma_h);
				for (cy = cy0; cy < cy1; cy++)
					memcpy(dst_uv + (size_t)cy * pitch + cx0,
					       src_uv + (size_t)cy * pitch + cx0,
					       cx1 - cx0);
			} else {
				u32 fy;

				for (fy = y0; fy < y1; fy++) {
					y = fy * 2U + parity;
					if (y >= height)
						break;
					memcpy(dst_cpu + (size_t)y * pitch + x0,
					       src_cpu + (size_t)y * pitch + x0,
					       x1 - x0);
				}
				cy0 = y0 >> 1;
				cy1 = ALIGN(y1, 2U) >> 1;
				for (cy = cy0; cy < cy1; cy++) {
					u32 fcy = cy * 2U + parity;

					if (fcy >= chroma_h)
						break;
					memcpy(dst_uv + (size_t)fcy * pitch + cx0,
					       src_uv + (size_t)fcy * pitch + cx0,
					       cx1 - cx0);
				}
			}
		}
	}

	if (!dst->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &dst->recon);
	else if (dst != src)
		gk_vdec_vb2_end_cpu_access(&dst->m2m_buf.vb.vb2_buf,
					   DMA_BIDIRECTIONAL);
	if (src->direct_capture)
		gk_vdec_vb2_end_cpu_access(&src->m2m_buf.vb.vb2_buf,
					   DMA_FROM_DEVICE);
	return 0;
}

int gk_vdec_mdma_copy_to_dma(struct gk_vdec_ctx *ctx,
				    dma_addr_t dst_dma,
				    struct gk_vdec_frame_buf *src,
				    u8 log2_unit, u8 pic_struct)
{
	__le32 *msg = ctx->down_msg.cpu;
	dma_addr_t src_dma;
	size_t frame_bytes;
	u32 unit = 1U << log2_unit;
	u32 units_w, units_h, range_h;

	if (!msg || !src || !src->recon_valid || !dst_dma ||
	    !IS_ALIGNED(dst_dma, 16) || log2_unit < 4U || log2_unit > 6U)
		return -EINVAL;

	frame_bytes = gk_vdec_recon_size_hfbc(src->pitch, src->width,
					      src->height, src->ten_bit,
					      src->hfbc);
	if (!src->direct_capture && src->recon.size < frame_bytes)
		return -EINVAL;

	src_dma = gk_vdec_frame_dma(src);
	if (!src_dma || !IS_ALIGNED(src_dma, 16) ||
	    !gk_vdec_dma_ok(src_dma, frame_bytes) ||
	    !gk_vdec_dma_ok(dst_dma, frame_bytes))
		return -EINVAL;

	units_w = DIV_ROUND_UP(src->width, unit);
	units_h = DIV_ROUND_UP(src->height, unit);
	range_h = (pic_struct == 1U || pic_struct == 2U) ?
		  DIV_ROUND_UP(units_h, 2U) : units_h;
	if (!units_w || !units_h || !range_h)
		return -EINVAL;

	memset(msg, 0, 14U * sizeof(__le32));
	gk_vdec_mdma_write_hdr(msg, src_dma, dst_dma, src,
			       units_w, units_h, 1U, log2_unit, pic_struct);
	msg[12] = 0;
	msg[13] = cpu_to_le32(((units_w - 1U) & 0x7ffU) |
			      (((range_h - 1U) & 0x7ffU) << 16));

	if (!src->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &src->recon);
	return gk_vdec_hw_mdma(ctx->vdec, ctx->down_msg.dma);
}

int gk_vdec_mdma_copy_frame(struct gk_vdec_ctx *ctx,
			    struct gk_vdec_frame_buf *dst,
			    struct gk_vdec_frame_buf *src,
			    u8 log2_unit, u8 pic_struct)
{
	dma_addr_t dst_dma;
	int ret;

	if (!dst || !src || dst == src || !dst->recon_valid || !src->recon_valid ||
	    src->width != dst->width || src->height != dst->height ||
	    src->pitch != dst->pitch || src->y_bytes != dst->y_bytes ||
	    src->linear != dst->linear || src->ten_bit != dst->ten_bit ||
	    src->hfbc != dst->hfbc)
		return -EINVAL;

	if (dst->linear) {
		__le32 full_msg[14] = { 0 };
		u32 unit = 1U << log2_unit;
		u32 units_w = DIV_ROUND_UP(src->width, unit);
		u32 units_h = DIV_ROUND_UP(src->height, unit);
		u32 range_h = (pic_struct == 1U || pic_struct == 2U) ?
			      DIV_ROUND_UP(units_h, 2U) : units_h;

		if (log2_unit < 4U || log2_unit > 6U || !units_w || !range_h)
			return -EINVAL;
		full_msg[12] = 0;
		full_msg[13] = cpu_to_le32(((units_w - 1U) & 0x7ffU) |
					   (((range_h - 1U) & 0x7ffU) << 16));
		return gk_vdec_linear_copy_ranges(ctx, dst, src, full_msg, 1U,
						  units_w, log2_unit, pic_struct);
	}

	dst_dma = gk_vdec_frame_dma(dst);
	if (!dst->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &dst->recon);

	ret = gk_vdec_mdma_copy_to_dma(ctx, dst_dma, src, log2_unit, pic_struct);
	if (!ret || ret == -EIO)
		return ret;

	/* Safe CPU fallback only for uncompressed non-direct recon surfaces */
	if (dst->hfbc || src->hfbc || dst->direct_capture || src->direct_capture ||
	    !dst->recon.cpu || !src->recon.cpu)
		return ret;

	gk_vdec_dma_sync_for_cpu(ctx->vdec, &src->recon);
	gk_vdec_dma_sync_for_cpu(ctx->vdec, &dst->recon);
	memcpy(dst->recon.cpu, src->recon.cpu,
	       min(dst->recon.size, src->recon.size));
	gk_vdec_dma_sync_for_device(ctx->vdec, &dst->recon);
	return 0;
}

void gk_vdec_set_job_repair(struct gk_vdec_ctx *ctx,
			    struct gk_vdec_frame_buf *cur,
			    struct gk_vdec_frame_buf *ref,
			    u32 units_w, u32 units_h,
			    u8 log2_unit, u8 pic_struct)
{
	ctx->job_repair.cur = cur;
	ctx->job_repair.ref = ref;
	ctx->job_repair.units_w = units_w;
	ctx->job_repair.units_h = units_h;
	ctx->job_repair.log2_unit = log2_unit;
	ctx->job_repair.pic_struct = pic_struct;
	ctx->job_repair.h264_mbaff = false;
	ctx->job_repair.hevc_slices = 0;
	ctx->job_repair.valid = (cur && ref && cur != ref &&
				 units_w > 0 && units_h > 0 &&
				 log2_unit >= 4U && log2_unit <= 6U);
}

static bool gk_vdec_mdma_append_gap(__le32 *msg, u32 *num_ranges,
				    u32 *last_end_u, u32 g_start, u32 g_end,
				    u32 units_w, u32 total_units, u32 align_u)
{
	u32 a_start = round_down(g_start, align_u);
	u32 a_end = min(total_units - 1U, round_up(g_end + 1U, align_u) - 1U);
	u32 sx, sy, ex, ey;

	if (*num_ranges > 0 && a_start <= *last_end_u + 1U) {
		if (a_end <= *last_end_u)
			return true;
		ex = a_end % units_w;
		ey = a_end / units_w;
		msg[12U + (*num_ranges - 1U) * 2U + 1U] =
			cpu_to_le32((ex & 0x7ffU) | ((ey & 0x7ffU) << 16));
		*last_end_u = a_end;
		return true;
	}

	if (*num_ranges >= GK_VDEC_MDMA_MAX_RANGES)
		return false;

	sx = a_start % units_w;
	sy = a_start / units_w;
	ex = a_end % units_w;
	ey = a_end / units_w;
	msg[12U + (*num_ranges) * 2U] =
		cpu_to_le32((sx & 0x7ffU) | ((sy & 0x7ffU) << 16));
	msg[12U + (*num_ranges) * 2U + 1U] =
		cpu_to_le32((ex & 0x7ffU) | ((ey & 0x7ffU) << 16));
	(*num_ranges)++;
	*last_end_u = a_end;
	return true;
}

static int gk_vdec_repair_ranges(struct gk_vdec_ctx *ctx,
				 const struct gk_vdec_hw_result *res)
{
	struct gk_vdec_repair_info *ri = &ctx->job_repair;
	struct gk_vdec_frame_buf *cur = ri->cur;
	struct gk_vdec_frame_buf *ref = ri->ref;
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	__le32 *msg = ctx->down_msg.cpu;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 units_w = ri->units_w;
	u32 units_h = ri->units_h;
	u32 range_h, total_units, align_u;
	u32 num_ranges = 0, last_end_u = 0, i;
	s32 prev_end = -1;
	bool any_valid = false, full_frame = false;
	dma_addr_t src_dma, dst_dma;

	if (!ri->valid || !cur || !ref || cur == ref ||
	    !cur->recon_valid || !ref->recon_valid ||
	    cur->width != ref->width || cur->height != ref->height ||
	    cur->pitch != ref->pitch || cur->y_bytes != ref->y_bytes ||
	    cur->linear != ref->linear || cur->ten_bit != ref->ten_bit ||
	    cur->hfbc != ref->hfbc)
		return -EINVAL;

	src_dma = gk_vdec_frame_dma(ref);
	dst_dma = gk_vdec_frame_dma(cur);
	if (!src_dma || !dst_dma || !IS_ALIGNED(src_dma, 16) ||
	    !IS_ALIGNED(dst_dma, 16))
		return -EINVAL;

	range_h = (ri->pic_struct == 1U || ri->pic_struct == 2U) ?
		  DIV_ROUND_UP(units_h, 2U) : units_h;
	total_units = units_w * range_h;
	if (!total_units)
		return -EINVAL;

	/* Tile-aligned granularity (802 mdma_repair_cfg_not_full_repair) */
	align_u = (ri->log2_unit <= 4U) ? 8U :
		  (ri->log2_unit == 5U) ? 4U : 2U;

	if (ri->h264_mbaff) {
		struct gk_vdec_mb_range *ranges;
		int group, groups;

		if (ri->pic_struct || ri->log2_unit != 4 || res->reports > GK_VDEC_MAX_UP_REPORTS)
			return -EINVAL;

		ranges = kmalloc_array(GK_VDEC_MDMA_MAX_RANGES, sizeof(*ranges), GFP_KERNEL);
		if (!ranges)
			return -ENOMEM;

		groups = gk_vdec_h264_mbaff_repair_ranges(units_w, range_h, rep, count, ranges);
		for (group = 0; group < groups; group++) {
			if (!gk_vdec_mdma_append_gap(msg, &num_ranges, &last_end_u,
						     ranges[group].first, ranges[group].last,
						     units_w, total_units, align_u)) {
				full_frame = true;
				break;
			}
		}
		kfree(ranges);
		if (groups < 0)
			return groups;
		if (!num_ranges && !full_frame)
			return -EINVAL;
		goto write_msg;
	}

	if (ri->hevc_slices) {
		unsigned long *decoded;

		if (res->reports > GK_VDEC_MAX_UP_REPORTS)
			return -EINVAL;

		decoded = gk_vdec_hevc_repair_map(ctx, rep, count, total_units);
		if (IS_ERR(decoded))
			return PTR_ERR(decoded);

		i = find_first_zero_bit(decoded, total_units);
		while (i < total_units) {
			u32 end = find_next_bit(decoded, total_units, i);

			if (!gk_vdec_mdma_append_gap(msg, &num_ranges, &last_end_u,
						     i, end - 1, units_w,
						     total_units, align_u)) {
				full_frame = true;
				break;
			}
			i = find_next_zero_bit(decoded, total_units, end);
		}
		kfree(decoded);
		if (!num_ranges && !full_frame)
			return -EINVAL;
		goto write_msg;
	}

	/*
	 * Parse UP-msg decoded intervals before overwriting msg[0..511].
	 * GK_VDEC_DOWN_REPORT_OFF (0x32e80) is disjoint from msg[0..511].
	 */
	for (i = 0; i < count && !full_frame; i++) {
		u32 s = le32_to_cpu(rep[i * 4U + 1U]) & GENMASK(19, 0);
		u32 e = le32_to_cpu(rep[i * 4U + 2U]) & GENMASK(19, 0);

		if (s > e || e >= total_units)
			continue;
		any_valid = true;
		if ((s32)s > prev_end + 1) {
			if (!gk_vdec_mdma_append_gap(msg, &num_ranges,
						     &last_end_u,
						     (u32)(prev_end + 1),
						     s - 1U, units_w,
						     total_units, align_u))
				full_frame = true;
		}
		if ((s32)e > prev_end)
			prev_end = (s32)e;
	}

	if (!any_valid) {
		full_frame = true;
	} else if (!full_frame && prev_end + 1 < (s32)total_units) {
		if (!gk_vdec_mdma_append_gap(msg, &num_ranges, &last_end_u,
					     (u32)(prev_end + 1),
					     total_units - 1U, units_w,
					     total_units, align_u))
			full_frame = true;
	}

	if (!num_ranges)
		full_frame = true;

write_msg:
	if (full_frame) {
		num_ranges = 1U;
		msg[12] = 0;
		msg[13] = cpu_to_le32(((units_w - 1U) & 0x7ffU) |
				      (((range_h - 1U) & 0x7ffU) << 16));
	}

	gk_vdec_mdma_write_hdr(msg, src_dma, dst_dma, cur,
			       units_w, units_h, num_ranges,
			       ri->log2_unit, ri->pic_struct);

	if (cur->linear)
		return gk_vdec_linear_copy_ranges(ctx, cur, ref, msg,
						  num_ranges, units_w,
						  ri->log2_unit,
						  ri->pic_struct);

	if (!ref->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &ref->recon);
	if (!cur->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &cur->recon);

	return gk_vdec_hw_mdma(ctx->vdec, ctx->down_msg.dma);
}

int gk_vdec_mdma_repair(struct gk_vdec_ctx *ctx,
			const struct gk_vdec_hw_result *res)
{
	int ret;

	if (!res->needs_repair)
		return 0;
	if (WARN_ON_ONCE(!ctx->job_repair.cur))
		return -EIO;

	/* Concealment improves the picture but cannot restore its integrity. */
	ctx->job_repair.cur->decode_error = true;
	ret = gk_vdec_repair_ranges(ctx, res);
	if (ret) {
		atomic64_inc(&ctx->vdec->jobs_err);
		dev_warn_ratelimited(ctx->vdec->dev, "VDH concealment failed: %d\n", ret);
	}
	/* Without usable references or ranges, present the damaged reconstruction. */
	return ret == -EINVAL ? 0 : ret;
}

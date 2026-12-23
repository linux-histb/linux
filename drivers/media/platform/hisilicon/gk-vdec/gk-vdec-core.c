// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C V4L2 M2M stateless video decoder core.
 *
 * Completely independent from HiSilicon CV200/MV310 histb-vdec so shared
 * HiSilicon platforms have zero regression surface.
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#if IS_ENABLED(CONFIG_VIDEOBUF2_VMALLOC)
#include <media/videobuf2-vmalloc.h>
#endif

#include "gk-vdec.h"

/* Factory pdt_init / pdt_get_dec_cap (0x007728b8, 0x00773a44) OTP SKU gate */
#define GK_SC_SYSID_OFF		0x0ee0U
#define GK_SC_SYSID_GK6323V100C	0xc3010200U
#define GK_PERI_OTP_OFF		0x0840U
#define GK_PERI_OTP_SKU_MASK	GENMASK(20, 16)

int gk_vdec_uv_order_override = -1;
module_param_named(uv_order, gk_vdec_uv_order_override, int, 0644);
MODULE_PARM_DESC(uv_order, "Override VDH DOWN+0x20 tunnel_line_num (-1=auto/1)");

int gk_vdec_force_linear = -1;
module_param_named(force_linear, gk_vdec_force_linear, int, 0644);
MODULE_PARM_DESC(force_linear,
		 "Override VDH linear output (-1=auto linear 8-bit progressive, 0=tiled, 1=linear)");

int gk_vdec_hfbc = -1;
module_param_named(hfbc, gk_vdec_hfbc, int, 0644);
MODULE_PARM_DESC(hfbc,
		 "VDH HFBC lossless compression (-1=auto >=4K with VPSS, 0=off, 1=force with VPSS)");

static bool gk_vdec_otp_sku_gate;
module_param_named(otp_sku_gate, gk_vdec_otp_sku_gate, bool, 0644);
MODULE_PARM_DESC(otp_sku_gate,
		 "Enforce factory software OTP SKU VP9/AVS2 gate (default=0)");

static const u32 gk_vdec_out_formats[] = {
	V4L2_PIX_FMT_H264_SLICE,
	/* Stateless H.264 MVC extension (uses H264_SLICE controls + NAL-20) */
	V4L2_PIX_FMT_H264_MVC,
	V4L2_PIX_FMT_HEVC_SLICE,
	V4L2_PIX_FMT_VP9_FRAME,
	V4L2_PIX_FMT_MPEG2_SLICE,
	V4L2_PIX_FMT_MPEG1,
	V4L2_PIX_FMT_MPEG4,
	V4L2_PIX_FMT_VC1_ANNEX_G,
	V4L2_PIX_FMT_VC1_ANNEX_L,
	V4L2_PIX_FMT_VP6,
	V4L2_PIX_FMT_VP6F,
	V4L2_PIX_FMT_VP6A,
	V4L2_PIX_FMT_VP8_FRAME,
	V4L2_PIX_FMT_AVS_SLICE,
	V4L2_PIX_FMT_AVS2,
};

static const u32 gk_vdec_cap_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_P010,
	V4L2_PIX_FMT_HISTB_TILED_10,
};

const struct v4l2_event gk_vdec_eos_event = {
	.type = V4L2_EVENT_EOS,
};

static bool gk_vdec_out_fmt_enabled(const struct gk_vdec_dev *vdec, u32 fourcc)
{
	if (!gk_vdec_otp_sku_gate)
		return true;
	if (fourcc == V4L2_PIX_FMT_VP9_FRAME && vdec->disable_vp9)
		return false;
	if (fourcc == V4L2_PIX_FMT_AVS2 && vdec->disable_avs2)
		return false;
	return true;
}

bool gk_vdec_src_is_stateful(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_AVS2 ||
	       fourcc == V4L2_PIX_FMT_MPEG1 ||
	       fourcc == V4L2_PIX_FMT_MPEG4 ||
	       fourcc == V4L2_PIX_FMT_VC1_ANNEX_G ||
	       fourcc == V4L2_PIX_FMT_VC1_ANNEX_L ||
	       fourcc == V4L2_PIX_FMT_VP6 ||
	       fourcc == V4L2_PIX_FMT_VP6F ||
	       fourcc == V4L2_PIX_FMT_VP6A;
}

static bool gk_vdec_src_supports_10bit(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_HEVC_SLICE ||
	       fourcc == V4L2_PIX_FMT_VP9_FRAME ||
	       fourcc == V4L2_PIX_FMT_AVS2;
}

bool gk_vdec_want_hfbc(struct gk_vdec_ctx *ctx, u32 width, u32 height,
		       bool progressive)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	u32 fourcc = ctx->src_fmt.pixelformat;
	u64 aligned_px;

	if (!progressive || !vdec->vpss || vdec->hfbc_vpss_broken)
		return false;
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10)
		return false;
	if (width < 32U || width > 4096U || height < 16U || height > 2304U ||
	    (width & 3U) || (height & 3U))
		return false;
	if (ctx->dst_fmt.pixelformat != V4L2_PIX_FMT_P010 &&
	    !IS_ALIGNED(ctx->dst_fmt.bytesperline, 16U))
		return false;
	if (gk_vdec_force_linear == 1)
		return false;
	if (fourcc != V4L2_PIX_FMT_H264_SLICE &&
	    fourcc != V4L2_PIX_FMT_HEVC_SLICE &&
	    fourcc != V4L2_PIX_FMT_VP9_FRAME &&
	    fourcc != V4L2_PIX_FMT_AVS2)
		return false;
	if (gk_vdec_hfbc == 0)
		return false;
	if (gk_vdec_hfbc == 1)
		return true;

	aligned_px = (u64)ALIGN(width, 64U) * ALIGN(height, 64U);
	return aligned_px > GK_VDEC_HFBC_PIX_THRESH;
}

bool gk_vdec_want_linear(struct gk_vdec_ctx *ctx, u32 width, u32 height,
			 bool ten_bit, bool progressive, bool hfbc)
{
	if (ten_bit || hfbc || !progressive)
		return false;
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 ||
	    ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10)
		return false;
	if (gk_vdec_force_linear >= 0)
		return !!gk_vdec_force_linear;
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_MVC)
		return false;
	return true;
}

u32 gk_vdec_uv_order(const struct gk_vdec_ctx *ctx, bool linear, bool hfbc)
{
	if (gk_vdec_uv_order_override >= 0)
		return (u32)gk_vdec_uv_order_override;
	/*
	 * Factory 802 dec_hal_write_pub_msg/vct_log_show_default and live
	 * GK6323V100C silicon tests prove DOWN+0x20 is tunnel_line_num
	 * (default 1), not a chroma-order switch: VDH always writes NV21 (V,U)
	 * in linear and tiled modes. Returning 1 keeps zero-copy NV21 direct
	 * capture while swapping chroma cleanly for NV12.
	 */
	return 1U;
}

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
		buf->cpu = dma_alloc_coherent(vdec->dev, size, &buf->dma,
					      GFP_KERNEL);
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

static void gk_vdec_reclaim_frame_bufs(struct gk_vdec_ctx *ctx,
				       struct gk_vdec_frame_buf *target,
				       size_t recon_size, size_t pmv_size,
				       bool want_direct, bool reclaim_non_apc)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	unsigned int i;

	for (i = 0; i < cap_vq->max_num_buffers; i++) {
		struct vb2_buffer *vb = cap_vq->bufs[i];
		struct gk_vdec_frame_buf *cand;

		if (!vb)
			continue;
		cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
		if (cand == target || cand->apc_slot != GK_VDEC_APC_INVALID)
			continue;
		if (!cand->recon.cpu && !cand->pmv.cpu)
			continue;
		/*
		 * For codecs where references can reappear outside the current
		 * request DPB (H.264 MMCO, VP9 8-slot DPB), only reclaim buffers
		 * that userspace has already re-queued for overwrite.
		 */
		if (!reclaim_non_apc && vb->state != VB2_BUF_STATE_QUEUED)
			continue;

		/* Steal matching recon+pmv directly into target to avoid CMA churn */
		if (!want_direct && !target->recon.cpu && !target->pmv.cpu &&
		    cand->recon.cpu && cand->recon.size >= recon_size &&
		    cand->pmv.cpu && cand->pmv.size >= pmv_size) {
			target->recon = cand->recon;
			target->pmv = cand->pmv;
			memset(&cand->recon, 0, sizeof(cand->recon));
			memset(&cand->pmv, 0, sizeof(cand->pmv));
			cand->recon_valid = false;
			cand->direct_capture = false;
			continue;
		}

		gk_vdec_release_frame_buf(ctx, cand);
	}
}

int gk_vdec_ensure_frame_buf_ex(struct gk_vdec_ctx *ctx,
				struct gk_vdec_frame_buf *frame,
				struct vb2_v4l2_buffer *dst,
				u32 width, u32 height, bool linear,
				bool ten_bit, bool hfbc,
				bool reclaim_non_apc)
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
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t dst_size = vb2_plane_size(&dst->vb2_buf, 0);
	u32 uv_order = gk_vdec_uv_order(ctx, linear, hfbc);
	bool want_direct;
	int ret;

	/*
	 * Direct zero-copy decode into CAPTURE vb2 buffer when either:
	 *  - 8-bit uncompressed linear output matching CAPTURE pitch & UV order, or
	 *  - 10-bit uncompressed tiled output for V4L2_PIX_FMT_HISTB_TILED_10.
	 */
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) {
		want_direct = !linear && ten_bit && !hfbc &&
			      ctx->dst_fmt.bytesperline == pitch &&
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
		gk_vdec_reclaim_frame_bufs(ctx, frame, recon_size, pmv_size,
					   want_direct, reclaim_non_apc);
		return 0;
	}

	gk_vdec_release_frame_buf(ctx, frame);
	gk_vdec_reclaim_frame_bufs(ctx, frame, recon_size, pmv_size,
				   want_direct, reclaim_non_apc);

	if (!want_direct && !frame->recon.cpu) {
		/* Cached non-coherent recon enables fast CPU detile fallback */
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
	frame->avs.valid = false;
	frame->recon_valid = false;
	frame->direct_capture = false;
	frame->hfbc = false;
	frame->head_stride = 0;
	frame->head_y_size = 0;
	frame->uv_order_nv12 = false;
	frame->decode_error = false;
	gk_vdec_dma_free(ctx->vdec, &frame->recon);
	gk_vdec_dma_free(ctx->vdec, &frame->pmv);
}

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
	msg[9] = cpu_to_le32(fmt->y_bytes_2b);
	msg[10] = cpu_to_le32(fmt->y_bytes_2b);
	msg[11] = cpu_to_le32(fmt->pitch);
}

static int gk_vdec_mdma_copy_to_dma(struct gk_vdec_ctx *ctx,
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

	dst_dma = gk_vdec_frame_dma(dst);
	if (!dst->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &dst->recon);

	ret = gk_vdec_mdma_copy_to_dma(ctx, dst_dma, src, log2_unit, pic_struct);
	if (!ret)
		return 0;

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

int gk_vdec_mdma_repair(struct gk_vdec_ctx *ctx,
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

	if (!num_ranges && res->needs_repair)
		full_frame = true;
	if (!num_ranges && !full_frame)
		return 0;

	if (full_frame) {
		num_ranges = 1U;
		msg[12] = 0;
		msg[13] = cpu_to_le32(((units_w - 1U) & 0x7ffU) |
				      (((range_h - 1U) & 0x7ffU) << 16));
	}

	gk_vdec_mdma_write_hdr(msg, src_dma, dst_dma, cur,
			       units_w, units_h, num_ranges,
			       ri->log2_unit, ri->pic_struct);

	if (!ref->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &ref->recon);
	if (!cur->direct_capture)
		gk_vdec_dma_sync_for_device(ctx->vdec, &cur->recon);

	return gk_vdec_hw_mdma(ctx->vdec, ctx->down_msg.dma);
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

static int gk_vdec_vpss_detile(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame,
			       struct vb2_v4l2_buffer *dst,
			       u32 copy_w, u32 copy_h)
{
	struct histb_vpss_frame vframe = {};
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t dst_size = vb2_plane_size(&dst->vb2_buf, 0);

	if (!ctx->vdec->vpss || !dst_dma || !frame->recon.dma)
		return -ENODEV;

	vframe.input_dma = frame->recon.dma;
	vframe.input_size = frame->recon.size;
	vframe.output_dma = dst_dma;
	vframe.output_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
	vframe.output_size = dst_size;
	vframe.input_width = frame->width;
	vframe.input_height = frame->height;
	vframe.width = copy_w;
	vframe.height = copy_h;
	vframe.input_stride = frame->pitch;
	vframe.input_height_align = 64U;
	vframe.output_stride = ctx->dst_fmt.bytesperline;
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

int gk_vdec_present_frame(struct gk_vdec_ctx *ctx,
			  struct gk_vdec_frame_buf *frame,
			  struct vb2_v4l2_buffer *dst)
{
	u32 dst_stride = ctx->dst_fmt.bytesperline;
	u32 dst_h = ctx->dst_fmt.height;
	size_t payload;
	u32 copy_w = min(frame->width, ctx->dst_fmt.width);
	u32 copy_h = min(frame->height, dst_h);
	u8 *dst_cpu, *src_cpu, *src_uv, *dst_uv;
	u32 y;
	bool swap_uv;

	if (frame->decode_error)
		dst->flags |= V4L2_BUF_FLAG_ERROR;

	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10)
		payload = ctx->dst_fmt.sizeimage;
	else
		payload = (size_t)dst_stride * (dst_h + DIV_ROUND_UP(dst_h, 2U));

	if (frame->direct_capture) {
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
		dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);

		if (dst_size < frame_bytes || frame->recon.size < frame_bytes) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -ENOSPC;
		}
		if (ctx->dst_fmt.bytesperline == frame->pitch &&
		    !gk_vdec_mdma_copy_to_dma(ctx, dst_dma, frame, 6U, 0U)) {
			vb2_set_plane_payload(&dst->vb2_buf, 0,
					      min_t(size_t, payload, dst_size));
			return 0;
		}
		dst_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
		if (!dst_cpu || !frame->recon.cpu) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			return -EIO;
		}
		gk_vdec_dma_sync_for_cpu(ctx->vdec, &frame->recon);
		memcpy(dst_cpu, frame->recon.cpu, frame_bytes);
		vb2_set_plane_payload(&dst->vb2_buf, 0,
				      min_t(size_t, payload, frame_bytes));
		return 0;
	}

	/* Hardware detile / HFBC decompress via VPSS when available */
	if ((!frame->linear || frame->hfbc) && ctx->vdec->vpss &&
	    !frame->monochrome) {
		int vret = gk_vdec_vpss_detile(ctx, frame, dst, copy_w, copy_h);

		if (!vret) {
			vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
			return 0;
		}
		if (frame->hfbc) {
			if (vret == -EOPNOTSUPP) {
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

	gk_vdec_dma_sync_for_cpu(ctx->vdec, &frame->recon);

	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 && frame->ten_bit) {
		swap_uv = !frame->uv_order_nv12;
		gk_vdec_detile_p010((__le16 *)dst_cpu, dst_stride / sizeof(__le16),
				    dst_h, frame, copy_w, copy_h, swap_uv);
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return 0;
	}

	src_cpu = frame->recon.cpu;
	src_uv = src_cpu + frame->y_bytes;
	dst_uv = dst_cpu + (size_t)dst_stride * dst_h;
	swap_uv = (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV12) ?
		  !frame->uv_order_nv12 : frame->uv_order_nv12;

	if (!frame->linear) {
		gk_vdec_detile_y(dst_cpu, dst_stride, src_cpu, frame->pitch,
				 copy_w, copy_h);
		if (frame->monochrome)
			memset(dst_uv, 0x80, (size_t)dst_stride * DIV_ROUND_UP(dst_h, 2U));
		else
			gk_vdec_detile_uv(dst_uv, dst_stride, src_uv,
					  frame->pitch, copy_w,
					  DIV_ROUND_UP(copy_h, 2U), swap_uv);
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return 0;
	}

	if (dst_stride == frame->pitch && copy_h == frame->height) {
		memcpy(dst_cpu, src_cpu, (size_t)dst_stride * copy_h);
	} else {
		for (y = 0; y < copy_h; y++)
			memcpy(dst_cpu + (size_t)y * dst_stride,
			       src_cpu + (size_t)y * frame->pitch,
			       copy_w);
	}

	copy_w = ALIGN(copy_w, 2);
	if (frame->monochrome) {
		memset(dst_uv, 0x80, (size_t)dst_stride * DIV_ROUND_UP(dst_h, 2));
	} else if (dst_stride == frame->pitch && copy_h == frame->height) {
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

	vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
	return 0;
}

void *gk_vdec_find_ctrl_data(struct gk_vdec_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_handler, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

struct gk_vdec_frame_buf *gk_vdec_find_ref_by_ts(struct gk_vdec_ctx *ctx,
						 u64 ts)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct vb2_buffer *vb;

	vb = vb2_find_buffer(cap_vq, ts);
	if (!vb)
		return NULL;
	return vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
}

/* ---------- V4L2 Format Negotiation ---------- */

static bool gk_vdec_src_mb_aligned(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_H264_SLICE ||
	       fourcc == V4L2_PIX_FMT_H264_MVC;
}

void gk_vdec_fill_cap_fmt(struct v4l2_pix_format *pix,
			  const struct v4l2_pix_format *src)
{
	bool mb_align = gk_vdec_src_mb_aligned(src->pixelformat);
	u32 w = pix->width ?: src->width;
	u32 h = pix->height ?: src->height;
	bool supports_10 = gk_vdec_src_supports_10bit(src->pixelformat);
	bool p010 = (pix->pixelformat == V4L2_PIX_FMT_P010) && supports_10;
	bool ht10 = (pix->pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) &&
		    supports_10;

	if (mb_align) {
		w = ALIGN(w, 16U);
		h = ALIGN(h, 16U);
	}
	w = clamp_t(u32, w, GK_VDEC_MIN_WIDTH, GK_VDEC_MAX_WIDTH);
	h = clamp_t(u32, h, GK_VDEC_MIN_HEIGHT, GK_VDEC_MAX_HEIGHT);

	if (ht10) {
		u32 pitch = gk_vdec_vdh_pitch(w);

		pix->pixelformat = V4L2_PIX_FMT_HISTB_TILED_10;
		pix->bytesperline = pitch;
		pix->sizeimage = gk_vdec_recon_size(pitch, h, true);
	} else if (p010) {
		pix->pixelformat = V4L2_PIX_FMT_P010;
		pix->bytesperline = ALIGN(w, 2U) * 2U;
		pix->sizeimage = pix->bytesperline * (h + DIV_ROUND_UP(h, 2U));
	} else {
		if (pix->pixelformat != V4L2_PIX_FMT_NV21)
			pix->pixelformat = V4L2_PIX_FMT_NV12;
		if (gk_vdec_force_linear != 0 &&
		    src->pixelformat != V4L2_PIX_FMT_H264_MVC) {
			u32 pitch = gk_vdec_vdh_pitch(w);

			pix->bytesperline = pitch;
			pix->sizeimage = gk_vdec_recon_size(pitch, h, false);
		} else {
			pix->bytesperline = ALIGN(w, 64U);
			pix->sizeimage = pix->bytesperline * (h + DIV_ROUND_UP(h, 2U));
		}
	}

	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = src->colorspace ?: V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = src->ycbcr_enc;
	pix->quantization = src->quantization;
	pix->xfer_func = src->xfer_func;
}

static void gk_vdec_fill_out_fmt(const struct gk_vdec_dev *vdec,
				 struct v4l2_pix_format *pix)
{
	u32 fourcc = pix->pixelformat;
	u32 w = pix->width ?: GK_VDEC_DEFAULT_WIDTH;
	u32 h = pix->height ?: GK_VDEC_DEFAULT_HEIGHT;
	unsigned int i;
	bool valid = false;

	for (i = 0; i < ARRAY_SIZE(gk_vdec_out_formats); i++) {
		if (gk_vdec_out_formats[i] == fourcc &&
		    gk_vdec_out_fmt_enabled(vdec, fourcc)) {
			valid = true;
			break;
		}
	}
	if (!valid)
		fourcc = V4L2_PIX_FMT_H264_SLICE;

	if (gk_vdec_src_mb_aligned(fourcc)) {
		w = ALIGN(w, 16U);
		h = ALIGN(h, 16U);
	}
	w = clamp_t(u32, w, GK_VDEC_MIN_WIDTH, GK_VDEC_MAX_WIDTH);
	h = clamp_t(u32, h, GK_VDEC_MIN_HEIGHT, GK_VDEC_MAX_HEIGHT);

	pix->pixelformat = fourcc;
	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = 0;
	{
		u32 max_out = (w <= 1920U && h <= 1088U) ?
			      SZ_2M : (GK_VDEC_MAX_BITSTREAM / 2U);

		pix->sizeimage = clamp_t(u32,
					 pix->sizeimage ?: GK_VDEC_DEFAULT_BITSTREAM,
					 SZ_64K, max_out);
	}
	if (!pix->colorspace)
		pix->colorspace = V4L2_COLORSPACE_REC709;
}

/* ---------- V4L2 M2M device_run ---------- */

void gk_vdec_complete_empty_last(struct gk_vdec_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (dst) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	}
	v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
}

static int gk_vdec_job_ready(void *priv)
{
	struct gk_vdec_ctx *ctx = priv;

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_AVS2:
		return gk_vdec_avs2_job_ready(ctx);
	case V4L2_PIX_FMT_MPEG1:
		return gk_vdec_mpeg1_job_ready(ctx);
	case V4L2_PIX_FMT_MPEG4:
		return gk_vdec_mpeg4_job_ready(ctx);
	case V4L2_PIX_FMT_VC1_ANNEX_G:
	case V4L2_PIX_FMT_VC1_ANNEX_L:
		return gk_vdec_vc1_job_ready(ctx);
	case V4L2_PIX_FMT_VP6:
	case V4L2_PIX_FMT_VP6F:
	case V4L2_PIX_FMT_VP6A:
		return gk_vdec_vp6_job_ready(ctx);
	default:
		return 1;
	}
}

static void gk_vdec_device_run(void *priv)
{
	struct gk_vdec_ctx *ctx = priv;
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct vb2_v4l2_buffer *src, *dst;
	struct media_request *src_req;
	struct gk_vdec_hw_result res;
	bool run_hw = false;
	bool held;
	int ret;

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2) {
		gk_vdec_avs2_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1) {
		gk_vdec_mpeg1_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4) {
		gk_vdec_mpeg4_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L) {
		gk_vdec_vc1_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A) {
		gk_vdec_vp6_device_run(ctx);
		return;
	}

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src || !dst)
		return;

	ctx->job_repair.valid = false;
	src_req = src->vb2_buf.req_obj.req;
	if (src_req)
		v4l2_ctrl_request_setup(src_req, &ctx->ctrl_handler);

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_H264_MVC:
		ret = gk_vdec_h264_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_HEVC_SLICE:
		ret = gk_vdec_hevc_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_VP9_FRAME:
		ret = gk_vdec_vp9_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_MPEG2_SLICE:
		ret = gk_vdec_mpeg2_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_VP8_FRAME:
		ret = gk_vdec_vp8_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_AVS_SLICE:
		ret = gk_vdec_avs_run(ctx, src, dst, &run_hw);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_handler);

	if (ret) {
		dev_err_ratelimited(vdec->dev, "codec 0x%08x prepare failed: %d\n",
				    ctx->src_fmt.pixelformat, ret);
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		ctx->vp9_pending_valid = false;
		ctx->vp8_pending_valid = false;
		vb2_to_gk_frame(dst)->avs.valid = false;
		src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		v4l2_m2m_buf_copy_metadata(src, dst, true);
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		return;
	}

	if (!run_hw) {
		/* Non-final slice of multi-slice frame: hold CAPTURE, return OUTPUT */
		src->flags |= V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_DONE);
		return;
	}

	ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma, ctx->job_inner_ram, &res);
	if (!ret && res.needs_repair) {
		int rret = gk_vdec_mdma_repair(ctx, &res);

		if (rret) {
			dev_warn_ratelimited(vdec->dev,
					     "VDH partial/error concealment failed: %d\n",
					     rret);
			dst->flags |= V4L2_BUF_FLAG_ERROR;
			atomic64_inc(&vdec->jobs_err);
			/*
			 * If no reference exists (-EINVAL), preserve the good
			 * macroblocks VDH wrote and still present with ERROR
			 * flag; fail the frame only on MDMA hardware failure.
			 */
			if (rret != -EINVAL)
				ret = rret;
		}
	}
	if (!ret) {
		switch (ctx->src_fmt.pixelformat) {
		case V4L2_PIX_FMT_HEVC_SLICE:
			gk_vdec_hevc_check_report(ctx, &res);
			break;
		case V4L2_PIX_FMT_VP9_FRAME:
			gk_vdec_vp9_check_report(ctx, &res);
			gk_vdec_vp9_commit_state(ctx);
			break;
		case V4L2_PIX_FMT_MPEG2_SLICE:
			gk_vdec_mpeg2_check_report(ctx, &res);
			break;
		case V4L2_PIX_FMT_VP8_FRAME:
			gk_vdec_vp8_check_report(ctx, &res);
			gk_vdec_vp8_commit_state(ctx);
			break;
		case V4L2_PIX_FMT_AVS_SLICE:
			gk_vdec_avs_check_report(ctx, &res);
			gk_vdec_avs_commit_state(ctx, vb2_to_gk_frame(dst));
			break;
		default:
			gk_vdec_h264_check_report(ctx, &res);
			break;
		}
	}

	held = (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_SLICE ||
		ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_MVC) &&
	       ctx->h264_pending_field;

	v4l2_m2m_buf_copy_metadata(src, dst, true);
	src->sequence = ctx->src_seq++;

	if (!ret && !held) {
		ret = gk_vdec_present_frame(ctx, vb2_to_gk_frame(dst), dst);
		if (ret) {
			vb2_to_gk_frame(dst)->recon_valid = false;
			dst->flags |= V4L2_BUF_FLAG_ERROR;
		}
	}

	if (!ret) {
		if (held) {
			src->flags |= V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		} else {
			src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
			dst->sequence = ctx->dst_seq++;
		}
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_DONE);
	} else {
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		ctx->vp9_pending_valid = false;
		ctx->vp8_pending_valid = false;
		vb2_to_gk_frame(dst)->avs.valid = false;
		src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
	}
}

static const struct v4l2_m2m_ops gk_vdec_m2m_ops = {
	.device_run	= gk_vdec_device_run,
	.job_ready	= gk_vdec_job_ready,
};

/* ---------- VB2 Queue Operations ---------- */

static int gk_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	u32 size = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		   ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type) &&
	    gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat) &&
	    !*nbuffers)
		*nbuffers = 2U;

	if (*nplanes)
		return (*nplanes == 1 && sizes[0] >= size) ? 0 : -EINVAL;

	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int gk_vdec_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static int gk_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		   ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void gk_vdec_buf_cleanup(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		gk_vdec_release_frame_buf(ctx,
					  vb2_to_gk_frame(to_vb2_v4l2_buffer(vb)));
}

static int gk_vdec_buf_init(struct vb2_buffer *vb)
{
	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		struct gk_vdec_frame_buf *frame =
			vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
		frame->apc_slot = GK_VDEC_APC_INVALID;
		frame->vp9_slot_id = GK_VDEC_APC_INVALID;
	}
	return 0;
}

static void gk_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void gk_vdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (vb->req_obj.req)
		v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_handler);
}

static int gk_vdec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	bool is_output = V4L2_TYPE_IS_OUTPUT(vq->type);

	if (is_output) {
		ctx->src_seq = 0;
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		if (!ctx->down_msg.cpu) {
			int ret = gk_vdec_dma_alloc(ctx->vdec, &ctx->down_msg,
						    GK_VDEC_DOWN_SIZE, false);

			if (ret)
				return ret;
		}
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2) {
			int ret = gk_vdec_avs2_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1) {
			int ret = gk_vdec_mpeg1_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4) {
			int ret = gk_vdec_mpeg4_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
			   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L) {
			int ret = gk_vdec_vc1_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
			   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
			   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A) {
			int ret = gk_vdec_vp6_alloc(ctx);

			if (ret)
				return ret;
		}
	} else {
		ctx->dst_seq = 0;
	}

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		gk_vdec_avs2_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		gk_vdec_mpeg1_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		gk_vdec_mpeg4_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		gk_vdec_vc1_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A)
		gk_vdec_vp6_start_streaming(ctx, is_output);
	return 0;
}

static void gk_vdec_stop_streaming(struct vb2_queue *vq)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;
	bool is_output = V4L2_TYPE_IS_OUTPUT(vq->type);

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		gk_vdec_avs2_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		gk_vdec_mpeg1_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		gk_vdec_mpeg4_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		gk_vdec_vc1_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A)
		gk_vdec_vp6_stop_streaming(ctx, is_output);

	if (is_output) {
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx))) {
			if (vbuf->vb2_buf.req_obj.req)
				v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
							   &ctx->ctrl_handler);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		if (gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat))
			v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	} else {
		gk_vdec_h264_reset_apc(ctx);
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx))) {
			vbuf->is_held = false;
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
	}
}


static const struct vb2_ops gk_vdec_qops = {
	.queue_setup		= gk_vdec_queue_setup,
	.buf_out_validate	= gk_vdec_buf_out_validate,
	.buf_init		= gk_vdec_buf_init,
	.buf_prepare		= gk_vdec_buf_prepare,
	.buf_cleanup		= gk_vdec_buf_cleanup,
	.buf_queue		= gk_vdec_buf_queue,
	.buf_request_complete	= gk_vdec_buf_request_complete,
	.start_streaming	= gk_vdec_start_streaming,
	.stop_streaming		= gk_vdec_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

static int gk_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct gk_vdec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &gk_vdec_qops;
#if IS_ENABLED(CONFIG_VIDEOBUF2_VMALLOC)
	src_vq->mem_ops = &vb2_vmalloc_memops;
#else
	src_vq->mem_ops = &vb2_dma_contig_memops;
#endif
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vdec->dev_mutex;
	src_vq->dev = ctx->vdec->dev;
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;
	src_vq->subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct gk_vdec_frame_buf);
	dst_vq->ops = &gk_vdec_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vdec->dev_mutex;
	dst_vq->dev = ctx->vdec->dev;

	return vb2_queue_init(dst_vq);
}

/* ---------- V4L2 IOCTLs ---------- */

static int gk_vdec_querycap(struct file *file, void *priv,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, GK_VDEC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Goke GK6323V100C VDH decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" GK_VDEC_NAME, sizeof(cap->bus_info));
	return 0;
}

static int gk_vdec_enum_fmt_out(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	unsigned int i, idx = 0;

	for (i = 0; i < ARRAY_SIZE(gk_vdec_out_formats); i++) {
		if (!gk_vdec_out_fmt_enabled(ctx->vdec, gk_vdec_out_formats[i]))
			continue;
		if (idx == f->index) {
			f->pixelformat = gk_vdec_out_formats[i];
			return 0;
		}
		idx++;
	}
	return -EINVAL;
}

static int gk_vdec_enum_fmt_cap(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	u32 count = gk_vdec_src_supports_10bit(ctx->src_fmt.pixelformat) ?
		    ARRAY_SIZE(gk_vdec_cap_formats) : 2U;

	if (f->index >= count)
		return -EINVAL;
	f->pixelformat = gk_vdec_cap_formats[f->index];
	return 0;
}

static int gk_vdec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix = ctx->src_fmt;
	else
		f->fmt.pix = ctx->dst_fmt;
	return 0;
}

static int gk_vdec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		gk_vdec_fill_out_fmt(ctx->vdec, &f->fmt.pix);
	else
		gk_vdec_fill_cap_fmt(&f->fmt.pix, &ctx->src_fmt);
	return 0;
}

static int gk_vdec_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		struct vb2_queue *peer_vq =
			v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
		bool stateful;

		if (vb2_is_busy(peer_vq))
			return -EBUSY;

		gk_vdec_fill_out_fmt(ctx->vdec, &f->fmt.pix);
		ctx->src_fmt = f->fmt.pix;
		stateful = gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat);
		vq->supports_requests = !stateful;
		vq->requires_requests = !stateful;
		if (stateful)
			vq->subsystem_flags &=
				~VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
		else
			vq->subsystem_flags |=
				VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;

		v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, stateful);
		v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, stateful);
		ctx->fh.m2m_ctx->ignore_cap_streaming = stateful;

		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_AVS2) {
			gk_vdec_avs2_free(ctx);
			ctx->avs2_ten_bit = false;
		}
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_MPEG1)
			gk_vdec_mpeg1_free(ctx);
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_MPEG4)
			gk_vdec_mpeg4_free(ctx);
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VC1_ANNEX_G &&
		    ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VC1_ANNEX_L)
			gk_vdec_vc1_free(ctx);
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VP6 &&
		    ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VP6F &&
		    ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VP6A)
			gk_vdec_vp6_free(ctx);

		ctx->dst_fmt.width = ctx->src_fmt.width;
		ctx->dst_fmt.height = ctx->src_fmt.height;
		gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);
	} else {
		gk_vdec_fill_cap_fmt(&f->fmt.pix, &ctx->src_fmt);
		ctx->dst_fmt = f->fmt.pix;
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
			gk_vdec_avs2_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
			gk_vdec_mpeg1_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
			gk_vdec_mpeg4_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
		    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
			gk_vdec_vc1_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
		    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
		    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A)
			gk_vdec_vp6_set_capture_configured(ctx);
	}
	return 0;
}

static int gk_vdec_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	unsigned int i;
	bool found = false;

	if (fsize->index != 0)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(gk_vdec_out_formats); i++)
		if (gk_vdec_out_formats[i] == fsize->pixel_format &&
		    gk_vdec_out_fmt_enabled(ctx->vdec, fsize->pixel_format))
			found = true;
	for (i = 0; i < ARRAY_SIZE(gk_vdec_cap_formats); i++)
		if (gk_vdec_cap_formats[i] == fsize->pixel_format)
			found = true;
	if (!found)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = GK_VDEC_MIN_WIDTH;
	fsize->stepwise.max_width = GK_VDEC_MAX_WIDTH;
	fsize->stepwise.step_width = gk_vdec_src_mb_aligned(fsize->pixel_format) ? 16 : 1;
	fsize->stepwise.min_height = GK_VDEC_MIN_HEIGHT;
	fsize->stepwise.max_height = GK_VDEC_MAX_HEIGHT;
	fsize->stepwise.step_height = gk_vdec_src_mb_aligned(fsize->pixel_format) ? 16 : 1;
	return 0;
}

static int gk_vdec_g_selection(struct file *file, void *priv,
			       struct v4l2_selection *s)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	u32 disp_w = ctx->dst_fmt.width;
	u32 disp_h = ctx->dst_fmt.height;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
			gk_vdec_avs2_get_display_size(ctx, &disp_w, &disp_h);
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = disp_w;
		s->r.height = disp_h;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->dst_fmt.width;
		s->r.height = ctx->dst_fmt.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gk_vdec_try_decoder_cmd(struct file *file, void *priv,
				   struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat))
		return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	return v4l2_m2m_ioctl_stateless_try_decoder_cmd(file, priv, dc);
}

static int gk_vdec_decoder_cmd(struct file *file, void *priv,
			       struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	int ret;

	ret = gk_vdec_try_decoder_cmd(file, priv, dc);
	if (ret)
		return ret;

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		return gk_vdec_avs2_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		return gk_vdec_mpeg1_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		return gk_vdec_mpeg4_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		return gk_vdec_vc1_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A)
		return gk_vdec_vp6_decoder_cmd(ctx, dc);

	return v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, dc);
}

static int gk_vdec_subscribe_event(struct v4l2_fh *fh,
				   const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops gk_vdec_ioctl_ops = {
	.vidioc_querycap		= gk_vdec_querycap,
	.vidioc_enum_fmt_vid_out	= gk_vdec_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= gk_vdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_out		= gk_vdec_g_fmt,
	.vidioc_g_fmt_vid_cap		= gk_vdec_g_fmt,
	.vidioc_try_fmt_vid_out		= gk_vdec_try_fmt,
	.vidioc_try_fmt_vid_cap		= gk_vdec_try_fmt,
	.vidioc_s_fmt_vid_out		= gk_vdec_s_fmt,
	.vidioc_s_fmt_vid_cap		= gk_vdec_s_fmt,
	.vidioc_enum_framesizes		= gk_vdec_enum_framesizes,
	.vidioc_g_selection		= gk_vdec_g_selection,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd		= gk_vdec_try_decoder_cmd,
	.vidioc_decoder_cmd		= gk_vdec_decoder_cmd,
	.vidioc_subscribe_event		= gk_vdec_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ---------- V4L2 Controls ---------- */

static const struct v4l2_ctrl_config gk_vdec_ctrls[] = {
	{ .id = V4L2_CID_STATELESS_H264_DECODE_PARAMS },
	{ .id = V4L2_CID_STATELESS_H264_SPS },
	{ .id = V4L2_CID_STATELESS_H264_PPS },
	{ .id = V4L2_CID_STATELESS_H264_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_H264_PRED_WEIGHTS },
	{ .id = V4L2_CID_STATELESS_H264_SLICE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.min = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.max = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.def = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_H264_START_CODE,
		.min = V4L2_STATELESS_H264_START_CODE_NONE,
		.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_H264_START_CODE_NONE,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
		.max = V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH,
		.menu_skip_mask = BIT_ULL(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED) |
				  GENMASK_ULL(V4L2_MPEG_VIDEO_H264_PROFILE_SCALABLE_HIGH_INTRA,
					      V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_10),
		.def = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.max = V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
	},
	/* H.265 / HEVC stateless controls (Main 8-bit & Main10 10-bit) */
	{ .id = V4L2_CID_STATELESS_HEVC_SPS },
	{ .id = V4L2_CID_STATELESS_HEVC_PPS },
	{ .id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
		.dims = { GK_VDEC_HEVC_MAX_SLICES },
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS,
		.dims = { GK_VDEC_HEVC_MAX_ENTRY_POINTS },
		.max = U32_MAX,
		.step = 1,
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_START_CODE,
		.min = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_HEVC_START_CODE_NONE,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
		.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
		.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
	},
	/* VP9 stateless controls (Profile 0 8-bit & Profile 2 10-bit) */
	{ .id = V4L2_CID_STATELESS_VP9_FRAME },
	{ .id = V4L2_CID_STATELESS_VP9_COMPRESSED_HDR },
	{
		.id = V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
		.min = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
		.max = V4L2_MPEG_VIDEO_VP9_PROFILE_2,
		.menu_skip_mask = BIT_ULL(V4L2_MPEG_VIDEO_VP9_PROFILE_1),
		.def = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_VP9_LEVEL,
		.min = V4L2_MPEG_VIDEO_VP9_LEVEL_1_0,
		.max = V4L2_MPEG_VIDEO_VP9_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_VP9_LEVEL_5_1,
	},
	/* MPEG-2 / MPEG-1 stateless controls */
	{ .id = V4L2_CID_STATELESS_MPEG2_SEQUENCE },
	{ .id = V4L2_CID_STATELESS_MPEG2_PICTURE },
	{ .id = V4L2_CID_STATELESS_MPEG2_QUANTISATION },
	{
		.id = V4L2_CID_MPEG_VIDEO_MPEG2_PROFILE,
		.min = V4L2_MPEG_VIDEO_MPEG2_PROFILE_SIMPLE,
		.max = V4L2_MPEG_VIDEO_MPEG2_PROFILE_MAIN,
		.def = V4L2_MPEG_VIDEO_MPEG2_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_MPEG2_LEVEL,
		.min = V4L2_MPEG_VIDEO_MPEG2_LEVEL_LOW,
		.max = V4L2_MPEG_VIDEO_MPEG2_LEVEL_HIGH,
		.def = V4L2_MPEG_VIDEO_MPEG2_LEVEL_HIGH,
	},
	/* VP8 stateless controls */
	{ .id = V4L2_CID_STATELESS_VP8_FRAME },
	{
		.id = V4L2_CID_MPEG_VIDEO_VP8_PROFILE,
		.min = V4L2_MPEG_VIDEO_VP8_PROFILE_0,
		.max = V4L2_MPEG_VIDEO_VP8_PROFILE_3,
		.def = V4L2_MPEG_VIDEO_VP8_PROFILE_0,
	},
	/* AVS / AVS+ stateless controls */
	{ .id = V4L2_CID_STATELESS_AVS_SEQUENCE },
	{ .id = V4L2_CID_STATELESS_AVS_PICTURE },
	{
		.id = V4L2_CID_STATELESS_AVS_SLICE_PARAMS,
		.dims = { GK_VDEC_AVS_MAX_SLICES },
	},
	{ .id = V4L2_CID_STATELESS_AVS_DECODE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_AVS_DECODE_MODE,
		.min = V4L2_STATELESS_AVS_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_AVS_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_AVS_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_AVS_START_CODE,
		.min = V4L2_STATELESS_AVS_START_CODE_PREFIX,
		.max = V4L2_STATELESS_AVS_START_CODE_PREFIX,
		.def = V4L2_STATELESS_AVS_START_CODE_PREFIX,
	},
};

static int gk_vdec_init_ctrls(struct gk_vdec_ctx *ctx)
{
	unsigned int i;
	int ret;

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, ARRAY_SIZE(gk_vdec_ctrls));
	for (i = 0; i < ARRAY_SIZE(gk_vdec_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->ctrl_handler, &gk_vdec_ctrls[i], ctx);

	if (ctx->ctrl_handler.error) {
		ret = ctx->ctrl_handler.error;
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
		return ret;
	}

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_handler);
	if (ret)
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	return ret;
}

static int gk_vdec_open(struct file *file)
{
	struct gk_vdec_dev *vdec = video_drvdata(file);
	struct gk_vdec_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->vdec = vdec;
	gk_vdec_fill_out_fmt(vdec, &ctx->src_fmt);
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;

	ret = gk_vdec_init_ctrls(ctx);
	if (ret)
		goto err_fh;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vdec->m2m_dev, ctx,
					    gk_vdec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int gk_vdec_release(struct file *file)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file->private_data);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	gk_vdec_vp9_free_bufs(ctx);
	gk_vdec_vp8_free_bufs(ctx);
	gk_vdec_avs2_free(ctx);
	gk_vdec_mpeg1_free(ctx);
	gk_vdec_mpeg4_free(ctx);
	gk_vdec_vc1_free(ctx);
	gk_vdec_vp6_free(ctx);
	gk_vdec_dma_free(ctx->vdec, &ctx->bitstream);
	gk_vdec_dma_free(ctx->vdec, &ctx->down_msg);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations gk_vdec_fops = {
	.owner		= THIS_MODULE,
	.open		= gk_vdec_open,
	.release	= gk_vdec_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct media_device_ops gk_vdec_media_ops = {
	.req_validate	= vb2_request_validate,
	.req_queue	= v4l2_m2m_request_queue,
};

/* ---------- Platform Driver ---------- */

static void gk_vdec_put_vpss(void *data)
{
	histb_vpss_put(data);
}

static int gk_vdec_read_otp_caps(struct gk_vdec_dev *vdec)
{
	struct regmap *sysctrl, *peri;
	u32 sysid = 0, peri_val = 0, otp;
	int ret;

	sysctrl = syscon_regmap_lookup_by_phandle_optional(vdec->dev->of_node,
							   "hisilicon,sysctrl");
	if (IS_ERR(sysctrl))
		return PTR_ERR(sysctrl) == -EPROBE_DEFER ? -EPROBE_DEFER : 0;

	peri = syscon_regmap_lookup_by_phandle_optional(vdec->dev->of_node,
							"goke,peri");
	if (IS_ERR(peri))
		return PTR_ERR(peri) == -EPROBE_DEFER ? -EPROBE_DEFER : 0;

	if (!sysctrl || !peri)
		return 0;

	ret = regmap_read(sysctrl, GK_SC_SYSID_OFF, &sysid);
	if (ret)
		return 0;
	ret = regmap_read(peri, GK_PERI_OTP_OFF, &peri_val);
	if (ret)
		return 0;

	/*
	 * Verified against 802 pdt_init (0x007728b8) & pdt_get_dec_cap
	 * (0x00773a44): reads 16-bit halfword at +2 of PERI_CHIP_ID (bits
	 * [20:16]), matching histb-socinfo GK6323_CHIP_ID_HIGH.
	 */
	if (sysid == GK_SC_SYSID_GK6323V100C) {
		otp = FIELD_GET(GK_PERI_OTP_SKU_MASK, peri_val);
		if (otp == 24U) {
			vdec->disable_vp9 = true;
			dev_info(vdec->dev, "OTP SKU %u flags VP9 (%s)\n", otp,
				 gk_vdec_otp_sku_gate ? "gated" : "unlocked");
		} else if (otp == 25U || otp == 26U) {
			vdec->disable_avs2 = true;
			dev_info(vdec->dev, "OTP SKU %u flags AVS2 (%s)\n", otp,
				 gk_vdec_otp_sku_gate ? "gated" : "unlocked");
		}
	}
	return 0;
}

static int gk_vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *vpss_np;
	struct gk_vdec_dev *vdec;
	int ret;

	vdec = devm_kzalloc(dev, sizeof(*vdec), GFP_KERNEL);
	if (!vdec)
		return -ENOMEM;

	vdec->dev = dev;
	mutex_init(&vdec->dev_mutex);
	platform_set_drvdata(pdev, vdec);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = gk_vdec_read_otp_caps(vdec);
	if (ret)
		return ret;

	vpss_np = of_parse_phandle(dev->of_node, "hisilicon,vpss", 0);
	if (vpss_np) {
		bool avail = of_device_is_available(vpss_np);

		of_node_put(vpss_np);
		if (avail) {
			vdec->vpss = histb_vpss_get(dev);
			if (IS_ERR(vdec->vpss)) {
				ret = PTR_ERR(vdec->vpss);
				if (ret == -EPROBE_DEFER)
					return ret;
				dev_warn(dev,
					 "VPSS unavailable (%d), using CPU fallback\n",
					 ret);
				vdec->vpss = NULL;
			} else if (vdec->vpss) {
				ret = devm_add_action_or_reset(dev,
							       gk_vdec_put_vpss,
							       vdec->vpss);
				if (ret)
					return ret;
			}
		}
	}

	ret = gk_vdec_hw_init(vdec, pdev);
	if (ret)
		return ret;

	vdec->mdev.dev = dev;
	strscpy(vdec->mdev.model, "Goke GK6323V100C VDH", sizeof(vdec->mdev.model));
	strscpy(vdec->mdev.bus_info, "platform:" GK_VDEC_NAME, sizeof(vdec->mdev.bus_info));
	vdec->mdev.ops = &gk_vdec_media_ops;
	media_device_init(&vdec->mdev);

	vdec->v4l2_dev.mdev = &vdec->mdev;
	ret = v4l2_device_register(dev, &vdec->v4l2_dev);
	if (ret)
		goto err_mdev;

	vdec->m2m_dev = v4l2_m2m_init(&gk_vdec_m2m_ops);
	if (IS_ERR(vdec->m2m_dev)) {
		ret = PTR_ERR(vdec->m2m_dev);
		goto err_v4l2;
	}

	vdec->vdev.fops = &gk_vdec_fops;
	vdec->vdev.ioctl_ops = &gk_vdec_ioctl_ops;
	vdec->vdev.minor = -1;
	vdec->vdev.release = video_device_release_empty;
	vdec->vdev.lock = &vdec->dev_mutex;
	vdec->vdev.v4l2_dev = &vdec->v4l2_dev;
	vdec->vdev.vfl_dir = VFL_DIR_M2M;
	vdec->vdev.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	strscpy(vdec->vdev.name, GK_VDEC_NAME, sizeof(vdec->vdev.name));
	video_set_drvdata(&vdec->vdev, vdec);

	ret = video_register_device(&vdec->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	ret = v4l2_m2m_register_media_controller(vdec->m2m_dev, &vdec->vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_vdev;

	ret = media_device_register(&vdec->mdev);
	if (ret)
		goto err_mc;

	dev_info(dev, "registered /dev/%s and media controller\n",
		 video_device_node_name(&vdec->vdev));
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
err_vdev:
	video_unregister_device(&vdec->vdev);
err_m2m:
	v4l2_m2m_release(vdec->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vdec->v4l2_dev);
err_mdev:
	media_device_cleanup(&vdec->mdev);
	gk_vdec_hw_deinit(vdec);
	return ret;
}

static void gk_vdec_remove(struct platform_device *pdev)
{
	struct gk_vdec_dev *vdec = platform_get_drvdata(pdev);

	media_device_unregister(&vdec->mdev);
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
	video_unregister_device(&vdec->vdev);
	v4l2_m2m_release(vdec->m2m_dev);
	v4l2_device_unregister(&vdec->v4l2_dev);
	media_device_cleanup(&vdec->mdev);
	gk_vdec_hw_deinit(vdec);
}

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct gk_vdec_dev *vdec = dev_get_drvdata(dev);

	return sysfs_emit(buf, "jobs_ok=%lld jobs_err=%lld\n",
			  atomic64_read(&vdec->jobs_ok),
			  atomic64_read(&vdec->jobs_err));
}
static DEVICE_ATTR_RO(stats);

static struct attribute *gk_vdec_attrs[] = {
	&dev_attr_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gk_vdec);

static int gk_vdec_suspend(struct device *dev)
{
	struct gk_vdec_dev *vdec = dev_get_drvdata(dev);

	v4l2_m2m_suspend(vdec->m2m_dev);
	return gk_vdec_hw_suspend(vdec);
}

static int gk_vdec_resume(struct device *dev)
{
	struct gk_vdec_dev *vdec = dev_get_drvdata(dev);
	int ret;

	ret = gk_vdec_hw_resume(vdec);
	if (!ret)
		v4l2_m2m_resume(vdec->m2m_dev);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gk_vdec_pm_ops, gk_vdec_suspend,
				gk_vdec_resume);

static const struct of_device_id gk_vdec_dt_ids[] = {
	{ .compatible = "goke,gk6323v100c-vdec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gk_vdec_dt_ids);

static struct platform_driver gk_vdec_driver = {
	.probe	= gk_vdec_probe,
	.remove	= gk_vdec_remove,
	.driver	= {
		.name		= GK_VDEC_NAME,
		.of_match_table	= gk_vdec_dt_ids,
		.dev_groups	= gk_vdec_groups,
		.pm		= pm_sleep_ptr(&gk_vdec_pm_ops),
	},
};
module_platform_driver(gk_vdec_driver);

MODULE_DESCRIPTION("Goke GK6323V100C VDH video decoder");
MODULE_LICENSE("GPL");

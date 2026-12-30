// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C V4L2 M2M stateless video decoder core.
 *
 * Completely independent from HiSilicon CV200/MV310 histb-vdec so shared
 * HiSilicon platforms have zero regression surface.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/media-devnode.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#if IS_ENABLED(CONFIG_VIDEOBUF2_VMALLOC)
#include <media/videobuf2-vmalloc.h>
#endif

#include "../histb-media-smmu.h"
#include "../histb-vb2-isolated.h"
#include "gk-vdec-stateful.h"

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
		 "VDH layout (-1=auto, 0=tiled, 1=linear for stateless intra-only diagnostics)");

int gk_vdec_hfbc = -1;
module_param_named(hfbc, gk_vdec_hfbc, int, 0644);
MODULE_PARM_DESC(hfbc,
		 "VDH HFBC lossless compression (-1=auto >=4K with VPSS, 0=off, 1=force with VPSS)");

static bool gk_vdec_otp_sku_gate;
module_param_named(otp_sku_gate, gk_vdec_otp_sku_gate, bool, 0644);
MODULE_PARM_DESC(otp_sku_gate,
		 "Enforce factory software OTP SKU VP9/AVS2 gate (default=0)");

const u32 gk_vdec_out_formats[] = {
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

const u32 gk_vdec_cap_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_P010,
	V4L2_PIX_FMT_HISTB_TILED_10,
};

const unsigned int gk_vdec_out_formats_count = ARRAY_SIZE(gk_vdec_out_formats);
const unsigned int gk_vdec_cap_formats_count = ARRAY_SIZE(gk_vdec_cap_formats);

const struct v4l2_event gk_vdec_eos_event = {
	.type = V4L2_EVENT_EOS,
};

bool gk_vdec_out_fmt_enabled(const struct gk_vdec_dev *vdec, u32 fourcc)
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

static u32 gk_vdec_depth_ctrl_id(u32 src)
{
	if (src == V4L2_PIX_FMT_HEVC_SLICE)
		return V4L2_CID_STATELESS_HEVC_SPS;
	if (src == V4L2_PIX_FMT_VP9_FRAME)
		return V4L2_CID_STATELESS_VP9_FRAME;
	return 0;
}

bool gk_vdec_can_hfbc(struct gk_vdec_ctx *ctx, u32 width, u32 height,
		      bool progressive)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	u32 fourcc = ctx->src_fmt.pixelformat;
	u32 copy_w, copy_h;

	if (!progressive || !vdec->vpss || vdec->hfbc_vpss_broken)
		return false;
	if (fourcc != V4L2_PIX_FMT_H264_SLICE &&
	    fourcc != V4L2_PIX_FMT_HEVC_SLICE &&
	    fourcc != V4L2_PIX_FMT_VP9_FRAME &&
	    fourcc != V4L2_PIX_FMT_AVS2)
		return false;
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10 ||
	    ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010)
		return false;
	if (width < 32U || width > 4096U || height < 16U || height > 2304U ||
	    (width & 3U) || (height & 3U))
		return false;
	if (!ctx->dst_fmt.width || !ctx->dst_fmt.height)
		return false;
	copy_w = min(width, ctx->dst_fmt.width);
	copy_h = min(height, ctx->dst_fmt.height);
	/* Match histb_vpss_gk6323_process() output geometry, top-left crop, and stride/offset bounds. */
	if (copy_w < 32U || copy_h < 8U || (copy_w & 3U) || (copy_h & 1U) ||
	    ctx->dst_fmt.bytesperline < copy_w ||
	    ctx->dst_fmt.bytesperline > U16_MAX ||
	    (u64)ctx->dst_fmt.bytesperline * ctx->dst_fmt.height > U32_MAX)
		return false;
	return IS_ALIGNED(ctx->dst_fmt.bytesperline, 16U);
}

/*
 * GK6323 writes linear intra pictures correctly, but inter prediction
 * reads the wrong rows from linear references. Keep the DPB tiled.
 */
static bool gk_vdec_force_linear_output(u32 fourcc)
{
	return gk_vdec_force_linear == 1 && !gk_vdec_src_is_stateful(fourcc) &&
	       fourcc != V4L2_PIX_FMT_H264_MVC;
}

bool gk_vdec_want_hfbc(struct gk_vdec_ctx *ctx, u32 width, u32 height,
		       bool progressive)
{
	u64 aligned_px;

	if (!gk_vdec_can_hfbc(ctx, width, height, progressive))
		return false;
	if (gk_vdec_force_linear_output(ctx->src_fmt.pixelformat) || gk_vdec_hfbc == 0)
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
	return gk_vdec_force_linear_output(ctx->src_fmt.pixelformat);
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

/* ---------- V4L2 Format Negotiation ---------- */

bool gk_vdec_src_mb_aligned(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_H264_SLICE ||
	       fourcc == V4L2_PIX_FMT_H264_MVC;
}

void gk_vdec_fill_cap_fmt(struct v4l2_pix_format *pix,
			  const struct v4l2_pix_format *src)
{
	bool stateful = gk_vdec_src_is_stateful(src->pixelformat);
	u32 w = stateful && pix->width ? pix->width : src->width;
	u32 h = stateful && pix->height ? pix->height : src->height;
	bool supports_10 = src->pixelformat == V4L2_PIX_FMT_AVS2 ||
			   gk_vdec_depth_ctrl_id(src->pixelformat);
	bool p010 = (pix->pixelformat == V4L2_PIX_FMT_P010) && supports_10;
	bool ht10 = (pix->pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) &&
		    supports_10;

	if (gk_vdec_src_mb_aligned(src->pixelformat)) {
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
		if (gk_vdec_force_linear_output(src->pixelformat)) {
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

void gk_vdec_fill_out_fmt(const struct gk_vdec_dev *vdec,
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


/* ---------- V4L2 Controls ---------- */

static u8 gk_vdec_ctrl_depth(u32 id, union v4l2_ctrl_ptr p)
{
	if (id == V4L2_CID_STATELESS_HEVC_SPS)
		return gk_vdec_hevc_bit_depth(p.p_hevc_sps);
	return gk_vdec_vp9_bit_depth(p.p_vp9_frame);
}

u8 gk_vdec_cap_bit_depth(struct gk_vdec_ctx *ctx, u32 src)
{
	u32 id = gk_vdec_depth_ctrl_id(src);
	struct v4l2_ctrl *ctrl;
	u8 depth;

	if (src == V4L2_PIX_FMT_AVS2)
		return gk_vdec_avs2_bit_depth(ctx);
	if (!id)
		return 8;

	ctrl = v4l2_ctrl_find(&ctx->ctrl_handler, id);
	v4l2_ctrl_lock(ctrl);
	depth = gk_vdec_ctrl_depth(id, ctrl->p_cur);
	v4l2_ctrl_unlock(ctrl);
	return depth;
}

static int gk_vdec_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gk_vdec_ctx *ctx = ctrl->priv;
	u8 depth = gk_vdec_ctrl_depth(ctrl->id, ctrl->p_new);

	if (!depth)
		return -EINVAL;
	if (depth == 10 || ctrl->id != gk_vdec_depth_ctrl_id(ctx->src_fmt.pixelformat))
		return 0;

	guard(spinlock_irqsave)(&ctx->state_lock);
	if (!gk_vdec_sf_is_10bit_pixfmt(ctx->dst_fmt.pixelformat))
		return 0;
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	ctx->dst_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);
	return 0;
}

static const struct v4l2_ctrl_ops gk_vdec_ctrl_ops = {
	.s_ctrl = gk_vdec_s_ctrl,
};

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
	{ .id = V4L2_CID_STATELESS_HEVC_SPS, .ops = &gk_vdec_ctrl_ops },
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
	{ .id = V4L2_CID_STATELESS_VP9_FRAME, .ops = &gk_vdec_ctrl_ops },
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

	guard(mutex)(&vdec->dev_mutex);
	if (READ_ONCE(vdec->removing))
		return -ENODEV;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ret = gk_vdec_hw_get(vdec);
	if (ret) {
		kfree(ctx);
		return ret;
	}

	ctx->vdec = vdec;
	mutex_init(&ctx->cap_buf_lock);
	spin_lock_init(&ctx->state_lock);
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
	gk_vdec_hw_put(vdec);
	kfree(ctx);
	return ret;
}

static int gk_vdec_release(struct file *file)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file->private_data);
	struct gk_vdec_dev *vdec = ctx->vdec;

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
	gk_vdec_dma_free(vdec, &ctx->bitstream);
	gk_vdec_dma_free(vdec, &ctx->down_msg);
	v4l2_fh_exit(&ctx->fh);
	gk_vdec_hw_put(vdec);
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

/*
 * Use the request's own snapshot while VALIDATING or QUEUED. Its handler
 * stays pinned through codec preparation. A later S_EXT_CTRLS can resize
 * the parent control's p_cur, but cannot modify these request values.
 */
const void *gk_vdec_req_data(struct v4l2_ctrl_handler *hdl, u32 id, u32 *elems)
{
	const struct v4l2_ctrl_ref *ref;

	list_for_each_entry(ref, &hdl->ctrl_refs, node) {
		if (ref->ctrl->id != id)
			continue;
		if (!ref->p_req_valid || ref->p_req_array_enomem)
			return NULL;
		if (elems)
			*elems = ref->p_req_elems;
		return ref->p_req.p;
	}
	return NULL;
}

static int gk_vdec_validate_hevc(struct v4l2_ctrl_handler *hdl)
{
	const struct v4l2_ctrl_hevc_slice_params *slices;
	const struct v4l2_ctrl_hevc_sps *sps;
	u32 i, count, offsets, total = 0;

	sps = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_HEVC_SPS, NULL);
	slices = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_HEVC_SLICE_PARAMS, &count);
	if (!slices || !count ||
	    !gk_vdec_req_data(hdl, V4L2_CID_STATELESS_HEVC_PPS, NULL) ||
	    !gk_vdec_req_data(hdl, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS, NULL))
		return -ENOENT;
	if (sps && (sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED) &&
	    !gk_vdec_req_data(hdl, V4L2_CID_STATELESS_HEVC_SCALING_MATRIX, NULL))
		return -ENOENT;

	for (i = 0; i < count; i++)
		if (check_add_overflow(total, slices[i].num_entry_point_offsets, &total))
			return -EINVAL;
	if (!total)
		return 0;
	if (!gk_vdec_req_data(hdl, V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS, &offsets))
		return -ENOENT;
	return total == offsets ? 0 : -EINVAL;
}

static int gk_vdec_validate_ctrls(struct v4l2_ctrl_handler *hdl, u32 fourcc)
{
	const struct v4l2_ctrl_h264_slice_params *slice;
	const struct v4l2_ctrl_h264_pps *pps;
	bool valid;

	switch (fourcc) {
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_H264_MVC:
		pps = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_H264_PPS, NULL);
		slice = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_H264_SLICE_PARAMS, NULL);
		/* Inherited parameter sets are resolved in decode order by the worker. */
		if (!slice)
			return -ENOENT;
		if (!slice->first_mb_in_slice &&
		    (!pps || !gk_vdec_req_data(hdl, V4L2_CID_STATELESS_H264_DECODE_PARAMS, NULL)))
			return -ENOENT;
		if (pps && !slice->first_mb_in_slice &&
		    (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT) &&
		    !gk_vdec_req_data(hdl, V4L2_CID_STATELESS_H264_SCALING_MATRIX, NULL))
			return -ENOENT;
		if (pps && V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, slice) &&
		    !gk_vdec_req_data(hdl, V4L2_CID_STATELESS_H264_PRED_WEIGHTS, NULL))
			return -ENOENT;
		return 0;
	case V4L2_PIX_FMT_HEVC_SLICE:
		return gk_vdec_validate_hevc(hdl);
	case V4L2_PIX_FMT_VP8_FRAME:
		valid = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_VP8_FRAME, NULL);
		break;
	case V4L2_PIX_FMT_VP9_FRAME:
		valid = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_VP9_FRAME, NULL) &&
			gk_vdec_req_data(hdl, V4L2_CID_STATELESS_VP9_COMPRESSED_HDR, NULL);
		break;
	case V4L2_PIX_FMT_MPEG2_SLICE:
		valid = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_MPEG2_SEQUENCE, NULL) &&
			gk_vdec_req_data(hdl, V4L2_CID_STATELESS_MPEG2_PICTURE, NULL);
		break;
	case V4L2_PIX_FMT_AVS_SLICE:
		valid = gk_vdec_req_data(hdl, V4L2_CID_STATELESS_AVS_SEQUENCE, NULL) &&
			gk_vdec_req_data(hdl, V4L2_CID_STATELESS_AVS_PICTURE, NULL) &&
			gk_vdec_req_data(hdl, V4L2_CID_STATELESS_AVS_SLICE_PARAMS, NULL) &&
			gk_vdec_req_data(hdl, V4L2_CID_STATELESS_AVS_DECODE_PARAMS, NULL);
		break;
	default:
		return -EINVAL;
	}
	return valid ? 0 : -ENOENT;
}

/*
 * REQUEST_ALLOC can race unregister without the graph mutex. MC clears
 * node->media_dev on unregister, but the node itself lives until final close.
 */
static void gk_vdec_media_release(struct media_devnode *node)
{
	struct gk_vdec_dev *vdec = dev_get_drvdata(&node->dev);

	if (vdec->media_release)
		vdec->media_release(node);
	v4l2_device_put(&vdec->v4l2_dev);
}

static int gk_vdec_media_register(struct gk_vdec_dev *vdec)
{
	struct media_devnode *node;
	int ret;

	ret = media_device_register(&vdec->mdev);
	if (ret)
		return ret;

	node = vdec->mdev.devnode;
	v4l2_device_get(&vdec->v4l2_dev);
	dev_set_drvdata(&node->dev, vdec);
	vdec->media_release = node->release;
	node->release = gk_vdec_media_release;
	return 0;
}

/* An idle request fd can outlive both device nodes and platform unbind. */
static struct media_request *gk_vdec_req_alloc(struct media_device *mdev)
{
	struct gk_vdec_dev *vdec = container_of(mdev, struct gk_vdec_dev, mdev);
	struct media_request *req;

	if (READ_ONCE(vdec->removing) || !try_module_get(THIS_MODULE))
		return NULL;
	v4l2_device_get(&vdec->v4l2_dev);
	req = kzalloc(sizeof(*req), GFP_KERNEL);
	if (!req) {
		v4l2_device_put(&vdec->v4l2_dev);
		module_put(THIS_MODULE);
		return NULL;
	}
	/* MC can call req_free before assigning mdev if fd allocation fails. */
	req->mdev = mdev;
	return req;
}

static void gk_vdec_req_free(struct media_request *req)
{
	struct gk_vdec_dev *vdec = container_of(req->mdev, struct gk_vdec_dev, mdev);

	kfree(req);
	v4l2_device_put(&vdec->v4l2_dev);
	module_put(THIS_MODULE);
}

static int gk_vdec_req_validate(struct media_request *req)
{
	struct media_request_object *obj;
	struct v4l2_ctrl_handler *hdl;
	struct gk_vdec_ctx *ctx = NULL;
	unsigned int handlers = 0;
	int ret;

	list_for_each_entry(obj, &req->objects, list) {
		struct vb2_buffer *vb;

		if (!vb2_request_object_is_buffer(obj)) {
			handlers++;
			continue;
		}
		vb = container_of(obj, struct vb2_buffer, req_obj);
		if (ctx || vb->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
			return -EINVAL;
		ctx = vb2_get_drv_priv(vb->vb2_queue);
	}
	if (!ctx || !handlers)
		return -ENOENT;
	if (READ_ONCE(ctx->vdec->removing))
		return -ENODEV;
	if (READ_ONCE(ctx->vdec->suspended))
		return -EIO;
	if (handlers > 1)
		return -EINVAL;

	/* Only the OUTPUT owner's control handler is completed by this job. */
	hdl = v4l2_ctrl_request_hdl_find(req, &ctx->ctrl_handler);
	if (!hdl)
		return -EINVAL;
	ret = gk_vdec_validate_ctrls(hdl, ctx->src_fmt.pixelformat);
	v4l2_ctrl_request_hdl_put(hdl);
	return ret ?: vb2_request_validate(req);
}

static const struct media_device_ops gk_vdec_media_ops = {
	.req_alloc	= gk_vdec_req_alloc,
	.req_free	= gk_vdec_req_free,
	.req_validate	= gk_vdec_req_validate,
	.req_queue	= v4l2_m2m_request_queue,
};

/* ---------- Platform Driver ---------- */

static void gk_vdec_device_release(struct v4l2_device *v4l2_dev)
{
	struct gk_vdec_dev *vdec = container_of(v4l2_dev, struct gk_vdec_dev,
						v4l2_dev);

	if (vdec->m2m_dev)
		v4l2_m2m_release(vdec->m2m_dev);
	media_device_cleanup(&vdec->mdev);
	gk_vdec_hw_free_bufs(vdec);
	histb_media_rmem_put(vdec->rmem);
	put_device(vdec->dev);
	kfree(vdec);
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

/* Both mutexes stabilize fh_list. Completing controls can sleep. */
static void gk_vdec_abort_queues(struct gk_vdec_dev *vdec)
{
	struct v4l2_fh *fh;

	lockdep_assert_held(&vdec->mdev.req_queue_mutex);
	lockdep_assert_held(&vdec->dev_mutex);
	list_for_each_entry(fh, &vdec->vdev.fh_list, list) {
		struct vb2_queue *src = v4l2_m2m_get_src_vq(fh->m2m_ctx);

		if (vdec->removing && vb2_is_streaming(src)) {
			gk_vdec_abort_output(fh->m2m_ctx);
		} else if (vb2_is_streaming(src) || src->uses_requests) {
			/*
			 * STREAMOFF also cancels jobs left on the paused M2M
			 * scheduler and requests queued before STREAMON.
			 */
			v4l2_m2m_streamoff(NULL, fh->m2m_ctx, src->type);
			vb2_queue_error(src);
		}
	}
}

static void gk_vdec_disconnect(struct gk_vdec_dev *vdec)
{
	/* Match STREAMOFF: exclude request submission and close, then open. */
	guard(mutex)(&vdec->mdev.req_queue_mutex);
	guard(mutex)(&vdec->dev_mutex);
	if (vdec->removing)
		return;

	WRITE_ONCE(vdec->removing, true);
	video_unregister_device(&vdec->vdev);
	v4l2_device_disconnect(&vdec->v4l2_dev);
	histb_vb2_m2m_error_queues(&vdec->vdev);
	v4l2_m2m_suspend(vdec->m2m_dev);
	gk_vdec_hw_quiesce(vdec);

	gk_vdec_abort_queues(vdec);
	if (vdec->vpss) {
		histb_vpss_put(vdec->vpss);
		vdec->vpss = NULL;
	}
}

static int gk_vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *vpss_np;
	struct gk_vdec_dev *vdec;
	int ret;

	vdec = kzalloc(sizeof(*vdec), GFP_KERNEL);
	if (!vdec)
		return -ENOMEM;

	vdec->dev = get_device(dev);
	mutex_init(&vdec->dev_mutex);
	platform_set_drvdata(pdev, vdec);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;

	vdec->rmem = histb_media_rmem_get(dev);
	if (IS_ERR(vdec->rmem)) {
		ret = dev_err_probe(dev, PTR_ERR(vdec->rmem), "failed to bind VDEC memory pool\n");
		goto err_free;
	}

	ret = gk_vdec_read_otp_caps(vdec);
	if (ret)
		goto err_mem;

	vpss_np = of_parse_phandle(dev->of_node, "hisilicon,vpss", 0);
	if (vpss_np) {
		bool avail = of_device_is_available(vpss_np);

		of_node_put(vpss_np);
		if (avail) {
			vdec->vpss = histb_vpss_get(dev);
			if (IS_ERR(vdec->vpss)) {
				ret = PTR_ERR(vdec->vpss);
				vdec->vpss = NULL;
				if (ret == -EPROBE_DEFER)
					goto err_mem;
				dev_warn(dev,
					 "VPSS unavailable (%d), using CPU fallback\n",
					 ret);
			}
		}
	}

	ret = gk_vdec_hw_init(vdec, pdev);
	if (ret)
		goto err_vpss;

	vdec->mdev.dev = dev;
	/* A pending DEVICE_INFO ioctl may outlive the platform binding. */
	strscpy(vdec->mdev.driver_name, dev_driver_string(dev));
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
		vdec->m2m_dev = NULL;
		goto err_v4l2;
	}
	vdec->v4l2_dev.release = gk_vdec_device_release;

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

	ret = gk_vdec_media_register(vdec);
	if (ret)
		goto err_mc;

	dev_info(dev, "registered /dev/%s and media controller\n",
		 video_device_node_name(&vdec->vdev));
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
err_vdev:
	gk_vdec_disconnect(vdec);
	v4l2_device_unregister(&vdec->v4l2_dev);
	v4l2_device_put(&vdec->v4l2_dev);
	return ret;
err_m2m:
	v4l2_m2m_release(vdec->m2m_dev);
	vdec->m2m_dev = NULL;
err_v4l2:
	v4l2_device_unregister(&vdec->v4l2_dev);
err_mdev:
	media_device_cleanup(&vdec->mdev);
	gk_vdec_hw_deinit(vdec);
err_vpss:
	if (vdec->vpss) {
		histb_vpss_put(vdec->vpss);
		vdec->vpss = NULL;
	}
err_mem:
	histb_media_rmem_put(vdec->rmem);
err_free:
	put_device(vdec->dev);
	kfree(vdec);
	return ret;
}

static void gk_vdec_remove(struct platform_device *pdev)
{
	struct gk_vdec_dev *vdec = platform_get_drvdata(pdev);

	gk_vdec_disconnect(vdec);

	media_device_unregister(&vdec->mdev);
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
	v4l2_device_unregister(&vdec->v4l2_dev);
	v4l2_device_put(&vdec->v4l2_dev);
}

static void gk_vdec_shutdown(struct platform_device *pdev)
{
	gk_vdec_disconnect(platform_get_drvdata(pdev));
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
	&dev_attr_scd_selftest.attr,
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

	scoped_guard(mutex, &vdec->mdev.req_queue_mutex) {
		guard(mutex)(&vdec->dev_mutex);

		ret = gk_vdec_hw_resume(vdec);
		if (ret) {
			histb_vb2_m2m_error_streaming_queues(&vdec->vdev);
			gk_vdec_abort_queues(vdec);
			return ret;
		}
	}
	v4l2_m2m_resume(vdec->m2m_dev);
	return 0;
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
	.shutdown = gk_vdec_shutdown,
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
MODULE_IMPORT_NS("DMA_BUF");

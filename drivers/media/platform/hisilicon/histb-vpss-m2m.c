// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon HiSTB VPSS V4L2 M2M, VB2, controls and ioctl frontend.
 */
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <media/gk-vdh.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "histb-vpss-ifmd-alternating.h"
#include "histb-vpss-internal.h"
#include "histb-vpss-trace.h"

enum histb_vpss_dei_mode {
	HISTB_VPSS_DEI_OFF,
	HISTB_VPSS_DEI_MA,
	HISTB_VPSS_DEI_MCDI,
	HISTB_VPSS_DEI_ALTERNATE,
};

struct histb_vpss_dei_surface {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

struct histb_vpss_ctx {
	struct v4l2_fh fh;
	struct histb_vpss *vpss;
	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
	u8 lchdr_mode;
	struct v4l2_rect crop;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *tnr;
	struct v4l2_ctrl *snr;
	struct v4l2_ctrl *slf;
	struct v4l2_ctrl *mcdi_ctrl;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *rotate;
	struct histb_vpss_transform transform;
	struct histb_vpss_nr nr;
	struct histb_vpss_dei_st dei_st;
	struct histb_vpss_gk6323_pq_state pq_state;
	struct histb_vpss_mcdi *mcdi;
	enum histb_vpss_dei_mode dei_mode;
	struct histb_vpss_dei_surface dei_prev;
	struct histb_vpss_dei_surface dei_older;
	struct histb_vpss_dei_surface dei_scratch;
	u8 dei_history;
	u32 src_sequence;
	u32 dst_sequence;
};

static inline struct histb_vpss_ctx *fh_to_vpss_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct histb_vpss_ctx, fh);
}

static bool histb_vpss_crop_valid(const struct v4l2_pix_format *pix,
				  const struct v4l2_rect *r)
{
	return r->left >= 0 && r->top >= 0 &&
	       IS_ALIGNED(r->left | r->width, 4) &&
	       IS_ALIGNED(r->top | r->height, 2) &&
	       r->width >= HISTB_VPSS_CV200_MIN_DIM && r->height >= HISTB_VPSS_CV200_MIN_DIM &&
	       r->width <= pix->width && r->height <= pix->height &&
	       r->left <= pix->width - r->width && r->top <= pix->height - r->height;
}

static int histb_vpss_m2m_queue_setup(struct vb2_queue *vq,
				      unsigned int *nbuffers, unsigned int *nplanes,
				      unsigned int sizes[], struct device *alloc_devs[])
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
				      &ctx->src_fmt : &ctx->dst_fmt;

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < pix->sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = pix->sizeimage;
	return 0;
}

static int histb_vpss_m2m_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = vq->is_output ? &ctx->src_fmt : &ctx->dst_fmt;
	dma_addr_t dma;

	if (vb2_plane_size(vb, 0) < pix->sizeimage)
		return -EINVAL;
	if (ctx->vpss->backend->mv310)
		return 0;

	if (vq->is_output) {
		struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

		if (vb2_get_plane_payload(vb, 0) < pix->sizeimage ||
		    (vbuf->field != V4L2_FIELD_ANY && vbuf->field != pix->field))
			return -EINVAL;
		vbuf->field = pix->field;
	}
	dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (!IS_ALIGNED(dma, HISTB_VPSS_CV200_DMA_ALIGN) ||
	    !histb_vpss_dma_valid(ctx->vpss, dma, pix->sizeimage))
		return -ERANGE;

	return 0;
}

static void histb_vpss_m2m_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static const struct v4l2_ctrl_config histb_vpss_tnr_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_TNR,
	.name = "Temporal Noise Reduction",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config histb_vpss_snr_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_SNR,
	.name = "Spatial Noise Reduction",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config histb_vpss_mcdi_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_MCDI,
	.name = "Motion Compensated Deinterlace",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config histb_vpss_slf_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_SLF_INPUT,
	.name = "SLF Input Transfer",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static struct vb2_queue *histb_vpss_other_queue(struct histb_vpss_ctx *ctx,
						struct vb2_queue *vq)
{
	return vq->is_output ? v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx) :
			       v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
}

static void histb_vpss_grab_controls(struct histb_vpss_ctx *ctx, bool grab)
{
	v4l2_ctrl_grab(ctx->tnr, grab);
	v4l2_ctrl_grab(ctx->snr, grab);
	v4l2_ctrl_grab(ctx->slf, grab);
	v4l2_ctrl_grab(ctx->mcdi_ctrl, grab);
	v4l2_ctrl_grab(ctx->hflip, grab);
	v4l2_ctrl_grab(ctx->vflip, grab);
	v4l2_ctrl_grab(ctx->rotate, grab);
}

static bool histb_vpss_is_packed(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_YUYV ||
	       fourcc == V4L2_PIX_FMT_YVYU ||
	       fourcc == V4L2_PIX_FMT_UYVY ||
	       fourcc == V4L2_PIX_FMT_VYUY;
}

static u8 histb_vpss_packed_order(u32 fourcc)
{
	/* GK6323 RCH_TYPE=PACKAGE RCH_ORDER[11:8]: 0=UYVY, 1=VYUY, 2=YUYV, 3=YVYU. */
	switch (fourcc) {
	case V4L2_PIX_FMT_UYVY:
		return 0;
	case V4L2_PIX_FMT_VYUY:
		return 1;
	case V4L2_PIX_FMT_YUYV:
		return 2;
	case V4L2_PIX_FMT_YVYU:
		return 3;
	default:
		return 2;
	}
}

static u8 histb_vpss_gk6323_lchdr_mode(const struct histb_vpss_ctx *ctx,
				       const struct v4l2_pix_format *dst)
{
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	bool sdr = dst->xfer_func == V4L2_XFER_FUNC_709 ||
		   dst->xfer_func == V4L2_XFER_FUNC_SRGB;

	if (!(dst->flags & V4L2_PIX_FMT_FLAG_SET_CSC) || V4L2_FIELD_IS_INTERLACED(src->field))
		return HISTB_VPSS_LCHDR_OFF;

	switch (src->xfer_func) {
	case V4L2_XFER_FUNC_SMPTE2084:
		if (dst->xfer_func == V4L2_XFER_FUNC_ARIB_STD_B67)
			return HISTB_VPSS_LCHDR_HDR10_TO_HLG;
		if (sdr)
			return HISTB_VPSS_LCHDR_HDR10_TO_SDR;
		break;
	case V4L2_XFER_FUNC_ARIB_STD_B67:
		if (dst->xfer_func == V4L2_XFER_FUNC_SMPTE2084)
			return HISTB_VPSS_LCHDR_HLG_TO_HDR10;
		if (sdr)
			return HISTB_VPSS_LCHDR_HLG_TO_SDR;
		break;
	case V4L2_XFER_FUNC_709:
	case V4L2_XFER_FUNC_SRGB:
		if (src->colorspace == V4L2_COLORSPACE_REC709 ||
		    src->colorspace == V4L2_COLORSPACE_SRGB) {
			if (dst->xfer_func == V4L2_XFER_FUNC_SMPTE2084)
				return HISTB_VPSS_LCHDR_SDR_TO_HDR10;
			if (dst->xfer_func == V4L2_XFER_FUNC_ARIB_STD_B67)
				return HISTB_VPSS_LCHDR_SDR_TO_HLG;
		}
		if (src->xfer_func != V4L2_XFER_FUNC_709 ||
		    (dst->xfer_func && dst->xfer_func != src->xfer_func))
			break;
		if (src->colorspace == V4L2_COLORSPACE_REC709 &&
		    dst->colorspace == V4L2_COLORSPACE_BT2020)
			return HISTB_VPSS_LCHDR_BT709_TO_BT2020;
		if (src->colorspace == V4L2_COLORSPACE_BT2020 &&
		    dst->colorspace == V4L2_COLORSPACE_REC709)
			return HISTB_VPSS_LCHDR_BT2020_TO_BT709;
		break;
	case V4L2_XFER_FUNC_DEFAULT:
		/* SLF has no standard V4L2 transfer code. Explicit metadata wins. */
		if (src->colorspace != V4L2_COLORSPACE_BT2020 || !v4l2_ctrl_g_ctrl(ctx->slf))
			break;
		if (dst->xfer_func == V4L2_XFER_FUNC_SMPTE2084)
			return HISTB_VPSS_LCHDR_SLF_TO_HDR10;
		if (sdr)
			return HISTB_VPSS_LCHDR_SLF_TO_SDR;
		break;
	}
	return HISTB_VPSS_LCHDR_OFF;
}

static void histb_vpss_free_dei_surface(struct device *dev, struct histb_vpss_dei_surface *surface)
{
	if (surface->cpu)
		dma_free_coherent(dev, surface->size, surface->cpu, surface->dma);
	*surface = (struct histb_vpss_dei_surface){};
}

static void histb_vpss_m2m_free_dei_surfaces(struct histb_vpss_ctx *ctx)
{
	histb_vpss_free_dei_surface(ctx->vpss->dev, &ctx->dei_scratch);
	histb_vpss_free_dei_surface(ctx->vpss->dev, &ctx->dei_older);
	histb_vpss_free_dei_surface(ctx->vpss->dev, &ctx->dei_prev);
	ctx->dei_history = 0;
	ctx->dei_mode = HISTB_VPSS_DEI_OFF;
}

static int histb_vpss_alloc_dei_surface(struct histb_vpss *vpss,
					struct histb_vpss_dei_surface *surface, size_t size)
{
	surface->cpu = dma_alloc_coherent(vpss->dev, size, &surface->dma, GFP_KERNEL);
	if (!surface->cpu)
		return -ENOMEM;
	surface->size = size;
	if (!histb_vpss_dma_valid(vpss, surface->dma, size))
		return -ERANGE;
	return 0;
}

static int histb_vpss_m2m_prepare_interlaced(struct histb_vpss_ctx *ctx,
					     struct vb2_queue *vq,
					     struct vb2_queue *other,
					     u32 rotate, u32 flips,
					     bool tnr, bool snr, bool mcdi)
{
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	const struct v4l2_pix_format *dst = &ctx->dst_fmt;
	enum histb_vpss_dei_mode mode = HISTB_VPSS_DEI_MA;
	int ret;

	if (src->pixelformat != V4L2_PIX_FMT_NV12 ||
	    dst->pixelformat != V4L2_PIX_FMT_NV12 ||
	    src->width != dst->width || src->height != dst->height ||
	    src->width < 128 || src->width > HISTB_VPSS_DEI_MAX_WIDTH ||
	    src->height < 64 || src->height > HISTB_VPSS_DEI_MAX_HEIGHT ||
	    (src->height & 3) || src->bytesperline > U16_MAX / 2 ||
	    flips || rotate || ctx->crop.width || tnr || snr)
		return -EINVAL;
	if (mcdi && src->width <= GK6323_VPSS_MCDI_MAX_WIDTH) {
		if (!IS_ALIGNED(src->width, 4) ||
		    !IS_ALIGNED(src->bytesperline | dst->bytesperline, 64))
			return -EINVAL;
		mode = HISTB_VPSS_DEI_MCDI;
		if ((histb_vpss_ifmd_active || histb_vpss_ifmd_alternate_sd) &&
		    (vq->memory == VB2_MEMORY_MMAP || vq->memory == VB2_MEMORY_DMABUF) &&
		    (other->memory == VB2_MEMORY_MMAP || other->memory == VB2_MEMORY_DMABUF))
			mode = HISTB_VPSS_DEI_ALTERNATE;
	}

	ret = histb_vpss_alloc_dei_surface(ctx->vpss, &ctx->dei_prev, src->sizeimage);
	if (!ret && mode == HISTB_VPSS_DEI_ALTERNATE)
		ret = histb_vpss_alloc_dei_surface(ctx->vpss, &ctx->dei_older, src->sizeimage);
	if (!ret && mode == HISTB_VPSS_DEI_ALTERNATE)
		ret = histb_vpss_alloc_dei_surface(ctx->vpss, &ctx->dei_scratch, dst->sizeimage);
	if (ret) {
		histb_vpss_m2m_free_dei_surfaces(ctx);
		return ret;
	}

	ctx->dei_mode = mode;
	return 0;
}

static int histb_vpss_m2m_prepare_gk6323(struct histb_vpss_ctx *ctx,
					 u32 rotate, u32 flips,
					 bool tnr, bool snr,
					 enum histb_vpss_format fmt_in,
					 enum histb_vpss_format fmt_out)
{
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	const struct v4l2_pix_format *dst = &ctx->dst_fmt;
	bool ht10_in = src->pixelformat == V4L2_PIX_FMT_HISTB_TILED_10;
	bool nv15 = src->pixelformat == V4L2_PIX_FMT_NV15;
	bool p010 = dst->pixelformat == V4L2_PIX_FMT_P010;
	bool packed_in = histb_vpss_is_packed(src->pixelformat);
	bool packed_out = histb_vpss_is_packed(dst->pixelformat);
	u8 lchdr = histb_vpss_gk6323_lchdr_mode(ctx, dst);
	u32 sw = ctx->crop.width ?: src->width;
	u32 sh = ctx->crop.height ?: src->height;

	ctx->lchdr_mode = lchdr;

	/* CTS10 expands packed linear samples. The tile reader drops their low bits. */
	if (nv15 != p010 ||
	    (nv15 && (rotate || flips || tnr || snr || lchdr || ctx->crop.width ||
		      src->width != dst->width || src->height != dst->height)))
		return -EINVAL;
	if (rotate == 180) {
		flips ^= HISTB_VPSS_OUTPUT_MIRROR | HISTB_VPSS_OUTPUT_FLIP;
		rotate = 0;
	}
	if (rotate) {
		if (flips || tnr || snr || ctx->crop.width ||
		    ht10_in || packed_in || packed_out ||
		    fmt_in != HISTB_VPSS_SP420 ||
		    src->pixelformat != dst->pixelformat ||
		    lchdr ||
		    src->width > HISTB_VPSS_CV200_MAX_WIDTH ||
		    src->height > HISTB_VPSS_CV200_MAX_HEIGHT ||
		    !histb_vpss_rotation_valid(src->width, src->height,
					       dst->width, dst->height))
			return -EINVAL;
		ctx->transform = (struct histb_vpss_transform) {
			.rotation = rotate,
		};
		return 0;
	}
	if ((packed_in || packed_out) &&
	    (tnr || snr ||
	     src->width > HISTB_VPSS_CV200_MAX_WIDTH ||
	     dst->width > HISTB_VPSS_CV200_MAX_WIDTH))
		return -EINVAL;
	if ((tnr || snr) &&
	    (ht10_in || fmt_in || fmt_out ||
	     src->width > HISTB_VPSS_CV200_MAX_WIDTH ||
	     src->height > HISTB_VPSS_CV200_MAX_HEIGHT))
		return -EINVAL;
	if (snr && (src->width > 720 || src->height > 576))
		return -EINVAL;
	if (!histb_vpss_gk6323_scale_valid(sw, sh, dst->width, dst->height,
					   fmt_in != fmt_out, lchdr))
		return -EINVAL;

	ctx->transform = (struct histb_vpss_transform) {
		.flips = flips,
		.input_format = fmt_in,
		.output_format = fmt_out,
		.snr = snr,
		.lchdr_full_range =
			src->quantization == V4L2_QUANTIZATION_FULL_RANGE,
		.crop = ctx->crop,
		.pq_state = (tnr || snr) ? &ctx->pq_state : NULL,
	};
	if (tnr)
		return histb_vpss_nr_alloc(ctx->vpss, &ctx->nr,
					   src->width, src->height);
	return 0;
}

static int histb_vpss_m2m_prepare_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_queue *other = histb_vpss_other_queue(ctx, vq);
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	const struct v4l2_pix_format *dst = &ctx->dst_fmt;
	bool gk6323 = ctx->vpss->backend->gk6323;
	bool tnr, snr, mcdi, interlaced;
	u32 rotate, flips;
	enum histb_vpss_format fmt_in, fmt_out;

	if (READ_ONCE(ctx->vpss->removing))
		return -ENODEV;
	if (other->error)
		return -EIO;
	if (ctx->vpss->backend->mv310)
		return 0;
	if (!vb2_is_streaming(other)) {
		histb_vpss_grab_controls(ctx, true);
		return 0;
	}

	rotate = v4l2_ctrl_g_ctrl(ctx->rotate);
	flips = (v4l2_ctrl_g_ctrl(ctx->hflip) ? HISTB_VPSS_OUTPUT_MIRROR : 0) |
		(v4l2_ctrl_g_ctrl(ctx->vflip) ? HISTB_VPSS_OUTPUT_FLIP : 0);
	tnr = ctx->tnr && v4l2_ctrl_g_ctrl(ctx->tnr);
	snr = ctx->snr && v4l2_ctrl_g_ctrl(ctx->snr);
	mcdi = ctx->mcdi_ctrl && v4l2_ctrl_g_ctrl(ctx->mcdi_ctrl);
	interlaced = gk6323 && (src->field == V4L2_FIELD_INTERLACED_TB ||
				src->field == V4L2_FIELD_INTERLACED_BT);
	fmt_in = histb_vpss_format(src->pixelformat);
	fmt_out = histb_vpss_format(dst->pixelformat);

	memset(&ctx->pq_state, 0, sizeof(ctx->pq_state));

	if (interlaced)
		return histb_vpss_m2m_prepare_interlaced(ctx, vq, other,
							 rotate, flips,
							 tnr, snr, mcdi);
	if (gk6323)
		return histb_vpss_m2m_prepare_gk6323(ctx, rotate, flips,
						     tnr, snr, fmt_in, fmt_out);

	if ((fmt_in || fmt_out) && (tnr || snr || rotate == 90 || rotate == 270 ||
				    histb_vpss_cv200_uhd_input(src->width, src->height)))
		return -EINVAL;
	if (rotate == 180) {
		flips ^= HISTB_VPSS_OUTPUT_MIRROR | HISTB_VPSS_OUTPUT_FLIP;
		rotate = 0;
	}
	if (rotate) {
		if (flips || tnr || snr || ctx->crop.width ||
		    src->pixelformat != dst->pixelformat ||
		    histb_vpss_cv200_uhd_input(src->width, src->height) ||
		    !histb_vpss_rotation_valid(src->width, src->height, dst->width, dst->height))
			return -EINVAL;
		ctx->transform = (struct histb_vpss_transform) { .rotation = rotate };
		return 0;
	}

	/* Check the pair when the second queue starts. Neither can then change. */
	if (!histb_vpss_cv200_scale_valid(ctx->crop.width ?: src->width,
					  ctx->crop.height ?: src->height,
					  dst->width, dst->height))
		return -EINVAL;
	ctx->transform = (struct histb_vpss_transform) {
		.flips = flips,
		.input_format = fmt_in,
		.output_format = fmt_out,
		.snr = snr,
		.crop = ctx->crop,
	};
	if (tnr) {
		if (histb_vpss_cv200_uhd_input(src->width, src->height))
			return -EINVAL;
		return histb_vpss_nr_alloc(ctx->vpss, &ctx->nr, src->width, src->height);
	}

	return 0;
}

static void histb_vpss_m2m_unprepare_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);

	/* vb2 and M2M have already drained any in-flight job for this handle. */
	histb_vpss_free_dei_st(ctx->vpss, &ctx->dei_st);
	if (ctx->vpss->backend->mv310)
		return;
	histb_vpss_nr_free(ctx->vpss, &ctx->nr);
	histb_vpss_mcdi_free(ctx->mcdi);
	ctx->mcdi = NULL;
	histb_vpss_m2m_free_dei_surfaces(ctx);
	memset(&ctx->pq_state, 0, sizeof(ctx->pq_state));
	if (!vb2_is_streaming(histb_vpss_other_queue(ctx, vq)))
		histb_vpss_grab_controls(ctx, false);
}

static void histb_vpss_return_buffers(struct vb2_queue *vq, enum vb2_buffer_state state)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		buf = vq->is_output ? v4l2_m2m_src_buf_remove(m2m) :
				      v4l2_m2m_dst_buf_remove(m2m);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, state);
	}
}

static int histb_vpss_m2m_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);

	if (READ_ONCE(ctx->vpss->removing)) {
		histb_vpss_return_buffers(vq, VB2_BUF_STATE_QUEUED);
		return -ENODEV;
	}
	if (vq->is_output)
		ctx->src_sequence = 0;
	else
		ctx->dst_sequence = 0;
	memset(&ctx->pq_state, 0, sizeof(ctx->pq_state));

	return 0;
}

static void histb_vpss_m2m_stop_streaming(struct vb2_queue *vq)
{
	histb_vpss_return_buffers(vq, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops histb_vpss_m2m_qops = {
	.queue_setup = histb_vpss_m2m_queue_setup,
	.buf_prepare = histb_vpss_m2m_buf_prepare,
	.buf_queue = histb_vpss_m2m_buf_queue,
	.prepare_streaming = histb_vpss_m2m_prepare_streaming,
	.unprepare_streaming = histb_vpss_m2m_unprepare_streaming,
	.start_streaming = histb_vpss_m2m_start_streaming,
	.stop_streaming = histb_vpss_m2m_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static dma_addr_t histb_vpss_field_dma(const struct histb_vpss_field *field, u32 stride)
{
	return field->addr + (field->bottom ? stride : 0);
}

static int histb_vpss_m2m_dei_submit(struct histb_vpss_ctx *ctx,
				     const struct histb_vpss_field fields[4],
				     dma_addr_t output, enum histb_vpss_mcdi_pass pass)
{
	u32 stride = ctx->src_fmt.bytesperline;
	struct histb_vpss_dei_frame frame = {
		.width = ctx->src_fmt.width,
		.height = ctx->src_fmt.height / 2,
		.stride = stride,
		.output_stride = ctx->dst_fmt.bytesperline,
		.top_field_first = ctx->src_fmt.field == V4L2_FIELD_INTERLACED_TB,
		.bottom_field = fields[1].bottom,
	};
	int ret;

	if (ctx->dei_mode == HISTB_VPSS_DEI_MA) {
		frame.ref_dma = histb_vpss_field_dma(&fields[0], stride);
		frame.cur_dma = histb_vpss_field_dma(&fields[1], stride);
		frame.nxt1_dma = histb_vpss_field_dma(&fields[2], stride);
		frame.nxt2_dma = histb_vpss_field_dma(&fields[3], stride);
		return histb_vpss_dei_owned(ctx->vpss, &frame, output, &ctx->dei_st, false);
	}

	if (ctx->dei_mode == HISTB_VPSS_DEI_MCDI)
		return histb_vpss_mcdi_process(ctx->vpss, &ctx->mcdi, &frame, fields, output);

	ret = histb_vpss_mcdi_process_job(ctx->vpss, &ctx->mcdi, &frame, fields,
					  output, pass);
	trace_histb_vpss_ifmd_alternate(histb_vpss_mcdi_trace_stream(ctx->mcdi),
					ctx->src_sequence, fields[1].timestamp, fields[1].bottom,
					output == ctx->dei_scratch.dma,
					pass == HISTB_VPSS_MCDI_PRIME, ret);
	return ret;
}

static bool histb_vpss_copy_vb2_src(void *dst, size_t size,
				    struct vb2_buffer *src_buf)
{
	struct dma_buf *dbuf = src_buf->planes[0].dbuf;
	void *src_vaddr;

	if (dbuf && dma_buf_begin_cpu_access(dbuf, DMA_FROM_DEVICE))
		return false;
	src_vaddr = vb2_plane_vaddr(src_buf, 0);
	if (src_vaddr)
		memcpy(dst, src_vaddr, size);
	if (dbuf && dma_buf_end_cpu_access(dbuf, DMA_FROM_DEVICE))
		return false;
	return src_vaddr;
}

static int histb_vpss_m2m_deinterlace(struct histb_vpss_ctx *ctx, struct vb2_buffer *src,
				      dma_addr_t input, dma_addr_t output)
{
	const bool alternate = ctx->dei_mode == HISTB_VPSS_DEI_ALTERNATE;
	enum histb_vpss_mcdi_pass pass = HISTB_VPSS_MCDI_DIRECT;
	dma_addr_t previous = ctx->dei_history ? ctx->dei_prev.dma : input;
	dma_addr_t older = ctx->dei_history == 2 ? ctx->dei_older.dma : previous;
	struct histb_vpss_field fields[6];
	int ret;

	histb_vpss_dei_window(fields, older, previous, input, ctx->src_sequence,
			      ctx->src_fmt.field == V4L2_FIELD_INTERLACED_TB);
	if (alternate) {
		for (unsigned int i = 2 - ctx->dei_history; i < 2; i++) {
			pass = i ? HISTB_VPSS_MCDI_HISTORY : HISTB_VPSS_MCDI_REPLAY;
			ret = histb_vpss_m2m_dei_submit(ctx, fields + i,
							ctx->dei_scratch.dma, pass);
			if (ret) {
				ctx->dei_history = 0;
				break;
			}
		}
		pass = ctx->dei_history ? HISTB_VPSS_MCDI_CAPTURE : HISTB_VPSS_MCDI_PRIME;
	}

	ret = histb_vpss_m2m_dei_submit(ctx, fields + 2, output, pass);
	if (alternate)
		swap(ctx->dei_prev, ctx->dei_older);
	if (ret || !histb_vpss_copy_vb2_src(ctx->dei_prev.cpu, ctx->dei_prev.size, src))
		ctx->dei_history = 0;
	else
		ctx->dei_history = alternate && ctx->dei_history ? 2 : 1;
	return ret;
}

static void histb_vpss_m2m_finish(struct histb_vpss_ctx *ctx,
				  struct vb2_v4l2_buffer *src,
				  struct vb2_v4l2_buffer *dst, int status)
{
	v4l2_m2m_buf_copy_metadata(src, dst, false);
	src->sequence = ctx->src_sequence++;
	dst->sequence = ctx->dst_sequence++;
	dst->field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&dst->vb2_buf, 0, status ? 0 : ctx->dst_fmt.sizeimage);
	v4l2_m2m_buf_done_and_job_finish(ctx->vpss->m2m_dev, ctx->fh.m2m_ctx,
					 status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void histb_vpss_m2m_device_run(void *priv)
{
	struct histb_vpss_ctx *ctx = priv;
	struct histb_vpss *vpss = ctx->vpss;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct histb_vpss_frame frame = { 0 };
	int ret;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	/* A job queued before suspend can survive a failed system resume. */
	if (src_buf->vb2_buf.vb2_queue->error || dst_buf->vb2_buf.vb2_queue->error) {
		ret = -EIO;
		goto finish;
	}

	frame.input_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	frame.output_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	if (ctx->dei_mode != HISTB_VPSS_DEI_OFF) {
		ret = histb_vpss_m2m_deinterlace(ctx, &src_buf->vb2_buf,
						 frame.input_dma, frame.output_dma);
		goto finish;
	}

	frame.input_size = vb2_plane_size(&src_buf->vb2_buf, 0);
	frame.output_size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	frame.input_width = ctx->src_fmt.width;
	frame.input_height = ctx->src_fmt.height;
	frame.width = ctx->dst_fmt.width;
	frame.height = ctx->dst_fmt.height;
	frame.input_stride = ctx->src_fmt.bytesperline;
	frame.output_stride = ctx->dst_fmt.bytesperline;
	frame.input_height_align = 1;
	frame.input_nv21 = histb_vpss_vu(ctx->src_fmt.pixelformat);
	if (vpss->backend->mv310) {
		frame.input_layout = HISTB_VPSS_INPUT_MV310_LINEAR;
		frame.input_c_offset = frame.input_stride * frame.input_height;
		frame.input_c_stride = frame.input_stride;
	} else if (vpss->backend->gk6323) {
		frame.output_ten_bit = ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010;
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_HISTB_TILED_10) {
			u32 alloc_h = ALIGN(frame.input_height, 64U);

			frame.input_layout = HISTB_VPSS_INPUT_GK6323_TILE;
			frame.input_ten_bit = true;
			frame.input_height_align = 64U;
			frame.input_nv21 = true;
			frame.input_y_offset = 0;
			frame.input_c_offset = frame.input_stride * alloc_h;
			frame.input_c_stride = frame.input_stride;
			frame.input_low_y_offset =
				frame.input_stride * alloc_h * 3 / 2;
			frame.input_low_stride = frame.input_stride / 4;
			frame.input_low_c_offset =
				frame.input_low_y_offset +
				frame.input_low_stride * alloc_h;
		} else if (histb_vpss_is_packed(ctx->src_fmt.pixelformat)) {
			frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
			frame.input_packed_yuv = true;
			frame.input_packed_order =
				histb_vpss_packed_order(ctx->src_fmt.pixelformat);
			frame.input_c_offset = 0;
			frame.input_c_stride = frame.input_stride;
		} else {
			frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
			frame.input_ten_bit = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_NV15;
			frame.input_c_offset =
				frame.input_stride * frame.input_height;
			frame.input_c_stride = frame.input_stride;
		}

		if (histb_vpss_is_packed(ctx->dst_fmt.pixelformat)) {
			frame.output_packed_yuv = true;
			frame.output_packed_order =
				histb_vpss_packed_order(ctx->dst_fmt.pixelformat);
		} else {
			frame.output_nv21 =
				histb_vpss_vu(ctx->dst_fmt.pixelformat);
		}

		frame.lchdr_mode = ctx->lchdr_mode;
	} else {
		frame.input_layout = HISTB_VPSS_INPUT_CV200_LINEAR;
		frame.output_nv21 = histb_vpss_vu(ctx->dst_fmt.pixelformat);
	}

	ret = histb_vpss_process(vpss, &frame, ctx->nr.cpu ? &ctx->nr : NULL,
				 &ctx->transform);

finish:
	histb_vpss_m2m_finish(ctx, src_buf, dst_buf, ret);
}

const struct v4l2_m2m_ops histb_vpss_m2m_ops = {
	.device_run = histb_vpss_m2m_device_run,
};

static int histb_vpss_m2m_querycap(struct file *file, void *priv,
				   struct v4l2_capability *cap)
{
	struct histb_vpss *vpss = video_drvdata(file);
	const char *card = "HiSilicon Hi3798CV200 VPSS";

	if (of_device_is_compatible(vpss->dev->of_node, "goke,gk6323v100c-vpss"))
		card = "Goke GK6323V100C VPSS";
	else if (of_device_is_compatible(vpss->dev->of_node, "hisilicon,hi3798mv310-vpss"))
		card = "HiSilicon Hi3798MV310 VPSS";

	strscpy(cap->driver, "histb-vpss", sizeof(cap->driver));
	strscpy(cap->card, card, sizeof(cap->card));
	return 0;
}

static const u32 histb_vpss_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YVYU, V4L2_PIX_FMT_UYVY,
};

static const u32 histb_vpss_gk6323_out_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YVYU, V4L2_PIX_FMT_UYVY,
	V4L2_PIX_FMT_HISTB_TILED_10, V4L2_PIX_FMT_NV15, V4L2_PIX_FMT_VYUY,
};

static const u32 histb_vpss_gk6323_cap_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_P010,
};

static const u32 *histb_vpss_format_table(const struct histb_vpss_ctx *ctx,
					  bool output, unsigned int *count)
{
	if (ctx->vpss->backend->gk6323) {
		if (output) {
			*count = ARRAY_SIZE(histb_vpss_gk6323_out_formats);
			return histb_vpss_gk6323_out_formats;
		}
		*count = ARRAY_SIZE(histb_vpss_gk6323_cap_formats);
		return histb_vpss_gk6323_cap_formats;
	}
	if (ctx->vpss->backend->mv310) {
		*count = output ? 2 : 1;
		return histb_vpss_formats;
	}
	*count = output ? ARRAY_SIZE(histb_vpss_formats) : 4;
	return histb_vpss_formats;
}

static int histb_vpss_m2m_enum_fmt(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	unsigned int count;
	const u32 *fmts = histb_vpss_format_table(ctx, output, &count);

	if (f->index >= count)
		return -EINVAL;
	f->pixelformat = fmts[f->index];
	if (!output && ctx->vpss->backend->gk6323)
		f->flags |= V4L2_FMT_FLAG_CSC_COLORSPACE | V4L2_FMT_FLAG_CSC_XFER_FUNC;
	return 0;
}

static void histb_vpss_m2m_capture_colorimetry(const struct histb_vpss_ctx *ctx,
					       struct v4l2_pix_format *dst)
{
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	u8 mode = histb_vpss_gk6323_lchdr_mode(ctx, dst);

	dst->quantization = src->quantization;
	if (mode == HISTB_VPSS_LCHDR_OFF) {
		dst->colorspace = src->colorspace;
		dst->xfer_func = src->xfer_func;
		dst->ycbcr_enc = src->ycbcr_enc;
		return;
	}

	if (mode == HISTB_VPSS_LCHDR_BT709_TO_BT2020 || mode == HISTB_VPSS_LCHDR_BT2020_TO_BT709)
		dst->xfer_func = src->xfer_func;
	else if (dst->xfer_func == V4L2_XFER_FUNC_SMPTE2084 ||
		 dst->xfer_func == V4L2_XFER_FUNC_ARIB_STD_B67)
		dst->colorspace = V4L2_COLORSPACE_BT2020;
	else
		dst->colorspace = dst->xfer_func == V4L2_XFER_FUNC_SRGB ?
				  V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_REC709;
	dst->ycbcr_enc = dst->colorspace == V4L2_COLORSPACE_BT2020 ?
			 V4L2_YCBCR_ENC_BT2020 : V4L2_YCBCR_ENC_709;
}

static int histb_vpss_m2m_g_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		f->fmt.pix = ctx->src_fmt;
	} else {
		f->fmt.pix = ctx->dst_fmt;
		histb_vpss_m2m_capture_colorimetry(ctx, &f->fmt.pix);
	}
	return 0;
}

static int histb_vpss_m2m_try_fmt(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	bool mv310 = ctx->vpss->backend->mv310;
	bool gk6323 = ctx->vpss->backend->gk6323;
	unsigned int i, rows, count;
	const u32 *fmts = histb_vpss_format_table(ctx, output, &count);

	for (i = 0; i < count; i++)
		if (pix->pixelformat == fmts[i])
			break;
	if (i == count)
		pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->flags &= !output && gk6323 ? V4L2_PIX_FMT_FLAG_SET_CSC : 0;
	if (!output)
		histb_vpss_m2m_capture_colorimetry(ctx, pix);

	if (gk6323 && output && pix->pixelformat == V4L2_PIX_FMT_NV12 &&
	    (pix->field == V4L2_FIELD_INTERLACED_TB ||
	     pix->field == V4L2_FIELD_INTERLACED_BT ||
	     pix->field == V4L2_FIELD_INTERLACED)) {
		if (pix->field == V4L2_FIELD_INTERLACED)
			pix->field = V4L2_FIELD_INTERLACED_TB;
	} else {
		pix->field = V4L2_FIELD_NONE;
	}
	if (gk6323) {
		int angle = v4l2_ctrl_g_ctrl(ctx->rotate);
		bool rotate = angle == 90 || angle == 270;
		bool ht10 = pix->pixelformat == V4L2_PIX_FMT_HISTB_TILED_10;
		bool packed = histb_vpss_is_packed(pix->pixelformat);
		bool sp422 = histb_vpss_format(pix->pixelformat) == HISTB_VPSS_SP422;
		u32 max_w, max_h, h_align, min_pitch;

		if (rotate && !ht10 && !packed && !sp422) {
			max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			max_h = HISTB_VPSS_CV200_MAX_HEIGHT;
			if (!output)
				swap(max_w, max_h);
		} else if (packed || sp422) {
			max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			max_h = HISTB_VPSS_CV200_MAX_HEIGHT;
		} else {
			max_w = 4096;
			max_h = 2304;
		}

		pix->width = ALIGN(clamp_t(u32, pix->width,
					   HISTB_VPSS_CV200_MIN_DIM, max_w),
				   (rotate && !ht10 && !packed && !sp422) ?
				   HISTB_VPSS_CV200_ROTATE_ALIGN : 4);
		h_align = (rotate && !ht10 && !packed && !sp422) ?
			  HISTB_VPSS_CV200_ROTATE_ALIGN :
			  (ht10 || sp422 || pix->width > 1920) ? 4 : 2;
		pix->height = ALIGN(clamp_t(u32, pix->height,
					    HISTB_VPSS_CV200_MIN_DIM, max_h),
				    h_align);

		if (ht10) {
			u32 alloc_h = ALIGN(pix->height, 64U);
			u32 def_pitch = gk_vdec_vdh_pitch(pix->width);

			if (pix->bytesperline >= ALIGN(pix->width, 64U))
				pix->bytesperline = ALIGN(min_t(u32,
								pix->bytesperline,
								round_down(U16_MAX, 64)),
							  64);
			else
				pix->bytesperline = def_pitch;
			pix->sizeimage = (size_t)pix->bytesperline * alloc_h * 15 / 8;
			return 0;
		}

		if (pix->pixelformat == V4L2_PIX_FMT_NV15)
			min_pitch = pix->width / 4 * 5;
		else if (packed || pix->pixelformat == V4L2_PIX_FMT_P010)
			min_pitch = pix->width * 2;
		else
			min_pitch = pix->width;
		pix->bytesperline = ALIGN(clamp_t(u32, pix->bytesperline,
						  min_pitch,
						  (output && pix->field != V4L2_FIELD_NONE) ?
						  round_down(U16_MAX / 2, 64) :
						  round_down(U16_MAX, 64)), 64);
		if (packed)
			rows = pix->height;
		else if (sp422)
			rows = pix->height * 2;
		else
			rows = pix->height + pix->height / 2;
	} else if (mv310) {
		pix->width = clamp_t(u32, ALIGN(pix->width, 16), 32, 1920);
		pix->height = clamp_t(u32, ALIGN(pix->height, 16), 16, 1088);
		pix->bytesperline = ALIGN(pix->width, 64);
		rows = pix->height + pix->height / 2;
	} else {
		int angle = v4l2_ctrl_g_ctrl(ctx->rotate);
		bool rotate = angle == 90 || angle == 270;
		enum histb_vpss_format format = histb_vpss_format(pix->pixelformat);
		bool uhd = !format && !rotate && output &&
			   histb_vpss_cv200_uhd_input(pix->width, pix->height);
		u32 min_pitch;
		u32 align = uhd ? HISTB_VPSS_CV200_UHD_PITCH_ALIGN :
			    output ? HISTB_VPSS_CV200_IN_PITCH_ALIGN :
				     HISTB_VPSS_CV200_OUT_PITCH_ALIGN;

		if (!uhd) {
			u32 max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			u32 max_h = HISTB_VPSS_CV200_MAX_HEIGHT;

			if (rotate && !output)
				swap(max_w, max_h);
			pix->width = ALIGN(clamp_t(u32, pix->width,
						   HISTB_VPSS_CV200_MIN_DIM, max_w),
					   rotate ? HISTB_VPSS_CV200_ROTATE_ALIGN : 4);
			pix->height = ALIGN(clamp_t(u32, pix->height,
						    HISTB_VPSS_CV200_MIN_DIM, max_h),
					    rotate ? HISTB_VPSS_CV200_ROTATE_ALIGN :
					    format == HISTB_VPSS_SP422 ? 4 : 2);
		}
		min_pitch = pix->width * (format > HISTB_VPSS_SP422 ? 2 : 1);
		pix->bytesperline = ALIGN(clamp_t(u32, pix->bytesperline, min_pitch,
						  round_down(U16_MAX, align)), align);
		rows = pix->height;
		if (format == HISTB_VPSS_SP420)
			rows += pix->height / 2;
		else if (format == HISTB_VPSS_SP422)
			rows += pix->height;
	}
	pix->sizeimage = pix->bytesperline * rows;
	return 0;
}

static int histb_vpss_m2m_s_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	u32 colorspace = f->fmt.pix.colorspace;
	u32 xfer_func = f->fmt.pix.xfer_func;
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = histb_vpss_m2m_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->src_fmt = f->fmt.pix;
		ctx->crop = (struct v4l2_rect) { };
	} else {
		/* Keep the request across changes to OUTPUT or the SLF control. */
		ctx->dst_fmt = f->fmt.pix;
		ctx->dst_fmt.colorspace = colorspace;
		ctx->dst_fmt.xfer_func = xfer_func;
	}

	return 0;
}

static int histb_vpss_m2m_g_selection(struct file *file, void *priv,
				      struct v4l2_selection *sel)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	if (ctx->vpss->backend->mv310 || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		if (ctx->crop.width) {
			sel->r = ctx->crop;
			return 0;
		}
		fallthrough;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { .width = ctx->src_fmt.width,
					     .height = ctx->src_fmt.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int histb_vpss_m2m_s_selection(struct file *file, void *priv,
				      struct v4l2_selection *sel)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (ctx->vpss->backend->mv310 || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT ||
	    sel->target != V4L2_SEL_TGT_CROP || !histb_vpss_crop_valid(&ctx->src_fmt, &sel->r))
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;

	ctx->crop = sel->r.width == ctx->src_fmt.width && sel->r.height == ctx->src_fmt.height ?
		    (struct v4l2_rect) { } : sel->r;
	return 0;
}

static int histb_vpss_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	if (buf->flags & V4L2_BUF_FLAG_REQUEST_FD)
		return -EBADR;

	return v4l2_m2m_ioctl_qbuf(file, priv, buf);
}

const struct v4l2_ioctl_ops histb_vpss_m2m_ioctl_ops = {
	.vidioc_querycap = histb_vpss_m2m_querycap,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_enum_fmt_vid_cap = histb_vpss_m2m_enum_fmt,
	.vidioc_enum_fmt_vid_out = histb_vpss_m2m_enum_fmt,
	.vidioc_g_fmt_vid_cap = histb_vpss_m2m_g_fmt,
	.vidioc_g_fmt_vid_out = histb_vpss_m2m_g_fmt,
	.vidioc_try_fmt_vid_cap = histb_vpss_m2m_try_fmt,
	.vidioc_try_fmt_vid_out = histb_vpss_m2m_try_fmt,
	.vidioc_s_fmt_vid_cap = histb_vpss_m2m_s_fmt,
	.vidioc_s_fmt_vid_out = histb_vpss_m2m_s_fmt,
	.vidioc_g_selection = histb_vpss_m2m_g_selection,
	.vidioc_s_selection = histb_vpss_m2m_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = histb_vpss_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int histb_vpss_m2m_queue_init(void *priv, struct vb2_queue *src_vq,
				     struct vb2_queue *dst_vq)
{
	struct histb_vpss_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &histb_vpss_m2m_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vpss->dev_mutex;
	src_vq->dev = ctx->vpss->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &histb_vpss_m2m_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vpss->dev_mutex;
	dst_vq->dev = ctx->vpss->dev;

	return vb2_queue_init(dst_vq);
}

static int histb_vpss_m2m_open(struct file *file)
{
	struct histb_vpss *vpss = video_drvdata(file);
	struct histb_vpss_ctx *ctx;
	int ret;

	guard(mutex)(&vpss->dev_mutex);
	if (vpss->removing)
		return -ENODEV;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	ctx->vpss = vpss;

	ctx->src_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	ctx->src_fmt.field = V4L2_FIELD_NONE;
	ctx->src_fmt.width = 1280;
	ctx->src_fmt.height = 720;
	ctx->src_fmt.bytesperline = 1280;
	ctx->src_fmt.sizeimage = 1280 * 720 * 3 / 2;
	ctx->dst_fmt = ctx->src_fmt;
	if (!vpss->backend->mv310) {
		bool gk6323 = vpss->backend->gk6323;

		v4l2_ctrl_handler_init(&ctx->ctrls, gk6323 ? 7 : 4);
		ctx->tnr = v4l2_ctrl_new_custom(&ctx->ctrls, &histb_vpss_tnr_ctrl, NULL);
		if (gk6323) {
			ctx->snr = v4l2_ctrl_new_custom(&ctx->ctrls,
							&histb_vpss_snr_ctrl, NULL);
			ctx->slf = v4l2_ctrl_new_custom(&ctx->ctrls, &histb_vpss_slf_ctrl, NULL);
			ctx->mcdi_ctrl = v4l2_ctrl_new_custom(&ctx->ctrls,
							      &histb_vpss_mcdi_ctrl,
							      NULL);
		}
		ctx->hflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_HFLIP, 0, 1, 1, 0);
		ctx->vflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_VFLIP, 0, 1, 1, 0);
		ctx->rotate = v4l2_ctrl_new_std(&ctx->ctrls, NULL,
						V4L2_CID_ROTATE, 0, 270, 90, 0);
		ret = ctx->ctrls.error;
		if (ret)
			goto free_fh;
		ctx->fh.ctrl_handler = &ctx->ctrls;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vpss->m2m_dev, ctx,
					    histb_vpss_m2m_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_fh;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_fh:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int histb_vpss_m2m_release(struct file *file)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file->private_data);

	guard(mutex)(&ctx->vpss->dev_mutex);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	histb_vpss_free_dei_st(ctx->vpss, &ctx->dei_st);
	histb_vpss_mcdi_free(ctx->mcdi);
	histb_vpss_m2m_free_dei_surfaces(ctx);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return 0;
}

const struct v4l2_file_operations histb_vpss_m2m_fops = {
	.owner = THIS_MODULE,
	.open = histb_vpss_m2m_open,
	.release = histb_vpss_m2m_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

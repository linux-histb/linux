// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C TDE V4L2 M2M and VB2 interface.
 */
#include <linux/histb-tde.h>
#include <linux/overflow.h>
#include <linux/slab.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-tde-internal.h"
#include "histb-vb2-isolated.h"

/* The semiplanar inputs follow the full-range JPEG decoder's VU layout. */
static const struct gk_tde_yuv_format tde_yuv_formats[] = {
	{ V4L2_PIX_FMT_GREY, 0x30, 1, 0, 0 },
	{ V4L2_PIX_FMT_NV21, 0x33, 1, 2, 2 },
	{ V4L2_PIX_FMT_NV12, 0x33 | BIT(11), 1, 2, 2 },
	{ V4L2_PIX_FMT_NV61, 0x31, 1, 2, 1 },
	{ V4L2_PIX_FMT_NV16, 0x31 | BIT(11), 1, 2, 1 },
	{ V4L2_PIX_FMT_NV42, 0x34, 1, 1, 1 },
	{ V4L2_PIX_FMT_NV24, 0x34 | BIT(11), 1, 1, 1 },
	{ V4L2_PIX_FMT_HISTB_422V, 0x32, 1, 1, 2 },
	{ V4L2_PIX_FMT_VYUY, 0x20, 2, 0, 0 },
	{ V4L2_PIX_FMT_UYVY, 0x21, 2, 0, 0 },
	{ V4L2_PIX_FMT_YVYU, 0x22, 2, 0, 0 },
	{ V4L2_PIX_FMT_YUYV, 0x23, 2, 0, 0 },
	{ V4L2_PIX_FMT_YYUV, 0x24, 2, 0, 0 },
};

static const struct gk_tde_yuv_format *tde_find_yuv(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tde_yuv_formats); i++)
		if (tde_yuv_formats[i].fourcc == fourcc)
			return &tde_yuv_formats[i];
	return NULL;
}

static bool tde_capture_only(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_VUYA32 || fourcc == V4L2_PIX_FMT_XBGR32;
}

static bool tde_direct_fits(const struct gk_tde_ctx *ctx)
{
	const struct v4l2_pix_format *in = &ctx->output, *out = &ctx->capture;
	const struct gk_tde_yuv_format *yuv = tde_find_yuv(in->pixelformat);
	u32 chroma = 0;

	if (yuv) {
		if (tde_capture_only(out->pixelformat))
			return false;
		if (in->width == out->width && in->height == out->height)
			return true;
		if (yuv->hsub)
			chroma = tde_chroma_stride(in->bytesperline, yuv->hsub);
	}
	return tde_scale_fits(in->width, in->height, out->width, out->height,
			      in->bytesperline, chroma);
}

static bool tde_pair_valid(struct gk_tde_ctx *ctx, u32 scan, bool mmap)
{
	const struct v4l2_pix_format *out = &ctx->capture;

	if (scan && !tde_direct_copy(ctx))
		return false;
	switch (ctx->output.pixelformat) {
	case TDE_PIX_FMT_HWC_STACK:
		return mmap && tde_hwc_layers(ctx);
	case TDE_PIX_FMT_HWC_POSITIONED:
		return mmap && tde_hwc_positioned_format(ctx);
	case TDE_PIX_FMT_TDE2D:
		return mmap && out->pixelformat == V4L2_PIX_FMT_ABGR32 &&
		       out->width <= TDE_MAX_DIM && out->height <= TDE_MAX_DIM;
	default:
		return out->pixelformat != TDE_PIX_FMT_HWC_COMPRESSED &&
		       !tde_is_hwc_yuv_cap(out->pixelformat) && tde_direct_fits(ctx);
	}
}

static int tde_direct_blit(struct gk_tde_ctx *ctx, dma_addr_t src, dma_addr_t dst, u32 scan)
{
	struct gk_tde_dev *tde = ctx->tde;
	const struct gk_tde_yuv_format *yuv = tde_find_yuv(ctx->output.pixelformat);
	int ret;

	if (yuv)
		return tde_yuv_blit(ctx, yuv, src, dst);
	if (ctx->capture.pixelformat == V4L2_PIX_FMT_XBGR32) {
		tde_build(ctx, src, dst, true, 0);
		ret = tde_execute(tde, &ctx->aborting, false, tde->node_dma);
		if (ret)
			return ret;
	}
	tde_build(ctx, src, dst, false, scan);
	if (ctx->output.width != ctx->capture.width || ctx->output.height != ctx->capture.height)
		return tde_execute_src2_sliced(tde, &ctx->aborting, ctx->output.width,
					       ctx->capture.width, false);
	return tde_execute(tde, &ctx->aborting, false, tde->node_dma);
}

static int tde_run(struct gk_tde_ctx *ctx, struct vb2_buffer *src, struct vb2_buffer *dst)
{
	struct gk_tde_dev *tde = ctx->tde;
	bool positioned = ctx->output.pixelformat == TDE_PIX_FMT_HWC_POSITIONED;
	bool stack = ctx->output.pixelformat == TDE_PIX_FMT_HWC_STACK;
	bool tde2d = ctx->output.pixelformat == TDE_PIX_FMT_TDE2D;
	bool hwc = stack || positioned || tde2d;
	dma_addr_t src_dma = vb2_dma_contig_plane_dma_addr(src, 0);
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(dst, 0);
	bool mmap = src->memory == VB2_MEMORY_MMAP && dst->memory == VB2_MEMORY_MMAP;
	u32 scan = tde_scan_flags(ctx);
	LIST_HEAD(pins);
	int ret;

	if (!tde_pair_valid(ctx, scan, mmap))
		return -EINVAL;
	if (!hwc && src_dma < dst_dma + ctx->capture.sizeimage &&
	    dst_dma < src_dma + ctx->output.sizeimage)
		return -EINVAL;
	/* Only direct jobs DMA into VB2. Map imports before taking hw_lock. */
	if (!hwc) {
		ret = histb_vb2_isolated_pin(&pins, src);
		if (ret)
			return ret;
		ret = histb_vb2_isolated_pin(&pins, dst);
		if (ret)
			goto unpin;
	}
	ret = tde_hw_get(tde, &ctx->aborting);
	if (ret)
		goto unpin;
	if (hwc) {
		ret = tde2d ? tde_2d_blit(ctx, src, dst) :
		      positioned ? tde_hwc_positioned_blit(ctx, src, dst) :
				   tde_hwc_blit(ctx, src, dst, tde_hwc_layers(ctx));
		goto put_hw;
	}
	ret = tde_direct_blit(ctx, src_dma, dst_dma, scan);
	if (tde_hw_dma_busy(tde)) {
		dev_err(tde->dev, "quarantining direct-DMA VB2 buffers after unconfirmed reset\n");
		list_splice_init(&pins, &tde->quarantine);
	}
put_hw:
	tde_hw_put(tde);
unpin:
	histb_vb2_isolated_unpin(&pins);
	return ret;
}

static void tde_work(struct work_struct *work)
{
	struct gk_tde_ctx *ctx = container_of(work, struct gk_tde_ctx, work);
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	int ret;

	ret = tde_run(ctx, &src->vb2_buf, &dst->vb2_buf);
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	src->sequence = ctx->out_sequence++;
	dst->sequence = ctx->cap_sequence++;
	dst->field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : ctx->capture.sizeimage);
	v4l2_m2m_buf_done_and_job_finish(ctx->tde->m2m, ctx->fh.m2m_ctx,
					 ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void tde_device_run(void *priv)
{
	struct gk_tde_ctx *ctx = priv;

	queue_work(ctx->tde->workqueue, &ctx->work);
}

static void tde_job_abort(void *priv)
{
	struct gk_tde_ctx *ctx = priv;

	WRITE_ONCE(ctx->aborting, true);
	wake_up(&ctx->tde->wait);
}

static int tde_queue_setup(struct vb2_queue *q, unsigned int *count,
			   unsigned int *planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->output.sizeimage :
		ctx->capture.sizeimage;

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int tde_buffer_prepare(struct vb2_buffer *vb)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->type);
	u32 size = output ? ctx->output.sizeimage : ctx->capture.sizeimage;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	u64 end;

	if (!IS_ALIGNED(addr, 16) || !addr ||
	    check_add_overflow((u64)addr, (u64)size, &end) ||
	    end > TDE_MAX_DMA)
		return -EINVAL;
	if (vb2_plane_size(vb, 0) < size || vb->planes[0].data_offset)
		return -EINVAL;
	if (output) {
		size_t bytes = vb2_get_plane_payload(vb, 0);

		if (ctx->output.pixelformat == TDE_PIX_FMT_HWC_POSITIONED) {
			if (bytes < GK_HWC_PACKET_BYTES || bytes > size)
				return -EINVAL;
		} else if (ctx->output.pixelformat == TDE_PIX_FMT_TDE2D) {
			if (bytes < sizeof(struct tde_2d_packet) || bytes > size)
				return -EINVAL;
		} else if (bytes != size) {
			return -EINVAL;
		}
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void tde_buffer_queue(struct vb2_buffer *vb)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int tde_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(q);

	if (!tde_pair_valid(ctx, tde_scan_flags(ctx), q->memory == VB2_MEMORY_MMAP)) {
		struct vb2_v4l2_buffer *buf;

		while ((buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_QUEUED);
		return -EINVAL;
	}
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->out_sequence = 0;
	else
		ctx->cap_sequence = 0;
	WRITE_ONCE(ctx->aborting, false);
	return 0;
}

static void tde_stop_streaming(struct vb2_queue *q)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	/* The M2M cancel hook already waited for worker/DMA completion. */
	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops tde_queue_ops = {
	.queue_setup = tde_queue_setup,
	.buf_init = histb_vb2_isolated_init,
	.buf_prepare = tde_buffer_prepare,
	.buf_queue = tde_buffer_queue,
	.buf_cleanup = histb_vb2_isolated_cleanup,
	.start_streaming = tde_start_streaming,
	.stop_streaming = tde_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int tde_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct gk_tde_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->bidirectional = i;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct histb_vb2_isolated_buf);
		q->ops = &tde_queue_ops;
		q->mem_ops = &ctx->tde->memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->tde->mutex;
		q->dev = ctx->tde->dev;
		q->gfp_flags = GFP_DMA32;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int tde_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct gk_tde_dev *tde = video_drvdata(file);

	strscpy(cap->driver, "gk-tde", sizeof(cap->driver));
	strscpy(cap->card, "GK6323 TDE", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(tde->dev));
	return 0;
}

/* Preserve the original OUTPUT indices before the packet and YUV formats. */
#define TDE_BASE_INPUTS 2

static const struct gk_tde_format tde_formats[] = {
	{ V4L2_PIX_FMT_ABGR32, 0, 4 },
	{ V4L2_PIX_FMT_RGB565, 8, 2 },
	{ V4L2_PIX_FMT_XBGR32, 0, 4 },
	{ V4L2_PIX_FMT_VUYA32, 0, 4 },
	{ V4L2_PIX_FMT_ARGB444, 2, 2 },
	{ V4L2_PIX_FMT_ARGB555, 3, 2 },
	{ V4L2_PIX_FMT_HISTB_ARGB8565, 4, 3 },
	{ V4L2_PIX_FMT_BGR24, 5, 3 },
	{ V4L2_PIX_FMT_RGB24, 5 | (5 << 6), 3 },
	{ V4L2_PIX_FMT_XRGB444, 6, 2 },
	{ V4L2_PIX_FMT_XRGB555, 7, 2 },
	{ V4L2_PIX_FMT_RGBA32, 5 << 6, 4 },
	{ V4L2_PIX_FMT_BGRA32, 9 << 6, 4 },
	{ V4L2_PIX_FMT_ARGB32, 20 << 6, 4 },
};

const struct gk_tde_format *tde_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tde_formats); i++)
		if (tde_formats[i].fourcc == fourcc)
			return &tde_formats[i];
	return NULL;
}

static int tde_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	u32 index = f->index;

	if (gk_tde_diag_hwc && V4L2_TYPE_IS_OUTPUT(f->type) && f->index == 2) {
		f->pixelformat = TDE_PIX_FMT_HWC_STACK;
		strscpy(f->description, "GK6323 stacked ARGB8888", sizeof(f->description));
		return 0;
	}
	if (gk_tde_diag_hwc && V4L2_TYPE_IS_OUTPUT(f->type) && f->index == 3) {
		f->pixelformat = TDE_PIX_FMT_HWC_POSITIONED;
		strscpy(f->description, "GK6323 positioned layers", sizeof(f->description));
		return 0;
	}
	if (gk_tde_diag_hwc && V4L2_TYPE_IS_OUTPUT(f->type) && f->index == 4) {
		f->pixelformat = TDE_PIX_FMT_TDE2D;
		strscpy(f->description, "GK6323 TDE 2D sub-mode packet", sizeof(f->description));
		return 0;
	}
	if (gk_tde_diag_hwc && !V4L2_TYPE_IS_OUTPUT(f->type) &&
	    f->index == ARRAY_SIZE(tde_formats)) {
		f->pixelformat = TDE_PIX_FMT_HWC_COMPRESSED;
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
		strscpy(f->description, "GK6323 AR+GB compressed", sizeof(f->description));
		return 0;
	}
	if (gk_tde_diag_hwc && !V4L2_TYPE_IS_OUTPUT(f->type) &&
	    f->index > ARRAY_SIZE(tde_formats) && f->index <= ARRAY_SIZE(tde_formats) + 4) {
		static const u32 yuv_caps[4] = {
			V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21,
			V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV24,
		};
		f->pixelformat = yuv_caps[f->index - ARRAY_SIZE(tde_formats) - 1];
		return 0;
	}
	if (V4L2_TYPE_IS_OUTPUT(f->type) && index >= TDE_BASE_INPUTS) {
		u32 skip = index - TDE_BASE_INPUTS - (gk_tde_diag_hwc ? 3 : 0);

		if (skip < ARRAY_SIZE(tde_yuv_formats)) {
			f->pixelformat = tde_yuv_formats[skip].fourcc;
			if (f->pixelformat == V4L2_PIX_FMT_HISTB_422V)
				strscpy(f->description, "HiSTB vertical 4:2:2",
					sizeof(f->description));
			return 0;
		}
		skip -= ARRAY_SIZE(tde_yuv_formats);
		for (index = TDE_BASE_INPUTS; index < ARRAY_SIZE(tde_formats); index++) {
			if (tde_capture_only(tde_formats[index].fourcc))
				continue;
			if (!skip)
				break;
			skip--;
		}
	}
	if (index >= ARRAY_SIZE(tde_formats))
		return -EINVAL;
	f->pixelformat = tde_formats[index].fourcc;
	if (f->pixelformat == V4L2_PIX_FMT_HISTB_ARGB8565)
		strscpy(f->description, "HiSTB ARGB8565", sizeof(f->description));
	return 0;
}

static int tde_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_tde_ctx *ctx = tde_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	bool hwc = gk_tde_diag_hwc && output && pix->pixelformat == TDE_PIX_FMT_HWC_STACK;
	bool compressed = gk_tde_diag_hwc && !output &&
			  pix->pixelformat == TDE_PIX_FMT_HWC_COMPRESSED;
	bool positioned = gk_tde_diag_hwc && output &&
			  pix->pixelformat == TDE_PIX_FMT_HWC_POSITIONED;
	bool tde2d = gk_tde_diag_hwc && output && pix->pixelformat == TDE_PIX_FMT_TDE2D;
	u32 yuv_code = 0, yuv_hsub = 1, yuv_vsub = 1;
	bool yuv_swap = false;
	bool yuv_cap = gk_tde_diag_hwc && !output &&
		       tde_hwc_yuv_cap_fmt(pix->pixelformat, &yuv_code, &yuv_swap,
					   &yuv_hsub, &yuv_vsub);
	unsigned int max_width = compressed ? GK_HWC_COMP_MAX_WIDTH : TDE_MAX_DIM;
	unsigned int max_height = compressed ? GK_HWC_COMP_MAX_HEIGHT : TDE_MAX_DIM;
	const struct gk_tde_yuv_format *video = tde_find_yuv(output ? pix->pixelformat :
							    ctx->output.pixelformat);
	const struct gk_tde_format *fmt = tde_find_format(pix->pixelformat);
	u32 width_align = 8;
	bool yuv;

	if (!hwc && !compressed && !positioned && !tde2d && !yuv_cap && !(output && video) &&
	    (!fmt || (output && tde_capture_only(pix->pixelformat)))) {
		fmt = &tde_formats[0];
		pix->pixelformat = fmt->fourcc;
	}

	yuv = pix->pixelformat == V4L2_PIX_FMT_VUYA32 || yuv_cap;
	if (video && !compressed && !yuv_cap) {
		max_width = TDE_YUV_MAX_DIM;
		max_height = TDE_YUV_MAX_DIM;
		width_align = output && (video->cpp == 2 || video->hsub == 2) ? 2 : 1;
	} else if (hwc) {
		max_height = GK_HWC_LAYERS * GK_HWC_HEIGHT;
	} else if (positioned) {
		max_height = GK_HWC_HEIGHT;
	} else if (!tde2d && !compressed && !yuv_cap &&
		   (output || tde_find_format(ctx->output.pixelformat))) {
		width_align = 1;
	}
	pix->width = ALIGN(clamp(pix->width, 16U, max_width), width_align);
	pix->height = clamp(pix->height, 16U, max_height);
	if (compressed) {
		struct gk_tde_hwc_layout layout;

		if (!gk_tde_hwc_compression_layout(pix->width, pix->height, &layout))
			return -EINVAL;
		pix->bytesperline = 0;
		pix->sizeimage = layout.total_bytes;
	} else if (hwc) {
		pix->bytesperline = pix->width * 4;
		pix->sizeimage = pix->height * pix->bytesperline;
	} else if (positioned || tde2d) {
		pix->bytesperline = 0;
		if (!pix->sizeimage)
			pix->sizeimage = GK_HWC_PACKET_BYTES + pix->width * pix->height * 4;
		pix->sizeimage = clamp(pix->sizeimage, (u32)sizeof(struct tde_2d_packet),
				       (u32)GK_HWC_PACKET_LIMIT);
	} else if (output && video) {
		u32 limit = GK_HWC_MAX_PITCH;
		u32 pitch;

		/* A JPEG DMA-BUF can carry extra padding before the next row. */
		if (video->hsub == 1)
			limit = round_down(limit / 2, 16);
		pitch = ALIGN(clamp(pix->bytesperline, pix->width * video->cpp, limit), 16);
		if (video->vsub == 2)
			pix->height = ALIGN(pix->height, 2);
		pix->bytesperline = pitch;
		pix->sizeimage = pitch * pix->height;
		if (video->hsub)
			pix->sizeimage += tde_chroma_stride(pitch, video->hsub) *
					  (pix->height / video->vsub);
	} else if (yuv_cap) {
		u32 y_stride = ALIGN(pix->width, 16);
		u32 c_stride = tde_chroma_stride(y_stride, yuv_hsub);

		pix->height = ALIGN(pix->height, 2);
		pix->bytesperline = y_stride;
		pix->sizeimage = y_stride * pix->height + c_stride * (pix->height / yuv_vsub);
	} else {
		u32 pitch = pix->width * fmt->cpp;

		if (output)
			pitch = clamp(pix->bytesperline, pitch, (u32)GK_HWC_MAX_PITCH);
		pix->bytesperline = ALIGN(pitch, 16);
		pix->sizeimage = pix->height * pix->bytesperline;
	}
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = video ? V4L2_COLORSPACE_JPEG : V4L2_COLORSPACE_REC709;
	pix->xfer_func = video ? V4L2_XFER_FUNC_SRGB : V4L2_XFER_FUNC_709;
	pix->ycbcr_enc = video ? V4L2_YCBCR_ENC_601 : V4L2_YCBCR_ENC_709;
	pix->quantization = yuv ? V4L2_QUANTIZATION_LIM_RANGE : V4L2_QUANTIZATION_FULL_RANGE;
	pix->flags = 0;
	return 0;
}

static int tde_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_tde_ctx *ctx = tde_ctx(file_to_v4l2_fh(file));

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->output : ctx->capture;
	return 0;
}

static int tde_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_tde_ctx *ctx = tde_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *queue = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(queue))
		return -EBUSY;
	ret = tde_try_fmt(file, priv, f);
	if (ret)
		return ret;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->output = f->fmt.pix;
		/* Preserve an empty packet length so buf_prepare can reject it. */
		queue->allow_zero_bytesused =
			ctx->output.pixelformat == TDE_PIX_FMT_HWC_POSITIONED ||
			ctx->output.pixelformat == TDE_PIX_FMT_TDE2D;
	} else {
		ctx->capture = f->fmt.pix;
	}
	return 0;
}

const struct v4l2_ioctl_ops gk_tde_ioctl_ops = {
	.vidioc_querycap = tde_querycap,
	.vidioc_enum_fmt_vid_cap = tde_enum_fmt,
	.vidioc_enum_fmt_vid_out = tde_enum_fmt,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_g_fmt_vid_cap = tde_get_fmt,
	.vidioc_g_fmt_vid_out = tde_get_fmt,
	.vidioc_try_fmt_vid_cap = tde_try_fmt,
	.vidioc_try_fmt_vid_out = tde_try_fmt,
	.vidioc_s_fmt_vid_cap = tde_set_fmt,
	.vidioc_s_fmt_vid_out = tde_set_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static const struct v4l2_ctrl_config tde_threshold_ctrl = {
	.id = V4L2_CID_HISTB_TDE_ALPHA_THRESHOLD,
	.name = "ARGB1555 Alpha Threshold",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.max = 255,
	.step = 1,
	.def = 128,
};

static const struct v4l2_ctrl_config tde_filter_ctrl = {
	.id = V4L2_CID_HISTB_TDE_FILTER_COMPONENTS,
	.name = "Scaler Filter Components",
	.type = V4L2_CTRL_TYPE_BITMASK,
	.max = V4L2_HISTB_TDE_FILTER_RGB | V4L2_HISTB_TDE_FILTER_ALPHA,
	.def = V4L2_HISTB_TDE_FILTER_RGB | V4L2_HISTB_TDE_FILTER_ALPHA,
};

static int tde_open(struct file *file)
{
	struct gk_tde_dev *tde = video_drvdata(file);
	struct gk_tde_ctx *ctx;
	struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	int ret;

	if (mutex_lock_interruptible(&tde->mutex))
		return -ERESTARTSYS;
	if (READ_ONCE(tde->removing)) {
		ret = -ENODEV;
		goto unlock;
	}
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}
	ctx->tde = tde;
	INIT_WORK(&ctx->work, tde_work);
	v4l2_fh_init(&ctx->fh, &tde->video);
	file->private_data = &ctx->fh;
	fmt.fmt.pix.width = 640;
	fmt.fmt.pix.height = 480;
	v4l2_ctrl_handler_init(&ctx->controls, gk_tde_diag_mirror ? 5 : 3);
	ctx->filter = v4l2_ctrl_new_custom(&ctx->controls, &tde_filter_ctrl, NULL);
	ctx->alpha_threshold = v4l2_ctrl_new_custom(&ctx->controls, &tde_threshold_ctrl, NULL);
	ctx->background = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_BG_COLOR,
					    0, 0xffffff, 1, 0);
	if (gk_tde_diag_mirror) {
		ctx->flip[0] = v4l2_ctrl_new_std(&ctx->controls, NULL,
						 V4L2_CID_HFLIP, 0, 1, 1, 0);
		ctx->flip[1] = v4l2_ctrl_new_std(&ctx->controls, NULL,
						 V4L2_CID_VFLIP, 0, 1, 1, 0);
	}
	if (ctx->controls.error) {
		ret = ctx->controls.error;
		goto free_ctx;
	}
	if (gk_tde_diag_mirror)
		v4l2_ctrl_cluster(ARRAY_SIZE(ctx->flip), ctx->flip);
	ctx->fh.ctrl_handler = &ctx->controls;
	tde_try_fmt(file, NULL, &fmt);
	ctx->output = fmt.fmt.pix;
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	tde_try_fmt(file, NULL, &fmt);
	ctx->capture = fmt.fmt.pix;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(tde->m2m, ctx, tde_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}
	v4l2_fh_add(&ctx->fh, file);
	ret = 0;
	goto unlock;

free_ctx:
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
unlock:
	mutex_unlock(&tde->mutex);
	return ret;
}

static int tde_release(struct file *file)
{
	struct gk_tde_ctx *ctx = tde_ctx(file->private_data);
	struct gk_tde_dev *tde = ctx->tde;

	mutex_lock(&tde->mutex);
	/* Cancel scheduling while the M2M context still exists, then join the
	 * completion helper's tail before releasing that context.
	 */
	v4l2_m2m_streamoff(file, ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	flush_work(&ctx->work);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&tde->mutex);
	return 0;
}

const struct v4l2_file_operations gk_tde_fops = {
	.owner = THIS_MODULE,
	.open = tde_open,
	.release = tde_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

const struct v4l2_m2m_ops gk_tde_m2m_ops = {
	.device_run = tde_device_run,
	.job_abort = tde_job_abort,
};

void gk_tde_device_release(struct v4l2_device *v4l2)
{
	struct gk_tde_dev *tde = container_of(v4l2, struct gk_tde_dev, v4l2);

	v4l2_m2m_release(tde->m2m);
	destroy_workqueue(tde->workqueue);
	clk_bulk_put(ARRAY_SIZE(tde->clocks), tde->clocks);
	put_device(tde->dev);
	kfree(tde);
}

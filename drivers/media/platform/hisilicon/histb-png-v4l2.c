// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798 / Goke GK6323 PNG decoder V4L2 M2M and VB2 interface.
 */
#include <linux/dma-buf.h>
#include <linux/slab.h>

#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "histb-png-internal.h"
#include "histb-vb2-isolated.h"

static void png_work(struct work_struct *work)
{
	struct histb_png_ctx *ctx = container_of(work, struct histb_png_ctx, work);
	struct histb_png_dev *png = ctx->png;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct histb_png_image image;
	struct dma_buf *dmabuf = src->vb2_buf.planes[0].dbuf;
	const u8 *data;
	bool cpu_access = false;
	int ret = -ECANCELED;

	if (png_cancelled(ctx))
		goto done;
	if (dmabuf) {
		ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
		if (ret)
			goto done;
		cpu_access = true;
	}
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data) {
		ret = -EFAULT;
		goto done;
	}
	ret = png_parse(data, vb2_get_plane_payload(&src->vb2_buf, 0), &image,
			png->depth_transform);
	if (ret)
		goto done;
	if (image.width != ctx->capture.width || image.height != ctx->capture.height ||
	    image.width != ctx->output.width || image.height != ctx->output.height) {
		ret = -EINVAL;
		goto done;
	}
	ret = png_hw_get(ctx);
	if (ret)
		goto done;
	if (image.color == 3)
		ret = png_decode_indexed(ctx, data, &image, dst);
	else
		ret = png_decode(ctx, data, &image, &dst->vb2_buf,
				 vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0),
				 ctx->capture.bytesperline, ctx->capture.sizeimage);
	png_hw_put(png);

done:
	if (cpu_access) {
		int end_ret = dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);

		if (!ret)
			ret = end_ret;
	}
	dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
	dst->timecode = src->timecode;
	dst->flags &= ~V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
	dst->flags |= src->flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK;
	src->sequence = ctx->out_sequence++;
	dst->sequence = ctx->cap_sequence++;
	dst->field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : ctx->capture.sizeimage);
	if (ret && ret != -ECANCELED)
		dev_dbg(png->dev, "PNG job failed: %d\n", ret);
	/* release joins this worker before freeing its M2M context. */
	v4l2_m2m_buf_done_and_job_finish(png->m2m, ctx->fh.m2m_ctx,
					 ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void png_device_run(void *priv)
{
	struct histb_png_ctx *ctx = priv;

	queue_work(ctx->png->workqueue, &ctx->work);
}

static void png_job_abort(void *priv)
{
	struct histb_png_ctx *ctx = priv;

	WRITE_ONCE(ctx->aborting, true);
	wake_up(&ctx->png->wait);
}

static int png_queue_setup(struct vb2_queue *q, unsigned int *count,
			   unsigned int *planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct histb_png_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->output.sizeimage :
		ctx->capture.sizeimage;

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int png_buffer_prepare(struct vb2_buffer *vb)
{
	struct histb_png_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->type);
	u32 size = output ? ctx->output.sizeimage : ctx->capture.sizeimage;

	if (vb2_plane_size(vb, 0) < size || vb->planes[0].data_offset)
		return -EINVAL;
	if (output) {
		if (!vb2_get_plane_payload(vb, 0) ||
		    vb2_get_plane_payload(vb, 0) > size)
			return -EINVAL;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void png_buffer_queue(struct vb2_buffer *vb)
{
	struct histb_png_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int png_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct histb_png_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->out_sequence = 0;
	else
		ctx->cap_sequence = 0;
	/* A previous STREAMOFF cannot leave an abort latched for the next job. */
	WRITE_ONCE(ctx->aborting, false);
	return 0;
}

static void png_stop_streaming(struct vb2_queue *q)
{
	struct histb_png_ctx *ctx = vb2_get_drv_priv(q);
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

static int png_buffer_init(struct vb2_buffer *vb)
{
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return 0;
	return histb_vb2_isolated_init(vb);
}

static void png_buffer_cleanup(struct vb2_buffer *vb)
{
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return;
	histb_vb2_isolated_cleanup(vb);
}

static const struct vb2_ops png_queue_ops = {
	.queue_setup = png_queue_setup,
	.buf_init = png_buffer_init,
	.buf_prepare = png_buffer_prepare,
	.buf_queue = png_buffer_queue,
	.buf_cleanup = png_buffer_cleanup,
	.start_streaming = png_start_streaming,
	.stop_streaming = png_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int png_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct histb_png_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		/* CAPTURE uses owned MMAP buffers so failed-reset quarantine pins DMA pages. */
		q->io_modes = i ? VB2_MMAP : VB2_MMAP | VB2_DMABUF;
		q->drv_priv = ctx;
		q->buf_struct_size = i ? sizeof(struct histb_vb2_isolated_buf) :
					 sizeof(struct v4l2_m2m_buffer);
		q->ops = &png_queue_ops;
		q->mem_ops = i ? &ctx->png->cap_memops : &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->png->mutex;
		q->dev = ctx->png->dev;
		q->gfp_flags = GFP_DMA32;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int png_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct histb_png_dev *png = video_drvdata(file);

	strscpy(cap->driver, "histb-png", sizeof(cap->driver));
	strscpy(cap->card, png->card, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(png->dev));
	return 0;
}

static int png_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct histb_png_dev *png = video_drvdata(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = PNG_FOURCC;
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
		strscpy(f->description, "PNG (noninterlaced)", sizeof(f->description));
	} else {
		if (f->index >= png->capture_formats)
			return -EINVAL;
		f->pixelformat = histb_png_capture_formats[f->index].fourcc;
	}
	return 0;
}

static int png_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct histb_png_dev *png = video_drvdata(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	const struct histb_png_format *fmt;

	pix->width = clamp_t(u32, pix->width, 1, PNG_MAX_DIM);
	pix->height = clamp_t(u32, pix->height, 1, PNG_MAX_DIM);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->flags = 0;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = PNG_FOURCC;
		pix->bytesperline = 0;
		pix->sizeimage = clamp_t(u32, pix->sizeimage, 67, PNG_MAX_STREAM);
	} else {
		fmt = png_find_capture_format(pix->pixelformat, png->capture_formats);
		if (!fmt)
			fmt = &histb_png_capture_formats[0];
		pix->pixelformat = fmt->fourcc;
		pix->bytesperline = ALIGN(pix->width * fmt->bytes_per_pixel, 16);
		pix->sizeimage = pix->bytesperline * pix->height;
	}
	return 0;
}

static int png_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct histb_png_ctx *ctx = png_ctx(file_to_v4l2_fh(file));

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->output : ctx->capture;
	return 0;
}

static int png_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct histb_png_ctx *ctx = png_ctx(file_to_v4l2_fh(file));
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	ret = png_try_fmt(file, priv, f);
	if (ret)
		return ret;
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		ctx->output = f->fmt.pix;
	else
		ctx->capture = f->fmt.pix;
	return 0;
}

static int png_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *f)
{
	struct histb_png_dev *png = video_drvdata(file);

	if (f->index || (f->pixel_format != PNG_FOURCC &&
			 !png_find_capture_format(f->pixel_format, png->capture_formats)))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = 1;
	f->stepwise.min_height = 1;
	f->stepwise.max_width = PNG_MAX_DIM;
	f->stepwise.max_height = PNG_MAX_DIM;
	f->stepwise.step_width = 1;
	f->stepwise.step_height = 1;
	return 0;
}

const struct v4l2_ioctl_ops histb_png_ioctl_ops = {
	.vidioc_querycap = png_querycap,
	.vidioc_enum_fmt_vid_cap = png_enum_fmt,
	.vidioc_enum_fmt_vid_out = png_enum_fmt,
	.vidioc_enum_framesizes = png_enum_framesizes,
	.vidioc_g_fmt_vid_cap = png_get_fmt,
	.vidioc_g_fmt_vid_out = png_get_fmt,
	.vidioc_try_fmt_vid_cap = png_try_fmt,
	.vidioc_try_fmt_vid_out = png_try_fmt,
	.vidioc_s_fmt_vid_cap = png_set_fmt,
	.vidioc_s_fmt_vid_out = png_set_fmt,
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

static int png_open(struct file *file)
{
	struct histb_png_dev *png = video_drvdata(file);
	struct histb_png_ctx *ctx;
	struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	int ret;

	if (mutex_lock_interruptible(&png->mutex))
		return -ERESTARTSYS;
	if (READ_ONCE(png->removing)) {
		ret = -ENODEV;
		goto unlock;
	}
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}
	ctx->png = png;
	INIT_WORK(&ctx->work, png_work);
	v4l2_fh_init(&ctx->fh, &png->video);
	file->private_data = &ctx->fh;
	fmt.fmt.pix.width = 640;
	fmt.fmt.pix.height = 480;
	fmt.fmt.pix.sizeimage = SZ_1M;
	png_try_fmt(file, &ctx->fh, &fmt);
	ctx->output = fmt.fmt.pix;
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	png_try_fmt(file, &ctx->fh, &fmt);
	ctx->capture = fmt.fmt.pix;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(png->m2m, ctx, png_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		goto unlock;
	}
	v4l2_fh_add(&ctx->fh, file);
	ret = 0;
unlock:
	mutex_unlock(&png->mutex);
	return ret;
}

static int png_release(struct file *file)
{
	struct histb_png_ctx *ctx = png_ctx(file->private_data);
	struct histb_png_dev *png = ctx->png;

	mutex_lock(&png->mutex);
	/* Cancel scheduling while the M2M context still exists, then join the
	 * completion helper's tail before releasing that context.
	 */
	v4l2_m2m_streamoff(file, ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	flush_work(&ctx->work);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&png->mutex);
	return 0;
}

const struct v4l2_file_operations histb_png_fops = {
	.owner = THIS_MODULE,
	.open = png_open,
	.release = png_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

const struct v4l2_m2m_ops histb_png_m2m_ops = {
	.device_run = png_device_run,
	.job_abort = png_job_abort,
};

void histb_png_device_release(struct v4l2_device *v4l2)
{
	struct histb_png_dev *png = container_of(v4l2, struct histb_png_dev, v4l2);

	v4l2_m2m_release(png->m2m);
	destroy_workqueue(png->workqueue);
	png_free_dma_buffers(png);
	clk_bulk_put(ARRAY_SIZE(png->clocks), png->clocks);
	put_device(png->dev);
	kfree(png);
}

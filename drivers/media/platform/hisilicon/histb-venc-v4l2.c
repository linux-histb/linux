// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon VEDU / V500 V4L2 M2M, VB2, ioctl and control frontend.
 */

#include <linux/dma-mapping.h>
#include <linux/gcd.h>
#include <linux/list.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include "histb-venc-internal.h"
#include "histb-venc-mem.h"

#define HISTB_VENC_RAW_WIDTH_STEP	16
#define HISTB_VENC_CODED_WIDTH_STEP	4
#define HISTB_VENC_HEIGHT_STEP		2

static void histb_venc_return_buffers(struct histb_venc_ctx *ctx,
				      enum v4l2_buf_type type,
				      enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *buf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(type))
			buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, state);
	}
}

static int histb_venc_queue_setup(struct vb2_queue *vq,
				  unsigned int *nbuffers,
				  unsigned int *nplanes,
				  unsigned int sizes[],
				  struct device *alloc_devs[])
{
	struct histb_venc_ctx *ctx = vb2_get_drv_priv(vq);
	struct histb_venc_q_data *q_data =
		histb_venc_get_q_data(ctx, vq->type);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		bool is_packed = histb_venc_is_packed_yuv(q_data->pix.pixelformat);
		bool is_single = histb_venc_is_single_420(q_data->pix.pixelformat);
		unsigned int req_planes = is_packed || is_single ? 1 : 2;

		if (*nplanes) {
			if (*nplanes != req_planes ||
			    sizes[0] < histb_venc_raw_plane_size(q_data, 0))
				return -EINVAL;
			if (!is_packed && !is_single &&
			    sizes[1] < histb_venc_raw_plane_size(q_data, 1))
				return -EINVAL;
			return 0;
		}
		if (ctx->b_frames)
			*nbuffers = max(*nbuffers, 2U);
		*nplanes = req_planes;
		sizes[0] = histb_venc_raw_plane_size(q_data, 0);
		if (!is_packed && !is_single)
			sizes[1] = histb_venc_raw_plane_size(q_data, 1);
	} else {
		if (*nplanes)
			return sizes[0] < q_data->pix.sizeimage ||
			       *nplanes != 1 ? -EINVAL : 0;
		*nplanes = 1;
		sizes[0] = q_data->pix.sizeimage;
	}

	return 0;
}

static int histb_venc_buf_prepare(struct vb2_buffer *vb)
{
	struct histb_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct histb_venc_q_data *q_data =
		histb_venc_get_q_data(ctx, vb->vb2_queue->type);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		bool is_packed = histb_venc_is_packed_yuv(q_data->pix.pixelformat);
		bool is_single = histb_venc_is_single_420(q_data->pix.pixelformat);
		unsigned int req_planes = is_packed || is_single ? 1 : 2;
		unsigned int i;

		if (vb->num_planes != req_planes)
			return -EINVAL;
		for (i = 0; i < req_planes; i++) {
			unsigned int size = histb_venc_raw_plane_size(q_data, i);
			unsigned int offset = vb->planes[i].data_offset;

			if (offset > vb2_plane_size(vb, i) ||
			    size > vb2_plane_size(vb, i) - offset ||
			    vb2_get_plane_payload(vb, i) < offset + size)
				return -EINVAL;
		}
	} else {
		if (vb->num_planes != 1 ||
		    vb->planes[0].data_offset > vb2_plane_size(vb, 0) ||
		    q_data->pix.sizeimage >
		    vb2_plane_size(vb, 0) - vb->planes[0].data_offset)
			return -EINVAL;
		if (!vb2_plane_vaddr(vb, 0))
			return -EFAULT;
		vb2_set_plane_payload(vb, 0, 0);
	}

	return 0;
}

static void histb_venc_buf_finish(struct vb2_buffer *vb)
{
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		histb_venc_to_src_buf(vb)->force_keyframe = false;
}

static void histb_venc_buf_queue(struct vb2_buffer *vb)
{
	struct histb_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vbuf->sequence = ctx->dst.sequence++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &histb_venc_eos_event);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int histb_venc_validate_roi(struct histb_venc_ctx *ctx,
				   const struct histb_venc_roi_region *regions)
{
	u32 mb_w = DIV_ROUND_UP(ctx->crop.width, 16);
	u32 mb_h = DIV_ROUND_UP(ctx->crop.height, 16);
	unsigned int i, j;

	for (i = 0; i < HISTB_VENC_ROI_COUNT; i++) {
		const struct histb_venc_roi_region *r = &regions[i];

		if (!(r->x | r->y | r->width | r->height | r->qp_delta))
			continue;
		if (!r->width || !r->height || !r->qp_delta ||
		    r->qp_delta < -30 || r->qp_delta > 30 ||
		    r->x >= mb_w || r->width > mb_w - r->x ||
		    r->y >= mb_h || r->height > mb_h - r->y)
			return -ERANGE;
		for (j = 0; j < i; j++) {
			const struct histb_venc_roi_region *s = &regions[j];

			if (s->width && r->x < s->x + s->width &&
			    s->x < r->x + r->width && r->y < s->y + s->height &&
			    s->y < r->y + r->height)
				return -EINVAL;
		}
	}
	return 0;
}

static void histb_venc_resume_after_drain(struct histb_venc_ctx *ctx)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	ctx->resume_after_last = false;
	v4l2_m2m_clear_state(m2m);
	vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
}

static int histb_venc_q_pm_get(struct histb_venc_dev *venc, struct histb_venc_q_data *q)
{
	int ret;

	lockdep_assert_held(&venc->lock);
	ret = pm_runtime_resume_and_get(venc->dev);
	if (!ret)
		q->pm_active = true;
	return ret;
}

static void histb_venc_q_pm_put(struct histb_venc_dev *venc, struct histb_venc_q_data *q)
{
	lockdep_assert_held(&venc->lock);
	if (!q->pm_active)
		return;

	q->pm_active = false;
	if (venc->removing)
		pm_runtime_put_noidle(venc->dev);
	else
		pm_runtime_put_autosuspend(venc->dev);
}

void histb_venc_v4l2_release_pm_refs(struct histb_venc_dev *venc)
{
	struct histb_venc_ctx *ctx;

	lockdep_assert_held(&venc->lock);
	/* Unbind drops only noidle references while holding fh_lock. */
	guard(spinlock_irqsave)(&venc->vfd.fh_lock);
	list_for_each_entry(ctx, &venc->vfd.fh_list, fh.list) {
		histb_venc_q_pm_put(venc, &ctx->src);
		histb_venc_q_pm_put(venc, &ctx->dst);
	}
}

static int histb_venc_start_streaming(struct vb2_queue *vq,
				      unsigned int count)
{
	struct histb_venc_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(m2m);
	struct histb_venc_q_data *q_data =
		histb_venc_get_q_data(ctx, vq->type);
	int ret;

	if (READ_ONCE(ctx->venc->removing)) {
		ret = -ENODEV;
		goto return_buffers;
	}
	if (ctx->venc->backend->gk6323) {
		if (ctx->b_frames && (ctx->dst.pix.pixelformat != V4L2_PIX_FMT_HEVC ||
				      ctx->slice_output)) {
			ret = -EINVAL;
			goto return_buffers;
		}
		if (ctx->b_frames && vq != dst_vq && vb2_get_num_buffers(vq) < 2) {
			ret = -ENOBUFS;
			goto return_buffers;
		}
		ret = histb_venc_v500_setup_picture(ctx);
		if (ret)
			goto return_buffers;
		if (vq == dst_vq && vb2_get_num_buffers(vq) < ctx->capture_slices) {
			ret = -ENOBUFS;
			goto return_buffers;
		}
	}
	if (ctx->roi_ctrl) {
		ret = histb_venc_validate_roi(ctx, (const void *)ctx->roi_ctrl->p_cur.p_u32);
		if (ret)
			goto return_buffers;
	}
	ret = ctx->venc->backend->alloc_recon(ctx);
	if (ret)
		goto return_buffers;
	ret = histb_venc_q_pm_get(ctx->venc, q_data);
	if (ret)
		goto return_buffers;

	q_data->sequence = 0;
	mutex_lock(&ctx->venc->launch_lock);
	ctx->order = HISTB_VENC_IN_ORDER;
	ctx->job_aborting = false;
	/*
	 * Both OUTPUT and CAPTURE STREAMON (including V4L2 stateful encoder
	 * CAPTURE-only Reset) must start a standalone GOP with fresh headers
	 * and reset RC/AVBR state.
	 */
	ctx->rc_initialized = false;
	ctx->rc_dirty = true;
	ctx->needs_idr = true;
	if (ctx->avbr_policy)
		ctx->avbr_policy->valid = false;
	v4l2_m2m_update_start_streaming_state(m2m, vq);
	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		/*
		 * M2M stops when LAST is completed, but VB2 only latches
		 * -EPIPE at DQBUF. Preserve both a pending empty LAST and
		 * a completed, unread LAST until that dequeue.
		 */
		if (dst_vq->last_buffer_dequeued)
			histb_venc_resume_after_drain(ctx);
		else
			ctx->resume_after_last = v4l2_m2m_dst_buf_is_last(m2m) ||
						 v4l2_m2m_has_stopped(m2m);
	}
	mutex_unlock(&ctx->venc->launch_lock);

	return 0;

return_buffers:
	histb_venc_return_buffers(ctx, vq->type, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void histb_venc_stop_streaming(struct vb2_queue *vq)
{
	struct histb_venc_ctx *ctx = vb2_get_drv_priv(vq);
	bool was_draining;

	histb_venc_abort(ctx);
	mutex_lock(&ctx->venc->launch_lock);
	ctx->resume_after_last = false;
	ctx->order = HISTB_VENC_IN_ORDER;
	was_draining = ctx->fh.m2m_ctx->is_draining;
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);
	if (V4L2_TYPE_IS_OUTPUT(vq->type) && was_draining &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &histb_venc_eos_event);
	mutex_unlock(&ctx->venc->launch_lock);
	histb_venc_return_buffers(ctx, vq->type, VB2_BUF_STATE_ERROR);
	histb_venc_q_pm_put(ctx->venc, histb_venc_get_q_data(ctx, vq->type));
}

static const struct vb2_ops histb_venc_qops = {
	.queue_setup = histb_venc_queue_setup,
	.buf_init = histb_venc_buf_init,
	.buf_prepare = histb_venc_buf_prepare,
	.buf_finish = histb_venc_buf_finish,
	.buf_queue = histb_venc_buf_queue,
	.start_streaming = histb_venc_start_streaming,
	.stop_streaming = histb_venc_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int histb_venc_queue_init(void *priv, struct vb2_queue *src_vq,
				 struct vb2_queue *dst_vq)
{
	struct histb_venc_ctx *ctx = priv;
	struct histb_venc_dev *venc = ctx->venc;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct histb_venc_src_buf);
	src_vq->ops = &histb_venc_qops;
	src_vq->mem_ops = &histb_venc_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &venc->lock;
	src_vq->dev = venc->dev;
	src_vq->dma_dir = DMA_TO_DEVICE;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &histb_venc_qops;
	dst_vq->mem_ops = &histb_venc_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &venc->lock;
	dst_vq->dev = venc->dev;
	/* The CPU writes headers and compacts the device's bitstream. */
	dst_vq->bidirectional = true;

	return vb2_queue_init(dst_vq);
}

static int histb_venc_querycap(struct file *file, void *priv,
			       struct v4l2_capability *cap)
{
	struct histb_venc_dev *venc = video_drvdata(file);
	const char *card = "HiSilicon Hi3798CV200 VEDU encoder";

	if (of_device_is_compatible(venc->dev->of_node, "goke,gk6323v100c-venc"))
		card = "Goke GK6323V100C V500 encoder";
	else if (of_device_is_compatible(venc->dev->of_node, "hisilicon,hi3798mv310-venc"))
		card = "HiSilicon Hi3798MV310 V500 encoder";

	strscpy(cap->driver, "histb-venc", sizeof(cap->driver));
	strscpy(cap->card, card, sizeof(cap->card));
	cap->capabilities = V4L2_CAP_VIDEO_M2M_MPLANE |
			     V4L2_CAP_STREAMING | V4L2_CAP_DEVICE_CAPS;
	cap->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE |
			   V4L2_CAP_STREAMING;
	return 0;
}

static int histb_venc_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	struct histb_venc_src_buf *src;
	struct vb2_buffer *vb;
	int ret;

	lockdep_assert_held(&ctx->venc->lock);
	if (buf->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE || !ctx->force_key_next)
		return v4l2_m2m_ioctl_qbuf(file, priv, buf);

	/* PREPARE_BUF can precede the button and buf_queue can wait for STREAMON. */
	vb = vb2_get_buffer(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx), buf->index);
	if (!vb || READ_ONCE(vb->state) != VB2_BUF_STATE_DEQUEUED)
		return -EINVAL;

	src = histb_venc_to_src_buf(vb);
	src->force_keyframe = true;
	ret = v4l2_m2m_ioctl_qbuf(file, priv, buf);
	if (ret)
		src->force_keyframe = false;
	else
		ctx->force_key_next = false;
	return ret;
}

static int histb_venc_dqbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	int ret;

	ret = v4l2_m2m_ioctl_dqbuf(file, priv, buf);
	if (ret || !V4L2_TYPE_IS_CAPTURE(buf->type) ||
	    !(buf->flags & V4L2_BUF_FLAG_LAST) || !ctx->resume_after_last)
		return ret;

	mutex_lock(&ctx->venc->launch_lock);
	histb_venc_resume_after_drain(ctx);
	mutex_unlock(&ctx->venc->launch_lock);
	v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	return 0;
}

static int histb_venc_streamoff(struct file *file, void *priv, enum v4l2_buf_type type)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	/* M2M aborts the current job before VB2 checks the queue type. */
	if (type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	if (vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m))) {
		/*
		 * M2M cancels the job before stop_streaming(). CAPTURE cancels
		 * the drain, while OUTPUT owes an empty LAST on the very next
		 * destination, including one already owned by hardware.
		 */
		mutex_lock(&ctx->venc->launch_lock);
		if (V4L2_TYPE_IS_CAPTURE(type)) {
			v4l2_m2m_mark_stopped(m2m);
		} else if (m2m->is_draining) {
			m2m->last_src_buf = NULL;
			m2m->next_buf_last = true;
			ctx->job_aborting = true;
		}
		mutex_unlock(&ctx->venc->launch_lock);
	}

	return v4l2_m2m_ioctl_streamoff(file, priv, type);
}

static bool histb_venc_drain_pending(struct v4l2_m2m_ctx *m2m)
{
	struct vb2_queue *src = v4l2_m2m_get_src_vq(m2m);

	if (!v4l2_m2m_has_stopped(m2m))
		return m2m->is_draining;
	if (!v4l2_m2m_get_dst_vq(m2m)->last_buffer_dequeued)
		return true;

	/* After LAST, only pre-STOP sources can be on the done list. */
	guard(spinlock_irqsave)(&src->done_lock);
	return !list_empty(&src->done_list);
}

static int histb_venc_encoder_cmd(struct file *file, void *priv,
				  struct v4l2_encoder_cmd *cmd)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	struct vb2_queue *src_vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	bool schedule = false;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	/*
	 * Per V4L2 stateful encoder spec, CMD_STOP when either queue is not
	 * streaming is a no-op; avoid latching drain state across STREAMON.
	 */
	if (cmd->cmd == V4L2_ENC_CMD_STOP &&
	    (!vb2_is_streaming(src_vq) || !vb2_is_streaming(dst_vq)))
		return 0;

	/*
	 * Serialize drain state transitions against histb_venc_finish_job() so
	 * V4L2_ENC_CMD_STOP cannot race v4l2_m2m_buf_done_and_job_finish() to
	 * steal an in-flight CAPTURE buffer or strand m2m_ctx->is_draining.
	 */
	mutex_lock(&ctx->venc->launch_lock);
	if (histb_venc_drain_pending(ctx->fh.m2m_ctx)) {
		mutex_unlock(&ctx->venc->launch_lock);
		return -EBUSY;
	}
	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, cmd);
	if (!ret) {
		if (cmd->cmd == V4L2_ENC_CMD_START) {
			vb2_clear_last_buffer_dequeued(dst_vq);
			schedule = true;
		} else if (ctx->b_frames && ctx->fh.m2m_ctx->is_draining) {
			/* An unpaired tail can now run without another source. */
			schedule = true;
		} else if (v4l2_m2m_has_stopped(ctx->fh.m2m_ctx) &&
			   !dst_vq->last_buffer_dequeued) {
			v4l2_event_queue_fh(&ctx->fh, &histb_venc_eos_event);
		}
	}
	mutex_unlock(&ctx->venc->launch_lock);

	/* Resume already-queued OUTPUT/CAPTURE pairs outside launch_lock. */
	if (schedule)
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);

	return ret;
}

static int histb_venc_subscribe_event(struct v4l2_fh *fh,
				      const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static bool histb_venc_raw_supported(const struct histb_venc_backend *backend, u32 format)
{
	if (format == V4L2_PIX_FMT_VYUY || histb_venc_is_planar(format))
		return backend->gk6323;
	if (histb_venc_is_packed_yuv(format))
		return backend->packed_yuv;
	return format == V4L2_PIX_FMT_NV12M || format == V4L2_PIX_FMT_NV21M ||
	       format == V4L2_PIX_FMT_NV12 || format == V4L2_PIX_FMT_NV21;
}

static int histb_venc_enum_fmt(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	static const u32 raw[] = {
		V4L2_PIX_FMT_NV12M, V4L2_PIX_FMT_NV21M,
		V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_UYVY, V4L2_PIX_FMT_YVYU,
		V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21,
		V4L2_PIX_FMT_YUV420, V4L2_PIX_FMT_YVU420, V4L2_PIX_FMT_VYUY,
	};
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	const struct histb_venc_backend *backend = ctx->venc->backend;
	unsigned int i, index = 0;

	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index > (backend->hevc ? 1 : 0))
			return -EINVAL;
		f->pixelformat = f->index ? V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(raw); i++) {
		if (!histb_venc_raw_supported(backend, raw[i]))
			continue;
		if (index++ == f->index) {
			f->pixelformat = raw[i];
			return 0;
		}
	}
	return -EINVAL;
}

static int histb_venc_enum_framesizes(struct file *file, void *priv,
				      struct v4l2_frmsizeenum *fsize)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	const struct histb_venc_backend *backend = ctx->venc->backend;
	u32 format = fsize->pixel_format;
	bool coded = format == V4L2_PIX_FMT_H264 ||
		     (backend->hevc && format == V4L2_PIX_FMT_HEVC);

	if (fsize->index || (!coded && !histb_venc_raw_supported(backend, format)))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = backend->min_width;
	fsize->stepwise.max_width = HISTB_VENC_MAX_WIDTH;
	fsize->stepwise.step_width = coded ? HISTB_VENC_CODED_WIDTH_STEP :
					     HISTB_VENC_RAW_WIDTH_STEP;
	fsize->stepwise.min_height = backend->min_height;
	fsize->stepwise.max_height = HISTB_VENC_MAX_HEIGHT;
	fsize->stepwise.step_height = HISTB_VENC_HEIGHT_STEP;

	return 0;
}

static void histb_venc_try_raw_format(struct histb_venc_ctx *ctx,
				    struct v4l2_pix_format_mplane *pix_mp)
{
	u32 width = pix_mp->width;
	u32 height = pix_mp->height;
	u32 bytesperline;

	if (!histb_venc_raw_supported(ctx->venc->backend, pix_mp->pixelformat))
		pix_mp->pixelformat = V4L2_PIX_FMT_NV12M;

	v4l_bound_align_image(&width, ctx->venc->backend->min_width,
			      HISTB_VENC_MAX_WIDTH, ilog2(HISTB_VENC_RAW_WIDTH_STEP),
			      &height, ctx->venc->backend->min_height,
			      HISTB_VENC_MAX_HEIGHT, ilog2(HISTB_VENC_HEIGHT_STEP), 0);

	if (histb_venc_is_packed_yuv(pix_mp->pixelformat)) {
		bytesperline = clamp_t(u32, pix_mp->plane_fmt[0].bytesperline,
				       width * 2, HISTB_VENC_MAX_STRIDE);
		bytesperline = ALIGN(bytesperline, 16);
		pix_mp->width = width;
		pix_mp->height = height;
		pix_mp->field = V4L2_FIELD_NONE;
		pix_mp->num_planes = 1;
		pix_mp->plane_fmt[0].bytesperline = bytesperline;
		pix_mp->plane_fmt[0].sizeimage = bytesperline * height;
	} else {
		bool planar = ctx->venc->backend->gk6323 &&
			      histb_venc_is_planar(pix_mp->pixelformat);
		bool single;

		bytesperline = clamp_t(u32, pix_mp->plane_fmt[0].bytesperline,
				       width, HISTB_VENC_MAX_STRIDE);
		/* Keep both half-stride planar chroma planes 16-byte aligned. */
		bytesperline = ALIGN(bytesperline, planar ? 32 : 16);

		pix_mp->width = width;
		pix_mp->height = height;
		single = histb_venc_is_single_420(pix_mp->pixelformat);
		pix_mp->field = V4L2_FIELD_NONE;
		pix_mp->num_planes = single ? 1 : 2;
		pix_mp->plane_fmt[0].bytesperline = bytesperline;
		pix_mp->plane_fmt[0].sizeimage = bytesperline * height *
			(single ? 3 : 2) / 2;
		if (!single) {
			pix_mp->plane_fmt[1].bytesperline = bytesperline;
			pix_mp->plane_fmt[1].sizeimage =
				bytesperline * DIV_ROUND_UP(height, 2);
		}
	}
	pix_mp->colorspace = V4L2_COLORSPACE_REC709;
	pix_mp->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	/*
	 * CV200 encodes the input sample values unchanged; H.264 VUI describes
	 * their negotiated range. The V500 path keeps its existing range.
	 */
	if (ctx->venc->backend->v500_layout ||
	    pix_mp->quantization != V4L2_QUANTIZATION_FULL_RANGE)
		pix_mp->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	pix_mp->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static void histb_venc_try_h264_format(struct histb_venc_ctx *ctx,
				       struct v4l2_pix_format_mplane *pix_mp)
{
	u32 width = ctx->crop.width;
	u32 height = ctx->crop.height;
	u32 min_size = max_t(u32,
			     ALIGN(width * height +
				   HISTB_VENC_STREAM_META_SIZE,
				   HISTB_VENC_STREAM_ALIGN),
			     HISTB_VENC_STREAM_MIN_SIZE);

	pix_mp->width = width;
	pix_mp->height = height;
	if (!ctx->venc->backend->hevc || pix_mp->pixelformat != V4L2_PIX_FMT_HEVC)
		pix_mp->pixelformat = V4L2_PIX_FMT_H264;
	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->num_planes = 1;
	pix_mp->plane_fmt[0].bytesperline = 0;
	pix_mp->plane_fmt[0].sizeimage = clamp(pix_mp->plane_fmt[0].sizeimage,
					       min_size,
					       HISTB_VENC_STREAM_MAX_SIZE);
	pix_mp->colorspace = ctx->src.pix.colorspace;
	pix_mp->ycbcr_enc = ctx->src.pix.ycbcr_enc;
	pix_mp->quantization = ctx->src.pix.quantization;
	pix_mp->xfer_func = ctx->src.pix.xfer_func;
}

static void histb_venc_set_crop(struct histb_venc_ctx *ctx, u32 width, u32 height)
{
	struct v4l2_pix_format_mplane dst;

	ctx->crop = (struct v4l2_rect) { .width = width, .height = height };
	histb_venc_pix_to_mplane(&ctx->dst.pix, &dst, false);
	histb_venc_try_h264_format(ctx, &dst);
	histb_venc_mplane_to_pix(&dst, &ctx->dst.pix);
}

static int histb_venc_try_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		histb_venc_try_raw_format(ctx, &f->fmt.pix_mp);
	else
		histb_venc_try_h264_format(ctx, &f->fmt.pix_mp);

	return 0;
}

static int histb_venc_g_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	struct histb_venc_q_data *q_data =
		histb_venc_get_q_data(ctx, f->type);

	histb_venc_pix_to_mplane(&q_data->pix, &f->fmt.pix_mp,
				 V4L2_TYPE_IS_OUTPUT(f->type));
	return 0;
}


static int histb_venc_s_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int ret;

	ret = histb_venc_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;
	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m))) {
		if (V4L2_TYPE_IS_OUTPUT(f->type) ||
		    pix->pixelformat != ctx->dst.pix.pixelformat ||
		    pix->plane_fmt[0].sizeimage != ctx->dst.pix.sizeimage)
			return -EBUSY;
		return 0;
	}

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		histb_venc_mplane_to_pix(pix, &ctx->src.pix);
		histb_venc_set_crop(ctx, pix->width, pix->height);
	} else {
		/* TRY_FMT already derived the read-only dimensions from OUTPUT. */
		histb_venc_mplane_to_pix(pix, &ctx->dst.pix);
	}
	ctx->rc_initialized = false;
	ctx->rc_dirty = true;
	ctx->needs_idr = true;

	return 0;
}

static int histb_venc_g_selection(struct file *file, void *priv,
				  struct v4l2_selection *selection)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);

	if (selection->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	selection->r.left = 0;
	selection->r.top = 0;
	switch (selection->target) {
	case V4L2_SEL_TGT_CROP:
		selection->r.width = ctx->crop.width;
		selection->r.height = ctx->crop.height;
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		selection->r.width = ctx->src.pix.width;
		selection->r.height = ctx->src.pix.height;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static u32 histb_venc_crop_size(s32 origin, u32 size, u32 minimum, u32 maximum,
				u32 step, u32 flags)
{
	s64 end = (s64)origin + size;

	/* Hardware anchors the crop at zero. Preserve the center when free. */
	if (!(flags & (V4L2_SEL_FLAG_LE | V4L2_SEL_FLAG_GE))) {
		size = clamp_t(s64, end + origin, minimum, maximum);
		return round_down(size + step / 2, step);
	}

	size = clamp_t(s64, end, minimum, maximum);
	size = (flags & V4L2_SEL_FLAG_LE) ? round_down(size, step) : round_up(size, step);
	if ((flags & V4L2_SEL_FLAG_LE) && (origin > 0 || size > end))
		return 0;
	if ((flags & V4L2_SEL_FLAG_GE) && (origin < 0 || size < end))
		return 0;
	return size;
}

static int histb_venc_s_selection(struct file *file, void *priv,
				  struct v4l2_selection *selection)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	const struct histb_venc_backend *backend = ctx->venc->backend;
	u32 width, height, flags = selection->flags;

	if (selection->type != V4L2_BUF_TYPE_VIDEO_OUTPUT ||
	    selection->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	width = histb_venc_crop_size(selection->r.left, selection->r.width,
				     backend->min_width, ctx->src.pix.width,
				     HISTB_VENC_CODED_WIDTH_STEP, flags);
	height = histb_venc_crop_size(selection->r.top, selection->r.height,
				      backend->min_height, ctx->src.pix.height,
				      HISTB_VENC_HEIGHT_STEP, flags);
	if (!width || !height)
		return -ERANGE;

	histb_venc_set_crop(ctx, width, height);
	ctx->rc_initialized = false;
	ctx->rc_dirty = true;
	ctx->needs_idr = true;
	selection->r = ctx->crop;

	return 0;
}

static int histb_venc_g_parm(struct file *file, void *priv,
			     struct v4l2_streamparm *parm)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	memset(&parm->parm.output, 0, sizeof(parm->parm.output));
	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe = ctx->timeperframe;
	return 0;
}

static int histb_venc_s_parm(struct file *file, void *priv,
			     struct v4l2_streamparm *parm)
{
	struct histb_venc_ctx *ctx = container_of(file_to_v4l2_fh(file), struct histb_venc_ctx, fh);
	struct v4l2_fract requested;
	u32 factor;

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	requested = parm->parm.output.timeperframe;
	if (!requested.numerator || !requested.denominator)
		return -EINVAL;
	if (requested.denominator < requested.numerator ||
	    requested.denominator > 60ULL * requested.numerator)
		return -ERANGE;

	factor = gcd(requested.numerator, requested.denominator);
	requested.numerator /= factor;
	requested.denominator /= factor;
	/* H.264 VUI writes twice the frame-rate numerator in 32 bits. */
	if (requested.denominator > U32_MAX / 2)
		return -ERANGE;

	if (requested.numerator == ctx->timeperframe.numerator &&
	    requested.denominator == ctx->timeperframe.denominator)
		return histb_venc_g_parm(file, priv, parm);

	/* Do not change cadence until a new stream can start with fresh headers. */
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	ctx->timeperframe = requested;
	ctx->rc_dirty = true;
	return histb_venc_g_parm(file, priv, parm);
}

const struct v4l2_ioctl_ops histb_venc_ioctl_ops = {
	.vidioc_querycap = histb_venc_querycap,
	.vidioc_enum_fmt_vid_cap = histb_venc_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = histb_venc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = histb_venc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = histb_venc_s_fmt,
	.vidioc_enum_fmt_vid_out = histb_venc_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane = histb_venc_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = histb_venc_try_fmt,
	.vidioc_s_fmt_vid_out_mplane = histb_venc_s_fmt,
	.vidioc_enum_framesizes = histb_venc_enum_framesizes,
	.vidioc_g_parm = histb_venc_g_parm,
	.vidioc_s_parm = histb_venc_s_parm,
	.vidioc_g_selection = histb_venc_g_selection,
	.vidioc_s_selection = histb_venc_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = histb_venc_qbuf,
	.vidioc_dqbuf = histb_venc_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = histb_venc_streamoff,
	.vidioc_encoder_cmd = histb_venc_encoder_cmd,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_subscribe_event = histb_venc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static bool histb_venc_ctx_job_active(const struct histb_venc_ctx *ctx)
{
	return ctx->venc->curr_ctx == ctx || ctx->v500_job.active || ctx->rc.pending ||
	       histb_venc_is_b(ctx);
}

static int histb_venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct histb_venc_ctx *ctx =
		container_of(ctrl->handler, struct histb_venc_ctx, ctrl_handler);
	struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	bool hevc = ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC;
	bool is_hevc_qp = ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP ||
			  ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP ||
			  ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP ||
			  ctrl->id == V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP;
	struct histb_venc_qp *qp = &ctx->qp[is_hevc_qp];

	guard(mutex)(&ctx->venc->launch_lock);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		qp->i_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
		qp->p_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP:
		if (ctrl->val > qp->max_qp)
			return -ERANGE;
		qp->min_qp = ctrl->val;
		if (ctx->rc_initialized && is_hevc_qp == hevc)
			ctx->rc.cfg.min_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
	case V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP:
		if (ctrl->val < qp->min_qp)
			return -ERANGE;
		qp->max_qp = ctrl->val;
		if (ctx->rc_initialized && is_hevc_qp == hevc)
			ctx->rc.cfg.max_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->gop_size = ctrl->val;
		ctx->rc_dirty = true;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->requested_bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		if (hevc)
			return -EINVAL;
		if (histb_venc_ctx_job_active(ctx))
			return -EBUSY;
		if (ctx->profile != (u32)ctrl->val) {
			ctx->profile = ctrl->val;
			ctx->rc_dirty = true;
			/* SPS/PPS and CABAC mode must change on an IDR boundary. */
			ctx->needs_idr = true;
		}
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		if (histb_venc_ctx_job_active(ctx))
			return -EBUSY;
		ctx->frame_rc = ctrl->val;
		ctx->rc_initialized = false;
		ctx->rc_dirty = true;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		if (histb_venc_ctx_job_active(ctx))
			return -EBUSY;
		if (ctx->bitrate_mode != ctrl->val) {
			ctx->bitrate_mode = ctrl->val;
			ctx->rc_initialized = false;
			ctx->rc_dirty = true;
			ctx->needs_idr = true;
			if (ctx->avbr_policy)
				ctx->avbr_policy->valid = false;
		}
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_key_next = true;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_ENABLE:
	case V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_IDC:
	case V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_WIDTH:
	case V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_HEIGHT:
		if (hevc)
			return -EINVAL;
		if (histb_venc_ctx_job_active(ctx))
			return -EBUSY;
		if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_ENABLE)
			ctx->sar_enabled = ctrl->val;
		else if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_IDC)
			ctx->sar_idc = ctrl->val;
		else if (ctrl->id == V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_WIDTH)
			ctx->sar_width = ctrl->val;
		else
			ctx->sar_height = ctrl->val;
		ctx->needs_idr = true;
		break;
	case V4L2_CID_MPEG_VIDEO_B_FRAMES:
		if (ctrl->val && !hevc)
			return -EINVAL;
		if (vb2_is_streaming(dst_vq) ||
		    vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)))
			return -EBUSY;
		ctx->b_frames = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP:
		ctx->b_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD:
	case V4L2_CID_MPEG_VIDEO_CYCLIC_INTRA_REFRESH_MB:
		if (vb2_is_streaming(dst_vq))
			return -EBUSY;
		if (ctrl->id == V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD)
			ctx->refresh.period = ctrl->val;
		else
			ctx->refresh.mb = ctrl->val;
		break;
	case V4L2_CID_HISTB_VENC_SLICE_OUTPUT:
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE:
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB:
		/* OUTPUT can hold the next segment while CAPTURE is stopped. */
		if (ctx->venc->backend->gk6323 && vb2_is_streaming(dst_vq))
			return -EBUSY;
		if (ctrl->id == V4L2_CID_HISTB_VENC_SLICE_OUTPUT)
			ctx->slice_output = ctrl->val;
		else if (ctrl->id == V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE)
			ctx->slice_mode = ctrl->val;
		else
			ctx->slice_max_mb = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_BYTES:
		ctx->slice_max_bytes = ctrl->val;
		break;
	case V4L2_CID_HISTB_VENC_ROI_REGIONS:
		if (vb2_is_streaming(dst_vq))
			return -EBUSY;
		return histb_venc_validate_roi(ctx, (const void *)ctrl->p_new.p_u32);
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops histb_venc_ctrl_ops = {
	.s_ctrl = histb_venc_s_ctrl,
};

static const struct v4l2_ctrl_config histb_venc_slice_output_cfg = {
	.ops = &histb_venc_ctrl_ops,
	.id = V4L2_CID_HISTB_VENC_SLICE_OUTPUT,
	.name = "HiSTB Slice Output",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static const struct v4l2_ctrl_config histb_venc_slice_max_mb_cfg = {
	.ops = &histb_venc_ctrl_ops,
	.id = V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB,
	.name = "Number of MBs in a Slice",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 1,
	.max = 65535,
	.step = 1,
	.def = 1,
};

static const struct v4l2_ctrl_config histb_venc_slice_max_bytes_cfg = {
	.ops = &histb_venc_ctrl_ops,
	.id = V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_BYTES,
	.name = "Maximum Bytes in a Slice",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = 512,
	.max = 65535,
	.step = 1,
	.def = 512,
};

static const struct v4l2_ctrl_config histb_venc_roi_regions_cfg = {
	.ops = &histb_venc_ctrl_ops,
	.id = V4L2_CID_HISTB_VENC_ROI_REGIONS,
	.name = "HiSTB ROI Regions",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0,
	.max = U32_MAX,
	.step = 1,
	.dims = { HISTB_VENC_ROI_COUNT, HISTB_VENC_ROI_WORDS },
};


static void histb_venc_set_default_formats(struct histb_venc_ctx *ctx)
{
	struct v4l2_pix_format_mplane pix_mp;

	memset(&pix_mp, 0, sizeof(pix_mp));
	pix_mp.width = HISTB_VENC_DEFAULT_WIDTH;
	pix_mp.height = HISTB_VENC_DEFAULT_HEIGHT;
	pix_mp.plane_fmt[0].bytesperline = HISTB_VENC_DEFAULT_WIDTH;
	histb_venc_try_raw_format(ctx, &pix_mp);
	histb_venc_mplane_to_pix(&pix_mp, &ctx->src.pix);
	histb_venc_set_crop(ctx, pix_mp.width, pix_mp.height);
}

static void histb_venc_free_ctx(struct histb_venc_ctx *ctx)
{
	/* Unsubscribing control events still needs the handler lock. */
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	kfree(ctx);
}

static int histb_venc_open(struct file *file)
{
	struct histb_venc_dev *venc = video_drvdata(file);
	struct histb_venc_ctx *ctx;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl *ctrl;
	int ret;

	if (mutex_lock_interruptible(&venc->lock))
		return -ERESTARTSYS;
	if (READ_ONCE(venc->removing) || !video_is_registered(&venc->vfd)) {
		mutex_unlock(&venc->lock);
		return -ENODEV;
	}

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		mutex_unlock(&venc->lock);
		return -ENOMEM;
	}

	ctx->venc = venc;
	ctx->qp[0] = (struct histb_venc_qp) {
		.i_qp = HISTB_VENC_DEFAULT_QP,
		.p_qp = HISTB_VENC_DEFAULT_QP,
		.min_qp = HISTB_VENC_DEFAULT_MIN_QP,
		.max_qp = HISTB_VENC_DEFAULT_MAX_QP,
	};
	ctx->qp[1] = ctx->qp[0];
	ctx->gop_size = 50;
	ctx->requested_bitrate = HISTB_VENC_DEFAULT_BITRATE;
	ctx->profile = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
	ctx->timeperframe.numerator = 1;
	ctx->timeperframe.denominator = HISTB_VENC_DEFAULT_FPS;
	ctx->frame_rc = true;
	ctx->bitrate_mode = venc->backend->gk6323 ?
		V4L2_MPEG_VIDEO_BITRATE_MODE_VBR :
		V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
	ctx->rc_dirty = true;
	histb_venc_set_default_formats(ctx);
	v4l2_fh_init(&ctx->fh, video_devdata(file));

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 20);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
			  0, 51, 1, HISTB_VENC_DEFAULT_QP);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
			  0, 51, 1, HISTB_VENC_DEFAULT_QP);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
			  0, 51, 1, HISTB_VENC_DEFAULT_MIN_QP);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
			  0, 51, 1, HISTB_VENC_DEFAULT_MAX_QP);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 300, 1, 50);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE,
			  HISTB_VENC_MIN_BITRATE, HISTB_VENC_MAX_BITRATE, 1,
			  HISTB_VENC_DEFAULT_BITRATE);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 1);
	v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ,
			       venc->backend->gk6323 ? 0 : BIT(V4L2_MPEG_VIDEO_BITRATE_MODE_VBR),
			       ctx->bitrate_mode);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
			       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_WIDTH,
			  1, 65535, 1, 1);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_VUI_EXT_SAR_HEIGHT,
			  1, 65535, 1, 1);
	v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_IDC,
			       V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_EXTENDED,
			       0, V4L2_MPEG_VIDEO_H264_VUI_SAR_IDC_1x1);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_VUI_SAR_ENABLE, 0, 1, 1, 0);
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_handler, NULL,
				 V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR,
				 0, 1, 1, 1);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (venc->backend->hevc) {
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP,
				  0, 51, 1, HISTB_VENC_DEFAULT_QP);
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP,
				  0, 51, 1, HISTB_VENC_DEFAULT_QP);
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP,
				  0, 51, 1, HISTB_VENC_DEFAULT_MIN_QP);
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP,
				  0, 51, 1, HISTB_VENC_DEFAULT_MAX_QP);
		ctrl = v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, NULL,
					      V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
					      V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
					      0, V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
		if (ctrl)
			ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	}
	if (venc->backend->gk6323) {
		const u32 cyclic = V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD_TYPE_CYCLIC;
		const u32 random = V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD_TYPE_RANDOM;
		u32 units = DIV_ROUND_UP(HISTB_VENC_MAX_WIDTH, 16) *
			    DIV_ROUND_UP(HISTB_VENC_MAX_HEIGHT, 16);

		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 1, 1, 0);
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP,
				  0, 51, 1, HISTB_VENC_DEFAULT_QP);
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_CYCLIC_INTRA_REFRESH_MB, 0, units, 1, 0);
		v4l2_ctrl_new_std(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				  V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD, 0, units, 1, 0);
		ctrl = v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, NULL,
					      V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD_TYPE,
					      cyclic, BIT(random), cyclic);
		if (ctrl)
			ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	}
	if (venc->backend->multislice) {
		unsigned int max_mode = venc->backend->gk6323 ?
			V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB :
			V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_BYTES;

		v4l2_ctrl_new_std_menu(&ctx->ctrl_handler, &histb_venc_ctrl_ops,
				       V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE,
				       max_mode, 0, V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE);
		v4l2_ctrl_new_custom(&ctx->ctrl_handler, &histb_venc_slice_max_mb_cfg, NULL);
		v4l2_ctrl_new_custom(&ctx->ctrl_handler, venc->backend->gk6323 ?
				     &histb_venc_slice_output_cfg : &histb_venc_slice_max_bytes_cfg,
				     NULL);
	}
	if (venc->backend->roi)
		ctx->roi_ctrl = v4l2_ctrl_new_custom(&ctx->ctrl_handler,
						    &histb_venc_roi_regions_cfg, NULL);
	if (ctx->ctrl_handler.error) {
		ret = ctx->ctrl_handler.error;
		goto free_ctx;
	}
	ctx->fh.ctrl_handler = &ctx->ctrl_handler;

	m2m_ctx = v4l2_m2m_ctx_init(venc->m2m_dev, ctx, histb_venc_queue_init);
	ctx->fh.m2m_ctx = m2m_ctx;
	if (IS_ERR(m2m_ctx)) {
		ret = PTR_ERR(m2m_ctx);
		goto free_ctx;
	}

	v4l2_fh_add(&ctx->fh, file);
	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_handler);
	if (ret)
		goto del_fh;
	mutex_unlock(&venc->lock);

	return 0;

del_fh:
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(m2m_ctx);
free_ctx:
	histb_venc_free_ctx(ctx);
	mutex_unlock(&venc->lock);
	return ret;
}

static int histb_venc_release(struct file *file)
{
	struct histb_venc_ctx *ctx =
		container_of(file->private_data, struct histb_venc_ctx, fh);
	struct histb_venc_dev *venc = ctx->venc;

	mutex_lock(&venc->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	/*
	 * Join any finishing threaded IRQ or watchdog tail after M2M job
	 * cancellation before freeing per-context DMA and AVBR state.
	 */
	mutex_lock(&venc->launch_lock);
	mutex_unlock(&venc->launch_lock);
	kvfree(ctx->avbr_policy);
	histb_v500_free(venc->dev, &ctx->v500_memory);
	if (ctx->recon_cpu) {
		histb_media_smmu_unmap(&ctx->recon_map);
		dma_free_coherent(venc->dev, ctx->recon_size,
				  ctx->recon_cpu, ctx->recon_dma);
	}
	histb_venc_free_ctx(ctx);
	mutex_unlock(&venc->lock);

	return 0;
}

const struct v4l2_file_operations histb_venc_fops = {
	.owner = THIS_MODULE,
	.open = histb_venc_open,
	.release = histb_venc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};


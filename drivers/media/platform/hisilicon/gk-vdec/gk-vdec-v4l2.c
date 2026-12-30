// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C V4L2 M2M, VB2 queue, and ioctl frontend.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#if IS_ENABLED(CONFIG_VIDEOBUF2_VMALLOC)
#include <media/videobuf2-vmalloc.h>
#endif

#include "gk-vdec-stateful.h"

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

static void gk_vdec_invalidate_frame(struct gk_vdec_ctx *ctx,
				     struct gk_vdec_frame_buf *frame)
{
	if (frame->apc_slot >= 0 && frame->apc_slot < GK_VDEC_DPB_SIZE &&
	    ctx->apc[frame->apc_slot] == frame)
		ctx->apc[frame->apc_slot] = NULL;
	frame->apc_slot = GK_VDEC_APC_INVALID;
	frame->avs.valid = false;
	frame->recon_valid = false;
	frame->decode_gen = 0;
	frame->vp9_slot_id = GK_VDEC_APC_INVALID;
	gk_vdec_vp9_drop_dpb_ref(ctx, frame);
}

static int gk_vdec_run_stateless_codec(struct gk_vdec_ctx *ctx,
				       struct vb2_v4l2_buffer *src,
				       struct vb2_v4l2_buffer *dst,
				       bool *run_hw, enum v4l2_field *field)
{
	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_H264_SLICE:
	case V4L2_PIX_FMT_H264_MVC:
		return gk_vdec_h264_run(ctx, src, dst, run_hw, field);
	case V4L2_PIX_FMT_HEVC_SLICE:
		return gk_vdec_hevc_run(ctx, src, dst, run_hw, field);
	case V4L2_PIX_FMT_VP9_FRAME:
		return gk_vdec_vp9_run(ctx, src, dst, run_hw);
	case V4L2_PIX_FMT_MPEG2_SLICE:
		return gk_vdec_mpeg2_run(ctx, src, dst, run_hw, field);
	case V4L2_PIX_FMT_VP8_FRAME:
		return gk_vdec_vp8_run(ctx, src, dst, run_hw);
	case V4L2_PIX_FMT_AVS_SLICE:
		return gk_vdec_avs_run(ctx, src, dst, run_hw, field);
	default:
		return -EINVAL;
	}
}

static void gk_vdec_commit_stateless_report(struct gk_vdec_ctx *ctx,
					    struct vb2_v4l2_buffer *dst,
					    const struct gk_vdec_hw_result *res)
{
	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_HEVC_SLICE:
		gk_vdec_hevc_check_report(ctx, res);
		break;
	case V4L2_PIX_FMT_VP9_FRAME:
		gk_vdec_vp9_check_report(ctx, res);
		gk_vdec_vp9_commit_state(ctx);
		break;
	case V4L2_PIX_FMT_MPEG2_SLICE:
		gk_vdec_mpeg2_check_report(ctx, res);
		break;
	case V4L2_PIX_FMT_VP8_FRAME:
		gk_vdec_vp8_check_report(ctx, res);
		gk_vdec_vp8_commit_state(ctx);
		break;
	case V4L2_PIX_FMT_AVS_SLICE:
		gk_vdec_avs_check_report(ctx, res);
		gk_vdec_avs_commit_state(ctx, vb2_to_gk_frame(dst));
		break;
	default:
		gk_vdec_h264_check_report(ctx, res);
		break;
	}
}

static void gk_vdec_reset_stateless_job(struct gk_vdec_ctx *ctx,
					struct vb2_v4l2_buffer *src,
					struct vb2_v4l2_buffer *dst)
{
	gk_vdec_h264_reset_state(ctx);
	gk_vdec_mpeg2_reset_state(ctx);
	ctx->vp9_pending_valid = false;
	ctx->vp8_pending_valid = false;
	gk_vdec_invalidate_frame(ctx, vb2_to_gk_frame(dst));
	src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
}

static void gk_vdec_run_stateless_locked(struct gk_vdec_ctx *ctx,
					 struct vb2_v4l2_buffer *src,
					 struct vb2_v4l2_buffer *dst,
					 struct media_request *src_req,
					 enum vb2_buffer_state *src_state,
					 enum vb2_buffer_state *dst_state)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_hw_result res;
	enum v4l2_field field = V4L2_FIELD_NONE;
	bool run_hw = false;
	bool mpeg2 = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG2_SLICE;
	bool unpaired;
	int ret;

	lockdep_assert_held(&ctx->cap_buf_lock);
	ctx->job_ref_error = false;
	ctx->job_ctrls = src_req ? v4l2_ctrl_request_hdl_find(src_req, &ctx->ctrl_handler) : NULL;
	ret = ctx->job_ctrls ? v4l2_ctrl_request_setup(src_req, &ctx->ctrl_handler) : -ENOENT;
	if (!ret)
		ret = gk_vdec_vb2_begin_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	if (!ret) {
		ret = gk_vdec_run_stateless_codec(ctx, src, dst, &run_hw, &field);
		gk_vdec_vb2_end_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	}

	v4l2_ctrl_request_hdl_put(ctx->job_ctrls);
	ctx->job_ctrls = NULL;
	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_handler);

	v4l2_m2m_buf_copy_metadata(src, dst, true);
	if (ret) {
		dev_err_ratelimited(vdec->dev, "codec 0x%08x prepare failed: %d\n",
				    ctx->src_fmt.pixelformat, ret);
		gk_vdec_reset_stateless_job(ctx, src, dst);
		*src_state = VB2_BUF_STATE_ERROR;
		*dst_state = VB2_BUF_STATE_ERROR;
		return;
	}

	/* Surface allocation clears decode_error. Merge selected references afterwards. */
	if (ctx->job_ref_error)
		vb2_to_gk_frame(dst)->decode_error = true;

	src->sequence = ctx->src_seq++;
	dst->field = field;
	if (!run_hw) {
		/* Keep the surface private until the next slice or picture boundary. */
		dst->flags |= V4L2_BUF_FLAG_ERROR;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		*src_state = VB2_BUF_STATE_DONE;
		*dst_state = VB2_BUF_STATE_ERROR;
		return;
	}

	ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma, ctx->job_inner_ram, &res);
	if (!ret)
		ret = gk_vdec_mdma_repair(ctx, &res);
	if (!ret)
		gk_vdec_commit_stateless_report(ctx, dst, &res);

	unpaired = (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_SLICE ||
		ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_MVC) &&
	       ctx->h264_pending_field;

	if (!ret && mpeg2 && ctx->mpeg2_pending_dst == dst) {
		struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);

		/*
		 * The M2M core can return an unmatched field on FLUSH or a
		 * timestamp change. Do not expose it as a complete picture.
		 */
		if (dst->flags & V4L2_BUF_FLAG_ERROR)
			frame->decode_error = true;
		frame->recon_valid = false;
		dst->flags |= V4L2_BUF_FLAG_ERROR;
		dst->sequence = ctx->dst_seq++;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		*src_state = VB2_BUF_STATE_DONE;
		*dst_state = VB2_BUF_STATE_ERROR;
		return;
	}

	if (!ret && !unpaired) {
		struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);

		ret = gk_vdec_present_frame(ctx, frame, dst);
		if (ret) {
			frame->recon_valid = false;
			frame->decode_gen = 0;
			dst->flags |= V4L2_BUF_FLAG_ERROR;
		} else {
			frame->decode_gen = ++ctx->decode_gen;
		}
	}

	if (!ret) {
		struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);

		*src_state = VB2_BUF_STATE_DONE;
		*dst_state = VB2_BUF_STATE_DONE;
		if (unpaired) {
			/*
			 * A final slice without HOLD ends the picture, including
			 * when FLUSH cleared HOLD before the worker started.
			 * Never arm it again for an unmatched first field.
			 */
			gk_vdec_h264_reset_state(ctx);
			gk_vdec_invalidate_frame(ctx, frame);
			dst->flags |= V4L2_BUF_FLAG_ERROR;
			vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
			*dst_state = VB2_BUF_STATE_ERROR;
		} else {
			src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
			/* The first MPEG-2 field already reserved this sequence. */
			if (!mpeg2 || !dst->is_held)
				dst->sequence = ctx->dst_seq++;
			if (frame->decode_error ||
			    (dst->flags & V4L2_BUF_FLAG_ERROR)) {
				dst->flags |= V4L2_BUF_FLAG_ERROR;
				*dst_state = VB2_BUF_STATE_ERROR;
			}
		}
	} else {
		gk_vdec_reset_stateless_job(ctx, src, dst);
		*src_state = VB2_BUF_STATE_ERROR;
		*dst_state = VB2_BUF_STATE_ERROR;
	}
}

static void gk_vdec_device_run(void *priv)
{
	struct gk_vdec_ctx *ctx = priv;
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct vb2_v4l2_buffer *src, *dst;
	struct media_request *src_req;
	enum vb2_buffer_state src_state = VB2_BUF_STATE_ERROR;
	enum vb2_buffer_state dst_state = VB2_BUF_STATE_ERROR;

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_AVS2:
		gk_vdec_avs2_device_run(ctx);
		return;
	case V4L2_PIX_FMT_MPEG1:
		gk_vdec_mpeg1_device_run(ctx);
		return;
	case V4L2_PIX_FMT_MPEG4:
		gk_vdec_mpeg4_device_run(ctx);
		return;
	case V4L2_PIX_FMT_VC1_ANNEX_G:
	case V4L2_PIX_FMT_VC1_ANNEX_L:
		gk_vdec_vc1_device_run(ctx);
		return;
	case V4L2_PIX_FMT_VP6:
	case V4L2_PIX_FMT_VP6F:
	case V4L2_PIX_FMT_VP6A:
		gk_vdec_vp6_device_run(ctx);
		return;
	default:
		break;
	}

	/* Serialize the HOLD handoff to M2M with OUTPUT enqueue and FLUSH. */
	guard(mutex)(&ctx->cap_buf_lock);
	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src || !dst)
		return;

	dst->flags &= ~V4L2_BUF_FLAG_ERROR;
	ctx->job_repair.valid = false;
	src_req = src->vb2_buf.req_obj.req;

	gk_vdec_run_stateless_locked(ctx, src, dst, src_req,
				     &src_state, &dst_state);
	v4l2_m2m_buf_done_and_job_finish_states(vdec->m2m_dev, ctx->fh.m2m_ctx,
						src_state, dst_state);
}

const struct v4l2_m2m_ops gk_vdec_m2m_ops = {
	.device_run	= gk_vdec_device_run,
	.job_ready	= gk_vdec_job_ready,
};

/* ---------- VB2 Queue Operations ---------- */

static int gk_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned long flags;
	u32 size, src_pixfmt;

	spin_lock_irqsave(&ctx->state_lock, flags);
	size = V4L2_TYPE_IS_OUTPUT(vq->type) ?
	       ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;
	src_pixfmt = ctx->src_fmt.pixelformat;
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	if (!V4L2_TYPE_IS_OUTPUT(vq->type) &&
	    gk_vdec_src_is_stateful(src_pixfmt) &&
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
	unsigned long flags;
	u32 size;

	spin_lock_irqsave(&ctx->state_lock, flags);
	size = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
	       ctx->src_fmt.sizeimage : (ctx->cap_sizeimage ?: ctx->dst_fmt.sizeimage);
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	/* Single-planar bytesused includes data_offset. Check the new import. */
	if (vb->num_planes != 1 || vb2_plane_size(vb, 0) < size ||
	    vb2_get_plane_payload(vb, 0) > vb2_plane_size(vb, 0) ||
	    vb->planes[0].data_offset > vb2_get_plane_payload(vb, 0))
		return -EINVAL;
	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		dma_addr_t dma = gk_vdec_capture_dma(vb);

		if (!IS_ALIGNED(dma, 16U) || !gk_vdec_dma_ok(dma, size))
			return -ERANGE;
		vb2_set_plane_payload(vb, 0, size);
	}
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

/*
 * M2M releases a held buffer immediately on timestamp change or FLUSH.
 * End the queued picture before dispatch, or submit its cached slices
 * before exposing the next timestamp to the scheduler.
 */
static void gk_vdec_h264_boundary(struct gk_vdec_ctx *ctx, struct vb2_buffer *next)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_last_src_buf(m2m);
	struct vb2_v4l2_buffer *dst;
	struct gk_vdec_frame_buf *frame;

	lockdep_assert_held(&ctx->cap_buf_lock);
	if (src) {
		if (next && src->vb2_buf.timestamp != next->timestamp)
			src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		return;
	}
	if (!ctx->h264_partial || (next && ctx->h264_partial_ts == next->timestamp))
		return;

	dst = v4l2_m2m_next_dst_buf(m2m);
	if (!dst || !dst->is_held || dst != ctx->h264_partial_dst)
		return;

	frame = vb2_to_gk_frame(dst);
	if (gk_vdec_h264_finish_held(ctx, dst)) {
		gk_vdec_invalidate_frame(ctx, frame);
		dst->flags |= V4L2_BUF_FLAG_ERROR;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	} else {
		frame->decode_gen = ++ctx->decode_gen;
	}
	dst->sequence = ctx->dst_seq++;
	gk_vdec_h264_reset_state(ctx);
}

static void gk_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->type) &&
	    (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_SLICE ||
	     ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_MVC)) {
		guard(mutex)(&ctx->cap_buf_lock);
		gk_vdec_h264_boundary(ctx, vb);
		v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
	if (!V4L2_TYPE_IS_OUTPUT(vb->type) &&
	    gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat))
		gk_vdec_sf_try_last(ctx);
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
	struct vb2_v4l2_buffer *vbuf;
	bool is_output = V4L2_TYPE_IS_OUTPUT(vq->type);
	int ret = 0;

	if (READ_ONCE(ctx->vdec->removing)) {
		ret = -ENODEV;
		goto err_out;
	}
	if (READ_ONCE(ctx->vdec->suspended)) {
		ret = -EIO;
		goto err_out;
	}
	if (is_output) {
		ctx->src_seq = 0;
		ctx->hevc_sps = (struct v4l2_ctrl_hevc_sps){};
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		if (!ctx->down_msg.cpu) {
			ret = gk_vdec_dma_alloc(ctx->vdec, &ctx->down_msg,
						GK_VDEC_DOWN_SIZE, false);
			if (ret)
				goto err_out;
		}
	} else {
		ctx->dst_seq = 0;
	}

	/* Stateful codecs check capacity when they latch the parsed format. */
	if (!is_output && !gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat)) {
		u32 req_size;
		unsigned long flags;
		unsigned int i;

		spin_lock_irqsave(&ctx->state_lock, flags);
		req_size = ctx->dst_fmt.sizeimage;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		for (i = 0; i < vq->max_num_buffers; i++) {
			struct vb2_buffer *vb = vq->bufs[i];

			if (vb && (vb->state == VB2_BUF_STATE_ACTIVE ||
				   vb->prepared) &&
			    vb2_plane_size(vb, 0) < req_size) {
				ret = -EINVAL;
				goto err_out;
			}
		}
	}

	/*
	 * Allocate stateful codec state on whichever queue streams first so
	 * STREAMON(CAPTURE) before STREAMON(OUTPUT) records cap_* cleanly.
	 */
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2) {
		ret = gk_vdec_avs2_alloc(ctx);
		if (ret)
			goto err_out;
	} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1) {
		ret = gk_vdec_mpeg1_alloc(ctx);
		if (ret)
			goto err_out;
	} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4) {
		ret = gk_vdec_mpeg4_alloc(ctx);
		if (ret)
			goto err_out;
	} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
		   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L) {
		ret = gk_vdec_vc1_alloc(ctx);
		if (ret)
			goto err_out;
	} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
		   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
		   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A) {
		ret = gk_vdec_vp6_alloc(ctx);
		if (ret)
			goto err_out;
	}

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		ret = gk_vdec_avs2_start_streaming(ctx, is_output);
	else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		ret = gk_vdec_mpeg1_start_streaming(ctx, is_output);
	else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		ret = gk_vdec_mpeg4_start_streaming(ctx, is_output);
	else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
		 ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		ret = gk_vdec_vc1_start_streaming(ctx, is_output);
	else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
		 ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F ||
		 ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6A)
		ret = gk_vdec_vp6_start_streaming(ctx, is_output);
	if (ret)
		goto err_out;
	return 0;

err_out:
	if (is_output) {
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
	} else {
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
	}
	return ret;
}

void gk_vdec_abort_output(struct v4l2_m2m_ctx *m2m)
{
	struct vb2_v4l2_buffer *src;

	while ((src = v4l2_m2m_src_buf_remove(m2m))) {
		gk_vdec_buf_request_complete(&src->vb2_buf);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
	}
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
		vbuf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		if (vbuf && vbuf->is_held) {
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
			vbuf->is_held = false;
			gk_vdec_invalidate_frame(ctx, vb2_to_gk_frame(vbuf));
			vb2_set_plane_payload(&vbuf->vb2_buf, 0, 0);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_h264_reset_apc(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		gk_vdec_abort_output(ctx->fh.m2m_ctx);
	} else {
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_h264_reset_apc(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx))) {
			vbuf->is_held = false;
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		if (gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat))
			vb2_clear_last_buffer_dequeued(vq);
	}

	if (READ_ONCE(ctx->vdec->removing))
		vb2_queue_error(vq);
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

int gk_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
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
	/* Direct reconstruction surfaces are read back for motion compensation. */
	dst_vq->bidirectional = true;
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

	for (i = 0; i < gk_vdec_out_formats_count; i++) {
		if (!gk_vdec_out_fmt_enabled(ctx->vdec, gk_vdec_out_formats[i]))
			continue;
		if (idx == f->index) {
			f->pixelformat = gk_vdec_out_formats[i];
			if (gk_vdec_src_is_stateful(f->pixelformat))
				f->flags |= V4L2_FMT_FLAG_DYN_RESOLUTION;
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
	u32 src = ctx->src_fmt.pixelformat;
	u8 depth = gk_vdec_cap_bit_depth(ctx, src);
	unsigned int i, idx = 0;

	for (i = 0; i < gk_vdec_cap_formats_count; i++) {
		u32 fmt = gk_vdec_cap_formats[i];
		bool ten_bit = gk_vdec_sf_is_10bit_pixfmt(fmt);

		/* HEVC and VP9 can also present 10-bit frames as NV12/NV21. */
		if ((depth == 8 && ten_bit) ||
		    (src == V4L2_PIX_FMT_AVS2 && depth == 10 && !ten_bit))
			continue;
		if (idx++ == f->index) {
			f->pixelformat = fmt;
			return 0;
		}
	}
	return -EINVAL;
}

static int gk_vdec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix = ctx->src_fmt;
	else
		f->fmt.pix = ctx->dst_fmt;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	return 0;
}

static int gk_vdec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format src_fmt;
	unsigned long flags;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		gk_vdec_fill_out_fmt(ctx->vdec, &f->fmt.pix);
	} else {
		u32 src_pixfmt = ctx->src_fmt.pixelformat;

		if (src_pixfmt == V4L2_PIX_FMT_AVS2) {
			gk_vdec_avs2_try_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_MPEG1) {
			gk_vdec_mpeg1_try_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_MPEG4) {
			gk_vdec_mpeg4_try_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_VC1_ANNEX_G ||
			   src_pixfmt == V4L2_PIX_FMT_VC1_ANNEX_L) {
			gk_vdec_vc1_try_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_VP6 ||
			   src_pixfmt == V4L2_PIX_FMT_VP6F ||
			   src_pixfmt == V4L2_PIX_FMT_VP6A) {
			gk_vdec_vp6_try_cap_fmt(ctx, &f->fmt.pix);
		} else {
			spin_lock_irqsave(&ctx->state_lock, flags);
			src_fmt = ctx->src_fmt;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
			if (gk_vdec_sf_is_10bit_pixfmt(f->fmt.pix.pixelformat) &&
			    gk_vdec_cap_bit_depth(ctx, src_pixfmt) == 8)
				f->fmt.pix.pixelformat = V4L2_PIX_FMT_NV12;
			gk_vdec_fill_cap_fmt(&f->fmt.pix, &src_fmt);
		}
	}
	return 0;
}

bool gk_vdec_queue_fits(struct vb2_queue *vq, u32 size)
{
	unsigned int i;

	if (vb2_get_num_buffers(vq) < vq->min_reqbufs_allocation)
		return false;

	for (i = 0; i < vq->max_num_buffers; i++) {
		struct vb2_buffer *vb = vb2_get_buffer(vq, i);

		if (!vb)
			continue;
		/* A detached DMABUF slot retains its allocation minimum. */
		if ((vb2_plane_size(vb, 0) ?: vb->planes[0].min_length) < size)
			return false;
	}
	return true;
}

static int gk_vdec_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	unsigned long flags;

	if (vb2_is_streaming(vq) || (!V4L2_TYPE_IS_OUTPUT(f->type) && vb2_is_busy(vq)))
		return -EBUSY;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		struct vb2_queue *peer_vq =
			v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
		struct v4l2_pix_format dst_fmt;
		bool stateful;
		u8 depth;

		if (vb2_is_busy(peer_vq))
			return -EBUSY;

		gk_vdec_fill_out_fmt(ctx->vdec, &f->fmt.pix);
		stateful = gk_vdec_src_is_stateful(f->fmt.pix.pixelformat);
		if (vb2_is_busy(vq) &&
		    (stateful || ctx->src_fmt.pixelformat != f->fmt.pix.pixelformat ||
		     !gk_vdec_queue_fits(vq, f->fmt.pix.sizeimage)))
			return -EBUSY;

		vq->supports_requests = !stateful;
		vq->requires_requests = !stateful;
		vq->allow_zero_bytesused = stateful;
		if (stateful)
			vq->subsystem_flags &=
				~VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
		else
			vq->subsystem_flags |=
				VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;

		v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, stateful);
		v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, stateful);
		ctx->fh.m2m_ctx->ignore_cap_streaming = stateful;

		gk_vdec_avs2_free(ctx);
		gk_vdec_mpeg1_free(ctx);
		gk_vdec_mpeg4_free(ctx);
		gk_vdec_vc1_free(ctx);
		gk_vdec_vp6_free(ctx);

		depth = gk_vdec_cap_bit_depth(ctx, f->fmt.pix.pixelformat);
		spin_lock_irqsave(&ctx->state_lock, flags);
		ctx->src_fmt = f->fmt.pix;
		dst_fmt = ctx->dst_fmt;
		if (depth == 8 && gk_vdec_sf_is_10bit_pixfmt(dst_fmt.pixelformat))
			dst_fmt.pixelformat = V4L2_PIX_FMT_NV12;
		dst_fmt.width = ctx->src_fmt.width;
		dst_fmt.height = ctx->src_fmt.height;
		gk_vdec_fill_cap_fmt(&dst_fmt, &ctx->src_fmt);
		ctx->dst_fmt = dst_fmt;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	} else {
		u32 src_pixfmt = ctx->src_fmt.pixelformat;

		if (src_pixfmt == V4L2_PIX_FMT_AVS2) {
			gk_vdec_avs2_s_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_MPEG1) {
			gk_vdec_mpeg1_s_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_MPEG4) {
			gk_vdec_mpeg4_s_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_VC1_ANNEX_G ||
			   src_pixfmt == V4L2_PIX_FMT_VC1_ANNEX_L) {
			gk_vdec_vc1_s_cap_fmt(ctx, &f->fmt.pix);
		} else if (src_pixfmt == V4L2_PIX_FMT_VP6 ||
			   src_pixfmt == V4L2_PIX_FMT_VP6F ||
			   src_pixfmt == V4L2_PIX_FMT_VP6A) {
			gk_vdec_vp6_s_cap_fmt(ctx, &f->fmt.pix);
		} else {
			gk_vdec_try_fmt(file, priv, f);
			spin_lock_irqsave(&ctx->state_lock, flags);
			ctx->dst_fmt = f->fmt.pix;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		}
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

	for (i = 0; i < gk_vdec_out_formats_count; i++)
		if (gk_vdec_out_formats[i] == fsize->pixel_format &&
		    gk_vdec_out_fmt_enabled(ctx->vdec, fsize->pixel_format))
			found = true;
	for (i = 0; i < gk_vdec_cap_formats_count; i++)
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
	unsigned long flags;
	u32 bounds_w, bounds_h, disp_w, disp_h, src_pixfmt;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	spin_lock_irqsave(&ctx->state_lock, flags);
	bounds_w = ctx->dst_fmt.width;
	bounds_h = ctx->dst_fmt.height;
	src_pixfmt = ctx->src_fmt.pixelformat;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	disp_w = bounds_w;
	disp_h = bounds_h;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		if (src_pixfmt == V4L2_PIX_FMT_AVS2)
			gk_vdec_avs2_get_display_size(ctx, &disp_w, &disp_h);
		else if (src_pixfmt == V4L2_PIX_FMT_MPEG1)
			gk_vdec_mpeg1_get_display_size(ctx, &disp_w, &disp_h);
		else if (src_pixfmt == V4L2_PIX_FMT_MPEG4)
			gk_vdec_mpeg4_get_display_size(ctx, &disp_w, &disp_h);
		else if (src_pixfmt == V4L2_PIX_FMT_VC1_ANNEX_G ||
			 src_pixfmt == V4L2_PIX_FMT_VC1_ANNEX_L)
			gk_vdec_vc1_get_display_size(ctx, &disp_w, &disp_h);
		else if (src_pixfmt == V4L2_PIX_FMT_VP6 ||
			 src_pixfmt == V4L2_PIX_FMT_VP6F ||
			 src_pixfmt == V4L2_PIX_FMT_VP6A)
			gk_vdec_vp6_get_display_size(ctx, &disp_w, &disp_h);
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = min(disp_w, bounds_w);
		s->r.height = min(disp_h, bounds_h);
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = bounds_w;
		s->r.height = bounds_h;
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

	/* Serialize FLUSH's HOLD update with slice preparation and completion. */
	guard(mutex)(&ctx->cap_buf_lock);
	if (ctx->h264_partial)
		gk_vdec_h264_boundary(ctx, NULL);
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

/* Matches v4l2-mem2mem.c DST_QUEUE_OFF_BASE for single-planar MMAP CAPTURE. */
#define GK_VDEC_DST_QUEUE_OFF_BASE	(1U << 30)

/*
 * A failed DMABUF acquisition can detach the old plane without buf_cleanup.
 * Drop both the old reference and its private allocations before reuse.
 */
static void gk_vdec_drop_detached(struct gk_vdec_ctx *ctx, unsigned int index)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct vb2_buffer *vb = vb2_get_buffer(vq, index);

	lockdep_assert_held(&ctx->cap_buf_lock);
	if (vb && vb->memory == VB2_MEMORY_DMABUF && !gk_vdec_capture_dma(vb)) {
		vb->copied_timestamp = false;
		gk_vdec_buf_cleanup(vb);
	}
}

static int gk_vdec_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct video_device *vdev = video_devdata(file);
	struct vb2_queue *vq;
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(buf->type))
		return v4l2_m2m_ioctl_qbuf(file, priv, buf);

	vq = v4l2_m2m_get_vq(m2m_ctx, buf->type);
	if (!vq)
		return -EINVAL;
	if (buf->flags & V4L2_BUF_FLAG_REQUEST_FD)
		return -EBADR;

	scoped_guard(mutex, &ctx->cap_buf_lock) {
		ret = vb2_qbuf(vq, vdev->v4l2_dev->mdev, buf);
		if (ret)
			gk_vdec_drop_detached(ctx, buf->index);
	}
	if (ret)
		return ret;

	/* Match v4l2_m2m_adjust_mem_offset() for single-planar MMAP CAPTURE. */
	if (buf->memory == V4L2_MEMORY_MMAP)
		buf->m.offset += GK_VDEC_DST_QUEUE_OFF_BASE;

	/* Schedule outside cap_buf_lock: try_run() may invoke device_run() inline. */
	v4l2_m2m_try_schedule(m2m_ctx);
	return 0;
}

static int gk_vdec_dqbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int ret;

	ret = v4l2_m2m_ioctl_dqbuf(file, priv, buf);
	if (ret || V4L2_TYPE_IS_OUTPUT(buf->type) || !(buf->flags & V4L2_BUF_FLAG_LAST))
		return ret;

	/* VB2 latches EPIPE on dequeue, even for an already resumed drain. */
	if (ctx->stale_last) {
		ctx->stale_last--;
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
		v4l2_m2m_try_schedule(m2m);
	}
	return 0;
}

static int gk_vdec_prepare_buf(struct file *file, void *priv,
			       struct v4l2_buffer *buf)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (!V4L2_TYPE_IS_OUTPUT(buf->type)) {
		int ret;

		guard(mutex)(&ctx->cap_buf_lock);
		ret = v4l2_m2m_ioctl_prepare_buf(file, priv, buf);
		if (ret)
			gk_vdec_drop_detached(ctx, buf->index);
		return ret;
	}
	return v4l2_m2m_ioctl_prepare_buf(file, priv, buf);
}

static int gk_vdec_create_bufs(struct file *file, void *priv,
			       struct v4l2_create_buffers *create)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (!V4L2_TYPE_IS_OUTPUT(create->format.type)) {
		guard(mutex)(&ctx->cap_buf_lock);
		return v4l2_m2m_ioctl_create_bufs(file, priv, create);
	}
	return v4l2_m2m_ioctl_create_bufs(file, priv, create);
}

const struct v4l2_ioctl_ops gk_vdec_ioctl_ops = {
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
	.vidioc_qbuf			= gk_vdec_qbuf,
	.vidioc_dqbuf			= gk_vdec_dqbuf,
	.vidioc_prepare_buf		= gk_vdec_prepare_buf,
	.vidioc_create_bufs		= gk_vdec_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd		= gk_vdec_try_decoder_cmd,
	.vidioc_decoder_cmd		= gk_vdec_decoder_cmd,
	.vidioc_subscribe_event		= gk_vdec_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};


// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shared V4L2 stateful M2M format, Dynamic Resolution Change (DRC),
 * capture latching, and EOS publication helpers for GK6323V100C VDEC.
 *
 * All five stateful codecs (AVS2, MPEG-1, MPEG-4, VC-1, VP6) delegate their
 * V4L2 format negotiation, CAPTURE authorization, STREAMON/STREAMOFF metadata
 * retention, and buffer-before-event publication ordering here so their
 * lifecycle invariants cannot drift apart.
 */

#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include "gk-vdec-stateful.h"

static bool gk_vdec_sf_fmt_compat_dims_locked(const struct gk_vdec_sf *sf,
					      u32 w, u32 h, u32 pixfmt,
					      u32 req_w, u32 req_h,
					      bool req_10bit)
{
	if (sf->supports_10bit) {
		if (gk_vdec_sf_is_10bit_pixfmt(pixfmt) != req_10bit)
			return false;
		if (pixfmt == V4L2_PIX_FMT_HISTB_TILED_10)
			return w == req_w && h == req_h;
	}
	return w >= req_w && h >= req_h;
}

static void gk_vdec_sf_req_dims_locked(const struct gk_vdec_sf *sf,
				       u32 *req_w, u32 *req_h)
{
	if (sf->cap_uses_display) {
		*req_w = sf->display_width;
		*req_h = sf->display_height;
	} else {
		*req_w = sf->coded_width;
		*req_h = sf->coded_height;
	}
}

void gk_vdec_sf_init(struct gk_vdec_sf *sf, u32 align_grid,
		     bool cap_uses_display, bool supports_10bit)
{
	memset(sf, 0, sizeof(*sf));
	sf->align_grid = align_grid;
	sf->cap_uses_display = cap_uses_display;
	sf->supports_10bit = supports_10bit;
}

static bool gk_vdec_sf_cap_fits_locked(const struct gk_vdec_sf *sf,
				       const struct v4l2_pix_format *fmt)
{
	u32 req_w, req_h;

	if (!sf->seq_valid)
		return true;
	gk_vdec_sf_req_dims_locked(sf, &req_w, &req_h);
	return gk_vdec_sf_fmt_compat_dims_locked(sf, fmt->width, fmt->height,
						 fmt->pixelformat, req_w, req_h,
						 sf->ten_bit);
}

static bool gk_vdec_sf_capture_queued(struct v4l2_m2m_ctx *m2m)
{
	return vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)) &&
	       v4l2_m2m_num_dst_bufs_ready(m2m);
}

static bool gk_vdec_sf_capture_ready_locked(struct gk_vdec_ctx *ctx,
					    const struct gk_vdec_sf *sf)
{
	return gk_vdec_sf_capture_queued(ctx->fh.m2m_ctx) &&
	       sf->capture_configured &&
	       sf->cap_width == ctx->dst_fmt.width &&
	       sf->cap_height == ctx->dst_fmt.height &&
	       sf->cap_pixfmt == ctx->dst_fmt.pixelformat &&
	       gk_vdec_sf_cap_fits_locked(sf, &ctx->dst_fmt);
}

bool gk_vdec_sf_job_ready_locked(struct gk_vdec_ctx *ctx, const struct gk_vdec_sf *sf,
				 bool staged, bool has_frame)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (v4l2_m2m_has_stopped(m2m))
		return false;
	if (!has_frame && !sf->reorder) {
		/* Only an empty STOP marker can use an incompatible CAPTURE buffer. */
		if (sf->stop == GK_STOP_DRAINING)
			return gk_vdec_sf_capture_queued(m2m);
		if (!v4l2_m2m_num_src_bufs_ready(m2m))
			return false;
		if (!staged)
			return true;
	}
	return gk_vdec_sf_capture_ready_locked(ctx, sf);
}

static bool gk_vdec_sf_latch_cap_locked(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
					struct vb2_queue *cap)
{
	const struct v4l2_pix_format *fmt = &ctx->dst_fmt;

	/* Validate the published layout and its backing buffers under the codec mutex. */
	if (!gk_vdec_sf_cap_fits_locked(sf, fmt) || !gk_vdec_queue_fits(cap, fmt->sizeimage))
		return false;

	sf->cap_width = fmt->width;
	sf->cap_height = fmt->height;
	sf->cap_pixfmt = fmt->pixelformat;
	ctx->cap_sizeimage = fmt->sizeimage;
	sf->capture_configured = true;
	return true;
}

static bool gk_vdec_sf_resume_cap_locked(struct gk_vdec_ctx *ctx,
					 struct gk_vdec_sf *sf)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (vb2_is_streaming(cap) && gk_vdec_sf_latch_cap_locked(ctx, sf, cap))
		return true;

	sf->capture_configured = false;
	return false;
}

bool gk_vdec_sf_capture_ready(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_sf *sf)
{
	guard(spinlock_irqsave)(&ctx->state_lock);
	return gk_vdec_sf_capture_ready_locked(ctx, sf);
}

static void gk_vdec_sf_eval_locked(const struct gk_vdec_ctx *ctx,
				   const struct gk_vdec_sf *sf,
				   u32 coded_w, u32 coded_h,
				   u32 disp_w, u32 disp_h, bool ten_bit,
				   struct gk_vdec_sf_geom_res *res)
{
	u32 req_w = sf->cap_uses_display ? disp_w : coded_w;
	u32 req_h = sf->cap_uses_display ? disp_h : coded_h;
	bool cap_streaming_compat, preconf_ok, geom_changed;

	res->coded_changed = sf->seq_valid &&
		(sf->coded_width != coded_w || sf->coded_height != coded_h);
	res->display_changed = sf->seq_valid &&
		(sf->display_width != disp_w || sf->display_height != disp_h);
	res->depth_changed = sf->seq_valid && sf->supports_10bit &&
		(sf->ten_bit != ten_bit);
	geom_changed = res->coded_changed || res->display_changed ||
		       res->depth_changed;

	cap_streaming_compat = sf->capture_configured &&
		sf->cap_pixfmt == ctx->dst_fmt.pixelformat &&
		gk_vdec_sf_fmt_compat_dims_locked(sf, sf->cap_width,
						  sf->cap_height,
						  sf->cap_pixfmt,
						  req_w, req_h, ten_bit);
	preconf_ok = !geom_changed && cap_streaming_compat &&
		((ALIGN(ctx->src_fmt.width, sf->align_grid) == coded_w &&
		  ALIGN(ctx->src_fmt.height, sf->align_grid) == coded_h) ||
		 (ctx->src_fmt.width == disp_w &&
		  ctx->src_fmt.height == disp_h));

	/*
	 * Trigger reconfiguration (and V4L2_EVENT_SOURCE_CHANGE) strictly on:
	 *  1) an actual mid-stream sequence geometry / bit-depth change,
	 *  2) the first unreported sequence unless preconfigured CAPTURE
	 *     already matches the stream, or
	 *  3) an actively streaming CAPTURE queue whose latched format is
	 *     incompatible with the stream.
	 *
	 * Never treat !capture_configured alone as a format change once
	 * format_reported is already true and geometry is unchanged, so
	 * queued same-resolution AUs cannot clobber allocated CAPTURE
	 * formats or emit duplicate SOURCE_CHANGE events while CAPTURE is
	 * stopped or awaiting STREAMON.
	 */
	res->reconf = geom_changed ||
		      (!sf->format_reported && !preconf_ok) ||
		      (sf->capture_configured && !cap_streaming_compat);
}

bool gk_vdec_sf_geom_changed(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_sf *sf,
			     u32 coded_w, u32 coded_h,
			     u32 disp_w, u32 disp_h, bool ten_bit,
			     bool *coded_changed, bool *disp_changed,
			     bool *depth_changed)
{
	struct gk_vdec_sf_geom_res res;
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	gk_vdec_sf_eval_locked(ctx, sf, coded_w, coded_h, disp_w, disp_h,
			       ten_bit, &res);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (coded_changed)
		*coded_changed = res.coded_changed;
	if (disp_changed)
		*disp_changed = res.display_changed;
	if (depth_changed)
		*depth_changed = res.depth_changed;
	return res.coded_changed || res.display_changed || res.depth_changed;
}

bool gk_vdec_sf_needs_reconf(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_sf *sf,
			     u32 coded_w, u32 coded_h,
			     u32 disp_w, u32 disp_h, bool ten_bit)
{
	struct gk_vdec_sf_geom_res res;
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	gk_vdec_sf_eval_locked(ctx, sf, coded_w, coded_h, disp_w, disp_h,
			       ten_bit, &res);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	return res.reconf;
}

/*
 * CAPTURE may be entirely in userspace at the resolution boundary.
 * Retry after QBUF, consuming exactly one buffer from the old queue.
 */
void gk_vdec_sf_try_last(struct gk_vdec_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst = NULL;
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (ctx->drc_last_pending && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx)) {
		dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (dst)
			ctx->drc_last_pending = false;
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (!dst)
		return;

	dst->sequence = ctx->dst_seq++;
	dst->field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	dst->flags |= V4L2_BUF_FLAG_LAST;
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

bool gk_vdec_sf_apply_geometry(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_sf *sf,
			       const struct gk_vdec_sf_geom *geom,
			       gk_vdec_sf_geom_cb on_change, void *priv,
			       struct vb2_v4l2_buffer *last)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct gk_vdec_sf_geom_res res;
	u32 req_w = sf->cap_uses_display ? geom->display_width :
					   geom->coded_width;
	u32 req_h = sf->cap_uses_display ? geom->display_height :
					   geom->coded_height;
	unsigned long flags;
	bool drc;

	if (!geom->coded_width || !geom->coded_height ||
	    !geom->display_width || !geom->display_height)
		return false;

	spin_lock_irqsave(&ctx->state_lock, flags);
	gk_vdec_sf_eval_locked(ctx, sf, geom->coded_width, geom->coded_height,
			       geom->display_width, geom->display_height,
			       geom->ten_bit, &res);
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	if (on_change &&
	    (res.coded_changed || res.display_changed ||
	     res.depth_changed || res.reconf))
		on_change(ctx, priv, &res);

	spin_lock_irqsave(&ctx->state_lock, flags);
	/* VB2 sets q->streaming only after start_streaming returns. */
	drc = res.reconf && ctx->cap_sizeimage &&
	      (sf->capture_configured || vb2_is_streaming(cap_vq)) &&
	      !v4l2_m2m_has_stopped(ctx->fh.m2m_ctx);
	if (drc && !last)
		ctx->drc_last_pending = true;
	sf->seq_valid = true;
	sf->coded_width = geom->coded_width;
	sf->coded_height = geom->coded_height;
	sf->display_width = geom->display_width;
	sf->display_height = geom->display_height;
	sf->ten_bit = sf->supports_10bit && geom->ten_bit;
	sf->format_reported = true;
	ctx->src_fmt.width = geom->src_width ?: geom->coded_width;
	ctx->src_fmt.height = geom->src_height ?: geom->coded_height;

	if (res.reconf) {
		struct v4l2_pix_format want = ctx->dst_fmt;
		bool dst_fmt_compat = gk_vdec_sf_fmt_compat_dims_locked(
			sf, ctx->dst_fmt.width, ctx->dst_fmt.height,
			ctx->dst_fmt.pixelformat, req_w, req_h, sf->ten_bit);

		want.width = req_w;
		want.height = req_h;
		if (sf->supports_10bit) {
			if (sf->ten_bit) {
				if (want.pixelformat !=
				    V4L2_PIX_FMT_HISTB_TILED_10)
					want.pixelformat = V4L2_PIX_FMT_P010;
			} else if (gk_vdec_sf_is_10bit_pixfmt(want.pixelformat)) {
				want.pixelformat = V4L2_PIX_FMT_NV12;
			}
		}
		gk_vdec_fill_cap_fmt(&want, &ctx->src_fmt);
		/*
		 * Never shrink or overwrite a compatible dst_fmt while CAPTURE
		 * buffers are already allocated (vb2_is_busy), or stride and
		 * plane offsets would disagree with userspace's mapped buffers.
		 */
		if (!vb2_is_busy(cap_vq) || !dst_fmt_compat)
			ctx->dst_fmt = want;
		sf->capture_configured = false;
	}
	/* A sequence can mix field orders. Each buffer reports its own order. */
	ctx->dst_fmt.field = geom->field ?: V4L2_FIELD_NONE;
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	if (res.reconf) {
		static const struct v4l2_event ev = {
			.type = V4L2_EVENT_SOURCE_CHANGE,
			.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
		};

		v4l2_event_queue_fh(&ctx->fh, &ev);
	}
	if (drc) {
		/* Publish the new format and event before QBUF can complete LAST. */
		spin_lock_irqsave(&ctx->state_lock, flags);
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		if (last)
			last->flags |= V4L2_BUF_FLAG_LAST;
		else
			gk_vdec_sf_try_last(ctx);
	}
	return res.reconf;
}

static void gk_vdec_sf_clamp_cap_fmt_locked(const struct gk_vdec_ctx *ctx,
					    const struct gk_vdec_sf *sf,
					    struct v4l2_pix_format *pix)
{
	if (sf && sf->seq_valid &&
	    vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx))) {
		u32 req_w, req_h;

		gk_vdec_sf_req_dims_locked(sf, &req_w, &req_h);
		if (sf->supports_10bit) {
			if (sf->ten_bit) {
				if (pix->pixelformat ==
				    V4L2_PIX_FMT_HISTB_TILED_10) {
					pix->width = req_w;
					pix->height = req_h;
				} else {
					pix->pixelformat = V4L2_PIX_FMT_P010;
					pix->width = max(pix->width, req_w);
					pix->height = max(pix->height, req_h);
				}
			} else {
				if (gk_vdec_sf_is_10bit_pixfmt(pix->pixelformat))
					pix->pixelformat = V4L2_PIX_FMT_NV12;
				pix->width = max(pix->width, req_w);
				pix->height = max(pix->height, req_h);
			}
		} else {
			pix->width = max(pix->width, req_w);
			pix->height = max(pix->height, req_h);
		}
	}
	gk_vdec_fill_cap_fmt(pix, &ctx->src_fmt);
	if (sf && sf->seq_valid)
		pix->field = ctx->dst_fmt.field;
}

void gk_vdec_sf_try_cap_fmt(struct gk_vdec_ctx *ctx,
			    const struct gk_vdec_sf *sf,
			    struct v4l2_pix_format *pix)
{
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	gk_vdec_sf_clamp_cap_fmt_locked(ctx, sf, pix);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

void gk_vdec_sf_s_cap_fmt(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			  struct mutex *codec_lock,
			  struct v4l2_pix_format *pix,
			  gk_vdec_sf_clear_cb on_clear_seq, void *priv)
{
	unsigned long flags;

	if (!sf) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		gk_vdec_fill_cap_fmt(pix, &ctx->src_fmt);
		ctx->dst_fmt = *pix;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		return;
	}
	mutex_lock(codec_lock);
	spin_lock_irqsave(&ctx->state_lock, flags);
	gk_vdec_sf_clamp_cap_fmt_locked(ctx, sf, pix);
	ctx->dst_fmt = *pix;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) &&
	    !gk_vdec_sf_cap_fits_locked(sf, pix)) {
		sf->seq_valid = false;
		sf->coded_width = 0;
		sf->coded_height = 0;
		sf->display_width = 0;
		sf->display_height = 0;
		sf->ten_bit = false;
		sf->format_reported = false;
		if (on_clear_seq)
			on_clear_seq(ctx, priv);
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	mutex_unlock(codec_lock);
}

bool gk_vdec_sf_get_display_size(struct gk_vdec_ctx *ctx,
				 const struct gk_vdec_sf *sf,
				 u32 *w, u32 *h)
{
	unsigned long flags;
	bool valid = false;

	if (!sf)
		return false;
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (sf->seq_valid && sf->display_width && sf->display_height) {
		*w = sf->display_width;
		*h = sf->display_height;
		valid = true;
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	return valid;
}

int gk_vdec_sf_start_cap(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	guard(spinlock_irqsave)(&ctx->state_lock);
	return gk_vdec_sf_latch_cap_locked(ctx, sf, cap) ? 0 : -EINVAL;
}

/*
 * OUTPUT seek and START keep the CAPTURE done list. Several old boundaries
 * can be queued ahead of the current one, always in completion order.
 */
static void gk_vdec_sf_retire_last(struct gk_vdec_ctx *ctx)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(m2m);

	if (v4l2_m2m_has_stopped(m2m) && !ctx->drc_last_pending && !cap->last_buffer_dequeued)
		ctx->stale_last++;
	vb2_clear_last_buffer_dequeued(cap);
}

static void gk_vdec_sf_cancel_stop(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	sf->stop = GK_STOP_NONE;
	ctx->drc_last_pending = false;
	m2m->last_src_buf = NULL;
	v4l2_m2m_clear_state(m2m);
}

void gk_vdec_sf_stop_cap(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf)
{
	struct vb2_queue *src_vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	gk_vdec_sf_cancel_stop(ctx, sf);
	sf->cap_width = 0;
	sf->cap_height = 0;
	sf->cap_pixfmt = 0;
	ctx->cap_sizeimage = 0;
	sf->capture_configured = false;
	ctx->stale_last = 0;
	if (!vb2_is_streaming(src_vq))
		sf->format_reported = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

void gk_vdec_sf_stop_out(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (vb2_is_streaming(cap_vq)) {
		gk_vdec_sf_retire_last(ctx);
		if (!gk_vdec_sf_resume_cap_locked(ctx, sf))
			sf->format_reported = false;
	} else {
		sf->format_reported = false;
	}
	gk_vdec_sf_cancel_stop(ctx, sf);
	sf->reorder = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

/* STOP snapshots the OUTPUT tail. An in-band EOS ends at the current buffer. */
static void gk_vdec_sf_start_drain(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
				   struct vb2_v4l2_buffer *last)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	guard(spinlock_irqsave)(&ctx->state_lock);
	m2m->last_src_buf = last;
	m2m->is_draining = true;
	sf->stop = last ? GK_STOP_QUEUED : GK_STOP_DRAINING;
}

void gk_vdec_sf_start_eos(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf)
{
	gk_vdec_sf_start_drain(ctx, sf, NULL);
}

/*
 * The codec mutex serializes command boundaries with source consumption.
 * Take state_lock inside it for job_ready, then schedule after unlocking.
 */
int gk_vdec_sf_decoder_cmd(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			    struct mutex *lock, u32 cmd)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(m2m);
	unsigned long flags;
	int ret = 0;

	if (cmd == V4L2_DEC_CMD_STOP &&
	    (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) || !vb2_is_streaming(cap)))
		return 0;
	if (!sf)
		return cmd == V4L2_DEC_CMD_STOP ? 0 : -EINVAL;

	mutex_lock(lock);
	if (cmd == V4L2_DEC_CMD_STOP) {
		if (sf->stop != GK_STOP_NONE) {
			ret = -EBUSY;
			goto unlock;
		}
		if (v4l2_m2m_has_stopped(m2m))
			goto unlock;

		gk_vdec_sf_start_drain(ctx, sf, v4l2_m2m_last_src_buf(m2m));
	} else if (cmd == V4L2_DEC_CMD_START) {
		if (sf->stop != GK_STOP_NONE && !v4l2_m2m_has_stopped(m2m)) {
			ret = -EBUSY;
			goto unlock;
		}

		spin_lock_irqsave(&ctx->state_lock, flags);
		if (v4l2_m2m_has_stopped(m2m)) {
			if (!gk_vdec_sf_resume_cap_locked(ctx, sf)) {
				spin_unlock_irqrestore(&ctx->state_lock, flags);
				ret = -EBUSY;
				goto unlock;
			}
			/* Instant resume skips an empty DRC LAST still awaiting QBUF. */
			gk_vdec_sf_retire_last(ctx);
			ctx->drc_last_pending = false;
			v4l2_m2m_clear_state(m2m);
			m2m->is_draining = sf->stop != GK_STOP_NONE;
		}
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	} else {
		ret = -EINVAL;
		goto unlock;
	}
	mutex_unlock(lock);
	v4l2_m2m_try_schedule(m2m);
	return 0;

unlock:
	mutex_unlock(lock);
	return ret;
}

void gk_vdec_sf_finish_src(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			    struct vb2_v4l2_buffer *src, int ret)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (sf->stop == GK_STOP_QUEUED && src == m2m->last_src_buf)
		gk_vdec_sf_start_eos(ctx, sf);

	src = v4l2_m2m_src_buf_remove(m2m);
	src->sequence = ctx->src_seq++;
	v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

bool gk_vdec_sf_end_drain(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			   struct vb2_v4l2_buffer *last)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	unsigned long flags;
	bool eos;

	spin_lock_irqsave(&ctx->state_lock, flags);
	sf->reorder = false;
	/* A DRC LAST belongs to the old format. Finish STOP only after START. */
	eos = sf->stop == GK_STOP_DRAINING && !v4l2_m2m_has_stopped(m2m);
	if (eos) {
		sf->stop = GK_STOP_NONE;
		m2m->last_src_buf = NULL;
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	if (eos && !last) {
		v4l2_m2m_mark_stopped(m2m);
		gk_vdec_complete_empty_last(ctx);
	}
	return eos;
}

void gk_vdec_sf_finish_dst(struct gk_vdec_ctx *ctx,
			   struct vb2_v4l2_buffer *dst,
			   bool error, bool emit_eos)
{
	if (emit_eos && !(dst->flags & V4L2_BUF_FLAG_LAST)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
	}
	v4l2_m2m_buf_done(dst, error ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	if (emit_eos)
		v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
}

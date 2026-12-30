/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared V4L2 stateful M2M format, Dynamic Resolution Change (DRC),
 * capture latching, and EOS publication helpers for GK6323V100C VDEC.
 */
#ifndef GK_VDEC_STATEFUL_H
#define GK_VDEC_STATEFUL_H

#include "gk-vdec.h"

enum gk_vdec_stop_state {
	GK_STOP_NONE,
	GK_STOP_QUEUED,
	GK_STOP_DRAINING,
};

struct gk_vdec_sf {
	/* The client STOP boundary survives an intervening format change. */
	enum gk_vdec_stop_state stop;
	/* A bitstream discontinuity must retire the old prediction state. */
	bool reorder;

	/* Sequence geometry (readers synchronize via ctx->state_lock) */
	bool seq_valid;
	u32 coded_width;
	u32 coded_height;
	u32 display_width;
	u32 display_height;
	bool ten_bit;

	/*
	 * Negotiation & capture authorization state:
	 *  - format_reported: current sequence geometry has been reported via
	 *    V4L2_EVENT_SOURCE_CHANGE (or matched preconfigured CAPTURE on
	 *    initial stream start). A seek must report it again if the
	 *    running CAPTURE queue cannot accommodate the new format.
	 *  - capture_configured: CAPTURE is streaming and authorized to accept
	 *    frames for the active sequence. Cleared on STREAMOFF(CAPTURE) and
	 *    whenever V4L2_EVENT_SOURCE_CHANGE is queued; re-enabled on
	 *    STREAMON(CAPTURE), START or a seek with compatible buffers.
	 */
	bool format_reported;
	bool capture_configured;
	u32 cap_width;
	u32 cap_height;
	u32 cap_pixfmt;

	/* Codec policy (immutable after init) */
	u32 align_grid;
	bool cap_uses_display;
	bool supports_10bit;
};

struct gk_vdec_sf_geom {
	u32 coded_width;
	u32 coded_height;
	u32 display_width;
	u32 display_height;
	u32 src_width;
	u32 src_height;
	bool ten_bit;
	enum v4l2_field field;
};

struct gk_vdec_sf_geom_res {
	bool coded_changed;
	bool display_changed;
	bool depth_changed;
	bool reconf;
};

typedef void (*gk_vdec_sf_geom_cb)(struct gk_vdec_ctx *ctx, void *priv,
				   const struct gk_vdec_sf_geom_res *res);
typedef void (*gk_vdec_sf_clear_cb)(struct gk_vdec_ctx *ctx, void *priv);

static inline bool gk_vdec_sf_is_10bit_pixfmt(u32 pixfmt)
{
	return pixfmt == V4L2_PIX_FMT_P010 ||
	       pixfmt == V4L2_PIX_FMT_HISTB_TILED_10;
}

void gk_vdec_sf_init(struct gk_vdec_sf *sf, u32 align_grid,
		     bool cap_uses_display, bool supports_10bit);

bool gk_vdec_sf_job_ready_locked(struct gk_vdec_ctx *ctx, const struct gk_vdec_sf *sf,
				 bool staged, bool has_frame);
bool gk_vdec_sf_capture_ready(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_sf *sf);

bool gk_vdec_sf_geom_changed(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_sf *sf,
			     u32 coded_w, u32 coded_h,
			     u32 disp_w, u32 disp_h, bool ten_bit,
			     bool *coded_changed, bool *disp_changed,
			     bool *depth_changed);
bool gk_vdec_sf_needs_reconf(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_sf *sf,
			     u32 coded_w, u32 coded_h,
			     u32 disp_w, u32 disp_h, bool ten_bit);

bool gk_vdec_sf_apply_geometry(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_sf *sf,
			       const struct gk_vdec_sf_geom *geom,
			       gk_vdec_sf_geom_cb on_change, void *priv,
			       struct vb2_v4l2_buffer *last);

void gk_vdec_sf_try_cap_fmt(struct gk_vdec_ctx *ctx,
			    const struct gk_vdec_sf *sf,
			    struct v4l2_pix_format *pix);
void gk_vdec_sf_s_cap_fmt(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			  struct mutex *codec_lock,
			  struct v4l2_pix_format *pix,
			  gk_vdec_sf_clear_cb on_clear_seq, void *priv);
bool gk_vdec_sf_get_display_size(struct gk_vdec_ctx *ctx,
				 const struct gk_vdec_sf *sf,
				 u32 *w, u32 *h);

int gk_vdec_sf_start_cap(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf);
void gk_vdec_sf_stop_cap(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf);
void gk_vdec_sf_stop_out(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf);

static inline bool gk_vdec_sf_draining(const struct gk_vdec_sf *sf)
{
	return sf->reorder || sf->stop == GK_STOP_DRAINING;
}

int gk_vdec_sf_decoder_cmd(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			    struct mutex *lock, u32 cmd);
void gk_vdec_sf_start_eos(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf);
void gk_vdec_sf_finish_src(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			    struct vb2_v4l2_buffer *src, int ret);
bool gk_vdec_sf_end_drain(struct gk_vdec_ctx *ctx, struct gk_vdec_sf *sf,
			   struct vb2_v4l2_buffer *last);

void gk_vdec_sf_try_last(struct gk_vdec_ctx *ctx);

void gk_vdec_sf_finish_dst(struct gk_vdec_ctx *ctx,
			   struct vb2_v4l2_buffer *dst,
			   bool error, bool emit_eos);

#endif /* GK_VDEC_STATEFUL_H */

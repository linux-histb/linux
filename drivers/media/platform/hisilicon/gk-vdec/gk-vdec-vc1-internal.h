/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Goke GK6323V100C VC-1 / WMV3 stateful decoder internal definitions.
 */

#ifndef GK_VDEC_VC1_INTERNAL_H
#define GK_VDEC_VC1_INTERNAL_H

#include <linux/mutex.h>

#include "gk-vdec-stateful.h"
#include "../histb-vdec-vc1.h"

#define GK_VC1_SLOTS			6U
#define GK_VC1_MAX_BYTES		(SZ_8M - GK_VDEC_STREAM_GUARD)
#define GK_VC1_BPD_PLANE_STRIDE		2048U
#define GK_VC1_BPD_SIZE			(HISTB_VC1_BPD_PLANES * GK_VC1_BPD_PLANE_STRIDE)
#define GK_VC1_DISPLAY_QUEUE		4U
#define GK_VC1_BPD_MODE_ROWSKIP		4U

struct gk_vc1_slot {
	struct gk_vdec_frame_buf fb;
	struct histb_vc1_intensity_map intensity;
	struct histb_vc1_entry_point range_entry;
	u64 ts;
	struct v4l2_timecode timecode;
	u32 ts_flags;
	enum v4l2_field field;
	u16 coded_width;
	u16 coded_height;
	u16 display_width;
	u16 display_height;
	u8 fcm;
	u8 halfpel;
	u8 range_reduction;
	u8 res_pic;
	u8 ref_dist;
	u8 ptype;
};

struct gk_vc1_view_storage {
	struct histb_vc1_parse_view view;
	u8 *shadow;
	u32 *u2r;
};

struct gk_vdec_vc1 {
	struct mutex lock;
	struct histb_vc1_sequence sequence;
	struct histb_vc1_entry_point entry;
	struct histb_vc1_sequence pending_seq;
	struct histb_vc1_entry_point pending_entry;
	struct histb_vc1_smp_sequence smp;
	struct histb_vc1_field_transaction field_txn;
	struct histb_vc1_display_state disp_state;
	struct histb_vc1_intensity_map pending_earlier_intensity;
	struct gk_vdec_dma_buf bpd;
	struct gk_vdec_dma_buf intensity;
	struct gk_vdec_dma_buf stage;
	struct gk_vdec_sf sf;
	struct gk_vc1_slot slot[GK_VC1_SLOTS];
	s8 ref[2];		/* [0] = earlier anchor, [1] = latest anchor */
	s8 pending_disp;	/* held anchor waiting for display reorder */
	s8 field_slot;		/* held slot across split interlaced field pair */
	s8 out_queue[GK_VC1_DISPLAY_QUEUE];
	u8 out_head;
	u8 out_count;
	u8 smp_rounding;
	u8 smp_res_pic;
	u8 pending_halfpel;
	bool annex_l;
	bool sequence_valid;
	bool entry_valid;
	bool smp_valid;
	bool need_intra;
	bool au_paused;
	bool has_pending_entry;
};

static inline void gk_vc1_reset_field(struct gk_vdec_vc1 *vc)
{
	histb_vc1_field_transaction_reset(&vc->field_txn);
	vc->field_slot = -1;
}

/* Surface/DMA/V4L2 lifecycle helpers (gk-vdec-vc1-v4l2.c). */
int gk_vc1_result_to_errno(int result);
void gk_vc1_free_slot(struct gk_vdec_ctx *ctx, struct gk_vc1_slot *s);
void gk_vc1_free_slots(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc);
bool gk_vc1_slot_busy(const struct gk_vdec_vc1 *vc, s8 idx);
int gk_vc1_alloc_slot(const struct gk_vdec_vc1 *vc);
void gk_vc1_queue_display(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			  s8 slot_idx);
int gk_vc1_ensure_slot(struct gk_vdec_ctx *ctx, struct gk_vc1_slot *s,
		       u32 coded_w, u32 coded_h, u32 disp_w, u32 disp_h);
int gk_vc1_ensure_stage(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			size_t required);
bool gk_vc1_dims_valid(u32 w, u32 h);
void gk_vc1_set_geometry(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			 u32 coded_w, u32 coded_h, u32 disp_w, u32 disp_h,
			 struct vb2_v4l2_buffer *last);
int gk_vc1_stage_bpd(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
		     const struct histb_vc1_parse_view *view,
		     u32 start_u_bit, struct histb_vc1_bpd_regs *regs,
		     u32 *available_bits);
int gk_vc1_stage_slices(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			u32 au_bytes, struct histb_vc1_slice_part *parts,
			u32 count);
int gk_vc1_check_report(struct gk_vdec_ctx *ctx,
			const struct gk_vdec_hw_result *res);
void gk_vc1_set_smp_headers(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			    const struct histb_vc1_smp_sequence *smp);
int gk_vc1_copy_source(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		       u32 *size);

/* Parser/BPD/DPB callbacks (gk-vdec-vc1.c). */
void gk_vc1_reset_state(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc);
void gk_vc1_on_geom_change(struct gk_vdec_ctx *ctx, void *priv,
			   const struct gk_vdec_sf_geom_res *res);
int gk_vc1_open_view(const u8 *raw, u32 raw_size,
		     struct gk_vc1_view_storage *storage);
void gk_vc1_close_view(struct gk_vc1_view_storage *storage);

#endif /* GK_VDEC_VC1_INTERNAL_H */

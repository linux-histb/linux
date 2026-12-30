/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Goke GK6323V100C AVS2 stateful decoder internal definitions.
 */

#ifndef GK_VDEC_AVS2_INTERNAL_H
#define GK_VDEC_AVS2_INTERNAL_H

#include "gk-vdec-stateful.h"

#define GK_AVS2_SLOTS			16U
#define GK_AVS2_REFS			7U
#define GK_AVS2_RCS			32U
#define GK_AVS2_SLICES			256U
#define GK_AVS2_SLICE_MSG_SIZE		256U
#define GK_AVS2_SLICE_WORDS		64U

enum gk_avs2_pic_type {
	GK_AVS2_I  = 0,
	GK_AVS2_P  = 1,
	GK_AVS2_B  = 2,
	GK_AVS2_F  = 3,
	GK_AVS2_S  = 4,
	GK_AVS2_G  = 5,
	GK_AVS2_GB = 6,
};

enum gk_avs2_tool {
	GK_AVS2_SCENE = 0,
	GK_AVS2_MH_SKIP = 1,
	GK_AVS2_DH_PRED = 2,
	GK_AVS2_W_SKIP = 3,
	GK_AVS2_AMP = 4,
	GK_AVS2_NSQT = 5,
	GK_AVS2_NSIP = 6,
	GK_AVS2_SECONDARY = 7,
	GK_AVS2_SAO = 8,
	GK_AVS2_ALF = 9,
	GK_AVS2_PMVR = 10,
};

struct gk_avs2_rcs {
	bool referred;
	u8 count;
	u8 delta[GK_AVS2_REFS];
	u8 remove_count;
	u8 remove[GK_AVS2_REFS];
};

struct gk_avs2_sequence {
	u8 profile;
	u8 level;
	bool progressive;
	bool field_coded;
	u16 display_width;
	u16 display_height;
	u16 width;
	u16 height;
	u8 chroma_format;
	u8 sample_depth;
	u8 bit_depth;
	u8 aspect_ratio;
	u8 frame_rate_code;
	bool low_delay;
	bool temporal_id_enable;
	u8 lcu_log2;
	bool weight_quant;
	bool load_wq;
	u8 wq4[16];
	u8 wq8[64];
	u32 tools;
	u8 rcs_count;
	struct gk_avs2_rcs rcs[GK_AVS2_RCS];
	u8 reorder_delay;
	bool cross_slice_filter;
	u8 max_dpb;
};

struct gk_avs2_picture {
	bool intra;
	enum gk_avs2_pic_type type;
	bool scene_reference;
	u8 doi;
	u8 temporal_id;
	u8 output_delay;
	struct gk_avs2_rcs rcs;
	bool progressive;
	u8 structure;
	bool top_first;
	bool repeat_first;
	bool top_field;
	bool fixed_qp;
	u8 qp;
	bool skip;
	bool random_access;
	bool loop_disable;
	bool loop_parameters;
	s8 alpha;
	s8 beta;
	bool chroma_disable;
	s8 chroma_cb;
	s8 chroma_cr;
	bool weight_quant;
	u8 wq_shift;
	u8 wq4[16];
	u8 wq8[64];
	bool alf_enable[3];
	s16 alf_luma[16][9];
	s16 alf_chroma[2][9];
};

struct gk_avs2_slice {
	u32 offset;
	u32 size;
	u32 first_lcu;
	u16 x;
	u16 y;
};

struct gk_avs2_au {
	struct gk_avs2_sequence sequence;
	struct gk_avs2_picture picture;
	bool sequence_present;
	bool picture_present;
	bool sequence_end;
	bool video_edit;
	bool end_after_pic;
	bool reset_before;
	u32 size;
	u32 slice_count;
	struct gk_avs2_slice slice[GK_AVS2_SLICES];
};

struct gk_avs2_frame {
	s32 doi;
	s32 poi;
	s32 output_at;
	enum gk_avs2_pic_type type;
	bool top_field;
	u8 structure;
	bool progressive;
	bool top_first;
	bool reference;
	bool scene;
	bool output;
	u64 timestamp;
	u8 ref_top_field[GK_AVS2_REFS];
	u16 distance[GK_AVS2_REFS];
	u16 reciprocal[GK_AVS2_REFS];
};

struct gk_avs2_job {
	const struct gk_avs2_au *au;
	u8 slot;
	u8 ref_count;
	u8 ref[GK_AVS2_REFS];
	u8 ref_flags[GK_AVS2_REFS];
	u8 col_top_field[GK_AVS2_REFS];
	u16 distance[GK_AVS2_REFS];
	u16 col_distance[GK_AVS2_REFS];
	u16 reciprocal[GK_AVS2_REFS];
	u16 col_reciprocal[GK_AVS2_REFS];
	u16 references;
	u16 remove;
	struct gk_avs2_frame frame;
};

struct gk_avs2_output {
	u8 slot;
	u64 timestamp;
	s32 poi;
	enum gk_avs2_pic_type type;
	bool top_field;
	u8 structure;
	bool progressive;
	bool top_first;
};

struct gk_avs2_dpb {
	struct gk_avs2_sequence sequence;
	bool sequence_valid;
	bool reset_required;
	bool pending;
	enum v4l2_field first_field;
	u32 field_seq;
	s32 doi_epoch;
	s32 last_doi;
	s32 current_doi;
	struct gk_avs2_frame frame[GK_AVS2_SLOTS];
};

struct gk_vdec_avs2 {
	struct mutex lock; /* serializes AVS2 DPB and V4L2 stateful transitions */
	struct gk_avs2_dpb dpb;
	struct gk_avs2_sequence pending_sequence;
	struct gk_avs2_au au;
	struct gk_avs2_job job;
	struct gk_avs2_output output;
	struct gk_vdec_frame_buf surface[GK_AVS2_SLOTS];
	struct gk_vdec_sf sf;
	bool has_pending_seq;
	bool au_valid;
	bool output_valid;
	bool source_change;
};

struct gk_avs2_bits {
	const u8 *data;
	u32 size;
	u32 byte;
	u8 bit;
	bool epb;
	int error;
};


static inline bool gk_avs2_tool(const struct gk_avs2_sequence *s,
				unsigned int tool)
{
	return !!(s->tools & BIT(tool));
}

void gk_avs2_dpb_init(struct gk_avs2_dpb *dpb);
void gk_avs2_dpb_clear(struct gk_avs2_dpb *dpb);
u16 gk_avs2_busy_slots(const struct gk_avs2_dpb *dpb);
bool gk_avs2_has_pending_output(const struct gk_avs2_dpb *dpb);
int gk_avs2_parse_au(struct gk_avs2_dpb *dpb, const u8 *data, u32 size,
		     struct gk_avs2_au *au);
int gk_avs2_prepare_job(struct gk_avs2_dpb *dpb, const struct gk_avs2_au *au,
			u8 slot, u64 timestamp, struct gk_avs2_job *job);
void gk_avs2_complete_job(struct gk_avs2_dpb *dpb,
			  const struct gk_avs2_job *job, bool success);
int gk_avs2_next_output(struct gk_avs2_dpb *dpb, bool drain,
			struct gk_avs2_output *output);

#endif /* GK_VDEC_AVS2_INTERNAL_H */

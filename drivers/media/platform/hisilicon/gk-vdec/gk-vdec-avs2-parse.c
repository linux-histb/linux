// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C AVS2 Annex-B bitstream parser and DPB state machine.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/string.h>

#include "gk-vdec-avs2-internal.h"

static const u8 gk_avs2_wq_m8x8_idx_model0[] = {
	0, 0, 0, 4, 4, 4, 5, 5, 0, 0, 3, 3, 3, 3, 5, 5,
	0, 3, 2, 2, 1, 1, 5, 5, 4, 3, 2, 2, 1, 5, 5, 5,
	4, 3, 1, 1, 5, 5, 5, 5, 4, 3, 1, 5, 5, 5, 5, 5,
	5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m4x4_idx_model0[] = {
	0, 4, 3, 5, 4, 2, 1, 5, 3, 1, 1, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m8x8_idx_model1[] = {
	0, 0, 0, 4, 4, 4, 5, 5, 0, 0, 4, 4, 4, 4, 5, 5,
	0, 3, 2, 2, 2, 1, 5, 5, 3, 3, 2, 2, 1, 5, 5, 5,
	3, 3, 2, 1, 5, 5, 5, 5, 3, 3, 1, 5, 5, 5, 5, 5,
	5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m4x4_idx_model1[] = {
	0, 4, 4, 5, 3, 2, 2, 5, 3, 2, 1, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m8x8_idx_model2[] = {
	0, 0, 0, 4, 4, 3, 5, 5, 0, 0, 4, 4, 3, 2, 5, 5,
	0, 4, 4, 3, 2, 1, 5, 5, 4, 4, 3, 2, 1, 5, 5, 5,
	4, 3, 2, 1, 5, 5, 5, 5, 3, 2, 1, 5, 5, 5, 5, 5,
	5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m4x4_idx_model2[] = {
	0, 4, 3, 5, 4, 3, 2, 5, 3, 2, 1, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wqm_4x4_default[] = {
	64, 64, 64, 68, 64, 64, 68, 72, 64, 68, 76, 80, 72, 76, 84, 96,
};

static const u8 gk_avs2_wqm_8x8_default[] = {
	64, 64, 64, 64, 68, 68, 72, 76, 64, 64, 64, 68, 72, 76, 84, 92,
	64, 64, 68, 72, 76, 80, 88, 100, 64, 68, 72, 80, 84, 92, 100, 112,
	68, 72, 80, 84, 92, 104, 112, 128, 76, 80, 84, 92, 104, 116, 132, 152,
	96, 100, 104, 116, 124, 140, 164, 188, 104, 108, 116, 128, 152, 172, 192, 216,
};

static const u8 gk_avs2_wq_param_default[] = {
	64, 49, 53, 58, 58, 64,
};

static const u8 gk_avs2_wq_param_base1[] = {
	67, 71, 71, 80, 80, 106,
};

static const u8 gk_avs2_alf_region_table[] = {
	0, 1, 4, 5, 15, 2, 3, 6, 14, 11, 10, 7, 13, 12, 9, 8,
};


/* ---------- AVS2 Annex-B Bitstream Parser ---------- */

static u32 gk_avs2_get_bits(struct gk_avs2_bits *b, unsigned int n)
{
	u32 value = 0;

	while (n--) {
		unsigned int bits;

		if (b->byte >= b->size) {
			b->error = -EINVAL;
			return 0;
		}
		bits = b->epb && b->byte >= 2 && !b->data[b->byte - 1] &&
		       !b->data[b->byte - 2] && b->data[b->byte] == 2 ? 6 : 8;
		value = (value << 1) | ((b->data[b->byte] >> (7 - b->bit)) & 1);
		if (++b->bit == bits) {
			b->byte++;
			b->bit = 0;
		}
	}
	return value;
}

static u32 gk_avs2_ue(struct gk_avs2_bits *b)
{
	unsigned int zeros = 0;

	while (!b->error && !gk_avs2_get_bits(b, 1)) {
		if (++zeros > 30) {
			b->error = -EINVAL;
			return 0;
		}
	}
	return ((1U << zeros) - 1U) + gk_avs2_get_bits(b, zeros);
}

static s32 gk_avs2_se(struct gk_avs2_bits *b)
{
	u32 value = gk_avs2_ue(b);

	return (value & 1U) ? (s32)((value + 1U) >> 1) : -(s32)(value >> 1);
}

static int gk_avs2_parse_rcs(struct gk_avs2_bits *b, struct gk_avs2_rcs *r)
{
	unsigned int i;

	r->referred = gk_avs2_get_bits(b, 1);
	r->count = gk_avs2_get_bits(b, 3);
	for (i = 0; i < r->count; i++)
		r->delta[i] = gk_avs2_get_bits(b, 6);
	r->remove_count = gk_avs2_get_bits(b, 3);
	for (i = 0; i < r->remove_count; i++)
		r->remove[i] = gk_avs2_get_bits(b, 6);
	gk_avs2_get_bits(b, 1);
	return b->error;
}

static int gk_avs2_parse_matrix(struct gk_avs2_bits *b, u8 *matrix,
				unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		u32 value = gk_avs2_ue(b);

		if (!value || value > 255)
			return -EINVAL;
		matrix[i] = value;
	}
	return b->error;
}

static int gk_avs2_parse_sequence(struct gk_avs2_bits *b,
				  struct gk_avs2_sequence *s)
{
	u32 value, pixels, limit;
	unsigned int i;
	int ret;

	memset(s, 0, sizeof(*s));
	s->profile = gk_avs2_get_bits(b, 8);
	if (s->profile != 0x12 && s->profile != 0x20 && s->profile != 0x22)
		return -EOPNOTSUPP;
	s->level = gk_avs2_get_bits(b, 8);
	if (!s->level)
		return -EINVAL;
	s->progressive = gk_avs2_get_bits(b, 1);
	s->field_coded = gk_avs2_get_bits(b, 1);
	if (s->progressive && s->field_coded)
		return -EINVAL;
	s->display_width = gk_avs2_get_bits(b, 14);
	s->display_height = gk_avs2_get_bits(b, 14);
	if (!s->display_width || !s->display_height ||
	    s->display_width > GK_VDEC_MAX_WIDTH ||
	    s->display_height > GK_VDEC_MAX_HEIGHT)
		return -EOPNOTSUPP;
	s->width = ALIGN(s->display_width, 8);
	s->height = ALIGN(s->display_height, 8);
	if (s->width < GK_VDEC_MIN_WIDTH || s->height < GK_VDEC_MIN_HEIGHT ||
	    s->width > GK_VDEC_MAX_WIDTH || s->height > GK_VDEC_MAX_HEIGHT)
		return -EOPNOTSUPP;
	s->chroma_format = gk_avs2_get_bits(b, 2);
	s->sample_depth = 6 + 2 * gk_avs2_get_bits(b, 3);
	s->bit_depth = s->profile == 0x22 ? 6 + 2 * gk_avs2_get_bits(b, 3) : 8;
	if (s->chroma_format != 1 ||
	    (s->sample_depth != 8 && s->sample_depth != 10) ||
	    (s->bit_depth != 8 && s->bit_depth != 10) ||
	    s->sample_depth > s->bit_depth)
		return -EOPNOTSUPP;
	s->aspect_ratio = gk_avs2_get_bits(b, 4);
	s->frame_rate_code = gk_avs2_get_bits(b, 4);
	gk_avs2_get_bits(b, 18); /* bit_rate_lower */
	gk_avs2_get_bits(b, 1);
	gk_avs2_get_bits(b, 12); /* bit_rate_upper */
	s->low_delay = gk_avs2_get_bits(b, 1);
	gk_avs2_get_bits(b, 1);
	s->temporal_id_enable = gk_avs2_get_bits(b, 1);
	gk_avs2_get_bits(b, 18); /* bbv_buffer_size */
	s->lcu_log2 = gk_avs2_get_bits(b, 3);
	if (s->lcu_log2 < 4 || s->lcu_log2 > 6)
		return -EOPNOTSUPP;
	s->weight_quant = gk_avs2_get_bits(b, 1);
	if (s->weight_quant) {
		s->load_wq = gk_avs2_get_bits(b, 1);
		if (s->load_wq) {
			ret = gk_avs2_parse_matrix(b, s->wq4, 16);
			if (ret)
				return ret;
			ret = gk_avs2_parse_matrix(b, s->wq8, 64);
			if (ret)
				return ret;
		}
	}
	for (i = GK_AVS2_SCENE; i <= GK_AVS2_W_SKIP; i++)
		s->tools |= gk_avs2_get_bits(b, 1) << i;
	for (i = GK_AVS2_AMP; i <= GK_AVS2_PMVR; i++)
		s->tools |= gk_avs2_get_bits(b, 1) << i;
	gk_avs2_get_bits(b, 1);
	value = gk_avs2_get_bits(b, 6);
	if (value > GK_AVS2_RCS)
		return -EINVAL;
	s->rcs_count = value;
	for (i = 0; i < s->rcs_count; i++) {
		ret = gk_avs2_parse_rcs(b, &s->rcs[i]);
		if (ret)
			return ret;
	}
	if (!s->low_delay)
		s->reorder_delay = gk_avs2_get_bits(b, 5);
	s->cross_slice_filter = gk_avs2_get_bits(b, 1);
	pixels = (u32)s->width * s->height;
	if (s->level < 0x23) {
		s->max_dpb = 15;
	} else {
		limit = s->level < 0x4b ? 0xcc0000U :
			s->level < 0x5b ? 0x3600000U : 0xcc00000U;
		s->max_dpb = clamp_t(u32, min_t(u32, limit / pixels, 16) - 1,
				     pixels < 0x1fe001U ? 7 : 6,
				     pixels < 0x1fe001U ? 15 : 10);
	}
	return b->error;
}

static int gk_avs2_parse_wq(struct gk_avs2_bits *b,
			    const struct gk_avs2_sequence *s,
			    struct gk_avs2_picture *p)
{
	const u8 *m4, *m8, *base;
	u8 params[6];
	unsigned int index, model, mode, i;

	p->wq_shift = 2;
	p->weight_quant = s->weight_quant ? gk_avs2_get_bits(b, 1) : 0;
	if (!p->weight_quant) {
		memset(p->wq4, 64, sizeof(p->wq4));
		memset(p->wq8, 64, sizeof(p->wq8));
		return b->error;
	}
	index = gk_avs2_get_bits(b, 2);
	if (!index) {
		memcpy(p->wq4, s->load_wq ? s->wq4 : gk_avs2_wqm_4x4_default, 16);
		memcpy(p->wq8, s->load_wq ? s->wq8 : gk_avs2_wqm_8x8_default, 64);
		return b->error;
	}
	if (index == 2) {
		int ret = gk_avs2_parse_matrix(b, p->wq4, 16);

		return ret ? ret : gk_avs2_parse_matrix(b, p->wq8, 64);
	}
	if (index != 1)
		return -EINVAL;
	gk_avs2_get_bits(b, 1);
	mode = gk_avs2_get_bits(b, 2);
	model = gk_avs2_get_bits(b, 2);
	if (mode > 2 || model > 2)
		return -EINVAL;
	base = mode == 1 ? gk_avs2_wq_param_base1 : gk_avs2_wq_param_default;
	for (i = 0; i < 6; i++) {
		int value = base[i] + (mode ? gk_avs2_se(b) : 0);

		if (value < 1 || value > 255)
			return -EINVAL;
		params[i] = value;
	}
	m4 = model == 0 ? gk_avs2_wq_m4x4_idx_model0 :
	     model == 1 ? gk_avs2_wq_m4x4_idx_model1 :
	     gk_avs2_wq_m4x4_idx_model2;
	m8 = model == 0 ? gk_avs2_wq_m8x8_idx_model0 :
	     model == 1 ? gk_avs2_wq_m8x8_idx_model1 :
	     gk_avs2_wq_m8x8_idx_model2;
	for (i = 0; i < 16; i++)
		p->wq4[i] = params[m4[i]];
	for (i = 0; i < 64; i++)
		p->wq8[i] = params[m8[i]];
	return b->error;
}

static int gk_avs2_parse_alf_coeff(struct gk_avs2_bits *b, s16 *coeff)
{
	int sum = 0, value;
	unsigned int i;

	for (i = 0; i < 8; i++) {
		value = gk_avs2_se(b);
		if (value < -64 || value > 63)
			return -EINVAL;
		coeff[i] = value;
		sum += value;
	}
	value = gk_avs2_se(b);
	if (value < -1088 || value > 1071)
		return -EINVAL;
	coeff[8] = value + 64 - 2 * sum;
	return b->error;
}

static int gk_avs2_parse_alf(struct gk_avs2_bits *b,
			     const struct gk_avs2_sequence *s,
			     struct gk_avs2_picture *p)
{
	s16 coeff[16][9];
	u8 region[16] = { };
	unsigned int count, group, boundary = 0, i;
	int ret;

	if (!gk_avs2_tool(s, GK_AVS2_ALF))
		return 0;
	for (i = 0; i < 3; i++)
		p->alf_enable[i] = gk_avs2_get_bits(b, 1);
	if (p->alf_enable[0]) {
		count = gk_avs2_ue(b) + 1;
		if (!count || count > 16)
			return -EINVAL;
		for (group = 0; group < count; group++) {
			if (group) {
				u32 distance = count == 16 ? 1 : gk_avs2_ue(b);

				if (!distance || distance > 15 ||
				    boundary + distance > 15)
					return -EINVAL;
				boundary += distance;
			}
			for (i = boundary; i < 16; i++)
				region[i] = group;
			ret = gk_avs2_parse_alf_coeff(b, coeff[group]);
			if (ret)
				return ret;
		}
		for (i = 0; i < 16; i++)
			memcpy(p->alf_luma[i],
			       coeff[region[gk_avs2_alf_region_table[i]]],
			       sizeof(p->alf_luma[i]));
	}
	for (i = 0; i < 2; i++) {
		if (!p->alf_enable[i + 1])
			continue;
		ret = gk_avs2_parse_alf_coeff(b, p->alf_chroma[i]);
		if (ret)
			return ret;
	}
	return b->error;
}

static int gk_avs2_parse_picture(struct gk_avs2_bits *b,
				 const struct gk_avs2_sequence *s,
				 struct gk_avs2_picture *p, bool intra)
{
	unsigned int coding = 0, scene = 0, scene_output = 0, scene_pred = 0;
	u32 index;
	int value, ret;

	memset(p, 0, sizeof(*p));
	p->intra = intra;
	b->epb = true;
	gk_avs2_get_bits(b, 32); /* bbv_delay */
	if (intra) {
		if (gk_avs2_get_bits(b, 1))
			gk_avs2_get_bits(b, 24);
		if (!gk_avs2_tool(s, GK_AVS2_SCENE)) {
			scene = gk_avs2_get_bits(b, 1);
			if (scene)
				scene_output = gk_avs2_get_bits(b, 1);
		}
	} else {
		coding = gk_avs2_get_bits(b, 2);
		if (!coding)
			return -EINVAL;
		if (!gk_avs2_tool(s, GK_AVS2_SCENE) && coding == 1)
			scene_pred = gk_avs2_get_bits(b, 1);
		if (!gk_avs2_tool(s, GK_AVS2_SCENE) && coding != 2 && !scene_pred)
			p->scene_reference = gk_avs2_get_bits(b, 1);
	}
	p->doi = gk_avs2_get_bits(b, 8);
	if (s->temporal_id_enable)
		p->temporal_id = gk_avs2_get_bits(b, 3);
	if (!s->low_delay && (!intra || !scene || scene_output)) {
		index = gk_avs2_ue(b);
		if (index > 63)
			return -EINVAL;
		p->output_delay = index;
	}
	if (gk_avs2_get_bits(b, 1)) {
		index = gk_avs2_get_bits(b, 5);
		if (index >= s->rcs_count)
			return -EINVAL;
		p->rcs = s->rcs[index];
	} else {
		ret = gk_avs2_parse_rcs(b, &p->rcs);
		if (ret)
			return ret;
	}
	if (s->low_delay)
		gk_avs2_ue(b); /* bbv_check_times */
	p->progressive = gk_avs2_get_bits(b, 1);
	if (s->progressive && !p->progressive)
		return -EINVAL;
	if (s->field_coded && p->progressive)
		return -EINVAL;
	p->structure = p->progressive ? 1 : gk_avs2_get_bits(b, 1);
	p->top_first = gk_avs2_get_bits(b, 1);
	p->repeat_first = gk_avs2_get_bits(b, 1);
	p->top_field = 1;
	if (s->field_coded) {
		p->top_field = gk_avs2_get_bits(b, 1);
		gk_avs2_get_bits(b, 1);
	}
	p->fixed_qp = gk_avs2_get_bits(b, 1);
	p->qp = gk_avs2_get_bits(b, 7);
	if (p->qp > 8 * s->bit_depth - 1)
		return -EINVAL;
	if (!intra) {
		if (coding != 2 || p->structure != 1)
			p->skip = gk_avs2_get_bits(b, 1);
		p->random_access = gk_avs2_get_bits(b, 1);
	}
	p->loop_disable = gk_avs2_get_bits(b, 1);
	if (!p->loop_disable) {
		p->loop_parameters = gk_avs2_get_bits(b, 1);
		if (p->loop_parameters) {
			value = gk_avs2_se(b);
			if (value < -8 || value > 8)
				return -EINVAL;
			p->alpha = value;
			value = gk_avs2_se(b);
			if (value < -8 || value > 8)
				return -EINVAL;
			p->beta = value;
		}
	}
	p->chroma_disable = gk_avs2_get_bits(b, 1);
	if (!p->chroma_disable) {
		value = gk_avs2_se(b);
		if (value < -16 || value > 16)
			return -EINVAL;
		p->chroma_cb = value;
		value = gk_avs2_se(b);
		if (value < -16 || value > 16)
			return -EINVAL;
		p->chroma_cr = value;
	}
	ret = gk_avs2_parse_wq(b, s, p);
	if (ret)
		return ret;
	ret = gk_avs2_parse_alf(b, s, p);
	if (ret)
		return ret;
	p->type = intra ? (scene ? (scene_output ? GK_AVS2_G : GK_AVS2_GB) :
			   GK_AVS2_I) :
			  (scene_pred ? GK_AVS2_S : coding);
	if (!intra && !p->rcs.count && p->type != GK_AVS2_S)
		return -EINVAL;
	return b->error;
}

static u32 gk_avs2_find_start(const u8 *data, u32 size, u32 pos)
{
	while (pos < size && size - pos >= 4) {
		if (!data[pos] && !data[pos + 1] && data[pos + 2] == 1)
			return pos;
		pos++;
	}
	return size;
}

void gk_avs2_dpb_init(struct gk_avs2_dpb *dpb)
{
	memset(dpb, 0, sizeof(*dpb));
	dpb->last_doi = -1;
}

void gk_avs2_dpb_clear(struct gk_avs2_dpb *dpb)
{
	memset(dpb->frame, 0, sizeof(dpb->frame));
	dpb->first_field = V4L2_FIELD_NONE;
	dpb->doi_epoch = 0;
	dpb->last_doi = -1;
	dpb->current_doi = 0;
	dpb->pending = false;
	dpb->reset_required = false;
}

u16 gk_avs2_busy_slots(const struct gk_avs2_dpb *dpb)
{
	u16 mask = 0;
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		const struct gk_avs2_frame *f = &dpb->frame[i];

		if (f->reference || f->scene || f->output)
			mask |= BIT(i);
	}
	return mask;
}

bool gk_avs2_has_pending_output(const struct gk_avs2_dpb *dpb)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		if (dpb->frame[i].output)
			return true;
	}
	return false;
}

int gk_avs2_parse_au(struct gk_avs2_dpb *dpb, const u8 *data, u32 size,
			    struct gk_avs2_au *au)
{
	u32 pos, end, next, i;
	bool valid = dpb->sequence_valid;
	int ret;

	if (!data || !size || size > U32_MAX / 8 || dpb->pending)
		return -EINVAL;
	memset(au, 0, sizeof(*au));
	au->sequence = dpb->sequence;
	au->size = size;
	pos = gk_avs2_find_start(data, size, 0);
	if (pos >= size)
		return -EINVAL;
	/* Accept optional leading zero padding (e.g. 4-byte 00 00 00 01 start code) */
	for (i = 0; i < pos; i++)
		if (data[i])
			return -EINVAL;

	while (pos < size) {
		struct gk_avs2_bits b;
		u8 code = data[pos + 3];

		next = gk_avs2_find_start(data, size, pos + 4);
		end = next;
		b = (struct gk_avs2_bits) {
			.data = data + pos + 4,
			.size = end - pos - 4,
		};
		if (code == 0xb0) {
			if (au->picture_present)
				return -EINVAL;
			ret = gk_avs2_parse_sequence(&b, &au->sequence);
			if (ret)
				return ret;
			au->sequence_present = true;
			if (!dpb->sequence_valid ||
			    au->sequence.width != dpb->sequence.width ||
			    au->sequence.height != dpb->sequence.height ||
			    au->sequence.display_width != dpb->sequence.display_width ||
			    au->sequence.display_height != dpb->sequence.display_height ||
			    au->sequence.bit_depth != dpb->sequence.bit_depth ||
			    au->sequence.progressive != dpb->sequence.progressive ||
			    au->sequence.field_coded != dpb->sequence.field_coded ||
			    au->sequence.lcu_log2 != dpb->sequence.lcu_log2)
				au->reset_before = true;
			valid = true;
		} else if (code == 0xb3 || code == 0xb6) {
			if (!valid || au->picture_present)
				return -EINVAL;
			ret = gk_avs2_parse_picture(&b, &au->sequence,
						    &au->picture, code == 0xb3);
			if (ret)
				return ret;
			au->picture_present = true;
		} else if (code < 0x90) {
			struct gk_avs2_slice *sl;
			u32 x, y, lcu_w, lcu_h;

			if (!au->picture_present ||
			    au->slice_count >= GK_AVS2_SLICES)
				return -EINVAL;
			y = code;
			if (au->sequence.height > (0x90U << au->sequence.lcu_log2))
				y += gk_avs2_get_bits(&b, 3) << 7;
			x = gk_avs2_get_bits(&b, 8);
			if (au->sequence.width > (0xffU << au->sequence.lcu_log2))
				x += gk_avs2_get_bits(&b, 2) << 8;
			lcu_w = DIV_ROUND_UP(au->sequence.width,
					     1U << au->sequence.lcu_log2);
			lcu_h = DIV_ROUND_UP(au->sequence.height,
					     1U << au->sequence.lcu_log2);
			if (b.error || x >= lcu_w || y >= lcu_h || end - pos < 4)
				return -EINVAL;
			sl = &au->slice[au->slice_count];
			sl->first_lcu = y * lcu_w + x;
			if ((!au->slice_count && sl->first_lcu) ||
			    (au->slice_count &&
			     sl->first_lcu <= sl[-1].first_lcu))
				return -EINVAL;
			sl->x = x;
			sl->y = y;
			sl->offset = pos;
			sl->size = end - pos;
			au->slice_count++;
		} else if (code == 0xb1) {
			au->sequence_end = true;
			if (au->picture_present)
				au->end_after_pic = true;
			else
				au->reset_before = true;
		} else if (code == 0xb7) {
			au->video_edit = true;
			if (au->picture_present)
				au->end_after_pic = true;
			else
				au->reset_before = true;
		} else if (code != 0xb2 && code != 0xb5) {
			return -EINVAL;
		}
		pos = next;
	}
	if (au->picture_present && !au->slice_count)
		return -EINVAL;
	if (au->sequence_present &&
	    (!au->reset_before || !gk_avs2_has_pending_output(dpb))) {
		dpb->sequence = au->sequence;
		dpb->sequence_valid = true;
	}
	if (au->reset_before) {
		if (gk_avs2_has_pending_output(dpb))
			dpb->reset_required = true;
		else
			gk_avs2_dpb_clear(dpb);
	}
	return au->picture_present ? 1 : 0;
}

/* ---------- AVS2 DPB & Reordering State Machine ---------- */

static int gk_avs2_find_ref(const struct gk_avs2_dpb *dpb, s32 doi)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		const struct gk_avs2_frame *f = &dpb->frame[i];

		if (f->reference && f->doi == doi && f->type != GK_AVS2_GB)
			return i;
	}
	return -ENOENT;
}

static int gk_avs2_find_scene_ref(const struct gk_avs2_dpb *dpb)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++)
		if (dpb->frame[i].scene)
			return i;
	return -ENOENT;
}

int gk_avs2_prepare_job(struct gk_avs2_dpb *dpb,
			const struct gk_avs2_au *au,
			u8 slot, u64 timestamp,
			struct gk_avs2_job *job)
{
	const struct gk_avs2_picture *p = &au->picture;
	const struct gk_avs2_sequence *s = &au->sequence;
	struct gk_avs2_frame *f = &job->frame;
	s32 epoch = dpb->doi_epoch, doi;
	unsigned int i, regular;
	bool reuse = false;
	int ref;

	if (dpb->pending || !dpb->sequence_valid || !au->picture_present ||
	    !au->slice_count || slot >= GK_AVS2_SLOTS)
		return -EINVAL;
	if (dpb->reset_required)
		return -EPIPE;
	if (dpb->last_doi >= 0 && p->doi < dpb->last_doi) {
		if (epoch > S32_MAX - 256)
			return -EOVERFLOW;
		epoch += 256;
	}
	if (epoch > S32_MAX - p->doi - p->output_delay)
		return -EOVERFLOW;
	doi = epoch + p->doi;

	if (p->type == GK_AVS2_GB) {
		for (i = 0; i < GK_AVS2_SLOTS; i++) {
			if (dpb->frame[i].scene &&
			    dpb->frame[i].type == GK_AVS2_GB &&
			    dpb->frame[i].doi == doi) {
				slot = i;
				reuse = true;
				break;
			}
		}
	}
	if (!reuse && (gk_avs2_busy_slots(dpb) & BIT(slot)))
		return -EBUSY;

	memset(job, 0, sizeof(*job));
	job->au = au;
	job->slot = slot;
	f->doi = doi;
	f->poi = doi + p->output_delay - s->reorder_delay;
	f->output_at = doi + p->output_delay;
	f->type = p->type;
	f->top_field = p->top_field;
	f->structure = p->structure;
	f->progressive = p->progressive;
	f->top_first = p->top_first;
	f->reference = p->rcs.referred;
	f->scene = p->type == GK_AVS2_G || p->type == GK_AVS2_GB;
	f->output = p->type != GK_AVS2_GB;
	f->timestamp = timestamp;

	job->ref_count = p->intra ? 0 : p->type == GK_AVS2_S ? 1 : p->rcs.count;
	if (job->ref_count > GK_AVS2_REFS)
		return -EINVAL;
	regular = job->ref_count;
	if (!p->intra && (p->scene_reference || p->type == GK_AVS2_S)) {
		if (!regular)
			return -EINVAL;
		regular--;
		ref = gk_avs2_find_scene_ref(dpb);
		if (ref < 0)
			return ref;
		job->ref[regular] = ref;
		job->references |= BIT(ref);
	}
	for (i = 0; i < regular; i++) {
		if (!p->rcs.delta[i])
			return -EINVAL;
		ref = gk_avs2_find_ref(dpb, doi - p->rcs.delta[i]);
		if (ref < 0)
			return ref;
		job->ref[i] = ref;
		job->references |= BIT(ref);
	}
	for (i = 0; !p->intra && i < GK_AVS2_REFS; i++) {
		s32 distance = 1;

		if (i < job->ref_count) {
			const struct gk_avs2_frame *r = &dpb->frame[job->ref[i]];
			s64 cur_idx = 2LL * f->poi +
				      (s->field_coded && !f->top_field);
			s64 ref_idx = 2LL * r->poi +
				      (s->field_coded && !r->top_field);

			f->ref_top_field[i] = r->top_field;
			job->ref_flags[i] = r->top_field |
					    (r->structure << 1) |
					    (r->top_first << 3);
			distance = (ref_idx < cur_idx ? cur_idx - ref_idx :
				    ref_idx - cur_idx) % 512;
			if (!distance)
				distance = 1;
		}
		f->distance[i] = distance;
		f->reciprocal[i] = 0x4000 / distance;
		job->distance[i] = distance;
		job->reciprocal[i] = f->reciprocal[i];
		if (job->ref_count) {
			const struct gk_avs2_frame *col =
				&dpb->frame[job->ref[0]];

			job->col_top_field[i] = col->ref_top_field[i];
			job->col_distance[i] = col->distance[i];
			job->col_reciprocal[i] = col->reciprocal[i];
		}
	}
	if (p->intra)
		job->col_top_field[0] = p->top_field;
	if (p->scene_reference) {
		if (job->ref_count == 1) {
			for (i = 0; i < GK_AVS2_REFS; i++) {
				job->distance[i] = 1;
				job->col_distance[i] = 1;
				job->reciprocal[i] = 0x4000;
				job->col_reciprocal[i] = 0x4000;
			}
		} else {
			i = job->ref_count - 1;
			job->distance[i] = 1;
			job->reciprocal[i] = 0x4000;
		}
	}
	for (i = 0; i < p->rcs.remove_count; i++) {
		s32 removed_doi = doi - p->rcs.remove[i];
		unsigned int j;

		for (j = 0; j < GK_AVS2_SLOTS; j++)
			if (dpb->frame[j].doi == removed_doi)
				job->remove |= BIT(j);
	}
	dpb->pending = true;
	return 0;
}

void gk_avs2_complete_job(struct gk_avs2_dpb *dpb,
				 const struct gk_avs2_job *job, bool success)
{
	unsigned int i;

	if (!dpb->pending)
		return;
	dpb->pending = false;
	if (!success)
		return;
	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		struct gk_avs2_frame *f = &dpb->frame[i];

		if (job->remove & BIT(i))
			f->reference = false;
		if (job->frame.scene)
			f->scene = false;
	}
	dpb->frame[job->slot] = job->frame;
	dpb->last_doi = job->au->picture.doi;
	dpb->doi_epoch = job->frame.doi - dpb->last_doi;
	dpb->current_doi = job->frame.doi;
}

int gk_avs2_next_output(struct gk_avs2_dpb *dpb, bool drain,
			       struct gk_avs2_output *output)
{
	int best = -1;
	unsigned int i;

	if (dpb->pending)
		return -EBUSY;
	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		const struct gk_avs2_frame *f = &dpb->frame[i];

		if (!f->output || (!drain && f->output_at > dpb->current_doi))
			continue;
		if (best < 0 || f->poi < dpb->frame[best].poi)
			best = i;
	}
	if (best < 0)
		return 0;
	output->slot = best;
	output->timestamp = dpb->frame[best].timestamp;
	output->poi = dpb->frame[best].poi;
	output->type = dpb->frame[best].type;
	output->top_field = dpb->frame[best].top_field;
	output->structure = dpb->frame[best].structure;
	output->progressive = dpb->frame[best].progressive;
	output->top_first = dpb->frame[best].top_first;
	dpb->frame[best].output = false;
	return 1;
}

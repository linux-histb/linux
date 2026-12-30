// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C Stateful VC-1 / WMV3 decoder (Annex G & Annex L).
 *
 * Uses the reviewed histb-vdec-vc1 syntax/BPD/message engine with the
 * GK6323V100C hardware BPD window at wrapper + 0x700 (0xf8c3a700) and
 * GK6323 VDH DOWN message layout (hal_vc1_write_pub_msg / hal_vc1_write_msg /
 * hal_vc1_write_pic_msg / hal_vc1_write_slice_lst).
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec-vc1-internal.h"

void gk_vc1_reset_state(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc)
{
	unsigned long flags;

	gk_vc1_free_slots(ctx, vc);
	memset(&vc->sequence, 0, sizeof(vc->sequence));
	memset(&vc->entry, 0, sizeof(vc->entry));
	memset(&vc->smp, 0, sizeof(vc->smp));
	memset(&vc->disp_state, 0, sizeof(vc->disp_state));
	vc->smp_rounding = 0;
	vc->smp_res_pic = 0;
	vc->need_intra = true;
	vc->has_pending_entry = false;
	spin_lock_irqsave(&ctx->state_lock, flags);
	vc->sequence_valid = false;
	vc->entry_valid = false;
	vc->smp_valid = false;
	vc->au_paused = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}


void gk_vc1_on_geom_change(struct gk_vdec_ctx *ctx, void *priv,
				  const struct gk_vdec_sf_geom_res *res)
{
	struct gk_vdec_vc1 *vc = priv;

	if (res->coded_changed) {
		gk_vc1_free_slots(ctx, vc);
		memset(&vc->disp_state, 0, sizeof(vc->disp_state));
		vc->need_intra = true;
	}
}


static bool gk_vc1_end_drain(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			     struct vb2_v4l2_buffer *last)
{
	unsigned long flags;
	u16 disp_w, disp_h;

	gk_vc1_reset_field(vc);
	if (!vc->has_pending_entry)
		goto done;
	vc->sequence = vc->pending_seq;
	vc->entry = vc->pending_entry;
	vc->has_pending_entry = false;
	spin_lock_irqsave(&ctx->state_lock, flags);
	vc->sequence_valid = true;
	vc->entry_valid = true;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	disp_w = min_t(u16,
		       vc->sequence.display_width ?: vc->entry.coded_width,
		       vc->entry.coded_width);
	disp_h = min_t(u16,
		       vc->sequence.display_height ?: vc->entry.coded_height,
		       vc->entry.coded_height);
	gk_vc1_set_geometry(ctx, vc, vc->entry.coded_width,
			    vc->entry.coded_height, disp_w, disp_h, last);
done:
	return gk_vdec_sf_end_drain(ctx, &vc->sf, last);
}

int gk_vc1_open_view(const u8 *raw, u32 raw_size,
		     struct gk_vc1_view_storage *storage)
{
	int ret;

	if (!raw || !raw_size || !storage)
		return -EINVAL;
	memset(storage, 0, sizeof(*storage));
	storage->shadow = kmalloc(raw_size, GFP_KERNEL);
	storage->u2r = kcalloc((size_t)raw_size + 1,
			       sizeof(*storage->u2r), GFP_KERNEL);
	if (!storage->shadow || !storage->u2r) {
		ret = -ENOMEM;
		goto err;
	}
	ret = histb_vc1_unescape_unit(raw, raw_size, storage->shadow, raw_size,
				      storage->u2r, raw_size + 1, &storage->view);
	if (ret) {
		ret = gk_vc1_result_to_errno(ret);
		goto err;
	}
	return 0;
err:
	kfree(storage->u2r);
	kfree(storage->shadow);
	memset(storage, 0, sizeof(*storage));
	return ret;
}

void gk_vc1_close_view(struct gk_vc1_view_storage *storage)
{
	kfree(storage->u2r);
	kfree(storage->shadow);
	memset(storage, 0, sizeof(*storage));
}

static int gk_vc1_run_bpd(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			  const struct histb_vc1_bpd_regs *in_regs,
			  u32 available_bits,
			  struct histb_vc1_bpd_result *result)
{
	struct histb_vc1_bpd_regs hw_regs = *in_regs;
	u32 state = 0, out0 = 0, out1 = 0;
	int ret;

	memset(vc->bpd.cpu, 0, vc->bpd.size);
	histb_vc1_encode_v5r6_bpd_regs(&hw_regs);
	/* Factory bpd_process sets bit 21 (bpd_mmu_en) for VDH 1:1 SMMU. */
	hw_regs.cfg[0] |= BIT(21);

	ret = gk_vdec_hw_run_bpd(ctx->vdec, hw_regs.cfg, &state, &out0, &out1);
	if (ret)
		return ret;
	ret = histb_vc1_parse_bpd_result(state, out0, out1, available_bits,
					 result);
	return gk_vc1_result_to_errno(ret);
}


static int gk_vc1_parse_picture_unit(struct gk_vdec_ctx *ctx,
				     struct gk_vdec_vc1 *vc,
				     const struct histb_vc1_unit *unit,
				     const struct histb_vc1_sequence *seq,
				     const struct histb_vc1_entry_point *entry,
				     const struct histb_vc1_bpd_layout *layout,
				     struct histb_vc1_parsed_picture *picture)
{
	struct gk_vc1_view_storage storage;
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_bpd_regs bpd_regs;
	dma_addr_t payload_dma = ctx->bitstream.dma + unit->payload_offset;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	u32 available_bits;
	int ret;

	if (upper_32_bits(payload_dma))
		return -ERANGE;
	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	ret = histb_vc1_parse_progressive_b_picture_view(
		&storage.view, 0, lower_32_bits(payload_dma), seq, entry,
		layout, picture);
	if (ret == HISTB_VC1_NEEDS_BPD) {
		bpd_regs = picture->bpd_regs;
		ret = gk_vc1_stage_bpd(ctx, vc, &storage.view,
				       picture->bpd_start_u_bits, &bpd_regs,
				       &available_bits);
		if (ret)
			goto out;
		ret = gk_vc1_run_bpd(ctx, vc, &bpd_regs, available_bits,
				     &bpd_result);
		if (ret)
			goto out;
		ret = gk_vc1_result_to_errno(
			histb_vc1_resume_progressive_b_picture_view(
				&storage.view, entry, &bpd_result, picture));
	} else {
		ret = gk_vc1_result_to_errno(ret);
	}
out:
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_parse_slice_unit(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_vc1 *vc,
				   const struct histb_vc1_unit *unit,
				   const struct histb_vc1_sequence *seq,
				   const struct histb_vc1_entry_point *entry,
				   const struct histb_vc1_bpd_layout *layout,
				   struct histb_vc1_parsed_slice *slice)
{
	struct gk_vc1_view_storage storage;
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_bpd_regs bpd_regs;
	dma_addr_t payload_dma = ctx->bitstream.dma + unit->payload_offset;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	u32 available_bits;
	int ret;

	if (upper_32_bits(payload_dma))
		return -ERANGE;
	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	ret = histb_vc1_parse_progressive_b_slice_view(
		&storage.view, lower_32_bits(payload_dma), seq, entry,
		layout, slice);
	if (ret == HISTB_VC1_NEEDS_BPD) {
		bpd_regs = slice->picture.bpd_regs;
		ret = gk_vc1_stage_bpd(ctx, vc, &storage.view,
				       slice->picture.bpd_start_u_bits,
				       &bpd_regs, &available_bits);
		if (ret)
			goto out;
		ret = gk_vc1_run_bpd(ctx, vc, &bpd_regs, available_bits,
				     &bpd_result);
		if (ret)
			goto out;
		ret = gk_vc1_result_to_errno(
			histb_vc1_resume_progressive_b_slice_view(
				&storage.view, entry, &bpd_result, slice));
	} else {
		ret = gk_vc1_result_to_errno(ret);
	}
out:
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_parse_field_picture_unit(struct gk_vdec_ctx *ctx,
					   struct gk_vdec_vc1 *vc,
					   const struct histb_vc1_unit *unit,
					   const struct histb_vc1_sequence *seq,
					   const struct histb_vc1_entry_point *entry,
					   const struct histb_vc1_bpd_layout *layout,
					   bool second,
					   struct histb_vc1_field_transaction *txn)
{
	struct gk_vc1_view_storage storage;
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_bpd_regs bpd_regs;
	struct histb_vc1_parsed_picture *picture;
	dma_addr_t payload_dma = ctx->bitstream.dma + unit->payload_offset;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	u32 available_bits;
	u8 expected_state;
	int pret, ret;

	if (upper_32_bits(payload_dma))
		return -ERANGE;
	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	pret = second ?
		histb_vc1_parse_second_field_picture_view(
			&storage.view, 0, lower_32_bits(payload_dma), seq,
			entry, layout, txn) :
		histb_vc1_parse_first_field_picture_view(
			&storage.view, 0, lower_32_bits(payload_dma), seq,
			entry, layout, txn);
	if (pret == HISTB_VC1_NEEDS_BPD) {
		picture = &txn->field[second];
		bpd_regs = picture->bpd_regs;
		ret = gk_vc1_stage_bpd(ctx, vc, &storage.view,
				       picture->bpd_start_u_bits, &bpd_regs,
				       &available_bits);
		if (ret)
			goto out;
		ret = gk_vc1_run_bpd(ctx, vc, &bpd_regs, available_bits,
				     &bpd_result);
		if (ret)
			goto out;
		pret = histb_vc1_resume_field_picture_view(
			&storage.view, entry, &bpd_result, txn);
	}
	ret = gk_vc1_result_to_errno(pret);
	if (ret)
		goto out;
	expected_state = second ? HISTB_VC1_FIELD_TXN_COMPLETE :
		HISTB_VC1_FIELD_TXN_FIRST_COMPLETE;
	if (txn->state != expected_state)
		ret = -EINVAL;
out:
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_parse_field_slice_unit(struct gk_vdec_ctx *ctx,
					 const struct histb_vc1_unit *unit,
					 const struct histb_vc1_entry_point *entry,
					 const struct histb_vc1_field_transaction *txn,
					 u8 field_index,
					 struct histb_vc1_parsed_slice *slice)
{
	struct gk_vc1_view_storage storage;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	int pret, ret;

	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	pret = histb_vc1_parse_field_slice_view(&storage.view, entry, txn,
						field_index, slice);
	ret = gk_vc1_result_to_errno(pret);
	gk_vc1_close_view(&storage);
	return ret;
}



static int gk_vc1_apply_field_intensity(
		const struct histb_vc1_parsed_picture *picture,
		bool second_field, bool have_latest,
		struct histb_vc1_intensity_map *latest_map,
		struct histb_vc1_intensity_map *current_map)
{
	bool active[HISTB_VC1_INTENSITY_PARITIES] = { };
	u8 scale[HISTB_VC1_INTENSITY_PARITIES] = { 32, 32 };
	u8 shift[HISTB_VC1_INTENSITY_PARITIES] = { };
	unsigned int parity;
	int ret;

	if (!picture || !latest_map || !current_map ||
	    picture->current_parity >= HISTB_VC1_INTENSITY_PARITIES)
		return -EINVAL;
	if (picture->ptype != HISTB_VC1_PICTURE_P ||
	    picture->mv_mode != HISTB_VC1_MV_INTENSITY_COMP)
		return 0;
	switch (picture->intcomp_field) {
	case HISTB_VC1_INTENSITY_BOTH_FIELDS:
		active[0] = true;
		active[1] = true;
		scale[0] = picture->lum_scale;
		shift[0] = picture->lum_shift;
		scale[1] = picture->lum_scale2;
		shift[1] = picture->lum_shift2;
		break;
	case HISTB_VC1_INTENSITY_TOP_FIELD:
		active[0] = true;
		scale[0] = picture->lum_scale;
		shift[0] = picture->lum_shift;
		break;
	case HISTB_VC1_INTENSITY_BOTTOM_FIELD:
		active[1] = true;
		scale[1] = picture->lum_scale;
		shift[1] = picture->lum_shift;
		break;
	default:
		return -EINVAL;
	}
	for (parity = 0; parity < HISTB_VC1_INTENSITY_PARITIES; parity++) {
		struct histb_vc1_intensity_map *target;

		if (!active[parity])
			continue;
		target = !second_field ||
			(have_latest && parity == picture->current_parity) ?
			latest_map : current_map;
		ret = histb_vc1_intensity_compose_parity(
			target, parity, scale[parity], shift[parity], target);
		if (ret)
			return gk_vc1_result_to_errno(ret);
	}
	return 0;
}

static int gk_vc1_prepare_intensity(struct gk_vdec_vc1 *vc,
				    const struct histb_vc1_parsed_picture *pic)
{
	const struct gk_vc1_slot *earlier = vc->ref[0] >= 0 ?
		&vc->slot[vc->ref[0]] : NULL;
	const struct gk_vc1_slot *latest = vc->ref[1] >= 0 ?
		&vc->slot[vc->ref[1]] : NULL;
	struct histb_vc1_intensity_work *work = vc->intensity.cpu;
	const struct histb_vc1_intensity_map *transformed = NULL;
	u8 halfpel = 0;
	int ret;

	ret = histb_vc1_picture_halfpel(pic, latest ? latest->halfpel : 0,
					&halfpel);
	if (ret)
		return gk_vc1_result_to_errno(ret);

	if (pic->fcm == HISTB_VC1_FIELD_INTERLACED) {
		struct histb_vc1_intensity_map *latest_map = &work->ref[0];
		struct histb_vc1_intensity_map *current_map = &work->ref[2];
		unsigned int i;

		for (i = 0; i < HISTB_VC1_INTENSITY_REFS; i++)
			histb_vc1_intensity_init(&work->ref[i]);
		if (latest)
			*latest_map = latest->intensity;
		if (pic->is_second_field) {
			ret = gk_vc1_apply_field_intensity(
				&vc->field_txn.field[0], false, latest != NULL,
				latest_map, current_map);
			if (ret)
				return ret;
		}
		ret = gk_vc1_apply_field_intensity(
			pic, pic->is_second_field, latest != NULL,
			latest_map, current_map);
		if (ret)
			return ret;
		vc->pending_earlier_intensity = *latest_map;
		if (pic->ptype == HISTB_VC1_PICTURE_P) {
			work->ref[0] = latest ? *latest_map : *current_map;
		} else if (pic->ptype == HISTB_VC1_PICTURE_B) {
			if (!earlier || !latest)
				return -EINVAL;
			work->ref[0] = earlier->intensity;
			work->ref[1] = *latest_map;
		}
		vc->pending_halfpel = halfpel;
		return 0;
	}

	if (pic->ptype == HISTB_VC1_PICTURE_I) {
		if (latest)
			vc->pending_earlier_intensity = latest->intensity;
		else
			histb_vc1_intensity_init(&vc->pending_earlier_intensity);
	} else if (pic->ptype == HISTB_VC1_PICTURE_P) {
		if (!latest)
			return -EINVAL;
		vc->pending_earlier_intensity = latest->intensity;
		if (pic->mv_mode == HISTB_VC1_MV_INTENSITY_COMP) {
			ret = histb_vc1_intensity_compose(
				&latest->intensity, pic->lum_scale,
				pic->lum_shift, &vc->pending_earlier_intensity);
			if (ret)
				return gk_vc1_result_to_errno(ret);
		}
		transformed = &vc->pending_earlier_intensity;
	}

	ret = histb_vc1_pack_intensity_work(
		pic->ptype,
		earlier ? &earlier->intensity : NULL,
		latest ? &latest->intensity : NULL,
		transformed, work);
	if (ret)
		return gk_vc1_result_to_errno(ret);
	vc->pending_halfpel = halfpel;
	return 0;
}

static int gk_vc1_write_down(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			     const struct histb_vc1_parsed_picture *syntax,
			     struct gk_vc1_slot *cur, u32 slice_count,
			     u32 stream_base)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	const struct gk_vc1_slot *earlier = vc->ref[0] >= 0 ?
		&vc->slot[vc->ref[0]] : NULL;
	const struct gk_vc1_slot *latest = vc->ref[1] >= 0 ?
		&vc->slot[vc->ref[1]] : NULL;
	struct histb_vc1_picture picture = { };
	struct histb_vc1_pic_msg message;
	void *down = ctx->down_msg.cpu;
	__le32 *pic_words = down + GK_VDEC_DOWN_PIC_OFF;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t recon = cur->fb.recon.dma;
	dma_addr_t cur_pmv = cur->fb.pmv.dma;
	dma_addr_t fwd_dma, bwd_dma;
	u16 coded_w = vc->annex_l ? syntax->coded_width : vc->entry.coded_width;
	u16 coded_h = vc->annex_l ? syntax->coded_height : vc->entry.coded_height;
	u16 mb_w = DIV_ROUND_UP(coded_w, 16U);
	u16 mb_h = DIV_ROUND_UP(coded_h, 16U);
	u32 pitch = cur->fb.pitch;
	u32 y_bytes = cur->fb.y_bytes;
	u32 field_gap = y_bytes - pitch * ALIGN(coded_h, 2U);
	u32 total_mbs;
	unsigned int i;
	int ret;

	if (syntax->fcm == HISTB_VC1_FIELD_INTERLACED)
		mb_h = DIV_ROUND_UP(mb_h, 2U);
	total_mbs = (u32)mb_w * mb_h;

	if ((syntax->ptype == HISTB_VC1_PICTURE_P || syntax->ptype == HISTB_VC1_PICTURE_B) &&
	    latest && latest->fb.decode_error)
		cur->fb.decode_error = true;
	if (syntax->ptype == HISTB_VC1_PICTURE_B && earlier && earlier->fb.decode_error)
		cur->fb.decode_error = true;

	picture.ptype = syntax->ptype;
	picture.profile = vc->annex_l ? vc->smp.profile :
		HISTB_VC1_PROFILE_ADVANCED;
	picture.fcm = syntax->fcm;
	picture.loopfilter = vc->entry.loopfilter;
	picture.is_second_field = syntax->is_second_field;
	picture.current_parity = syntax->current_parity;
	picture.num_ref = syntax->num_ref;
	picture.rounding_control = syntax->rounding_control;
	picture.fast_uv_mc = vc->entry.fast_uv_mc;
	picture.overlap = vc->entry.overlap;
	picture.condover = syntax->condover;
	picture.pquant = syntax->pquant;
	picture.pqindex = syntax->pqindex;
	picture.altpquant = syntax->altpquant;
	picture.halfqp = syntax->halfqp;
	picture.b_uniform = syntax->pquantizer;
	picture.use_alt_qp = syntax->use_alt_qp;
	picture.dquant = vc->entry.dquant;
	picture.dqprofile = syntax->dqprofile;
	picture.dqbi_level = syntax->dqbi_level;
	picture.dquant_frame = syntax->dquant_frame;
	picture.quant_mode = syntax->quant_mode;
	picture.mv_mode = syntax->mv_mode;
	picture.mv_mode2 = syntax->mv_mode2;
	picture.current_halfpel = vc->pending_halfpel;
	if (syntax->ptype == HISTB_VC1_PICTURE_P)
		picture.colocated_halfpel = vc->pending_halfpel;
	else if (syntax->ptype == HISTB_VC1_PICTURE_B && latest)
		picture.colocated_halfpel = latest->halfpel;
	picture.mv_range = syntax->mv_range;
	picture.ref_dist = syntax->ref_dist;
	if (syntax->fcm == HISTB_VC1_FIELD_INTERLACED &&
	    syntax->ptype == HISTB_VC1_PICTURE_B && latest) {
		u32 total_ref_dist = latest->ref_dist;
		u32 forward_ref_dist = ((u32)syntax->bfraction * total_ref_dist) >> 8;

		picture.ref_dist = total_ref_dist;
		picture.forward_ref_dist = forward_ref_dist;
		picture.backward_ref_dist = total_ref_dist > forward_ref_dist ?
			total_ref_dist - forward_ref_dist - 1 : 0;
	}
	picture.dmv_range = syntax->dmv_range;
	picture.ref_field = syntax->ref_field;
	picture.trans_dc_table = syntax->trans_dc_table;
	picture.variable_transform = vc->entry.variable_transform;
	picture.ttmbf = syntax->ttmbf;
	picture.trans_ac_frame = syntax->trans_ac_frame;
	picture.trans_ac_frame2 = syntax->trans_ac_frame2;
	picture.ttfrm = syntax->ttfrm;
	picture.forward_mb_raw = syntax->forward_mb_raw;
	picture.direct_mb_raw = syntax->direct_mb_raw;
	picture.mvtype_mb_raw = syntax->mvtype_mb_raw;
	picture.fieldtx_raw = syntax->fieldtx_raw;
	picture.skip_mb_raw = syntax->skip_mb_raw;
	picture.acpred_raw = syntax->acpred_raw;
	picture.overflags_raw = syntax->overflags_raw;
	picture.mv_table = syntax->mv_table;
	picture.cbp_table = syntax->cbp_table;
	picture.mb_mode_table = syntax->mb_mode_table;
	picture.two_mv_bp_table = syntax->two_mv_bp_table;
	picture.four_mv_bp_table = syntax->four_mv_bp_table;
	picture.four_mv_switch = syntax->four_mv_switch;
	picture.b_fraction = syntax->bfraction_index;
	picture.scale_factor = syntax->bfraction;
	picture.range_map_y_flag = vc->entry.range_map_y_flag;
	picture.range_map_y = vc->entry.range_map_y;
	picture.range_map_uv_flag = vc->entry.range_map_uv_flag;
	picture.range_map_uv = vc->entry.range_map_uv;
	if (vc->annex_l) {
		picture.range_reduction = syntax->range_reduction;
		if (syntax->ptype == HISTB_VC1_PICTURE_P && latest)
			picture.range_reduction0 = latest->range_reduction;
		else if (syntax->ptype == HISTB_VC1_PICTURE_B && earlier && latest) {
			picture.range_reduction0 = earlier->range_reduction;
			picture.range_reduction1 = latest->range_reduction;
		}
		picture.postproc = 0;
		picture.codec_version = 5;
	} else {
		picture.postproc = 1;
		picture.codec_version = 6;
	}
	picture.picture_structure = syntax->fcm;
	picture.mb_width = mb_w;
	picture.mb_height = mb_h;
	picture.display_width = vc->annex_l ? vc->smp.coded_width :
		min_t(u16, vc->sequence.display_width ?: coded_w, coded_w);
	picture.display_height = vc->annex_l ? vc->smp.coded_height :
		min_t(u16, vc->sequence.display_height ?: coded_h, coded_h);
	picture.total_slices = slice_count;
	picture.bpd_mb_width = mb_w;
	picture.current_picture_addr = lower_32_bits(recon);
	picture.current_colmb_addr = lower_32_bits(cur_pmv);

	if (syntax->ptype == HISTB_VC1_PICTURE_P) {
		fwd_dma = latest ? latest->fb.recon.dma : recon;
		bwd_dma = recon;
		picture.forward_ref_addr = lower_32_bits(fwd_dma);
		picture.backward_ref_addr = lower_32_bits(bwd_dma);
		picture.backward_colmb_addr = lower_32_bits(cur_pmv);
		picture.forward_fcm = latest ? latest->fcm : syntax->fcm;
		picture.backward_fcm = syntax->fcm;
	} else if (syntax->ptype == HISTB_VC1_PICTURE_B) {
		if (!earlier || !latest)
			return -EINVAL;
		fwd_dma = earlier->fb.recon.dma;
		bwd_dma = latest->fb.recon.dma;
		picture.forward_ref_addr = lower_32_bits(fwd_dma);
		picture.backward_ref_addr = lower_32_bits(bwd_dma);
		picture.backward_colmb_addr = lower_32_bits(latest->fb.pmv.dma);
		picture.forward_fcm = earlier->fcm;
		picture.backward_fcm = latest->fcm;
	} else {
		fwd_dma = recon;
		bwd_dma = recon;
		picture.forward_ref_addr = lower_32_bits(recon);
		picture.backward_ref_addr = lower_32_bits(recon);
		picture.backward_colmb_addr = lower_32_bits(cur_pmv);
		picture.forward_fcm = syntax->fcm;
		picture.backward_fcm = syntax->fcm;
	}
	/* Pass non-zero scratch addresses to satisfy histb_vc1_build_pic_msg
	 * validation; GK6323 places top banks in PUB and clears D21..D25.
	 */
	picture.sed_top_addr = lower_32_bits(vdec->ext_mem.dma +
					     GK_VDEC_EXT_SCRATCH_OFF +
					     GK_VDEC_EXT_BASE_SED_OFF);
	picture.pmv_top_addr = lower_32_bits(vdec->ext_mem.dma +
					     GK_VDEC_EXT_SCRATCH_OFF +
					     GK_VDEC_EXT_BASE_PMV_OFF);
	picture.itrans_top_addr = lower_32_bits(vdec->ext_mem.dma +
						GK_VDEC_EXT_SCRATCH_OFF +
						GK_VDEC_EXT_BASE_RCN_OFF);
	picture.dblk_top_addr = lower_32_bits(vdec->ext_mem.dma +
					      GK_VDEC_EXT_SCRATCH_OFF +
					      GK_VDEC_EXT_BASE_DBLK_OFF);
	picture.intensity_table_addr = lower_32_bits(vc->intensity.dma);
	picture.bpd_stride = ((mb_w + 127U) >> 7) << 4;
	for (i = 0; i < HISTB_VC1_BPD_PLANES; i++)
		picture.bitplane_addr[i] = lower_32_bits(vc->bpd.dma) +
			i * GK_VC1_BPD_PLANE_STRIDE;
	picture.slice_info_addr = lower_32_bits(down_dma +
						GK_VDEC_DOWN_SLICE_OFF);

	ret = histb_vc1_build_pic_msg(&picture, &message);
	if (ret)
		return gk_vc1_result_to_errno(ret);
	histb_vc1_encode_v5r6_pic_msg(&message);
	/* Factory hal_vc1_write_pic_msg leaves D21..D25 zero (top banks in PUB). */
	for (i = 21; i <= 25; i++)
		message.d[i] = 0;

	/* Zero PUB/CORE/PIC/REPORT (slice list at DOWN_SLICE_OFF already staged). */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	/* PUB message */
	gk_vdec_down_put(down, 0x08, 0x41000000U | ((total_mbs - 1U) & 0xfffffU));
	gk_vdec_down_put(down, 0x0c, 0x0001c001U);
	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, stream_base >> 4);
	gk_vdec_down_put(down, 0x20,
			 (gk_vdec_uv_order_override >= 0) ?
			 (u32)gk_vdec_uv_order_override : 1U);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, 0x54, picture.sed_top_addr >> 4);
	gk_vdec_down_put(down, 0x58, picture.pmv_top_addr >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60, picture.itrans_top_addr >> 4);
	gk_vdec_down_put(down, 0x78, picture.dblk_top_addr >> 4);
	gk_vdec_down_put(down, 0x7c, (mb_w - 1U) | ((u32)(mb_h - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE (hal_vc1_write_msg) */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, slice_count);

	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500,
			 lower_32_bits(fwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540,
			 lower_32_bits(fwd_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x504,
			 lower_32_bits(bwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x544,
			 lower_32_bits(bwd_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x508,
			 lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x548,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (u32)coded_w | ((u32)coded_h << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);

	for (i = 0; i < ARRAY_SIZE(message.d); i++)
		pic_words[i] = cpu_to_le32(message.d[i]);

	return 0;
}


static void gk_vc1_emit_one(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst;
	struct gk_vc1_slot *s;
	unsigned long flags;
	s8 slot_idx;
	int pret;

	if (!vc->out_count || !gk_vdec_sf_capture_ready(ctx, &vc->sf))
		return;
	dst = v4l2_m2m_dst_buf_remove(m2m);
	if (!dst)
		return;
	spin_lock_irqsave(&ctx->state_lock, flags);
	slot_idx = vc->out_queue[vc->out_head];
	vc->out_head = (vc->out_head + 1U) % GK_VC1_DISPLAY_QUEUE;
	vc->out_count--;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	s = &vc->slot[slot_idx];

	{
		u32 disp_w = min_t(u32, s->display_width, ctx->dst_fmt.width);
		u32 disp_h = min_t(u32, s->display_height, ctx->dst_fmt.height);
		u32 src_w = disp_w;
		u32 src_h = disp_h;
		bool respic_scale = false;

		if (vc->annex_l && s->res_pic) {
			/*
			 * VC-1 Annex L MULTIRES/RESPIC (SMPTE 421M §8.1.1.3):
			 * s->coded_width/height are macroblock-padded VDH/BPD
			 * dimensions (mb*16); derive the unpadded active
			 * reduced-resolution bounds so VPSS ZME and the CPU
			 * fallback upscale only active samples without pulling
			 * macroblock padding into the output frame.
			 */
			if (s->res_pic & 1U)
				src_w = (disp_w + 1U) >> 1;
			if (s->res_pic & 2U)
				src_h = (disp_h + 1U) >> 1;
			src_w = min_t(u32, src_w, s->coded_width);
			src_h = min_t(u32, src_h, s->coded_height);
			respic_scale = src_w != disp_w || src_h != disp_h;
		}

		pret = gk_vdec_present_frame_rect(ctx, &s->fb, dst,
						  src_w, src_h,
						  disp_w, disp_h,
						  respic_scale);
	}
	if (!pret && !vc->annex_l &&
	    (s->range_entry.range_map_y_flag ||
	     s->range_entry.range_map_uv_flag)) {
		u8 *base = vb2_plane_vaddr(&dst->vb2_buf, 0);
		u32 stride = ctx->dst_fmt.bytesperline;
		u32 dst_h = ctx->dst_fmt.height;
		u32 map_w = min_t(u32, s->display_width, ctx->dst_fmt.width);
		u32 map_h = min_t(u32, s->display_height, dst_h);
		size_t needed = (size_t)stride * (dst_h + DIV_ROUND_UP(dst_h, 2U));

		if (!base || !map_w || !map_h ||
		    vb2_plane_size(&dst->vb2_buf, 0) < needed) {
			pret = -EFAULT;
		} else if (gk_vdec_vb2_begin_cpu_access(&dst->vb2_buf,
							DMA_BIDIRECTIONAL)) {
			pret = -EIO;
		} else {
			histb_vc1_range_map_nv12_planes(
				base, base + (size_t)stride * dst_h,
				stride, map_w, map_h, &s->range_entry);
			gk_vdec_vb2_end_cpu_access(&dst->vb2_buf,
						   DMA_BIDIRECTIONAL);
		}
	}
	if (pret) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->flags |= V4L2_BUF_FLAG_ERROR;
	}
	dst->vb2_buf.timestamp = s->ts;
	dst->vb2_buf.copied_timestamp = true;
	dst->timecode = s->timecode;
	dst->sequence = ctx->dst_seq++;
	dst->field = s->field;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST |
			V4L2_BUF_FLAG_TIMECODE | V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
	dst->flags |= s->ts_flags;
	if (s->ptype == HISTB_VC1_PICTURE_I)
		dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
	else if (s->ptype == HISTB_VC1_PICTURE_B)
		dst->flags |= V4L2_BUF_FLAG_BFRAME;
	else
		dst->flags |= V4L2_BUF_FLAG_PFRAME;

	{
		bool error = pret || s->fb.decode_error;
		bool eos = false;

		if (gk_vdec_sf_draining(&vc->sf) && !vc->out_count && vc->pending_disp < 0)
			eos = gk_vc1_end_drain(ctx, vc, dst);
		gk_vdec_sf_finish_dst(ctx, dst, error, eos);
	}
}

static void gk_vc1_finish_picture(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				  const struct histb_vc1_parsed_picture *pic, s8 slot_idx,
				  const struct vb2_v4l2_buffer *src)
{
	struct gk_vc1_slot *cur = &vc->slot[slot_idx];
	struct histb_vc1_display_plan plan;
	bool is_anchor = pic->ptype != HISTB_VC1_PICTURE_B &&
			 pic->ptype != HISTB_VC1_PICTURE_BI_HW;
	bool first_anchor = vc->ref[1] < 0;

	/* The first OUTPUT owns the frame metadata through display reorder. */
	if (pic->is_second_field) {
		gk_vc1_reset_field(vc);
	} else {
		cur->ts = src->vb2_buf.timestamp;
		cur->ts_flags = src->flags & (V4L2_BUF_FLAG_TIMECODE |
					      V4L2_BUF_FLAG_TSTAMP_SRC_MASK);
		cur->timecode = src->flags & V4L2_BUF_FLAG_TIMECODE ?
				src->timecode : (struct v4l2_timecode) { };
		cur->field = V4L2_FIELD_NONE;
		if (pic->fcm != HISTB_VC1_PROGRESSIVE)
			cur->field = pic->top_field_first ? V4L2_FIELD_INTERLACED_TB :
							   V4L2_FIELD_INTERLACED_BT;
		if (pic->fcm == HISTB_VC1_FIELD_INTERLACED) {
			vc->field_slot = slot_idx;
			return;
		}
	}

	cur->ptype = pic->ptype;
	cur->fcm = pic->fcm;
	cur->halfpel = vc->pending_halfpel;
	cur->range_reduction = pic->range_reduction;
	cur->res_pic = pic->res_pic;
	if (vc->annex_l && pic->coded_width && pic->coded_height) {
		cur->coded_width = pic->coded_width;
		cur->coded_height = pic->coded_height;
	}
	cur->ref_dist = pic->ref_dist;
	cur->range_entry = vc->entry;

	if (is_anchor) {
		if (vc->ref[1] >= 0) {
			vc->ref[0] = vc->ref[1];
			vc->slot[vc->ref[0]].intensity =
				vc->pending_earlier_intensity;
		}
		vc->ref[1] = slot_idx;
		histb_vc1_intensity_init(&cur->intensity);
		vc->need_intra = false;
		if (vc->annex_l) {
			vc->smp_rounding = pic->rounding_control;
			vc->smp_res_pic = pic->res_pic;
		}
	}

	if (!histb_vc1_plan_display(&vc->disp_state, pic->ptype, first_anchor,
				    0, &plan)) {
		if (plan.current_before_pending) {
			if (plan.release_current)
				gk_vc1_queue_display(ctx, vc, slot_idx);
			if (plan.release_pending && vc->pending_disp >= 0) {
				gk_vc1_queue_display(ctx, vc, vc->pending_disp);
				vc->pending_disp = -1;
			}
		} else {
			if (plan.release_pending && vc->pending_disp >= 0) {
				gk_vc1_queue_display(ctx, vc, vc->pending_disp);
				vc->pending_disp = -1;
			}
			if (plan.release_current)
				gk_vc1_queue_display(ctx, vc, slot_idx);
		}
		if (plan.hold_current)
			vc->pending_disp = slot_idx;
	} else {
		gk_vc1_queue_display(ctx, vc, slot_idx);
	}
}


static int gk_vc1_decode_smp_au(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				u32 payload, const struct vb2_v4l2_buffer *src)
{
	struct histb_vc1_bpd_layout layout = { };
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_parsed_picture picture;
	struct histb_vc1_slice_part part = { };
	struct histb_vc1_slice slice;
	struct histb_vc1_slice_msg *slice_msgs;
	struct gk_vdec_hw_result hw_res;
	struct gk_vc1_slot *cur;
	dma_addr_t slice_dma;
	u16 mb_w, mb_h;
	u32 stream_base;
	bool bpd_completed = false;
	bool allow_tail_guard = false;
	unsigned int i, row;
	int slot_idx, pret, ret;

	if (!vc->smp_valid) {
		struct histb_vc1_smp_sequence smp;

		if (payload != 4)
			return -EINVAL;
		pret = histb_vc1_parse_smp_sequence(
			ctx->bitstream.cpu, payload,
			ctx->src_fmt.width, ctx->src_fmt.height, &smp);
		ret = gk_vc1_result_to_errno(pret);
		if (ret)
			return ret;
		if (!gk_vc1_dims_valid(smp.coded_width, smp.coded_height))
			return -EOPNOTSUPP;
		{
			unsigned long flags;

			vc->smp = smp;
			vc->smp_res_pic = 0;
			vc->smp_rounding = 0;
			spin_lock_irqsave(&ctx->state_lock, flags);
			vc->smp_valid = true;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		}
		gk_vc1_set_smp_headers(ctx, vc, &smp);
		gk_vc1_set_geometry(ctx, vc, smp.coded_width, smp.coded_height,
				    smp.coded_width, smp.coded_height, NULL);
		return 0;
	}

	if (!gk_vdec_sf_capture_ready(ctx, &vc->sf)) {
		unsigned long flags;

		spin_lock_irqsave(&ctx->state_lock, flags);
		vc->au_paused = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		return -EAGAIN;
	}

	for (i = 0; i < HISTB_VC1_BPD_PLANES; i++)
		layout.plane_addr[i] = lower_32_bits(vc->bpd.dma) +
			i * GK_VC1_BPD_PLANE_STRIDE;

	pret = histb_vc1_parse_smp_picture(
		ctx->bitstream.cpu, payload, lower_32_bits(ctx->bitstream.dma),
		&vc->smp, vc->smp_rounding, vc->smp_res_pic, &layout, &picture);
	if (pret == HISTB_VC1_NEEDS_BPD) {
		ret = gk_vc1_run_bpd(ctx, vc, &picture.bpd_regs,
				     picture.available_raw_bits, &bpd_result);
		if (ret)
			return ret;
		pret = histb_vc1_resume_smp_picture(
			ctx->bitstream.cpu, payload, &vc->smp, &bpd_result,
			&picture);
		if (pret == HISTB_VC1_OK)
			bpd_completed = true;
	}
	ret = gk_vc1_result_to_errno(pret);
	if (ret)
		return ret;
	if (!picture.complete)
		return -EOPNOTSUPP;
	if (vc->need_intra && picture.ptype != HISTB_VC1_PICTURE_I)
		return -EINVAL;
	if (picture.ptype == HISTB_VC1_PICTURE_P &&
	    (vc->ref[1] < 0 || vc->slot[vc->ref[1]].res_pic != picture.res_pic))
		return -EINVAL;
	if (picture.ptype == HISTB_VC1_PICTURE_B &&
	    (vc->ref[0] < 0 || vc->ref[1] < 0 ||
	     vc->slot[vc->ref[0]].res_pic != picture.res_pic ||
	     vc->slot[vc->ref[1]].res_pic != picture.res_pic))
		return -EINVAL;

	slot_idx = gk_vc1_alloc_slot(vc);
	if (slot_idx < 0)
		return slot_idx;
	cur = &vc->slot[slot_idx];
	ret = gk_vc1_ensure_slot(ctx, cur, vc->smp.coded_width,
				 vc->smp.coded_height, vc->smp.coded_width,
				 vc->smp.coded_height);
	if (ret)
		return ret;
	cur->fb.decode_error = false;

	if (picture.skipped) {
		if (vc->ref[1] < 0)
			return -EINVAL;
		cur->fb.decode_error |= vc->slot[vc->ref[1]].fb.decode_error;
		ret = gk_vdec_mdma_copy_frame(ctx, &cur->fb,
					      &vc->slot[vc->ref[1]].fb, 4U, 0U);
		if (ret)
			return ret;
		vc->pending_earlier_intensity = vc->slot[vc->ref[1]].intensity;
		vc->pending_halfpel = vc->slot[vc->ref[1]].halfpel;
		gk_vc1_finish_picture(ctx, vc, &picture, (s8)slot_idx, src);
		return 0;
	}

	mb_w = DIV_ROUND_UP(picture.coded_width, 16U);
	mb_h = DIV_ROUND_UP(picture.coded_height, 16U);
	part.row = 0;
	part.payload_dma = lower_32_bits(ctx->bitstream.dma);
	part.payload_raw_bits = payload * 8U;
	part.data_raw_bit = picture.header_raw_bits;
	part.data_u_bit = picture.header_u_bits;

	if (picture.ptype == HISTB_VC1_PICTURE_P && !picture.skip_mb_raw &&
	    picture.fcm == HISTB_VC1_PROGRESSIVE && bpd_completed &&
	    picture.bpd_mode[HISTB_VC1_BPD_SKIPMB] == GK_VC1_BPD_MODE_ROWSKIP &&
	    picture.bpd_start_raw_bits == picture.bpd_start_u_bits &&
	    bpd_result.eaten_bits == mb_h + 4U &&
	    picture.bpd_start_raw_bits + mb_h + 4U <= payload * 8U) {
		u32 bit = picture.bpd_start_raw_bits;

		allow_tail_guard = !!(((u8 *)ctx->bitstream.cpu)[bit >> 3] &
				      BIT(7 - (bit & 7)));
		for (row = 0; allow_tail_guard && row < mb_h; row++) {
			bit = picture.bpd_start_raw_bits + 4U + row;
			if (((u8 *)ctx->bitstream.cpu)[bit >> 3] &
			    BIT(7 - (bit & 7)))
				allow_tail_guard = false;
		}
	}
	if (allow_tail_guard && picture.header_raw_bits == payload * 8U &&
	    picture.header_u_bits == payload * 8U)
		part.payload_raw_bits++;

	pret = histb_vc1_finalize_slices(&part, 1, mb_w, mb_h, &slice, 1);
	if (pret)
		return gk_vc1_result_to_errno(pret);

	slice_dma = ctx->down_msg.dma + GK_VDEC_DOWN_SLICE_OFF;
	slice_msgs = ctx->down_msg.cpu + GK_VDEC_DOWN_SLICE_OFF;
	pret = histb_vc1_build_slice_messages(&slice, 1, mb_w, mb_h,
					      lower_32_bits(slice_dma),
					      slice_msgs, 1, &stream_base);
	if (pret)
		return gk_vc1_result_to_errno(pret);
	histb_vc1_encode_v5r6_slice_messages(slice_msgs, 1);

	ret = gk_vc1_prepare_intensity(vc, &picture);
	if (ret)
		return ret;
	ret = gk_vc1_write_down(ctx, vc, &picture, cur, 1, stream_base);
	if (ret)
		return ret;

	gk_vdec_dma_sync_for_device(ctx->vdec, &cur->fb.recon);
	ctx->job_inner_ram = false;
	ctx->job_total_units = (u32)mb_w * mb_h;
	{
		struct gk_vdec_frame_buf *repair_ref = NULL;

		if (vc->ref[1] >= 0 &&
		    vc->slot[vc->ref[1]].res_pic == picture.res_pic)
			repair_ref = &vc->slot[vc->ref[1]].fb;
		else if (vc->ref[0] >= 0 &&
			 vc->slot[vc->ref[0]].res_pic == picture.res_pic)
			repair_ref = &vc->slot[vc->ref[0]].fb;
		gk_vdec_set_job_repair(ctx, &cur->fb, repair_ref,
				       mb_w, mb_h, 4U, 0U);
	}
	ret = gk_vdec_hw_submit(ctx->vdec, ctx->down_msg.dma, false, &hw_res);
	if (!ret && hw_res.needs_repair)
		ret = gk_vdec_mdma_repair(ctx, &hw_res);
	else if (!ret)
		ret = gk_vc1_check_report(ctx, &hw_res);
	if (ret)
		return ret;

	gk_vc1_finish_picture(ctx, vc, &picture, (s8)slot_idx, src);
	return 0;
}

static int gk_vc1_handle_adv_entry_point(struct gk_vdec_ctx *ctx,
					 struct gk_vdec_vc1 *vc,
					 const struct histb_vc1_unit *unit,
					 const struct histb_vc1_sequence *parsed_seq,
					 bool *have_parsed_seq, int *slot_idx)
{
	const struct histb_vc1_sequence *seq =
		*have_parsed_seq ? parsed_seq : &vc->sequence;
	struct histb_vc1_entry_point parsed_entry;
	struct gk_vc1_view_storage storage;
	unsigned long flags;
	u16 disp_w, disp_h;
	bool geom_changed;
	int pret, ret;

	if (!*have_parsed_seq && !vc->sequence_valid)
		return -EINVAL;

	ret = gk_vc1_open_view(ctx->bitstream.cpu + unit->payload_offset,
			       unit->payload_size, &storage);
	if (ret)
		return ret;
	pret = histb_vc1_parse_entry_point_view(&storage.view, seq,
						&parsed_entry);
	gk_vc1_close_view(&storage);
	if (pret)
		return gk_vc1_result_to_errno(pret);
	if (!gk_vc1_dims_valid(parsed_entry.coded_width,
			       parsed_entry.coded_height))
		return -EOPNOTSUPP;

	disp_w = min_t(u16, seq->display_width ?: parsed_entry.coded_width,
		       parsed_entry.coded_width);
	disp_h = min_t(u16, seq->display_height ?: parsed_entry.coded_height,
		       parsed_entry.coded_height);
	geom_changed = gk_vdec_sf_geom_changed(
		ctx, &vc->sf,
		ALIGN(parsed_entry.coded_width, 16U),
		ALIGN(parsed_entry.coded_height, 16U),
		disp_w, disp_h, false, NULL, NULL, NULL);
	if (geom_changed && (vc->out_count > 0 || vc->pending_disp >= 0)) {
		vc->pending_seq = *seq;
		vc->pending_entry = parsed_entry;
		vc->has_pending_entry = true;
		spin_lock_irqsave(&ctx->state_lock, flags);
		vc->sf.reorder = true;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		return -EAGAIN;
	}
	if (*have_parsed_seq) {
		vc->sequence = *parsed_seq;
		*have_parsed_seq = false;
	}
	vc->entry = parsed_entry;
	gk_vc1_reset_field(vc);
	*slot_idx = -1;
	spin_lock_irqsave(&ctx->state_lock, flags);
	vc->sequence_valid = true;
	vc->entry_valid = true;
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	disp_w = min_t(u16, vc->sequence.display_width ?: vc->entry.coded_width,
		       vc->entry.coded_width);
	disp_h = min_t(u16, vc->sequence.display_height ?: vc->entry.coded_height,
		       vc->entry.coded_height);
	gk_vc1_set_geometry(ctx, vc, vc->entry.coded_width,
			    vc->entry.coded_height, disp_w, disp_h, NULL);
	return 0;
}

static int gk_vc1_submit_adv_pic(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_vc1 *vc,
				 const struct histb_vc1_parsed_picture *picture,
				 struct gk_vc1_slot *cur,
				 struct histb_vc1_slice_part *parts,
				 u32 part_count,
				 struct histb_vc1_slice *slices,
				 u32 au_bytes, bool field_picture)
{
	struct histb_vc1_slice_msg *slice_msgs;
	struct gk_vdec_hw_result hw_res;
	u16 mb_w = DIV_ROUND_UP(vc->entry.coded_width, 16U);
	u16 mb_h = DIV_ROUND_UP(vc->entry.coded_height, 16U);
	u32 frame_mb_h = mb_h;
	u8 pic_struct = field_picture ? (picture->current_parity ? 2U : 1U) : 0U;
	dma_addr_t slice_dma;
	u32 stream_base;
	int pret, ret;

	if (field_picture)
		mb_h = DIV_ROUND_UP(mb_h, 2U);

	if (picture->skipped) {
		if (vc->ref[1] < 0)
			return -EINVAL;
		cur->fb.decode_error |= vc->slot[vc->ref[1]].fb.decode_error;
		ret = gk_vdec_mdma_copy_frame(ctx, &cur->fb,
					      &vc->slot[vc->ref[1]].fb,
					      4U, 0U);
		if (ret)
			return ret;
		vc->pending_earlier_intensity = vc->slot[vc->ref[1]].intensity;
		vc->pending_halfpel = vc->slot[vc->ref[1]].halfpel;
		return 0;
	}

	ret = gk_vc1_stage_slices(ctx, vc, au_bytes, parts, part_count);
	if (ret)
		return ret;
	pret = histb_vc1_finalize_slices(parts, part_count, mb_w, mb_h,
					 slices, HISTB_VC1_MAX_SLICES);
	if (pret)
		return gk_vc1_result_to_errno(pret);

	slice_dma = ctx->down_msg.dma + GK_VDEC_DOWN_SLICE_OFF;
	slice_msgs = ctx->down_msg.cpu + GK_VDEC_DOWN_SLICE_OFF;
	pret = histb_vc1_build_slice_messages(slices, part_count, mb_w, mb_h,
					      lower_32_bits(slice_dma),
					      slice_msgs, HISTB_VC1_MAX_SLICES,
					      &stream_base);
	if (pret)
		return gk_vc1_result_to_errno(pret);
	histb_vc1_encode_v5r6_slice_messages(slice_msgs, part_count);

	ret = gk_vc1_prepare_intensity(vc, picture);
	if (ret)
		return ret;
	ret = gk_vc1_write_down(ctx, vc, picture, cur, part_count, stream_base);
	if (ret)
		return ret;

	gk_vdec_dma_sync_for_device(ctx->vdec, &cur->fb.recon);
	ctx->job_inner_ram = false;
	ctx->job_total_units = (u32)mb_w * mb_h;
	gk_vdec_set_job_repair(ctx, &cur->fb,
			       vc->ref[1] >= 0 ? &vc->slot[vc->ref[1]].fb :
			       vc->ref[0] >= 0 ? &vc->slot[vc->ref[0]].fb : NULL,
			       mb_w, frame_mb_h, 4U, pic_struct);
	ret = gk_vdec_hw_submit(ctx->vdec, ctx->down_msg.dma, false, &hw_res);
	if (!ret && hw_res.needs_repair)
		ret = gk_vdec_mdma_repair(ctx, &hw_res);
	else if (!ret)
		ret = gk_vc1_check_report(ctx, &hw_res);
	return ret;
}

static int gk_vc1_decode_adv_au(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				u32 au_bytes, const struct vb2_v4l2_buffer *src)
{
	struct histb_vc1_bpd_layout layout = { };
	struct histb_vc1_slice_part *parts = NULL;
	struct histb_vc1_slice *slices = NULL;
	struct histb_vc1_unit unit;
	struct histb_vc1_sequence parsed_seq;
	struct gk_vc1_view_storage storage;
	bool have_parsed_seq = false;
	u32 cursor = 0;
	int slot_idx = -1;
	unsigned int i;
	int pret, ret = 0;

	for (i = 0; i < HISTB_VC1_BPD_PLANES; i++)
		layout.plane_addr[i] = lower_32_bits(vc->bpd.dma) +
			i * GK_VC1_BPD_PLANE_STRIDE;

	parts = kcalloc(HISTB_VC1_MAX_SLICES, sizeof(*parts), GFP_KERNEL);
	slices = kcalloc(HISTB_VC1_MAX_SLICES, sizeof(*slices), GFP_KERNEL);
	if (!parts || !slices) {
		ret = -ENOMEM;
		goto out;
	}

	while (cursor < au_bytes) {
		struct histb_vc1_parsed_picture picture;
		struct gk_vc1_slot *cur;
		bool field_picture = false;
		bool second_field = vc->field_txn.state ==
			HISTB_VC1_FIELD_TXN_FIRST_COMPLETE;
		bool field_current_ref;
		u8 field_index = 0;
		u32 part_count = 0, next_offset;
		u16 disp_w, disp_h;

		pret = histb_vc1_next_unit(ctx->bitstream.cpu, au_bytes,
					   &cursor, &unit);
		if (pret) {
			ret = gk_vc1_result_to_errno(pret);
			goto out;
		}

		switch (unit.type) {
		case HISTB_VC1_CODE_SEQUENCE:
			ret = gk_vc1_open_view(
				ctx->bitstream.cpu + unit.payload_offset,
				unit.payload_size, &storage);
			if (ret)
				goto out;
			pret = histb_vc1_parse_sequence_view(&storage.view,
							     &parsed_seq);
			gk_vc1_close_view(&storage);
			if (pret) {
				ret = gk_vc1_result_to_errno(pret);
				goto out;
			}
			if (!gk_vc1_dims_valid(parsed_seq.max_coded_width,
					       parsed_seq.max_coded_height)) {
				ret = -EOPNOTSUPP;
				goto out;
			}
			have_parsed_seq = true;
			continue;

		case HISTB_VC1_CODE_ENTRY_POINT:
			ret = gk_vc1_handle_adv_entry_point(ctx, vc, &unit,
							    &parsed_seq,
							    &have_parsed_seq,
							    &slot_idx);
			if (ret)
				goto out;
			continue;

		case HISTB_VC1_CODE_END_OF_SEQUENCE:
			gk_vc1_reset_field(vc);
			gk_vdec_sf_start_eos(ctx, &vc->sf);
			ret = 0;
			goto out;

		case 0x1b ... 0x1f:
			continue;

		case HISTB_VC1_CODE_FRAME:
			if (!vc->entry_valid) {
				ret = -EINVAL;
				goto out;
			}
			if (!gk_vdec_sf_capture_ready(ctx, &vc->sf)) {
				unsigned long flags;

				spin_lock_irqsave(&ctx->state_lock, flags);
				vc->au_paused = true;
				spin_unlock_irqrestore(&ctx->state_lock, flags);
				ret = -EAGAIN;
				goto out;
			}
			gk_vc1_reset_field(vc);
			slot_idx = -1;
			if (vc->sequence.interlace) {
				ret = gk_vc1_parse_field_picture_unit(
					ctx, vc, &unit, &vc->sequence,
					&vc->entry, &layout, false,
					&vc->field_txn);
				if (!ret) {
					field_picture = true;
					picture = vc->field_txn.field[0];
				} else if (ret != -EOPNOTSUPP) {
					goto out;
				}
			}
			if (!field_picture) {
				ret = gk_vc1_parse_picture_unit(
					ctx, vc, &unit, &vc->sequence,
					&vc->entry, &layout, &picture);
				if (ret)
					goto out;
			}
			break;

		case HISTB_VC1_CODE_FIELD:
			if (!vc->entry_valid || !second_field ||
			    vc->field_slot < 0 ||
			    vc->field_slot >= (s8)GK_VC1_SLOTS) {
				ret = -EINVAL;
				goto out;
			}
			if (!gk_vdec_sf_capture_ready(ctx, &vc->sf)) {
				unsigned long flags;

				spin_lock_irqsave(&ctx->state_lock, flags);
				vc->au_paused = true;
				spin_unlock_irqrestore(&ctx->state_lock, flags);
				ret = -EAGAIN;
				goto out;
			}
			field_index = 1;
			slot_idx = vc->field_slot;
			ret = gk_vc1_parse_field_picture_unit(
				ctx, vc, &unit, &vc->sequence, &vc->entry,
				&layout, true, &vc->field_txn);
			if (ret)
				goto out;
			field_picture = true;
			picture = vc->field_txn.field[1];
			break;

		default:
			ret = -EINVAL;
			goto out;
		}

		field_current_ref = field_picture && field_index &&
			vc->field_txn.first_ptype == HISTB_VC1_PICTURE_I;
		if (vc->need_intra && picture.ptype != HISTB_VC1_PICTURE_I &&
		    !field_current_ref) {
			ret = -EINVAL;
			goto out;
		}
		if (picture.ptype == HISTB_VC1_PICTURE_P &&
		    vc->ref[1] < 0 && !field_current_ref) {
			ret = -EINVAL;
			goto out;
		}
		if (picture.ptype == HISTB_VC1_PICTURE_B &&
		    (vc->ref[0] < 0 || vc->ref[1] < 0)) {
			ret = -EINVAL;
			goto out;
		}

		if (slot_idx < 0) {
			slot_idx = gk_vc1_alloc_slot(vc);
			if (slot_idx < 0) {
				ret = slot_idx;
				goto out;
			}
		}
		cur = &vc->slot[slot_idx];
		disp_w = min_t(u16,
			       vc->sequence.display_width ?: vc->entry.coded_width,
			       vc->entry.coded_width);
		disp_h = min_t(u16,
			       vc->sequence.display_height ?: vc->entry.coded_height,
			       vc->entry.coded_height);
		ret = gk_vc1_ensure_slot(ctx, cur, vc->entry.coded_width,
					 vc->entry.coded_height,
					 disp_w, disp_h);
		if (ret)
			goto out;
		if (!field_index)
			cur->fb.decode_error = false;

		next_offset = cursor;
		if (!picture.skipped) {
			parts[0].row = 0;
			parts[0].payload_dma = lower_32_bits(ctx->bitstream.dma) +
				unit.payload_offset;
			parts[0].payload_raw_bits = unit.payload_size * 8U;
			parts[0].data_raw_bit = picture.header_raw_bits;
			parts[0].data_u_bit = picture.header_u_bits;
			part_count = 1;
		}
		while (next_offset < au_bytes) {
			struct histb_vc1_parsed_slice parsed_slice;
			u32 scan = next_offset;

			pret = histb_vc1_next_unit(ctx->bitstream.cpu, au_bytes,
						   &scan, &unit);
			if (pret || unit.type != HISTB_VC1_CODE_SLICE)
				break;
			if (picture.skipped ||
			    part_count >= min_t(u32, HISTB_VC1_MAX_SLICES,
						GK_VDEC_MAX_UP_REPORTS)) {
				ret = -EINVAL;
				goto out;
			}
			if (field_picture)
				ret = gk_vc1_parse_field_slice_unit(
					ctx, &unit, &vc->entry, &vc->field_txn,
					field_index, &parsed_slice);
			else
				ret = gk_vc1_parse_slice_unit(
					ctx, vc, &unit, &vc->sequence,
					&vc->entry, &layout, &parsed_slice);
			if (ret)
				goto out;
			parts[part_count].row = parsed_slice.address;
			parts[part_count].payload_dma =
				lower_32_bits(ctx->bitstream.dma) +
				unit.payload_offset;
			parts[part_count].payload_raw_bits =
				unit.payload_size * 8U;
			parts[part_count].data_raw_bit =
				parsed_slice.header_raw_bits;
			parts[part_count].data_u_bit =
				parsed_slice.header_u_bits;
			part_count++;
			next_offset = scan;
		}
		cursor = next_offset;

		ret = gk_vc1_submit_adv_pic(ctx, vc, &picture, cur, parts,
					    part_count, slices, au_bytes,
					    field_picture);
		if (ret)
			goto out;

		gk_vc1_finish_picture(ctx, vc, &picture, (s8)slot_idx, src);
		slot_idx = -1;
	}

	if (have_parsed_seq) {
		unsigned long flags;

		if (vc->sf.seq_valid &&
		    (vc->sf.coded_width != ALIGN(parsed_seq.max_coded_width, 16U) ||
		     vc->sf.coded_height != ALIGN(parsed_seq.max_coded_height, 16U)) &&
		    (vc->out_count > 0 || vc->pending_disp >= 0)) {
			spin_lock_irqsave(&ctx->state_lock, flags);
			vc->sf.reorder = true;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
			ret = -EAGAIN;
			goto out;
		}
		vc->sequence = parsed_seq;
		memset(&vc->entry, 0, sizeof(vc->entry));
		gk_vc1_reset_field(vc);
		spin_lock_irqsave(&ctx->state_lock, flags);
		vc->sequence_valid = true;
		vc->entry_valid = false;
		spin_unlock_irqrestore(&ctx->state_lock, flags);
	}

out:
	if (ret && ret != -EAGAIN)
		gk_vc1_reset_field(vc);
	kfree(slices);
	kfree(parts);
	return ret;
}


void gk_vdec_vc1_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src;
	unsigned long flags;
	u32 size = 0;
	int ret = 0;

	if (!vc) {
		v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
		return;
	}
	mutex_lock(&vc->lock);

	if (vc->out_count > 0) {
		gk_vc1_emit_one(ctx, vc);
		goto finish;
	}

	if (gk_vdec_sf_draining(&vc->sf)) {
		struct histb_vc1_display_plan plan;

		if (vc->pending_disp >= 0 &&
		    !histb_vc1_plan_drain(&vc->disp_state, &plan) &&
		    plan.release_pending) {
			gk_vc1_queue_display(ctx, vc, vc->pending_disp);
			vc->pending_disp = -1;
			gk_vc1_emit_one(ctx, vc);
		} else {
			gk_vc1_end_drain(ctx, vc, NULL);
		}
		goto finish;
	}

	src = v4l2_m2m_next_src_buf(m2m);
	if (!src)
		goto finish;

	ret = gk_vc1_copy_source(ctx, src, &size);
	if (!ret && size) {
		if (vc->annex_l)
			ret = gk_vc1_decode_smp_au(ctx, vc, size, src);
		else
			ret = gk_vc1_decode_adv_au(ctx, vc, size, src);
		if (ret == -EAGAIN)
			goto finish;
	} else if (!ret && !size) {
		gk_vdec_sf_start_eos(ctx, &vc->sf);
	}

	spin_lock_irqsave(&ctx->state_lock, flags);
	vc->au_paused = false;
	spin_unlock_irqrestore(&ctx->state_lock, flags);

	gk_vdec_sf_finish_src(ctx, &vc->sf, src, ret);

	if (vc->out_count > 0 && gk_vdec_sf_capture_ready(ctx, &vc->sf))
		gk_vc1_emit_one(ctx, vc);

finish:
	mutex_unlock(&vc->lock);
	v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
}


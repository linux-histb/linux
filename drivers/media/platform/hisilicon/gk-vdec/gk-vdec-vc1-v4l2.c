// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VC-1 / WMV3 surface, DMA staging, and V4L2 stateful hooks.
 */

#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec-vc1-internal.h"

int gk_vc1_result_to_errno(int result)
{
	switch (result) {
	case HISTB_VC1_OK:
		return 0;
	case HISTB_VC1_NOT_READY:
		return -ENODATA;
	case HISTB_VC1_UNSUPPORTED:
		return -EOPNOTSUPP;
	case HISTB_VC1_HW_ERROR:
		return -EIO;
	default:
		return -EINVAL;
	}
}

void gk_vc1_free_slot(struct gk_vdec_ctx *ctx, struct gk_vc1_slot *s)
{
	gk_vdec_dma_free(ctx->vdec, &s->fb.recon);
	gk_vdec_dma_free(ctx->vdec, &s->fb.pmv);
	memset(s, 0, sizeof(*s));
	s->fb.apc_slot = GK_VDEC_APC_INVALID;
	s->fb.vp9_slot_id = GK_VDEC_APC_INVALID;
}

void gk_vc1_free_slots(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc)
{
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < GK_VC1_SLOTS; i++)
		gk_vc1_free_slot(ctx, &vc->slot[i]);
	vc->ref[0] = -1;
	vc->ref[1] = -1;
	vc->pending_disp = -1;
	gk_vc1_reset_field(vc);
	spin_lock_irqsave(&ctx->state_lock, flags);
	vc->out_head = 0;
	vc->out_count = 0;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}


bool gk_vc1_slot_busy(const struct gk_vdec_vc1 *vc, s8 idx)
{
	unsigned int i;

	if (vc->ref[0] == idx || vc->ref[1] == idx ||
	    vc->pending_disp == idx || vc->field_slot == idx)
		return true;
	for (i = 0; i < vc->out_count; i++) {
		u8 pos = (vc->out_head + i) % GK_VC1_DISPLAY_QUEUE;

		if (vc->out_queue[pos] == idx)
			return true;
	}
	return false;
}

int gk_vc1_alloc_slot(const struct gk_vdec_vc1 *vc)
{
	unsigned int i;

	for (i = 0; i < GK_VC1_SLOTS; i++)
		if (!gk_vc1_slot_busy(vc, (s8)i))
			return (int)i;
	return -EBUSY;
}

void gk_vc1_queue_display(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_vc1 *vc, s8 slot_idx)
{
	unsigned long flags;
	u8 tail;

	spin_lock_irqsave(&ctx->state_lock, flags);
	if (slot_idx >= 0 && vc->out_count < GK_VC1_DISPLAY_QUEUE) {
		tail = (vc->out_head + vc->out_count) % GK_VC1_DISPLAY_QUEUE;
		vc->out_queue[tail] = slot_idx;
		vc->out_count++;
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

int gk_vc1_ensure_slot(struct gk_vdec_ctx *ctx, struct gk_vc1_slot *s,
			      u32 coded_w, u32 coded_h, u32 disp_w, u32 disp_h)
{
	u32 aligned_w = ALIGN(coded_w, 16U);
	u32 aligned_h = ALIGN(coded_h, 16U);
	u32 pitch = gk_vdec_vdh_pitch(aligned_w);
	u32 padded_h = ALIGN(aligned_h, 64U);
	u32 mb_w = aligned_w / 16U;
	u32 mb_h = aligned_h / 16U;
	u32 y_bytes;
	size_t recon_size, pmv_size;
	int ret;

	if (check_mul_overflow(pitch, padded_h, &y_bytes) ||
	    check_add_overflow((size_t)y_bytes * 3U / 2U, (size_t)0x420U,
			       &recon_size))
		return -EOVERFLOW;
	pmv_size = ALIGN((size_t)mb_w * mb_h * 64U, SZ_4K);
	if (pmv_size < SZ_4K)
		pmv_size = SZ_4K;

	if (s->fb.recon_valid && s->fb.pitch == pitch &&
	    s->fb.recon.size >= recon_size && s->fb.pmv.size >= pmv_size) {
		s->fb.width = aligned_w;
		s->fb.height = aligned_h;
		s->coded_width = coded_w;
		s->coded_height = coded_h;
		s->display_width = disp_w;
		s->display_height = disp_h;
		return 0;
	}

	gk_vc1_free_slot(ctx, s);
	ret = gk_vdec_dma_alloc(ctx->vdec, &s->fb.recon, recon_size, true);
	if (ret)
		return ret;
	ret = gk_vdec_dma_alloc(ctx->vdec, &s->fb.pmv, pmv_size, false);
	if (ret) {
		gk_vdec_dma_free(ctx->vdec, &s->fb.recon);
		return ret;
	}
	s->fb.width = aligned_w;
	s->fb.height = aligned_h;
	s->fb.pitch = pitch;
	s->fb.y_bytes = y_bytes;
	s->fb.linear = false;
	s->fb.ten_bit = false;
	s->fb.direct_capture = false;
	s->fb.recon_valid = true;
	s->fb.monochrome = false;
	s->fb.decode_error = false;
	s->coded_width = coded_w;
	s->coded_height = coded_h;
	s->display_width = disp_w;
	s->display_height = disp_h;
	return 0;
}

int gk_vc1_ensure_stage(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			       size_t required)
{
	size_t alloc_size;
	struct gk_vdec_dma_buf next = { };
	int ret;

	if (required > GK_VDEC_MAX_BITSTREAM ||
	    check_add_overflow(required, (size_t)GK_VDEC_STREAM_GUARD, &required))
		return -EOVERFLOW;
	alloc_size = ALIGN(required, SZ_64K);
	if (vc->stage.size >= alloc_size)
		return 0;
	ret = gk_vdec_dma_alloc(ctx->vdec, &next, alloc_size, false);
	if (ret)
		return ret;
	gk_vdec_dma_free(ctx->vdec, &vc->stage);
	vc->stage = next;
	return 0;
}

bool gk_vc1_dims_valid(u32 w, u32 h)
{
	u32 aw = ALIGN(w, 16U);
	u32 ah = ALIGN(h, 16U);

	return w && h &&
	       aw >= GK_VDEC_MIN_WIDTH && aw <= GK_VDEC_MAX_WIDTH &&
	       ah >= GK_VDEC_MIN_HEIGHT && ah <= GK_VDEC_MAX_HEIGHT;
}


void gk_vc1_set_geometry(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				u32 coded_w, u32 coded_h, u32 disp_w, u32 disp_h,
			 struct vb2_v4l2_buffer *last)
{
	u32 aligned_w = ALIGN(coded_w, 16U);
	u32 aligned_h = ALIGN(coded_h, 16U);
	struct gk_vdec_sf_geom geom = {
		.coded_width = aligned_w,
		.coded_height = aligned_h,
		.display_width = disp_w,
		.display_height = disp_h,
		.src_width = vc->annex_l ? disp_w : aligned_w,
		.src_height = vc->annex_l ? disp_h : aligned_h,
		.field = vc->sequence.interlace ? V4L2_FIELD_INTERLACED : V4L2_FIELD_NONE,
	};

	gk_vdec_sf_apply_geometry(ctx, &vc->sf, &geom,
				  gk_vc1_on_geom_change, vc, last);
}


int gk_vc1_stage_bpd(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			    const struct histb_vc1_parse_view *view,
			    u32 start_u_bit, struct histb_vc1_bpd_regs *regs,
			    u32 *available_bits)
{
	dma_addr_t cursor;
	u32 adjusted_offset;
	int ret;

	if (!view || !view->unescaped || !view->unescaped_size || !regs ||
	    !available_bits || start_u_bit >= view->unescaped_size * 8U)
		return -EINVAL;
	ret = gk_vc1_ensure_stage(ctx, vc, view->unescaped_size);
	if (ret)
		return ret;
	memset(vc->stage.cpu, 0, vc->stage.size);
	memcpy(vc->stage.cpu, view->unescaped, view->unescaped_size);
	cursor = vc->stage.dma + (start_u_bit >> 3);
	if (upper_32_bits(cursor))
		return -ERANGE;
	adjusted_offset = ((cursor & 15) << 3) | (start_u_bit & 7);
	regs->cfg[0] = (regs->cfg[0] & ~0xffU) | adjusted_offset;
	regs->cfg[1] = lower_32_bits(cursor) & ~15U;
	*available_bits = view->unescaped_size * 8U - start_u_bit;
	return 0;
}


int gk_vc1_stage_slices(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			       u32 au_bytes, struct histb_vc1_slice_part *parts,
			       u32 count)
{
	u32 bitstream_dma;
	size_t required = 0, write_offset = 0;
	unsigned int i;
	int ret;

	if (!parts || !count || count > HISTB_VC1_MAX_SLICES ||
	    upper_32_bits(ctx->bitstream.dma))
		return -EINVAL;
	bitstream_dma = lower_32_bits(ctx->bitstream.dma);
	for (i = 0; i < count; i++) {
		u32 payload_size;

		if (parts[i].payload_dma < bitstream_dma ||
		    (parts[i].payload_raw_bits & 7))
			return -ERANGE;
		payload_size = parts[i].payload_raw_bits >> 3;
		if (!payload_size ||
		    check_add_overflow(required, ALIGN(payload_size, 16U),
				       &required))
			return -EOVERFLOW;
	}
	ret = gk_vc1_ensure_stage(ctx, vc, required);
	if (ret)
		return ret;
	memset(vc->stage.cpu, 0, vc->stage.size);

	for (i = 0; i < count; i++) {
		struct gk_vc1_view_storage storage;
		u32 payload_offset = parts[i].payload_dma - bitstream_dma;
		u32 payload_size = parts[i].payload_raw_bits >> 3;

		if (payload_offset > au_bytes ||
		    payload_size > au_bytes - payload_offset)
			return -ERANGE;
		ret = gk_vc1_open_view(ctx->bitstream.cpu + payload_offset,
				       payload_size, &storage);
		if (ret)
			return ret;
		if (parts[i].data_u_bit >= storage.view.unescaped_size * 8U ||
		    write_offset > vc->stage.size - storage.view.unescaped_size ||
		    upper_32_bits(vc->stage.dma + write_offset)) {
			gk_vc1_close_view(&storage);
			return -EINVAL;
		}
		memcpy(vc->stage.cpu + write_offset, storage.view.unescaped,
		       storage.view.unescaped_size);
		parts[i].payload_dma = lower_32_bits(vc->stage.dma + write_offset);
		parts[i].payload_raw_bits = storage.view.unescaped_size * 8U;
		parts[i].data_raw_bit = parts[i].data_u_bit;
		write_offset += ALIGN(storage.view.unescaped_size, 16U);
		gk_vc1_close_view(&storage);
	}
	return 0;
}

int gk_vc1_check_report(struct gk_vdec_ctx *ctx,
			       const struct gk_vdec_hw_result *res)
{
	const __le32 *report = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 covered = 0;
	unsigned int i;

	if (!count)
		return -EIO;
	for (i = 0; i < count; i++) {
		u32 status = le32_to_cpu(report[i * 4U]);
		u32 start = le32_to_cpu(report[i * 4U + 1U]) & U16_MAX;
		u32 end = le32_to_cpu(report[i * 4U + 2U]) & U16_MAX;

		if ((status & U16_MAX) || start != covered || end < start ||
		    end >= ctx->job_total_units)
			return -EIO;
		covered = end + 1U;
	}
	return covered == ctx->job_total_units ? 0 : -EIO;
}


void gk_vc1_set_smp_headers(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_vc1 *vc,
				   const struct histb_vc1_smp_sequence *smp)
{
	unsigned long flags;

	memset(&vc->sequence, 0, sizeof(vc->sequence));
	vc->sequence.max_coded_width = smp->coded_width;
	vc->sequence.max_coded_height = smp->coded_height;
	vc->sequence.display_width = smp->coded_width;
	vc->sequence.display_height = smp->coded_height;

	memset(&vc->entry, 0, sizeof(vc->entry));
	vc->entry.loopfilter = smp->loopfilter;
	vc->entry.fast_uv_mc = smp->fast_uv_mc;
	vc->entry.extended_mv = smp->extended_mv;
	vc->entry.dquant = smp->dquant;
	vc->entry.variable_transform = smp->variable_transform;
	vc->entry.overlap = smp->overlap;
	vc->entry.quantizer_mode = smp->quantizer_mode;
	vc->entry.coded_width = smp->coded_width;
	vc->entry.coded_height = smp->coded_height;
	spin_lock_irqsave(&ctx->state_lock, flags);
	vc->sequence_valid = true;
	vc->entry_valid = true;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

int gk_vc1_copy_source(struct gk_vdec_ctx *ctx,
			      struct vb2_v4l2_buffer *src, u32 *size)
{
	u32 payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 offset = src->vb2_buf.planes[0].data_offset;
	const u8 *data;
	int ret;

	if (offset > payload || payload - offset > GK_VC1_MAX_BYTES)
		return -EINVAL;
	*size = payload - offset;
	if (!*size)
		return 0;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;
	ret = gk_vdec_ensure_bitstream(ctx, *size + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	ret = gk_vdec_vb2_begin_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, data + offset, *size);
	gk_vdec_vb2_end_cpu_access(&src->vb2_buf, DMA_FROM_DEVICE);
	memset(ctx->bitstream.cpu + *size, 0, GK_VDEC_STREAM_GUARD);
	gk_vdec_dma_sync_for_device(ctx->vdec, &ctx->bitstream);
	return 0;
}


int gk_vdec_vc1_alloc(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc;
	int ret;

	if (ctx->vc1)
		return 0;
	vc = kzalloc(sizeof(*vc), GFP_KERNEL);
	if (!vc)
		return -ENOMEM;
	mutex_init(&vc->lock);
	gk_vdec_sf_init(&vc->sf, 16U, true, false);
	vc->ref[0] = -1;
	vc->ref[1] = -1;
	vc->pending_disp = -1;
	gk_vc1_reset_field(vc);
	vc->need_intra = true;
	vc->annex_l = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L;
	ctx->vc1 = vc;

	ret = gk_vdec_dma_alloc(ctx->vdec, &vc->bpd, GK_VC1_BPD_SIZE, false);
	if (ret)
		goto err;
	ret = gk_vdec_dma_alloc(ctx->vdec, &vc->intensity,
				sizeof(struct histb_vc1_intensity_work), false);
	if (ret)
		goto err;
	return 0;
err:
	gk_vdec_vc1_free(ctx);
	return ret;
}

void gk_vdec_vc1_free(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	if (!vc)
		return;
	gk_vc1_free_slots(ctx, vc);
	gk_vdec_dma_free(ctx->vdec, &vc->stage);
	gk_vdec_dma_free(ctx->vdec, &vc->intensity);
	gk_vdec_dma_free(ctx->vdec, &vc->bpd);
	kfree(vc);
	ctx->vc1 = NULL;
}

void gk_vdec_vc1_try_cap_fmt(struct gk_vdec_ctx *ctx,
			     struct v4l2_pix_format *pix)
{
	gk_vdec_sf_try_cap_fmt(ctx, ctx->vc1 ? &ctx->vc1->sf : NULL, pix);
}

void gk_vdec_vc1_s_cap_fmt(struct gk_vdec_ctx *ctx,
			   struct v4l2_pix_format *pix)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	gk_vdec_sf_s_cap_fmt(ctx, vc ? &vc->sf : NULL,
			     vc ? &vc->lock : NULL, pix, NULL, NULL);
}

bool gk_vdec_vc1_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h)
{
	return gk_vdec_sf_get_display_size(ctx,
					   ctx->vc1 ? &ctx->vc1->sf : NULL,
					   w, h);
}

int gk_vdec_vc1_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;
	unsigned long flags;
	int ret = 0;

	if (!vc)
		return 0;
	mutex_lock(&vc->lock);
	if (output) {
		vc->annex_l = ctx->src_fmt.pixelformat ==
			V4L2_PIX_FMT_VC1_ANNEX_L;
	} else {
		ret = gk_vdec_sf_start_cap(ctx, &vc->sf);
		if (!ret) {
			spin_lock_irqsave(&ctx->state_lock, flags);
			vc->au_paused = false;
			spin_unlock_irqrestore(&ctx->state_lock, flags);
		}
	}
	mutex_unlock(&vc->lock);
	return ret;
}

void gk_vdec_vc1_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	if (!vc)
		return;
	mutex_lock(&vc->lock);
	if (output) {
		gk_vc1_reset_state(ctx, vc);
		gk_vdec_sf_stop_out(ctx, &vc->sf);
	} else {
		gk_vc1_reset_field(vc);
		gk_vdec_sf_stop_cap(ctx, &vc->sf);
	}
	mutex_unlock(&vc->lock);
}

int gk_vdec_vc1_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;
	bool has_frame;

	if (!vc)
		return 0;
	guard(spinlock_irqsave)(&ctx->state_lock);
	has_frame = vc->out_count;
	if (vc->sf.stop == GK_STOP_DRAINING)
		has_frame |= vc->pending_disp >= 0;
	return gk_vdec_sf_job_ready_locked(ctx, &vc->sf, vc->au_paused, has_frame);
}


int gk_vdec_vc1_decoder_cmd(struct gk_vdec_ctx *ctx,
				struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	return gk_vdec_sf_decoder_cmd(ctx, vc ? &vc->sf : NULL,
				      vc ? &vc->lock : NULL, dc->cmd);
}

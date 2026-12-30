// SPDX-License-Identifier: GPL-2.0-only
/* One non-reference HEVC B picture between GK6323 V500 anchors. */
#include <linux/io.h>

#include "histb-venc-internal.h"

bool histb_venc_pair_ready(struct histb_venc_ctx *ctx)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *first;

	if (READ_ONCE(ctx->order) != HISTB_VENC_WAIT_PAIR || READ_ONCE(m2m->is_draining) ||
	    v4l2_m2m_num_src_bufs_ready(m2m) >= 2)
		return true;
	first = v4l2_m2m_next_src_buf(m2m);
	return first && histb_venc_to_src_buf(&first->vb2_buf)->force_keyframe;
}

struct vb2_v4l2_buffer *histb_venc_select_source(struct histb_venc_ctx *ctx,
						 struct vb2_v4l2_buffer *src)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct histb_venc_src_buf *first, *next;

	lockdep_assert_held(&ctx->venc->launch_lock);
	ctx->order = HISTB_VENC_IN_ORDER;
	if (ctx->needs_idr || ctx->bitrate != ctx->requested_bitrate ||
	    ctx->v500_poc + 1 >= ctx->gop_size ||
	    (ctx->frame_rc && ctx->bitrate_mode != V4L2_MPEG_VIDEO_BITRATE_MODE_CQ &&
	     (!ctx->rc_initialized || ctx->rc_dirty)))
		return src;

	first = histb_venc_to_src_buf(&src->vb2_buf);
	guard(spinlock_irqsave)(&m2m->out_q_ctx.rdy_spinlock);
	if (first->force_keyframe || v4l2_m2m_is_last_draining_src_buf(m2m, src) ||
	    list_is_last(&first->m2m.list, &m2m->out_q_ctx.rdy_queue))
		return src;
	next = list_next_entry(first, m2m.list);
	if (next->force_keyframe)
		return src;

	/* Keep both buffers owned by m2m. The delayed B now ends this pair. */
	if (v4l2_m2m_is_last_draining_src_buf(m2m, &next->m2m.vb))
		m2m->last_src_buf = src;
	list_swap(&first->m2m.list, &next->m2m.list);
	ctx->order = HISTB_VENC_AHEAD;
	return &next->m2m.vb;
}

void histb_venc_finish_order(struct histb_venc_ctx *ctx, bool done)
{
	if (!done) {
		ctx->order = HISTB_VENC_IN_ORDER;
		return;
	}
	/* Start each GOP with 8x8, 16x16 and 32x32 merge candidates. */
	if (ctx->curr_intra)
		ctx->b_merge_sizes = GENMASK(2, 0);
	else if (ctx->order == HISTB_VENC_B_INTRA)
		ctx->b_merge_sizes = BIT(2);

	/* Only anchors advance the reconstruction, TMV and PME rings. */
	if (!histb_venc_is_b(ctx))
		ctx->anchors = ctx->curr_intra ? 1 : ctx->anchors + 1;
	if (ctx->order == HISTB_VENC_AHEAD)
		ctx->order = HISTB_VENC_B;
	else if (ctx->v500_poc + 1 < ctx->gop_size)
		ctx->order = HISTB_VENC_WAIT_PAIR;
	else
		ctx->order = HISTB_VENC_IN_ORDER;
}

void histb_venc_prepare_b(struct histb_venc_ctx *ctx)
{
	struct histb_v500_memory *mem = &ctx->v500_memory;
	size_t bytes = mem->luma_size * 3 / 2;
	const u64 *a = mem->tiles;
	const u64 *b = mem->tiles + bytes;
	u64 *ref = mem->tiles + 2 * bytes;
	struct device *dev = ctx->venc->dev;
	size_t i;

	/*
	 * V500 fetches only one reference. With TMVP disabled, zero-vector
	 * bi-merge uses the rounded average of the two decoded anchors. Both
	 * are tiled identically. Compute eight lanes without cross-byte carries.
	 * Do this once: the first attempt reuses the older anchor for output.
	 */
	dma_sync_single_for_cpu(dev, mem->tile_dma, 3 * bytes, DMA_BIDIRECTIONAL);
	for (i = 0; i < bytes / sizeof(*ref); i++) {
		u64 x = a[i], y = b[i];

		ref[i] = (x | y) - (((x ^ y) & 0xfefefefefefefefeULL) >> 1);
	}
	dma_sync_single_for_device(dev, mem->tile_dma, 3 * bytes, DMA_BIDIRECTIONAL);
}

void histb_venc_program_b(struct histb_venc_ctx *ctx, u32 *image)
{
	const struct histb_v500_memory *mem = &ctx->v500_memory;
	void __iomem *mode = ctx->venc->regs + 0x1c;
	u32 fmt = readl(mode);

	image[0x26] = lower_32_bits(mem->tile_dma) + 3 * mem->luma_size;
	image[0x27] = image[0x26] + mem->luma_size;
	image[0x125] &= ~BIT(25); /* TRAIL_N */

	/* Disable fine motion search and early skip, retaining merge candidates. */
	image[7] = (image[7] & ~GENMASK(15, 8)) | (ctx->b_merge_sizes << 12);
	image[9] &= ~GENMASK(3, 0);
	image[0x14] = 0x10001;
	image[0x7a] = 0;
	image[0x7e] &= ~BIT(16);
	image[0x104] &= ~BIT(1);
	if (ctx->order == HISTB_VENC_B_INTRA) {
		image[0x91] = 0;
		image[0x92] = ctx->refresh.units;
	}
	writel((fmt & ~(BIT(17) | GENMASK(11, 10))) | BIT(11), mode);
}

bool histb_venc_explicit_motion(void __iomem *regs)
{
	/* Selected FME units at 8x8, 16x16 and 32x32 granularity. */
	return (readl(regs + 0x3ad4) | readl(regs + 0x3af4) |
		readl(regs + 0x3b10)) & GENMASK(18, 0);
}

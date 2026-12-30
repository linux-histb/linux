// SPDX-License-Identifier: GPL-2.0-only
/* HiSTB encoded stream layout and V4L2 CAPTURE delivery. */
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>

#include <media/videobuf2-dma-contig.h>

#include "histb-venc-internal.h"
#include "histb-venc-v500-syntax.h"

/*
 * Factory DDR list mode uses whole macroblock rows with at most four
 * output slots. Zero rows means no split, including a limit that fits
 * the complete picture. MAX_MB counts codec-native blocks, as in
 * Wave5: 16x16 macroblocks for H.264 and 32x32 CTUs for HEVC.
 */
int histb_venc_v500_setup_picture(struct histb_venc_ctx *ctx)
{
	u32 format = ctx->dst.pix.pixelformat;
	unsigned int block = format == V4L2_PIX_FMT_HEVC ? 32 : 16;
	unsigned int width, height, rows;

	width = DIV_ROUND_UP(ctx->crop.width, block);
	height = DIV_ROUND_UP(ctx->crop.height, block);
	if (!width || !height)
		return -EINVAL;
	ctx->refresh.units = width * height;
	if (ctx->refresh.period > ctx->refresh.units)
		return -ERANGE;
	if (!ctx->refresh.period && ctx->refresh.mb) {
		if (format != V4L2_PIX_FMT_H264)
			return -EINVAL;
		if (ctx->refresh.mb > ctx->refresh.units)
			return -ERANGE;
	}

	ctx->split_rows = 0;
	ctx->capture_slices = 0;
	if (ctx->slice_mode == V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_SINGLE)
		return ctx->slice_output ? -EINVAL : 0;
	if (ctx->slice_mode != V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB ||
	    (format != V4L2_PIX_FMT_H264 && format != V4L2_PIX_FMT_HEVC))
		return -EINVAL;

	rows = ctx->slice_max_mb / width;
	if (!rows || DIV_ROUND_UP(height, rows) > HISTB_V500_STREAM_SLOTS)
		return -ERANGE;

	if (rows >= height)
		return ctx->slice_output ? -EINVAL : 0;

	ctx->split_rows = rows;
	if (ctx->slice_output)
		ctx->capture_slices = DIV_ROUND_UP(height, rows);
	return 0;
}

int histb_venc_dst_plane_dma(struct histb_venc_dev *venc, struct vb2_buffer *vb,
			     dma_addr_t *dma, unsigned int *size)
{
	size_t offset = vb->planes[0].data_offset;
	size_t plane_size = vb2_plane_size(vb, 0);
	dma_addr_t base;

	if (offset > plane_size || plane_size - offset <=
	    HISTB_VENC_STREAM_META_SIZE)
		return -EINVAL;
	base = vb2_dma_contig_plane_dma_addr(vb, 0);
	*dma = base + offset;
	*size = plane_size - offset;
	if (*dma < base || *dma + *size - 1 < *dma ||
	    upper_32_bits(*dma) ||
	    upper_32_bits(*dma + *size - 1) ||
	    !IS_ALIGNED(*dma, HISTB_VENC_STREAM_ALIGN))
		return -EINVAL;
	if (!venc->backend->v500_layout &&
	    !histb_media_smmu_dma_range_valid(*dma, *size))
		return -ERANGE;
	if (venc->backend->gk6323 &&
	    (!*dma || (u64)*dma + *size > SZ_2G))
		return -ERANGE;

	return 0;
}

int histb_venc_v500_set_streams(struct histb_venc_ctx *ctx, struct histb_v500_config *config)
{
	const struct histb_venc_v500_job *job = &ctx->v500_job;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct v4l2_m2m_buffer *buf;
	unsigned int i = 0;

	if (!ctx->capture_slices) {
		for (i = 0; i < job->slots; i++) {
			config->buffer.stream[i] = lower_32_bits(job->dst_dma) +
				HISTB_VENC_STREAM_META_SIZE + i * job->slot_size;
			config->buffer.stream_size[i] = job->slot_size;
		}
		return 0;
	}

	/* Snapshot the reserved queue prefix. Each slot is returned independently. */
	guard(spinlock_irqsave)(&m2m->cap_q_ctx.rdy_spinlock);
	v4l2_m2m_for_each_dst_buf(m2m, buf) {
		unsigned int size, j;
		dma_addr_t dma;
		int ret;

		ret = histb_venc_dst_plane_dma(ctx->venc, &buf->vb.vb2_buf, &dma, &size);
		if (ret)
			return ret;
		if (size < job->slot_size + HISTB_VENC_STREAM_META_SIZE)
			return -ENOSPC;
		for (j = 0; j < i; j++) {
			u32 earlier = config->buffer.stream[j] - HISTB_VENC_STREAM_META_SIZE;

			if (dma < earlier + ctx->dst.pix.sizeimage &&
			    earlier < dma + ctx->dst.pix.sizeimage)
				return -EINVAL;
		}
		config->buffer.stream[i] = lower_32_bits(dma) + HISTB_VENC_STREAM_META_SIZE;
		config->buffer.stream_size[i] = job->slot_size;
		if (++i == ctx->capture_slices)
			return 0;
	}
	return -ENOBUFS;
}

static int histb_venc_v500_length(struct histb_venc_ctx *ctx, unsigned int slot, bool *last)
{
	void __iomem *regs = ctx->venc->regs + slot * HISTB_V500_STREAM_ENTRY_SIZE;
	u32 len = readl(regs + HISTB_V500_STREAM_LENGTH) & HISTB_V500_STREAM_LENGTH_MASK;
	u32 tail = readl(regs + HISTB_V500_STREAM_TAIL);
	u32 padding = tail & HISTB_V500_STREAM_PAD_MASK;

	if (len > ctx->v500_job.slot_size || len <= padding)
		return -EIO;
	*last = tail & HISTB_V500_STREAM_LAST;
	return len - padding;
}

static int histb_venc_v500_headers(struct histb_venc_ctx *ctx, u8 *headers, size_t *bytes)
{
	size_t size = HISTB_VENC_V500_HEVC_PS_MAX_BYTES;
	int sps, pps;

	if (!ctx->curr_intra || ctx->v500_job.slice_index)
		return 0;
	if (ctx->dst.pix.pixelformat == V4L2_PIX_FMT_HEVC)
		return histb_venc_v500_hevc_parameter_sets(ctx->crop.width, ctx->crop.height,
							   ctx->bitrate, ctx->b_frames,
							   headers, size, bytes);

	sps = histb_venc_build_sps(ctx, headers, size);
	if (sps < 0)
		return sps;
	pps = histb_venc_build_pps(ctx, headers + sps, size - sps);
	if (pps < 0)
		return pps;
	*bytes = sps + pps;
	return 0;
}

static int histb_venc_collect_v500(struct histb_venc_ctx *ctx, struct vb2_v4l2_buffer *dst,
				   u8 *cpu)
{
	const struct histb_venc_v500_job *job = &ctx->v500_job;
	struct vb2_buffer *vb = &dst->vb2_buf;
	unsigned int offset = vb->planes[0].data_offset;
	u8 headers[HISTB_VENC_V500_HEVC_PS_MAX_BYTES];
	u8 *src = cpu + HISTB_VENC_STREAM_META_SIZE;
	bool last = false;
	size_t prefix = 0;
	unsigned int lengths[HISTB_V500_STREAM_SLOTS], count, i;
	int len, ret;

	ret = histb_venc_v500_headers(ctx, headers, &prefix);
	if (ret)
		return ret;

	if (ctx->capture_slices) {
		len = histb_venc_v500_length(ctx, job->slice_index, &last);
		if (len < 0 || last != (job->slice_index + 1 == ctx->capture_slices))
			return -EIO;
		/* The prefix fits in the reserved headroom. Keep the slice in place. */
		BUILD_BUG_ON(sizeof(headers) > HISTB_VENC_STREAM_META_SIZE);
		memcpy(src - prefix, headers, prefix);
		vb->planes[0].data_offset = offset + HISTB_VENC_STREAM_META_SIZE - prefix;
		vb2_set_plane_payload(vb, 0, offset + HISTB_VENC_STREAM_META_SIZE + len);
		return 0;
	}

	/* Validate the list through LAST before compacting the first slot. */
	for (count = 0; count < job->slots && !last; count++) {
		len = histb_venc_v500_length(ctx, count, &last);
		if (len < 0)
			return len;
		lengths[count] = len;
	}
	if (!last)
		return -EIO;

	memcpy(cpu, headers, prefix);
	for (i = 0; i < count; i++) {
		memmove(cpu + prefix, src, lengths[i]);
		prefix += lengths[i];
		src += job->slot_size;
	}
	vb2_set_plane_payload(vb, 0, offset + prefix);
	return 0;
}

static int histb_venc_collect_stream_cpu(struct histb_venc_ctx *ctx,
					 struct vb2_v4l2_buffer *dst)
{
	struct histb_venc_dev *venc = ctx->venc;
	struct histb_venc_stream_desc *desc;
	dma_addr_t dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0) +
			  dst->vb2_buf.planes[0].data_offset;
	void *cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
	size_t offset = dst->vb2_buf.planes[0].data_offset;
	unsigned int size;
	unsigned int packet_len, invalid, payload, prefix, total, collected;
	u8 *src_ptr, *dst_ptr;
	bool done;
	bool intra = ctx->curr_intra;
	int sps_len, pps_len;
	u8 sps[HISTB_VENC_HEADER_MAX], pps[HISTB_VENC_HEADER_MAX];

	if (!cpu || offset > vb2_plane_size(&dst->vb2_buf, 0))
		return -EFAULT;
	size = vb2_plane_size(&dst->vb2_buf, 0) - offset;
	if (dma < vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0))
		return -EFAULT;
	cpu += offset;

	if (!venc->rmem && dst->vb2_buf.memory != VB2_MEMORY_DMABUF)
		dma_sync_single_for_cpu(venc->dev, dma, size, DMA_BIDIRECTIONAL);
	if (venc->backend->v500_layout)
		return histb_venc_collect_v500(ctx, dst, cpu);

	if (intra) {
		sps_len = histb_venc_build_sps(ctx, sps, sizeof(sps));
		pps_len = histb_venc_build_pps(ctx, pps, sizeof(pps));
		if (sps_len < 0 || pps_len < 0)
			return -EINVAL;
		prefix = sps_len + pps_len;
	} else {
		sps_len = 0;
		pps_len = 0;
		prefix = 0;
	}

	src_ptr = cpu + HISTB_VENC_STREAM_META_SIZE;
	dst_ptr = cpu + prefix;
	collected = 0;
	done = false;

	while (!done && src_ptr + HISTB_VENC_STREAM_DESC_SIZE <= (u8 *)cpu + size) {
		desc = (struct histb_venc_stream_desc *)src_ptr;
		packet_len = le32_to_cpu(desc->packet_len);
		invalid = le32_to_cpu(desc->invalid_bytes);

		if (packet_len < HISTB_VENC_STREAM_DESC_SIZE ||
		    packet_len > size - (src_ptr - (u8 *)cpu) ||
		    invalid > packet_len - HISTB_VENC_STREAM_DESC_SIZE ||
		    desc->type != (intra ? 5 : 1))
			return -EIO;

		payload = packet_len - HISTB_VENC_STREAM_DESC_SIZE - invalid;
		if (prefix + collected + payload > size)
			return -ENOSPC;

		/* Compaction can overwrite this descriptor's last-slice flag. */
		done = desc->last_slice;
		memmove(dst_ptr + collected,
			src_ptr + HISTB_VENC_STREAM_DESC_SIZE,
			payload);
		collected += payload;

		src_ptr += packet_len;
	}

	if (!done)
		return -EIO;

	total = prefix + collected;
	if (intra) {
		memcpy(cpu, sps, sps_len);
		memcpy(cpu + sps_len, pps, pps_len);
	}
	vb2_set_plane_payload(&dst->vb2_buf, 0, offset + total);

	return 0;
}

int histb_venc_collect_stream(struct histb_venc_ctx *ctx, struct vb2_v4l2_buffer *dst)
{
	struct dma_buf *dbuf = dst->vb2_buf.planes[0].dbuf;
	int ret, end_ret;

	if (dbuf) {
		ret = dma_buf_begin_cpu_access(dbuf, DMA_BIDIRECTIONAL);
		if (ret)
			return ret;
	}
	ret = histb_venc_collect_stream_cpu(ctx, dst);
	if (dbuf) {
		end_ret = dma_buf_end_cpu_access(dbuf, DMA_BIDIRECTIONAL);
		if (!ret)
			ret = end_ret;
	}
	return ret;
}

void histb_venc_capture_metadata(struct histb_venc_ctx *ctx, struct vb2_v4l2_buffer *src,
				 struct vb2_v4l2_buffer *dst, enum vb2_buffer_state state)
{
	dst->sequence = ctx->dst.sequence++;
	v4l2_m2m_buf_copy_metadata(src, dst, false);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
	if (state != VB2_BUF_STATE_DONE)
		return;
	if (histb_venc_is_b(ctx))
		dst->flags |= V4L2_BUF_FLAG_BFRAME;
	else
		dst->flags |= ctx->curr_intra ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
}

int histb_venc_slice_done(struct histb_venc_ctx *ctx)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	int ret;

	ret = histb_venc_collect_stream(ctx, dst);
	if (ret)
		return ret;
	ctx->v500_job.slice_index++;
	ctx->v500_job.slice_bytes += vb2_get_plane_payload(&dst->vb2_buf, 0) -
				     dst->vb2_buf.planes[0].data_offset;
	histb_venc_capture_metadata(ctx, src, dst, VB2_BUF_STATE_DONE);
	v4l2_m2m_dst_buf_remove(m2m);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	return 0;
}

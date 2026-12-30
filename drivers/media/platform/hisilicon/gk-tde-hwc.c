// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C TDE HWC multi-layer composition and AR+GB scanout encoder.
 */
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <media/gk-tde-scanout.h>

#include "gk-tde-hwc-clip.h"
#include "gk-tde-hwc-yuv-coeff.h"
#include "gk-tde-internal.h"

struct tde_hwc_job {
	const u8 *src;
	size_t src_size;
	u8 *dst;
	size_t dst_size;
	u32 width;
	u32 height;
	u32 pitch;
	u32 background;
	unsigned int count;
	const bool *aborting;
	bool compressed;
	bool opaque;
};

struct tde_hwc_layer_record {
	__le32 type;
	__le32 offset;
	__le32 pitch;
	__le32 surface_width;
	__le32 surface_height;
	__le32 src_x;
	__le32 src_y;
	__le32 width;
	__le32 height;
	__le32 dst_x;
	__le32 dst_y;
	__le32 color;
};

struct tde_hwc_packet {
	__le32 version;
	__le32 count;
	__le32 reserved[2];
	struct tde_hwc_layer_record layers[GK_HWC_LAYERS];
};

struct tde_hwc_layer_record_v2 {
	struct tde_hwc_layer_record layer;
	__le32 source_rect_height;
	__le32 clip_mode;
	__le32 clip_x;
	__le32 clip_y;
	__le32 clip_width;
	__le32 clip_height;
};

struct tde_hwc_packet_v2 {
	__le32 version;
	__le32 count;
	__le32 reserved[2];
	struct tde_hwc_layer_record_v2 layers[GK_HWC_LAYERS];
};

struct tde_hwc_layer_record_v3 {
	struct tde_hwc_layer_record_v2 layer;
	__le32 chroma_offset;
	__le32 chroma_pitch;
};

struct tde_hwc_packet_v3 {
	__le32 version;
	__le32 count;
	__le32 reserved[2];
	struct tde_hwc_layer_record_v3 layers[GK_HWC_LAYERS];
};

struct tde_hwc_layer_record_v4 {
	struct tde_hwc_layer_record_v3 layer;
	__le32 source_rect_width;
	__le32 reserved;
};

struct tde_hwc_packet_v4 {
	__le32 version;
	__le32 count;
	__le32 reserved[2];
	struct tde_hwc_layer_record_v4 layers[GK_HWC_LAYERS];
};

struct tde_hwc_packet_v5 {
	__le32 version;		/* 5 */
	__le32 count;		/* 1..GK_HWC_V5_LAYERS (14) */
	__le32 flags;
	__le32 reserved;
	__le32 out_clip_x;
	__le32 out_clip_y;
	__le32 out_clip_w;
	__le32 out_clip_h;
	struct tde_hwc_layer_record_v4 layers[GK_HWC_V5_LAYERS];
};

union tde_hwc_any_packet {
	struct tde_hwc_packet v1;
	struct tde_hwc_packet_v2 v2;
	struct tde_hwc_packet_v3 v3;
	struct tde_hwc_packet_v4 v4;
	struct tde_hwc_packet_v5 v5;
};

static_assert(sizeof(struct tde_hwc_packet) == GK_HWC_PACKET_BYTES);
static_assert(sizeof(struct tde_hwc_packet_v2) == GK_HWC_PACKET_V2_BYTES);
static_assert(sizeof(struct tde_hwc_packet_v3) == GK_HWC_PACKET_V3_BYTES);
static_assert(sizeof(struct tde_hwc_packet_v4) == GK_HWC_PACKET_V4_BYTES);
static_assert(sizeof(struct tde_hwc_packet_v5) == GK_HWC_PACKET_V5_BYTES);

unsigned int tde_hwc_layers(const struct gk_tde_ctx *ctx)
{
	const struct v4l2_pix_format *in = &ctx->output;
	const struct v4l2_pix_format *out = &ctx->capture;
	struct gk_tde_hwc_layout layout;
	unsigned int count;

	if (in->width != out->width || !out->height || out->height > GK_HWC_HEIGHT ||
	    in->height % out->height || in->bytesperline != in->width * 4 ||
	    in->sizeimage != in->bytesperline * in->height)
		return 0;
	if (out->pixelformat == TDE_PIX_FMT_HWC_COMPRESSED) {
		if (!gk_tde_hwc_compression_layout(out->width, out->height, &layout) ||
		    out->sizeimage != layout.total_bytes)
			return 0;
	} else if (out->pixelformat != V4L2_PIX_FMT_ABGR32) {
		return 0;
	}
	count = in->height / out->height;
	if (count > GK_HWC_LAYERS)
		return 0;
	if (count == GK_HWC_LAYERS && (out->width < 32 || out->height < 32))
		return 0;
	return count;
}

static int tde_hwc_submit(struct gk_tde_dev *tde, const bool *aborting,
			  dma_addr_t head, u8 *output, size_t bytes, void *dst)
{
	int ret;

	memset(output - TDE_DMA_GUARD, 0xa5, TDE_DMA_GUARD);
	memset(output, 0, bytes);
	memset(output + bytes, 0xa5, TDE_DMA_GUARD);

	/* The common Linux engine setup uses global SMMU bypass. */
	ret = tde_execute(tde, aborting, true, head);
	if (ret)
		return ret;

	dma_rmb();
	if (memchr_inv(output - TDE_DMA_GUARD, 0xa5, TDE_DMA_GUARD) ||
	    memchr_inv(output + bytes, 0xa5, TDE_DMA_GUARD))
		return -EOVERFLOW;

	memcpy(dst, output, bytes);
	return 0;
}

static int tde_hwc_render(struct gk_tde_dev *tde, const struct tde_hwc_job *job)
{
	struct gk_tde_hwc_layer layers[GK_HWC_LAYERS];
	struct gk_tde_hwc_layout layout;
	unsigned int row_bytes, stride, rows, stripes = 0;
	size_t list_bytes, layer_bytes, input_bytes, output_bytes, pixels, back;
	dma_addr_t head, dest;
	u8 *bounce, *input;
	unsigned int i;
	int ret;

	lockdep_assert_held(&tde->hw_lock);
	if (!job->src || !job->dst ||
	    !job->width || job->width > GK_HWC_WIDTH ||
	    !job->height || job->height > GK_HWC_HEIGHT ||
	    !job->count || job->count > GK_HWC_LAYERS ||
	    (job->count == GK_HWC_LAYERS && (job->width < 32 || job->height < 32)))
		return -EINVAL;

	row_bytes = job->width * 4;
	stride = ALIGN(row_bytes, 16);
	rows = job->height * job->count;
	if (job->pitch < row_bytes || job->src_size < row_bytes ||
	    rows - 1 > (job->src_size - row_bytes) / job->pitch)
		return -EINVAL;

	layer_bytes = (size_t)stride * job->height;
	input_bytes = layer_bytes * job->count;
	output_bytes = layer_bytes;
	if (job->compressed) {
		if (!gk_tde_hwc_compression_layout(job->width, job->height, &layout))
			return -EINVAL;
		output_bytes = layout.total_bytes;
		stripes = DIV_ROUND_UP(job->width, GK_HWC_COMP_STRIPE);
	}
	if (job->dst_size < output_bytes)
		return -EINVAL;

	list_bytes = stripes * TDE_NODE_SIZE;
	pixels = list_bytes + input_bytes + TDE_DMA_GUARD;
	if (job->compressed)
		pixels = ALIGN(pixels, GK_HWC_COMP_ALIGNMENT);
	back = pixels + output_bytes;
	/* Retain the entire private allocation if hardware reset fails. */
	ret = tde_bounce_alloc(tde, back + TDE_DMA_GUARD);
	if (ret)
		return ret;
	bounce = tde->bounce;
	dest = tde->bounce_dma + pixels;
	if (job->compressed && !IS_ALIGNED(dest, GK_HWC_COMP_ALIGNMENT)) {
		ret = -ERANGE;
		goto free_bounce;
	}

	input = bounce + list_bytes;
	if (!job->opaque && job->pitch == stride && stride == row_bytes) {
		memcpy(input, job->src, input_bytes);
	} else {
		for (i = 0; i < rows; i++) {
			u8 *row = input + (size_t)i * stride;
			unsigned int alpha;

			memcpy(row, job->src + (size_t)i * job->pitch, row_bytes);
			memset(row + row_bytes, 0, stride - row_bytes);
			if (job->opaque) {
				for (alpha = 3; alpha < row_bytes; alpha += 4)
					row[alpha] = 0xff;
			}
		}
	}
	for (i = 0; i < job->count; i++) {
		layers[i] = (struct gk_tde_hwc_layer) {
			.address = lower_32_bits(tde->bounce_dma + list_bytes + i * layer_bytes),
			.stride = stride,
			.width = job->width,
			.height = job->height,
		};
	}
	if (job->compressed) {
		head = tde->bounce_dma;
		memset(bounce, 0, list_bytes);
		for (i = 0; i < stripes; i++) {
			__le32 *node = (__le32 *)(bounce + i * TDE_NODE_SIZE);
			dma_addr_t next_dma = head + (i + 1) * TDE_NODE_SIZE;
			u32 next = i + 1 < stripes ? lower_32_bits(next_dma) : 0;

			gk_tde_hwc_compressed_stripe(node, layers, job->count, &layout,
						     lower_32_bits(dest), i * GK_HWC_COMP_STRIPE,
						     next, job->background);
		}
	} else {
		head = tde->node_dma;
		memset(tde->node, 0, TDE_NODE_SIZE);
		gk_tde_hwc_packed(tde->node, layers, job->count, lower_32_bits(dest), stride,
				  job->width, job->height, job->background);
	}
	ret = tde_hwc_submit(tde, job->aborting, head, bounce + pixels, output_bytes, job->dst);
free_bounce:
	tde_bounce_free(tde);
	return ret;
}

int tde_hwc_blit(struct gk_tde_ctx *ctx, struct vb2_buffer *src,
		 struct vb2_buffer *dst, unsigned int count)
{
	const struct tde_hwc_job job = {
		.src = vb2_plane_vaddr(src, 0),
		.src_size = ctx->output.sizeimage,
		.dst = vb2_plane_vaddr(dst, 0),
		.dst_size = ctx->capture.sizeimage,
		.width = ctx->capture.width,
		.height = ctx->capture.height,
		.pitch = ctx->output.bytesperline,
		.background = 0xff000000 | v4l2_ctrl_g_ctrl(ctx->background),
		.count = count,
		.aborting = &ctx->aborting,
		.compressed = ctx->capture.pixelformat == TDE_PIX_FMT_HWC_COMPRESSED,
	};

	return tde_hwc_render(ctx->tde, &job);
}

int gk_tde_compress_scanout(struct device *consumer,
			    const struct gk_tde_scanout_job *job)
{
	struct tde_hwc_job render;
	struct gk_tde_dev *tde;
	struct device *dev;
	int ret = -ENODEV;

	if (!consumer || !of_device_is_compatible(consumer->of_node, "goke,gk6323v100c-vdp"))
		return -ENODEV;
	if (!job || job->width < 32 || job->width > 1920 || (job->width & 1) ||
	    job->height < 32 || job->height > 1080)
		return -EINVAL;

	render = (struct tde_hwc_job) {
		.src = job->src,
		.src_size = job->src_size,
		.dst = job->dst,
		.dst_size = job->dst_size,
		.width = job->width,
		.height = job->height,
		.pitch = job->pitch,
		.background = 0xff000000,
		.count = 1,
		.compressed = true,
		.opaque = true,
	};
	dev = tde_get_engine(consumer);
	if (!dev)
		return -ENODEV;
	device_lock(dev);
	if (dev->driver != &gk_tde_driver.driver)
		goto unlock_dev;
	tde = dev_get_drvdata(dev);
	if (!tde)
		goto unlock_dev;
	ret = tde_hw_get(tde, NULL);
	if (ret)
		goto unlock_dev;
	ret = tde_hwc_render(tde, &render);
	tde_hw_put(tde);
unlock_dev:
	device_unlock(dev);
	put_device(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(gk_tde_compress_scanout);

bool tde_hwc_yuv_cap_fmt(u32 fourcc, u32 *code, bool *swap,
			 u32 *hsub, u32 *vsub)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_NV21:
		*code = 0x33; *swap = false; *hsub = 2; *vsub = 2;
		return true;
	case V4L2_PIX_FMT_NV12:
		*code = 0x33; *swap = true; *hsub = 2; *vsub = 2;
		return true;
	case V4L2_PIX_FMT_NV16:
		*code = 0x31; *swap = true; *hsub = 2; *vsub = 1;
		return true;
	case V4L2_PIX_FMT_NV24:
		*code = 0x34; *swap = true; *hsub = 1; *vsub = 1;
		return true;
	default:
		return false;
	}
}

bool tde_is_hwc_yuv_cap(u32 fourcc)
{
	u32 code, hsub, vsub;
	bool swap;

	return tde_hwc_yuv_cap_fmt(fourcc, &code, &swap, &hsub, &vsub);
}

bool tde_hwc_positioned_format(const struct gk_tde_ctx *ctx)
{
	const struct v4l2_pix_format *in = &ctx->output;
	const struct v4l2_pix_format *out = &ctx->capture;
	u32 code, hsub, vsub;
	bool swap;

	if (in->width != out->width || in->height != out->height ||
	    out->height > GK_HWC_HEIGHT || out->width > GK_HWC_WIDTH)
		return false;
	if (out->pixelformat == V4L2_PIX_FMT_ABGR32)
		return out->bytesperline == out->width * 4 &&
		       out->sizeimage == out->bytesperline * out->height;
	if (tde_hwc_yuv_cap_fmt(out->pixelformat, &code, &swap, &hsub, &vsub))
		return !(out->width & 1) && !(out->height & 1);
	return false;
}

bool tde_hwc_plane_fits(u32 offset, u32 pitch, u32 row_bytes, u32 rows,
			size_t metadata_bytes, size_t bytes)
{
	return rows && offset >= metadata_bytes && IS_ALIGNED(offset, 4) &&
	       pitch >= row_bytes && pitch <= GK_HWC_MAX_PITCH && IS_ALIGNED(pitch, 16) &&
	       (u64)offset + (u64)(rows - 1) * pitch + row_bytes <= bytes;
}

static bool tde_hwc_decode_layer(const struct tde_hwc_layer_record *record,
				 const struct tde_hwc_layer_record_v2 *extension,
				 const struct tde_hwc_layer_record_v3 *planes,
				 const struct tde_hwc_layer_record_v4 *scaling,
				 const struct v4l2_pix_format *out,
				 size_t metadata_bytes, size_t bytes,
				 struct gk_tde_hwc_layer *layer, bool *has_large_source)
{
	u32 left = le32_to_cpu(record->dst_x);
	u32 top = le32_to_cpu(record->dst_y);
	u32 width = le32_to_cpu(record->width);
	u32 dst_height = le32_to_cpu(record->height);
	u32 source_width = le32_to_cpu(record->surface_width);
	u32 source_height = le32_to_cpu(record->surface_height);
	u32 x = le32_to_cpu(record->src_x);
	u32 y = le32_to_cpu(record->src_y);
	u32 stride = le32_to_cpu(record->pitch);
	u32 offset = le32_to_cpu(record->offset);
	u32 type = le32_to_cpu(record->type);
	const struct gk_tde_hwc_yuv_format *yuv = planes ? gk_tde_hwc_yuv_format(type) : NULL;
	u32 chroma = planes ? le32_to_cpu(planes->chroma_offset) : 0;
	u32 chroma_stride = planes ? le32_to_cpu(planes->chroma_pitch) : 0;
	u32 clip_mode = extension ? le32_to_cpu(extension->clip_mode) : 0;
	u32 scale_width = scaling ? le32_to_cpu(scaling->source_rect_width) : 0;
	u32 source_rect_width = scale_width ? scale_width : width;
	u32 source_rect_height = dst_height;
	u32 row_step = 1;
	struct gk_tde_hwc_clip clip = {};
	u32 bpp = yuv ? (yuv->packed ? 2 : 1) : 4;
	bool semiplanar = yuv && !yuv->packed;

	if (!gk_tde_hwc_rect_fits(left, top, width, dst_height, out->width, out->height) ||
	    clip_mode > 1 || (type > 1 && !yuv) || (!semiplanar && (chroma || chroma_stride)) ||
	    (scaling && scaling->reserved) || (scale_width && (!yuv || clip_mode)))
		return false;

	if (extension)
		source_rect_height = le32_to_cpu(extension->source_rect_height);
	if (clip_mode) {
		clip = (struct gk_tde_hwc_clip) {
			.x = (s32)le32_to_cpu(extension->clip_x),
			.y = (s32)le32_to_cpu(extension->clip_y),
			.width = le32_to_cpu(extension->clip_width),
			.height = le32_to_cpu(extension->clip_height),
		};
	}

	*layer = (struct gk_tde_hwc_layer) {
		.stride = stride,
		.chroma_stride = chroma_stride,
		.width = source_rect_width,
		.height = type == 1 ? dst_height : source_rect_height,
		.output_width = scale_width ? width : 0,
		.output_height = scale_width ? dst_height : 0,
		.left = left,
		.top = top,
		.video_format = yuv ? yuv->code : 0,
		.solid = type == 1,
		.swap_chroma = semiplanar && (type & 1),
		.packed_yuv = yuv && yuv->packed,
	};
	if (layer->solid) {
		if (offset || stride || source_width || source_height || x || y ||
		    (extension && source_rect_height))
			return false;
		layer->color = le32_to_cpu(record->color);
	} else if (record->color || source_width > GK_HWC_WIDTH || source_height > GK_HWC_HEIGHT ||
		   (!scale_width && source_rect_height > dst_height) ||
		   !gk_tde_hwc_rect_fits(x, y, source_rect_width, source_rect_height,
					 source_width, source_height) ||
		   !tde_hwc_plane_fits(offset, stride, source_width * bpp,
				       source_height, metadata_bytes, bytes)) {
		return false;
	}

	if (yuv && (source_rect_width < 32 || source_rect_height < 32))
		return false;
	/* Factory admission counts original fetch sizes before clip projection. */
	*has_large_source |= yuv || gk_tde_hwc_large_rgb(layer);
	if (clip_mode && !gk_tde_hwc_clip_layer(layer, &clip, dst_height, &x, &y))
		return false;
	if (yuv) {
		if (!IS_ALIGNED(offset, 16))
			return false;
		if (semiplanar) {
			u32 chroma_width = 2 * DIV_ROUND_UP(source_width, yuv->hsub);
			u32 chroma_rows = DIV_ROUND_UP(source_height, yuv->vsub);

			if (!IS_ALIGNED(chroma, 16) ||
			    !tde_hwc_plane_fits(chroma, chroma_stride, chroma_width, chroma_rows,
						metadata_bytes, bytes))
				return false;
		}
		row_step = gk_tde_hwc_yuv_geometry(layer, yuv, &x, &y);
		if (!row_step)
			return false;
		if (semiplanar)
			layer->chroma_address = chroma + y / yuv->vsub * layer->chroma_stride +
						x / yuv->hsub * 2;
	}
	if (!layer->solid) {
		if (!gk_tde_hwc_rect_fits(x, y, layer->width, layer->height,
					  source_width, DIV_ROUND_UP(source_height, row_step)))
			return false;
		layer->address = offset + y * layer->stride + x * bpp;
	}
	return true;
}

static int tde_hwc_run_pass(struct gk_tde_dev *tde, const bool *aborting,
			    const struct gk_tde_hwc_layer *layers, unsigned int count,
			    dma_addr_t bounce_dma, u8 *bounce, size_t list_offset,
			    u32 dst_dma, u32 dst_stride, u32 dst_w, u32 dst_h,
			    u32 dst_fourcc, u32 bg, u32 v5_flags,
			    const struct gk_tde_hwc_clip *out_clip)
{
	const struct gk_tde_hwc_layer *video = NULL;
	unsigned int slots[GK_HWC_LAYERS];
	unsigned int i, stripes = 0;
	u32 yuv_code = 0, yuv_hsub = 1, yuv_vsub = 1;
	bool yuv_swap = false, is_yuv_out;
	dma_addr_t head;

	for (i = 0; i < count; i++) {
		if (layers[i].video_format) {
			if (video)
				return -EINVAL;
			video = &layers[i];
		}
	}
	if (!gk_tde_hwc_assign_slots(layers, count, slots))
		return -EINVAL;

	is_yuv_out = tde_hwc_yuv_cap_fmt(dst_fourcc, &yuv_code, &yuv_swap,
					 &yuv_hsub, &yuv_vsub);
	memset(tde->node, 0, TDE_NODE_SIZE);
	gk_tde_hwc_build(tde->node, layers, slots, count, dst_dma,
			 dst_stride, dst_w, dst_h, bg);
	if (is_yuv_out) {
		u32 c_stride = tde_chroma_stride(dst_stride, yuv_hsub);
		u32 y_bytes = dst_stride * dst_h;

		gk_tde_hwc_set_yuv_output(tde->node, dst_dma, dst_dma + y_bytes,
					  dst_stride, c_stride, yuv_code, yuv_swap);
	}
	if (v5_flags & GK_HWC_V5_FLAG_OUT_CLIP)
		gk_tde_hwc_set_out_clip(tde->node, out_clip->x, out_clip->y,
					out_clip->width, out_clip->height,
					!!(v5_flags & GK_HWC_V5_FLAG_OUT_CLIP_OUTSIDE));

	head = tde->node_dma;
	if (video) {
		struct gk_tde_hwc_scale scale = gk_tde_hwc_yuv_ratios(video);
		unsigned int hbank = gk_tde_hwc_coeff_bank(scale.horizontal, GK_HWC_HUNITY);
		unsigned int vbank = gk_tde_hwc_coeff_bank(scale.vertical, GK_HWC_VUNITY);
		size_t horizontal, vertical;
		__le32 *hcoef, *vcoef, *prev_node = NULL;

		stripes = DIV_ROUND_UP(dst_w, GK_HWC_YUV_STRIPE);
		horizontal = list_offset + stripes * TDE_NODE_SIZE;
		vertical = horizontal + GK_HWC_HCOEF_BYTES;
		hcoef = (__le32 *)(bounce + horizontal);
		vcoef = (__le32 *)(bounce + vertical);

		for (i = 0; i < ARRAY_SIZE(gk_tde_hwc_horizontal[hbank]); i++)
			hcoef[i] = cpu_to_le32(gk_tde_hwc_horizontal[hbank][i]);
		for (i = 0; i < ARRAY_SIZE(gk_tde_hwc_vertical[vbank]); i++)
			vcoef[i] = cpu_to_le32(gk_tde_hwc_vertical[vbank][i]);
		gk_tde_hwc_yuv_scaler(tde->node, video, &scale,
				      lower_32_bits(bounce_dma + horizontal),
				      lower_32_bits(bounce_dma + vertical));

		head = 0;
		for (i = 0; i < stripes; i++) {
			dma_addr_t node_dma = bounce_dma + list_offset +
					      i * TDE_NODE_SIZE;
			__le32 *node = (__le32 *)(bounce + list_offset +
						  i * TDE_NODE_SIZE);
			u32 first = i * GK_HWC_YUV_STRIPE;
			u32 width = min_t(u32, dst_w - first,
					  GK_HWC_YUV_STRIPE);

			memcpy(node, tde->node, TDE_NODE_SIZE);
			gk_tde_hwc_yuv_stripe(node, first, width, 0);
			gk_tde_hwc_project_out_clip(node, first, width);
			if (!gk_tde_hwc_yuv_fetch_fits(node, video->width))
				return -EINVAL;
			if (!(le32_to_cpu(node[0x1c0 / 4]) & (1U << 31)))
				continue;
			if (!head)
				head = node_dma;
			if (prev_node)
				prev_node[0x4fc / 4] =
					cpu_to_le32(lower_32_bits(node_dma));
			prev_node = node;
		}
		if (!head)
			return 0;
	}
	return tde_execute(tde, aborting, true, head);
}

struct tde_hwc_parsed {
	struct gk_tde_hwc_layer layers[GK_HWC_V5_LAYERS];
	struct gk_tde_hwc_clip out_clip;
	size_t metadata_bytes;
	unsigned int count;
	u32 v5_flags;
	bool multipass;
};

static int tde_hwc_parse_packet(const union tde_hwc_any_packet *packet,
				const struct v4l2_pix_format *out,
				size_t bytes, struct tde_hwc_parsed *parsed)
{
	unsigned int version = le32_to_cpu(packet->v1.version);
	unsigned int count = le32_to_cpu(packet->v1.count);
	unsigned int max_layers = version == 5 ? GK_HWC_V5_LAYERS : GK_HWC_LAYERS;
	unsigned int slots[GK_HWC_LAYERS];
	unsigned int i;
	size_t record_bytes;
	const void *records;
	bool has_large_source = false;

	memset(parsed, 0, sizeof(*parsed));
	if (!count || count > max_layers)
		return -EINVAL;
	if (version < 5 && (packet->v1.reserved[0] || packet->v1.reserved[1]))
		return -EINVAL;

	switch (version) {
	case 1:
		parsed->metadata_bytes = sizeof(packet->v1);
		record_bytes = sizeof(packet->v1.layers[0]);
		records = packet->v1.layers;
		break;
	case 2:
		parsed->metadata_bytes = sizeof(packet->v2);
		record_bytes = sizeof(packet->v2.layers[0]);
		records = packet->v2.layers;
		break;
	case 3:
		parsed->metadata_bytes = sizeof(packet->v3);
		record_bytes = sizeof(packet->v3.layers[0]);
		records = packet->v3.layers;
		break;
	case 4:
		parsed->metadata_bytes = sizeof(packet->v4);
		record_bytes = sizeof(packet->v4.layers[0]);
		records = packet->v4.layers;
		break;
	case 5:
		parsed->metadata_bytes = sizeof(packet->v5);
		record_bytes = sizeof(packet->v5.layers[0]);
		records = packet->v5.layers;
		parsed->v5_flags = le32_to_cpu(packet->v5.flags);
		if (packet->v5.reserved || (parsed->v5_flags & ~0x03U))
			return -EINVAL;
		if (parsed->v5_flags & GK_HWC_V5_FLAG_OUT_CLIP) {
			parsed->out_clip.x = le32_to_cpu(packet->v5.out_clip_x);
			parsed->out_clip.y = le32_to_cpu(packet->v5.out_clip_y);
			parsed->out_clip.width = le32_to_cpu(packet->v5.out_clip_w);
			parsed->out_clip.height = le32_to_cpu(packet->v5.out_clip_h);
			if (!gk_tde_hwc_rect_fits(parsed->out_clip.x, parsed->out_clip.y,
						  parsed->out_clip.width,
						  parsed->out_clip.height,
						  out->width, out->height))
				return -EINVAL;
		}
		break;
	default:
		return -EINVAL;
	}

	if (bytes < parsed->metadata_bytes ||
	    memchr_inv(records + count * record_bytes, 0,
		       (max_layers - count) * record_bytes))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		const void *record = records + i * record_bytes;

		if (!tde_hwc_decode_layer(record, version >= 2 ? record : NULL,
					  version >= 3 ? record : NULL,
					  version >= 4 ? record : NULL, out,
					  parsed->metadata_bytes, bytes,
					  &parsed->layers[i], &has_large_source))
			return -EINVAL;
	}
	if (version < 5) {
		if ((count == GK_HWC_LAYERS && !has_large_source) ||
		    !gk_tde_hwc_assign_slots(parsed->layers, count, slots))
			return -EINVAL;
	} else {
		parsed->multipass = count > GK_HWC_LAYERS ||
				    !gk_tde_hwc_assign_slots(parsed->layers, count, slots);
	}
	parsed->count = count;
	return 0;
}

/*
 * Seed pixels uncovered across ALL passes (0..count-1) with CBMBKGV in
 * prev_scratch before the final pass so covered alpha=0 stays 0x00000000
 * while uncovered regions emit background through OCSC/OUT_CLIP.
 */
static void tde_hwc_seed_multipass_bg(u8 *scratch, u32 rgb_stride,
				      const struct v4l2_pix_format *out,
				      const struct gk_tde_hwc_layer *layers,
				      unsigned int count, u32 bg_px)
{
	u32 y;

	for (y = 0; y < out->height; y++) {
		__le32 *row = (__le32 *)(scratch + (size_t)y * rgb_stride);
		u32 x = 0;

		while (x < out->width) {
			u32 next_x = out->width;
			bool covered = false;
			unsigned int li;

			for (li = 0; li < count; li++) {
				u32 lw = layers[li].output_width ?: layers[li].width;
				u32 lh = layers[li].output_height ?: layers[li].height;
				u32 lx = layers[li].left;
				u32 ly = layers[li].top;

				if (y < ly || y >= ly + lh)
					continue;
				if (x >= lx && x < lx + lw) {
					x = lx + lw;
					covered = true;
					break;
				}
				if (lx > x && lx < next_x)
					next_x = lx;
			}
			if (!covered) {
				while (x < next_x)
					row[x++] = cpu_to_le32(bg_px);
			}
		}
	}
	dma_wmb();
}

int tde_hwc_positioned_blit(struct gk_tde_ctx *ctx, struct vb2_buffer *src,
			    struct vb2_buffer *dst)
{
	struct gk_tde_dev *tde = ctx->tde;
	const struct v4l2_pix_format *out = &ctx->capture;
	const void *input = vb2_plane_vaddr(src, 0);
	void *output = vb2_plane_vaddr(dst, 0);
	size_t bytes = vb2_get_plane_payload(src, 0);
	struct gk_tde_hwc_layer pass_layers[GK_HWC_LAYERS];
	union tde_hwc_any_packet *packet;
	struct tde_hwc_parsed *parsed;
	size_t pixels, list_offset, scratch0_off = 0, scratch1_off = 0, total_alloc;
	unsigned int i, stripes, pass_idx = 0, cursor = 0;
	u32 rgb_stride = out->width * 4, rgb_size = rgb_stride * out->height;
	u32 bg_px = 0xff000000U | v4l2_ctrl_g_ctrl(ctx->background);
	u8 *bounce;
	int ret;

	if (!input || !output || bytes < sizeof(packet->v1) || bytes > ctx->output.sizeimage)
		return -EINVAL;
	packet = kmalloc(sizeof(*packet), GFP_KERNEL);
	parsed = kmalloc(sizeof(*parsed), GFP_KERNEL);
	if (!packet || !parsed) {
		ret = -ENOMEM;
		goto free_packet;
	}
	/* The mapped queue may change. Only our validated snapshot controls DMA. */
	memcpy(packet, input, min(bytes, sizeof(*packet)));
	ret = tde_hwc_parse_packet(packet, out, bytes, parsed);
	if (ret)
		goto free_packet;

	stripes = DIV_ROUND_UP(out->width, GK_HWC_YUV_STRIPE);
	list_offset = ALIGN(bytes, 16);
	pixels = ALIGN(list_offset + stripes * TDE_NODE_SIZE +
		       GK_HWC_HCOEF_BYTES + GK_HWC_VCOEF_BYTES + TDE_DMA_GUARD, 16);
	total_alloc = pixels + out->sizeimage + TDE_DMA_GUARD;
	if (parsed->multipass) {
		scratch0_off = ALIGN(total_alloc, 16);
		scratch1_off = ALIGN(scratch0_off + rgb_size + TDE_DMA_GUARD, 16);
		total_alloc = scratch1_off + rgb_size + TDE_DMA_GUARD;
	}
	ret = tde_bounce_alloc(tde, total_alloc);
	if (ret)
		goto free_packet;
	bounce = tde->bounce;
	memset(bounce, 0, parsed->metadata_bytes);
	memcpy(bounce + parsed->metadata_bytes, input + parsed->metadata_bytes,
	       bytes - parsed->metadata_bytes);
	memset(bounce + bytes, 0, list_offset - bytes);
	for (i = 0; i < parsed->count; i++) {
		if (!parsed->layers[i].solid)
			parsed->layers[i].address += lower_32_bits(tde->bounce_dma);
		if (parsed->layers[i].video_format && !parsed->layers[i].packed_yuv)
			parsed->layers[i].chroma_address += lower_32_bits(tde->bounce_dma);
	}

	memset(bounce + pixels - TDE_DMA_GUARD, 0xa5, TDE_DMA_GUARD);
	memset(bounce + pixels, 0, out->sizeimage);
	memset(bounce + pixels + out->sizeimage, 0xa5, TDE_DMA_GUARD);
	if (parsed->multipass) {
		memset(bounce + scratch0_off, 0, rgb_size);
		memset(bounce + scratch0_off + rgb_size, 0xa5, TDE_DMA_GUARD);
		memset(bounce + scratch1_off, 0, rgb_size);
		memset(bounce + scratch1_off + rgb_size, 0xa5, TDE_DMA_GUARD);
	}

	while (cursor < parsed->count) {
		unsigned int test_slots[GK_HWC_LAYERS];
		unsigned int pcount = 0;
		bool last_pass;
		u32 dst_dma, dst_stride, dst_fourcc, pflags = 0;

		if (pass_idx > 0) {
			/*
			 * Prepend previous pass premultiplied CBM accumulation
			 * (blend = 0xff03, premult_en = 1) from RGB scratch.
			 */
			size_t prev_off = (pass_idx & 1) ? scratch0_off : scratch1_off;

			pass_layers[pcount++] = (struct gk_tde_hwc_layer) {
				.address = lower_32_bits(tde->bounce_dma + prev_off),
				.stride = rgb_stride,
				.width = out->width,
				.height = out->height,
				.premult = true,
			};
		}
		while (cursor < parsed->count && pcount < GK_HWC_LAYERS) {
			pass_layers[pcount] = parsed->layers[cursor];
			if (!gk_tde_hwc_assign_slots(pass_layers, pcount + 1, test_slots))
				break;
			pcount++;
			cursor++;
		}
		if (pcount == (pass_idx > 0 ? 1U : 0U)) {
			ret = -EINVAL;
			goto free_bounce;
		}
		last_pass = cursor == parsed->count;
		if (last_pass && pass_idx > 0) {
			size_t prev_off = (pass_idx & 1) ? scratch0_off : scratch1_off;

			tde_hwc_seed_multipass_bg(bounce + prev_off, rgb_stride, out,
						  parsed->layers, parsed->count, bg_px);
		}
		if (last_pass) {
			dst_dma = lower_32_bits(tde->bounce_dma + pixels);
			dst_stride = out->bytesperline;
			dst_fourcc = out->pixelformat;
			pflags = parsed->v5_flags;
		} else {
			size_t next_off = (pass_idx & 1) ? scratch1_off : scratch0_off;

			dst_dma = lower_32_bits(tde->bounce_dma + next_off);
			dst_stride = rgb_stride;
			dst_fourcc = V4L2_PIX_FMT_ABGR32;
		}
		ret = tde_hwc_run_pass(tde, &ctx->aborting, pass_layers, pcount,
				       tde->bounce_dma, bounce, list_offset,
				       dst_dma, dst_stride, out->width, out->height,
				       dst_fourcc, parsed->multipass ? 0U : bg_px,
				       pflags, &parsed->out_clip);
		if (ret)
			goto free_bounce;
		pass_idx++;
	}

	dma_rmb();
	if (memchr_inv(bounce + pixels - TDE_DMA_GUARD, 0xa5, TDE_DMA_GUARD) ||
	    memchr_inv(bounce + pixels + out->sizeimage, 0xa5, TDE_DMA_GUARD) ||
	    (parsed->multipass &&
	     (memchr_inv(bounce + scratch0_off + rgb_size, 0xa5, TDE_DMA_GUARD) ||
	      memchr_inv(bounce + scratch1_off + rgb_size, 0xa5, TDE_DMA_GUARD)))) {
		ret = -EOVERFLOW;
		goto free_bounce;
	}
	memcpy(output, bounce + pixels, out->sizeimage);
free_bounce:
	tde_bounce_free(tde);
free_packet:
	kfree(parsed);
	kfree(packet);
	return ret;
}

/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GK_TDE_HWC_CLIP_H
#define GK_TDE_HWC_CLIP_H

#include "gk-tde-hwc.h"

struct gk_tde_hwc_clip {
	s32 x;
	s32 y;
	u32 width;
	u32 height;
};

static inline bool gk_tde_hwc_rect_fits(u32 x, u32 y, u32 width, u32 height,
				       u32 max_width, u32 max_height)
{
	return width && width <= max_width && x <= max_width - width &&
	       height && height <= max_height && y <= max_height - height;
}

static inline bool gk_tde_hwc_clip_layer(struct gk_tde_hwc_layer *layer,
					 const struct gk_tde_hwc_clip *clip,
					 u32 dst_height, u32 *src_x, u32 *src_y)
{
	s64 left = clip->x, top = clip->y;
	s64 right = left + clip->width, bottom = top + clip->height;
	u32 dst_right = layer->left + layer->width;
	u32 dst_bottom = layer->top + dst_height;

	/* The factory adjuster operates on signed inclusive endpoints. */
	if (!clip->width || !clip->height || right - 1 > S32_MAX || bottom - 1 > S32_MAX)
		return false;

	if (left < layer->left)
		left = layer->left;
	if (top < layer->top)
		top = layer->top;
	if (right > dst_right)
		right = dst_right;
	if (bottom > dst_bottom)
		bottom = dst_bottom;
	if (left >= right || top >= bottom)
		return false;

	if (!layer->solid) {
		*src_x += left - layer->left;
		*src_y += top - layer->top;
	}
	layer->left = left;
	layer->top = top;
	layer->width = right - left;
	layer->height = bottom - top;
	return true;
}

/* Return the source row step, or zero if the normalized geometry is invalid. */
static inline u32 gk_tde_hwc_yuv_geometry(struct gk_tde_hwc_layer *layer,
					const struct gk_tde_hwc_yuv_format *format,
					u32 *x, u32 *y)
{
	u32 row_step = 1;

	if (layer->output_width) {
		layer->output_width &= ~1U;
		layer->output_height &= ~1U;
		if (!layer->output_width || !layer->output_height)
			return 0;
		if (layer->width >= 256 * layer->output_width ||
		    layer->height >= 256 * layer->output_height)
			return 0;

		/* Ref802 subsamples vertically in memory before programming ZME. */
		row_step += layer->height / (16 * layer->output_height);
		if (layer->stride > GK_HWC_MAX_PITCH / row_step ||
		    layer->chroma_stride > GK_HWC_MAX_PITCH / row_step)
			return 0;
		layer->stride *= row_step;
		layer->chroma_stride *= row_step;
		*y /= row_step;
		layer->height /= row_step;
	}
	gk_tde_hwc_yuv_crop(layer, format, x, y);
	if (layer->width < 32 || layer->height < 32 ||
	    (layer->output_width && layer->width >= 256 * layer->output_width))
		return 0;
	if (layer->output_width) {
		struct gk_tde_hwc_scale scale = gk_tde_hwc_yuv_ratios(layer);

		if (scale.input_width < 16 ||
		    (scale.input_width & (format->width_align - 1)) ||
		    !scale.vertical || scale.vertical >= 0x10000)
			return 0;
	}
	return row_step;
}

#endif /* GK_TDE_HWC_CLIP_H */

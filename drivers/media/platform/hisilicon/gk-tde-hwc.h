/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GK_TDE_HWC_H
#define GK_TDE_HWC_H

#define GK_HWC_LAYERS	7
#define GK_HWC_V5_LAYERS 14
#define GK_HWC_WIDTH	4096
#define GK_HWC_HEIGHT	2160
#define GK_HWC_COMP_MAX_WIDTH	2560
#define GK_HWC_COMP_MAX_HEIGHT	1600
#define GK_HWC_COMP_STRIPE	256
#define GK_HWC_COMP_ALIGNMENT	256

/* The ref802 selector assigns G1..G5, G0 and VHD in that order. */
static const unsigned int gk_tde_hwc_slots[GK_HWC_LAYERS] = { 2, 3, 4, 5, 6, 0, 1 };

#define GK_HWC_MAX_PITCH	65520
#define GK_HWC_PACKET_BYTES	(16 + 48 * GK_HWC_LAYERS)
#define GK_HWC_PACKET_V2_BYTES	(16 + 72 * GK_HWC_LAYERS)
#define GK_HWC_PACKET_V3_BYTES	(16 + 80 * GK_HWC_LAYERS)
#define GK_HWC_PACKET_V4_BYTES	(16 + 88 * GK_HWC_LAYERS)
#define GK_HWC_PACKET_V5_BYTES	(32 + 88 * GK_HWC_V5_LAYERS)
#define GK_HWC_PACKET_LIMIT	(GK_HWC_PACKET_V5_BYTES + \
				 GK_HWC_MAX_PITCH * GK_HWC_HEIGHT * (GK_HWC_LAYERS + 1))

#define GK_HWC_YUV_FIRST		2
#define GK_HWC_PACKED_YUV_FIRST		8
#define GK_HWC_PACKED_YUV_COUNT		6
#define GK_HWC_YUV_STRIPE	256
#define GK_HWC_HCOEF_BYTES	208
#define GK_HWC_VCOEF_BYTES	144
#define GK_HWC_HUNITY		(1U << 20)
#define GK_HWC_VUNITY		(1U << 12)

struct gk_tde_hwc_layer {
	u32 address;
	u32 stride;
	u32 chroma_address;
	u32 chroma_stride;
	u32 width;
	u32 height;
	u32 output_width;
	u32 output_height;
	u32 left;
	u32 top;
	u32 color;
	u32 video_format;
	bool solid;
	bool swap_chroma;
	bool packed_yuv;
	bool premult;
};

struct gk_tde_hwc_yuv_format {
	u32 code;
	u32 hsub;
	u32 vsub;
	u32 width_align;
	u32 height_align;
	u32 top_align;
	bool packed;
};

static inline const struct gk_tde_hwc_yuv_format *gk_tde_hwc_yuv_format(u32 type)
{
	static const struct gk_tde_hwc_yuv_format semiplanar[] = {
		{ 0x33, 2, 2, 2, 4, 2, false },
		{ 0x31, 2, 1, 2, 2, 1, false },
		{ 0x32, 1, 2, 4, 4, 1, false },
	};
	/* Ref802 g_gfx2d_video_layer_format packed YUV codes 0x20..0x25 (indices 34..39). */
	static const struct gk_tde_hwc_yuv_format packed[] = {
		{ 0x20, 2, 1, 2, 2, 1, true },
		{ 0x21, 2, 1, 2, 2, 1, true },
		{ 0x22, 2, 1, 2, 2, 1, true },
		{ 0x23, 2, 1, 2, 2, 1, true },
		{ 0x24, 2, 1, 2, 2, 1, true },
		{ 0x25, 2, 1, 2, 2, 1, true },
	};

	if (type >= GK_HWC_YUV_FIRST && type < GK_HWC_YUV_FIRST + 6)
		return &semiplanar[(type - GK_HWC_YUV_FIRST) / 2];
	if (type >= GK_HWC_PACKED_YUV_FIRST &&
	    type < GK_HWC_PACKED_YUV_FIRST + GK_HWC_PACKED_YUV_COUNT)
		return &packed[type - GK_HWC_PACKED_YUV_FIRST];
	return NULL;
}

/* Ref802 rounds the fetch after ordinary clip projection. */
static inline void
gk_tde_hwc_yuv_crop(struct gk_tde_hwc_layer *layer,
		   const struct gk_tde_hwc_yuv_format *format, u32 *x, u32 *y)
{
	*x &= ~1U;
	*y &= ~(format->top_align - 1);
	layer->width &= ~(format->width_align - 1);
	layer->height &= ~(format->height_align - 1);
}

struct gk_tde_hwc_layout {
	u32 pitch;
	u32 header_bytes;
	u32 payload_bytes;
	u32 total_bytes;
};

static inline bool gk_tde_hwc_compression_layout(u32 width, u32 height,
						 struct gk_tde_hwc_layout *layout)
{
	if (!width || width > GK_HWC_COMP_MAX_WIDTH || (width & 1) ||
	    !height || height > GK_HWC_COMP_MAX_HEIGHT)
		return false;

	/* The stream pitch is the smallest qualifying odd multiple of 256. */
	layout->pitch = ((width * 2 + 255) & ~511U) + 256;
	layout->header_bytes = (height * 16 + 255) & ~255U;
	layout->payload_bytes = layout->pitch * height;
	layout->total_bytes = 2 * (layout->header_bytes + layout->payload_bytes);
	return true;
}

static inline bool gk_tde_hwc_large_rgb(const struct gk_tde_hwc_layer *layer)
{
	return !layer->solid && !layer->video_format && layer->width >= 32 && layer->height >= 32;
}

/* Six graphics slots accept fills and <32x32 layers; VHD requires >=32x32 memory fetches. */
static inline bool
gk_tde_hwc_assign_slots(const struct gk_tde_hwc_layer *layers, unsigned int count,
			unsigned int slots[GK_HWC_LAYERS])
{
	unsigned int i, video = count, graphics = 0;

	if (!count || count > GK_HWC_LAYERS)
		return false;
	for (i = 0; i < count; i++) {
		if (!layers[i].video_format)
			continue;
		if (video != count)
			return false;
		video = i;
	}
	if (video != count) {
		for (i = 0; i < count; i++)
			slots[i] = i == video ? 1 : gk_tde_hwc_slots[graphics++];
		return true;
	}
	for (i = 0; i < count; i++)
		slots[i] = gk_tde_hwc_slots[i];
	if (count < GK_HWC_LAYERS || gk_tde_hwc_large_rgb(&layers[count - 1]))
		return true;

	for (i = count - 1; i > 0; i--) {
		if (gk_tde_hwc_large_rgb(&layers[i - 1])) {
			slots[count - 1] = slots[i - 1];
			slots[i - 1] = 1;
			return true;
		}
	}
	return false;
}

/* Ref802 VHD full-range YCbCr to RGB, signed Q10 matrix and 10-bit offsets. */
static inline void gk_tde_hwc_yuv_to_rgb(__le32 *node)
{
	node[0x230 / 4] = cpu_to_le32(0x86000600);
	node[0x240 / 4] = cpu_to_le32(0x00000400);
	node[0x244 / 4] = cpu_to_le32(0x0400059c);
	node[0x248 / 4] = cpu_to_le32(0x7d247ea0);
	node[0x24c / 4] = cpu_to_le32(0x07180400);
	node[0x2b0 / 4] = cpu_to_le32(1);
}

struct gk_tde_hwc_scale {
	u32 horizontal;
	u32 vertical;
	u32 input_width;
	u32 factor;
};

static inline struct gk_tde_hwc_scale
gk_tde_hwc_yuv_ratios(const struct gk_tde_hwc_layer *layer)
{
	struct gk_tde_hwc_scale scale = {
		.horizontal = GK_HWC_HUNITY,
		.vertical = GK_HWC_VUNITY,
		.input_width = layer->width,
		.factor = 1,
	};

	if (layer->output_width) {
		u32 output = layer->output_width;
		u32 remainder;

		scale.factor += layer->width / (16 * output);
		scale.input_width /= scale.factor;
		remainder = scale.input_width % output;
		scale.horizontal = (scale.input_width / output) << 20 |
				   (remainder << 20) / output;
		scale.vertical = (layer->height << 12) / layer->output_height;
	}
	return scale;
}

static inline unsigned int gk_tde_hwc_coeff_bank(u32 ratio, u32 unit)
{
	if (ratio < unit)
		return 0;
	if (ratio == unit)
		return 1;
	if (ratio <= unit * 4 / 3)
		return 2;
	if (ratio <= unit * 2)
		return 3;
	if (ratio <= unit * 3)
		return 4;
	if (ratio <= unit * 4)
		return 5;
	return 6;
}

/* Ref802 keeps VHD filtering and horizontal projection active at unity. */
static inline void gk_tde_hwc_yuv_scaler(__le32 *node,
				      const struct gk_tde_hwc_layer *layer,
				      const struct gk_tde_hwc_scale *scale,
				      u32 horizontal_dma, u32 vertical_dma)
{
	u32 width = layer->output_width ? layer->output_width : layer->width;
	u32 height = layer->output_height ? layer->output_height : layer->height;
	u32 source = (layer->height - 1) << 16;
	u32 hctrl = 0xc6000000;
	u32 vctrl = (layer->video_format == 0x31 || layer->packed_yuv) ?
		    0xc1c00000 : 0xc1c80000;

	if (scale->horizontal < GK_HWC_HUNITY)
		hctrl |= 0x30000000;
	if (scale->vertical < GK_HWC_VUNITY)
		vctrl |= 0x30000000;
	node[0x54 / 4] = cpu_to_le32(source | (scale->input_width * scale->factor - 1));
	node[0x280 / 4] = cpu_to_le32(hctrl | scale->horizontal);
	node[0x28c / 4] = cpu_to_le32(vctrl);
	node[0x290 / 4] = cpu_to_le32(scale->vertical);
	node[0x298 / 4] = cpu_to_le32((height - 1) << 16 | (width - 1));
	node[0x29c / 4] = cpu_to_le32(source | (scale->input_width - 1));
	if (scale->factor > 1)
		node[0x2a8 / 4] = cpu_to_le32(1 | (scale->factor - 1) << 4);
	node[0x490 / 4] = cpu_to_le32(horizontal_dma);
	node[0x494 / 4] = cpu_to_le32(vertical_dma);
	node[0x498 / 4] = cpu_to_le32(horizontal_dma);
	node[0x49c / 4] = cpu_to_le32(vertical_dma);
}

static inline void gk_tde_hwc_low_half(__le32 *word, u32 low)
{
	*word = cpu_to_le32((le32_to_cpu(*word) & 0xffff0000) | low);
}

/* Project a copy of the original node to a forward, unclipped output stripe. */
static inline void gk_tde_hwc_yuv_stripe(__le32 *node, u32 first, u32 width, u32 next)
{
	u32 end = first + width - 1;
	unsigned int slot;

	gk_tde_hwc_low_half(node + 0x1d4 / 4, width - 1);
	node[0x1e4 / 4] = cpu_to_le32(first);
	node[0x4fc / 4] = cpu_to_le32(next);
	for (slot = 0; slot < GK_HWC_LAYERS; slot++) {
		__le32 *surface = node + slot * (0x40 / 4);
		__le32 *position = node + 0x324 / 4 + slot * 2;
		__le32 *scaler = node + (slot == 1 ? 0x280 : 0x200) / 4;
		u32 control = le32_to_cpu(surface[0]);
		u32 x = le32_to_cpu(*position) & 0xffff;
		u32 output_last = (slot == 1 ? le32_to_cpu(scaler[6]) :
				   le32_to_cpu(surface[5])) & 0xffff;
		u32 visible_first, visible_last, fetch_first, fetch_last;
		u32 factor = 1;

		if (!(control & (1U << 31)))
			continue;
		if (end < x || first > x + output_last) {
			surface[0] = cpu_to_le32(control & ~(1U << 31));
			continue;
		}
		visible_first = first > x ? first - x : 0;
		visible_last = end < x + output_last ? end - x : output_last;
		fetch_first = visible_first;
		fetch_last = visible_last;
		if (slot == 1) {
			u32 input_end = le32_to_cpu(scaler[7]) & 0xffff;
			u32 ratio = le32_to_cpu(scaler[0]) & 0x00ffffff;
			u32 fmt = control & 0x3f;
			/* Packed 4:2:2 (0x20..0x25), SP422 (0x31) and SP420 (0x33) subsample chroma 2:1 horizontally. */
			u32 shift = ((fmt >= 0x20 && fmt <= 0x25) ||
				     fmt == 0x31 || fmt == 0x33) ? 1 : 0;
			u32 luma_phase = visible_first * ratio;
			u32 chroma_phase = visible_first * (ratio >> shift);
			u32 luma_first = luma_phase >> 20;
			u32 chroma_first = chroma_phase >> 20;
			u32 luma_last = (visible_last * ratio) >> 20;
			u32 chroma_last = (visible_last * (ratio >> shift)) >> 20;
			u32 luma_start = luma_first > 3 ? (luma_first - 3) & ~1U : 0;
			u32 chroma_start = chroma_first > 3 ? (chroma_first - 3) << shift : 0;
			u32 chroma_limit = input_end >> shift;
			u32 luma_end = ((luma_last + 4) | 1U) < input_end ?
				       ((luma_last + 4) | 1U) : input_end;
			u32 chroma_end = chroma_last + 4 < chroma_limit ?
					 chroma_last + 4 : chroma_limit;
			u32 prescale = le32_to_cpu(scaler[0x28 / 4]);

			/* Unite the aligned luma window and the chroma filter window. */
			chroma_end = (chroma_end << shift) | shift;
			fetch_first = luma_start < chroma_start ? luma_start : chroma_start;
			fetch_last = luma_end > chroma_end ? luma_end : chroma_end;
			scaler[1] = cpu_to_le32((luma_phase - (fetch_first << 20)) & 0x0fffffff);
			scaler[2] = cpu_to_le32((chroma_phase - ((fetch_first >> shift) << 20))
					       & 0x0fffffff);
			if (prescale & 1)
				factor += (prescale >> 4) & 15;
		}
		gk_tde_hwc_low_half(position, x + visible_first - first);
		gk_tde_hwc_low_half(surface + 5, (fetch_last + 1 - fetch_first) * factor - 1);
		/*
		 * Live CM311-5 silicon proves VHD horizontal stripe offset (0x60)
		 * is in source pixels (fetch_first * factor), not fetch_first * factor^2.
		 */
		surface[8] = cpu_to_le32(fetch_first * factor);
		if (slot < 2) {
			gk_tde_hwc_low_half(scaler + 0x18 / 4, visible_last - visible_first);
			gk_tde_hwc_low_half(scaler + 0x1c / 4, fetch_last - fetch_first);
			gk_tde_hwc_low_half(scaler + 0x2c / 4, fetch_last - fetch_first);
		}
	}
}

/* Bound the factory prescale stripe offsets by the declared source crop. */
static inline bool gk_tde_hwc_yuv_fetch_fits(const __le32 *node, u32 width)
{
	u32 control = le32_to_cpu(node[0x40 / 4]);
	u32 offset = le32_to_cpu(node[0x60 / 4]);
	u32 span = (le32_to_cpu(node[0x54 / 4]) & 0xffff) + 1;

	return !(control & (1U << 31)) || (span <= width && offset <= width - span);
}

static inline bool
gk_tde_hwc_position_slots(const struct gk_tde_hwc_layer *layers, unsigned int count,
			  unsigned int slots[GK_HWC_LAYERS])
{
	unsigned int i;

	/* With no clipping the original and assigned geometries are identical. */
	if (count == GK_HWC_LAYERS) {
		for (i = 0; i < count && !gk_tde_hwc_large_rgb(&layers[i]); i++)
			;
		if (i == count)
			return false;
	}
	return gk_tde_hwc_assign_slots(layers, count, slots);
}

/* Ref802 RGB to limited-range Rec.709 OCSC + semiplanar YUV output. */
static inline void
gk_tde_hwc_set_yuv_output(__le32 *node, u32 dst_y, u32 dst_c,
			  u32 stride_y, u32 stride_c, u32 fmt_code,
			  bool swap_chroma)
{
	static const s16 matrix[] = { 188, 629, 63, -103, -347, 450, 450, -409, -41, 0 };
	u32 dswm;
	unsigned int i;

	node[0x1c0 / 4] = cpu_to_le32((1U << 31) | fmt_code |
				      ((u32)swap_chroma << 11));
	node[0x1c4 / 4] = cpu_to_le32(dst_y);
	node[0x1c8 / 4] = cpu_to_le32(dst_c);
	node[0x1cc / 4] = cpu_to_le32(stride_y);
	node[0x1d0 / 4] = cpu_to_le32(stride_c);

	node[0x2b4 / 4] = cpu_to_le32(1U << 31);
	node[0x2b8 / 4] = 0;
	node[0x2bc / 4] = cpu_to_le32(512U | (512U << 16));
	node[0x2c0 / 4] = cpu_to_le32(64U);
	for (i = 0; i < 10; i += 2)
		node[(0x2c4 + i * 2) / 4] = cpu_to_le32((matrix[i] & 0x7fff) |
							((matrix[i + 1] & 0x7fff) << 16));
	node[0x2d8 / 4] = cpu_to_le32(1U << 31);
	/* Ref802 0x8beda0..0x8bedcc: [1:0]=0 for 0x34 (4:4:4) else 2; bit 4=1 for 4:2:0 (0x33). */
	dswm = (fmt_code == 0x34 ? 0U : 2U) | (fmt_code == 0x33 ? (1U << 4) : 0U);
	node[0x2dc / 4] = cpu_to_le32(dswm);
}

/* Set output clipping rectangle (inclusive right/bottom) and project per stripe. */
static inline void
gk_tde_hwc_set_out_clip(__le32 *node, u32 left, u32 top, u32 width, u32 height,
			bool outside)
{
	u32 alpha = le32_to_cpu(node[0x1d8 / 4]);

	alpha |= (1U << 9);
	if (outside)
		alpha |= (1U << 8);
	else
		alpha &= ~(1U << 8);
	node[0x1d8 / 4] = cpu_to_le32(alpha);
	node[0x1dc / 4] = cpu_to_le32((top << 16) | left);
	node[0x1e0 / 4] = cpu_to_le32(((top + height - 1) << 16) | (left + width - 1));
}

static inline void
gk_tde_hwc_project_out_clip(__le32 *node, u32 first, u32 width)
{
	u32 alpha = le32_to_cpu(node[0x1d8 / 4]);
	u32 cstart, cend, cl, cr, end = first + width - 1;

	if (!(alpha & (1U << 9)))
		return;
	cstart = le32_to_cpu(node[0x1dc / 4]);
	cend = le32_to_cpu(node[0x1e0 / 4]);
	cl = cstart & 0xffff;
	cr = cend & 0xffff;
	if (cr < first || cl > end) {
		/* No horizontal overlap with clip rect */
		if (alpha & (1U << 8)) {
			/* Outside clip: entire stripe is outside -> disable clip */
			node[0x1d8 / 4] = cpu_to_le32(alpha & ~((1U << 9) | (1U << 8)));
		} else {
			/*
			 * Inside clip: entire stripe lies outside the allowed
			 * clip window. Disable destination write (OUTCTRL[31]),
			 * clear clip enable (OUTALPHA[9]), and zero horizontal
			 * crop bounds instead of programming out-of-range x=width.
			 */
			node[0x1c0 / 4] = cpu_to_le32(le32_to_cpu(node[0x1c0 / 4]) &
						      ~(1U << 31));
			node[0x1d8 / 4] = cpu_to_le32(alpha & ~(1U << 9));
			gk_tde_hwc_low_half(node + 0x1dc / 4, 0);
			gk_tde_hwc_low_half(node + 0x1e0 / 4, 0);
		}
		return;
	}
	gk_tde_hwc_low_half(node + 0x1dc / 4, cl > first ? cl - first : 0);
	gk_tde_hwc_low_half(node + 0x1e0 / 4, cr < end ? cr - first : width - 1);
}

/* The command starts with an empty register image and outputs ARGB8888. */
static inline void
gk_tde_hwc_build(__le32 *node, const struct gk_tde_hwc_layer *layers,
		 const unsigned int *slots, unsigned int count, u32 dest, u32 stride,
		 u32 width, u32 height, u32 background)
{
	u32 mixer = 1U << 31;
	unsigned int i;

	for (i = 0; i < count; i++) {
		const struct gk_tde_hwc_layer *layer = &layers[i];
		unsigned int slot = slots[i];
		__le32 *surface = node + slot * (0x40 / 4);
		__le32 *blend = node + 0x320 / 4 + slot * 2;
		u32 ctrl = 1U << 31;

		if (layer->solid) {
			ctrl |= 1U << 30;
			surface[6] = cpu_to_le32(layer->color);
		} else {
			if (slot == 1)
				ctrl |= 1U << 21;
			surface[1] = cpu_to_le32(layer->address);
			surface[slot <= 1 ? 3 : 4] = cpu_to_le32(layer->stride);
		}
		if (layer->video_format) {
			ctrl |= layer->video_format;
			if (!layer->packed_yuv) {
				ctrl |= ((u32)layer->swap_chroma << 11);
				surface[2] = cpu_to_le32(layer->chroma_address);
				surface[4] = cpu_to_le32(layer->chroma_stride);
			}
			gk_tde_hwc_yuv_to_rgb(node);
		}
		surface[0] = cpu_to_le32(ctrl);
		surface[5] = cpu_to_le32((layer->height - 1) << 16 | (layer->width - 1));
		surface[7] = cpu_to_le32(0xff00);
		blend[0] = cpu_to_le32(layer->premult ? 0xff03 : 0xff02);
		blend[1] = cpu_to_le32(layer->top << 16 | layer->left);
		mixer |= (slot + 1) << (3 * i);
	}
	node[0x1c0 / 4] = cpu_to_le32(1U << 31);
	node[0x1c4 / 4] = cpu_to_le32(dest);
	node[0x1cc / 4] = cpu_to_le32(stride);
	node[0x1d4 / 4] = cpu_to_le32((height - 1) << 16 | (width - 1));
	node[0x1d8 / 4] = cpu_to_le32(0x80);
	node[0x1fc / 4] = cpu_to_le32(0x1fff0000);
	node[0x300 / 4] = cpu_to_le32(mixer);
	node[0x304 / 4] = cpu_to_le32(background);
	node[0x4f8 / 4] = cpu_to_le32(0x0e);
}

static inline void gk_tde_hwc_packed(__le32 *node,
				     const struct gk_tde_hwc_layer *layers,
				     unsigned int count, u32 dest, u32 stride,
				     u32 width, u32 height, u32 background)
{
	gk_tde_hwc_build(node, layers, gk_tde_hwc_slots, count, dest, stride, width, height,
			 background);
}

/* Project a stripe of unscaled full-canvas layers into an AR+GB node. */
static inline void gk_tde_hwc_compressed_stripe(__le32 *node,
					       const struct gk_tde_hwc_layer *layers,
					       unsigned int count,
					       const struct gk_tde_hwc_layout *layout,
					       u32 dest, u32 first, u32 next, u32 background)
{
	u32 remaining = layers[0].width - first;
	u32 width = remaining < GK_HWC_COMP_STRIPE ? remaining : GK_HWC_COMP_STRIPE;
	u32 height = layers[0].height;
	u32 gb_header = dest + layout->header_bytes + layout->payload_bytes;
	unsigned int i;

	gk_tde_hwc_packed(node, layers, count, dest + layout->header_bytes,
			  layout->pitch, width, height, background);
	node[0x1c0 / 4] = cpu_to_le32(0x81800000);
	node[0x1c8 / 4] = cpu_to_le32(gb_header + layout->header_bytes);
	node[0x1d0 / 4] = cpu_to_le32(layout->pitch);
	node[0x1e4 / 4] = cpu_to_le32(first);
	node[0x1e8 / 4] = cpu_to_le32(dest);
	node[0x1ec / 4] = cpu_to_le32(gb_header);
	node[0x4fc / 4] = cpu_to_le32(next);

	for (i = 0; i < count; i++) {
		unsigned int slot = gk_tde_hwc_slots[i];
		__le32 *surface = node + slot * (0x40 / 4);

		surface[0x14 / 4] = cpu_to_le32((height - 1) << 16 | (width - 1));
		surface[0x20 / 4] = cpu_to_le32(first);
		if (slot < 2) {
			__le32 *scaler = node + (0x200 + slot * 0x80) / 4;

			scaler[0x18 / 4] = cpu_to_le32(width - 1);
			scaler[0x1c / 4] = cpu_to_le32(width - 1);
			scaler[0x2c / 4] = cpu_to_le32(width - 1);
		}
	}
}

#endif /* GK_TDE_HWC_H */

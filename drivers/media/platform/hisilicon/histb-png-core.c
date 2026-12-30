// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200/Hi3798MV310 and Goke GK6323V100C PNG hardware decoder:
 * bitstream parser, hardware decode engine, indexed TDE path, PM, and probe.
 */
#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "gk-tde-clut.h"
#include "histb-png-internal.h"
#include "histb-vb2-isolated.h"

/* The V4L2 32-bit format identifiers do not all spell the byte order. */
const struct histb_png_format histb_png_capture_formats[] = {
	{ V4L2_PIX_FMT_RGBA32, 0, 4, true },
	{ V4L2_PIX_FMT_ABGR32, PNG_BGR, 4, true },
	{ V4L2_PIX_FMT_ARGB32, PNG_SWAP_ALPHA, 4, true },
	{ V4L2_PIX_FMT_BGRA32, PNG_BGR | PNG_SWAP_ALPHA, 4, true },
	{ V4L2_PIX_FMT_RGB24, 0, 3, false },
	{ V4L2_PIX_FMT_BGR24, PNG_BGR, 3, false },
	{ V4L2_PIX_FMT_ARGB444, PNG_PACK_ARGB4444, 2, true },
	{ V4L2_PIX_FMT_ARGB555, PNG_PACK_ARGB1555, 2, true },
	{ V4L2_PIX_FMT_RGB565, PNG_PACK_RGB565, 2, false },
	{ V4L2_PIX_FMT_XRGB555, PNG_PACK_RGB555, 2, false },
	{ V4L2_PIX_FMT_XRGB444, PNG_PACK_RGB444, 2, false },
};

const unsigned int histb_png_num_capture_formats =
	ARRAY_SIZE(histb_png_capture_formats);

const struct histb_png_format *png_find_capture_format(u32 fourcc,
						       unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (histb_png_capture_formats[i].fourcc == fourcc)
			return &histb_png_capture_formats[i];

	return NULL;
}

static bool png_chunk_letter(u8 c)
{
	return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

static int png_parse_ihdr(const u8 *p, u32 len, struct histb_png_image *im)
{
	if (len != 13)
		return -EINVAL;
	im->width = get_unaligned_be32(p);
	im->height = get_unaligned_be32(p + 4);
	im->depth = p[8];
	im->color = p[9];
	if (!im->width || im->width > PNG_MAX_DIM ||
	    !im->height || im->height > PNG_MAX_DIM ||
	    p[10] || p[11] || p[12] > 1)
		return -EINVAL;
	im->interlace = p[12];
	switch (im->color) {
	case 0:
		im->channels = 1;
		if (im->depth != 1 && im->depth != 2 &&
		    im->depth != 4 && im->depth != 8 && im->depth != 16)
			return -EINVAL;
		break;
	case 3:
		im->channels = 1;
		if (im->depth != 1 && im->depth != 2 &&
		    im->depth != 4 && im->depth != 8)
			return -EINVAL;
		break;
	case 2:
		im->channels = 3;
		break;
	case 4:
		im->channels = 2;
		break;
	case 6:
		im->channels = 4;
		break;
	default:
		return -EINVAL;
	}
	if (im->color != 0 && im->color != 3 &&
	    im->depth != 8 && im->depth != 16)
		return -EINVAL;
	return 0;
}

static int png_parse_trns(const u8 *p, u32 len, u32 palette,
			  struct histb_png_image *im)
{
	if (im->color == 3) {
		if (!palette || !len || len > palette)
			return -EINVAL;
		im->palette_alpha = p;
		im->palette_alpha_entries = len;
	} else if (im->color == 0) {
		if (len != 2)
			return -EINVAL;
		im->blue = get_unaligned_be16(p);
		im->green = im->blue;
		im->red = im->blue;
		if (im->blue >= (1U << im->depth))
			return -EINVAL;
	} else if (im->color == 2) {
		if (len != 6)
			return -EINVAL;
		im->red = get_unaligned_be16(p);
		im->green = get_unaligned_be16(p + 2);
		im->blue = get_unaligned_be16(p + 4);
		if (im->red >= (1U << im->depth) ||
		    im->green >= (1U << im->depth) ||
		    im->blue >= (1U << im->depth))
			return -EINVAL;
	} else {
		return -EINVAL;
	}
	im->transparent = true;
	return 0;
}

int png_parse(const u8 *data, size_t size, struct histb_png_image *im,
	      bool depth_transform)
{
	static const u8 signature[8] = { 137, 'P', 'N', 'G', 13, 10, 26, 10 };
	size_t pos = 8;
	u32 palette = 0;
	bool ihdr = false, idat = false, ended_idat = false, trns = false;
	bool iend = false;
	u64 compressed = 0;
	int ret;

	memset(im, 0, sizeof(*im));
	if (size < 8 || size > PNG_MAX_STREAM || memcmp(data, signature, 8))
		return -EINVAL;
	while (pos < size) {
		const u8 *chunk = data + pos;
		const u8 *p;
		u32 len, type, crc;
		unsigned int i;

		if (size - pos < 12)
			return -EINVAL;
		p = chunk + 8;
		len = get_unaligned_be32(chunk);
		type = get_unaligned_be32(chunk + 4);
		if (len > INT_MAX || len > size - pos - 12)
			return -EINVAL;
		for (i = 4; i < 8; i++)
			if (!png_chunk_letter(chunk[i]))
				return -EINVAL;
		if (chunk[6] & 0x20) /* PNG reserved bit must be zero. */
			return -EINVAL;
		crc = crc32_le(~0U, chunk + 4, len + 4) ^ ~0U;
		if (crc != get_unaligned_be32(p + len))
			return -EBADMSG;
		if (!ihdr && type != PNG_IHDR)
			return -EINVAL;
		if (idat && type != PNG_IDAT)
			ended_idat = true;

		switch (type) {
		case PNG_IHDR:
			if (ihdr)
				return -EINVAL;
			ret = png_parse_ihdr(p, len, im);
			if (ret)
				return ret;
			ihdr = true;
			break;
		case PNG_PLTE:
			if (palette || idat || trns || !len || len % 3 || len > 768 ||
			    im->color == 0 || im->color == 4)
				return -EINVAL;
			palette = len / 3;
			if (im->color == 3) {
				if (palette > (1U << im->depth))
					return -EINVAL;
				im->palette = p;
				im->palette_entries = palette;
			}
			break;
		case PNG_TRNS:
			if (trns || idat)
				return -EINVAL;
			ret = png_parse_trns(p, len, palette, im);
			if (ret)
				return ret;
			trns = true;
			break;
		case PNG_IDAT:
			if (ended_idat || (im->color == 3 && !palette))
				return -EINVAL;
			if (!idat)
				im->idat_offset = pos;
			idat = true;
			compressed += len;
			im->idat_length += len + 12;
			break;
		case PNG_IEND:
			if (len || !idat || !compressed || pos + 12 != size)
				return -EINVAL;
			iend = true;
			break;
		case PNG_CHUNK('a', 'c', 'T', 'L'):
		case PNG_CHUNK('f', 'c', 'T', 'L'):
		case PNG_CHUNK('f', 'd', 'A', 'T'):
			return -EOPNOTSUPP; /* Do not silently decode only one APNG frame. */
		default:
			if (!(chunk[4] & 0x20))
				return -EOPNOTSUPP;
			break;
		}
		pos += len + 12;
	}
	if (!iend)
		return -EINVAL;
	if ((!depth_transform && im->depth != 8) || im->interlace)
		return -EOPNOTSUPP;
	return 0;
}

static irqreturn_t png_irq(int irq, void *priv)
{
	struct histb_png_dev *png = priv;
	u32 status = readl(png->regs + PNG_INT);

	if (!status)
		return IRQ_NONE;
	writel(status, png->regs + PNG_INT);
	atomic_or(status, &png->status);
	wake_up(&png->wait);
	return IRQ_HANDLED;
}

/* Segment boundaries may split chunk headers, data or CRC (BSP contract). */
static void png_feed(struct histb_png_dev *png, const u8 *data, u32 length)
{
	memcpy(png->segment, data, length);
	if (length < PNG_SEGMENT_SIZE)
		memset(png->segment + length, 0, ALIGN(length, 16) - length);
	dma_wmb();
	writel(lower_32_bits(png->segment_dma), png->regs + PNG_BUFFER_START);
	writel(lower_32_bits(png->segment_dma) + PNG_SEGMENT_SIZE - 1,
	       png->regs + PNG_BUFFER_END);
	writel(lower_32_bits(png->segment_dma), png->regs + PNG_STREAM_START);
	writel(lower_32_bits(png->segment_dma) + length - 1,
	       png->regs + PNG_STREAM_END);
}

static void png_retire_capture(struct histb_png_dev *png)
{
	histb_vb2_isolated_retire(&png->active_capture);
}

static bool png_dma_busy(const struct histb_png_dev *png)
{
	return png->hw_state == PNG_HW_DMA_RUNNING || png->hw_state == PNG_HW_DMA_STUCK;
}

/* The IRQ must be disabled before its register clock is removed. */
static void png_gate_clocks(struct histb_png_dev *png)
{
	clk_bulk_disable_unprepare(ARRAY_SIZE(png->clocks), png->clocks);
	png->hw_state = png_dma_busy(png) ? PNG_HW_DMA_STUCK : PNG_HW_OFF;
}

static void png_power_off(struct histb_png_dev *png)
{
	reset_control_assert(png->core_reset);
	reset_control_assert(png->smmu_reset);
	png_gate_clocks(png);
}

static int png_drain(struct histb_png_dev *png)
{
	u32 status;
	int ret;

	lockdep_assert_held(&png->hw_lock);
	writel(0, png->regs + PNG_INT_MASK);
	ret = reset_control_assert(png->core_reset);
	if (ret)
		return ret;
	return readl_poll_timeout(png->regs + PNG_RESET_BUSY, status,
				  !(status & BIT(0)), 10, 20000);
}

static int png_hold_capture(struct histb_png_dev *png, struct vb2_buffer *dst)
{
	return histb_vb2_isolated_hold(&png->active_capture, dst);
}

static u32 png_compute_transform(const struct histb_png_dev *png,
				 const struct histb_png_format *fmt,
				 const struct histb_png_image *im,
				 u32 *color0, u32 *color1)
{
	bool source_alpha = im->color == 4 || im->color == 6;
	bool need_alpha;
	u32 transform;

	*color0 = im->red << 16 | im->green;
	*color1 = 0xffff0000 | im->blue;
	if (im->color == 3)
		/* Match TDE's packed index group order within each byte. */
		return im->depth < 8 ? PNG_GRAY_MSB_FIRST : 0;

	transform = fmt->transform;
	/*
	 * The 16-bit stage consumes RGBA, including for RGB-only output.
	 * Without the BGR bit it puts blue in the high color field.
	 */
	need_alpha = fmt->alpha || (transform & PNG_PACK_16);
	if (transform & PNG_PACK_16)
		transform |= PNG_BGR;
	if (im->color == 0 || im->color == 4)
		transform |= PNG_GRAY_TO_RGB;
	if (need_alpha && !source_alpha) {
		transform |= PNG_ADD_ALPHA;
		if (im->transparent)
			transform |= PNG_USE_TRNS;
	} else if (!need_alpha && source_alpha) {
		transform |= PNG_STRIP_ALPHA;
	}
	if (im->depth < 8) {
		u32 key = im->blue * (255 / (BIT(im->depth) - 1));

		/* Transparency is compared with the expanded gray sample. */
		/* PNG packs the leftmost sample in the high bits of each byte. */
		transform |= PNG_GRAY_MSB_FIRST | PNG_GRAY_EXPAND | PNG_GRAY_REPLICATE;
		*color0 = key << 16 | key;
		*color1 = 0xffff0000 | key;
	} else if (im->depth == 16) {
		/* Strip mode zero selects the high byte, like png_set_strip_16. */
		transform |= PNG_STRIP_16;
	}
	/* On CV200 and GK6323, COLOR0 compares red in the low halfword. */
	if (png->trns_red_low && (transform & PNG_USE_TRNS) && im->color == 2)
		*color0 = im->green << 16 | im->red;
	return transform;
}

static void png_program_hw(struct histb_png_dev *png,
			   const struct histb_png_format *fmt,
			   const struct histb_png_image *im,
			   dma_addr_t target, u32 stride, u32 size)
{
	u32 row = ALIGN(DIV_ROUND_UP(im->width * im->channels * im->depth, 8), 16);
	u32 color0, color1, transform;

	/* Registers and IRQ state were quiesced before the preceding job finished. */
	atomic_set(&png->status, 0);
	writel(~0U, png->regs + PNG_INT);
	writel(0x20441, png->regs + PNG_AXI);
	writel(0x80008, png->regs + PNG_TIMEOUT);
	writel(0xffff0000, png->regs + PNG_ERROR_MODE);
	if (png->gk6323) {
		writel(0xf, png->regs + PNG_SMMU_INTMASK_NS);
		writel(0xf, png->regs + PNG_SMMU_INTCLR_NS);
		writel(1, png->regs + PNG_SMMU_SCR);
	}
	writel(0x3f, png->regs + PNG_BYPASS);
	writel(im->width << 16 | im->height, png->regs + PNG_SIZE);
	writel(im->color << 8 | im->depth, png->regs + PNG_TYPE);
	transform = png_compute_transform(png, fmt, im, &color0, &color1);
	writel(transform, png->regs + PNG_TRANSFORM);
	writel(color0, png->regs + PNG_TRANS_COLOR0);
	writel(color1, png->regs + PNG_TRANS_COLOR1);
	writel(lower_32_bits(png->dictionary_dma), png->regs + PNG_RDC_START);
	writel(lower_32_bits(png->filter_dma), png->regs + PNG_FILTER_START);
	writel(lower_32_bits(png->filter_dma) + row - 1, png->regs + PNG_FILTER_END);
	writel(lower_32_bits(target), png->regs + PNG_TARGET_START);
	writel(lower_32_bits(target) + size - 1, png->regs + PNG_TARGET_END);
	writel(stride, png->regs + PNG_STRIDE);
}

int png_decode(struct histb_png_ctx *ctx, const u8 *data,
	       const struct histb_png_image *im,
	       struct vb2_buffer *dst_vb, dma_addr_t target,
	       u32 stride, u32 size)
{
	struct histb_png_dev *png = ctx->png;
	const struct histb_png_format *fmt =
		png_find_capture_format(ctx->capture.pixelformat, png->capture_formats);
	u32 offset = im->idat_offset, remaining = im->idat_length;
	unsigned long deadline = jiffies + msecs_to_jiffies(PNG_TIMEOUT_MS);
	u32 length, status;
	int ret, reset_ret;

	if (!fmt || !target || !IS_ALIGNED(target, 16) ||
	    target > U32_MAX || size - 1 > U32_MAX - target ||
	    (png->gk6323 && (u64)target + size > GK6323_PNG_MAX_DMA))
		return -EINVAL;
	if (png_cancelled(ctx))
		return -ECANCELED;
	lockdep_assert_held(&png->hw_lock);
	if (dst_vb) {
		ret = png_hold_capture(png, dst_vb);
		if (ret)
			return ret;
	}
	ret = reset_control_deassert(png->core_reset);
	if (ret) {
		png_retire_capture(png);
		return ret;
	}
	png_program_hw(png, fmt, im, target, stride, size);
	length = min_t(u32, remaining, PNG_SEGMENT_SIZE);
	png_feed(png, data + offset, length);
	offset += length;
	remaining -= length;
	writel(~0U, png->regs + PNG_INT_MASK);
	png->hw_state = PNG_HW_DMA_RUNNING;
	writel(1, png->regs + PNG_START);

	for (;;) {
		long timeout;

		if (png_cancelled(ctx)) {
			ret = -ECANCELED;
			break;
		}
		timeout = deadline - jiffies;
		if (timeout <= 0) {
			ret = -ETIMEDOUT;
			break;
		}
		timeout = wait_event_timeout(png->wait,
					     atomic_read(&png->status) || png_cancelled(ctx),
					     timeout);
		if (!timeout) {
			ret = -ETIMEDOUT;
			break;
		}
		if (png_cancelled(ctx)) {
			ret = -ECANCELED;
			break;
		}
		status = atomic_xchg(&png->status, 0);
		if (status & PNG_INT_ERROR) {
			dev_dbg(png->dev, "decode error interrupt %#x\n", status);
			ret = -EBADMSG;
			break;
		}
		if (status & PNG_INT_DONE) {
			/* Hardware must not finish before all submitted IDAT bytes. */
			ret = remaining ? -EBADMSG : 0;
			break;
		}
		if (status & PNG_INT_RESUME) {
			/*
			 * Exhausting the final segment raises RESUME before the
			 * output pipeline drains and raises DONE. Do not reset
			 * or replay input: await DONE/ERROR under the same deadline.
			 */
			if (!remaining)
				continue;
			length = min_t(u32, remaining, PNG_SEGMENT_SIZE);
			png_feed(png, data + offset, length);
			offset += length;
			remaining -= length;
			writel(1, png->regs + PNG_RESUME);
		}
	}
	/* Stop DMA before returning buffers, including error/abort/timeout paths. */
	reset_ret = png_drain(png);
	if (reset_ret) {
		dev_err(png->dev, "PNG reset failed: %d; engine stopped\n", reset_ret);
		disable_irq(png->irq);
		png_power_off(png);
		ret = reset_ret;
	} else {
		synchronize_irq(png->irq);
		png->hw_state = PNG_HW_READY;
		png_retire_capture(png);
	}
	return ret;
}

static void png_indices_free(struct histb_png_dev *png)
{
	if (png->indices && !png_dma_busy(png)) {
		dma_free_coherent(png->dev, png->indices_size, png->indices, png->indices_dma);
		png->indices = NULL;
	}
}

void png_free_dma_buffers(struct histb_png_dev *png)
{
	if (png_dma_busy(png))
		return;
	png_retire_capture(png);
	png_indices_free(png);
	if (png->filter) {
		dma_free_coherent(png->dev, png->filter_size,
				  png->filter, png->filter_dma);
		png->filter = NULL;
	}
	if (png->dictionary) {
		dma_free_coherent(png->dev, PNG_RDC_SIZE,
				  png->dictionary, png->dictionary_dma);
		png->dictionary = NULL;
	}
	if (png->segment) {
		dma_free_coherent(png->dev, PNG_SEGMENT_SIZE,
				  png->segment, png->segment_dma);
		png->segment = NULL;
	}
}

static bool png_indices_valid(const struct histb_png_image *im, const u8 *packed,
			      u32 stride)
{
	unsigned int pixels_per_byte = 8 / im->depth;
	unsigned int mask = BIT(im->depth) - 1;
	unsigned int x, y;

	if (im->palette_entries == mask + 1)
		return true;

	/* Indexed PACKSWAP gives the low-group-first order TDE consumes. */
	for (y = 0; y < im->height; y++) {
		const u8 *row = packed + y * stride;

		for (x = 0; x < im->width; x++) {
			unsigned int shift = (x % pixels_per_byte) * im->depth;
			unsigned int index = (row[x / pixels_per_byte] >> shift) & mask;

			if (index >= im->palette_entries)
				return false;
		}
	}
	return true;
}

/* TDE rounds RGB on reduction. PNG packing takes the high bits of each sample. */
static u32 png_palette_mask(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_ARGB444:
	case V4L2_PIX_FMT_XRGB444:
		return 0xfff0f0f0;
	case V4L2_PIX_FMT_ARGB555:
	case V4L2_PIX_FMT_XRGB555:
		return 0xfff8f8f8;
	case V4L2_PIX_FMT_RGB565:
		return 0xfff8fcf8;
	default:
		return U32_MAX;
	}
}

int png_decode_indexed(struct histb_png_ctx *ctx, const u8 *data,
		       const struct histb_png_image *im,
		       struct vb2_v4l2_buffer *dst)
{
	struct histb_png_dev *png = ctx->png;
	u32 mask = png_palette_mask(ctx->capture.pixelformat);
	u32 index_stride = ALIGN(DIV_ROUND_UP(im->width * im->depth, 8), 16);
	u32 index_size = index_stride * im->height;
	__le32 palette[GK_TDE_CLUT_PALETTE_ENTRIES] = { 0 };
	struct gk_tde_clut_job job = {
		.palette = palette,
		.aborting = &ctx->aborting,
		.width = im->width,
		.height = im->height,
		.depth = im->depth,
		.index_stride = index_stride,
		.pixel_stride = ctx->capture.bytesperline,
		.fourcc = ctx->capture.pixelformat,
	};
	int (*expand)(struct device *consumer, const struct gk_tde_clut_job *job);
	unsigned int i;
	int ret;

	/* The indexed path needs CPU-mappable owned CAPTURE memory. */
	if (!IS_ENABLED(CONFIG_VIDEO_GK6323_TDE) || png->capture_formats == 1 ||
	    dst->vb2_buf.memory != VB2_MEMORY_MMAP)
		return -EOPNOTSUPP;
	job.pixels = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!job.pixels)
		return -EFAULT;
	/* Pin the optional supplier without requiring it for ordinary PNGs. */
	expand = symbol_get(gk_tde_blit_indexed);
	if (!expand)
		return -EOPNOTSUPP;
	png_indices_free(png);
	png->indices_size = index_size + PNG_INDEX_GUARD;
	png->indices = dma_alloc_coherent(png->dev, png->indices_size,
					  &png->indices_dma, GFP_KERNEL);
	if (!png->indices) {
		ret = -ENOMEM;
		goto put_tde;
	}
	if (!png->indices_dma || !IS_ALIGNED(png->indices_dma, 16) ||
	    png->indices_dma > U32_MAX ||
	    png->indices_size - 1 > U32_MAX - png->indices_dma ||
	    (png->gk6323 &&
	     (u64)png->indices_dma + png->indices_size > GK6323_PNG_MAX_DMA)) {
		ret = -ERANGE;
		goto free_indices;
	}
	job.indices = png->indices;
	for (i = 0; i < im->palette_entries; i++) {
		const u8 *rgb = im->palette + i * 3;
		u32 r = rgb[0], g = rgb[1], b = rgb[2];
		u32 a = i < im->palette_alpha_entries ? im->palette_alpha[i] : 0xff;

		palette[i] = cpu_to_le32((a << 24 | r << 16 | g << 8 | b) & mask);
	}
	memset(png->indices, 0, index_size);
	memset(png->indices + index_size, 0xa5, PNG_INDEX_GUARD);
	ret = png_decode(ctx, data, im, NULL, png->indices_dma, index_stride, index_size);
	if (ret)
		goto free_indices;
	if (png_cancelled(ctx)) {
		ret = -ECANCELED;
		goto free_indices;
	}
	dma_rmb();
	if (memchr_inv(png->indices + index_size, 0xa5, PNG_INDEX_GUARD))
		ret = -EOVERFLOW;
	else if (!png_indices_valid(im, png->indices, index_stride))
		ret = -EBADMSG;
	else
		ret = expand(png->dev, &job);
free_indices:
	png_indices_free(png);
put_tde:
	symbol_put(gk_tde_blit_indexed);
	return ret;
}

static int png_power_on(struct histb_png_dev *png)
{
	u32 status;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(png->clocks), png->clocks);
	if (ret)
		return ret;
	ret = reset_control_assert(png->core_reset);
	if (ret)
		goto off;
	ret = reset_control_assert(png->smmu_reset);
	if (ret)
		goto off;
	udelay(2);
	ret = reset_control_deassert(png->smmu_reset);
	if (ret)
		goto off;
	if (png->gk6323) {
		writel(0xf, png->regs + PNG_SMMU_INTMASK_NS);
		writel(0xf, png->regs + PNG_SMMU_INTCLR_NS);
		writel(1, png->regs + PNG_SMMU_SCR);
	}
	if (png->hw_state == PNG_HW_DMA_STUCK) {
		/*
		 * Match stock png_set_clock(1): poll PNG_RESET_BUSY only after
		 * SMMU reset is deasserted so the AXI bridge can drain while
		 * core_reset stays asserted.
		 */
		ret = readl_poll_timeout(png->regs + PNG_RESET_BUSY, status,
					 !(status & BIT(0)), 10, 20000);
		if (ret)
			goto off;
		png_retire_capture(png);
	}
	/* Idle baseline: core remains reset. Each job restores the BSP
	 * AXI/timeout/bypass and complete image state before PNG_START.
	 */
	png->hw_state = PNG_HW_READY;
	return 0;
off:
	png_power_off(png);
	return ret;
}

static int png_restart(struct histb_png_dev *png)
{
	int ret;

	lockdep_assert_held(&png->hw_lock);
	if (png->hw_state == PNG_HW_READY)
		return 0;
	if (png->hw_state == PNG_HW_DMA_RUNNING)
		return -EBUSY;
	ret = png_power_on(png);
	if (!ret)
		enable_irq(png->irq);
	return ret;
}

void png_hw_put(struct histb_png_dev *png)
{
	mutex_unlock(&png->hw_lock);
	pm_runtime_mark_last_busy(png->dev);
	pm_runtime_put_autosuspend(png->dev);
}

int png_hw_get(struct histb_png_ctx *ctx)
{
	struct histb_png_dev *png = ctx->png;
	int ret;

	ret = pm_runtime_resume_and_get(png->dev);
	if (ret < 0)
		return ret;
	/* A failed drain can gate the engine inside the autosuspend delay. */
	mutex_lock(&png->hw_lock);
	ret = png_cancelled(ctx) ? -ECANCELED : png_restart(png);
	if (ret)
		png_hw_put(png);
	return ret;
}

static int png_runtime_resume(struct device *dev)
{
	struct histb_png_dev *png = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&png->hw_lock);
	ret = png_restart(png);
	if (ret) {
		dev_err_ratelimited(dev, "PNG power-up failed (%d)\n", ret);
		return -EAGAIN;
	}
	return 0;
}

static int png_runtime_suspend(struct device *dev)
{
	struct histb_png_dev *png = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&png->hw_lock);
	switch (png->hw_state) {
	case PNG_HW_OFF:
		return 0;
	case PNG_HW_DMA_RUNNING:
		return -EBUSY;
	case PNG_HW_DMA_STUCK:
		/* Drain with the IRQ still disabled before dropping the PM domain. */
		ret = png_power_on(png);
		if (ret)
			goto busy;
		break;
	case PNG_HW_READY:
		disable_irq(png->irq);
		break;
	}
	ret = png_drain(png);
	if (!ret)
		ret = reset_control_assert(png->smmu_reset);
	if (ret) {
		png_power_off(png);
		goto busy;
	}
	png_gate_clocks(png);
	return 0;
busy:
	dev_err_ratelimited(dev, "PNG suspend reset failed (%d)\n", ret);
	return -EBUSY;
}

static int __maybe_unused png_suspend(struct device *dev)
{
	struct histb_png_dev *png = dev_get_drvdata(dev);
	int ret;

	/* Workers and IRQ completion do not take the ioctl mutex. Drain an
	 * image (or its explicit timeout/error), not just the M2M scheduling bit.
	 */
	mutex_lock(&png->mutex);
	v4l2_m2m_suspend(png->m2m);
	flush_workqueue(png->workqueue);
	synchronize_irq(png->irq);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(png->m2m);
	mutex_unlock(&png->mutex);
	return ret;
}

static int __maybe_unused png_resume(struct device *dev)
{
	struct histb_png_dev *png = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&png->mutex);
	ret = pm_runtime_force_resume(dev);
	/* The worker can retry runtime power or return the buffers in error. */
	v4l2_m2m_resume(png->m2m);
	return ret;
}

static const struct dev_pm_ops png_pm_ops = {
	SET_RUNTIME_PM_OPS(png_runtime_suspend, png_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(png_suspend, png_resume)
};

static int histb_png_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_png_dev *png;
	struct resource *res;
	int ret;

	/* Hardware bypass addresses are physical; translated DMA is not usable. */
	if (device_iommu_mapped(dev))
		return dev_err_probe(dev, -EINVAL, "PNG requires DMA32 physical bypass\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	png = kzalloc(sizeof(*png), GFP_KERNEL);
	if (!png)
		return -ENOMEM;
	/* Queue DMA allocations can outlive unbind while video fds remain open. */
	png->dev = get_device(dev);
	png->gk6323 = of_device_is_compatible(dev->of_node, "goke,gk6323v100c-png");
	png->capture_formats = png->gk6323 ?
		histb_png_num_capture_formats : 1;
	png->depth_transform = png->capture_formats > 1 ||
		of_device_is_compatible(dev->of_node, "hisilicon,hi3798cv200-png");
	png->trns_red_low = png->depth_transform;
	histb_vb2_isolated_memops_init(&png->cap_memops);
	png->card = of_device_get_match_data(dev);
	if (!png->card)
		png->card = "HiSilicon Hi3798 PNG decoder";
	mutex_init(&png->mutex);
	mutex_init(&png->hw_lock);
	init_waitqueue_head(&png->wait);
	atomic_set(&png->status, 0);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < (png->gk6323 ?
					  GK6323_PNG_SMMU_REG_SIZE : 0x120)) {
		ret = -EINVAL;
		goto free_png;
	}
	png->regs = devm_ioremap_resource(dev, res);
	if (IS_ERR(png->regs)) {
		ret = PTR_ERR(png->regs);
		goto free_png;
	}
	png->clocks[0].id = "smmu";
	png->clocks[1].id = "core";
	ret = clk_bulk_get(dev, ARRAY_SIZE(png->clocks), png->clocks);
	if (ret)
		goto free_png;
	png->core_reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(png->core_reset)) {
		ret = PTR_ERR(png->core_reset);
		goto put_clocks;
	}
	png->smmu_reset = devm_reset_control_get_exclusive(dev, "smmu");
	if (IS_ERR(png->smmu_reset)) {
		ret = PTR_ERR(png->smmu_reset);
		goto put_clocks;
	}
	ret = png_power_on(png);
	if (ret)
		goto put_clocks;
	png->irq = platform_get_irq(pdev, 0);
	if (png->irq < 0) {
		ret = png->irq;
		goto clocks_off;
	}
	png->filter_size = PNG_FILTER_SIZE(png->depth_transform ? 2 : 1);
	png->segment = dma_alloc_coherent(dev, PNG_SEGMENT_SIZE, &png->segment_dma,
					  GFP_KERNEL);
	png->dictionary = dma_alloc_coherent(dev, PNG_RDC_SIZE, &png->dictionary_dma,
					     GFP_KERNEL);
	png->filter = dma_alloc_coherent(dev, png->filter_size,
					 &png->filter_dma, GFP_KERNEL);
	if (!png->segment || !png->dictionary || !png->filter) {
		ret = -ENOMEM;
		goto clocks_off;
	}
	if (png->gk6323 &&
	    (!png->segment_dma ||
	     (u64)png->segment_dma + PNG_SEGMENT_SIZE > GK6323_PNG_MAX_DMA ||
	     !png->dictionary_dma ||
	     (u64)png->dictionary_dma + PNG_RDC_SIZE > GK6323_PNG_MAX_DMA ||
	     !png->filter_dma ||
	     (u64)png->filter_dma + png->filter_size > GK6323_PNG_MAX_DMA)) {
		ret = -ERANGE;
		goto clocks_off;
	}
	ret = devm_request_irq(dev, png->irq, png_irq, 0, dev_name(dev), png);
	if (ret)
		goto clocks_off;
	png->workqueue = alloc_ordered_workqueue("histb-png", WQ_MEM_RECLAIM);
	if (!png->workqueue) {
		ret = -ENOMEM;
		goto free_irq;
	}
	ret = v4l2_device_register(dev, &png->v4l2);
	if (ret)
		goto destroy_queue;
	png->m2m = v4l2_m2m_init(&histb_png_m2m_ops);
	if (IS_ERR(png->m2m)) {
		ret = PTR_ERR(png->m2m);
		goto unregister_v4l2;
	}
	png->v4l2.release = histb_png_device_release;
	strscpy(png->video.name, "histb-png", sizeof(png->video.name));
	png->video.fops = &histb_png_fops;
	png->video.ioctl_ops = &histb_png_ioctl_ops;
	png->video.lock = &png->mutex;
	png->video.v4l2_dev = &png->v4l2;
	png->video.vfl_dir = VFL_DIR_M2M;
	png->video.release = video_device_release_empty;
	png->video.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&png->video, png);
	platform_set_drvdata(pdev, png);
	pm_runtime_set_active(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	/* Video core holds v4l2 while registered or file handles remain open. */
	ret = video_register_device(&png->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		v4l2_m2m_release(png->m2m);
		goto unregister_v4l2;
	}
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	dev_info(dev, "PNG hardware decoder registered as /dev/video%d\n",
		 png->video.num);
	return 0;

unregister_v4l2:
	v4l2_device_unregister(&png->v4l2);
destroy_queue:
	destroy_workqueue(png->workqueue);
free_irq:
	devm_free_irq(dev, png->irq, png);
clocks_off:
	png_power_off(png);
	png_free_dma_buffers(png);
put_clocks:
	clk_bulk_put(ARRAY_SIZE(png->clocks), png->clocks);
free_png:
	put_device(png->dev);
	kfree(png);
	return dev_err_probe(dev, ret, "failed to initialize PNG decoder\n");
}

static void png_quiesce(struct histb_png_dev *png)
{
	lockdep_assert_held(&png->mutex);
	if (png->removing)
		return;
	WRITE_ONCE(png->removing, true);
	wake_up(&png->wait);
	v4l2_m2m_suspend(png->m2m);
	flush_workqueue(png->workqueue);
	pm_runtime_disable(png->dev);
	pm_runtime_dont_use_autosuspend(png->dev);
	png_runtime_suspend(png->dev);
	if (png_dma_busy(png))
		dev_err(png->dev, "retaining PNG DMA allocations after unconfirmed reset\n");
}

static void histb_png_shutdown(struct platform_device *pdev)
{
	struct histb_png_dev *png = platform_get_drvdata(pdev);

	guard(mutex)(&png->mutex);
	histb_vb2_m2m_error_queues(&png->video);
	png_quiesce(png);
}

static void histb_png_remove(struct platform_device *pdev)
{
	struct histb_png_dev *png = platform_get_drvdata(pdev);

	mutex_lock(&png->mutex);
	v4l2_device_disconnect(&png->v4l2);
	histb_vb2_m2m_unregister(&png->video);
	png_quiesce(png);
	devm_free_irq(png->dev, png->irq, png);
	png_indices_free(png);
	mutex_unlock(&png->mutex);
	v4l2_device_unregister(&png->v4l2);
	v4l2_device_put(&png->v4l2);
}

static const struct of_device_id histb_png_of_match[] = {
	{
		.compatible = "hisilicon,hi3798cv200-png",
		.data = "Hi3798CV200 PNG decoder",
	},
	{
		.compatible = "hisilicon,hi3798mv310-png",
		.data = "Hi3798MV310 PNG decoder",
	},
	{
		.compatible = "goke,gk6323v100c-png",
		.data = "GK6323V100C PNG decoder",
	},
	{ }
};
MODULE_DEVICE_TABLE(of, histb_png_of_match);

static struct platform_driver histb_png_driver = {
	.probe = histb_png_probe,
	.remove = histb_png_remove,
	.shutdown = histb_png_shutdown,
	.driver = {
		.name = "histb-png",
		.of_match_table = histb_png_of_match,
		.pm = &png_pm_ops,
	},
};
module_platform_driver(histb_png_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798 and Goke GK6323 PNG hardware decoder");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");

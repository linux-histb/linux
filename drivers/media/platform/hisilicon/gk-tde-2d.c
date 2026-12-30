// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C TDE 2D descriptor builder, CLUT expansion, and GK2D blits.
 */
#include <linux/dma-mapping.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/string.h>

#include <media/gk-tde-scanout.h>

#include "histb-vb2-isolated.h"
#include "gk-tde-clut.h"
#include "gk-tde-hwc-clip.h"
#include "gk-tde-internal.h"

/* Keep the Q20 and Q12 steps below 16 even at exact power-of-two reductions. */
static u32 tde_sample_step(u32 src, u32 dst)
{
	return roundup_pow_of_two(DIV_ROUND_UP(src, 16 * dst - 1));
}

bool tde_scale_fits(u32 sw, u32 sh, u32 dw, u32 dh, u32 pitch, u32 chroma_pitch)
{
	return sw && sh && sw <= TDE_MAX_DIM && sh <= TDE_MAX_DIM &&
	       dw <= TDE_MAX_DIM && dh <= TDE_MAX_DIM && sw <= 255 * dw && sh <= 255 * dh &&
	       max(pitch, chroma_pitch) <= GK_HWC_MAX_PITCH / tde_sample_step(sh, dh);
}

/* SRC2 fetches every Nth row in memory and decimates columns before ZME. */
static void tde_resize(struct gk_tde_dev *tde, u32 sw, u32 sh, u32 dw, u32 dh,
		       u32 components, bool deflicker)
{
	__le32 *src = tde->node + TDE_SRC2 / 4;
	u32 fmt = le32_to_cpu(src[0]) & 0x3f;
	bool yuv = fmt >= 0x20;
	u32 columns = tde_sample_step(sw, dw);
	u32 rows = tde_sample_step(sh, dh);
	u32 width = DIV_ROUND_UP(sw, columns);
	u32 height = sh / rows;
	u32 hctrl = GENMASK(31, 30);
	u32 vctrl = GENMASK(31, 30);
	u32 filter = deflicker ? 7 : yuv ? 3 : components;
	u32 h, v, addr;

	if (fmt == 0x32 || fmt == 0x33) {
		height &= ~1U;
		vctrl |= 9 << 19;
	} else if ((fmt >= 0x20 && fmt <= 0x25) || fmt == 0x31) {
		vctrl |= 8 << 19;
	} else {
		vctrl |= GENMASK(22, 19);
	}
	if (columns > 1)
		tde_put(tde, 0x2a8, BIT(0) | (columns - 1) << 4);
	if (rows > 1) {
		src[3] = cpu_to_le32(le32_to_cpu(src[3]) * rows);
		src[4] = cpu_to_le32(le32_to_cpu(src[4]) * rows);
	}
	h = div_u64((u64)width << 20, dw);
	v = (height << 12) / dh;
	if (yuv && h < BIT(20))
		hctrl |= GENMASK(29, 28);
	if (yuv && v < BIT(12))
		vctrl |= GENMASK(29, 28);
	if (yuv || h != BIT(20)) {
		hctrl |= filter << 25;
		addr = tde->coeff_dma + tde_bank(h) * TDE_COEFF_BANK;
		tde_put(tde, TDE_HCOEF, addr);
		tde_put(tde, TDE_HCOEF + 8, addr);
	}
	if (yuv || deflicker || v != BIT(12)) {
		vctrl |= filter << 23;
		addr = tde->coeff_dma + (deflicker ? 2 : 1) * TDE_COEFF_SIZE +
		       tde_bank(v << 8) * TDE_COEFF_BANK;
		tde_put(tde, TDE_VCOEF, addr);
		tde_put(tde, TDE_VCOEF + 8, addr);
	}
	tde_put(tde, TDE_SRC2 + 20, (height - 1) << 16 | (sw - 1));
	tde_put(tde, TDE_HSCALE, hctrl | h);
	tde_put(tde, TDE_VSCALE, vctrl);
	tde_put(tde, TDE_VSCALE + 4, v);
	tde_put(tde, 0x298, (dh - 1) << 16 | (dw - 1));
	tde_put(tde, 0x29c, (height - 1) << 16 | (width - 1));
	tde_put(tde, 0x2ac, width - 1);
}

/* Full-range RGB to limited-range Rec.709, Q10 matrix and 10-bit DC. */
static void tde_rgb_to_yuv(struct gk_tde_dev *tde)
{
	static const s16 matrix[] = { 188, 629, 63, -103, -347, 450, 450, -409, -41, 0 };
	unsigned int i;

	tde_put(tde, TDE_CSC_MUX, BIT(0));
	tde_put(tde, TDE_CSC, BIT(31));
	tde_put(tde, TDE_CSC + 8, 512 | 512 << 16);
	tde_put(tde, TDE_CSC + 12, 64);
	for (i = 0; i < ARRAY_SIZE(matrix); i += 2)
		tde_put(tde, TDE_CSC + 16 + i * 2,
			(matrix[i] & 0x7fff) | (matrix[i + 1] & 0x7fff) << 16);
}

static void tde_surface(struct gk_tde_dev *tde, u32 base, u32 flags,
			const struct v4l2_pix_format *fmt, dma_addr_t address)
{
	const struct gk_tde_format *format = tde_find_format(fmt->pixelformat);

	tde_put(tde, base, TDE_ENABLE | flags | format->control);
	tde_put(tde, base + 4, lower_32_bits(address));
	tde_put(tde, base + 12, fmt->bytesperline);
	tde_put(tde, base + 20, tde_size(fmt));
}

static void tde_init_blit(struct gk_tde_dev *tde, const struct v4l2_pix_format *out,
			  dma_addr_t dst)
{
	memset(tde->node, 0, TDE_NODE_SIZE);
	tde_surface(tde, TDE_DST, TDE_DST_BYPASS, out, dst);
	tde_put(tde, TDE_DST + 24, 0xff);
	tde_put(tde, TDE_INT_EN, TDE_IRQS);
}

/*
 * The 256-pixel stripe projection works within one descriptor window.
 * Carry neighbours across larger 1:1 tiles for chroma interpolation.
 */
#define TDE_MARGIN 16U

struct tde_span {
	u32 start;
	u32 size;
	u32 skip;
	u32 valid;
};

static struct tde_span tde_span(u32 pos, u32 length)
{
	u32 left = pos ? TDE_MARGIN : 0;
	u32 size = min(length - pos + left, (u32)TDE_MAX_DIM);
	u32 right = pos + size - left < length ? TDE_MARGIN : 0;

	return (struct tde_span) {
		.start = pos - left, .size = size, .skip = left,
		.valid = size - left - right,
	};
}

static void tde_yuv_src(struct gk_tde_dev *tde, u32 control, u32 luma, u32 pitch,
			u32 chroma, u32 c_pitch)
{
	tde_put(tde, TDE_SRC2, TDE_ENABLE | BIT(21) | control);
	tde_put(tde, TDE_SRC2 + 4, luma);
	tde_put(tde, TDE_SRC2 + 8, chroma);
	tde_put(tde, TDE_SRC2 + 12, pitch);
	tde_put(tde, TDE_SRC2 + 16, c_pitch);
	tde_put(tde, TDE_SRC2 + 28, 0xff00);
	gk_tde_hwc_yuv_to_rgb(tde->node);
	tde_put(tde, TDE_ALU, 0x82200000);
	tde_put(tde, TDE_BLEND2, 0xff00);
	tde_put(tde, TDE_BYPASS, 0xffff0000 | BIT(2) | BIT(3));
}

int tde_yuv_blit(struct gk_tde_ctx *ctx, const struct gk_tde_yuv_format *fmt,
		 dma_addr_t src, dma_addr_t dst)
{
	struct gk_tde_dev *tde = ctx->tde;
	const struct v4l2_pix_format *in = &ctx->output;
	struct v4l2_pix_format tile = ctx->capture;
	u32 cpp = tde_find_format(tile.pixelformat)->cpp;
	u32 stride = in->bytesperline;
	u32 c_pitch = fmt->hsub ? tde_chroma_stride(stride, fmt->hsub) : 0;
	bool scale = in->width != tile.width || in->height != tile.height;
	struct tde_span x, y;
	u32 left, top;

	for (top = 0; top < ctx->capture.height; top += y.valid) {
		y = tde_span(top, ctx->capture.height);
		tile.height = y.size;
		for (left = 0; left < ctx->capture.width; left += x.valid) {
			u32 chroma = 0, luma, sw, sh;
			bool clip;
			int ret;

			x = tde_span(left, ctx->capture.width);
			tile.width = x.size;
			sw = scale ? in->width : x.size;
			sh = scale ? in->height : y.size;
			luma = src + y.start * stride + x.start * fmt->cpp;
			if (fmt->hsub)
				chroma = src + stride * in->height + y.start / fmt->vsub * c_pitch +
					 x.start * 2 / fmt->hsub;
			tde_init_blit(tde, &tile, dst + y.start * tile.bytesperline +
				      x.start * cpp);
			if (tile.pixelformat == V4L2_PIX_FMT_ARGB555)
				tde_put(tde, TDE_DST + 24, v4l2_ctrl_g_ctrl(ctx->alpha_threshold));
			tde_yuv_src(tde, fmt->control, luma, stride, chroma, c_pitch);
			tde_resize(tde, sw, sh, x.size, y.size, 0, false);
			clip = x.size != x.valid || y.size != y.valid;
			if (clip)
				gk_tde_hwc_set_out_clip(tde->node, x.skip, y.skip,
							x.valid, y.valid, false);
			ret = tde_execute_src2_sliced(tde, &ctx->aborting, sw, x.size, clip);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static void tde_direct_src(struct gk_tde_dev *tde, const struct v4l2_pix_format *in,
			   dma_addr_t src, u32 scan)
{
	tde_surface(tde, TDE_SRC1, TDE_DIRECT | scan, in, src);
	tde_put(tde, TDE_BYPASS, 0xffff0000 | BIT(0));
}

void tde_build(struct gk_tde_ctx *ctx, dma_addr_t src, dma_addr_t dst,
	       bool fill, u32 scan)
{
	struct gk_tde_dev *tde = ctx->tde;
	struct v4l2_pix_format *in = &ctx->output;
	struct v4l2_pix_format *out = &ctx->capture;
	bool scale = in->width != out->width || in->height != out->height;
	bool blend = out->pixelformat == V4L2_PIX_FMT_XBGR32;
	u32 bypass = 0xffff0000;

	tde_init_blit(tde, out, dst);
	if (out->pixelformat == V4L2_PIX_FMT_ARGB555)
		tde_put(tde, TDE_DST + 24, v4l2_ctrl_g_ctrl(ctx->alpha_threshold));
	if (fill) {
		tde_put(tde, TDE_SRC1, TDE_ENABLE | TDE_DIRECT | TDE_FILL);
		tde_put(tde, TDE_SRC1 + 24, 0xff000000 | v4l2_ctrl_g_ctrl(ctx->background));
	} else if (tde_direct_copy(ctx)) {
		/* The scan bits reverse within the rectangle at its usual base. */
		tde_direct_src(tde, in, src, scan);
		return;
	} else {
		tde_surface(tde, TDE_SRC2, 0, in, src);
		tde_put(tde, TDE_SRC2 + 28, 0xff00);
		bypass |= BIT(2) | BIT(3);
		if (scale)
			tde_resize(tde, in->width, in->height, out->width, out->height,
				   v4l2_ctrl_g_ctrl(ctx->filter), false);
		if (out->pixelformat == V4L2_PIX_FMT_VUYA32)
			tde_rgb_to_yuv(tde);
		if (blend) {
			/* Source-over against an opaque, already filled destination. */
			tde_surface(tde, TDE_SRC1, 0, out, dst);
			bypass |= BIT(0);
			tde_put(tde, TDE_ALU, 0x82600000);
			tde_put(tde, TDE_BLEND1, 5 << 4 | BIT(1));
			tde_put(tde, TDE_BLEND2, 0xff00 | 4 << 4 | BIT(1));
		} else {
			tde_put(tde, TDE_ALU, 0x82200000);
			tde_put(tde, TDE_BLEND2, 0xff00);
		}
	}
	tde_put(tde, TDE_BYPASS, bypass);
}

void tde_readback_free(struct gk_tde_dev *tde)
{
	lockdep_assert_held(&tde->hw_lock);
	if (!tde->readback)
		return;
	dma_free_noncoherent(tde->dev, tde->readback_size, tde->readback,
			     tde->readback_dma, DMA_FROM_DEVICE);
	tde->readback = NULL;
}

static int tde_readback(struct gk_tde_dev *tde, dma_addr_t src, u32 pitch, u32 rows)
{
	struct v4l2_pix_format fmt = {
		.pixelformat = V4L2_PIX_FMT_ABGR32,
		.width = pitch / 4,
		.height = rows,
		.bytesperline = pitch,
	};
	size_t size = pitch * rows;
	int ret;

	lockdep_assert_held(&tde->hw_lock);
	if (tde->readback && tde->readback_size < size)
		tde_readback_free(tde);
	if (!tde->readback) {
		tde->readback = dma_alloc_noncoherent(tde->dev, size, &tde->readback_dma,
						      DMA_FROM_DEVICE, GFP_KERNEL);
		if (!tde->readback)
			return -ENOMEM;
		tde->readback_size = size;
		if (!tde->readback_dma || (u64)tde->readback_dma + size > TDE_MAX_DMA) {
			tde_readback_free(tde);
			return -ERANGE;
		}
		/* Only allocation dirties these pages. Subsequent CPU access is read-only. */
		dma_sync_single_for_device(tde->dev, tde->readback_dma, size, DMA_FROM_DEVICE);
	}

	/* SRC1 direct mode moves opaque words without colour or alpha conversion. */
	tde_init_blit(tde, &fmt, tde->readback_dma);
	tde_direct_src(tde, &fmt, src, 0);
	ret = tde_execute(tde, NULL, false, tde->node_dma);
	if (!ret)
		dma_sync_single_for_cpu(tde->dev, tde->readback_dma, size, DMA_FROM_DEVICE);
	return ret;
}

int gk_tde_readback(struct device *consumer, struct dma_buf *src,
		    u32 offset, u32 pitch, u32 rows,
		    void (*consume)(void *context, const u8 *data), void *context)
{
	struct histb_vb2_pin *pin;
	struct gk_tde_dev *tde;
	struct device *dev;
	dma_addr_t dma;
	int ret = -EBUSY;

	if (!IS_ALIGNED(offset, 16) || !IS_ALIGNED(pitch, 32) || pitch < 64 ||
	    pitch > TDE_MAX_DIM * 4 || rows < 16 || rows > TDE_MAX_DIM ||
	    (u64)offset + pitch * rows > src->size)
		return -EINVAL;

	dev = tde_get_engine(consumer);
	if (!dev)
		return -ENODEV;
	if (!device_trylock(dev))
		goto out;
	ret = -ENODEV;
	if (dev->driver != &gk_tde_driver.driver)
		goto unlock;
	tde = dev_get_drvdata(dev);
	pin = histb_dmabuf_pin(src, dev, DMA_TO_DEVICE);
	if (IS_ERR(pin)) {
		ret = PTR_ERR(pin);
		goto unlock;
	}
	dma = sg_dma_address(pin->sgt->sgl);
	ret = -ERANGE;
	if (pin->sgt->nents != 1 || !dma || !IS_ALIGNED(dma, 16) ||
	    (u64)dma + offset + pitch * rows > TDE_MAX_DMA)
		goto unpin;
	ret = tde_hw_get(tde, NULL);
	if (ret)
		goto unpin;
	ret = tde_readback(tde, dma + offset, pitch, rows);
	if (!ret)
		consume(context, tde->readback);
	if (tde_hw_dma_busy(tde)) {
		list_add_tail(&pin->list, &tde->quarantine);
		pin = NULL;
	}
	tde_hw_put(tde);
unpin:
	if (pin)
		histb_dmabuf_unpin(pin);
unlock:
	device_unlock(dev);
out:
	put_device(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(gk_tde_readback);

struct tde_2d_state {
	const struct tde_2d_packet *p;
	size_t bytes;
	size_t dst_off;
	u32 dst_stride;
	u32 w, h;
	u32 s1_off, s1_stride;
	u32 s2_off, s2_stride, s2_w, s2_h, s2_c_off, s2_c_stride, s2_fmt;
	u32 op, flags;
	u32 bypass;
	u32 win_x, win_y, win_w, win_h;
};

static int tde_2d_prep_argb(struct gk_tde_dev *tde, struct tde_2d_state *st)
{
	const struct tde_2d_packet *p = st->p;
	bool pattern = st->op == TDE2D_OP_PATTERN_FILL || (st->flags & TDE2D_FLAG_PATTERN);
	u32 w = st->s2_w, h = st->s2_h;

	/* The factory pattern path caps the row width independently of DST. */
	if (pattern) {
		if (st->s2_fmt || !w || w > TDE_PATTERN_MAX_WIDTH || !h || h > TDE_MAX_DIM)
			return -EINVAL;
	} else if (st->op == TDE2D_OP_COLORIZE) {
		w = st->w;
		h = st->h;
	} else if (w != st->w || h != st->h) {
		return -EINVAL;
	}
	if (!tde_hwc_plane_fits(st->s2_off, st->s2_stride, w * 4, h, sizeof(*p), st->bytes))
		return -EINVAL;

	/* A repeat larger than DST can stall the fetcher before its first wrap. */
	w = min(w, st->w);
	h = min(h, st->h);
	tde_put(tde, TDE_SRC2, TDE_ENABLE | (pattern ? TDE_SRC2_PATTERN : 0));
	tde_put(tde, TDE_SRC2 + 4, lower_32_bits(tde->bounce_dma + st->s2_off));
	tde_put(tde, TDE_SRC2 + 12, st->s2_stride);
	tde_put(tde, TDE_SRC2 + 20, ((h - 1) << 16) | (w - 1));
	tde_put(tde, TDE_SRC2 + 28, 0xff00);
	st->bypass |= BIT(2) | BIT(3);
	if (st->op == TDE2D_OP_PATTERN_FILL || st->op == TDE2D_OP_COLORIZE) {
		tde_put(tde, TDE_ALU, 0x82200000);
		tde_put(tde, TDE_BLEND2, 0xff00);
		if (st->op == TDE2D_OP_COLORIZE)
			tde_put(tde, 0x308, BIT(31) | (le32_to_cpu(p->color) & 0xffffff));
		return 0;
	}

	if ((st->op == TDE2D_OP_COLORKEY && ((le32_to_cpu(p->ck_ctrl) >> 8) & 0x3) == 1) ||
	    !tde_hwc_plane_fits(st->s1_off, st->s1_stride, st->w * 4, st->h,
				sizeof(*p), st->bytes))
		return -EINVAL;
	tde_put(tde, TDE_SRC1, TDE_ENABLE);
	tde_put(tde, TDE_SRC1 + 4, lower_32_bits(tde->bounce_dma + st->s1_off));
	tde_put(tde, TDE_SRC1 + 12, st->s1_stride);
	tde_put(tde, TDE_SRC1 + 20, ((st->h - 1) << 16) | (st->w - 1));
	st->bypass |= BIT(0);
	if (st->op == TDE2D_OP_ROP) {
		u32 rop = le32_to_cpu(p->rop) & 0xff;

		if (st->flags & TDE2D_FLAG_ALPHA_ROP)
			rop |= BIT(31);
		/* alu_mode = 2 (0x82400000) selects hardware ROP in TDE_ALU. */
		tde_put(tde, TDE_ALU, 0x82400000);
		tde_put(tde, 0x30c, rop);
		return 0;
	}
	tde_put(tde, TDE_ALU, 0x82600000);
	tde_put(tde, TDE_BLEND1, le32_to_cpu(p->blend1));
	tde_put(tde, TDE_BLEND2, le32_to_cpu(p->blend2));
	if (st->op == TDE2D_OP_COLORKEY) {
		tde_put(tde, 0x310, BIT(31) | (le32_to_cpu(p->ck_ctrl) & 0x3ff));
		/* Stock 0x54dc44..0x54dcac: 0x314=CK_MIN, 0x318=CK_MAX, 0x31c=CK_MASK. */
		tde_put(tde, 0x314, le32_to_cpu(p->ck_min));
		tde_put(tde, 0x318, le32_to_cpu(p->ck_max));
		tde_put(tde, 0x31c, le32_to_cpu(p->ck_mask));
	}
	return 0;
}

static int tde_2d_prep_filtered(struct gk_tde_dev *tde, struct tde_2d_state *st)
{
	bool deflicker = st->op == TDE2D_OP_DEFLICKER;
	u32 fmt = deflicker ? 0 : st->s2_fmt;
	bool packed = fmt >= 0x20 && fmt <= 0x25;
	bool semiplanar = fmt >= 0x31 && fmt <= 0x34;
	u32 hsub = packed || fmt == 0x31 || fmt == 0x33 ? 2 : 1;
	u32 vsub = fmt == 0x32 || fmt == 0x33 ? 2 : 1;
	u32 cpp = deflicker ? 4 : packed ? 2 : 1;
	u32 luma, chroma = 0;

	if ((!deflicker && !packed && !semiplanar && fmt != 0x30) ||
	    st->s2_w % hsub || st->s2_h % vsub ||
	    !tde_scale_fits(st->s2_w, st->s2_h, st->w, st->h, st->s2_stride,
			    semiplanar ? st->s2_c_stride : 0) ||
	    !tde_hwc_plane_fits(st->s2_off, st->s2_stride, st->s2_w * cpp, st->s2_h,
				sizeof(*st->p), st->bytes))
		return -EINVAL;
	if (semiplanar) {
		if (!tde_hwc_plane_fits(st->s2_c_off, st->s2_c_stride, st->s2_w * 2 / hsub,
					st->s2_h / vsub, sizeof(*st->p), st->bytes))
			return -EINVAL;
		if (st->flags & TDE2D_FLAG_SWAP_CHROMA)
			fmt |= BIT(11);
		chroma = lower_32_bits(tde->bounce_dma + st->s2_c_off);
	} else if (!deflicker && (st->s2_c_off || st->s2_c_stride ||
				  (st->flags & TDE2D_FLAG_SWAP_CHROMA))) {
		return -EINVAL;
	}
	luma = lower_32_bits(tde->bounce_dma + st->s2_off);
	if (deflicker) {
		tde_put(tde, TDE_SRC2, TDE_ENABLE);
		tde_put(tde, TDE_SRC2 + 4, luma);
		tde_put(tde, TDE_SRC2 + 12, st->s2_stride);
		tde_put(tde, TDE_SRC2 + 28, 0xff00);
		tde_put(tde, TDE_ALU, 0x82200000);
		tde_put(tde, TDE_BLEND2, 0xff00);
	} else {
		tde_yuv_src(tde, fmt, luma, st->s2_stride, chroma, st->s2_c_stride);
	}
	tde_resize(tde, st->s2_w, st->s2_h, st->w, st->h, 0, deflicker);
	st->bypass |= BIT(2) | BIT(3);
	return 0;
}

static int tde_2d_prep_overlap(struct gk_tde_dev *tde, struct tde_2d_state *st)
{
	const struct tde_2d_packet *p = st->p;
	u32 sx = le32_to_cpu(p->ov_src_x), sy = le32_to_cpu(p->ov_src_y);
	u32 dx = le32_to_cpu(p->ov_dst_x), dy = le32_to_cpu(p->ov_dst_y);
	u32 rw = le32_to_cpu(p->ov_w), rh = le32_to_cpu(p->ov_h);
	u32 scan = 0;

	if (!gk_tde_hwc_rect_fits(sx, sy, rw, rh, st->w, st->h) ||
	    !gk_tde_hwc_rect_fits(dx, dy, rw, rh, st->w, st->h))
		return -EINVAL;
	if (dy > sy)
		scan |= TDE_SCAN_UP;
	if (dx > sx)
		scan |= TDE_SCAN_LEFT;
	/* Both SRC1 and DST traverse in the same reverse direction on overlap. */
	tde_put(tde, TDE_SRC1, TDE_ENABLE | TDE_DIRECT | scan);
	tde_put(tde, TDE_SRC1 + 4,
		lower_32_bits(tde->bounce_dma + st->dst_off + sy * st->dst_stride + sx * 4));
	tde_put(tde, TDE_SRC1 + 12, st->dst_stride);
	tde_put(tde, TDE_SRC1 + 20, ((rh - 1) << 16) | (rw - 1));
	tde_put(tde, TDE_DST, TDE_ENABLE | TDE_DST_BYPASS | scan);
	tde_put(tde, TDE_DST + 4,
		lower_32_bits(tde->bounce_dma + st->dst_off + dy * st->dst_stride + dx * 4));
	tde_put(tde, TDE_DST + 12, st->dst_stride);
	tde_put(tde, TDE_DST + 20, ((rh - 1) << 16) | (rw - 1));
	st->win_x = dx;
	st->win_y = dy;
	st->win_w = rw;
	st->win_h = rh;
	st->bypass |= BIT(0);
	return 0;
}

static int tde_2d_prepare_op(struct gk_tde_dev *tde, struct tde_2d_state *st)
{
	const struct tde_2d_packet *p = st->p;

	switch (st->op) {
	case TDE2D_OP_QUICK_FILL:
		tde_put(tde, TDE_SRC1, TDE_ENABLE | TDE_DIRECT | TDE_FILL);
		tde_put(tde, TDE_SRC1 + 24, le32_to_cpu(p->color));
		return 0;
	case TDE2D_OP_SOLID_DRAW:
		if (!st->s1_off ||
		    !tde_hwc_plane_fits(st->s1_off, st->s1_stride, st->w * 4, st->h,
					sizeof(*p), st->bytes))
			return -EINVAL;
		tde_put(tde, TDE_SRC1, TDE_ENABLE);
		tde_put(tde, TDE_SRC1 + 4, lower_32_bits(tde->bounce_dma + st->s1_off));
		tde_put(tde, TDE_SRC1 + 12, st->s1_stride);
		tde_put(tde, TDE_SRC1 + 20, ((st->h - 1) << 16) | (st->w - 1));
		tde_put(tde, TDE_SRC2, TDE_ENABLE | TDE_DIRECT);
		tde_put(tde, TDE_SRC2 + 20, ((st->h - 1) << 16) | (st->w - 1));
		tde_put(tde, TDE_SRC2 + 24, le32_to_cpu(p->color));
		tde_put(tde, TDE_SRC2 + 28, 0xff00);
		tde_put(tde, TDE_ALU, 0x82600000);
		tde_put(tde, TDE_BLEND1, le32_to_cpu(p->blend1));
		tde_put(tde, TDE_BLEND2, le32_to_cpu(p->blend2));
		st->bypass |= BIT(0) | BIT(2) | BIT(3);
		return 0;
	case TDE2D_OP_ALPHA_BLEND:
	case TDE2D_OP_ROP:
	case TDE2D_OP_COLORKEY:
	case TDE2D_OP_COLORIZE:
	case TDE2D_OP_PATTERN_FILL:
		return tde_2d_prep_argb(tde, st);
	case TDE2D_OP_CLUT: {
		u32 depth = st->s2_c_stride;
		u32 row_bytes = DIV_ROUND_UP(st->w * depth, 8);

		if ((depth != 1 && depth != 2 && depth != 4 && depth != 8) ||
		    !tde_hwc_plane_fits(st->s2_off, st->s2_stride, row_bytes, st->h,
					sizeof(*p), st->bytes) ||
		    st->s2_c_off < sizeof(*p) || !IS_ALIGNED(st->s2_c_off, 16) ||
		    (u64)st->s2_c_off + TDE_CLUT_PALETTE_SIZE > st->bytes)
			return -EINVAL;
		/* Match stock tde_hal_set_src2: active-low BIT(18)=0 selects 0..255 alpha. */
		tde_put(tde, TDE_SRC2, TDE_ENABLE | (16 + ilog2(depth)));
		tde_put(tde, TDE_SRC2 + 4, lower_32_bits(tde->bounce_dma + st->s2_off));
		tde_put(tde, TDE_SRC2 + 12, st->s2_stride);
		tde_put(tde, TDE_SRC2 + 20, ((st->h - 1) << 16) | (st->w - 1));
		tde_put(tde, TDE_SRC2 + 28, 0xff00);
		tde_put(tde, TDE_ALU, 0x82200000);
		tde_put(tde, TDE_BLEND2, 0xff00);
		tde_put(tde, TDE_CLUT_ADDR, lower_32_bits(tde->bounce_dma + st->s2_c_off));
		st->bypass |= BIT(2) | BIT(3);
		return 0;
	}
	case TDE2D_OP_DEFLICKER:
	case TDE2D_OP_MB_BLIT:
		return tde_2d_prep_filtered(tde, st);
	case TDE2D_OP_OVERLAP_COPY:
		return tde_2d_prep_overlap(tde, st);
	default:
		return -EINVAL;
	}
}

static int tde_2d_apply_clip(struct gk_tde_dev *tde,
			     const struct tde_2d_state *st, bool *skip_hw)
{
	u32 cx = le32_to_cpu(st->p->clip_x), cy = le32_to_cpu(st->p->clip_y);
	u32 cw = le32_to_cpu(st->p->clip_w), ch = le32_to_cpu(st->p->clip_h);
	u32 ix1, iy1, ix2, iy2;

	if (!gk_tde_hwc_rect_fits(cx, cy, cw, ch, st->w, st->h))
		return -EINVAL;
	ix1 = max(cx, st->win_x);
	iy1 = max(cy, st->win_y);
	ix2 = min(cx + cw, st->win_x + st->win_w);
	iy2 = min(cy + ch, st->win_y + st->win_h);
	if (ix1 < ix2 && iy1 < iy2) {
		gk_tde_hwc_set_out_clip(tde->node, ix1 - st->win_x, iy1 - st->win_y,
					ix2 - ix1, iy2 - iy1,
					!!(st->flags & TDE2D_FLAG_CLIP_OUT));
	} else if (!(st->flags & TDE2D_FLAG_CLIP_OUT)) {
		*skip_hw = true;
	}
	return 0;
}

int tde_2d_blit(struct gk_tde_ctx *ctx, struct vb2_buffer *src,
		struct vb2_buffer *dst)
{
	struct gk_tde_dev *tde = ctx->tde;
	const struct v4l2_pix_format *out = &ctx->capture;
	const void *input = vb2_plane_vaddr(src, 0);
	void *output = vb2_plane_vaddr(dst, 0);
	size_t bytes = vb2_get_plane_payload(src, 0);
	struct tde_2d_packet p;
	struct tde_2d_state st;
	u32 dst_size, s1_h;
	size_t data_off;
	bool skip_hw = false;
	u8 *bounce;
	int ret;

	if (out->pixelformat != V4L2_PIX_FMT_ABGR32 || !input || !output ||
	    bytes < sizeof(p) || bytes > ctx->output.sizeimage)
		return -EINVAL;
	memcpy(&p, input, sizeof(p));
	if (le32_to_cpu(p.version) != 1)
		return -EINVAL;

	st = (struct tde_2d_state) {
		.p = &p,
		.bytes = bytes,
		.dst_stride = le32_to_cpu(p.dst_stride) ?: out->bytesperline,
		.w = out->width,
		.h = out->height,
		.s1_off = le32_to_cpu(p.src1_off),
		.s1_stride = le32_to_cpu(p.src1_stride),
		.s2_off = le32_to_cpu(p.src2_off),
		.s2_stride = le32_to_cpu(p.src2_stride),
		.s2_w = le32_to_cpu(p.src2_w),
		.s2_h = le32_to_cpu(p.src2_h),
		.s2_c_off = le32_to_cpu(p.src2_c_off),
		.s2_c_stride = le32_to_cpu(p.src2_c_stride),
		.s2_fmt = le32_to_cpu(p.src2_fmt),
		.op = le32_to_cpu(p.op),
		.flags = le32_to_cpu(p.flags),
		.bypass = 0xffff0000,
		.win_w = out->width,
		.win_h = out->height,
	};
	s1_h = le32_to_cpu(p.src1_h);

	if (st.dst_stride < st.w * 4 || !IS_ALIGNED(st.dst_stride, 16) ||
	    st.dst_stride > GK_HWC_MAX_PITCH)
		return -EINVAL;
	dst_size = st.dst_stride * st.h;

	data_off = ALIGN(bytes, 16);
	st.dst_off = ALIGN(data_off + TDE_DMA_GUARD, 16);
	ret = tde_bounce_alloc(tde, st.dst_off + dst_size + TDE_DMA_GUARD);
	if (ret)
		return ret;
	bounce = tde->bounce;
	memcpy(bounce, input, bytes);
	memset(bounce + bytes, 0, data_off - bytes);
	memset(bounce + st.dst_off - TDE_DMA_GUARD, 0xa5, TDE_DMA_GUARD);
	memset(bounce + st.dst_off, 0, dst_size);
	memset(bounce + st.dst_off + dst_size, 0xa5, TDE_DMA_GUARD);

	/* Pre-seed dst from src1 for clipping / overlap-copy verification. */
	if (st.s1_off && st.s1_stride && s1_h) {
		if (!tde_hwc_plane_fits(st.s1_off, st.s1_stride, st.w * 4, st.h,
					sizeof(p), bytes)) {
			ret = -EINVAL;
			goto free_bounce;
		}
		if (st.op == TDE2D_OP_OVERLAP_COPY || (st.flags & TDE2D_FLAG_CLIP)) {
			unsigned int y;

			for (y = 0; y < st.h; y++)
				memcpy(bounce + st.dst_off + y * st.dst_stride,
				       bounce + st.s1_off + y * st.s1_stride, st.w * 4);
		}
	}

	memset(tde->node, 0, TDE_NODE_SIZE);
	tde_put(tde, TDE_DST, TDE_ENABLE | TDE_DST_BYPASS);
	tde_put(tde, TDE_DST + 4, lower_32_bits(tde->bounce_dma + st.dst_off));
	tde_put(tde, TDE_DST + 12, st.dst_stride);
	tde_put(tde, TDE_DST + 20, ((st.h - 1) << 16) | (st.w - 1));
	tde_put(tde, TDE_DST + 24, 0xff);

	ret = tde_2d_prepare_op(tde, &st);
	if (ret)
		goto free_bounce;
	if (st.flags & TDE2D_FLAG_CLIP) {
		ret = tde_2d_apply_clip(tde, &st, &skip_hw);
		if (ret)
			goto free_bounce;
	}

	tde_put(tde, TDE_BYPASS, st.bypass);
	tde_put(tde, TDE_INT_EN, TDE_IRQS);
	if (skip_hw)
		ret = 0;
	else if (st.op == TDE2D_OP_DEFLICKER || st.op == TDE2D_OP_MB_BLIT)
		ret = tde_execute_src2_sliced(tde, &ctx->aborting, st.s2_w, st.w,
					      !!(st.flags & TDE2D_FLAG_CLIP));
	else
		ret = tde_execute(tde, &ctx->aborting, false, tde->node_dma);
	if (!ret) {
		dma_rmb();
		if (memchr_inv(bounce + st.dst_off - TDE_DMA_GUARD, 0xa5, TDE_DMA_GUARD) ||
		    memchr_inv(bounce + st.dst_off + dst_size, 0xa5, TDE_DMA_GUARD)) {
			ret = -EOVERFLOW;
		} else if (st.dst_stride == out->bytesperline) {
			memcpy(output, bounce + st.dst_off, out->sizeimage);
		} else {
			unsigned int y;

			for (y = 0; y < st.h; y++)
				memcpy(output + y * out->bytesperline,
				       bounce + st.dst_off + y * st.dst_stride, st.w * 4);
		}
	}
free_bounce:
	tde_bounce_free(tde);
	return ret;
}

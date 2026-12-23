// SPDX-License-Identifier: GPL-2.0-only
/* Goke GK6323V100C two-dimensional graphics engine. */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-tde-coeff.h"

#define TDE_HEAD		0x04fc
#define TDE_START		0x0500
#define TDE_STATUS		0x0504
#define TDE_ACK			0x0508
#define TDE_LIST_CTRL		0x0514
#define TDE_BUS_CTRL		0x0600
#define TDE_BUSY		0x4000
#define TDE_SMMU		0xf000
#define TDE_SMMU_BYPASS		BIT(0)
#define TDE_INT_DONE		BIT(0)
#define TDE_INT_TIMEOUT		BIT(1)
#define TDE_INT_ERROR		BIT(2)
#define TDE_IRQS		(TDE_INT_DONE | TDE_INT_TIMEOUT | TDE_INT_ERROR)
#define TDE_CRG_STATUS		0x174
#define TDE_RESET_OK		BIT(5)

/* Each descriptor mirrors the register image up to the list pointer. */
#define TDE_SRC1		0x000
#define TDE_SRC2		0x040
#define TDE_DST			0x1c0
#define TDE_ENABLE		BIT(31)
#define TDE_DIRECT		BIT(29)
#define TDE_FILL		BIT(30)
#define TDE_DST_BYPASS		GENMASK(28, 27)
#define TDE_BYPASS		0x1fc
#define TDE_CSC			0x230
#define TDE_CSC_MUX		0x2b0
#define TDE_HSCALE		0x280
#define TDE_VSCALE		0x28c
#define TDE_ALU			0x300
#define TDE_BLEND1		0x320
#define TDE_BLEND2		0x328
#define TDE_HCOEF		0x490
#define TDE_VCOEF		0x494
#define TDE_INT_EN		0x4f8
#define TDE_COEFF_BANK		256
#define TDE_COEFF_SIZE		(7 * TDE_COEFF_BANK)
#define TDE_MAX_DIM		4096
#define TDE_NODE_SIZE		0x510

struct gk_tde_dev {
	struct device *dev;
	void __iomem *regs;
	struct regmap *crg;
	struct clk_bulk_data clocks[2];
	struct reset_control *core_reset;
	struct reset_control *smmu_reset;
	int irq;
	/* Serializes video ioctls, both queues and device teardown. */
	struct mutex mutex;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	struct workqueue_struct *workqueue;
	wait_queue_head_t wait;
	atomic_t status;
	bool needs_reset;
	bool removing;
	__le32 *node;
	dma_addr_t node_dma;
	dma_addr_t coeff_dma;
};

struct gk_tde_ctx {
	struct v4l2_fh fh;
	struct gk_tde_dev *tde;
	struct v4l2_pix_format output;
	struct v4l2_pix_format capture;
	struct work_struct work;
	struct v4l2_ctrl_handler controls;
	struct v4l2_ctrl *background;
	bool aborting;
	u32 sequence;
};

static struct gk_tde_ctx *tde_ctx(void *priv)
{
	return container_of(priv, struct gk_tde_ctx, fh);
}

static void tde_put(struct gk_tde_dev *tde, unsigned int reg, u32 value)
{
	tde->node[reg / 4] = cpu_to_le32(value);
}

static u32 tde_size(const struct v4l2_pix_format *fmt)
{
	return (fmt->height - 1) << 16 | (fmt->width - 1);
}

static unsigned int tde_bank(u32 ratio)
{
	if (ratio < BIT(20))
		return 0;
	if (ratio == BIT(20))
		return 1;
	if (ratio <= 0x155555)
		return 2;
	if (ratio <= 0x200000)
		return 3;
	if (ratio <= 0x307c1f)
		return 4;
	if (ratio <= 0x400000)
		return 5;
	return 6;
}

static void tde_resize(struct gk_tde_ctx *ctx)
{
	struct gk_tde_dev *tde = ctx->tde;
	struct v4l2_pix_format *in = &ctx->output;
	struct v4l2_pix_format *out = &ctx->capture;
	u32 h = div_u64((u64)in->width << 20, out->width);
	u32 v = (in->height << 12) / out->height;
	u32 hctrl = GENMASK(31, 30);
	u32 vctrl = GENMASK(31, 30) | GENMASK(22, 19);
	u32 addr;

	if (h != BIT(20)) {
		hctrl |= GENMASK(2, 1) << 24;
		addr = tde->coeff_dma + tde_bank(h) * TDE_COEFF_BANK;
		tde_put(tde, TDE_HCOEF, addr);
		tde_put(tde, TDE_HCOEF + 8, addr);
	}
	if (v != BIT(12)) {
		vctrl |= GENMASK(24, 23);
		addr = tde->coeff_dma + TDE_COEFF_SIZE + tde_bank(v << 8) * TDE_COEFF_BANK;
		tde_put(tde, TDE_VCOEF, addr);
		tde_put(tde, TDE_VCOEF + 8, addr);
	}
	tde_put(tde, TDE_HSCALE, hctrl | h);
	tde_put(tde, TDE_VSCALE, vctrl);
	tde_put(tde, TDE_VSCALE + 4, v);
	tde_put(tde, 0x298, tde_size(out));
	tde_put(tde, 0x29c, tde_size(in));
	tde_put(tde, 0x2ac, in->width - 1);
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
	u32 format = 0;

	/*
	 * ICSC outputs (R=Y, G=U, B=V, A=A), so dst_fmt=0 with argb_order=0
	 * writes little-endian [V, U, Y, A] for V4L2_PIX_FMT_VUYA32 (stock
	 * argb_order=23 produces vendor [Y, U, A, V] for HI_TDE2_COLOR_FMT_AYCbCr8888).
	 */
	/* Factory g_en_tde_common_drv_color_fmt: 0=ARGB8888, 6=RGB444, 8=RGB565. */
	if (fmt->pixelformat == V4L2_PIX_FMT_RGB565)
		format = 8;
	tde_put(tde, base, TDE_ENABLE | flags | format);
	tde_put(tde, base + 4, lower_32_bits(address));
	tde_put(tde, base + 12, fmt->bytesperline);
	tde_put(tde, base + 20, tde_size(fmt));
}

static void tde_build(struct gk_tde_ctx *ctx, dma_addr_t src, dma_addr_t dst, bool fill)
{
	struct gk_tde_dev *tde = ctx->tde;
	struct v4l2_pix_format *in = &ctx->output;
	struct v4l2_pix_format *out = &ctx->capture;
	bool scale = in->width != out->width || in->height != out->height;
	bool blend = out->pixelformat == V4L2_PIX_FMT_XBGR32;
	u32 bypass = 0xffff0000;

	memset(tde->node, 0, TDE_NODE_SIZE);
	tde_surface(tde, TDE_DST, TDE_DST_BYPASS, out, dst);
	tde_put(tde, TDE_DST + 24, 0xff);
	if (fill) {
		tde_put(tde, TDE_SRC1, TDE_ENABLE | TDE_DIRECT | TDE_FILL);
		tde_put(tde, TDE_SRC1 + 24, 0xff000000 | v4l2_ctrl_g_ctrl(ctx->background));
	} else if (!scale && in->pixelformat == out->pixelformat) {
		tde_surface(tde, TDE_SRC1, TDE_DIRECT, in, src);
		bypass |= BIT(0);
	} else {
		tde_surface(tde, TDE_SRC2, 0, in, src);
		tde_put(tde, TDE_SRC2 + 28, 0xff00);
		bypass |= BIT(2) | BIT(3);
		if (scale)
			tde_resize(ctx);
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
	tde_put(tde, TDE_INT_EN, TDE_IRQS);
}

static irqreturn_t tde_irq(int irq, void *priv)
{
	struct gk_tde_dev *tde = priv;
	u32 status = readl(tde->regs + TDE_STATUS) & TDE_IRQS;

	if (!status)
		return IRQ_NONE;
	writel(TDE_IRQS, tde->regs + TDE_ACK);
	atomic_or(status, &tde->status);
	wake_up(&tde->wait);
	return IRQ_HANDLED;
}

static int tde_reset(struct gk_tde_dev *tde)
{
	u32 val;
	int ret;

	ret = reset_control_assert(tde->core_reset);
	if (ret)
		return ret;
	ret = reset_control_assert(tde->smmu_reset);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(tde->crg, TDE_CRG_STATUS, val,
				       val & TDE_RESET_OK, 10, 100000);
	if (ret)
		return ret;
	/*
	 * Stock tde_hal_set_clock writes 0xffffffff to TDE_BASE (0xf8c10000)
	 * while reset is asserted and polls for zero before gating clocks off.
	 */
	writel(0xffffffff, tde->regs + TDE_SRC1);
	return readl_poll_timeout(tde->regs + TDE_SRC1, val, !val, 100, 10000);
}

static int tde_hw_init(struct gk_tde_dev *tde)
{
	void __iomem *base = tde->regs;
	int ret;

	ret = tde_reset(tde);
	if (ret)
		return ret;
	ret = reset_control_deassert(tde->core_reset);
	if (ret)
		return ret;
	ret = reset_control_deassert(tde->smmu_reset);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	writel(TDE_SMMU_BYPASS, base + TDE_SMMU);
	writel(TDE_IRQS, base + TDE_ACK);
	writel(0, base + TDE_HEAD);
	writel(0x03006466, base + TDE_LIST_CTRL);
	writel(0x66, base + TDE_BUS_CTRL);
	tde->needs_reset = false;
	return 0;
}

static int tde_execute(struct gk_tde_ctx *ctx)
{
	struct gk_tde_dev *tde = ctx->tde;
	void __iomem *base = tde->regs;
	u32 val;
	int ret;

	if (tde->needs_reset) {
		ret = tde_hw_init(tde);
		if (ret)
			return ret;
	}
	writel(TDE_IRQS, base + TDE_ACK);
	atomic_set(&tde->status, 0);
	enable_irq(tde->irq);
	writel(lower_32_bits(tde->node_dma), base + TDE_HEAD);
	writel(1, base + TDE_START);

	ret = wait_event_timeout(tde->wait, atomic_read(&tde->status) ||
				 READ_ONCE(ctx->aborting) || READ_ONCE(tde->removing),
				 msecs_to_jiffies(500));
	disable_irq(tde->irq);
	if (!ret) {
		tde->needs_reset = true;
		tde_reset(tde);
		return -ETIMEDOUT;
	}
	if (READ_ONCE(ctx->aborting) || READ_ONCE(tde->removing)) {
		tde->needs_reset = true;
		tde_reset(tde);
		return -ECANCELED;
	}
	val = atomic_read(&tde->status);
	if (val & TDE_INT_ERROR) {
		tde->needs_reset = true;
		tde_reset(tde);
		return -EIO;
	}
	if ((val & TDE_INT_TIMEOUT) || !(val & TDE_INT_DONE)) {
		tde->needs_reset = true;
		tde_reset(tde);
		return -ETIMEDOUT;
	}

	ret = readl_poll_timeout(base + TDE_BUSY, val, !(val & BIT(0)), 10, 100000);
	if (ret) {
		tde->needs_reset = true;
		tde_reset(tde);
	}
	return ret;
}

static int tde_run(struct gk_tde_ctx *ctx, dma_addr_t src, dma_addr_t dst)
{
	struct gk_tde_dev *tde = ctx->tde;
	int ret = 0;

	if (READ_ONCE(ctx->aborting) || READ_ONCE(tde->removing))
		return -ECANCELED;
	if (src < dst + ctx->capture.sizeimage && dst < src + ctx->output.sizeimage)
		return -EINVAL;
	ret = pm_runtime_resume_and_get(tde->dev);
	if (ret < 0)
		return ret;
	if (ctx->capture.pixelformat == V4L2_PIX_FMT_XBGR32) {
		tde_build(ctx, src, dst, true);
		ret = tde_execute(ctx);
	}
	if (!ret) {
		tde_build(ctx, src, dst, false);
		ret = tde_execute(ctx);
	}
	pm_runtime_mark_last_busy(tde->dev);
	pm_runtime_put_autosuspend(tde->dev);
	return ret;
}

static void tde_work(struct work_struct *work)
{
	struct gk_tde_ctx *ctx = container_of(work, struct gk_tde_ctx, work);
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	int ret;

	ret = tde_run(ctx, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
		      vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	src->sequence = ctx->sequence++;
	dst->sequence = src->sequence;
	dst->field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : ctx->capture.sizeimage);
	v4l2_m2m_buf_done_and_job_finish(ctx->tde->m2m, ctx->fh.m2m_ctx,
					 ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void tde_device_run(void *priv)
{
	struct gk_tde_ctx *ctx = priv;

	queue_work(ctx->tde->workqueue, &ctx->work);
}

static void tde_job_abort(void *priv)
{
	struct gk_tde_ctx *ctx = priv;

	WRITE_ONCE(ctx->aborting, true);
	wake_up(&ctx->tde->wait);
}

static int tde_queue_setup(struct vb2_queue *q, unsigned int *count,
			   unsigned int *planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->output.sizeimage :
		ctx->capture.sizeimage;

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int tde_buffer_prepare(struct vb2_buffer *vb)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool output = V4L2_TYPE_IS_OUTPUT(vb->type);
	u32 size = output ? ctx->output.sizeimage : ctx->capture.sizeimage;
	dma_addr_t addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	if (!IS_ALIGNED(addr, 16) || !addr || upper_32_bits(addr + size - 1))
		return -EINVAL;
	if (vb2_plane_size(vb, 0) < size || vb->planes[0].data_offset)
		return -EINVAL;
	if (output) {
		if (vb2_get_plane_payload(vb, 0) != size)
			return -EINVAL;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void tde_buffer_queue(struct vb2_buffer *vb)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int tde_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(q);

	if (ctx->output.width >= 16 * ctx->capture.width ||
	    ctx->output.height >= 16 * ctx->capture.height) {
		struct vb2_v4l2_buffer *buf;

		while ((buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(buf, VB2_BUF_STATE_QUEUED);
		return -EINVAL;
	}
	ctx->sequence = 0;
	WRITE_ONCE(ctx->aborting, false);
	return 0;
}

static void tde_stop_streaming(struct vb2_queue *q)
{
	struct gk_tde_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	/* The M2M cancel hook already waited for worker/DMA completion. */
	for (;;) {
		buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!buf)
			break;
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops tde_queue_ops = {
	.queue_setup = tde_queue_setup,
	.buf_prepare = tde_buffer_prepare,
	.buf_queue = tde_buffer_queue,
	.start_streaming = tde_start_streaming,
	.stop_streaming = tde_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int tde_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct gk_tde_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->bidirectional = i;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &tde_queue_ops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->tde->mutex;
		q->dev = ctx->tde->dev;
		q->gfp_flags = GFP_DMA32;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int tde_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct gk_tde_dev *tde = video_drvdata(file);

	strscpy(cap->driver, "gk-tde", sizeof(cap->driver));
	strscpy(cap->card, "GK6323 TDE", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(tde->dev));
	return 0;
}

static const u32 tde_formats[] = {
	V4L2_PIX_FMT_ABGR32, V4L2_PIX_FMT_RGB565,
	V4L2_PIX_FMT_XBGR32, V4L2_PIX_FMT_VUYA32,
};

static int tde_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(tde_formats) ||
	    (V4L2_TYPE_IS_OUTPUT(f->type) && f->index >= 2))
		return -EINVAL;
	f->pixelformat = tde_formats[f->index];
	return 0;
}

static int tde_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	unsigned int i;
	bool yuv;

	for (i = 0; i < (output ? 2 : ARRAY_SIZE(tde_formats)); i++)
		if (pix->pixelformat == tde_formats[i])
			break;
	if (i == (output ? 2 : ARRAY_SIZE(tde_formats)))
		pix->pixelformat = tde_formats[0];

	yuv = pix->pixelformat == V4L2_PIX_FMT_VUYA32;
	pix->width = ALIGN(clamp(pix->width, 16U, TDE_MAX_DIM), 8);
	pix->height = clamp(pix->height, 16U, TDE_MAX_DIM);
	pix->bytesperline = pix->width * (pix->pixelformat == V4L2_PIX_FMT_RGB565 ? 2 : 4);
	pix->sizeimage = pix->height * pix->bytesperline;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->xfer_func = V4L2_XFER_FUNC_709;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_709;
	pix->quantization = yuv ? V4L2_QUANTIZATION_LIM_RANGE : V4L2_QUANTIZATION_FULL_RANGE;
	pix->flags = 0;
	return 0;
}

static int tde_get_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_tde_ctx *ctx = tde_ctx(file_to_v4l2_fh(file));

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->output : ctx->capture;
	return 0;
}

static int tde_set_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_tde_ctx *ctx = tde_ctx(file_to_v4l2_fh(file));
	int ret;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	ret = tde_try_fmt(file, priv, f);
	if (ret)
		return ret;
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		ctx->output = f->fmt.pix;
	else
		ctx->capture = f->fmt.pix;
	return 0;
}

static const struct v4l2_ioctl_ops tde_ioctl_ops = {
	.vidioc_querycap = tde_querycap,
	.vidioc_enum_fmt_vid_cap = tde_enum_fmt,
	.vidioc_enum_fmt_vid_out = tde_enum_fmt,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_g_fmt_vid_cap = tde_get_fmt,
	.vidioc_g_fmt_vid_out = tde_get_fmt,
	.vidioc_try_fmt_vid_cap = tde_try_fmt,
	.vidioc_try_fmt_vid_out = tde_try_fmt,
	.vidioc_s_fmt_vid_cap = tde_set_fmt,
	.vidioc_s_fmt_vid_out = tde_set_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int tde_open(struct file *file)
{
	struct gk_tde_dev *tde = video_drvdata(file);
	struct gk_tde_ctx *ctx;
	struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	int ret;

	if (mutex_lock_interruptible(&tde->mutex))
		return -ERESTARTSYS;
	if (READ_ONCE(tde->removing)) {
		ret = -ENODEV;
		goto unlock;
	}
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ret = -ENOMEM;
		goto unlock;
	}
	ctx->tde = tde;
	INIT_WORK(&ctx->work, tde_work);
	v4l2_fh_init(&ctx->fh, &tde->video);
	file->private_data = &ctx->fh;
	fmt.fmt.pix.width = 640;
	fmt.fmt.pix.height = 480;
	v4l2_ctrl_handler_init(&ctx->controls, 1);
	ctx->background = v4l2_ctrl_new_std(&ctx->controls, NULL, V4L2_CID_BG_COLOR,
					    0, 0xffffff, 1, 0);
	if (ctx->controls.error) {
		ret = ctx->controls.error;
		goto free_ctx;
	}
	ctx->fh.ctrl_handler = &ctx->controls;
	tde_try_fmt(file, &ctx->fh, &fmt);
	ctx->output = fmt.fmt.pix;
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	tde_try_fmt(file, &ctx->fh, &fmt);
	ctx->capture = fmt.fmt.pix;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(tde->m2m, ctx, tde_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}
	v4l2_fh_add(&ctx->fh, file);
	ret = 0;
	goto unlock;

free_ctx:
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
unlock:
	mutex_unlock(&tde->mutex);
	return ret;
}

static int tde_release(struct file *file)
{
	struct gk_tde_ctx *ctx = tde_ctx(file->private_data);
	struct gk_tde_dev *tde = ctx->tde;

	mutex_lock(&tde->mutex);
	/* Cancel scheduling while the M2M context still exists, then join the
	 * completion helper's tail before releasing that context.
	 */
	v4l2_m2m_streamoff(file, ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	flush_work(&ctx->work);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_ctrl_handler_free(&ctx->controls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&tde->mutex);
	return 0;
}

static const struct v4l2_file_operations tde_fops = {
	.owner = THIS_MODULE,
	.open = tde_open,
	.release = tde_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct v4l2_m2m_ops tde_m2m_ops = {
	.device_run = tde_device_run,
	.job_abort = tde_job_abort,
};

static void tde_device_release(struct v4l2_device *v4l2)
{
	struct gk_tde_dev *tde = container_of(v4l2, struct gk_tde_dev, v4l2);

	v4l2_m2m_release(tde->m2m);
	destroy_workqueue(tde->workqueue);
	put_device(tde->dev);
	kfree(tde);
}

static int tde_runtime_resume(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(tde->clocks), tde->clocks);
	if (ret)
		return ret;
	ret = tde_hw_init(tde);
	if (ret)
		clk_bulk_disable_unprepare(ARRAY_SIZE(tde->clocks), tde->clocks);
	return ret;
}

static int tde_runtime_suspend(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	ret = tde_reset(tde);
	if (ret)
		dev_warn(dev, "TDE reset failed on suspend: %d\n", ret);
	clk_bulk_disable_unprepare(ARRAY_SIZE(tde->clocks), tde->clocks);
	return 0;
}

static int tde_suspend(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);

	v4l2_m2m_suspend(tde->m2m);
	return pm_runtime_force_suspend(dev);
}

static int tde_resume(struct device *dev)
{
	struct gk_tde_dev *tde = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	v4l2_m2m_resume(tde->m2m);
	return 0;
}

static const struct dev_pm_ops tde_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(tde_suspend, tde_resume)
	RUNTIME_PM_OPS(tde_runtime_suspend, tde_runtime_resume, NULL)
};

static int tde_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk_tde_dev *tde;
	unsigned int i, j;
	__le32 *coeff;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	tde = kzalloc(sizeof(*tde), GFP_KERNEL);
	if (!tde)
		return -ENOMEM;
	tde->dev = get_device(dev);
	mutex_init(&tde->mutex);
	init_waitqueue_head(&tde->wait);
	tde->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tde->regs)) {
		ret = PTR_ERR(tde->regs);
		goto free_tde;
	}
	tde->crg = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,crg");
	if (IS_ERR(tde->crg)) {
		ret = PTR_ERR(tde->crg);
		goto free_tde;
	}
	tde->clocks[0].id = "smmu";
	tde->clocks[1].id = "core";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(tde->clocks), tde->clocks);
	if (ret)
		goto free_tde;
	tde->core_reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(tde->core_reset)) {
		ret = PTR_ERR(tde->core_reset);
		goto free_tde;
	}
	tde->smmu_reset = devm_reset_control_get_exclusive(dev, "smmu");
	if (IS_ERR(tde->smmu_reset)) {
		ret = PTR_ERR(tde->smmu_reset);
		goto free_tde;
	}
	tde->irq = platform_get_irq(pdev, 0);
	if (tde->irq < 0) {
		ret = tde->irq;
		goto free_tde;
	}
	tde->node = dmam_alloc_coherent(dev, TDE_NODE_SIZE, &tde->node_dma, GFP_KERNEL);
	coeff = dmam_alloc_coherent(dev, 2 * TDE_COEFF_SIZE, &tde->coeff_dma, GFP_KERNEL);
	if (!tde->node || !coeff) {
		ret = -ENOMEM;
		goto free_tde;
	}
	for (i = 0; i < ARRAY_SIZE(tde_horizontal); i++) {
		for (j = 0; j < ARRAY_SIZE(tde_horizontal[i]); j++)
			coeff[j] = cpu_to_le32(tde_horizontal[i][j]);
		for (j = 0; j < ARRAY_SIZE(tde_vertical[i]); j++)
			coeff[TDE_COEFF_SIZE / 4 + j] = cpu_to_le32(tde_vertical[i][j]);
		coeff += TDE_COEFF_BANK / 4;
	}
	ret = devm_request_irq(dev, tde->irq, tde_irq, IRQF_NO_AUTOEN, dev_name(dev), tde);
	if (ret)
		goto free_tde;
	tde->workqueue = alloc_ordered_workqueue("gk-tde", WQ_MEM_RECLAIM);
	if (!tde->workqueue) {
		ret = -ENOMEM;
		goto free_irq;
	}
	ret = v4l2_device_register(dev, &tde->v4l2);
	if (ret)
		goto destroy_queue;
	tde->m2m = v4l2_m2m_init(&tde_m2m_ops);
	if (IS_ERR(tde->m2m)) {
		ret = PTR_ERR(tde->m2m);
		goto unregister_v4l2;
	}
	tde->v4l2.release = tde_device_release;
	strscpy(tde->video.name, "gk-tde", sizeof(tde->video.name));
	tde->video.fops = &tde_fops;
	tde->video.ioctl_ops = &tde_ioctl_ops;
	tde->video.lock = &tde->mutex;
	tde->video.v4l2_dev = &tde->v4l2;
	tde->video.vfl_dir = VFL_DIR_M2M;
	tde->video.release = video_device_release_empty;
	tde->video.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&tde->video, tde);
	platform_set_drvdata(pdev, tde);
	pm_runtime_set_autosuspend_delay(dev, 500);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);
	/* Video core holds v4l2 while registered or file handles remain open. */
	ret = video_register_device(&tde->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
		v4l2_m2m_release(tde->m2m);
		goto unregister_v4l2;
	}
	return 0;

unregister_v4l2:
	v4l2_device_unregister(&tde->v4l2);
destroy_queue:
	destroy_workqueue(tde->workqueue);
free_irq:
	devm_free_irq(dev, tde->irq, tde);
free_tde:
	put_device(tde->dev);
	kfree(tde);
	return dev_err_probe(dev, ret, "failed to initialize graphics engine\n");
}

static void gk_tde_remove(struct platform_device *pdev)
{
	struct gk_tde_dev *tde = platform_get_drvdata(pdev);

	mutex_lock(&tde->mutex);
	WRITE_ONCE(tde->removing, true);
	v4l2_device_disconnect(&tde->v4l2);
	wake_up(&tde->wait);
	v4l2_m2m_suspend(tde->m2m);
	flush_workqueue(tde->workqueue);
	pm_runtime_dont_use_autosuspend(tde->dev);
	pm_runtime_disable(tde->dev);
	if (!pm_runtime_status_suspended(tde->dev))
		tde_runtime_suspend(tde->dev);
	devm_free_irq(tde->dev, tde->irq, tde);
	mutex_unlock(&tde->mutex);
	video_unregister_device(&tde->video);
	v4l2_device_unregister(&tde->v4l2);
	v4l2_device_put(&tde->v4l2);
}

static const struct of_device_id tde_of_match[] = {
	{ .compatible = "goke,gk6323v100c-tde" },
	{ }
};
MODULE_DEVICE_TABLE(of, tde_of_match);

static struct platform_driver tde_driver = {
	.probe = tde_probe,
	.remove = gk_tde_remove,
	.driver = {
		.name = "gk-tde",
		.of_match_table = tde_of_match,
		.pm = pm_ptr(&tde_pm_ops),
	},
};
module_platform_driver(tde_driver);

MODULE_DESCRIPTION("Goke GK6323V100C two-dimensional graphics engine");
MODULE_LICENSE("GPL");

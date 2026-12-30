// SPDX-License-Identifier: GPL-2.0-only
/* GK6323 TDE palette expansion for the on-chip PNG decoder. */
#include <linux/dma-mapping.h>
#include <linux/log2.h>
#include <linux/of.h>

#include "gk-tde-clut.h"
#include "gk-tde-internal.h"

static int tde_clut_tile(struct gk_tde_dev *tde, const struct gk_tde_clut_job *job,
			 const struct gk_tde_format *fmt, u32 dst, u32 x, u32 rows)
{
	u32 width = min(job->width - x, (u32)TDE_MAX_DIM);
	u32 size = (rows - 1) << 16 | (width - 1);
	u32 palette = lower_32_bits(tde->bounce_dma);

	memset(tde->node, 0, TDE_NODE_SIZE);
	/* Tiles start on byte boundaries at every supported index depth. */
	tde_put(tde, TDE_SRC2, TDE_ENABLE | (16 + ilog2(job->depth)));
	tde_put(tde, TDE_SRC2 + 4, palette + TDE_CLUT_PALETTE_SIZE + x * job->depth / 8);
	tde_put(tde, TDE_SRC2 + 12, job->index_stride);
	tde_put(tde, TDE_SRC2 + 20, size);
	tde_put(tde, TDE_SRC2 + 28, 0xff00);
	tde_put(tde, TDE_DST, TDE_ENABLE | TDE_DST_BYPASS | fmt->control);
	tde_put(tde, TDE_DST + 4, dst + x * fmt->cpp);
	tde_put(tde, TDE_DST + 12, job->pixel_stride);
	tde_put(tde, TDE_DST + 20, size);
	tde_put(tde, TDE_DST + 24, 128);
	tde_put(tde, TDE_ALU, 0x82200000);
	tde_put(tde, TDE_BLEND2, 0xff00);
	tde_put(tde, TDE_BYPASS, 0xffff0000 | BIT(2) | BIT(3));
	tde_put(tde, TDE_CLUT_ADDR, palette);
	tde_put(tde, TDE_INT_EN, TDE_IRQS);
	return tde_execute(tde, job->aborting, false, tde->node_dma);
}

static int tde_clut_blit(struct gk_tde_dev *tde, const struct gk_tde_clut_job *job,
			 const struct gk_tde_format *fmt)
{
	u32 pitch = job->index_stride + job->pixel_stride;
	u32 band = min3(job->height, (u32)TDE_MAX_DIM, (u32)SZ_16M / pitch);
	u32 offset = TDE_CLUT_PALETTE_SIZE + band * job->index_stride;
	u32 x, y;
	u8 *pixels;
	int ret;

	lockdep_assert_held(&tde->hw_lock);
	/* Bound CMA use and retain private DMA storage if the blitter cannot reset. */
	ret = tde_bounce_alloc(tde, TDE_CLUT_PALETTE_SIZE + band * pitch + TDE_DMA_GUARD);
	if (ret)
		return ret;
	pixels = tde->bounce + offset;
	memcpy(tde->bounce, job->palette, TDE_CLUT_PALETTE_SIZE);

	for (y = 0; y < job->height; y += band) {
		u32 rows = min(job->height - y, band);
		u32 bytes = rows * job->pixel_stride;

		memcpy(tde->bounce + TDE_CLUT_PALETTE_SIZE, job->indices + y * job->index_stride,
		       rows * job->index_stride);
		memset(pixels, 0, bytes);
		memset(pixels + bytes, 0xa5, TDE_DMA_GUARD);
		for (x = 0; x < job->width; x += TDE_MAX_DIM) {
			ret = tde_clut_tile(tde, job, fmt, lower_32_bits(tde->bounce_dma + offset),
					    x, rows);
			if (ret)
				goto out;
		}
		dma_rmb();
		if (memchr_inv(pixels + bytes, 0xa5, TDE_DMA_GUARD)) {
			ret = -EOVERFLOW;
			goto out;
		}
		memcpy(job->pixels + y * job->pixel_stride, pixels, bytes);
	}
out:
	tde_bounce_free(tde);
	return ret;
}

int gk_tde_blit_indexed(struct device *consumer, const struct gk_tde_clut_job *job)
{
	const struct gk_tde_format *fmt = tde_find_format(job->fourcc);
	struct device *dev;
	struct gk_tde_dev *tde;
	int ret = -ENODEV;

	if (!of_device_is_compatible(consumer->of_node, "goke,gk6323v100c-png"))
		return -ENODEV;
	if (!job->width || !job->height || job->width > GK_TDE_CLUT_MAX_DIM ||
	    job->height > GK_TDE_CLUT_MAX_DIM ||
	    (job->depth != 1 && job->depth != 2 && job->depth != 4 && job->depth != 8) ||
	    job->index_stride != ALIGN(DIV_ROUND_UP(job->width * job->depth, 8), 16) ||
	    !fmt || job->pixel_stride != ALIGN(job->width * fmt->cpp, 16) ||
	    !job->indices || !job->palette || !job->pixels)
		return -EINVAL;
	dev = tde_get_engine(consumer);
	if (!dev)
		return -ENODEV;
	device_lock(dev);
	if (dev->driver != &gk_tde_driver.driver)
		goto unlock_dev;
	tde = dev_get_drvdata(dev);
	if (!tde)
		goto unlock_dev;
	ret = tde_hw_get(tde, job->aborting);
	if (ret)
		goto unlock_dev;
	ret = tde_clut_blit(tde, job, fmt);
	tde_hw_put(tde);
unlock_dev:
	device_unlock(dev);
	put_device(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(gk_tde_blit_indexed);

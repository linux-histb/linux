/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GK_TDE_SCANOUT_H
#define GK_TDE_SCANOUT_H

#include <linux/types.h>

struct device;
struct dma_buf;

/**
 * struct gk_tde_scanout_job - CPU buffers for a GK6323 G0 compression job
 * @src: input pixels in little-endian B, G, R, X order
 * @src_size: bytes accessible from @src, including any input row padding
 * @dst: destination for the complete AR header, AR payload, GB header and GB payload
 * @dst_size: bytes available at @dst
 * @width: canvas width in pixels, even and from 32 to 1920
 * @height: canvas height in lines, from 32 to 1080
 * @pitch: byte distance between consecutive input rows
 */
struct gk_tde_scanout_job {
	const void *src;
	size_t src_size;
	void *dst;
	size_t dst_size;
	u32 width;
	u32 height;
	u32 pitch;
};

/* Submit one opaque full-canvas layer, ignoring X in the source. May sleep. */
int gk_tde_compress_scanout(struct device *consumer,
			  const struct gk_tde_scanout_job *job);

/* The read-only CPU mapping is valid only for the duration of consume(). */
int gk_tde_readback(struct device *consumer, struct dma_buf *src,
		    u32 offset, u32 pitch, u32 rows,
		    void (*consume)(void *context, const u8 *data), void *context);

#endif

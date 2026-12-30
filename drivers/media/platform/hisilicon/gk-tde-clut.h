/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef GK_TDE_CLUT_H
#define GK_TDE_CLUT_H

#include <linux/types.h>

#define GK_TDE_CLUT_MAX_DIM 8191U
#define GK_TDE_CLUT_PALETTE_ENTRIES 256U

struct device;

struct gk_tde_clut_job {
	const u8 *indices;
	u8 *pixels;
	const __le32 *palette;
	const bool *aborting;
	u32 width;
	u32 height;
	u32 depth;
	u32 index_stride;
	u32 pixel_stride;
	u32 fourcc;
};

int gk_tde_blit_indexed(struct device *consumer, const struct gk_tde_clut_job *job);

#endif

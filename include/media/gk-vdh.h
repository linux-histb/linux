/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MEDIA_GK_VDH_H
#define _MEDIA_GK_VDH_H

#include <linux/types.h>

/* GK6323 leaves aligned rows intact and rounds others to an odd multiple of 256. */
static inline u32 gk_vdec_vdh_pitch(u32 width)
{
	if (width & 255U)
		return (width & ~255U) + ((width & 256U) ? 512U : 256U);
	return width;
}

#endif

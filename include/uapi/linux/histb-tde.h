/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_HISTB_TDE_H
#define _UAPI_LINUX_HISTB_TDE_H

#include <linux/videodev2.h>

/* One little-endian RGB565 word followed by an eight-bit alpha sample. */
#define V4L2_PIX_FMT_HISTB_ARGB8565 v4l2_fourcc('G', 'K', '8', '6')

/* Full-width CrCb pairs at half the luma row count, as produced by JPGD. */
#define V4L2_PIX_FMT_HISTB_422V v4l2_fourcc('G', 'K', '4', 'V')

/* Eight-bit source alpha cutoff for the one-bit alpha of ARGB555. */
#define V4L2_CID_HISTB_TDE_ALPHA_THRESHOLD V4L2_CID_USER_HISTB_TDE_BASE

/* Select the components filtered by the horizontal and vertical scalers. */
#define V4L2_CID_HISTB_TDE_FILTER_COMPONENTS (V4L2_CID_USER_HISTB_TDE_BASE + 1)
#define V4L2_HISTB_TDE_FILTER_RGB	(1U << 0)
#define V4L2_HISTB_TDE_FILTER_ALPHA	(1U << 1)

#endif

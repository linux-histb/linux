/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_HISTB_JPGD_H
#define _UAPI_LINUX_HISTB_JPGD_H

#include <linux/types.h>
#include <linux/videodev2.h>

/* GK6323, per file handle. Copy from v4l2_event.u.data with memcpy(). */
#define V4L2_EVENT_HISTB_JPGD_LUMA	(V4L2_EVENT_PRIVATE_START + 0)
#define V4L2_EVENT_HISTB_JPGD_LINES	(V4L2_EVENT_PRIVATE_START + 1)

/*
 * CAPTURE sequence and index. Dimensions include complete, scaled MCUs.
 * LUMA reports the sum over that rectangle after successful completion.
 * LINES reports a mid-frame snapshot on native, unscaled output only.
 * Buffer ownership stays with the decoder until DQBUF.
 */
struct histb_jpgd_event {
	__u32 sequence;
	__u32 index;
	__u32 width;
	__u32 height;
	__u32 y_lines;
	__u32 uv_lines;
	__u64 luma_sum;
};

#endif

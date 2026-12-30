.. SPDX-License-Identifier: GPL-2.0

GK6323 JPEG decoder events
==========================

The ``histb-jpgd`` memory-to-memory decoder on GK6323 provides two optional
events in ``<linux/histb-jpgd.h>``. Subscribe with ``VIDIOC_SUBSCRIBE_EVENT``
using ID zero before queueing frames. Each subscription applies to its own
file handle. The driver samples subscriptions at job launch. The event
queue holds 32 reports per type. Check the event sequence for gaps if
the reader falls behind.

Use ``POLLPRI`` and ``VIDIOC_DQEVENT``. Copy ``u.data`` into a
``struct histb_jpgd_event``. Its ``index`` and ``sequence`` identify the
CAPTURE buffer, independently of the event sequence. ``width`` and
``height`` describe the decoded luma rectangle, rounded up to complete
JPEG minimum coded units before applying the scale factor. These dimensions
exclude any additional DMA stride and buffer alignment.

``V4L2_EVENT_HISTB_JPGD_LUMA``
    A successful decode reports the sum of all luma samples in this
    rectangle in ``luma_sum``. For example, a 641 by 479 image with
    4:2:0 sampling at half size reports a 328 by 240 rectangle.
    The two line counts are zero.

``V4L2_EVENT_HISTB_JPGD_LINES``
    The decoder signals a progress threshold after eight MCU rows on
    unscaled native output. The snapshot reports the current luma and
    chroma row counts in ``y_lines`` and ``uv_lines``. Grayscale reports
    zero chroma rows. ``luma_sum`` is zero. No intermediate event is
    guaranteed for short frames or if completion overtakes the interrupt.
    Scaling and conversion to a different chroma sampling disable this
    notification.

Progress is advisory. Keep the CAPTURE buffer queued and wait for
``VIDIOC_DQBUF`` before accessing the pixels. Check ``V4L2_BUF_FLAG_ERROR``
even if the decoder previously reported progress.

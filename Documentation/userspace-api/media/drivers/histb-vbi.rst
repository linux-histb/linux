.. SPDX-License-Identifier: GPL-2.0

GK6323 sliced VBI output
========================

With V4L2 enabled, the HiSTB VDP driver registers a writable
``/dev/vbiX`` device for a GK6323 composite connector described by the
device tree. HDMI and composite share one timing generator. Select the
composite connector and its TV mode with DRM first. ``VIDIOC_G_STD``
reports the selected standard. ``VIDIOC_S_STD`` only accepts a matching
standard. Writes return ``ENOLINK`` while composite output is inactive.

Negotiate ``V4L2_BUF_TYPE_SLICED_VBI_OUTPUT`` as described in :ref:`sliced`.
PAL supports Teletext B on lines 7 through 22 in both fields and WSS on
line 23 in the first field. NTSC-M supports closed captions on line 21
in both fields. Output activation resets the format to the services of
the active standard.

Each write submits one frame in field and line order. An empty packet
with a negotiated field and line and ID zero clears that line. A pending
frame makes nonblocking writes return ``EAGAIN``. Wait for ``POLLOUT`` to
queue another. The driver applies a frame at vertical blanking. When
no new frame arrives it retains WSS and stops captions and teletext.
Switching outputs discards pending data.

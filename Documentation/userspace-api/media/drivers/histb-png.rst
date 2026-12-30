.. SPDX-License-Identifier: GPL-2.0

GK6323 indexed PNG decoding
===========================

The ``histb-png`` memory-to-memory decoder accepts a non-interlaced PNG
image in each OUTPUT buffer. For indexed images (colour type 3), load
``gk-tde`` as well. The PNG engine decodes 1, 2, 4 or 8 bits per index.
The blitter expands the palette into the selected CAPTURE format. The
two engines use private DMA buffers during this operation.

Use ``VIDIOC_ENUM_FMT`` to select a CAPTURE format. Set both queues to
the image dimensions, from 1 to 8191 pixels on each axis. Allocation is
subject to available memory. The driver handles blitter tile boundaries
internally. Use the returned ``bytesperline`` for row addressing. Allocate
CAPTURE buffers with ``V4L2_MEMORY_MMAP`` and use ``VIDIOC_EXPBUF`` to
share them with other devices.

Each image supplies its own PLTE and optional tRNS. Entries beyond the
end of tRNS are opaque. Reduced RGB and four-bit alpha samples use the
high bits of the palette values. One-bit alpha is set for values of 128
or more. An index outside PLTE causes ``V4L2_BUF_FLAG_ERROR`` and zero
CAPTURE payload. The next image can use the same queues.

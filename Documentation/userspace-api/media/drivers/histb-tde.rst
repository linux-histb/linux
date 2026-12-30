.. SPDX-License-Identifier: GPL-2.0

GK6323 two-dimensional engine
============================

The ``gk-tde`` memory-to-memory node takes one source image on OUTPUT
and writes one result on CAPTURE. Set OUTPUT first. Use the returned
dimensions, ``bytesperline`` and ``sizeimage`` on both queues. Direct
image blits support MMAP and physically contiguous DMA-BUFs. Source and
destination storage must be separate.

RGB and YCbCr
-------------

The packed RGB inputs are ABGR32, RGBA32, ARGB32, BGRA32, RGB24, BGR24,
RGB565, ARGB444, XRGB444, ARGB555, XRGB555 and GK86. They support
copies, scaling and conversion to other packed layouts. Reduced RGB
inputs occupy the high bits of each expanded component. Four-bit alpha
expands into the high nibble, with 15 becoming fully opaque. One-bit
alpha expands to 0 or 255.

Two additional formats apply only to CAPTURE. XBGR32 invokes
source-over blending on the background set by
``V4L2_CID_BG_COLOR``. VUYA32 selects limited-range Rec.709 conversion.
Use ``VIDIOC_ENUM_FMT`` for the list of packed destinations. In
``V4L2_PIX_FMT_HISTB_ARGB8565`` (``GK86``), each pixel consists of a
little-endian RGB565 word followed by one byte of alpha.

The following full-range inputs use the JPEG YCbCr matrix and produce
packed RGB. XBGR32 blending and VUYA32 output are unavailable with these
inputs.

* GREY supplies luma alone.
* NV12, NV21, NV16, NV61, NV24 and NV42 carry interleaved chroma after
  ``bytesperline * height`` bytes of luma. NV24 and NV42 have twice the
  luma stride for chroma. The other four have equal strides.
* ``V4L2_PIX_FMT_HISTB_422V`` (``GK4V``) takes the native vertical
  4:2:2 JPEG layout. Each chroma row contains one CrCb pair per luma
  column. There are half as many chroma rows as luma rows.
* VYUY, UYVY, YVYU, YUYV and YYUV take two bytes per pixel.

The minimum dimension is 16. For YCbCr blits only horizontally
subsampled inputs require an even width. Vertically subsampled inputs
need an even height. A supplied input stride can include extra padding,
as on buffers exported by the JPEG decoder. Each stride rounds up to
16 bytes and must fit in 16 bits, including the chroma stride. The usual
maximum dimension is 4096. Equally sized YCbCr input and RGB output can
reach 8192 per axis, subject to memory availability. Each tile includes
filter neighbours. The hardware crops the overlapping margins.

Reduction can reach 255:1. At 16:1 or greater, the driver decimates
columns before scaling and selects rows by increasing each plane's
stride. Effective strides must fit in 16 bits. Unsupported combinations
fail at stream start.

Controls
--------

The following controls are defined in ``<linux/histb-tde.h>`` and apply
to one file handle. Set them before queueing an image.

``V4L2_CID_HISTB_TDE_ALPHA_THRESHOLD``
    Integer in the range 0 to 255, default 128. The ARGB555 alpha bit
    is set when the source alpha reaches this value. RGB components
    round to the target precision with saturation.

``V4L2_CID_HISTB_TDE_FILTER_COMPONENTS``
    Bitmask for scaling RGB images. ``V4L2_HISTB_TDE_FILTER_RGB``
    filters colour, and ``V4L2_HISTB_TDE_FILTER_ALPHA`` filters alpha.
    Both bits are set by default. Clearing a bit selects unfiltered
    samples for those components. Filtering applies on the axes where
    the corresponding source and destination dimensions differ.

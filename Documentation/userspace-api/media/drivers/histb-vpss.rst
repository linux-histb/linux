.. SPDX-License-Identifier: GPL-2.0

GK6323 VPSS processing
======================

The single-planar memory-to-memory device exposes transfer conversion
through the CAPTURE format. Set ``priv`` to ``V4L2_PIX_FMT_PRIV_MAGIC`` on
both queues. Specify input colorimetry on OUTPUT and request
``V4L2_PIX_FMT_FLAG_SET_CSC`` and the desired ``xfer_func`` on CAPTURE.
Read back the negotiated format after setting both queues.

* PQ (SMPTE 2084) converts to SDR or HLG (ARIB STD-B67).
* HLG converts to SDR or PQ.
* Rec. 709 or sRGB input with an explicit SDR transfer converts to PQ or
  HLG. For SDR output select the Rec. 709 or sRGB transfer.
* To select the factory SLF input curve, set
  ``V4L2_CID_HISTB_VPSS_SLF_INPUT`` from ``<linux/histb-vpss.h>`` on the
  file handle, with BT.2020 and ``V4L2_XFER_FUNC_DEFAULT`` on OUTPUT.
  SLF converts to SDR or PQ. The control defaults to zero and is locked
  while streaming. Explicit transfer metadata takes precedence.
* For SDR with the Rec. 709 transfer, request the opposite colorspace
  between Rec. 709 and BT.2020 to apply just the chroma matrix.
  The luma values stay unchanged.

The source quantization range selects the coefficient bank and also
applies to CAPTURE. Converted PQ and HLG use BT.2020. Conversion here
describes the VPSS pixel transform. It does not set HDMI metadata.

Without SET_CSC, with interlaced input, or for an unsupported pair, the
device returns the source colorimetry and bypasses the transform. Active
conversion requires an output width of at most 2048 pixels. Separate
linear NV15 to P010 expansion requires equal dimensions and bypassed
color conversion.

Progressive noise reduction
---------------------------

Set ``V4L2_CID_HISTB_VPSS_TNR`` before streaming to enable temporal noise
reduction on progressive NV12 or NV21 input. For widths from 128 to 720
pixels and heights up to 576 lines the first frame seeds the reference.
Subsequent frames use region motion estimation and compensation. Other
supported sizes retain pixel-based temporal filtering.

Each file handle has its own reference, motion and projection buffers.
Combining TNR with ``V4L2_CID_HISTB_VPSS_SNR`` uses two hardware passes
and advances the history once per completed picture. Stopping either
queue discards the history.

The first SD picture seeds the noise estimate at a neutral level. With
TNR alone the driver counts fast regions in the preceding vector buffer
and raises the current-picture weight as their share grows. The second
pass in combined TNR and SNR handles spatial smoothing, so the temporal
pass uses the higher motion gain to preserve moving edges.

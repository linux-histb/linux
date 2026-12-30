.. SPDX-License-Identifier: GPL-2.0

GK6323 V500 encoder
===================

The stateful encoder accepts raw frames on OUTPUT and returns an Annex B
H.264 or HEVC stream on CAPTURE. By default one buffer contains an entire
picture, including all of its slices. In this mode rate control can retry
a picture before returning the buffer.

HEVC B pictures
---------------

Select HEVC on CAPTURE and set ``V4L2_CID_MPEG_VIDEO_B_FRAMES`` to one
before starting either queue. The default is zero. H.264 accepts only
zero. Use at least two OUTPUT buffers and keep feeding raw pictures in
display order. The encoder can hold one source until the next arrives.

For example, with a sufficiently long GOP, display positions 0, 1, 2,
3, 4 are returned on CAPTURE as I0, P2, B1, P4, B3. The B pictures
carry ``V4L2_BUF_FLAG_BFRAME``. Match buffers by timestamp, including
OUTPUT buffers returned out of order. A forced IDR, GOP boundary or
``V4L2_ENC_CMD_STOP`` can leave one unpaired input. It is encoded as P
unless it is itself a keyframe. LAST follows the final coded picture.
With fixed QP use ``V4L2_CID_MPEG_VIDEO_HEVC_B_FRAME_QP``. Rate control
budgets a B picture as an inter picture.

The GK6323 fetches one prediction surface. The driver computes the
rounded average of the two reconstructed anchors in their tiled layout.
The encoder uses this surface for zero-motion bidirectional merge or
skip, and can choose intra blocks. It does not search for independent
forward and backward vectors. If the hardware selects explicit motion
anyway, it omits required direction bits. The driver discards that
attempt and encodes the same B picture using intra blocks. Subsequent
B pictures in the GOP use only 32x32 merge candidates. Fades can use
fewer bits, while fast motion can increase both size and latency.

B pictures require whole-picture CAPTURE buffers so that an attempt
can be replaced before delivery. Region controls, cyclic refresh and
row slicing within the buffer are supported. Separate slice delivery
with B pictures fails at STREAMON.

Row slices
----------

Set ``V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MODE`` to
``V4L2_MPEG_VIDEO_MULTI_SLICE_MODE_MAX_MB`` and choose
``V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB`` before starting CAPTURE.
The units are 16x16 macroblocks for H.264 and 32x32 coding tree units for
HEVC. Round the coded width and height up to whole units. Divide the
limit by the width in units and round down to get the rows per slice.
The last slice may be shorter. A limit smaller than one row or requiring
more than four slices fails at STREAMON.

For separate delivery enable ``V4L2_CID_HISTB_VENC_SLICE_OUTPUT`` from
``<linux/histb-venc.h>``. This requires two to four slices. For example,
1280x720 H.264 has 80 blocks per row and 45 rows. A limit of 960 gives
four slices of 12, 12, 12 and 9 rows.

* Allocate and queue a separate CAPTURE buffer for each slice. STREAMON
  returns ``ENOBUFS`` if too few buffers are allocated. The encoder waits
  for a full set of queued destinations before starting each picture.
* Each buffer holds one slice. Use the range from ``data_offset`` to
  ``bytesused`` (exclusive) of plane zero. The first slice of an IDR
  picture also includes the parameter sets. Concatenate the ranges in
  dequeue order. Each buffer has its own sequence number. All slices of
  a picture copy the same OUTPUT timestamp and picture type.
* The encoder may return early slices while it still owns the OUTPUT
  buffer. Rate control advances once per picture. Separate delivery
  disables same-picture retries. Discard all slices of a picture if
  its completion reports ``V4L2_BUF_FLAG_ERROR``.
* ``V4L2_BUF_FLAG_LAST`` retains the normal drain semantics. A regular
  picture boundary can be determined from the number of slices or a
  distinct OUTPUT timestamp per picture.

Regions of interest
-------------------

Set ``V4L2_CID_HISTB_VENC_ROI_REGIONS`` from ``<linux/histb-venc.h>``
before starting CAPTURE. Pass eight ``struct histb_venc_roi_region``
records with VIDIOC_S_EXT_CTRLS. An all-zero record disables that
region. Coordinates and sizes count 16x16 blocks relative to the crop
origin for both H.264 and HEVC. HEVC row slicing separately counts
32x32 coding tree units.

Enabled regions must be nonempty, inside the coded grid and disjoint.
A negative ``qp_delta`` requests finer quantization, a positive value
coarser quantization. The allowed deltas are -30 through -1 and 1
through 30. Rate control can vary the underlying picture QP.

Cyclic intra refresh
--------------------

Before starting CAPTURE, set ``V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD``
to the number of P pictures over which to refresh the entire picture.
The read-only ``V4L2_CID_MPEG_VIDEO_INTRA_REFRESH_PERIOD_TYPE`` reports
cyclic refresh. The encoder walks the same grid as row slicing in
raster order. Refresh ranges can start or end partway through a row.
Their lengths differ by at most one unit.

When the period is zero, H.264 also accepts a fixed count of macroblocks
per picture in ``V4L2_CID_MPEG_VIDEO_CYCLIC_INTRA_REFRESH_MB``. The last
range in a cycle may be shorter. A nonzero period overrides this count.
Both controls default to zero, disabling refresh. STREAMON rejects an
active period or count larger than the grid, and a count alone for HEVC.

Every IDR restarts the cycle. The next P picture starts at the top left.
Non-reference B pictures do not consume a range, even if they use only
intra blocks. All slices and retries of a P picture share one range.

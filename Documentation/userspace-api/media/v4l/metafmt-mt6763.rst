.. SPDX-License-Identifier: GFDL-1.1-no-invariants-or-later
.. c:namespace:: V4L

.. _v4l2-meta-fmt-mt6763-3a:

********************************
V4L2_META_FMT_MT6763_3A ('M6ST')
********************************

The MT6763 CAM_A statistics queue supplies one 5376-byte buffer for
each captured GRBG10 image when a metadata buffer is available. The
sequence number and monotonic end-of-frame timestamp are identical on
both queues. Missing metadata buffers cause gaps in the metadata sequence
without blocking image delivery. Applications must match the sequence
number and timestamp instead of assuming that both queues advance in
lockstep.

Select ``V4L2_PIX_FMT_SGRBG10`` on the corresponding image node first.
Queue at least one metadata buffer using ``V4L2_MEMORY_MMAP`` and start
the metadata stream before starting video capture. Metadata
``VIDIOC_STREAMON`` returns ``EBUSY`` if video is already streaming or
paused, ``EPIPE`` if the capture path is unavailable or the image format
is incorrect, and ``EOPNOTSUPP`` if the ISP supports image capture only.
Stop both queues before changing the image format.

Exposure and white balance
==========================

Bytes 0 to 1279 contain the combined automatic exposure and white balance
statistics (AAO) for a centred 16 by 16 grid. Rows run from top to bottom
and columns from left to right. Each 80-byte row starts with sixteen
four-byte white balance records followed by sixteen exposure bytes.

For column ``x`` and row ``y``, both numbered from 0 to 15, the record
at byte offset ``80 * y + 4 * x`` holds four unsigned bytes in the order
red, green, blue and hardware classification code. The unsigned byte
at offset ``80 * y + 64 + x`` is the exposure statistic for the same
cell. Applications can treat the classification code as opaque.

The table gives the grid origin and cell sizes in sensor output pixels,
before any ISP resizing. The origin is the position of cell (0, 0)
relative to the top-left pixel of that input. Adjacent cells touch.
Use the active sensor pad format to select the row. When the video queue
has a different size, scale the coordinates along each axis by the ratio
of the video dimension to the sensor output dimension. The same rule
applies to the focus grid.

=============  ==========  =============  ===============  =========
Image size     Origin      Reported cell  Hardware cell    Group
=============  ==========  =============  ===============  =========
1920 x 1080    (0, 12)     120 x 66       120 x 66         1 x 1
2304 x 1728    (0, 0)      144 x 108      72 x 54          2 x 2
2328 x 1752    (12, 12)    144 x 108      72 x 54          2 x 2
4608 x 3456    (0, 0)      288 x 216      96 x 72          3 x 3
=============  ==========  =============  ===============  =========

For each group of hardware cells the driver averages the red, green,
blue and exposure values independently, rounding to the nearest integer
with ties rounded up. It copies the classification code from the
top-left hardware cell of the group.

Focus
=====

Bytes 1280 to 5375 hold a 16 by 16 grid of autofocus statistics (AFO)
in row-major order. Each record describes an 80 by 64 pixel region of
the centred 1280 by 1024 focus window. Consequently, AAO and AFO cells
with the same indices cover different regions of the image.

The record at byte offset ``1280 + 256 * y + 16 * x`` contains four
consecutive little-endian 32-bit words A, B, C and D. The following
fields are unsigned. Bit 0 is the least significant bit of each word.

=================  =========================================
Value              Source bits
=================  =========================================
V                  A[22:0]
H0                 B[29:0]
H1                 C[29:0]
GSum               D[21:0]
SCnt[8:0]          A[31:23]
SCnt[10:9]         B[31:30]
SCnt[13:11]        D[26:24]
=================  =========================================

V, H0 and H1 are the vertical and two horizontal filter responses.
GSum is the green sum. SCnt is a single 14-bit count assembled from
the three ranges above. Applications should ignore unused bits.
There is no frame header or padding between the two grids.

.. SPDX-License-Identifier: GPL-2.0

=========================================
Anyka AK3918EV330 capture and encoder
=========================================

The AK3918EV330 has a MIPI CSI-2 receiver with an ISP and two scalers, and a
separate H.264/HEVC encoder. The ``ev330-csi`` driver exposes the capture
pipeline through the media controller API. The ``ev330-encoder`` driver is a
stateful V4L2 memory-to-memory encoder.

Capture topology
================

.. _anyka_ev330_topology_graph:

.. kernel-figure:: anyka-ev330.dot
    :alt:   Diagram of the AK3918EV330 capture pipeline
    :align: center

- ``sc3332``: the SmartSens SC3332 sensor subdevice.
- ``ev330-isp``: the ISP (``MEDIA_ENT_F_PROC_VIDEO_ISP``). Pad 0 is the sink,
  pad 1 the source.
- ``ev330-resizer-main`` and ``ev330-resizer-sub``: the main and sub-channel
  scalers (``MEDIA_ENT_F_PROC_VIDEO_SCALER``).
- ``ev330-capture`` and ``ev330-capture-sub``: the capture video nodes of the
  main and sub channels. They support ``V4L2_CAP_IO_MC``.

The sensor to ISP link and the resizer to video node links are enabled and
immutable. The ISP to main resizer link is enabled by default, the ISP to sub
resizer link is disabled by default; both can be changed.

Sensor
------

The SC3332 provides a single mode: 2304x1296 ``MEDIA_BUS_FMT_SBGGR10_1X10``
on two CSI-2 lanes at 420 Mbit/s per lane, nominally 25 frames per second.
``V4L2_CID_EXPOSURE``, ``V4L2_CID_GAIN`` (256 is unity gain, 8192 the
maximum of 32x) and ``V4L2_CID_VBLANK`` can be changed. ``V4L2_CID_HBLANK``,
``V4L2_CID_PIXEL_RATE`` and ``V4L2_CID_LINK_FREQ`` are read-only.

ISP image controls
------------------

The ``ev330-isp`` subdevice accepts live brightness, contrast, saturation,
sharpness, horizontal and vertical flip, red balance and blue balance.
Contrast and saturation use 64 for unity. Red and blue gains use 256 for
unity, relative to green. Sharpness selects the board's sharpening table.
The ``V4L2_COLORFX_BW`` effect suppresses chroma on both processed outputs.
Selecting ``V4L2_COLORFX_NONE`` restores the current saturation setting.

Read ``V4L2_CID_EV330_FRAME_STATS`` with ``VIDIOC_G_EXT_CTRLS`` on the ISP
subdevice. Its U32 array layout is defined in ``linux/anyka-ev330-isp.h``.
The sequence increases for each completed processed frame. A read before
the first processed frame or after stream-off returns ``EAGAIN``. The
histogram and white-point windows refer to the shared input crop.

Formats and limits
==================

Media bus codes:

- ISP sink: ``MEDIA_BUS_FMT_SBGGR10_1X10``.
- ISP source: ``MEDIA_BUS_FMT_SBGGR10_1X10`` for RAW capture or
  ``MEDIA_BUS_FMT_YUV8_1X24`` for processed output.
- Resizer pads: ``MEDIA_BUS_FMT_YUV8_1X24``. The main resizer also passes
  RAW through unchanged.

The ISP sink pad supports the ``V4L2_SEL_TGT_CROP``,
``V4L2_SEL_TGT_CROP_BOUNDS`` and ``V4L2_SEL_TGT_CROP_DEFAULT`` targets. The
crop rectangle must lie inside 2304x1296 and be at least 64x64. Its width is
aligned to 16 pixels; its height, left and top offsets are even. The
``V4L2_SEL_FLAG_GE`` and ``V4L2_SEL_FLAG_LE`` flags select the rounding
direction. The hardware has a single input crop, so it is shared by both
channels.

Each resizer source accepts sizes from 64x64 up to the cropped input size,
with a width step of 16 and a height step of 2. Upscaling is not supported.

Video node pixel formats:

- Main channel: ``V4L2_PIX_FMT_SBGGR10`` (fixed 2304x1296, 16-bit samples
  with the low 10 bits valid), ``V4L2_PIX_FMT_YUV420`` or
  ``V4L2_PIX_FMT_NV12``.
- Sub channel: ``V4L2_PIX_FMT_YUV420`` or ``V4L2_PIX_FMT_NV12``.

Each channel chooses its own planar or NV12 packing. RAW and processed
capture cannot run at the same time. Processed output requires the ISP clock
to run at 320 MHz, which the device tree sets through the 640 MHz core PLL;
``VIDIOC_STREAMON`` fails with ``EINVAL`` otherwise.

Configuration and streaming
===========================

Configure the links, subdevice formats, crop and video formats of every
enabled channel before the first ``VIDIOC_STREAMON``. While either channel
streams, setting an active subdevice format or crop, or a video format,
returns ``EBUSY``. ``VIDIOC_STREAMON`` returns ``EPIPE`` if the enabled path
does not match the video node format.

Each channel has two hardware buffer slots and uses contiguous DMA buffers.
Processed capture supports DMA-BUF export and import; RAW capture uses MMAP
buffers. The sensor runs from the first ``VIDIOC_STREAMON`` to the last
``VIDIOC_STREAMOFF``, and a channel is scheduled only while it has queued
buffers. If draining times out when streaming stops, the driver resets the
shared DMA engine and returns the buffers of both channels with an error.

Two full-resolution channels with two buffers each need more contiguous
memory than a 12 MiB CMA pool provides; the board configuration uses a
32 MiB pool.

Examples
--------

RAW capture on the main channel::

	media-ctl -d /dev/media0 -l '"ev330-isp":1->"ev330-resizer-sub":0[0]'
	media-ctl -d /dev/media0 -V '"ev330-isp":1[fmt:SBGGR10_1X10/2304x1296 field:none]'
	media-ctl -d /dev/media0 -V '"ev330-resizer-main":0[fmt:SBGGR10_1X10/2304x1296 field:none]'
	media-ctl -d /dev/media0 -V '"ev330-resizer-main":1[fmt:SBGGR10_1X10/2304x1296 field:none]'

A 1280x720 main and a 640x360 sub output from a shared 1920x1080 crop::

	media-ctl -d /dev/media0 -l '"ev330-isp":1->"ev330-resizer-sub":0[1]'
	media-ctl -d /dev/media0 -V '"ev330-isp":1[fmt:YUV8_1X24/2304x1296 field:none]'
	media-ctl -d /dev/media0 -V '"ev330-isp":0[crop:(192,108)/1920x1080]'
	media-ctl -d /dev/media0 -V '"ev330-resizer-main":0[fmt:YUV8_1X24/1920x1080 field:none]'
	media-ctl -d /dev/media0 -V '"ev330-resizer-main":1[fmt:YUV8_1X24/1280x720 field:none]'
	media-ctl -d /dev/media0 -V '"ev330-resizer-sub":0[fmt:YUV8_1X24/1920x1080 field:none]'
	media-ctl -d /dev/media0 -V '"ev330-resizer-sub":1[fmt:YUV8_1X24/640x360 field:none]'

Then set matching formats on the video nodes, for example
``v4l2-ctl -d <main node> --set-fmt-video=width=1280,height=720,pixelformat=NV12``.
Use ``media-ctl -p`` to find the video device nodes.

Encoder
=======

The ``ev330-encoder`` video node (card name "EV330 video encoder") follows
the stateful encoder interface described in
Documentation/userspace-api/media/v4l/dev-encoder.rst.

- OUTPUT queue: ``V4L2_PIX_FMT_NV12``.
- CAPTURE queue: ``V4L2_PIX_FMT_H264`` or ``V4L2_PIX_FMT_HEVC``.
- Visible sizes from 64x64 to 2304x1296 in steps of 2. The format aligns the
  source buffer to the coded size; the OUTPUT ``V4L2_SEL_TGT_CROP`` target
  selects the visible rectangle, which must have even dimensions.
- ``V4L2_ENC_CMD_STOP`` and ``V4L2_ENC_CMD_START`` are supported for drain
  and restart.
- ``VIDIOC_S_PARM`` sets the frame interval, which is used for the VUI timing
  information and rate control.

A CAPTURE ``sizeimage`` of 0 selects the size of the largest picture the codec
allows at the coded size, and it follows later OUTPUT format and crop changes.
The size is the number of blocks times the block limit of the codec (3200 bits
per macroblock for H.264, 5/3 of the raw size of a coding tree unit for HEVC)
plus the 2080-byte slice offset. Emulation prevention bytes are not included.
Other values must be between 4 KiB and 16 MiB; they are kept unchanged, and
values outside that range make ``VIDIOC_TRY_FMT`` and ``VIDIOC_S_FMT`` fail with
``EINVAL``. ``VIDIOC_REQBUFS`` and ``VIDIOC_CREATE_BUFS`` fail with ``EINVAL``
while the size is below that of the largest picture. A frame that does not fit
the buffer is returned with an error.

Any non-zero ``sizeimage`` passed to ``VIDIOC_S_FMT`` counts as an explicit
size, including a value read back with ``VIDIOC_G_FMT`` and set again, and
it no longer follows OUTPUT format or crop changes. To keep the computed size,
set the OUTPUT format before the CAPTURE format, or pass 0.

The hardware writes the slice data at offset 2080 of the buffer; the
driver places the generated parameter sets and headers directly before it
and reports the start through ``data_offset``.

Controls
--------

- ``V4L2_CID_MIN_BUFFERS_FOR_OUTPUT``: 1.
- ``V4L2_CID_MPEG_VIDEO_H264_PROFILE``: Main only.
- ``V4L2_CID_MPEG_VIDEO_H264_LEVEL``: 3.0 to 5.0, default 5.0. A level that
  does not allow the configured size, frame rate and bit rate is rejected
  with ``EINVAL``. The same check applies to bit rate and rate control
  changes.
- ``V4L2_CID_MPEG_VIDEO_HEVC_PROFILE``: Main or Main Still Picture.
- ``V4L2_CID_MPEG_VIDEO_HEVC_LEVEL``: 1 to 5, default 5. A level that does
  not allow the configured size, frame rate and bit rate is rejected with
  ``EINVAL``. The same check applies to bit rate and rate control changes.
- An OUTPUT format, crop or frame interval that the current level does not
  allow is rejected with ``EINVAL``. ``VIDIOC_STREAMON`` checks the level
  again, since a CAPTURE codec change does not. The bit rate counts only
  while frame rate control is enabled.
- ``V4L2_CID_MPEG_VIDEO_GOP_SIZE``: 1 to 256, default 25. A GOP size of 1
  produces intra pictures only.
- ``V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME``.
- H.264 and HEVC frame QP controls, with minimum and maximum QP from 0 to 51.
  The QP controls of each codec form a cluster: a change that leaves an I or
  P frame QP outside its minimum and maximum is rejected with ``EINVAL``, so
  set related QP controls together with ``VIDIOC_S_EXT_CTRLS``.
- ``V4L2_CID_MPEG_VIDEO_BITRATE``: 10 kbit/s to 50 Mbit/s, default 2 Mbit/s.
- ``V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE``: 0 encodes with the constant frame
  QPs.
- ``V4L2_CID_MPEG_VIDEO_BITRATE_MODE``: VBR or CBR. CBR adds filler data.

Limitations
===========

- No B pictures or picture reordering.
- No peak bit rate or frame size limit controls.
- No region of interest, long-term reference, intra refresh or skip modes.
- No monochrome or 4:2:2 input.
- HEVC levels above 5 are not supported.

.. SPDX-License-Identifier: GPL-2.0-only

Anyka AK3918EV330
================

The supported configuration targets the ARM926-based AK3918EN080 V330L
with 64 MiB RAM and a two-lane SmartSens SC3332 sensor. Bootloader DDR,
initial PLL, UART pinmux, card power and pad pull configuration are
required. The device tree selects the 640 MHz core PLL operating point
before peripheral drivers probe. Runtime core PLL changes are unsupported.

Building and booting
--------------------

Build outside the source tree, using an ARM cross compiler::

  make O=/path/to/build ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- anyka_ev330_defconfig
  make O=/path/to/build ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- -j8 zImage dtbs

The board device tree is ``anyka/ak3918ev330.dtb``.
Load the kernel, device tree and an appropriate root filesystem using
the board's existing boot procedure. Root filesystem selection belongs
in the bootloader command line; the default console is
``console=ttyAK0,115200n8``.

There is no early console. Kernel messages appear once the UART driver
probes, starting with the buffered log.

The defconfig provides a small userspace baseline: IPv4 networking,
SquashFS, ext4 and VFAT root or data filesystems, loadable modules and the
watchdog, which is also the system restart source. IPv6, AIO, io_uring,
initramfs, swap, the input subsystem and VT support are disabled. The
32 MiB reusable CMA pool accommodates capture buffers and encoder
reference/work buffers on the 64 MiB board. Buffer counts and simultaneous
capture sizes must still fit the available memory.
The maximum CMA allocation alignment is 16 pages (64 KiB with 4 KiB pages),
matching the video buffer configuration.

Supported peripherals
---------------------

* UART0: interrupt-driven TTY traffic and polling console output.
* SD0: one-bit SD High Speed up to 50 MHz, with L2 DMA reads and writes.
  The optional PIO path supports reads only. Card detection is polled.
* USB: host-only MUSB; board hardware supplies VBUS. High-speed bulk
  transfers can use L2 DMA, see Documentation/driver-api/usb/anyka-ev330.rst.
* I2C0: bounded polling, up to 16 bytes per transfer, without repeated START.
* Watchdog: timeouts up to 357 seconds; also used for system restart. The
  board device tree sets a 60 second timeout.
* AES: AES-128 ECB DMA engine and the batched keystream device.
* GPIO/pinctrl: SD0, I2C0, sensor clock and MIPI0 pin groups, GPIO49 sensor
  reset, GPIO69 radio enable and input-only GPIO84 card detection.

The shared L2 provider owns SD DMA buffer 1 and USB DMA buffer 2 and
serializes UART status access. It is not a general-purpose DMAengine
provider. GPIO interrupts, pad electrical configuration and additional
peripheral instances are not implemented.

Video pipeline
--------------

The SC3332 supplies 2304x1296 RAW10 on two MIPI lanes at 420 Mbit/s per
lane. The media graph connects the sensor to the ISP, then to main and
sub-channel scalers and their capture nodes. Inspect entity and device
names with ``media-ctl -p`` rather than assuming video device numbers.

RAW capture uses software unpacking into 16-bit Bayer containers. Processed
capture supports a shared ISP input crop, independently scaled main and
sub outputs, and independent YUV420 or NV12 packing. Configure enabled
links and matching pad formats before starting capture. Both channels
share the sensor and ISP input configuration. Processed queues support
DMA-BUF, while RAW capture uses MMAP buffers.

The separate mem2mem encoder accepts NV12 from 64x64 up to 2304x1296 and
produces H.264 Main or HEVC Main streams with I and P pictures, using
constant QP, VBR or CBR rate control. B pictures are not supported.
Documentation/admin-guide/media/anyka-ev330.rst describes the capture
and encoder interfaces.

Validation
----------

Before deploying a changed kernel, build the configuration and DTB, run
``dt_binding_check`` and ``dtbs_check`` for the Anyka and SC3332 bindings,
and inspect the resulting warnings. On hardware, verify console handoff,
timer operation, SD reads/writes and card detection, USB bulk transfers
and watchdog restart.

For video, exercise RAW, planar YUV and NV12 capture, shared cropping,
both scaler outputs, mixed output packing, independent start/stop order,
buffer starvation and repeated stream restarts. Run V4L2 compliance and
exercise encoder drain/restart and DMA-BUF input. Builds and schema checks
alone do not establish hardware correctness.

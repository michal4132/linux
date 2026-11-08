.. SPDX-License-Identifier: GPL-2.0-only

====================
Anyka EV330 host DMA
====================

CONFIG_USB_ANYKA_EV330_DMA enables high-speed bulk IN and OUT DMA. It requires
CONFIG_ANYKA_EV330_L2, the USB node's ``anyka,l2`` phandle and its second,
``dma`` interrupt. The original single-interrupt device tree continues to use
PIO. CONFIG_MUSB_PIO_ONLY or the musb_hdrc ``use_dma=0`` parameter disables DMA.

The data path is RAM <-> L2 common buffer <-> USB endpoint. The USB DMA address
is an endpoint window (0x70000000 through 0x73000000), not a RAM address. The
L2 provider separately programs the RAM address. The backend uses USB DMA
channel 0 and L2 common buffer 2; SD0 retains buffer 1 and UART status access
remains serialized by the provider lock.

Only one transfer uses DMA at a time. TX segments contain whole 512-byte
packets and are at most 64 KiB. RX uses mode 0 to drain one full 512-byte
packet already present in the FIFO. It does not use AUTOREQ or arm L2 for an
unknown receive length. RX releases the DMA channel between packets so idle
receives cannot monopolize it. Channel cleanup finishes before requesting the
next IN packet: rewriting an already pending REQPKT can request an extra packet
and lose a full packet during FIFO acknowledgment. The L2 provider also
deselects the old endpoint before reassigning buffer 2. Short packets, ZLPs,
non-bulk traffic, scatterlists, undersized buffers and channel contention use PIO.

The provider owns a coherent bounce allocation. TX copies the URB data there
before starting L2. RX copies each packet from the bounce buffer only after
both engines complete. The HCD treats caller buffers as CPU-owned, like a PIO
host, so USB core neither maps them for DMA nor allocates uncached memory for
usb_alloc_coherent(). The internal L2 DMA engine still uses its own coherent
allocation. This avoids redundant cache maintenance and uncached CPU accesses
to buffers which hardware never touches. Other MUSB controllers retain their
normal DMA mapping and allocation behavior.

USB DMA completion stops the USB channel. The backend then checks L2 completion
without blocking; if necessary, a timer repeats that check. RX has a 100 ms
limit from programming a ready packet; TX has a 100 ms L2 limit after its USB
DMA interrupt. The MUSB host waits for the TX FIFO to empty and issues RX IN
tokens one at a time. L2 interrupts remain disabled for the USB buffer. DMA
errors and completion timeouts fail the URB with -EIO.

Cancellation stops USB DMA and drains L2 by discarding buffered TX data or
supplying RX read credits, bounded to 1000 one-microsecond retries. If L2
remains active, its bounce allocation is quarantined and subsequent USB
transfers use PIO. Hardware never retains access to the original URB
allocation. Aborted segments are not copied or counted as successful.

Hardware validation
===================

Initial testing on an AK3918EN080 V330L board with the onboard ATBM6132C-U
radio verified bulk OUT DMA, using IRQ 19 activity to distinguish it from PIO.
Across two boots, 192 MiB of uploads and 192 MiB of downloads passed hash
checks, including concurrent uncached SD0 reads. Traced 1538-byte OUT URBs
exercise a 1536-byte DMA segment followed by a two-byte PIO tail.
Firmware-loaded control descriptors and five station reconnects also passed.
These tests do not establish a throughput improvement over PIO.

Subsequent RX validation traced both directions using DMA while 128 MiB of
uploads and 128 MiB of downloads passed hash checks in 111 seconds. All 32
concurrent uncached SD0 reads matched, as did 256 device/configuration
descriptor cycles. No kernel warnings or DMA errors were reported in that run.
Five station reconnects and a further 32 MiB in each direction also passed.
An earlier candidate lost a 512-byte RX packet during channel handoff;
releasing the channel before requesting the next IN packet fixed the
reproducer. Short RX packets still use PIO.

Keeping caller buffers CPU-owned subsequently raised the three-run mean TCP
upload rate from 43.6--45.0 Mbit/s to 51.8 Mbit/s on the same board and radio
module. A separate ATBM IPv4 checksum alignment fix raised that to 58.6 Mbit/s
and eliminated about 20,000 alignment exceptions per second during TCP upload.
The combined changes passed another 128 MiB each way with concurrent SD reads.
TCP receive remained around 53--54 Mbit/s and maximum UDP around 16--17 Mbit/s;
fixed-rate 6 Mbit/s CPU samples did not show a reliable reduction. These are
end-to-end Wi-Fi measurements, not raw USB link bandwidth.

Radio interface unbind during traffic returned successfully, but subsequent
rebind blocked in the vendor radio driver's firmware command path. The same
failure and radio-driver warnings reproduced with the preserved PIO kernel.
This is not a successful teardown/rebind validation, nor proof that cancellation
caught an active L2 transfer. Recovery required a fresh boot.

Before relying on the backend more broadly, compare payload integrity and
completion behavior with DMA enabled and with ``use_dma=0``. Exercise at least:

* Bulk OUT lengths 0, 1, 511, 512, 513, 1024, 65535, 65536 and 65537 bytes,
  including URB_ZERO_PACKET on packet-aligned lengths.
* Multiple active endpoints, concurrent bulk IN, and SD0 DMA traffic.
* Endpoint stalls, sustained NAKs, URB unlink, device disconnect and driver
  removal during a transfer, followed by reconnect and another transfer.
* Full-speed devices and unsupported transfer types to check PIO fallback.
* USB DMA bus errors and delayed/stuck L2 completion, verifying that no URB
  succeeds early and a quarantined buffer is never reused or freed.

Multi-packet RX DMA and DMA of short packets/fractional L2 blocks remain
unsupported. PIO retains the existing short-packet, ZLP and overflow handling.

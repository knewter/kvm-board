# kvmvideo — Minimal MIPI CSI-2 capture for TC358743 on SG2000

Bypasses the CVITEK ISP pipeline entirely. Directly configures:
- MIPI RX PHY: 2-lane D-PHY, ~297MHz link frequency
- MIPI RX MAC: YUV422_8BIT data type, no HDR
- DMA: Raw YUV422 frames to contiguous memory ring buffer
- TC358743: HDMI 1.4 receiver → UYVY CSI-2 TX (via I2C)

## Architecture

```
HDMI → TC358743 (I2C config) → MIPI CSI-2 (2-lane) → SG2000 MIPI RX PHY/MAC → DMA → RAM
                                                                                      ↓
                                                          /dev/kvmvideo (mmap + poll) → userspace → MJPEG/H.264
```

## Register Map (from SDK source)

- MIPI RX PHY base: from DT `mipi_rx` node
- CSI MAC registers: offset from PHY base
- ISP/VI FE0 DMA: 0x0A000000 base
- TC358743 I2C: 0x0F on i2c-N

## Key Design Decisions

1. **No V4L2** — the SG2000 kernel doesn't have a standard V4L2 CSI bridge. We'd have to
   implement the full V4L2 subdev framework. Instead, we expose a simple char device.

2. **No ISP** — TC358743 outputs finished YUV422 pixels. No Bayer processing needed.
   We skip the entire CVITEK ISP pipeline and DMA directly from the CSI bridge.

3. **Ring buffer** — pre-allocate N frame buffers in CMA. DMA writes to the current buffer,
   interrupt fires on frame complete, advance to next buffer. Userspace mmaps and reads.

4. **TC358743 init via I2C** — register sequences ported from mainline `drivers/media/i2c/tc358743.c`.
   EDID is hardcoded for 1080p60 + 720p + 480p.

## Files

- `kvmvideo.c` — kernel module: MIPI RX config, DMA, char device
- `tc358743_regs.h` — TC358743 register definitions and init sequences
- `Makefile` — builds against SDK kernel headers
- `kvmvideo.h` — userspace ioctl definitions

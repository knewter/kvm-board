# Milk-V Duo S Build Configuration

Build a Linux image for the Milk-V Duo S with KVMD daemon, USB gadget,
and TC358743 HDMI capture support.

## Prerequisites

```bash
# Clone the Milk-V Duo SDK (V2 recommended for Duo S)
git clone https://github.com/milkv-duo/duo-buildroot-sdk-v2.git --depth=1
cd duo-buildroot-sdk-v2
```

## Build

```bash
# Copy our overlay and config into the SDK
cp -r /path/to/kvm-board/software/buildroot/overlay/* buildroot-overlay/
cp /path/to/kvm-board/software/buildroot/dts/*.dtsi device/milkv-duos/

# Build for Duo S SD card
./build.sh milkv-duos-sd

# Output: out/milkv-duos-sd-*.img
```

## What the overlay adds

- `/etc/init.d/S99kvmd` — init script to start KVMD daemon
- `/etc/init.d/S98usb-gadget` — configures USB mass storage gadget
- `/etc/kvmd/config.yml` — KVMD configuration
- `/usr/bin/kvmd-*` — KVMD daemon and utilities
- Device tree overlay for TC358743 CSI capture

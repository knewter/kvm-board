# KVM Board

An open-source KVM-over-IP device built with a **Milk-V Duo S** (RISC-V) and **ESP32-S3**. Remotely control any computer's keyboard, video, and mouse over your network — at the hardware level, independent of the target's OS.

## Features

- **1080p30 HDMI capture** via TC358743 bridge
- **USB HID emulation** (keyboard + mouse + absolute pointer) via ESP32-S3
- **USB mass storage** for remote ISO mounting
- **ATX power control** (power on/off, reset, LED status)
- **Single USB cable** to target (on-board USB hub)
- **Web UI** with live video, keyboard/mouse capture, ATX controls
- **Ethernet + WiFi** connectivity
- **DIN-rail mountable** 3D-printed enclosure

## Architecture

```
Target HDMI ──► TC358743 ──► Milk-V Duo S (KVMD) ──► Browser
Target USB  ◄── USB Hub ◄── ESP32-S3 (HID) ◄── Duo S (UART)
Target ATX  ◄── Optocouplers ◄── Duo S GPIO
```

The ESP32-S3 handles USB HID emulation, the Duo S runs the KVM daemon (web server, video streaming, HID dispatch), and a custom carrier PCB ties everything together.

## Quick Start (Simulation)

No hardware needed — simulate the full KVM pipeline against a QEMU virtual machine:

```bash
# Install dependencies
pip install aiohttp asyncvnc pillow

# Run full simulation (boots Alpine Linux in QEMU)
mise run kvmd:vm

# Open http://localhost:8080 in your browser
```

## Hardware

Designed in KiCad 10 as a 4-layer carrier PCB (~100x80mm):

| Component | Part | Purpose |
|-----------|------|---------|
| Main SBC | Milk-V Duo S (SG2000) | KVMD daemon, video capture, networking |
| HID Controller | ESP32-S3 | USB keyboard/mouse emulation |
| HDMI Capture | TC358743XBG | HDMI 1.4 → MIPI CSI-2 bridge |
| USB Hub | USB2514B | Combines HID + mass storage into single cable |
| ATX Control | 4x PC817 | Optocoupler-isolated power/reset control |

**Estimated BOM cost:** ~$62/unit (qty 5), ~$40-45 (qty 50+)

```bash
# Open KiCad project
mise run kicad hardware/kvm-carrier.kicad_pro
```

## Software Stack

- **KVMD** (`software/kvmd/`) — Python asyncio daemon with aiohttp web server
- **ESP32 Firmware** (`firmware/esp32-hid/`) — ESP-IDF + TinyUSB USB HID composite device
- **Protocol** (`software/sim/protocol.py`) — Shared UART protocol (Python + C)

## Testing

```bash
cd software/sim && python -m pytest -v      # Protocol tests
cd software/kvmd && python -m pytest -v     # KVMD tests
```

## Project Status

- [x] Design spec and BOM
- [x] ESP32-S3 HID firmware
- [x] KVMD daemon with web UI
- [x] QEMU VM simulation mode
- [x] KiCad 10 project structure
- [ ] Schematic component placement
- [ ] PCB layout
- [ ] Duo S Linux image / device tree overlay
- [ ] Hardware prototype

## License

TBD

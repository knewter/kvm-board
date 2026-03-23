# KVM Board - Agent Instructions

## Project Overview

Open-source KVM-over-IP device built as a carrier PCB for a **Milk-V Duo S** (RISC-V, SG2000) and **ESP32-S3**. Remote keyboard/video/mouse control of a target machine over the network.

## Architecture

```
Browser → KVMD (aiohttp WebSocket) → UART → ESP32-S3 (USB HID) → Target Machine
Browser ← KVMD (MJPEG via VNC) ←──── QEMU/TC358743 ←── Target HDMI
```

- **ESP32-S3**: USB HID composite device (keyboard + mouse + absolute pointer) via TinyUSB. Receives commands over UART from the Duo S.
- **Milk-V Duo S**: Runs KVMD daemon — web server, WebSocket HID dispatch, ATX control, video proxy.
- **Carrier PCB**: Connects modules with TC358743 HDMI-to-CSI bridge, USB2514B hub, PC817 ATX optocouplers.

## Key Directories

- `firmware/esp32-hid/` — ESP32-S3 firmware (ESP-IDF + TinyUSB)
- `software/kvmd/` — KVM daemon (Python, aiohttp)
- `software/kvmd/web/` — Frontend (Astro + Tailwind + DaisyUI), built to `web/dist/`
- `software/sim/` — Shared protocol module + simulation mocks
- `hardware/` — KiCad 10 project (hierarchical schematics)
- `docs/superpowers/specs/` — Design spec
- `docs/superpowers/plans/` — Implementation plans

## Frontend Design

**All frontend work must follow `docs/design-aesthetic.md`.** Key points:

- USGC-inspired industrial-catalog functionalism (see [usgraphics.com](https://usgraphics.com))
- DaisyUI v5 + Tailwind v4, Astro build pipeline
- JetBrains Mono everywhere, zero border-radius, uppercase tracked labels
- 17 omfreebdy themes supported (from `~/src/gitlab.daringbit.com/josh/omfreebdy`)
- Never hard-code colors — use DaisyUI semantic tokens only

## Shared Protocol

`software/sim/protocol.py` defines the UART protocol between KVMD and ESP32-S3:
- Packet format: `[type:1][length:1][payload:0-255][checksum:1]`
- Commands: KEY_DOWN(0x01), KEY_UP(0x02), MOUSE_MOVE(0x03), MOUSE_BUTTON(0x04), MOUSE_SCROLL(0x05), RESET(0x06)
- KEY payload: `[modifier:1][keycode:1]`
- MOUSE_MOVE payload: `[dx:i16 LE][dy:i16 LE]`

C implementation mirrors Python exactly in `firmware/esp32-hid/main/protocol.{h,c}`.

## Running

```bash
mise run kvmd:vm        # Full sim: QEMU VM + VNC video + QMP HID injection
mise run kvmd:sim       # UART-only sim: socat ptys + HID protocol logger
mise run kicad          # Open KiCad 10 project
```

## Tools

- **uv** for all Python execution (`uv run` with PEP 723 inline script metadata)
- **mise** for task running
- **KiCad 10** via flatpak (beta channel)
- **npx agent-browser** for browser automation/testing
- **socat** for virtual serial pairs in simulation
- **QEMU** for VM-based full simulation

## Testing

```bash
cd software/sim && python -m pytest -v      # 8 protocol tests
cd software/kvmd && python -m pytest -v     # 19 kvmd tests (HID, ATX, server, E2E)
```

## Design Decisions

- Simulation-first: iterate in software before fabricating hardware
- Carrier board approach: Duo S and ESP32-S3 as socketed modules, not designed onto PCB
- UART between Duo S and ESP32 (simple, proven, same as PiKVM's Pico HID)
- Single USB cable to target via on-board USB2514B hub
- 3D-printed DIN-rail enclosure

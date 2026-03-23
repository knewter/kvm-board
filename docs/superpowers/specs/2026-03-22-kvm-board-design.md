# KVM Board Design Spec

## Overview

An open-source KVM-over-IP device built as a carrier PCB for a Milk-V Duo S (RISC-V) and ESP32-S3, running GL-KVM/PiKVM-derived software. Designed in KiCad 10.

## Goals

- Remote keyboard, video, mouse control of a target machine over IP
- HDMI capture at 1080p30 via MJPEG streaming
- USB HID emulation (keyboard + mouse) via ESP32-S3
- USB mass storage emulation for remote ISO mounting via Duo S
- ATX power control (power on/off, reset, LED status reading)
- Single USB cable to target (via on-board USB hub)
- Network access via Ethernet (100Mbps) or WiFi 6 (user's choice)
- 3D-printed DIN-rail mountable enclosure
- Hardware designed in KiCad 10 with Python API automation

## Hardware Architecture

### Approach

Integrated carrier PCB with module sockets for Milk-V Duo S and ESP32-S3 dev boards. Active ICs (HDMI bridge, USB hub, ATX control) soldered on-board. 4-layer PCB, ~100x80mm.

### Block Diagram

```
TARGET MACHINE                          NETWORK
┌──────────┐                           ┌──────────┐
│  HDMI Out├───────────────┐           │ Ethernet │
│          │               │           │ / WiFi   │
│  USB Port├──┐            │           └────┬─────┘
└──────────┘  │            │                │
              │            │                │
══════════════╪════════════╪════════════════╪═══════════
 CARRIER PCB  │            │                │
              │     ┌──────┴──────┐   ┌─────┴────────┐
              │     │  TC358743   │   │ Milk-V Duo S  │
              │     │ HDMI→CSI    ├──►│ (SG2000)      │
              │     └─────────────┘   │               │
              │       CSI 2-lane      │ KVMD Software │
              │                       │ uStreamer     │
              │                       │ Web UI        │
              │                       │               │
              │     ┌─────────────┐   │ USB Gadget:   │
              ├────►│ USB 2.0 Hub │◄──┤ Mass Storage  │
              │     │ (USB2514B)  │   └────┬──────────┘
              │     └──────┬──────┘        │ UART
              │            │               │
              │     ┌──────┴──────┐        │
              │     │  ESP32-S3   │◄───────┘
              │     │  USB HID:   │
              │     │  KB + Mouse │
              │     └─────────────┘
              │
              │     ┌─────────────┐   ┌──────────────┐
              │     │ ATX Control │   │ TARGET MOBO  │
              │     │ Optocouplers├──►│ Front Panel  │
              │     │ + LED Sense │◄──┤ Header       │
              │     └──────┬──────┘   └──────────────┘
              │     Duo S GPIO
══════════════╪═════════════════════════════════════════
```

### Bill of Materials

#### Modules (socketed)

| Component       | Part                  | Description                                    | Est. Price |
|-----------------|-----------------------|------------------------------------------------|------------|
| Milk-V Duo S    | Duo S (SG2000)        | 512MB RAM, WiFi 6, BT5, Ethernet, 2x CSI      | $11.00     |
| ESP32-S3        | ESP32-S3-DevKitC-1    | N16R8 or similar dev board                     | $5.00      |

#### Active ICs (soldered on carrier)

| Component           | Part Number      | Package  | Description                          | Est. Price |
|---------------------|------------------|----------|--------------------------------------|------------|
| HDMI-to-CSI Bridge  | TC358743XBG      | BGA-80   | HDMI 1.4 receiver to MIPI CSI-2     | $6.00      |
| USB 2.0 Hub         | USB2514B-I/M2    | QFN-36   | 4-port USB 2.0 hub controller       | $3.50      |
| HDMI ESD Protection | TPD12S016PWR     | TSSOP-24 | HDMI port ESD + level shifting       | $2.00      |
| 3.3V Regulator      | AMS1117-3.3      | SOT-223  | TC358743 I/O, general logic          | $0.30      |
| 1.8V Regulator      | AMS1117-1.8      | SOT-223  | TC358743 core                        | $0.30      |
| 1.2V Regulator      | AMS1117-1.2      | SOT-223  | TC358743 PLL                         | $0.30      |

#### Passive & Discrete Components

| Component        | Qty  | Description                                        | Est. Price |
|------------------|------|----------------------------------------------------|------------|
| ATX Optocouplers | 4    | PC817 — power sw, reset sw, power LED, HDD LED     | $0.80      |
| Decoupling Caps  | ~30  | 100nF 0402, 10uF 0805, 1uF 0402                   | $1.00      |
| Resistors        | ~20  | Pull-ups, current limiting, termination (0402/0603) | $0.50      |
| 24MHz Crystal    | 1    | USB2514B reference clock                           | $0.50      |
| 27MHz Crystal    | 1    | TC358743 reference clock                           | $0.50      |
| Ferrite Beads    | ~5   | Power filtering for analog/digital domains         | $0.30      |
| Status LEDs      | 3-4  | Power, network, HDMI link, activity                | $0.40      |

#### Connectors

| Connector                | Qty | Description                                  | Est. Price |
|--------------------------|-----|----------------------------------------------|------------|
| HDMI Type-A Receptacle   | 1   | HDMI input from target                       | $0.80      |
| USB-A Receptacle         | 1   | USB output to target (HID + mass storage)    | $0.30      |
| USB-C Receptacle         | 1   | Power input (5V only, no PD — CC resistors)  | $0.50      |
| RJ45 Jack                | 1   | Ethernet passthrough from Duo S              | $1.00      |
| 15-pin FPC Connector     | 1   | CSI ribbon — TC358743 to Duo S               | $0.30      |
| ATX Header (2x5 2.54mm)  | 1   | Front panel cable to target mobo             | $0.20      |
| Module Pin Headers       | 2   | Sockets for Duo S and ESP32-S3               | $1.50      |

#### PCB & Assembly

| Item           | Description                              | Est. Price (qty 5) |
|----------------|------------------------------------------|---------------------|
| 4-layer PCB    | 100x80mm, ENIG, impedance controlled     | $15.00/ea           |
| SMD Assembly   | JLCPCB/PCBWay for SMD parts              | $10.00/ea           |

**Total estimated cost per unit: ~$62 (qty 5), ~$40-45 (qty 50+)**

### PCB Specifications

- **Layers**: 4 (Signal / GND / Power / Signal)
- **Dimensions**: ~100mm x 80mm
- **Finish**: ENIG
- **Impedance control**: Required for CSI differential pairs and USB
- **Mounting**: 4x M3 mounting holes for DIN-rail enclosure

### Key Signal Routing

- **CSI**: 2 differential data lanes + 1 clock lane, TC358743 → Duo S J2 / CAM1 (RPi-compatible 15-pin FPC). Short traces, impedance controlled (100 ohm differential).
- **UART**: 2 wires TX/RX, Duo S GPIO → ESP32-S3 GPIO. 115200 baud.
- **USB**: Differential pairs (90 ohm), USB2514B downstream to ESP32-S3 and Duo S, upstream to target USB-A connector.
- **ATX GPIO**: 4 GPIOs from Duo S → PC817 optocoupler inputs → ATX header outputs.
- **I2C**: Duo S → TC358743 for configuration/EDID (shared with CSI bus).
- **Power**: 5V USB-C input → 3.3V/1.8V/1.2V regulators. Modules powered via 5V from headers.

## Software Architecture

### ESP32-S3 Firmware (C, ESP-IDF + TinyUSB)

- USB composite device: HID keyboard + HID mouse + absolute pointing device
- UART serial protocol for receiving commands from Duo S
- Packet format: `[type:1][length:1][payload:N][checksum:1]`
  - Types: KEY_DOWN, KEY_UP, MOUSE_MOVE, MOUSE_BUTTON, MOUSE_SCROLL, RESET
- Built with ESP-IDF, TinyUSB component for USB device stack
- OTA update capability via UART (stretch goal)

### Milk-V Duo S System (Linux)

- **OS**: Buildroot-based Linux for SG2000 (Milk-V official SDK)
- **KVMD** (Python): Forked from GL-KVM KVMD
  - Video capture via V4L2 from TC358743
  - HID dispatch over UART to ESP32-S3
  - USB gadget mass storage via configfs
  - ATX control via GPIO/sysfs
  - WebSocket API for web frontend
- **uStreamer** (C): Low-latency MJPEG streamer from V4L2 source
- **Web UI** (JavaScript): GL-KVM web interface — video viewer, virtual keyboard/mouse, ISO upload, ATX controls
- **Nginx**: Reverse proxy for KVMD + uStreamer
- **Device tree overlay**: Custom overlay for SG2000 CSI ← TC358743 (porting from RPi reference)

### Data Flow

```
Browser ──WebSocket──► Nginx ──► KVMD ──► UART ──► ESP32-S3 ──USB──► Target
                         │         │
                         │         ├──► V4L2 (TC358743) ──► uStreamer ──► Browser
                         │         ├──► GPIO (ATX control)
                         │         └──► configfs (USB mass storage)
                         │
                         └──► uStreamer (MJPEG stream)
```

## KiCad 10 Automation

Python scripts using the `kicad-python` IPC API:

- **`generate_bom.py`** — Extract BOM from schematic, cross-reference JLCPCB parts
- **`export_gerbers.py`** — Export manufacturing files with JLCPCB layer mappings
- **`run_drc.py`** — Programmatic design rule checks
- **`validate_parts.py`** — Verify footprints have 3D models, symbols have supplier part numbers

KiCad 10 installed locally via mise task (`mise run kicad:install`) as an AppImage.

## Repository Structure

```
kvm-board/
├── hardware/
│   ├── kvm-carrier.kicad_pro
│   ├── kvm-carrier.kicad_sch
│   ├── kvm-carrier.kicad_pcb
│   ├── libs/
│   │   ├── symbols/
│   │   ├── footprints/
│   │   └── 3dmodels/
│   └── manufacturing/
├── firmware/
│   └── esp32-hid/
│       ├── main/
│       ├── components/
│       └── sdkconfig
├── software/
│   ├── kvmd/
│   ├── ustreamer/
│   ├── web/
│   ├── overlays/
│   ├── buildroot/
│   └── sim/              # Integration test mocks
├── enclosure/
│   ├── din-rail-case.step
│   └── din-rail-case.scad
├── scripts/
│   ├── kicad/
│   └── flash/
├── docs/
├── mise.toml
└── .gitignore
```

## Enclosure

- 3D-printed, designed for DIN-rail clip mounting
- Material: PETG or ASA for heat resistance
- Openings for: HDMI, USB-A (target), USB-C (power), RJ45, ATX cable, status LEDs
- PCB mounts on 4x M3 standoffs
- Snap-fit or screw-close lid

## Simulation Strategy

Development is simulation-first: iterate in software until the simulator shows everything working, then go to hardware.

### Layer 1: Analog Circuit Simulation (ngspice)

KiCad 10's built-in ngspice simulator validates analog subcircuits:

- **Power supply** (`mise run sim:power`): LDO regulation, ripple, load transient response for 3.3V/1.8V/1.2V rails
- **ATX control** (`mise run sim:atx`): Optocoupler switching characteristics, timing, pull-up sizing

SPICE netlists exported from KiCad schematics into `hardware/sim/`.

### Layer 2: ESP32-S3 Firmware Simulation (QEMU)

- Build ESP32-S3 HID firmware with ESP-IDF
- Run in QEMU (`mise run sim:esp32`) — ESP-IDF has built-in QEMU support for ESP32-S3
- Test USB HID enumeration, UART protocol parsing, report generation
- No hardware needed

### Layer 3: Full Integration Simulation

`mise run sim:integration` wires up the full pipeline without any hardware:

```
Browser → KVMD Mock (Python) → Virtual UART (socat) → HID Simulator (Python)
                                    pty pair
```

- **socat** creates a virtual serial pair (two ptys wired together)
- **kvmd_mock.py** serves a web UI with test buttons, sends HID commands over virtual UART
- **hid_sim.py** receives commands on the other end, parses the protocol, logs HID reports
- Click a button in the browser → see the HID report on the simulated ESP32 side

This proves: WebSocket protocol, UART framing, command serialization, HID report generation.

### Layer 4: Hardware Validation (post-PCB)

Once the board is fabricated:

1. **Power rails**: Measure 3.3V/1.8V/1.2V with multimeter/scope, compare to ngspice
2. **I2C**: Scan bus, verify TC358743 responds at expected address
3. **CSI video**: `v4l2-ctl --list-devices`, verify TC358743 appears
4. **USB hub**: `lsusb` on target, verify HID + mass storage enumeration
5. **ATX**: Toggle GPIO, verify optocoupler output with logic analyzer
6. **End-to-end**: Full KVMD stack, open web UI, control target machine

### Mise Simulation Tasks

| Task | Command | What it tests |
|------|---------|---------------|
| Power sim | `mise run sim:power` | Voltage regulation, ripple |
| ATX sim | `mise run sim:atx` | Optocoupler switching |
| ESP32 sim | `mise run sim:esp32` | HID firmware in QEMU |
| Integration | `mise run sim:integration` | Full KVMD → UART → HID pipeline |
| All | `mise run sim:all` | Everything above |

## Risks

| Risk | Mitigation |
|------|------------|
| TC358743 CSI driver porting to SG2000 | RPi + Jetson drivers as reference; V4L2 subdev framework is standard |
| BGA soldering for TC358743 | Use JLCPCB/PCBWay assembly service |
| USB hub timing with gadget + HID | USB2514B is well-characterized; test enumeration order |
| Duo S 512MB RAM for video streaming | uStreamer is lightweight; PiKVM runs on 1GB RPi with headroom |
| KiCad 10 RC stability | Fall back to KiCad 9 if blocking bugs found; file format compatible |

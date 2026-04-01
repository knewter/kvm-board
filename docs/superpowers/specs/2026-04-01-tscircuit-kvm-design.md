# kehVM Carrier Board in tscircuit — Design Spec

> Clean-room reimplementation of the KVM-over-IP carrier board using tscircuit's TypeScript/React framework. Not a port — uses tscircuit idioms and lets its placer/router make independent decisions.

## Goal

Build the same KVM carrier board (Milk-V Duo S + ESP32-S3, HDMI capture, USB hub, ATX control, power supply) in tscircuit to compare:
- Placement quality (component arrangement, board utilization)
- Routing completeness (unconnected nets, shorts)
- Developer experience (code clarity, iteration speed)
- Board dimensions tscircuit chooses vs our fixed 120x92mm

## Project Structure

```
tscircuit-kvm/
  lib/
    power-supply.tsx      — USB-C PD input + LDO/DCDC regulators
    hdmi-capture.tsx      — TC358743XBG BGA + supporting passives
    usb-hub.tsx           — USB2514B QFN + crystal + port passives
    milkv-duos.tsx        — 2x25 pin header subcircuit (module socket)
    esp32-s3.tsx          — 2x20 pin header subcircuit (module socket)
    atx-control.tsx       — Optocouplers + LED sense + button passthrough
    connectors.tsx        — Edge connectors (HDMI, USB-C, RJ45, CSI, ATX-24)
  board.tsx               — Top-level: composes subcircuits, defines inter-module traces
  package.json
  tsconfig.json
```

## Subcircuit Design

Each `.tsx` file exports a React component that encapsulates one functional block. Internal connectivity (decoupling caps to IC power pins, crystal to oscillator pins, etc.) is defined within the subcircuit. External interfaces are exposed as named ports.

### Power Supply (`power-supply.tsx`)

**Inputs:** VBUS (5V from USB-C)
**Outputs:** +3V3, +2V5, +1V8, +1V2, GND

Components:
- USB-C connector power input (VBUS + GND)
- 3.3V regulator (LDO or DCDC) + input/output caps
- 2.5V regulator + caps (for HDMI capture AVDD)
- 1.8V regulator + caps (for HDMI capture IO)
- 1.2V regulator + caps (for HDMI capture core)
- Ferrite beads for analog/digital power separation
- Power indicator LED

Each regulator and its decoupling caps are grouped so tscircuit's packer keeps them together.

### HDMI Capture (`hdmi-capture.tsx`)

**Inputs:** HDMI_D0P/N, HDMI_D1P/N, HDMI_D2P/N, HDMI_CP/N (differential pairs), DDC_SCL/SDA, CEC, HPD, +3V3, +2V5, +1V8, +1V2
**Outputs:** CSI_D0P/N, CSI_D1P/N, CSI_CKP/N (differential pairs to SoC), I2C_SCL/SDA

Components:
- TC358743XBG (csBGA-64, 5x5mm, 0.5mm pitch)
- 27MHz crystal + load caps
- Per-rail decoupling caps (bulk + bypass per power pin)
- REXT bias resistor
- HDMI ESD protection (optional, depends on connector)
- Reset RC circuit

The BGA and its immediate passives form a tight group. Differential pairs use tscircuit's trace constraints for length matching.

### USB Hub (`usb-hub.tsx`)

**Inputs:** USB_UP_DP/DM (upstream from SoC), +3V3
**Outputs:** USB_DN1_DP/DM (to target), USB_DN2_DP/DM (to ESP32)

Components:
- USB2514B (QFN-36)
- 24MHz crystal + load caps
- RBIAS resistor
- Per-port decoupling
- CRFILT / PLLFILT passives
- Reset circuit

### Module Sockets

**milkv-duos.tsx** — `<subcircuit>` wrapping two 1x25 pin headers (J1 outer, J2 inner), spaced 25mm apart. Nets: CSI lanes, I2C, UART, USB upstream, ethernet RGMII, +3V3, +5V, GND.

**esp32-s3.tsx** — `<subcircuit>` wrapping two 1x20 pin headers (J3 outer, J4 inner), spaced 25mm apart. Nets: USB downstream, UART crosslink, SPI, +3V3, GND.

Each module subcircuit defines the header-to-net mapping based on the actual module pinout. The headers are grouped with fixed relative spacing (module width).

### ATX Control (`atx-control.tsx`)

**Inputs:** PWR_BTN_L, RST_BTN_L, HDD_LED_P/N, PWR_LED_P/N (from ATX connector)
**Outputs:** PWR_BTN, RST_BTN (active-low to SoC GPIO), LED status signals

Components:
- 2x optocouplers (power button, reset button isolation)
- LED sense resistors (HDD activity, power LED detection)
- Current-limit resistors
- ESD protection

### Connectors (`connectors.tsx`)

Edge-positioned connectors. Each gets a position hint anchoring it to a board edge:
- **J6** HDMI Type-A receptacle (top edge)
- **J8** USB-C (top edge, power + data)
- **J7** USB-C (top edge, target connection)
- **J9** RJ45 with magnetics (top edge, ethernet)
- **J10** FPC connector (bottom edge, CSI ribbon)
- **J5** ATX 24-pin header (bottom edge)

Positions use `pcbX` relative expressions but no hard coordinates — tscircuit decides the actual locations along each edge.

## Top-Level Board (`board.tsx`)

Composes all subcircuits and defines:
- Board parameters: 4 layers, autorouter enabled
- Power distribution: VBUS to power supply, rail outputs to consumers
- Signal routing: HDMI connector to capture IC, CSI output to SoC header, USB paths through hub, ATX signals through optocouplers
- Ground: shared GND net

No interior placement constraints. Edge connectors anchored to edges. Module headers anchored to opposite sides. Everything else is free.

## Layer Stackup

| Layer | Purpose |
|-------|---------|
| F.Cu | Signal + GND pour |
| In1.Cu | GND plane |
| In2.Cu | +3V3 plane |
| B.Cu | Signal + GND pour |

Configured via tscircuit's `<board layers={4} />` property.

## Dev Server

tscircuit has a built-in dev server (`tsci dev`) that provides:
- Real-time PCB preview as you edit code
- Schematic view
- 3D board visualization
- Solver visualization (watch the packer work)
- Hot reload on file save

We'll set this up as a mise task (`mise run tscircuit:dev`) so it integrates with the existing workflow.

## Build & Export

- `tsci build` — produces Circuit JSON
- `tsci build --kicad-project` — exports `.kicad_pcb` + `.kicad_sch` for comparison
- DRC via `kicad-cli pcb drc` on the exported board

## What We're Extracting From Existing Code

From `gen_schematics.py` we extract:
- Component list (reference designators, footprints, values)
- Net connectivity (which pins connect to which)
- Power rail topology

We do NOT extract:
- Placement positions (let tscircuit decide)
- Routing (let tscircuit decide)
- Board dimensions (let tscircuit decide)
- Silkscreen/cosmetics (irrelevant to comparison)

## Success Criteria

1. `tsci build` completes without errors
2. KiCad export produces valid `.kicad_pcb`
3. DRC: 0 shorts
4. Compare unconnected count vs our pipeline (baseline: 37-41)
5. Dev server shows real-time board preview
6. Board dimensions and component arrangement are reasonable

## Non-Goals

- Manufacturing-ready output (no Gerber generation, BOM, pick-and-place)
- Silkscreen aesthetics (USGC cartouche, etc.)
- Exact footprint matching (use tscircuit's library defaults where possible)
- Performance benchmarking (placement speed, memory usage)

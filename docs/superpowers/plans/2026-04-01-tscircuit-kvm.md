# tscircuit kehVM Carrier Board Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the KVM-over-IP carrier board from scratch in tscircuit, with dev server for live preview and KiCad export for comparison against our existing pipeline.

**Architecture:** 7 subcircuit components composed into a top-level board. Each subcircuit encapsulates one functional block (power, HDMI capture, USB hub, etc.) with internal nets and exposed ports. tscircuit handles all placement and routing. Dev server provides real-time visualization.

**Tech Stack:** TypeScript, React/JSX (tscircuit), Node.js, `tsci` CLI.

---

### Task 1: Project Scaffold

**Files:**
- Create: `tscircuit-kvm/package.json`
- Create: `tscircuit-kvm/tsconfig.json`
- Create: `tscircuit-kvm/index.tsx` (minimal board)

- [ ] **Step 1: Initialize the project directory**

```bash
mkdir -p tscircuit-kvm
```

- [ ] **Step 2: Create package.json**

Create `tscircuit-kvm/package.json`:

```json
{
  "name": "kehvm-carrier",
  "version": "0.1.0",
  "type": "module",
  "scripts": {
    "dev": "tsci dev",
    "build": "tsci build",
    "build:kicad": "tsci build --kicad-project"
  },
  "devDependencies": {
    "tscircuit": "latest",
    "@tscircuit/core": "latest"
  }
}
```

- [ ] **Step 3: Create tsconfig.json**

Create `tscircuit-kvm/tsconfig.json`:

```json
{
  "compilerOptions": {
    "target": "ES2020",
    "module": "ESNext",
    "moduleResolution": "bundler",
    "jsx": "react-jsx",
    "jsxImportSource": "@tscircuit/core",
    "strict": true,
    "esModuleInterop": true,
    "skipLibCheck": true,
    "outDir": "dist",
    "rootDir": "."
  },
  "include": ["*.tsx", "*.ts", "lib/**/*.tsx", "lib/**/*.ts"]
}
```

- [ ] **Step 4: Create minimal board to verify toolchain**

Create `tscircuit-kvm/index.tsx`:

```tsx
export default () => (
  <board width="120mm" height="92mm" layers={4}>
    <resistor name="R_TEST" resistance="10k" footprint="0402" />
  </board>
)
```

- [ ] **Step 5: Install dependencies and verify dev server**

```bash
cd tscircuit-kvm && npm install && npx tsci dev &
sleep 3
curl -s http://localhost:3020 | head -5
kill %1
```

Expected: Dev server responds with HTML. If `tsci` is not found, install globally: `npm install -g tscircuit`.

- [ ] **Step 6: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: tscircuit project scaffold with dev server"
```

---

### Task 2: Power Supply Subcircuit

**Files:**
- Create: `tscircuit-kvm/lib/power-supply.tsx`

- [ ] **Step 1: Create the power supply subcircuit**

Create `tscircuit-kvm/lib/power-supply.tsx`:

```tsx
/**
 * Power Supply — USB-C input, 4 LDO regulators.
 *
 * Inputs:  VBUS (+5V from USB-C), GND
 * Outputs: +3V3, +2V5, +1V8, +1V2
 *
 * Components: 4x AMS1117 LDOs (SOT-223), 2x CC pull-down resistors,
 * bulk input cap, per-regulator input/output/bypass caps, power LED.
 */

interface RegulatorProps {
  name: string
  value: string
  inputNet: string
  outputNet: string
}

const Regulator = ({ name, value, inputNet, outputNet }: RegulatorProps) => (
  <group name={name}>
    <chip
      name="U"
      footprint="sot223"
      pinLabels={{ pin1: "GND", pin2: "VOUT", pin3: "VIN" }}
    />
    <capacitor name="CIN" capacitance="10uF" footprint="0805" />
    <capacitor name="COUT" capacitance="10uF" footprint="0805" />
    <capacitor name="CBY" capacitance="100nF" footprint="0402" />

    {/* Input cap to input rail */}
    <trace from=".CIN > .pin1" to=".U > .VIN" />
    <trace from=".CIN > .pin1" to={`net.${inputNet}`} />
    <trace from=".CIN > .pin2" to="net.GND" />

    {/* Output caps to output rail */}
    <trace from=".COUT > .pin1" to=".U > .VOUT" />
    <trace from=".COUT > .pin1" to={`net.${outputNet}`} />
    <trace from=".COUT > .pin2" to="net.GND" />
    <trace from=".CBY > .pin1" to={`net.${outputNet}`} />
    <trace from=".CBY > .pin2" to="net.GND" />

    {/* Regulator GND */}
    <trace from=".U > .GND" to="net.GND" />
  </group>
)

export const PowerSupply = () => (
  <subcircuit name="PWR">
    {/* USB-C CC pull-down resistors (5.1k to GND for USB PD) */}
    <resistor name="R_CC1" resistance="5.1k" footprint="0402" />
    <resistor name="R_CC2" resistance="5.1k" footprint="0402" />
    <trace from=".R_CC1 > .pin1" to="net.USB_CC1" />
    <trace from=".R_CC1 > .pin2" to="net.GND" />
    <trace from=".R_CC2 > .pin1" to="net.USB_CC2" />
    <trace from=".R_CC2 > .pin2" to="net.GND" />

    {/* Bulk input cap (47uF on 5V rail) */}
    <capacitor name="C_BULK" capacitance="47uF" footprint="1206" />
    <trace from=".C_BULK > .pin1" to="net.VBUS" />
    <trace from=".C_BULK > .pin2" to="net.GND" />

    {/* Power LED with current-limiting resistor */}
    <resistor name="R_LED" resistance="1k" footprint="0402" />
    <led name="D_PWR" color="green" footprint="0805" />
    <trace from=".R_LED > .pin1" to="net.VBUS" />
    <trace from=".R_LED > .pin2" to=".D_PWR > .anode" />
    <trace from=".D_PWR > .cathode" to="net.GND" />

    {/* 4 LDO regulators */}
    <Regulator name="REG_3V3" value="AMS1117-3.3" inputNet="VBUS" outputNet="+3V3" />
    <Regulator name="REG_2V5" value="AMS1117-2.5" inputNet="+3V3" outputNet="+2V5" />
    <Regulator name="REG_1V8" value="AMS1117-1.8" inputNet="+3V3" outputNet="+1V8" />
    <Regulator name="REG_1V2" value="AMS1117-1.2" inputNet="+3V3" outputNet="+1V2" />
  </subcircuit>
)
```

- [ ] **Step 2: Wire into board and verify dev server**

Update `tscircuit-kvm/index.tsx`:

```tsx
import { PowerSupply } from "./lib/power-supply"

export default () => (
  <board width="120mm" height="92mm" layers={4} autorouter="auto-local">
    <PowerSupply />
  </board>
)
```

- [ ] **Step 3: Run dev server and verify rendering**

```bash
cd tscircuit-kvm && npx tsci dev
```

Open http://localhost:3020, verify the power supply components render in PCB view. Check schematic view shows correct connectivity.

- [ ] **Step 4: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: power supply subcircuit (4 LDOs, USB-C CC, power LED)"
```

---

### Task 3: HDMI Capture Subcircuit

**Files:**
- Create: `tscircuit-kvm/lib/hdmi-capture.tsx`

- [ ] **Step 1: Create the HDMI capture subcircuit**

Create `tscircuit-kvm/lib/hdmi-capture.tsx`:

```tsx
/**
 * HDMI Capture — TC358743XBG HDMI-to-CSI-2 bridge.
 *
 * Inputs:  HDMI differential pairs (D0-D2, CLK), DDC, CEC, HPD, power rails
 * Outputs: CSI-2 differential pairs (D0-D1, CLK), I2C
 *
 * The TC358743XBG is a csBGA-64 (5x5mm, 0.5mm pitch).
 * Pin mapping from the datasheet.
 */

export const HdmiCapture = () => (
  <subcircuit name="HDMI_CAP">
    <group name="IC_GROUP">
      {/* TC358743XBG — HDMI to CSI-2 bridge (csBGA-64) */}
      <chip
        name="U_HDMI"
        footprint="bga64_p0.5mm_5x5mm"
        pinLabels={{
          // HDMI input pairs
          A2: "HDMI_D2P", B2: "HDMI_D2N",
          A4: "HDMI_D1P", B4: "HDMI_D1N",
          A6: "HDMI_D0P", B6: "HDMI_D0N",
          A8: "HDMI_CKP", B8: "HDMI_CKN",
          // CSI-2 output pairs
          H2: "CSI_D0P", G2: "CSI_D0N",
          H4: "CSI_D1P", G4: "CSI_D1N",
          H6: "CSI_CKP", G6: "CSI_CKN",
          // Control
          E1: "SDA", F1: "SCL",
          D1: "RESETN",
          C1: "INT_N",
          G1: "CEC",
          H1: "HPD",
          // Clock
          E8: "XIN", F8: "XOUT",
          // Power — DVDD (1.2V core)
          C3: "DVDD1", D4: "DVDD2", E5: "DVDD3",
          // Power — AVDD (1.8V analog)
          C7: "AVDD1", D6: "AVDD2",
          // Power — PVDD (3.3V IO)
          F3: "PVDD1", G5: "PVDD2",
          // Ground
          D2: "GND1", E3: "GND2", F5: "GND3",
          C5: "GND4", D8: "GND5", G7: "GND6",
          H8: "GND7",
          // HDMI misc
          B1: "DDC_SCL", A1: "DDC_SDA",
          H7: "HDMI_HPD_5V",
        }}
      />

      {/* Decoupling caps — grouped near IC */}
      {/* DVDD (1.2V) bypass */}
      <capacitor name="C_DV1" capacitance="100nF" footprint="0402" />
      <capacitor name="C_DV2" capacitance="100nF" footprint="0402" />
      <capacitor name="C_DV3" capacitance="100nF" footprint="0402" />
      {/* AVDD (1.8V) bypass */}
      <capacitor name="C_AV1" capacitance="100nF" footprint="0402" />
      <capacitor name="C_AV2" capacitance="100nF" footprint="0402" />
      {/* PVDD (3.3V) bypass */}
      <capacitor name="C_PV1" capacitance="100nF" footprint="0402" />
      <capacitor name="C_PV2" capacitance="100nF" footprint="0402" />
    </group>

    {/* Ferrite beads for analog supply filtering */}
    <inductor name="FB_AVDD" footprint="0603" inductance="600R" />
    <inductor name="FB_DVDD" footprint="0603" inductance="600R" />

    {/* 27MHz crystal + load caps */}
    <chip
      name="X1"
      footprint="smd_crystal_3225"
      pinLabels={{ pin1: "XIN", pin2: "GND", pin3: "XOUT", pin4: "GND2" }}
    />
    <capacitor name="C_X1" capacitance="10pF" footprint="0402" />
    <capacitor name="C_X2" capacitance="10pF" footprint="0402" />

    {/* I2C pull-ups */}
    <resistor name="R_SCL" resistance="4.7k" footprint="0402" />
    <resistor name="R_SDA" resistance="4.7k" footprint="0402" />

    {/* Reset pull-up + filter cap */}
    <resistor name="R_RST" resistance="10k" footprint="0402" />
    <capacitor name="C_RST" capacitance="100nF" footprint="0402" />

    {/* REXT bias resistor */}
    <resistor name="R_EXT" resistance="2k" footprint="0402" />

    {/* PCKIN filter cap */}
    <capacitor name="C_PCKIN" capacitance="100nF" footprint="0402" />

    {/* === Traces === */}

    {/* DVDD power (1.2V via ferrite bead) */}
    <trace from=".FB_DVDD > .pin1" to="net.+1V2" />
    <trace from=".FB_DVDD > .pin2" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .U_HDMI > .DVDD1" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .U_HDMI > .DVDD2" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .U_HDMI > .DVDD3" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .C_DV1 > .pin1" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .C_DV1 > .pin2" to="net.GND" />
    <trace from=".IC_GROUP > .C_DV2 > .pin1" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .C_DV2 > .pin2" to="net.GND" />
    <trace from=".IC_GROUP > .C_DV3 > .pin1" to="net.DVDD_FILT" />
    <trace from=".IC_GROUP > .C_DV3 > .pin2" to="net.GND" />

    {/* AVDD power (1.8V via ferrite bead) */}
    <trace from=".FB_AVDD > .pin1" to="net.+1V8" />
    <trace from=".FB_AVDD > .pin2" to="net.AVDD_FILT" />
    <trace from=".IC_GROUP > .U_HDMI > .AVDD1" to="net.AVDD_FILT" />
    <trace from=".IC_GROUP > .U_HDMI > .AVDD2" to="net.AVDD_FILT" />
    <trace from=".IC_GROUP > .C_AV1 > .pin1" to="net.AVDD_FILT" />
    <trace from=".IC_GROUP > .C_AV1 > .pin2" to="net.GND" />
    <trace from=".IC_GROUP > .C_AV2 > .pin1" to="net.AVDD_FILT" />
    <trace from=".IC_GROUP > .C_AV2 > .pin2" to="net.GND" />

    {/* PVDD power (3.3V direct) */}
    <trace from=".IC_GROUP > .U_HDMI > .PVDD1" to="net.+3V3" />
    <trace from=".IC_GROUP > .U_HDMI > .PVDD2" to="net.+3V3" />
    <trace from=".IC_GROUP > .C_PV1 > .pin1" to="net.+3V3" />
    <trace from=".IC_GROUP > .C_PV1 > .pin2" to="net.GND" />
    <trace from=".IC_GROUP > .C_PV2 > .pin1" to="net.+3V3" />
    <trace from=".IC_GROUP > .C_PV2 > .pin2" to="net.GND" />

    {/* GND pins */}
    <trace from=".IC_GROUP > .U_HDMI > .GND1" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .GND2" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .GND3" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .GND4" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .GND5" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .GND6" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .GND7" to="net.GND" />

    {/* Crystal */}
    <trace from=".X1 > .XIN" to=".IC_GROUP > .U_HDMI > .XIN" />
    <trace from=".X1 > .XOUT" to=".IC_GROUP > .U_HDMI > .XOUT" />
    <trace from=".C_X1 > .pin1" to=".X1 > .XIN" />
    <trace from=".C_X1 > .pin2" to="net.GND" />
    <trace from=".C_X2 > .pin1" to=".X1 > .XOUT" />
    <trace from=".C_X2 > .pin2" to="net.GND" />
    <trace from=".X1 > .GND" to="net.GND" />
    <trace from=".X1 > .GND2" to="net.GND" />

    {/* I2C pull-ups to 3.3V */}
    <trace from=".R_SCL > .pin1" to="net.+3V3" />
    <trace from=".R_SCL > .pin2" to="net.I2C_SCL" />
    <trace from=".R_SDA > .pin1" to="net.+3V3" />
    <trace from=".R_SDA > .pin2" to="net.I2C_SDA" />
    <trace from=".IC_GROUP > .U_HDMI > .SCL" to="net.I2C_SCL" />
    <trace from=".IC_GROUP > .U_HDMI > .SDA" to="net.I2C_SDA" />

    {/* Reset circuit */}
    <trace from=".R_RST > .pin1" to="net.+3V3" />
    <trace from=".R_RST > .pin2" to="net.TC358743_RESETN" />
    <trace from=".C_RST > .pin1" to="net.TC358743_RESETN" />
    <trace from=".C_RST > .pin2" to="net.GND" />
    <trace from=".IC_GROUP > .U_HDMI > .RESETN" to="net.TC358743_RESETN" />

    {/* REXT bias (to GND) */}
    <trace from=".R_EXT > .pin1" to="net.+3V3" />
    <trace from=".R_EXT > .pin2" to="net.REXT_BIAS" />

    {/* PCKIN filter */}
    <trace from=".C_PCKIN > .pin1" to="net.PCKIN_FILT" />
    <trace from=".C_PCKIN > .pin2" to="net.GND" />

    {/* HDMI differential pairs — exposed as net names */}
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_D0P" to="net.HDMID0P" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_D0N" to="net.HDMID0N" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_D1P" to="net.HDMID1P" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_D1N" to="net.HDMID1N" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_D2P" to="net.HDMID2P" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_D2N" to="net.HDMID2N" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_CKP" to="net.HDMICP" />
    <trace from=".IC_GROUP > .U_HDMI > .HDMI_CKN" to="net.HDMICN" />

    {/* CSI-2 differential pairs — exposed as net names */}
    <trace from=".IC_GROUP > .U_HDMI > .CSI_D0P" to="net.CSI_D0P" />
    <trace from=".IC_GROUP > .U_HDMI > .CSI_D0N" to="net.CSI_D0N" />
    <trace from=".IC_GROUP > .U_HDMI > .CSI_D1P" to="net.CSI_D1P" />
    <trace from=".IC_GROUP > .U_HDMI > .CSI_D1N" to="net.CSI_D1N" />
    <trace from=".IC_GROUP > .U_HDMI > .CSI_CKP" to="net.CSI_CKP" />
    <trace from=".IC_GROUP > .U_HDMI > .CSI_CKN" to="net.CSI_CKN" />

    {/* Control signals */}
    <trace from=".IC_GROUP > .U_HDMI > .HPD" to="net.HDMI_HPD" />
    <trace from=".IC_GROUP > .U_HDMI > .CEC" to="net.CEC" />
    <trace from=".IC_GROUP > .U_HDMI > .DDC_SCL" to="net.DDC_SCL" />
    <trace from=".IC_GROUP > .U_HDMI > .DDC_SDA" to="net.DDC_SDA" />
  </subcircuit>
)
```

- [ ] **Step 2: Add to board and verify**

Update `tscircuit-kvm/index.tsx` to import and include `<HdmiCapture />`.

- [ ] **Step 3: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: HDMI capture subcircuit (TC358743XBG + passives)"
```

---

### Task 4: USB Hub Subcircuit

**Files:**
- Create: `tscircuit-kvm/lib/usb-hub.tsx`

- [ ] **Step 1: Create the USB hub subcircuit**

Create `tscircuit-kvm/lib/usb-hub.tsx`:

```tsx
/**
 * USB Hub — USB2514B 4-port hub controller.
 *
 * Inputs:  USB_UP_DP/DM (upstream from SoC), +3V3
 * Outputs: USB_DN1_DP/DM (to target), USB_DN2_DP/DM (to ESP32)
 *
 * USB2514B is QFN-36 (6x6mm, 0.5mm pitch).
 */

export const UsbHub = () => (
  <subcircuit name="USB_HUB">
    <group name="HUB_IC">
      <chip
        name="U_HUB"
        footprint="qfn36_p0.5mm_6x6mm"
        pinLabels={{
          // Upstream port
          pin1: "USBDM0", pin2: "USBDP0",
          // Downstream port 1
          pin3: "USBDM1", pin4: "USBDP1",
          // Downstream port 2
          pin5: "USBDM2", pin6: "USBDP2",
          // Downstream port 3 (unused)
          pin7: "USBDM3", pin8: "USBDP3",
          // Downstream port 4 (unused)
          pin9: "USBDM4", pin10: "USBDP4",
          // Crystal
          pin11: "XTALIN", pin12: "XTALOUT",
          // Config
          pin13: "RBIAS",
          pin14: "CRFILT",
          pin15: "PLLFILT",
          // Power
          pin16: "VDD33_1", pin17: "VDD33_2", pin18: "VDD33_3",
          // Ground
          pin19: "GND1", pin20: "GND2",
          // Reset
          pin21: "RESET_N",
          // Misc config
          pin22: "SUSP_IND", pin23: "NON_REM0",
          pin24: "NON_REM1", pin25: "NON_REM2",
          // Pad
          pin37: "GND_PAD",
        }}
      />

      {/* Decoupling caps */}
      <capacitor name="C1" capacitance="100nF" footprint="0402" />
      <capacitor name="C2" capacitance="100nF" footprint="0402" />
      <capacitor name="C3" capacitance="100nF" footprint="0402" />
      <capacitor name="C4" capacitance="10uF" footprint="0805" />
      <capacitor name="C5" capacitance="100nF" footprint="0402" />
    </group>

    {/* 24MHz crystal + load caps */}
    <chip
      name="X_HUB"
      footprint="smd_crystal_3225"
      pinLabels={{ pin1: "XIN", pin2: "GND", pin3: "XOUT", pin4: "GND2" }}
    />
    <capacitor name="C_X1" capacitance="20pF" footprint="0402" />
    <capacitor name="C_X2" capacitance="20pF" footprint="0402" />

    {/* RBIAS resistor */}
    <resistor name="R_BIAS" resistance="12k" footprint="0402" />

    {/* CRFILT cap */}
    <capacitor name="C_CRFILT" capacitance="100nF" footprint="0402" />

    {/* PLLFILT cap */}
    <capacitor name="C_PLLFILT" capacitance="100nF" footprint="0402" />

    {/* Reset pull-up */}
    <resistor name="R_RST" resistance="10k" footprint="0402" />

    {/* === Traces === */}

    {/* USB upstream */}
    <trace from=".HUB_IC > .U_HUB > .USBDM0" to="net.USB_UP_DM" />
    <trace from=".HUB_IC > .U_HUB > .USBDP0" to="net.USB_UP_DP" />

    {/* USB downstream 1 (to target) */}
    <trace from=".HUB_IC > .U_HUB > .USBDM1" to="net.USB_DN1_DM" />
    <trace from=".HUB_IC > .U_HUB > .USBDP1" to="net.USB_DN1_DP" />

    {/* USB downstream 2 (to ESP32) */}
    <trace from=".HUB_IC > .U_HUB > .USBDM2" to="net.USB_DN2_DM" />
    <trace from=".HUB_IC > .U_HUB > .USBDP2" to="net.USB_DN2_DP" />

    {/* Power */}
    <trace from=".HUB_IC > .U_HUB > .VDD33_1" to="net.+3V3" />
    <trace from=".HUB_IC > .U_HUB > .VDD33_2" to="net.+3V3" />
    <trace from=".HUB_IC > .U_HUB > .VDD33_3" to="net.+3V3" />
    <trace from=".HUB_IC > .C1 > .pin1" to="net.+3V3" />
    <trace from=".HUB_IC > .C1 > .pin2" to="net.GND" />
    <trace from=".HUB_IC > .C2 > .pin1" to="net.+3V3" />
    <trace from=".HUB_IC > .C2 > .pin2" to="net.GND" />
    <trace from=".HUB_IC > .C3 > .pin1" to="net.+3V3" />
    <trace from=".HUB_IC > .C3 > .pin2" to="net.GND" />
    <trace from=".HUB_IC > .C4 > .pin1" to="net.+3V3" />
    <trace from=".HUB_IC > .C4 > .pin2" to="net.GND" />
    <trace from=".HUB_IC > .C5 > .pin1" to="net.+3V3" />
    <trace from=".HUB_IC > .C5 > .pin2" to="net.GND" />

    {/* GND */}
    <trace from=".HUB_IC > .U_HUB > .GND1" to="net.GND" />
    <trace from=".HUB_IC > .U_HUB > .GND2" to="net.GND" />
    <trace from=".HUB_IC > .U_HUB > .GND_PAD" to="net.GND" />

    {/* Crystal */}
    <trace from=".X_HUB > .XIN" to=".HUB_IC > .U_HUB > .XTALIN" />
    <trace from=".X_HUB > .XOUT" to=".HUB_IC > .U_HUB > .XTALOUT" />
    <trace from=".C_X1 > .pin1" to=".X_HUB > .XIN" />
    <trace from=".C_X1 > .pin2" to="net.GND" />
    <trace from=".C_X2 > .pin1" to=".X_HUB > .XOUT" />
    <trace from=".C_X2 > .pin2" to="net.GND" />
    <trace from=".X_HUB > .GND" to="net.GND" />
    <trace from=".X_HUB > .GND2" to="net.GND" />

    {/* RBIAS, CRFILT, PLLFILT */}
    <trace from=".R_BIAS > .pin1" to=".HUB_IC > .U_HUB > .RBIAS" />
    <trace from=".R_BIAS > .pin2" to="net.GND" />
    <trace from=".C_CRFILT > .pin1" to=".HUB_IC > .U_HUB > .CRFILT" />
    <trace from=".C_CRFILT > .pin2" to="net.GND" />
    <trace from=".C_PLLFILT > .pin1" to=".HUB_IC > .U_HUB > .PLLFILT" />
    <trace from=".C_PLLFILT > .pin2" to="net.GND" />

    {/* Reset */}
    <trace from=".R_RST > .pin1" to="net.+3V3" />
    <trace from=".R_RST > .pin2" to=".HUB_IC > .U_HUB > .RESET_N" />
    <trace from=".HUB_IC > .U_HUB > .RESET_N" to="net.USB_HUB_RESET_N" />
  </subcircuit>
)
```

- [ ] **Step 2: Add to board and verify**

Update `tscircuit-kvm/index.tsx` to import and include `<UsbHub />`.

- [ ] **Step 3: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: USB hub subcircuit (USB2514B + crystal + passives)"
```

---

### Task 5: Module Sockets (Milk-V Duo S + ESP32-S3)

**Files:**
- Create: `tscircuit-kvm/lib/milkv-duos.tsx`
- Create: `tscircuit-kvm/lib/esp32-s3.tsx`

- [ ] **Step 1: Create Milk-V Duo S module socket**

Create `tscircuit-kvm/lib/milkv-duos.tsx`:

```tsx
/**
 * Milk-V Duo S module socket — 2x 1x25 pin headers (J1 outer, J2 inner).
 * Spaced 25mm apart (module width).
 *
 * Net mapping follows the actual Duo S module pinout.
 */

export const MilkVDuoS = () => (
  <subcircuit name="DUOS">
    <group name="DUOS_HEADERS">
      {/* Outer header (board edge side) */}
      <pinheader
        name="J_OUTER"
        pinCount={26}
        gender="female"
        pitch="2.54mm"
        doubleRow={true}
        pcbX="-12.5mm"
      />

      {/* Inner header */}
      <pinheader
        name="J_INNER"
        pinCount={26}
        gender="female"
        pitch="2.54mm"
        doubleRow={true}
        pcbX="12.5mm"
      />
    </group>

    {/* Key net connections — outer header */}
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin1" to="net.+3V3" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin2" to="net.+5V" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin3" to="net.I2C_SDA" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin5" to="net.I2C_SCL" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin6" to="net.GND" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin8" to="net.DUOS_TO_ESP32" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin10" to="net.ESP32_TO_DUOS" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin14" to="net.GND" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin20" to="net.GND" />
    <trace from=".DUOS_HEADERS > .J_OUTER > .pin25" to="net.GND" />

    {/* USB upstream from SoC */}
    <trace from=".DUOS_HEADERS > .J_INNER > .pin1" to="net.USB_UP_DP" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin2" to="net.USB_UP_DM" />

    {/* CSI lanes from SoC */}
    <trace from=".DUOS_HEADERS > .J_INNER > .pin3" to="net.CSI_D0P" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin4" to="net.CSI_D0N" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin5" to="net.CSI_D1P" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin6" to="net.CSI_D1N" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin7" to="net.CSI_CKP" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin8" to="net.CSI_CKN" />

    {/* Ethernet from SoC */}
    <trace from=".DUOS_HEADERS > .J_INNER > .pin11" to="net.ETH_TXP" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin12" to="net.ETH_TXN" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin13" to="net.ETH_RXP" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin14" to="net.ETH_RXN" />

    {/* ATX control signals */}
    <trace from=".DUOS_HEADERS > .J_INNER > .pin19" to="net.PWR_BTN_L" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin20" to="net.RST_BTN_L" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin21" to="net.HDD_LED_SENSE" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin22" to="net.PWR_LED_SENSE" />

    <trace from=".DUOS_HEADERS > .J_INNER > .pin25" to="net.GND" />
    <trace from=".DUOS_HEADERS > .J_INNER > .pin26" to="net.GND" />
  </subcircuit>
)
```

- [ ] **Step 2: Create ESP32-S3 module socket**

Create `tscircuit-kvm/lib/esp32-s3.tsx`:

```tsx
/**
 * ESP32-S3 module socket — 2x 1x20 pin headers (J3 outer, J4 inner).
 * Spaced 25mm apart (module width).
 */

export const Esp32S3 = () => (
  <subcircuit name="ESP32">
    <group name="ESP32_HEADERS">
      <pinheader
        name="J_OUTER"
        pinCount={40}
        gender="female"
        pitch="2.54mm"
        doubleRow={true}
        pcbX="-12.5mm"
      />
      <pinheader
        name="J_INNER"
        pinCount={40}
        gender="female"
        pitch="2.54mm"
        doubleRow={true}
        pcbX="12.5mm"
      />
    </group>

    {/* Power */}
    <trace from=".ESP32_HEADERS > .J_OUTER > .pin1" to="net.+3V3" />
    <trace from=".ESP32_HEADERS > .J_OUTER > .pin2" to="net.GND" />
    <trace from=".ESP32_HEADERS > .J_OUTER > .pin39" to="net.+3V3" />
    <trace from=".ESP32_HEADERS > .J_OUTER > .pin40" to="net.GND" />

    {/* USB from hub downstream 2 */}
    <trace from=".ESP32_HEADERS > .J_INNER > .pin19" to="net.USB_DN2_DP" />
    <trace from=".ESP32_HEADERS > .J_INNER > .pin20" to="net.USB_DN2_DM" />

    {/* UART crosslink */}
    <trace from=".ESP32_HEADERS > .J_INNER > .pin3" to="net.ESP32_TO_DUOS" />
    <trace from=".ESP32_HEADERS > .J_INNER > .pin4" to="net.DUOS_TO_ESP32" />

    {/* I2C */}
    <trace from=".ESP32_HEADERS > .J_INNER > .pin5" to="net.I2C_SDA" />
    <trace from=".ESP32_HEADERS > .J_INNER > .pin6" to="net.I2C_SCL" />
  </subcircuit>
)
```

- [ ] **Step 3: Add both to board and verify**

Update `tscircuit-kvm/index.tsx` to import and include `<MilkVDuoS />` and `<Esp32S3 />`.

- [ ] **Step 4: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: module socket subcircuits (Milk-V Duo S + ESP32-S3)"
```

---

### Task 6: ATX Control Subcircuit

**Files:**
- Create: `tscircuit-kvm/lib/atx-control.tsx`

- [ ] **Step 1: Create the ATX control subcircuit**

Create `tscircuit-kvm/lib/atx-control.tsx`:

```tsx
/**
 * ATX Control — optocoupler-isolated power/reset buttons + LED sensing.
 *
 * 4x PC817 optocouplers (SOP-4):
 *   - PWR button: SoC GPIO → optocoupler → ATX PWR_BTN
 *   - RST button: SoC GPIO → optocoupler → ATX RST_BTN
 *   - HDD LED sense: ATX HDD_LED → optocoupler → SoC GPIO
 *   - PWR LED sense: ATX PWR_LED → optocoupler → SoC GPIO
 */

interface OptoChannelProps {
  name: string
  driveNet: string
  senseNet: string
  isOutput: boolean  // true = SoC drives, false = SoC senses
}

const OptoChannel = ({ name, driveNet, senseNet, isOutput }: OptoChannelProps) => (
  <group name={name}>
    <chip
      name="U"
      footprint="sop4"
      pinLabels={{ pin1: "ANODE", pin2: "CATHODE", pin3: "EMITTER", pin4: "COLLECTOR" }}
    />
    <resistor name="R" resistance={isOutput ? "330" : "10k"} footprint="0402" />

    {isOutput ? (
      <>
        {/* SoC drives LED side, ATX sees transistor side */}
        <trace from=".R > .pin1" to={`net.${driveNet}`} />
        <trace from=".R > .pin2" to=".U > .ANODE" />
        <trace from=".U > .CATHODE" to="net.GND" />
        <trace from=".U > .COLLECTOR" to={`net.${senseNet}`} />
        <trace from=".U > .EMITTER" to="net.GND" />
      </>
    ) : (
      <>
        {/* ATX drives LED side, SoC reads transistor side */}
        <trace from=".U > .ANODE" to={`net.${driveNet}`} />
        <trace from=".U > .CATHODE" to="net.GND" />
        <trace from=".U > .COLLECTOR" to="net.+3V3" />
        <trace from=".U > .EMITTER" to={`net.${senseNet}`} />
        <trace from=".R > .pin1" to={`net.${senseNet}`} />
        <trace from=".R > .pin2" to="net.GND" />
      </>
    )}
  </group>
)

export const AtxControl = () => (
  <subcircuit name="ATX_CTRL">
    <OptoChannel name="PWR_BTN" driveNet="PWR_BTN_L" senseNet="PWR_BTN" isOutput={true} />
    <OptoChannel name="RST_BTN" driveNet="RST_BTN_L" senseNet="RST_BTN" isOutput={true} />
    <OptoChannel name="HDD_LED" driveNet="HDD_LED_P" senseNet="HDD_LED_SENSE" isOutput={false} />
    <OptoChannel name="PWR_LED" driveNet="PWR_LED_P" senseNet="PWR_LED_SENSE" isOutput={false} />
  </subcircuit>
)
```

- [ ] **Step 2: Add to board and verify**

Update `tscircuit-kvm/index.tsx`.

- [ ] **Step 3: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: ATX control subcircuit (4x optocoupler channels)"
```

---

### Task 7: Connectors Subcircuit

**Files:**
- Create: `tscircuit-kvm/lib/connectors.tsx`

- [ ] **Step 1: Create edge connectors**

Create `tscircuit-kvm/lib/connectors.tsx`:

```tsx
/**
 * Edge connectors — HDMI, USB-C (power), USB-C (target), RJ45, CSI FPC, ATX.
 *
 * Each connector is modeled as a <chip> with labeled pins.
 * Positions hint at board edges but let tscircuit optimize.
 */

export const Connectors = () => (
  <subcircuit name="CONN">
    {/* J6: HDMI Type-A receptacle (19 pins + shield) */}
    <chip
      name="J_HDMI"
      footprint="hdmi_a_horizontal"
      pinLabels={{
        pin1: "HDMID2P", pin2: "GND1", pin3: "HDMID2N",
        pin4: "HDMID1P", pin5: "GND2", pin6: "HDMID1N",
        pin7: "HDMID0P", pin8: "GND3", pin9: "HDMID0N",
        pin10: "HDMICP", pin11: "GND4", pin12: "HDMICN",
        pin13: "CEC", pin14: "NC",
        pin15: "DDC_SCL", pin16: "DDC_SDA",
        pin17: "GND5", pin18: "HDMI_5V", pin19: "HDMI_HPD",
        pin20: "SHIELD",
      }}
      pcbY="-40mm"
    />

    {/* J8: USB-C (power input) */}
    <chip
      name="J_USB_PWR"
      footprint="usb_c"
      pinLabels={{
        A1: "GND1", A4: "VBUS1", A5: "CC1",
        A6: "DP1", A7: "DM1",
        A8: "SBU1", A9: "VBUS2", A12: "GND2",
        B1: "GND3", B4: "VBUS3", B5: "CC2",
        B6: "DN1", B7: "DP2",
        B8: "SBU2", B9: "VBUS4", B12: "GND4",
      }}
      pcbY="-40mm"
    />

    {/* J7: USB-C (target connection) */}
    <chip
      name="J_USB_TGT"
      footprint="usb_c"
      pinLabels={{
        A1: "GND1", A4: "VBUS1",
        A6: "DP", A7: "DM",
        A12: "GND2",
        B1: "GND3", B4: "VBUS2", B12: "GND4",
      }}
      pcbY="-40mm"
    />

    {/* J9: RJ45 with magnetics */}
    <chip
      name="J_ETH"
      footprint="rj45_with_magnetics"
      pinLabels={{
        pin1: "ETH_TXP", pin2: "ETH_TXN",
        pin3: "ETH_RXP", pin4: "NC1",
        pin5: "NC2", pin6: "ETH_RXN",
        pin7: "NC3", pin8: "NC4",
        pin9: "SHIELD",
      }}
      pcbY="-40mm"
    />

    {/* J10: CSI FPC 15-pin (bottom edge) */}
    <chip
      name="J_CSI"
      footprint="fpc_15_p0.5mm"
      pinLabels={{
        pin1: "GND1",
        pin2: "CSI_D0N", pin3: "CSI_D0P",
        pin4: "GND2",
        pin5: "CSI_D1N", pin6: "CSI_D1P",
        pin7: "GND3",
        pin8: "CSI_CKN", pin9: "CSI_CKP",
        pin10: "GND4",
        pin11: "GND5",
        pin12: "GND6",
        pin13: "I2C_SCL", pin14: "I2C_SDA",
        pin15: "+3V3",
      }}
      pcbY="40mm"
    />

    {/* J5: ATX power connector (simplified 10-pin) */}
    <pinheader
      name="J_ATX"
      pinCount={10}
      gender="male"
      pitch="2.54mm"
      doubleRow={true}
      pcbY="40mm"
    />

    {/* === Connector net wiring === */}

    {/* HDMI signals */}
    <trace from=".J_HDMI > .HDMID0P" to="net.HDMID0P" />
    <trace from=".J_HDMI > .HDMID0N" to="net.HDMID0N" />
    <trace from=".J_HDMI > .HDMID1P" to="net.HDMID1P" />
    <trace from=".J_HDMI > .HDMID1N" to="net.HDMID1N" />
    <trace from=".J_HDMI > .HDMID2P" to="net.HDMID2P" />
    <trace from=".J_HDMI > .HDMID2N" to="net.HDMID2N" />
    <trace from=".J_HDMI > .HDMICP" to="net.HDMICP" />
    <trace from=".J_HDMI > .HDMICN" to="net.HDMICN" />
    <trace from=".J_HDMI > .CEC" to="net.CEC" />
    <trace from=".J_HDMI > .DDC_SCL" to="net.DDC_SCL" />
    <trace from=".J_HDMI > .DDC_SDA" to="net.DDC_SDA" />
    <trace from=".J_HDMI > .HDMI_HPD" to="net.HDMI_HPD" />
    <trace from=".J_HDMI > .HDMI_5V" to="net.HDMI_5V" />
    <trace from=".J_HDMI > .GND1" to="net.GND" />
    <trace from=".J_HDMI > .GND2" to="net.GND" />
    <trace from=".J_HDMI > .GND3" to="net.GND" />
    <trace from=".J_HDMI > .GND4" to="net.GND" />
    <trace from=".J_HDMI > .GND5" to="net.GND" />
    <trace from=".J_HDMI > .SHIELD" to="net.GND" />

    {/* USB-C power */}
    <trace from=".J_USB_PWR > .VBUS1" to="net.VBUS" />
    <trace from=".J_USB_PWR > .VBUS2" to="net.VBUS" />
    <trace from=".J_USB_PWR > .VBUS3" to="net.VBUS" />
    <trace from=".J_USB_PWR > .VBUS4" to="net.VBUS" />
    <trace from=".J_USB_PWR > .CC1" to="net.USB_CC1" />
    <trace from=".J_USB_PWR > .CC2" to="net.USB_CC2" />
    <trace from=".J_USB_PWR > .DP1" to="net.USB_DN1_DP" />
    <trace from=".J_USB_PWR > .DM1" to="net.USB_DN1_DM" />
    <trace from=".J_USB_PWR > .GND1" to="net.GND" />
    <trace from=".J_USB_PWR > .GND2" to="net.GND" />
    <trace from=".J_USB_PWR > .GND3" to="net.GND" />
    <trace from=".J_USB_PWR > .GND4" to="net.GND" />

    {/* USB-C target */}
    <trace from=".J_USB_TGT > .VBUS1" to="net.USB_TARGET_VBUS" />
    <trace from=".J_USB_TGT > .VBUS2" to="net.USB_TARGET_VBUS" />
    <trace from=".J_USB_TGT > .DP" to="net.USB_DN1_DP" />
    <trace from=".J_USB_TGT > .DM" to="net.USB_DN1_DM" />
    <trace from=".J_USB_TGT > .GND1" to="net.GND" />
    <trace from=".J_USB_TGT > .GND2" to="net.GND" />
    <trace from=".J_USB_TGT > .GND3" to="net.GND" />
    <trace from=".J_USB_TGT > .GND4" to="net.GND" />

    {/* Ethernet */}
    <trace from=".J_ETH > .ETH_TXP" to="net.ETH_TXP" />
    <trace from=".J_ETH > .ETH_TXN" to="net.ETH_TXN" />
    <trace from=".J_ETH > .ETH_RXP" to="net.ETH_RXP" />
    <trace from=".J_ETH > .ETH_RXN" to="net.ETH_RXN" />
    <trace from=".J_ETH > .SHIELD" to="net.GND" />

    {/* CSI FPC */}
    <trace from=".J_CSI > .CSI_D0P" to="net.CSI_D0P" />
    <trace from=".J_CSI > .CSI_D0N" to="net.CSI_D0N" />
    <trace from=".J_CSI > .CSI_D1P" to="net.CSI_D1P" />
    <trace from=".J_CSI > .CSI_D1N" to="net.CSI_D1N" />
    <trace from=".J_CSI > .CSI_CKP" to="net.CSI_CKP" />
    <trace from=".J_CSI > .CSI_CKN" to="net.CSI_CKN" />
    <trace from=".J_CSI > .I2C_SCL" to="net.I2C_SCL" />
    <trace from=".J_CSI > .I2C_SDA" to="net.I2C_SDA" />
    <trace from=".J_CSI > .+3V3" to="net.+3V3" />
    <trace from=".J_CSI > .GND1" to="net.GND" />
    <trace from=".J_CSI > .GND2" to="net.GND" />
    <trace from=".J_CSI > .GND3" to="net.GND" />
    <trace from=".J_CSI > .GND4" to="net.GND" />
    <trace from=".J_CSI > .GND5" to="net.GND" />
    <trace from=".J_CSI > .GND6" to="net.GND" />

    {/* ATX header — simplified pin mapping */}
    <trace from=".J_ATX > .pin1" to="net.PWR_BTN" />
    <trace from=".J_ATX > .pin2" to="net.GND" />
    <trace from=".J_ATX > .pin3" to="net.RST_BTN" />
    <trace from=".J_ATX > .pin4" to="net.GND" />
    <trace from=".J_ATX > .pin5" to="net.HDD_LED_P" />
    <trace from=".J_ATX > .pin6" to="net.HDD_LED_N" />
    <trace from=".J_ATX > .pin7" to="net.PWR_LED_P" />
    <trace from=".J_ATX > .pin8" to="net.PWR_LED_N" />
    <trace from=".J_ATX > .pin9" to="net.+5V" />
    <trace from=".J_ATX > .pin10" to="net.GND" />
  </subcircuit>
)
```

- [ ] **Step 2: Add to board and verify**

Update `tscircuit-kvm/index.tsx`.

- [ ] **Step 3: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: connectors subcircuit (HDMI, USB-C x2, RJ45, CSI, ATX)"
```

---

### Task 8: Top-Level Board Assembly

**Files:**
- Modify: `tscircuit-kvm/index.tsx`

- [ ] **Step 1: Compose all subcircuits into the board**

Rewrite `tscircuit-kvm/index.tsx`:

```tsx
import { PowerSupply } from "./lib/power-supply"
import { HdmiCapture } from "./lib/hdmi-capture"
import { UsbHub } from "./lib/usb-hub"
import { MilkVDuoS } from "./lib/milkv-duos"
import { Esp32S3 } from "./lib/esp32-s3"
import { AtxControl } from "./lib/atx-control"
import { Connectors } from "./lib/connectors"

export default () => (
  <board
    width="120mm"
    height="92mm"
    layers={4}
    autorouter="auto-cloud"
    defaultTraceWidth="0.2mm"
  >
    {/* Power nets */}
    <net name="GND" isGround={true} />
    <net name="VBUS" />
    <net name="+3V3" />
    <net name="+2V5" />
    <net name="+1V8" />
    <net name="+1V2" />
    <net name="+5V" />

    {/* All subcircuits — tscircuit decides placement */}
    <PowerSupply />
    <HdmiCapture />
    <UsbHub />
    <MilkVDuoS />
    <Esp32S3 />
    <AtxControl />
    <Connectors />
  </board>
)
```

- [ ] **Step 2: Run dev server and inspect full board**

```bash
cd tscircuit-kvm && npx tsci dev
```

Open http://localhost:3020. Check:
- All components visible in PCB view
- Schematic shows correct inter-subcircuit connectivity
- No orphaned nets (every signal has at least 2 connections)
- Use the Solvers tab to watch the packer work

- [ ] **Step 3: Commit**

```bash
git add tscircuit-kvm/
git commit -m "feat: full board assembly — all 7 subcircuits composed"
```

---

### Task 9: Build, Export, and Compare

**Files:**
- Modify: `mise.toml` (add tscircuit tasks)

- [ ] **Step 1: Add mise tasks**

Add to `mise.toml`:

```toml
[tasks."tscircuit:dev"]
description = "Start tscircuit dev server with live preview"
run = "cd tscircuit-kvm && npx tsci dev"

[tasks."tscircuit:build"]
description = "Build tscircuit project (Circuit JSON)"
run = "cd tscircuit-kvm && npx tsci build"

[tasks."tscircuit:export"]
description = "Export tscircuit project to KiCad format"
run = "cd tscircuit-kvm && npx tsci build --kicad-project"

[tasks."tscircuit:drc"]
description = "Run DRC on tscircuit-exported KiCad PCB"
run = "kicad-cli pcb drc tscircuit-kvm/dist/kehvm-carrier/kehvm-carrier.kicad_pcb --format json --output /tmp/tscircuit-drc.json && cat /tmp/tscircuit-drc.json | python3 -c 'import json,sys; d=json.load(sys.stdin); print(f\"Violations: {len(d.get(\"violations\",[]))}\"  )'"
```

- [ ] **Step 2: Run export and DRC**

```bash
mise run tscircuit:export 2>&1 | tee /tmp/tscircuit-export.log
mise run tscircuit:drc 2>&1 | tee /tmp/tscircuit-drc.log
```

- [ ] **Step 3: Compare results**

Open both boards in KiCad side-by-side:
- `hardware/kvm-carrier.kicad_pcb` (our pipeline)
- `tscircuit-kvm/dist/kehvm-carrier/kehvm-carrier.kicad_pcb` (tscircuit)

Compare:
- Board dimensions
- Component arrangement
- Route completion
- DRC violations

- [ ] **Step 4: Commit**

```bash
git add mise.toml tscircuit-kvm/
git commit -m "feat: tscircuit build pipeline + KiCad export + DRC"
```

---

### Task 10: Iterate on Placement and Routing Issues

**Files:**
- Modify: various `tscircuit-kvm/lib/*.tsx` files

This task is intentionally open-ended. After Task 9, review the tscircuit output and fix issues:

- [ ] **Step 1: Review tscircuit's placement decisions**

With dev server running, identify:
- Components placed off-board or overlapping
- Connectors not on edges
- Decoupling caps far from their ICs
- Module headers not paired correctly

- [ ] **Step 2: Add position hints where needed**

For any placement issues, add `pcbX`/`pcbY` hints to the affected components. Example fixes:
- Module headers: add explicit opposing-edge positioning
- Edge connectors: add board-edge constraints
- IC groups: verify `<group>` is keeping caps near ICs

- [ ] **Step 3: Try different autorouter settings**

If `auto-local` doesn't complete many routes, try:
```tsx
<board autorouter="auto-cloud" ... >
```

Or try `routingDisabled={true}` to iterate on placement only first.

- [ ] **Step 4: Commit final state**

```bash
git add tscircuit-kvm/
git commit -m "tune: placement hints and autorouter config after review"
```

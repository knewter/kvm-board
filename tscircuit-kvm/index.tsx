import { PowerSupply } from "./lib/power-supply"
import { HdmiCapture } from "./lib/hdmi-capture"
import { UsbHub } from "./lib/usb-hub"
import { MilkVDuoS } from "./lib/milkv-duos"
import { Esp32S3 } from "./lib/esp32-s3"
import { AtxControl } from "./lib/atx-control"
import { Connectors } from "./lib/connectors"

/**
 * kehVM Carrier Board — 120mm x 92mm, 4-layer.
 *
 * Layout zones:
 *   Left edge:   ESP32-S3 module socket (DIP-44, 25.4mm wide)
 *   Right edge:  Milk-V Duo S module socket (DIP-40, 15.24mm wide)
 *   Top edge:    HDMI, USB-C x2, RJ45 connectors
 *   Bottom edge: CSI FPC, ATX header
 *   Center:      ICs and passives (HDMI capture, USB hub, power, ATX control)
 *
 * Interior available: roughly X[-20..+35], Y[-25..+25]
 */
export default () => (
  <board width="120mm" height="92mm" layers={4} autorouter="sequential-trace">
    {/* Edge-pinned: module sockets */}
    <Esp32S3 />
    <MilkVDuoS />

    {/* Edge-pinned: connectors */}
    <Connectors />

    {/* Interior subcircuits — positioned to avoid edge components */}
    <group name="INTERIOR" pcbX="5mm" pcbY="0mm">
      {/* HDMI capture (BGA + passives) — center, closer to HDMI connector (top) */}
      <HdmiCapture />

      {/* USB hub — between Duo S (right) and center, near USB connectors */}
      <UsbHub />

      {/* Power supply — left-center, under ESP32 module area */}
      <PowerSupply />

      {/* ATX control — bottom-center, near ATX connector */}
      <AtxControl />
    </group>
  </board>
)

// Polyfill: Map.entries().map() doesn't exist in modern Node.js
const _origEntries = Map.prototype.entries
Map.prototype.entries = function() {
  const iter = _origEntries.call(this)
  const arr = Array.from(iter) as any
  return arr
}

import { PowerSupply } from "./lib/power-supply"
import { HdmiCapture } from "./lib/hdmi-capture"
import { UsbHub } from "./lib/usb-hub"
import { MilkVDuoS } from "./lib/milkv-duos"
import { Esp32S3 } from "./lib/esp32-s3"
import { AtxControl } from "./lib/atx-control"
import { Connectors } from "./lib/connectors"

/**
 * kehVM Carrier Board — 150mm x 120mm, 4-layer.
 *
 * Edge components have pcbX/pcbY set directly on their chips/pinheaders.
 * Interior components auto-packed by tscircuit.
 */
export default () => (
  <board width="150mm" height="120mm" layers={4} autorouter="auto-local">
    {/* === Left edge: ESP32 module socket === */}
    <Esp32S3 />

    {/* === Right edge: Milk-V Duo S module socket === */}
    <MilkVDuoS />

    {/* === Top + Bottom edges: connectors === */}
    <Connectors />

    {/* === Interior: auto-packed === */}
    <HdmiCapture />
    <UsbHub />
    <PowerSupply />
    <AtxControl />
  </board>
)

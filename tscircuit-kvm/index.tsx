// Polyfill: Map.entries().map() doesn't exist in modern Node.js
// The capacity-autorouter uses this pattern and crashes without it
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
 * kehVM Carrier Board — 120mm x 92mm, 4-layer.
 *
 * Layout: edge components manually positioned, interior auto-packed.
 * Autorouter: auto-cloud for complex boards (sequential-trace fails >50 traces).
 */
export default () => (
  <board
    width="120mm"
    height="92mm"
    layers={4}
    autorouter="auto-local"
    defaultTraceWidth="0.2mm"
    minTraceWidth="0.15mm"
  >
    {/* Edge-pinned: module sockets (manually positioned on left/right edges) */}
    <Esp32S3 />
    <MilkVDuoS />

    {/* Edge-pinned: connectors (manually positioned on top/bottom edges) */}
    <Connectors />

    {/* Interior: auto-packed functional blocks */}
    {/* The packer minimizes trace length between connected components */}
    <HdmiCapture />
    <UsbHub />
    <PowerSupply />
    <AtxControl />
  </board>
)

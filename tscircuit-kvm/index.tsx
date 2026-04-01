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
 * kehVM Carrier Board — 4-layer.
 *
 * Let tscircuit's packer decide board size and component positions.
 * Only module sockets have position constraints (they must be on opposite edges).
 */
export default () => (
  <board width="150mm" height="120mm" layers={4} autorouter="auto-local">
    <Esp32S3 />
    <MilkVDuoS />
    <Connectors />
    <HdmiCapture />
    <UsbHub />
    <PowerSupply />
    <AtxControl />
  </board>
)

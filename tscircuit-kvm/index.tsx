import { PowerSupply } from "./lib/power-supply"
import { HdmiCapture } from "./lib/hdmi-capture"

export default () => (
  <board width="120mm" height="92mm" layers={4}>
    <PowerSupply />
    <HdmiCapture />
  </board>
)

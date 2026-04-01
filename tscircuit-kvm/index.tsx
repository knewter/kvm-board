import { PowerSupply } from "./lib/power-supply"
import { HdmiCapture } from "./lib/hdmi-capture"
import { UsbHub } from "./lib/usb-hub"
import { MilkVDuoS } from "./lib/milkv-duos"
import { Esp32S3 } from "./lib/esp32-s3"
import { AtxControl } from "./lib/atx-control"
import { Connectors } from "./lib/connectors"

export default () => (
  <board width="120mm" height="92mm" layers={4} autorouter="sequential-trace">
    <PowerSupply />
    <HdmiCapture />
    <UsbHub />
    <MilkVDuoS />
    <Esp32S3 />
    <AtxControl />
    <Connectors />
  </board>
)

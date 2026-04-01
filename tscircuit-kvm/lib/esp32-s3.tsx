/**
 * ESP32-S3 — DIP-44, left edge.
 * No subcircuit wrapper — flat at board level so pcbX/pcbY is respected.
 */

export const Esp32S3 = () => (
  <>
    <pinheader
      name="J_ESP"
      pinCount={44}
      gender="female"
      pitch="2.54mm"
      footprint="dip44_p2.54mm_w25.4mm"
      pcbX={-62}
      pcbY={0}
    />

    <trace from=".J_ESP > .pin1" to="net.V3_3" />
    <trace from=".J_ESP > .pin2" to="net.GND" />
    <trace from=".J_ESP > .pin21" to="net.GND" />
    <trace from=".J_ESP > .pin22" to="net.V3_3" />
    <trace from=".J_ESP > .pin25" to="net.USB_DN2_DP" />
    <trace from=".J_ESP > .pin26" to="net.USB_DN2_DM" />
    <trace from=".J_ESP > .pin37" to="net.ESP32_TO_DUOS" />
    <trace from=".J_ESP > .pin38" to="net.DUOS_TO_ESP32" />
    <trace from=".J_ESP > .pin39" to="net.I2C_SDA" />
    <trace from=".J_ESP > .pin40" to="net.I2C_SCL" />
  </>
)

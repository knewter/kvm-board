/**
 * ESP32-S3 module socket — DIP-44 (2x22 pins, 25.4mm row spacing).
 * Left board edge. Board is 150x120mm, left edge at X=-75mm.
 * DIP-44 is 25.4mm wide, so center at X = -75 + 25.4/2 = -62.3mm.
 */

export const Esp32S3 = () => (
  <subcircuit name="ESP32">
    <pinheader
      name="J_ESP"
      pinCount={44}
      gender="female"
      pitch="2.54mm"
      footprint="dip44_p2.54mm_w25.4mm"
      pcbX={-62}
      pcbY={0}
    />

    {/* Left column (pins 1-22) = outer header at board edge */}
    <trace from=".J_ESP > .pin1" to="net.V3_3" />
    <trace from=".J_ESP > .pin2" to="net.GND" />
    <trace from=".J_ESP > .pin21" to="net.GND" />
    <trace from=".J_ESP > .pin22" to="net.V3_3" />

    {/* Right column (pins 23-44) = inner header toward center */}
    <trace from=".J_ESP > .pin25" to="net.USB_DN2_DP" />
    <trace from=".J_ESP > .pin26" to="net.USB_DN2_DM" />
    <trace from=".J_ESP > .pin37" to="net.ESP32_TO_DUOS" />
    <trace from=".J_ESP > .pin38" to="net.DUOS_TO_ESP32" />
    <trace from=".J_ESP > .pin39" to="net.I2C_SDA" />
    <trace from=".J_ESP > .pin40" to="net.I2C_SCL" />
  </subcircuit>
)

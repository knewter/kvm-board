/**
 * ESP32-S3-DevKitC-1 module socket — single DIP-44 (2x22 pins).
 * Board: 70mm x 28mm. Row spacing: 25.4mm (1.0").
 * Left board edge. Outer row flush to edge, module plugs in from the left.
 *
 * DIP pin numbering: pins 1-22 down the left side, pins 23-44 up the right side.
 * "Outer" (board edge) = pins 1-22 (left column, facing left edge).
 * "Inner" (toward center) = pins 23-44 (right column).
 */

export const Esp32S3 = () => (
  <subcircuit name="ESP32" pcbX="-46mm" pcbY="0mm">
    <pinheader
      name="J_ESP"
      pinCount={44}
      gender="female"
      pitch="2.54mm"
      footprint="dip44_p2.54mm_w25.4mm"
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

/**
 * ESP32-S3 module socket — 2x 2x20 (40-pin) female headers.
 * Left board edge. Outer header flush to edge, inner 25mm inward.
 * Headers run vertically (rotated 90°) so the module plugs in from the left.
 */

export const Esp32S3 = () => (
  <subcircuit name="ESP32" pcbX="-47.5mm" pcbY="0mm">
    {/* Outer header (board edge side) — left edge */}
    <pinheader
      name="J_ESP_OUTER"
      pinCount={40}
      gender="female"
      pitch="2.54mm"
      doubleRow={true}
      footprint="pinrow40_p2.54mm"
      pcbX="-12.5mm"
      pcbY="0mm"
      pcbRotation={90}
    />
    {/* Inner header — 25mm to the right of outer */}
    <pinheader
      name="J_ESP_INNER"
      pinCount={40}
      gender="female"
      pitch="2.54mm"
      doubleRow={true}
      footprint="pinrow40_p2.54mm"
      pcbX="12.5mm"
      pcbY="0mm"
      pcbRotation={90}
    />

    {/* Power */}
    <trace from=".J_ESP_OUTER > .pin1" to="net.V3_3" />
    <trace from=".J_ESP_OUTER > .pin2" to="net.GND" />
    <trace from=".J_ESP_OUTER > .pin39" to="net.V3_3" />
    <trace from=".J_ESP_OUTER > .pin40" to="net.GND" />

    {/* USB from hub downstream 2 */}
    <trace from=".J_ESP_INNER > .pin19" to="net.USB_DN2_DP" />
    <trace from=".J_ESP_INNER > .pin20" to="net.USB_DN2_DM" />

    {/* UART crosslink */}
    <trace from=".J_ESP_INNER > .pin3" to="net.ESP32_TO_DUOS" />
    <trace from=".J_ESP_INNER > .pin4" to="net.DUOS_TO_ESP32" />

    {/* I2C */}
    <trace from=".J_ESP_INNER > .pin5" to="net.I2C_SDA" />
    <trace from=".J_ESP_INNER > .pin6" to="net.I2C_SCL" />
  </subcircuit>
)

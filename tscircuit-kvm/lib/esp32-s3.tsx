/**
 * ESP32-S3-DevKitC-1 module socket — 2x DIP-40 female headers.
 * Board: 70mm x 28mm. Header spacing: 25.4mm (1.0").
 * Left board edge. Headers run vertically so module plugs in from the left.
 *
 * DIP-40 footprint = 2 rows of 20 pins. The DIP footprint handles dual-row.
 * Do NOT use doubleRow with DIP footprints (it would double again).
 */

export const Esp32S3 = () => (
  <subcircuit name="ESP32" pcbX="-47mm" pcbY="0mm">
    <pinheader
      name="J_ESP_OUTER"
      pinCount={44}
      gender="female"
      pitch="2.54mm"
      footprint="dip44_p2.54mm_w25.4mm"
      pcbX="-12.7mm"
      pcbY="0mm"
      pcbRotation={90}
    />
    <pinheader
      name="J_ESP_INNER"
      pinCount={44}
      gender="female"
      pitch="2.54mm"
      footprint="dip44_p2.54mm_w25.4mm"
      pcbX="12.7mm"
      pcbY="0mm"
      pcbRotation={90}
    />

    {/* Power — outer header */}
    <trace from=".J_ESP_OUTER > .pin1" to="net.V3_3" />
    <trace from=".J_ESP_OUTER > .pin2" to="net.GND" />
    <trace from=".J_ESP_OUTER > .pin43" to="net.V3_3" />
    <trace from=".J_ESP_OUTER > .pin44" to="net.GND" />

    {/* USB from hub downstream port — inner header */}
    <trace from=".J_ESP_INNER > .pin25" to="net.USB_DN2_DP" />
    <trace from=".J_ESP_INNER > .pin26" to="net.USB_DN2_DM" />

    {/* UART crosslink — inner header */}
    <trace from=".J_ESP_INNER > .pin37" to="net.ESP32_TO_DUOS" />
    <trace from=".J_ESP_INNER > .pin38" to="net.DUOS_TO_ESP32" />

    {/* I2C — inner header */}
    <trace from=".J_ESP_INNER > .pin15" to="net.I2C_SDA" />
    <trace from=".J_ESP_INNER > .pin16" to="net.I2C_SCL" />
  </subcircuit>
)

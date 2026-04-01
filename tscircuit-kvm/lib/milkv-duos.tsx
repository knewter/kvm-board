/**
 * Milk-V Duo S module socket — 2x 2x20 (40-pin DIP) female headers.
 * Board: 21mm x 51mm. Header spacing: 15.24mm (0.6", standard DIP-40).
 * Right board edge. Headers run vertically so module plugs in from the right.
 */

export const MilkVDuoS = () => (
  <subcircuit name="DUOS" pcbX="52mm" pcbY="0mm">
    {/* Outer header (board edge side) — right edge */}
    <pinheader
      name="J_DUOS_OUTER"
      pinCount={40}
      gender="female"
      pitch="2.54mm"
      doubleRow={true}
      footprint="dip40_p2.54mm_w15.24mm"
      pcbX="7.62mm"
      pcbY="0mm"
      pcbRotation={90}
    />
    {/* Inner header — 15.24mm to the left of outer (DIP-40 standard) */}
    <pinheader
      name="J_DUOS_INNER"
      pinCount={40}
      gender="female"
      pitch="2.54mm"
      doubleRow={true}
      footprint="dip40_p2.54mm_w15.24mm"
      pcbX="-7.62mm"
      pcbY="0mm"
      pcbRotation={90}
    />

    {/* Outer header net connections (active pins only — rest are GPIO) */}
    <trace from=".J_DUOS_OUTER > .pin1" to="net.V3_3" />
    <trace from=".J_DUOS_OUTER > .pin2" to="net.V5" />
    <trace from=".J_DUOS_OUTER > .pin3" to="net.I2C_SDA" />
    <trace from=".J_DUOS_OUTER > .pin5" to="net.I2C_SCL" />
    <trace from=".J_DUOS_OUTER > .pin6" to="net.GND" />
    <trace from=".J_DUOS_OUTER > .pin8" to="net.DUOS_TO_ESP32" />
    <trace from=".J_DUOS_OUTER > .pin10" to="net.ESP32_TO_DUOS" />
    <trace from=".J_DUOS_OUTER > .pin14" to="net.GND" />
    <trace from=".J_DUOS_OUTER > .pin20" to="net.GND" />
    <trace from=".J_DUOS_OUTER > .pin39" to="net.GND" />
    <trace from=".J_DUOS_OUTER > .pin40" to="net.GND" />

    {/* Inner header: USB upstream, CSI lanes, Ethernet, ATX control */}
    <trace from=".J_DUOS_INNER > .pin1" to="net.USB_UP_DP" />
    <trace from=".J_DUOS_INNER > .pin2" to="net.USB_UP_DM" />
    <trace from=".J_DUOS_INNER > .pin3" to="net.CSI_D0P" />
    <trace from=".J_DUOS_INNER > .pin4" to="net.CSI_D0N" />
    <trace from=".J_DUOS_INNER > .pin5" to="net.CSI_D1P" />
    <trace from=".J_DUOS_INNER > .pin6" to="net.CSI_D1N" />
    <trace from=".J_DUOS_INNER > .pin7" to="net.CSI_CKP" />
    <trace from=".J_DUOS_INNER > .pin8" to="net.CSI_CKN" />
    <trace from=".J_DUOS_INNER > .pin11" to="net.ETH_TXP" />
    <trace from=".J_DUOS_INNER > .pin12" to="net.ETH_TXN" />
    <trace from=".J_DUOS_INNER > .pin13" to="net.ETH_RXP" />
    <trace from=".J_DUOS_INNER > .pin14" to="net.ETH_RXN" />
    <trace from=".J_DUOS_INNER > .pin19" to="net.PWR_BTN_L" />
    <trace from=".J_DUOS_INNER > .pin20" to="net.RST_BTN_L" />
    <trace from=".J_DUOS_INNER > .pin21" to="net.HDD_LED_SENSE" />
    <trace from=".J_DUOS_INNER > .pin22" to="net.PWR_LED_SENSE" />
    <trace from=".J_DUOS_INNER > .pin39" to="net.GND" />
    <trace from=".J_DUOS_INNER > .pin40" to="net.GND" />
  </subcircuit>
)

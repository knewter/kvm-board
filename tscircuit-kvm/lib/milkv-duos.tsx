/**
 * Milk-V Duo S module socket — DIP-40 (2x20 pins, 15.24mm row spacing).
 * Right board edge. Board is 150x120mm, right edge at X=+75mm.
 * DIP-40 is 15.24mm wide, so center at X = 75 - 15.24/2 = 67.38mm.
 */

export const MilkVDuoS = () => (
  <subcircuit name="DUOS">
    <pinheader
      name="J_DUOS"
      pinCount={40}
      gender="female"
      pitch="2.54mm"
      footprint="dip40_p2.54mm_w15.24mm"
      pcbX={67}
      pcbY={0}
    />

    {/* Inner column (pins 1-20) */}
    <trace from=".J_DUOS > .pin1" to="net.USB_UP_DP" />
    <trace from=".J_DUOS > .pin2" to="net.USB_UP_DM" />
    <trace from=".J_DUOS > .pin3" to="net.CSI_D0P" />
    <trace from=".J_DUOS > .pin4" to="net.CSI_D0N" />
    <trace from=".J_DUOS > .pin5" to="net.CSI_D1P" />
    <trace from=".J_DUOS > .pin6" to="net.CSI_D1N" />
    <trace from=".J_DUOS > .pin7" to="net.CSI_CKP" />
    <trace from=".J_DUOS > .pin8" to="net.CSI_CKN" />
    <trace from=".J_DUOS > .pin11" to="net.ETH_TXP" />
    <trace from=".J_DUOS > .pin12" to="net.ETH_TXN" />
    <trace from=".J_DUOS > .pin13" to="net.ETH_RXP" />
    <trace from=".J_DUOS > .pin14" to="net.ETH_RXN" />
    <trace from=".J_DUOS > .pin19" to="net.PWR_BTN_L" />
    <trace from=".J_DUOS > .pin20" to="net.RST_BTN_L" />

    {/* Outer column (pins 21-40) */}
    <trace from=".J_DUOS > .pin21" to="net.GND" />
    <trace from=".J_DUOS > .pin22" to="net.GND" />
    <trace from=".J_DUOS > .pin23" to="net.HDD_LED_SENSE" />
    <trace from=".J_DUOS > .pin24" to="net.PWR_LED_SENSE" />
    <trace from=".J_DUOS > .pin30" to="net.GND" />
    <trace from=".J_DUOS > .pin33" to="net.ESP32_TO_DUOS" />
    <trace from=".J_DUOS > .pin35" to="net.DUOS_TO_ESP32" />
    <trace from=".J_DUOS > .pin36" to="net.I2C_SCL" />
    <trace from=".J_DUOS > .pin38" to="net.I2C_SDA" />
    <trace from=".J_DUOS > .pin39" to="net.V5" />
    <trace from=".J_DUOS > .pin40" to="net.V3_3" />
  </subcircuit>
)

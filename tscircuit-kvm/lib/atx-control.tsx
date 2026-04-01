export const AtxControl = () => (
  <subcircuit name="ATX_CTRL" pcbX="10mm" pcbY="20mm">
    {/* PWR button channel — SoC drives optocoupler to ATX */}
    <group name="PWR_CH">
      <chip name="U_ATX_PWR" footprint="soic4"
        pinLabels={{ pin1: "ANODE", pin2: "CATHODE", pin3: "EMITTER", pin4: "COLLECTOR" }} />
      <resistor name="R_ATX_PWR" resistance="330" footprint="0402" />
      <trace from=".R_ATX_PWR > .pin1" to="net.PWR_BTN_L" />
      <trace from=".R_ATX_PWR > .pin2" to=".U_ATX_PWR > .ANODE" />
      <trace from=".U_ATX_PWR > .CATHODE" to="net.GND" />
      <trace from=".U_ATX_PWR > .COLLECTOR" to="net.PWR_BTN" />
      <trace from=".U_ATX_PWR > .EMITTER" to="net.GND" />
    </group>

    {/* RST button channel */}
    <group name="RST_CH">
      <chip name="U_ATX_RST" footprint="soic4"
        pinLabels={{ pin1: "ANODE", pin2: "CATHODE", pin3: "EMITTER", pin4: "COLLECTOR" }} />
      <resistor name="R_ATX_RST" resistance="330" footprint="0402" />
      <trace from=".R_ATX_RST > .pin1" to="net.RST_BTN_L" />
      <trace from=".R_ATX_RST > .pin2" to=".U_ATX_RST > .ANODE" />
      <trace from=".U_ATX_RST > .CATHODE" to="net.GND" />
      <trace from=".U_ATX_RST > .COLLECTOR" to="net.RST_BTN" />
      <trace from=".U_ATX_RST > .EMITTER" to="net.GND" />
    </group>

    {/* HDD LED sense — ATX drives, SoC reads */}
    <group name="HDD_CH">
      <chip name="U_ATX_HDD" footprint="soic4"
        pinLabels={{ pin1: "ANODE", pin2: "CATHODE", pin3: "EMITTER", pin4: "COLLECTOR" }} />
      <resistor name="R_ATX_HDD" resistance="10k" footprint="0402" />
      <trace from=".U_ATX_HDD > .ANODE" to="net.HDD_LED_P" />
      <trace from=".U_ATX_HDD > .CATHODE" to="net.GND" />
      <trace from=".U_ATX_HDD > .COLLECTOR" to="net.V3_3" />
      <trace from=".U_ATX_HDD > .EMITTER" to="net.HDD_LED_SENSE" />
      <trace from=".R_ATX_HDD > .pin1" to="net.HDD_LED_SENSE" />
      <trace from=".R_ATX_HDD > .pin2" to="net.GND" />
    </group>

    {/* PWR LED sense */}
    <group name="PWRLED_CH">
      <chip name="U_ATX_PWRLED" footprint="soic4"
        pinLabels={{ pin1: "ANODE", pin2: "CATHODE", pin3: "EMITTER", pin4: "COLLECTOR" }} />
      <resistor name="R_ATX_PWRLED" resistance="10k" footprint="0402" />
      <trace from=".U_ATX_PWRLED > .ANODE" to="net.PWR_LED_P" />
      <trace from=".U_ATX_PWRLED > .CATHODE" to="net.GND" />
      <trace from=".U_ATX_PWRLED > .COLLECTOR" to="net.V3_3" />
      <trace from=".U_ATX_PWRLED > .EMITTER" to="net.PWR_LED_SENSE" />
      <trace from=".R_ATX_PWRLED > .pin1" to="net.PWR_LED_SENSE" />
      <trace from=".R_ATX_PWRLED > .pin2" to="net.GND" />
    </group>
  </subcircuit>
)

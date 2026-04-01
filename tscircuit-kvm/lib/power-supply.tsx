interface RegulatorProps {
  name: string
  value: string
  inputNet: string
  outputNet: string
}

const Regulator = ({ name, value, inputNet, outputNet }: RegulatorProps) => {
  const u = `${name}_U`
  const cin = `${name}_CIN`
  const cout = `${name}_COUT`
  const cby = `${name}_CBY`
  return (
    <group name={name}>
      <chip
        name={u}
        footprint="sot223"
        pinLabels={{ pin1: "GND", pin2: "VOUT", pin3: "VIN" }}
      />
      <capacitor name={cin} capacitance="10uF" footprint="0805" />
      <capacitor name={cout} capacitance="10uF" footprint="0805" />
      <capacitor name={cby} capacitance="100nF" footprint="0402" />
      <trace from={`.${cin} > .pin1`} to={`.${u} > .VIN`} />
      <trace from={`.${cin} > .pin1`} to={`net.${inputNet}`} />
      <trace from={`.${cin} > .pin2`} to="net.GND" />
      <trace from={`.${cout} > .pin1`} to={`.${u} > .VOUT`} />
      <trace from={`.${cout} > .pin1`} to={`net.${outputNet}`} />
      <trace from={`.${cout} > .pin2`} to="net.GND" />
      <trace from={`.${cby} > .pin1`} to={`net.${outputNet}`} />
      <trace from={`.${cby} > .pin2`} to="net.GND" />
      <trace from={`.${u} > .GND`} to="net.GND" />
    </group>
  )
}

export const PowerSupply = () => (
  <subcircuit name="PWR" pcbX="-15mm" pcbY="10mm">
    <resistor name="R_CC1" resistance="5.1k" footprint="0402" />
    <resistor name="R_CC2" resistance="5.1k" footprint="0402" />
    <trace from=".R_CC1 > .pin1" to="net.USB_CC1" />
    <trace from=".R_CC1 > .pin2" to="net.GND" />
    <trace from=".R_CC2 > .pin1" to="net.USB_CC2" />
    <trace from=".R_CC2 > .pin2" to="net.GND" />

    <capacitor name="C_BULK" capacitance="47uF" footprint="1206" />
    <trace from=".C_BULK > .pin1" to="net.VBUS" />
    <trace from=".C_BULK > .pin2" to="net.GND" />

    <resistor name="R_LED" resistance="1k" footprint="0402" />
    <led name="D_PWR" color="green" footprint="0805" />
    <trace from=".R_LED > .pin1" to="net.VBUS" />
    <trace from=".R_LED > .pin2" to=".D_PWR > .anode" />
    <trace from=".D_PWR > .cathode" to="net.GND" />

    <Regulator name="REG_3V3" value="AMS1117-3.3" inputNet="VBUS" outputNet="V3_3" />
    <Regulator name="REG_2V5" value="AMS1117-2.5" inputNet="V3_3" outputNet="V2_5" />
    <Regulator name="REG_1V8" value="AMS1117-1.8" inputNet="V3_3" outputNet="V1_8" />
    <Regulator name="REG_1V2" value="AMS1117-1.2" inputNet="V3_3" outputNet="V1_2" />
  </subcircuit>
)

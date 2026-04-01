/**
 * Edge connectors — positioned on board edges per constraints.toml.
 *
 * Board: 150x120mm. Center = (0,0).
 * Top edge: Y = -58mm (2mm inset). Connectors spread along X, rotated 90° so pins face inward.
 * Bottom edge: Y = +58mm.
 * Left edge: X = -73mm (modules take the edges, connectors near them).
 * Right edge: X = +73mm.
 *
 * From constraints.toml:
 *   Top:    HDMI (J6), USB-C PWR (J8), USB-C TGT (J7), ETH (J9)
 *   Bottom: CSI (J10), ATX (J5)
 */

export const Connectors = () => (
  <subcircuit name="CONN">
    {/* === Top edge: Y = -58mm, spread along X === */}

    <chip name="J_HDMI" footprint="dip20_p2.54mm"
      pcbX={-40} pcbY={-58} pcbRotation={90}
      pinLabels={{
        pin1: "HDMID2P", pin2: "GND1", pin3: "HDMID2N",
        pin4: "HDMID1P", pin5: "GND2", pin6: "HDMID1N",
        pin7: "HDMID0P", pin8: "GND3", pin9: "HDMID0N",
        pin10: "HDMICP", pin11: "GND4", pin12: "HDMICN",
        pin13: "CEC", pin14: "NC",
        pin15: "DDC_SCL", pin16: "DDC_SDA",
        pin17: "GND5", pin18: "HDMI_5V", pin19: "HDMI_HPD",
        pin20: "SHIELD",
      }} />

    <chip name="J_USB_PWR" footprint="dip16_p2.54mm"
      pcbX={-10} pcbY={-58} pcbRotation={90}
      pinLabels={{
        pin1: "GND1", pin2: "VBUS1", pin3: "CC1",
        pin4: "DP1", pin5: "DM1",
        pin6: "GND2", pin7: "VBUS2", pin8: "CC2",
        pin9: "DN1", pin10: "DP2",
        pin11: "GND3", pin12: "VBUS3",
        pin13: "GND4", pin14: "VBUS4",
        pin15: "GND5", pin16: "GND6",
      }} />

    <chip name="J_USB_TGT" footprint="dip8_p2.54mm"
      pcbX={15} pcbY={-58} pcbRotation={90}
      pinLabels={{
        pin1: "GND1", pin2: "VBUS1",
        pin3: "DP", pin4: "DM",
        pin5: "GND2", pin6: "VBUS2",
        pin7: "GND3", pin8: "GND4",
      }} />

    <chip name="J_ETH" footprint="dip8_p2.54mm"
      pcbX={35} pcbY={-58} pcbRotation={90}
      pinLabels={{
        pin1: "ETH_TXP", pin2: "ETH_TXN",
        pin3: "ETH_RXP", pin4: "NC1",
        pin5: "NC2", pin6: "ETH_RXN",
        pin7: "NC3", pin8: "NC4",
      }} />

    {/* === Bottom edge: Y = +58mm === */}

    <chip name="J_CSI" footprint="pinrow15_p0.5mm"
      pcbX={-20} pcbY={58}
      pinLabels={{
        pin1: "GND1",
        pin2: "CSI_D0N", pin3: "CSI_D0P",
        pin4: "GND2",
        pin5: "CSI_D1N", pin6: "CSI_D1P",
        pin7: "GND3",
        pin8: "CSI_CKN", pin9: "CSI_CKP",
        pin10: "GND4", pin11: "GND5", pin12: "GND6",
        pin13: "I2C_SCL", pin14: "I2C_SDA", pin15: "V3_3",
      }} />

    <pinheader name="J_ATX" pinCount={10} gender="male" pitch="2.54mm"
      footprint="dip10_p2.54mm" pcbX={20} pcbY={58} />

    {/* === Traces === */}

    {/* HDMI */}
    <trace from=".J_HDMI > .HDMID0P" to="net.HDMID0P" />
    <trace from=".J_HDMI > .HDMID0N" to="net.HDMID0N" />
    <trace from=".J_HDMI > .HDMID1P" to="net.HDMID1P" />
    <trace from=".J_HDMI > .HDMID1N" to="net.HDMID1N" />
    <trace from=".J_HDMI > .HDMID2P" to="net.HDMID2P" />
    <trace from=".J_HDMI > .HDMID2N" to="net.HDMID2N" />
    <trace from=".J_HDMI > .HDMICP" to="net.HDMICP" />
    <trace from=".J_HDMI > .HDMICN" to="net.HDMICN" />
    <trace from=".J_HDMI > .CEC" to="net.CEC" />
    <trace from=".J_HDMI > .DDC_SCL" to="net.DDC_SCL" />
    <trace from=".J_HDMI > .DDC_SDA" to="net.DDC_SDA" />
    <trace from=".J_HDMI > .HDMI_HPD" to="net.HDMI_HPD" />
    <trace from=".J_HDMI > .HDMI_5V" to="net.HDMI_5V" />
    <trace from=".J_HDMI > .GND1" to="net.GND" />
    <trace from=".J_HDMI > .GND2" to="net.GND" />
    <trace from=".J_HDMI > .GND3" to="net.GND" />
    <trace from=".J_HDMI > .GND4" to="net.GND" />
    <trace from=".J_HDMI > .GND5" to="net.GND" />
    <trace from=".J_HDMI > .SHIELD" to="net.GND" />

    {/* USB-C power */}
    <trace from=".J_USB_PWR > .VBUS1" to="net.VBUS" />
    <trace from=".J_USB_PWR > .VBUS2" to="net.VBUS" />
    <trace from=".J_USB_PWR > .VBUS3" to="net.VBUS" />
    <trace from=".J_USB_PWR > .VBUS4" to="net.VBUS" />
    <trace from=".J_USB_PWR > .CC1" to="net.USB_CC1" />
    <trace from=".J_USB_PWR > .CC2" to="net.USB_CC2" />
    <trace from=".J_USB_PWR > .DP1" to="net.USB_DN1_DP" />
    <trace from=".J_USB_PWR > .DM1" to="net.USB_DN1_DM" />
    <trace from=".J_USB_PWR > .GND1" to="net.GND" />
    <trace from=".J_USB_PWR > .GND2" to="net.GND" />
    <trace from=".J_USB_PWR > .GND3" to="net.GND" />
    <trace from=".J_USB_PWR > .GND4" to="net.GND" />
    <trace from=".J_USB_PWR > .GND5" to="net.GND" />
    <trace from=".J_USB_PWR > .GND6" to="net.GND" />

    {/* USB-C target */}
    <trace from=".J_USB_TGT > .VBUS1" to="net.USB_TARGET_VBUS" />
    <trace from=".J_USB_TGT > .VBUS2" to="net.USB_TARGET_VBUS" />
    <trace from=".J_USB_TGT > .DP" to="net.USB_DN1_DP" />
    <trace from=".J_USB_TGT > .DM" to="net.USB_DN1_DM" />
    <trace from=".J_USB_TGT > .GND1" to="net.GND" />
    <trace from=".J_USB_TGT > .GND2" to="net.GND" />
    <trace from=".J_USB_TGT > .GND3" to="net.GND" />
    <trace from=".J_USB_TGT > .GND4" to="net.GND" />

    {/* Ethernet */}
    <trace from=".J_ETH > .ETH_TXP" to="net.ETH_TXP" />
    <trace from=".J_ETH > .ETH_TXN" to="net.ETH_TXN" />
    <trace from=".J_ETH > .ETH_RXP" to="net.ETH_RXP" />
    <trace from=".J_ETH > .ETH_RXN" to="net.ETH_RXN" />

    {/* CSI FPC */}
    <trace from=".J_CSI > .CSI_D0P" to="net.CSI_D0P" />
    <trace from=".J_CSI > .CSI_D0N" to="net.CSI_D0N" />
    <trace from=".J_CSI > .CSI_D1P" to="net.CSI_D1P" />
    <trace from=".J_CSI > .CSI_D1N" to="net.CSI_D1N" />
    <trace from=".J_CSI > .CSI_CKP" to="net.CSI_CKP" />
    <trace from=".J_CSI > .CSI_CKN" to="net.CSI_CKN" />
    <trace from=".J_CSI > .I2C_SCL" to="net.I2C_SCL" />
    <trace from=".J_CSI > .I2C_SDA" to="net.I2C_SDA" />
    <trace from=".J_CSI > .V3_3" to="net.V3_3" />
    <trace from=".J_CSI > .GND1" to="net.GND" />
    <trace from=".J_CSI > .GND2" to="net.GND" />
    <trace from=".J_CSI > .GND3" to="net.GND" />
    <trace from=".J_CSI > .GND4" to="net.GND" />
    <trace from=".J_CSI > .GND5" to="net.GND" />
    <trace from=".J_CSI > .GND6" to="net.GND" />

    {/* ATX header */}
    <trace from=".J_ATX > .pin1" to="net.PWR_BTN" />
    <trace from=".J_ATX > .pin2" to="net.GND" />
    <trace from=".J_ATX > .pin3" to="net.RST_BTN" />
    <trace from=".J_ATX > .pin4" to="net.GND" />
    <trace from=".J_ATX > .pin5" to="net.HDD_LED_P" />
    <trace from=".J_ATX > .pin6" to="net.HDD_LED_N" />
    <trace from=".J_ATX > .pin7" to="net.PWR_LED_P" />
    <trace from=".J_ATX > .pin8" to="net.PWR_LED_N" />
    <trace from=".J_ATX > .pin9" to="net.V5" />
    <trace from=".J_ATX > .pin10" to="net.GND" />
  </subcircuit>
)

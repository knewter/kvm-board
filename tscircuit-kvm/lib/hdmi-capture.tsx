export const HdmiCapture = () => (
  <subcircuit name="HDMI_CAP" pcbX="0mm" pcbY="-10mm">
    {/* === TC358743XBG HDMI-to-CSI-2 Bridge IC + decoupling === */}
    <group name="HDMI_IC">
      <chip
        name="U_HDMI"
        footprint="bga64_p0.5mm_5x5mm"
        pinLabels={{
          // HDMI input differential pairs
          pin1: "HDMI_D0P",
          pin2: "HDMI_D0N",
          pin3: "HDMI_D1P",
          pin4: "HDMI_D1N",
          pin5: "HDMI_D2P",
          pin6: "HDMI_D2N",
          pin7: "HDMI_CKP",
          pin8: "HDMI_CKN",
          // CSI-2 output differential pairs
          pin9: "CSI_D0P",
          pin10: "CSI_D0N",
          pin11: "CSI_D1P",
          pin12: "CSI_D1N",
          pin13: "CSI_CKP",
          pin14: "CSI_CKN",
          // Control
          pin15: "SDA",
          pin16: "SCL",
          pin17: "RESETN",
          pin18: "INT_N",
          pin19: "CEC",
          pin20: "HPD",
          // Clock
          pin21: "XIN",
          pin22: "XOUT",
          // HDMI DDC / misc
          pin23: "DDC_SCL",
          pin24: "DDC_SDA",
          pin25: "HDMI_HPD_5V",
          // REXT
          pin26: "REXT",
          // PCKIN
          pin27: "PCKIN",
          // Power: DVDD (1.2V) x3
          pin28: "DVDD1",
          pin29: "DVDD2",
          pin30: "DVDD3",
          // Power: AVDD (1.8V) x2
          pin31: "AVDD1",
          pin32: "AVDD2",
          // Power: PVDD (3.3V) x2
          pin33: "PVDD1",
          pin34: "PVDD2",
          // Ground x7
          pin35: "GND1",
          pin36: "GND2",
          pin37: "GND3",
          pin38: "GND4",
          pin39: "GND5",
          pin40: "GND6",
          pin41: "GND7",
        }}
      />

      {/* DVDD decoupling: 3x 100nF */}
      <capacitor name="C_DVDD1" capacitance="100nF" footprint="0402" />
      <capacitor name="C_DVDD2" capacitance="100nF" footprint="0402" />
      <capacitor name="C_DVDD3" capacitance="100nF" footprint="0402" />

      {/* AVDD decoupling: 2x 100nF */}
      <capacitor name="C_AVDD1" capacitance="100nF" footprint="0402" />
      <capacitor name="C_AVDD2" capacitance="100nF" footprint="0402" />

      {/* PVDD decoupling: 2x 100nF */}
      <capacitor name="C_PVDD1" capacitance="100nF" footprint="0402" />
      <capacitor name="C_PVDD2" capacitance="100nF" footprint="0402" />

      {/* --- DVDD power: pins → DVDD_FILT internal net; caps DVDD_FILT↔GND --- */}
      <trace from=".U_HDMI > .DVDD1" to="net.DVDD_FILT" />
      <trace from=".U_HDMI > .DVDD2" to="net.DVDD_FILT" />
      <trace from=".U_HDMI > .DVDD3" to="net.DVDD_FILT" />
      <trace from=".C_DVDD1 > .pin1" to="net.DVDD_FILT" />
      <trace from=".C_DVDD1 > .pin2" to="net.GND" />
      <trace from=".C_DVDD2 > .pin1" to="net.DVDD_FILT" />
      <trace from=".C_DVDD2 > .pin2" to="net.GND" />
      <trace from=".C_DVDD3 > .pin1" to="net.DVDD_FILT" />
      <trace from=".C_DVDD3 > .pin2" to="net.GND" />

      {/* --- AVDD power: pins → AVDD_FILT internal net; caps AVDD_FILT↔GND --- */}
      <trace from=".U_HDMI > .AVDD1" to="net.AVDD_FILT" />
      <trace from=".U_HDMI > .AVDD2" to="net.AVDD_FILT" />
      <trace from=".C_AVDD1 > .pin1" to="net.AVDD_FILT" />
      <trace from=".C_AVDD1 > .pin2" to="net.GND" />
      <trace from=".C_AVDD2 > .pin1" to="net.AVDD_FILT" />
      <trace from=".C_AVDD2 > .pin2" to="net.GND" />

      {/* --- PVDD power: pins → V3_3 directly; caps V3_3↔GND --- */}
      <trace from=".U_HDMI > .PVDD1" to="net.V3_3" />
      <trace from=".U_HDMI > .PVDD2" to="net.V3_3" />
      <trace from=".C_PVDD1 > .pin1" to="net.V3_3" />
      <trace from=".C_PVDD1 > .pin2" to="net.GND" />
      <trace from=".C_PVDD2 > .pin1" to="net.V3_3" />
      <trace from=".C_PVDD2 > .pin2" to="net.GND" />

      {/* --- GND pins --- */}
      <trace from=".U_HDMI > .GND1" to="net.GND" />
      <trace from=".U_HDMI > .GND2" to="net.GND" />
      <trace from=".U_HDMI > .GND3" to="net.GND" />
      <trace from=".U_HDMI > .GND4" to="net.GND" />
      <trace from=".U_HDMI > .GND5" to="net.GND" />
      <trace from=".U_HDMI > .GND6" to="net.GND" />
      <trace from=".U_HDMI > .GND7" to="net.GND" />
    </group>

    {/* === Ferrite beads for power filtering === */}
    <inductor name="FB_DVDD" inductance="600ohm" footprint="0603" />
    <trace from=".FB_DVDD > .pin1" to="net.V1_2" />
    <trace from=".FB_DVDD > .pin2" to="net.DVDD_FILT" />

    <inductor name="FB_AVDD" inductance="600ohm" footprint="0603" />
    <trace from=".FB_AVDD > .pin1" to="net.V1_8" />
    <trace from=".FB_AVDD > .pin2" to="net.AVDD_FILT" />

    {/* === 27MHz Crystal + load caps === */}
    <chip
      name="Y1"
      footprint="qfn4_w3.2mm_h2.5mm"
      pinLabels={{ pin1: "XIN", pin2: "XOUT", pin3: "GND_A", pin4: "GND_B" }}
    />
    <capacitor name="C_XIN" capacitance="10pF" footprint="0402" />
    <capacitor name="C_XOUT" capacitance="10pF" footprint="0402" />

    <trace from=".Y1 > .XIN" to=".U_HDMI > .XIN" />
    <trace from=".Y1 > .XOUT" to=".U_HDMI > .XOUT" />
    <trace from=".Y1 > .GND_A" to="net.GND" />
    <trace from=".Y1 > .GND_B" to="net.GND" />
    <trace from=".C_XIN > .pin1" to=".Y1 > .XIN" />
    <trace from=".C_XIN > .pin2" to="net.GND" />
    <trace from=".C_XOUT > .pin1" to=".Y1 > .XOUT" />
    <trace from=".C_XOUT > .pin2" to="net.GND" />

    {/* === I2C pull-up resistors (4.7k to V3_3) === */}
    <resistor name="R_SCL" resistance="4.7k" footprint="0402" />
    <resistor name="R_SDA" resistance="4.7k" footprint="0402" />
    <trace from=".R_SCL > .pin1" to="net.V3_3" />
    <trace from=".R_SCL > .pin2" to="net.I2C_SCL" />
    <trace from=".R_SDA > .pin1" to="net.V3_3" />
    <trace from=".R_SDA > .pin2" to="net.I2C_SDA" />
    <trace from=".U_HDMI > .SCL" to="net.I2C_SCL" />
    <trace from=".U_HDMI > .SDA" to="net.I2C_SDA" />

    {/* === Reset pull-up (10k) + filter cap (100nF) === */}
    <resistor name="R_RST" resistance="10k" footprint="0402" />
    <capacitor name="C_RST" capacitance="100nF" footprint="0402" />
    <trace from=".R_RST > .pin1" to="net.V3_3" />
    <trace from=".R_RST > .pin2" to="net.HDMI_RESETN" />
    <trace from=".C_RST > .pin1" to="net.HDMI_RESETN" />
    <trace from=".C_RST > .pin2" to="net.GND" />
    <trace from=".U_HDMI > .RESETN" to="net.HDMI_RESETN" />

    {/* === REXT bias resistor (2k to GND) === */}
    <resistor name="R_REXT" resistance="2k" footprint="0402" />
    <trace from=".R_REXT > .pin1" to=".U_HDMI > .REXT" />
    <trace from=".R_REXT > .pin2" to="net.GND" />

    {/* === PCKIN filter cap === */}
    <capacitor name="C_PCKIN" capacitance="100nF" footprint="0402" />
    <trace from=".C_PCKIN > .pin1" to=".U_HDMI > .PCKIN" />
    <trace from=".C_PCKIN > .pin2" to="net.GND" />

    {/* === HDMI input differential pairs → nets === */}
    <trace from=".U_HDMI > .HDMI_D0P" to="net.HDMID0P" />
    <trace from=".U_HDMI > .HDMI_D0N" to="net.HDMID0N" />
    <trace from=".U_HDMI > .HDMI_D1P" to="net.HDMID1P" />
    <trace from=".U_HDMI > .HDMI_D1N" to="net.HDMID1N" />
    <trace from=".U_HDMI > .HDMI_D2P" to="net.HDMID2P" />
    <trace from=".U_HDMI > .HDMI_D2N" to="net.HDMID2N" />
    <trace from=".U_HDMI > .HDMI_CKP" to="net.HDMICP" />
    <trace from=".U_HDMI > .HDMI_CKN" to="net.HDMICN" />

    {/* === CSI-2 output differential pairs → nets === */}
    <trace from=".U_HDMI > .CSI_D0P" to="net.CSI_D0P" />
    <trace from=".U_HDMI > .CSI_D0N" to="net.CSI_D0N" />
    <trace from=".U_HDMI > .CSI_D1P" to="net.CSI_D1P" />
    <trace from=".U_HDMI > .CSI_D1N" to="net.CSI_D1N" />
    <trace from=".U_HDMI > .CSI_CKP" to="net.CSI_CKP" />
    <trace from=".U_HDMI > .CSI_CKN" to="net.CSI_CKN" />

    {/* === Control signals → nets === */}
    <trace from=".U_HDMI > .HPD" to="net.HDMI_HPD" />
    <trace from=".U_HDMI > .CEC" to="net.CEC" />
    <trace from=".U_HDMI > .DDC_SCL" to="net.DDC_SCL" />
    <trace from=".U_HDMI > .DDC_SDA" to="net.DDC_SDA" />
    <trace from=".U_HDMI > .HDMI_HPD_5V" to="net.HDMI_HPD" />
    <trace from=".U_HDMI > .INT_N" to="net.HDMI_INT_N" />
  </subcircuit>
)

export const UsbHub = () => (
  <subcircuit name="USB_HUB">
    <group name="HUB_GROUP">
      <chip
        name="U_HUB"
        footprint="qfn36_p0.5mm_6x6mm"
        pinLabels={{
          pin1: "USBDM0",
          pin2: "USBDP0",
          pin3: "USBDM1",
          pin4: "USBDP1",
          pin5: "USBDM2",
          pin6: "USBDP2",
          pin7: "USBDM3",
          pin8: "USBDP3",
          pin9: "USBDM4",
          pin10: "USBDP4",
          pin11: "XTALIN",
          pin12: "XTALOUT",
          pin13: "RBIAS",
          pin14: "CRFILT",
          pin15: "PLLFILT",
          pin16: "VDD33_1",
          pin17: "VDD33_2",
          pin18: "VDD33_3",
          pin19: "GND1",
          pin20: "GND2",
          pin21: "RESET_N",
          pin37: "GND_PAD",
        }}
      />
      {/* Decoupling caps */}
      <capacitor name="HUB_C1" capacitance="100nF" footprint="0402" />
      <capacitor name="HUB_C2" capacitance="100nF" footprint="0402" />
      <capacitor name="HUB_C3" capacitance="100nF" footprint="0402" />
      <capacitor name="HUB_C4" capacitance="10uF" footprint="0805" />
      <capacitor name="HUB_C5" capacitance="100nF" footprint="0402" />
    </group>

    {/* 24MHz crystal + load caps */}
    <chip
      name="X_HUB"
      footprint="qfn4_w3.2mm_h2.5mm"
      pinLabels={{ pin1: "XIN", pin2: "GND", pin3: "XOUT", pin4: "GND2" }}
    />
    <capacitor name="HUB_CX1" capacitance="20pF" footprint="0402" />
    <capacitor name="HUB_CX2" capacitance="20pF" footprint="0402" />

    {/* Support components */}
    <resistor name="HUB_RBIAS" resistance="12k" footprint="0402" />
    <capacitor name="HUB_CRFILT" capacitance="100nF" footprint="0402" />
    <capacitor name="HUB_PLLFILT" capacitance="100nF" footprint="0402" />
    <resistor name="HUB_RRST" resistance="10k" footprint="0402" />

    {/* USB signals: upstream */}
    <trace from=".HUB_GROUP > .U_HUB > .USBDM0" to="net.USB_UP_DM" />
    <trace from=".HUB_GROUP > .U_HUB > .USBDP0" to="net.USB_UP_DP" />
    {/* USB signals: downstream 1 (target) */}
    <trace from=".HUB_GROUP > .U_HUB > .USBDM1" to="net.USB_DN1_DM" />
    <trace from=".HUB_GROUP > .U_HUB > .USBDP1" to="net.USB_DN1_DP" />
    {/* USB signals: downstream 2 (ESP32) */}
    <trace from=".HUB_GROUP > .U_HUB > .USBDM2" to="net.USB_DN2_DM" />
    <trace from=".HUB_GROUP > .U_HUB > .USBDP2" to="net.USB_DN2_DP" />

    {/* Power: VDD33 pins */}
    <trace from=".HUB_GROUP > .U_HUB > .VDD33_1" to="net.V3_3" />
    <trace from=".HUB_GROUP > .U_HUB > .VDD33_2" to="net.V3_3" />
    <trace from=".HUB_GROUP > .U_HUB > .VDD33_3" to="net.V3_3" />
    {/* Power: decoupling caps */}
    <trace from=".HUB_GROUP > .HUB_C1 > .pin1" to="net.V3_3" />
    <trace from=".HUB_GROUP > .HUB_C1 > .pin2" to="net.GND" />
    <trace from=".HUB_GROUP > .HUB_C2 > .pin1" to="net.V3_3" />
    <trace from=".HUB_GROUP > .HUB_C2 > .pin2" to="net.GND" />
    <trace from=".HUB_GROUP > .HUB_C3 > .pin1" to="net.V3_3" />
    <trace from=".HUB_GROUP > .HUB_C3 > .pin2" to="net.GND" />
    <trace from=".HUB_GROUP > .HUB_C4 > .pin1" to="net.V3_3" />
    <trace from=".HUB_GROUP > .HUB_C4 > .pin2" to="net.GND" />
    <trace from=".HUB_GROUP > .HUB_C5 > .pin1" to="net.V3_3" />
    <trace from=".HUB_GROUP > .HUB_C5 > .pin2" to="net.GND" />

    {/* GND pins */}
    <trace from=".HUB_GROUP > .U_HUB > .GND1" to="net.GND" />
    <trace from=".HUB_GROUP > .U_HUB > .GND2" to="net.GND" />
    <trace from=".HUB_GROUP > .U_HUB > .GND_PAD" to="net.GND" />

    {/* Crystal oscillator */}
    <trace from=".X_HUB > .XIN" to=".HUB_GROUP > .U_HUB > .XTALIN" />
    <trace from=".X_HUB > .XOUT" to=".HUB_GROUP > .U_HUB > .XTALOUT" />
    <trace from=".HUB_CX1 > .pin1" to=".X_HUB > .XIN" />
    <trace from=".HUB_CX1 > .pin2" to="net.GND" />
    <trace from=".HUB_CX2 > .pin1" to=".X_HUB > .XOUT" />
    <trace from=".HUB_CX2 > .pin2" to="net.GND" />
    <trace from=".X_HUB > .GND" to="net.GND" />
    <trace from=".X_HUB > .GND2" to="net.GND" />

    {/* RBIAS, CRFILT, PLLFILT, Reset pullup */}
    <trace from=".HUB_RBIAS > .pin1" to=".HUB_GROUP > .U_HUB > .RBIAS" />
    <trace from=".HUB_RBIAS > .pin2" to="net.GND" />
    <trace from=".HUB_CRFILT > .pin1" to=".HUB_GROUP > .U_HUB > .CRFILT" />
    <trace from=".HUB_CRFILT > .pin2" to="net.GND" />
    <trace from=".HUB_PLLFILT > .pin1" to=".HUB_GROUP > .U_HUB > .PLLFILT" />
    <trace from=".HUB_PLLFILT > .pin2" to="net.GND" />
    <trace from=".HUB_RRST > .pin1" to="net.V3_3" />
    <trace from=".HUB_RRST > .pin2" to=".HUB_GROUP > .U_HUB > .RESET_N" />
  </subcircuit>
)

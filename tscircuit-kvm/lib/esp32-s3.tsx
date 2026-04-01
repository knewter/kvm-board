export const Esp32S3 = () => (
  <subcircuit name="ESP32">
    <pinheader name="J_ESP_OUTER" pinCount={40} gender="female" pitch="2.54mm" doubleRow={true} pcbX="-12.5mm" />
    <pinheader name="J_ESP_INNER" pinCount={40} gender="female" pitch="2.54mm" doubleRow={true} pcbX="12.5mm" />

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

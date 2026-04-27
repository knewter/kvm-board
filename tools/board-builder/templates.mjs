function slugify(value, fallback = 'generated-board') {
  const slug = String(value || '')
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .replace(/^-+|-+$/g, '')
    .slice(0, 48);
  return slug || fallback;
}

function clampNumber(value, min, max, fallback) {
  const n = Number(value);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(min, Math.min(max, n));
}

function tomlString(value) {
  return JSON.stringify(String(value ?? ''));
}

function intentText(session) {
  return [
    session.prompt,
    session.intent?.summary,
    ...(session.intent?.functional_blocks || []),
    ...(session.intent?.interfaces || []),
    ...(session.intent?.power || []),
    ...(session.intent?.mechanical || []),
  ]
    .join(' ')
    .toLowerCase();
}

function userRequestText(session) {
  return [
    session.prompt,
    ...(session.conversation || [])
      .filter((message) => message.role === 'user')
      .map((message) => message.text),
  ]
    .join(' ')
    .toLowerCase();
}

export function compileDesign(session) {
  if (!session.intent) throw new Error('session does not have parsed intent yet');
  if (session.intent.designgraph?.circuit_toml) {
    return codexGeneratedDesign(session, session.intent.designgraph);
  }
  const text = intentText(session);
  const isRelay = /\brelay\b|contactor|solenoid/.test(text);
  const isRectifyingAmplifier = /rectif|absolute.?value|precision.?diode|op-?amp|operational amplifier|amplif/.test(text);
  const design = isRelay
    ? relayDriverDesign(session)
    : isRectifyingAmplifier
      ? rectifyingAmplifierDesign(session)
      : blinkerDesign(session);
  return design;
}

function codexGeneratedDesign(session, generated) {
  const board = baseBoard(session, 55, 38);
  if (/usb|type.?c/i.test(intentText(session))) {
    board.width = Math.max(board.width, 45);
    board.height = Math.max(board.height, 28);
  }
  const circuit = String(generated.circuit_toml || '').trim();
  if (!/\[\[component\]\]/.test(circuit) || !/\[\[net\]\]/.test(circuit)) {
    throw new Error('Codex-generated DesignGraph circuit TOML is missing components or nets');
  }
  const invalidPins = [];
  for (const match of circuit.matchAll(/pins\s*=\s*\[([^\]]*)\]/g)) {
    for (const pin of match[1].matchAll(/"([^"]+)"/g)) {
      if (!pin[1].includes('.')) invalidPins.push(pin[1]);
    }
  }
  if (invalidPins.length) {
    throw new Error(`Codex-generated DesignGraph TOML used net names as pins: ${invalidPins.slice(0, 5).join(', ')}`);
  }
  const constraints = String(generated.constraints_toml || '').trim() || constraintsToml(board, 'custom');
  return { board, circuitFile: 'generated.toml', circuit: `${circuit}\n`, constraints: `${constraints}\n` };
}

function baseBoard(session, fallbackW, fallbackH) {
  const intent = session.intent || {};
  const slug = slugify(intent.slug || intent.name || 'generated-board');
  const width = clampNumber(intent.board?.width_mm, 20, 160, fallbackW);
  const height = clampNumber(intent.board?.height_mm, 18, 120, fallbackH);
  const layers = Math.round(clampNumber(intent.board?.layers, 2, 6, 2));
  const includeMounting = width >= 32 && height >= 24 && /mount|hole|standoff|enclosure/.test(userRequestText(session));
  return {
    slug,
    name: intent.name || slug,
    description: intent.summary || session.prompt,
    width,
    height,
    layers,
    includeMounting,
    cartouche: true,
  };
}

export function topLevelToml(board, circuitFile) {
  const imports = [`gen = "circuits/${circuitFile}"`];
  if (board.includeMounting) imports.push('mech = "circuits/mounting.toml"');
  return `[board]
name = ${tomlString(board.slug)}
description = ${tomlString(board.description)}
revision = "0.1.0"
width = ${board.width.toFixed(1)}
height = ${board.height.toFixed(1)}
layers = ${board.layers}
stackup = ["F.Cu", "B.Cu"]

[imports]
${imports.join('\n')}

[[stackup_vias]]
name = "v_thru"
from = "F.Cu"
to = "B.Cu"
pad_diameter = 0.6
drill = 0.3
clearance = 0.15

[[net]]
name = "VBUS"
pins = []
class = "power"

[[net]]
name = "GND"
pins = []
class = "power"

[[net]]
name = "SIG"
pins = []
`;
}

function mountingHolePositions(board, mode) {
  const edgeInset = Math.min(board.width, board.height) < 35 ? 3 : 5;
  const visualRadius = 5;
  const cartoucheLeft = board.width * 0.6 - 0.5;
  const topY = Math.min(board.height - edgeInset, Math.max(edgeInset, 12));
  const rightY = mode === 'relay'
    ? Math.min(board.height - edgeInset, Math.max(topY + visualRadius + 2, board.height * 0.5))
    : topY;
  const safeBottomRightX = Math.max(
    edgeInset,
    Math.min(board.width - edgeInset, cartoucheLeft - visualRadius - 1)
  );
  if (mode === 'relay') {
    return {
      // The relay starter has USB on the top edge and logic/output terminals
      // near the upper left/right edges, so use a top-center mount instead of
      // forcing a corner hole through those connector courtyards.
      MH1: [board.width * 0.5, edgeInset],
      MH2: [board.width - edgeInset, rightY],
      MH3: [edgeInset, board.height - edgeInset],
      MH4: [safeBottomRightX, board.height - edgeInset],
    };
  }
  return {
    MH1: [edgeInset, topY],
    MH2: [board.width - edgeInset, rightY],
    MH3: [edgeInset, board.height - edgeInset],
    // Keep the fourth mounting hole clear of the engineering cartouche. On
    // small boards this deliberately lands left of the title block instead of
    // in the physical bottom-right corner.
    MH4: [safeBottomRightX, board.height - edgeInset],
  };
}

export function mountingToml(board) {
  const drill = Math.min(board.width, board.height) < 35 ? '2.2mm_M2' : '3.2mm_M3';
  return `[subcircuit]
name = "Mounting"
description = "Mechanical mounting holes"

[[component]]
ref = "MH1"
value = "MountingHole"
footprint = "MountingHole:MountingHole_${drill}"

[[component]]
ref = "MH2"
value = "MountingHole"
footprint = "MountingHole:MountingHole_${drill}"

[[component]]
ref = "MH3"
value = "MountingHole"
footprint = "MountingHole:MountingHole_${drill}"

[[component]]
ref = "MH4"
value = "MountingHole"
footprint = "MountingHole:MountingHole_${drill}"
`;
}

function constraintsToml(board, mode) {
  const holes = mountingHolePositions(board, mode);
  const fixed = board.includeMounting
    ? `
[[fixed]]
ref = "mech.MH1"
x = ${holes.MH1[0].toFixed(1)}
y = ${holes.MH1[1].toFixed(1)}

[[fixed]]
ref = "mech.MH2"
x = ${holes.MH2[0].toFixed(1)}
y = ${holes.MH2[1].toFixed(1)}

[[fixed]]
ref = "mech.MH3"
x = ${holes.MH3[0].toFixed(1)}
y = ${holes.MH3[1].toFixed(1)}

[[fixed]]
ref = "mech.MH4"
x = ${holes.MH4[0].toFixed(1)}
y = ${holes.MH4[1].toFixed(1)}
`
    : '';
  let terminalEdge = '';
  if (mode === 'relay') {
    terminalEdge = `
[[edges]]
ref = "gen.J2"
side = "left"
align = "center"
label = "LOGIC"

[[edges]]
ref = "gen.J3"
side = "right"
align = "flush"
label = "OUT"
rotation = 90
`;
  } else if (mode === 'rectifier') {
    terminalEdge = `
[[edges]]
ref = "gen.J2"
side = "left"
align = "center"
label = "IN"

[[edges]]
ref = "gen.J3"
side = "right"
align = "center"
label = "OUT"
`;
  } else if (mode === 'blinker') {
    terminalEdge = `
[[edges]]
ref = "gen.SW1"
side = "bottom"
align = "inset"
label = "BTN"
`;
  }
  return `# Generated builder constraints
# The Rust pipeline stamps the F.SilkS engineering cartouche after routing.
# Keep generated fixed features out of the same bottom-right title-block zone.
${fixed}
[[edges]]
ref = "gen.J1"
side = "top"
align = "flush"
label = "USB-C"
rotation = 180
${terminalEdge}
`;
}

function rectifyingAmplifierDesign(session) {
  const board = baseBoard(session, 55, 38);
  board.width = Math.max(board.width, 55);
  board.height = Math.max(board.height, 38);
  const circuit = `[subcircuit]
name = "USB-C Rectifying Amplifier"
description = "USB-C powered precision rectifying amplifier with dual op-amp, signal diodes, input biasing, and buffered output"

[ports]
VBUS = "VBUS"
GND = "GND"
SIG = "RECT_OUT"

[[component]]
ref = "J1"
value = "USB_C_Receptacle"
footprint = "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"
mpn = "TYPE-C-31-M-12"
model = "3dmodels/Connector_USB.3dshapes/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step"

[[component]]
ref = "J2"
value = "SIGNAL_IN"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"
mpn = "PinHeader_1x02_2.54mm"

[[component]]
ref = "J3"
value = "RECT_OUT"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical"
mpn = "PinHeader_1x03_2.54mm"

[[component]]
ref = "U1"
value = "MCP6002"
footprint = "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm"
mpn = "MCP6002T-I/SN"
pins = { "1" = "OUTA", "2" = "INA-", "3" = "INA+", "4" = "VSS", "5" = "INB+", "6" = "INB-", "7" = "OUTB", "8" = "VDD" }

[[component]]
ref = "D1"
value = "1N4148W"
footprint = "Diode_SMD:D_SOD-123"
mpn = "1N4148W"
pins = { "1" = "K", "2" = "A" }

[[component]]
ref = "D2"
value = "1N4148W"
footprint = "Diode_SMD:D_SOD-123"
mpn = "1N4148W"
pins = { "1" = "K", "2" = "A" }

[[component]]
ref = "D3"
value = "SMF5.0A"
footprint = "Diode_SMD:D_SOD-123F"
mpn = "SMF5.0A"
pins = { "1" = "K", "2" = "A" }

[[component]]
ref = "R1"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R2"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R3"
value = "100k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R4"
value = "100k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R5"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R6"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R7"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R8"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R9"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R10"
value = "100"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "C1"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C2"
value = "100n"
footprint = "Capacitor_SMD:C_0402_1005Metric"

[[component]]
ref = "C3"
value = "1u"
footprint = "Capacitor_SMD:C_0603_1608Metric"

[[component]]
ref = "C4"
value = "10n"
footprint = "Capacitor_SMD:C_0402_1005Metric"

[[net]]
name = "VBUS_RAIL"
pins = ["J1.A4", "J1.A9", "J1.B4", "J1.B9", "U1.8", "R3.1", "C1.1", "C2.1", "D3.1", "J3.2"]
port = "VBUS"

[[net]]
name = "GND"
pins = ["J1.A1", "J1.A12", "J1.B1", "J1.B12", "J1.S1", "U1.4", "R1.2", "R2.2", "R4.2", "C1.2", "C2.2", "C3.2", "C4.2", "D3.2", "J2.2", "J3.3"]
port = "GND"

[[net]]
name = "CC1"
pins = ["J1.A5", "R1.1"]

[[net]]
name = "CC2"
pins = ["J1.B5", "R2.1"]

[[net]]
name = "USB_DP"
pins = ["J1.A6", "J1.B6"]

[[net]]
name = "USB_DN"
pins = ["J1.A7", "J1.B7"]

[[net]]
name = "USB_SBU1"
pins = ["J1.A8"]

[[net]]
name = "USB_SBU2"
pins = ["J1.B8"]

[[net]]
name = "VREF"
pins = ["R3.2", "R4.1", "C3.1", "U1.3", "U1.5"]

[[net]]
name = "AC_IN"
pins = ["J2.1", "R5.1"]

[[net]]
name = "RECT_IN"
pins = ["R5.2", "R6.1", "U1.2"]

[[net]]
name = "RECT_POS"
pins = ["U1.1", "D1.1", "D2.2", "R6.2", "R7.1"]

[[net]]
name = "RECT_NEG"
pins = ["D1.2", "D2.1", "R8.1"]

[[net]]
name = "SUM"
pins = ["R7.2", "R8.2", "R9.1", "U1.6"]

[[net]]
name = "RECT_OUT"
pins = ["U1.7", "R9.2", "R10.1", "C4.1"]
port = "SIG"

[[net]]
name = "OUT_CONN"
pins = ["R10.2", "J3.1"]
`;
  return { board, circuitFile: 'generated.toml', circuit, constraints: constraintsToml(board, 'rectifier') };
}

function blinkerDesign(session) {
  const board = baseBoard(session, 35, 25);
  const circuit = `[subcircuit]
name = "USB-C LED Blinker"
description = "USB-C powered 555 LED blinker starter circuit"

[ports]
VBUS = "VBUS"
GND = "GND"
SIG = "SIG"

[[component]]
ref = "J1"
value = "USB_C_Receptacle"
footprint = "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"
mpn = "TYPE-C-31-M-12"
model = "3dmodels/Connector_USB.3dshapes/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step"

[[component]]
ref = "U1"
value = "NE555"
footprint = "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm"
mpn = "NE555D"
pins = { "1" = "GND", "2" = "TRIG", "3" = "OUT", "4" = "RESET", "5" = "CTRL", "6" = "THRESH", "7" = "DISCH", "8" = "VCC" }

[[component]]
ref = "SW1"
value = "RESET"
footprint = "Button_Switch_SMD:SW_SPST_TL3305A"
mpn = "TL3305AF160QG"

[[component]]
ref = "D1"
value = "LED_GREEN"
footprint = "LED_SMD:LED_0805_2012Metric"
mpn = "LTST-C170KGKT"
pins = { "1" = "K", "2" = "A" }

[[component]]
ref = "R1"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R2"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R3"
value = "1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R4"
value = "100k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R5"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R6"
value = "100k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "C1"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[component]]
ref = "C2"
value = "100n"
footprint = "Capacitor_SMD:C_0402_1005Metric"

[[component]]
ref = "C3"
value = "1u"
footprint = "Capacitor_SMD:C_0603_1608Metric"

[[net]]
name = "VBUS_RAIL"
pins = ["J1.A4", "J1.A9", "J1.B4", "J1.B9", "U1.8", "R3.1", "R4.1", "R5.1", "C1.1", "C2.1"]
port = "VBUS"

[[net]]
name = "GND"
pins = ["J1.A1", "J1.A12", "J1.B1", "J1.B12", "J1.S1", "U1.1", "D1.1", "C1.2", "C2.2", "C3.2", "R1.2", "R2.2", "SW1.2"]
port = "GND"

[[net]]
name = "CC1"
pins = ["J1.A5", "R1.1"]

[[net]]
name = "CC2"
pins = ["J1.B5", "R2.1"]

[[net]]
name = "USB_DP"
pins = ["J1.A6", "J1.B6"]

[[net]]
name = "USB_DN"
pins = ["J1.A7", "J1.B7"]

[[net]]
name = "USB_SBU1"
pins = ["J1.A8"]

[[net]]
name = "USB_SBU2"
pins = ["J1.B8"]

[[net]]
name = "LED_OUT"
pins = ["U1.3", "R3.2", "D1.2"]
port = "SIG"

[[net]]
name = "TIMING"
pins = ["U1.2", "U1.6", "C3.1", "R6.2"]

[[net]]
name = "DISCH"
pins = ["U1.7", "R4.2", "R6.1"]

[[net]]
name = "RESET"
pins = ["U1.4", "R5.2", "SW1.1"]

[[net]]
name = "CTRL"
pins = ["U1.5"]
`;
  return { board, circuitFile: 'generated.toml', circuit, constraints: constraintsToml(board, 'blinker') };
}

function relayDriverDesign(session) {
  const board = baseBoard(session, 55, 38);
  board.width = Math.max(board.width, 55);
  board.height = Math.max(board.height, 38);
  const circuit = `[subcircuit]
name = "USB-C Relay Driver"
description = "Single low-side relay driver starter circuit"

[ports]
VBUS = "VBUS"
GND = "GND"
SIG = "SIG"

[[component]]
ref = "J1"
value = "USB_C_Receptacle"
footprint = "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12"
mpn = "TYPE-C-31-M-12"
model = "3dmodels/Connector_USB.3dshapes/USB_C_Receptacle_HRO_TYPE-C-31-M-12.step"

[[component]]
ref = "J2"
value = "LOGIC_IN"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical"
mpn = "PinHeader_1x03_2.54mm"

[[component]]
ref = "J3"
value = "RELAY_OUT"
footprint = "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MPT-0,5-3-2.54_1x03_P2.54mm_Horizontal"
mpn = "MPT 0,5/3-2,54"

[[component]]
ref = "K1"
value = "SRD-05VDC"
footprint = "Relay_THT:Relay_SPDT_Songle_SRD-S-1xxxxx"
mpn = "SRD-05VDC-SL-C"

[[component]]
ref = "Q1"
value = "AO3400A"
footprint = "Package_TO_SOT_SMD:SOT-23"
mpn = "AO3400A"
pins = { "1" = "G", "2" = "S", "3" = "D" }

[[component]]
ref = "D1"
value = "1N4007"
footprint = "Diode_SMD:D_SMA"
mpn = "1N4007"
pins = { "1" = "K", "2" = "A" }

[[component]]
ref = "R1"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R2"
value = "5.1k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R3"
value = "100"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "R4"
value = "10k"
footprint = "Resistor_SMD:R_0402_1005Metric"

[[component]]
ref = "C1"
value = "10u"
footprint = "Capacitor_SMD:C_0805_2012Metric"

[[net]]
name = "VBUS_RAIL"
pins = ["J1.A4", "J1.A9", "J1.B4", "J1.B9", "K1.1", "D1.1", "C1.1", "J2.1"]
port = "VBUS"

[[net]]
name = "GND"
pins = ["J1.A1", "J1.A12", "J1.B1", "J1.B12", "J1.S1", "Q1.2", "C1.2", "R1.2", "R2.2", "R4.2", "J2.2"]
port = "GND"

[[net]]
name = "CC1"
pins = ["J1.A5", "R1.1"]

[[net]]
name = "CC2"
pins = ["J1.B5", "R2.1"]

[[net]]
name = "USB_DP"
pins = ["J1.A6", "J1.B6"]

[[net]]
name = "USB_DN"
pins = ["J1.A7", "J1.B7"]

[[net]]
name = "USB_SBU1"
pins = ["J1.A8"]

[[net]]
name = "USB_SBU2"
pins = ["J1.B8"]

[[net]]
name = "GPIO_IN"
pins = ["J2.3", "R3.1"]
port = "SIG"

[[net]]
name = "GATE"
pins = ["R3.2", "Q1.1", "R4.1"]

[[net]]
name = "RELAY_LOW"
pins = ["Q1.3", "K1.2", "D1.2"]

[[net]]
name = "K1_COM"
pins = ["K1.3", "J3.1"]

[[net]]
name = "K1_NC"
pins = ["K1.4", "J3.2"]

[[net]]
name = "K1_NO"
pins = ["K1.5", "J3.3"]
`;
  return { board, circuitFile: 'generated.toml', circuit, constraints: constraintsToml(board, 'relay') };
}

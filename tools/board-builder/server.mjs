#!/usr/bin/env node
import { createServer } from 'node:http';
import { spawn } from 'node:child_process';
import { createReadStream, existsSync, mkdirSync, readFileSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import { basename, dirname, extname, isAbsolute, join, relative, resolve } from 'node:path';
import { homedir } from 'node:os';
import { randomUUID } from 'node:crypto';

const repoRoot = resolve(new URL('../..', import.meta.url).pathname);
const stateRoot = join(repoRoot, '.board-builder');
const sessionRoot = join(stateRoot, 'sessions');
mkdirSync(sessionRoot, { recursive: true });

const host = process.env.BOARD_BUILDER_HOST || '127.0.0.1';
const port = Number(process.env.BOARD_BUILDER_PORT || 8787);
const codexPort = Number(process.env.BOARD_BUILDER_CODEX_PORT || 8788);
const codexUrl = `ws://${host}:${codexPort}`;

const clientsBySession = new Map();
const sessions = new Map();
const componentIndex = {
  ready: false,
  startedAt: Date.now(),
  completedAt: null,
  symbols: [],
  footprints: [],
  errors: [],
};

function json(res, status, data) {
  const body = JSON.stringify(data, null, 2);
  res.writeHead(status, {
    'content-type': 'application/json; charset=utf-8',
    'access-control-allow-origin': '*',
    'access-control-allow-methods': 'GET, POST, OPTIONS',
    'access-control-allow-headers': 'content-type',
  });
  res.end(body);
}

function contentTypeFor(path) {
  switch (extname(path).toLowerCase()) {
    case '.svg':
      return 'image/svg+xml; charset=utf-8';
    case '.png':
      return 'image/png';
    case '.glb':
      return 'model/gltf-binary';
    case '.json':
      return 'application/json; charset=utf-8';
    case '.toml':
    case '.kicad_pcb':
    case '.kicad_dru':
    case '.scad':
    case '.log':
    case '.txt':
      return 'text/plain; charset=utf-8';
    default:
      return 'application/octet-stream';
  }
}

function isInsideRoot(path, root) {
  const rel = relative(root, path);
  return rel && !rel.startsWith('..') && !isAbsolute(rel);
}

function publicArtifact(session, artifact, index) {
  const exists = artifact?.path ? existsSync(artifact.path) : false;
  let size = null;
  if (exists) {
    try {
      size = statSync(artifact.path).size;
    } catch {}
  }
  return {
    ...artifact,
    name: artifact?.path ? basename(artifact.path) : artifact?.label || `artifact-${index}`,
    url: `/api/sessions/${session.id}/artifacts/${index}`,
    exists,
    size,
  };
}

function publicSession(session) {
  ensureDerivedArtifacts(session);
  return {
    ...session,
    artifacts: (session.artifacts || []).map((artifact, index) => publicArtifact(session, artifact, index)),
  };
}

function normalizeSession(session) {
  session.log ||= [];
  session.artifacts ||= [];
  session.conversation ||= [];
  if (session.prompt && !session.conversation.some((message) => message.role === 'user')) {
    session.conversation.unshift({
      role: 'user',
      text: session.prompt,
      at: session.createdAt || new Date().toISOString(),
    });
  }
  if (session.agentText && !session.conversation.some((message) => message.role === 'assistant')) {
    session.conversation.push({
      role: 'assistant',
      text: session.agentText,
      at: session.updatedAt || new Date().toISOString(),
    });
  }
  return session;
}

function readBody(req) {
  return new Promise((resolveBody, reject) => {
    let data = '';
    req.on('data', (chunk) => {
      data += chunk;
      if (data.length > 2_000_000) {
        reject(new Error('request body too large'));
        req.destroy();
      }
    });
    req.on('end', () => {
      if (!data.trim()) return resolveBody({});
      try {
        resolveBody(JSON.parse(data));
      } catch (err) {
        reject(err);
      }
    });
  });
}

function pushEvent(sessionId, event, data) {
  const clients = clientsBySession.get(sessionId);
  if (!clients) return;
  const payload = `event: ${event}\ndata: ${JSON.stringify(data)}\n\n`;
  for (const res of clients) res.write(payload);
}

function updateSession(session, patch) {
  Object.assign(session, patch, { updatedAt: new Date().toISOString() });
  writeFileSync(join(session.dir, 'status.json'), JSON.stringify(session, null, 2));
  pushEvent(session.id, 'status', publicSession(session));
}

function appendSessionLog(session, source, text) {
  const entry = { at: new Date().toISOString(), source, text };
  session.log.push(entry);
  updateSession(session, {});
  pushEvent(session.id, 'log', entry);
}

function makeSession(prompt) {
  const stamp = new Date().toISOString().replace(/[-:.TZ]/g, '').slice(0, 14);
  const id = `${stamp}-${randomUUID().slice(0, 8)}`;
  const dir = join(sessionRoot, id);
  mkdirSync(dir, { recursive: true });
  const session = {
    id,
    dir,
    prompt,
    phase: 'created',
    status: 'queued',
    codexThreadId: null,
    agentText: '',
    intent: null,
    design: null,
    designStale: false,
    pipeline: null,
    pipelineStale: false,
    artifacts: [],
    conversation: [{ role: 'user', text: prompt, at: new Date().toISOString() }],
    log: [],
    createdAt: new Date().toISOString(),
    updatedAt: new Date().toISOString(),
  };
  sessions.set(id, session);
  writeFileSync(join(dir, 'prompt.md'), prompt);
  updateSession(session, {});
  return session;
}

function loadSessions() {
  let entries = [];
  try {
    entries = readdirSync(sessionRoot);
  } catch {
    return;
  }
  for (const entry of entries) {
    const dir = join(sessionRoot, entry);
    const statusPath = join(dir, 'status.json');
    if (!existsSync(statusPath)) continue;
    try {
      const session = normalizeSession(JSON.parse(readFileSync(statusPath, 'utf8')));
      session.dir = dir;
      sessions.set(session.id, session);
    } catch (err) {
      console.error(`warn: failed to load builder session ${entry}: ${err.message}`);
    }
  }
  if (sessions.size) {
    console.error(`board-builder: loaded ${sessions.size} saved sessions`);
  }
}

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

function compileDesign(session) {
  if (!session.intent) throw new Error('session does not have parsed intent yet');
  const text = intentText(session);
  const isRelay = /\brelay\b|contactor|solenoid/.test(text);
  const design = isRelay ? relayDriverDesign(session) : blinkerDesign(session);
  writeGeneratedDesign(session, design);
  return design;
}

function baseBoard(session, fallbackW, fallbackH) {
  const intent = session.intent || {};
  const slug = slugify(intent.slug || intent.name || 'generated-board');
  const width = clampNumber(intent.board?.width_mm, 20, 160, fallbackW);
  const height = clampNumber(intent.board?.height_mm, 18, 120, fallbackH);
  const layers = Math.round(clampNumber(intent.board?.layers, 2, 6, 2));
  const includeMounting = width >= 32 && height >= 24 && /mount|hole|standoff|enclosure/.test(intentText(session));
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

function topLevelToml(board, circuitFile) {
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

function mountingToml(board) {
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
  const terminalEdge = mode === 'relay'
    ? `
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
`
    : `
[[edges]]
ref = "gen.SW1"
side = "bottom"
align = "inset"
label = "BTN"
`;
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

function writeGeneratedDesign(session, design) {
  const designDir = join(session.dir, 'design');
  const circuitsDir = join(designDir, 'circuits');
  mkdirSync(circuitsDir, { recursive: true });
  const mainPath = join(designDir, 'main.toml');
  const circuitPath = join(circuitsDir, design.circuitFile);
  const constraintsPath = join(designDir, 'constraints.toml');
  writeFileSync(mainPath, topLevelToml(design.board, design.circuitFile));
  writeFileSync(circuitPath, design.circuit);
  writeFileSync(constraintsPath, design.constraints);
  if (design.board.includeMounting) {
    writeFileSync(join(circuitsDir, 'mounting.toml'), mountingToml(design.board));
  }
  const artifacts = [
    { kind: 'design', label: 'Design TOML', path: mainPath },
    { kind: 'circuit', label: 'Circuit TOML', path: circuitPath },
    { kind: 'constraints', label: 'Constraints TOML', path: constraintsPath },
  ];
  if (design.board.includeMounting) {
    artifacts.push({ kind: 'circuit', label: 'Mounting TOML', path: join(circuitsDir, 'mounting.toml') });
  }
  session.design = {
    slug: design.board.slug,
    dir: designDir,
    main: mainPath,
    board: design.board,
    renderDir: join(designDir, 'renders'),
  };
  session.designStale = false;
  session.pipeline = null;
  session.pipelineStale = false;
  session.artifacts = artifacts;
  updateSession(session, { phase: 'design', status: 'design-ready' });
  appendSessionLog(session, 'builder', `generated DesignGraph TOML for ${design.board.slug}`);
}

function recordArtifact(session, artifact) {
  if (!existsSync(artifact.path)) return;
  if (session.artifacts.some((existing) => existing.path === artifact.path)) return;
  session.artifacts.push(artifact);
}

function ensureDerivedArtifacts(session) {
  if (!session?.design?.dir || !session?.design?.slug) return;
  const base = join(session.design.dir, session.design.slug);
  const renderDir = session.design.renderDir || join(session.design.dir, 'renders');
  const candidates = [
    { kind: 'pcb', label: 'Generated PCB', path: `${base}.kicad_pcb` },
    { kind: 'drc', label: 'DRC JSON', path: `${base}.drc.json` },
    { kind: 'routing', label: 'Router Failures', path: `${base}.router_failures.json` },
    { kind: 'placement', label: 'Pad Positions', path: `${base}.pad_positions.json` },
    { kind: 'rules', label: 'Generated Rules', path: `${base}.kicad_dru` },
    { kind: 'render', label: 'Board Render', path: join(renderDir, 'pipeline-render.svg') },
    { kind: 'render', label: 'Top Copper', path: join(renderDir, 'pcb-top.svg') },
    { kind: 'render', label: 'Bottom Copper', path: join(renderDir, 'pcb-bottom.svg') },
    { kind: 'render', label: 'All Layers', path: join(renderDir, 'pcb-all-layers.svg') },
    { kind: 'render', label: '3D Top', path: join(renderDir, 'pcb-3d-top.png') },
    { kind: 'render', label: '3D Bottom', path: join(renderDir, 'pcb-3d-bottom.png') },
    { kind: 'render', label: '3D Model', path: join(renderDir, `${session.design.slug}.glb`) },
    { kind: 'render', label: '3D Model', path: join(renderDir, 'renders.glb') },
    { kind: 'drc', label: 'Rendered DRC JSON', path: join(renderDir, 'drc-results.json') },
    { kind: 'routing', label: 'Rendered Router Failures', path: join(renderDir, 'router-failures.json') },
    { kind: 'progress', label: 'Pipeline Progress', path: join(renderDir, 'pipeline-progress.json') },
    { kind: 'enclosure', label: 'Enclosure OpenSCAD', path: join(renderDir, 'enclosure.scad') },
    { kind: 'enclosure', label: 'Enclosure SVG', path: join(renderDir, 'enclosure.svg') },
    { kind: 'enclosure', label: 'TurboCase PCB', path: join(renderDir, 'enclosure.turbocase.kicad_pcb') },
  ];
  for (const artifact of candidates) recordArtifact(session, artifact);
  const schematicDir = join(renderDir, 'schematics');
  try {
    for (const name of readdirSync(schematicDir)) {
      if (name.endsWith('.svg')) {
        recordArtifact(session, { kind: 'schematic', label: `Schematic ${name.replace(/\.svg$/, '')}`, path: join(schematicDir, name) });
      }
    }
  } catch {}
}

function runPipeline(session) {
  if (!session.design?.main || !existsSync(session.design.main)) {
    throw new Error('generate design before running the pipeline');
  }
  const output = join(session.design.dir, `${session.design.slug}.kicad_pcb`);
  const configuredPipeline = process.env.BOARD_BUILDER_PIPELINE_BIN;
  const useConfiguredPipeline = configuredPipeline && existsSync(configuredPipeline);
  const args = useConfiguredPipeline
    ? [session.design.main, output, '--rounds', '1', '--max-iters', '500']
    : ['run', '-p', 'pcb-pipeline', '--bin', 'pipeline', '--', session.design.main, output, '--rounds', '1', '--max-iters', '500'];
  const cmd = useConfiguredPipeline ? configuredPipeline : 'cargo';
  const proc = spawn(cmd, args, { cwd: repoRoot, stdio: ['ignore', 'pipe', 'pipe'] });
  session.pipeline = { status: 'running', output, startedAt: new Date().toISOString(), exitCode: null };
  updateSession(session, { phase: 'pipeline', status: 'running' });
  appendSessionLog(session, 'pipeline', `${cmd} ${args.join(' ')}`);
  const onData = (source) => (chunk) => {
    const text = chunk.toString();
    for (const line of text.split(/\r?\n/).filter(Boolean)) {
      appendSessionLog(session, source, line.slice(0, 1000));
    }
  };
  proc.stdout.on('data', onData('pipeline'));
  proc.stderr.on('data', onData('pipeline'));
  proc.on('exit', (code) => {
    session.pipeline.status = code === 0 ? 'done' : 'failed';
    session.pipeline.exitCode = code;
    session.pipeline.completedAt = new Date().toISOString();
    ensureDerivedArtifacts(session);
    session.pipelineStale = false;
    updateSession(session, { phase: 'pipeline', status: session.pipeline.status });
    appendSessionLog(session, 'pipeline', `exited with code ${code}`);
  });
}

function autoBuildSession(session) {
  if (!session.intent) return;
  if (session.pipeline?.status === 'running') return;
  try {
    appendSessionLog(session, 'builder', 'auto-generating TOML from intent');
    compileDesign(session);
    appendSessionLog(session, 'builder', 'auto-running pipeline');
    runPipeline(session);
  } catch (err) {
    updateSession(session, { phase: 'error', status: 'failed' });
    appendSessionLog(session, 'builder', `auto-build failed: ${err.message}`);
  }
}

function safeRead(path, maxBytes = 512_000) {
  try {
    const data = readFileSync(path);
    return data.subarray(0, maxBytes).toString('utf8');
  } catch {
    return '';
  }
}

function walk(root, onFile, options = {}) {
  const skipNames = new Set(options.skipNames || []);
  const maxDepth = options.maxDepth ?? 12;
  function visit(path, depth) {
    let st;
    try {
      st = statSync(path);
    } catch {
      return;
    }
    if (st.isDirectory()) {
      const name = basename(path);
      if (skipNames.has(name) || depth > maxDepth) return;
      let entries = [];
      try {
        entries = readdirSync(path);
      } catch {
        return;
      }
      for (const entry of entries) visit(join(path, entry), depth + 1);
      return;
    }
    if (st.isFile()) onFile(path);
  }
  visit(root, 0);
}

function kicadRoots() {
  return [
    '/usr/share/kicad',
    join(homedir(), '.local/share/kicad'),
    '/var/lib/flatpak/app/org.kicad.KiCad/current/active/files/share/kicad',
    join(repoRoot, 'hardware'),
  ];
}

function parseSymbolFile(path) {
  const text = safeRead(path, 1_500_000);
  if (!text) return [];
  const lib = basename(path, '.kicad_sym');
  const out = [];
  for (const match of text.matchAll(/\(symbol\s+"([^"]+)"/g)) {
    const name = match[1];
    if (!name || name.includes('_0_') || name.includes('_1_')) continue;
    const haystack = `${lib} ${name}`.toLowerCase();
    out.push({
      type: 'symbol',
      id: `${lib}:${name}`,
      lib,
      name,
      path,
      haystack,
      words: wordsFor(haystack),
    });
  }
  return out;
}

function parseFootprintFile(path, lib) {
  const text = safeRead(path);
  const name = basename(path, '.kicad_mod');
  const desc = text.match(/\(descr\s+"([^"]*)"/)?.[1] || '';
  const tags = text.match(/\(tags\s+"([^"]*)"/)?.[1] || '';
  const padCount = (text.match(/\(pad\s+/g) || []).length;
  const has3d = text.includes('(model ');
  const points = [];
  for (const match of text.matchAll(/\(fp_line\s+\(start\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\)\s+\(end\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)/g)) {
    points.push([Number(match[1]), Number(match[2])], [Number(match[3]), Number(match[4])]);
  }
  for (const match of text.matchAll(/\(fp_rect\s+\(start\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)\)\s+\(end\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)/g)) {
    points.push([Number(match[1]), Number(match[2])], [Number(match[3]), Number(match[4])]);
  }
  for (const match of text.matchAll(/\(pad\s+(?:"[^"]*"|[^\s)]+)[\s\S]*?\(at\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)[^)]*\)[\s\S]*?\(size\s+(-?\d+(?:\.\d+)?)\s+(-?\d+(?:\.\d+)?)/g)) {
    const x = Number(match[1]);
    const y = Number(match[2]);
    const w = Number(match[3]) / 2;
    const h = Number(match[4]) / 2;
    points.push([x - w, y - h], [x + w, y + h]);
  }
  let dimensions = null;
  if (points.length) {
    const xs = points.map((p) => p[0]);
    const ys = points.map((p) => p[1]);
    dimensions = {
      width: Number((Math.max(...xs) - Math.min(...xs)).toFixed(3)),
      height: Number((Math.max(...ys) - Math.min(...ys)).toFixed(3)),
    };
  }
  const haystack = `${lib} ${name} ${desc} ${tags}`.toLowerCase();
  return {
    type: 'footprint',
    id: `${lib}:${name}`,
    lib,
    name,
    description: desc,
    tags,
    path,
    padCount,
    has3d,
    dimensions,
    haystack,
    words: wordsFor(haystack),
  };
}

function wordsFor(text) {
  return new Set(String(text).toLowerCase().split(/[^a-z0-9]+/).filter(Boolean));
}

function buildComponentIndex() {
  const symbols = [];
  const footprints = [];
  const errors = [];
  for (const root of kicadRoots()) {
    try {
      if (!statSync(root).isDirectory()) continue;
    } catch {
      continue;
    }
    walk(
      root,
      (path) => {
        if (path.endsWith('.kicad_sym')) {
          try {
            symbols.push(...parseSymbolFile(path));
          } catch (err) {
            errors.push(`${path}: ${err.message}`);
          }
          return;
        }
        if (path.endsWith('.kicad_mod') && dirname(path).endsWith('.pretty')) {
          try {
            footprints.push(parseFootprintFile(path, basename(dirname(path), '.pretty')));
          } catch (err) {
            errors.push(`${path}: ${err.message}`);
          }
        }
      },
      { skipNames: ['node_modules', 'target', 'dist', '.git', '.tools', 'kicad-git', '.board-builder'] },
    );
  }
  const byId = (items) => [...new Map(items.map((item) => [item.id, item])).values()];
  componentIndex.symbols = byId(symbols).sort((a, b) => a.id.localeCompare(b.id));
  componentIndex.footprints = byId(footprints).sort((a, b) => a.id.localeCompare(b.id));
  componentIndex.errors = errors.slice(0, 100);
  componentIndex.ready = true;
  componentIndex.completedAt = Date.now();
  console.error(
    `component resolver: indexed ${componentIndex.symbols.length} symbols and ${componentIndex.footprints.length} footprints`,
  );
}

function searchComponents({ q = '', type = 'all', limit = 30 }) {
  const terms = String(q).trim().toLowerCase().split(/\s+/).filter(Boolean);
  const pools = [];
  if (type === 'all' || type === 'symbol') pools.push(...componentIndex.symbols);
  if (type === 'all' || type === 'footprint') pools.push(...componentIndex.footprints);
  const scored = [];
  for (const item of pools) {
    let score = 0;
    for (const term of terms) {
      const words = item.words || new Set();
      if (item.id.toLowerCase() === term) score += 50;
      if (words.has(term)) score += term.length === 1 ? 18 : 12;
      if (item.name.toLowerCase().startsWith(term)) score += 20;
      if (item.lib.toLowerCase().includes(term)) score += 8;
      if (item.haystack.includes(term)) score += 5;
      else score -= 20;
    }
    if (!terms.length || score > -10) scored.push([score, item]);
  }
  return scored
    .sort((a, b) => b[0] - a[0] || a[1].id.localeCompare(b[1].id))
    .slice(0, Number(limit) || 30)
    .map(([score, item]) => ({ score, ...item, haystack: undefined, words: undefined }));
}

class CodexAppServer {
  constructor() {
    this.proc = null;
    this.ws = null;
    this.ready = false;
    this.error = null;
    this.nextId = 1;
    this.pending = new Map();
    this.turnBuffers = new Map();
  }

  async start() {
    if (this.proc) return;
    this.proc = spawn('codex', ['app-server', '--listen', codexUrl], {
      cwd: repoRoot,
      stdio: ['ignore', 'pipe', 'pipe'],
    });
    this.proc.stdout.on('data', (chunk) => process.stderr.write(chunk));
    this.proc.stderr.on('data', (chunk) => process.stderr.write(chunk));
    this.proc.on('exit', (code, signal) => {
      this.ready = false;
      this.error = `codex app-server exited: ${code ?? signal}`;
      this.ws?.close?.();
      this.ws = null;
      this.proc = null;
    });
    await this.waitForHealth();
    await this.connect();
  }

  async waitForHealth() {
    const deadline = Date.now() + 10_000;
    while (Date.now() < deadline) {
      try {
        const response = await fetch(`http://${host}:${codexPort}/readyz`);
        if (response.ok) return;
      } catch {}
      await new Promise((resolveWait) => setTimeout(resolveWait, 150));
    }
    throw new Error('timed out waiting for codex app-server');
  }

  connect() {
    return new Promise((resolveConnect, reject) => {
      const ws = new WebSocket(codexUrl);
      const timeout = setTimeout(() => reject(new Error('timed out connecting to codex app-server')), 8_000);
      ws.onopen = async () => {
        try {
          this.ws = ws;
          ws.onmessage = (event) => this.handleMessage(event.data);
          ws.onclose = () => {
            this.ready = false;
            this.ws = null;
          };
          await this.request('initialize', {
            clientInfo: { name: 'kvm-board-builder', title: 'KVM Board Builder', version: '0.1.0' },
            capabilities: { experimentalApi: true },
          });
          this.ready = true;
          clearTimeout(timeout);
          resolveConnect();
        } catch (err) {
          clearTimeout(timeout);
          reject(err);
        }
      };
      ws.onerror = () => {
        this.error = 'websocket error';
      };
    });
  }

  handleMessage(data) {
    let msg;
    try {
      msg = JSON.parse(data.toString());
    } catch {
      return;
    }
    if (msg.id && this.pending.has(msg.id)) {
      const { resolve: resolvePending, reject } = this.pending.get(msg.id);
      this.pending.delete(msg.id);
      if (msg.error) reject(new Error(msg.error.message || JSON.stringify(msg.error)));
      else resolvePending(msg.result);
      return;
    }
    if (msg.method === 'item/agentMessage/delta') {
      const { threadId, turnId, delta } = msg.params;
      const key = `${threadId}:${turnId}`;
      const prev = this.turnBuffers.get(key) || '';
      this.turnBuffers.set(key, prev + delta);
      for (const session of sessions.values()) {
        if (session.codexThreadId === threadId) {
          session.agentText = this.turnBuffers.get(key);
          session.activeAssistantTurnId = turnId;
          let message = session.conversation?.find((item) => item.role === 'assistant' && item.turnId === turnId);
          if (!message) {
            session.conversation ||= [];
            message = { role: 'assistant', text: '', at: new Date().toISOString(), turnId };
            session.conversation.push(message);
          }
          message.text = session.agentText;
          updateSession(session, { phase: 'agent', status: 'running' });
          pushEvent(session.id, 'agent-delta', { delta, text: session.agentText });
        }
      }
      return;
    }
    if (msg.method === 'turn/completed') {
      const { threadId, turn } = msg.params;
      for (const session of sessions.values()) {
        if (session.codexThreadId !== threadId) continue;
        const key = `${threadId}:${turn.id}`;
        const text = this.turnBuffers.get(key) || session.agentText || '';
        session.agentText = text;
        let message = session.conversation?.find((item) => item.role === 'assistant' && item.turnId === turn.id);
        if (!message) {
          session.conversation ||= [];
          message = { role: 'assistant', text: '', at: new Date().toISOString(), turnId: turn.id };
          session.conversation.push(message);
        }
        message.text = text;
        message.completedAt = new Date().toISOString();
        const parsed = parseJsonFromText(text);
        if (parsed) {
          session.intent = parsed;
          writeFileSync(join(session.dir, 'intent.json'), JSON.stringify(parsed, null, 2));
          if (session.design) session.designStale = true;
          if (session.pipeline) session.pipelineStale = true;
        }
        session.activeAssistantTurnId = null;
        updateSession(session, {
          phase: parsed ? 'intent' : 'agent-complete',
          status: turn.status === 'failed' ? 'failed' : 'ready',
        });
        appendSessionLog(session, 'codex', turn.status === 'failed' ? 'turn failed' : 'turn completed');
        if (parsed && turn.status !== 'failed') {
          queueMicrotask(() => autoBuildSession(session));
        }
      }
    }
  }

  request(method, params) {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
      throw new Error('codex app-server websocket is not connected');
    }
    const id = this.nextId++;
    return new Promise((resolvePending, reject) => {
      this.pending.set(id, { resolve: resolvePending, reject });
      this.ws.send(JSON.stringify({ id, method, params }));
      setTimeout(() => {
        if (!this.pending.has(id)) return;
        this.pending.delete(id);
        reject(new Error(`${method} timed out`));
      }, 120_000);
    });
  }

  async startThread(session) {
    await this.start();
    const res = await this.request('thread/start', {
      cwd: session.dir,
      approvalPolicy: 'never',
      sandbox: 'workspace-write',
      serviceName: 'kvm-board-builder',
      sessionStartSource: 'startup',
      ephemeral: false,
      experimentalRawEvents: false,
      persistExtendedHistory: true,
      developerInstructions: [
        'You are helping prototype a prompt-to-PCB board builder.',
        'Do not edit files. Return only the requested structured board intent JSON.',
        'Assume KiCad symbols and footprints are resolved by the local component resolver.',
        'Prefer simple, manufacturable two-layer boards unless the prompt clearly requires more.',
      ].join('\n'),
    });
    session.codexThreadId = res.thread.id;
    updateSession(session, { phase: 'thread', status: 'running' });
    return res.thread.id;
  }

  async sendIntentTurn(session, prompt, options = {}) {
    let threadId = session.codexThreadId || (await this.startThread(session));
    const resolverHint = searchComponents({ q: prompt, type: 'all', limit: 16 }).map((item) => item.id);
    session.conversation ||= [];
    if (options.followUp) {
      session.conversation.push({ role: 'user', text: prompt, at: new Date().toISOString() });
      session.agentText = '';
      session.activeAssistantTurnId = null;
      if (session.design) session.designStale = true;
      if (session.pipeline) session.pipelineStale = true;
    }
    const inputText = [
      options.followUp
        ? 'Revise the existing board intent JSON based on this follow-up. Preserve unchanged requirements.'
        : 'Convert this request into board intent JSON.',
      '',
      options.followUp && session.intent ? `Current board intent:\n${JSON.stringify(session.intent)}` : '',
      options.followUp && session.design ? `Current generated design slug: ${session.design.slug}` : '',
      '',
      `User request:\n${prompt}`,
      '',
      `Useful KiCad resolver hits:\n${resolverHint.join('\n') || '(index still warming)'}`,
      '',
      'Return compact JSON matching the schema. Do not include markdown fences.',
    ].join('\n');
    const startTurn = (activeThreadId) =>
      this.request('turn/start', {
        threadId: activeThreadId,
        input: [{ type: 'text', text: inputText, text_elements: [] }],
        outputSchema: boardIntentSchema,
        cwd: session.dir,
        approvalPolicy: 'never',
        sandboxPolicy: {
          type: 'workspaceWrite',
          writableRoots: [session.dir],
          readOnlyAccess: { type: 'restricted', includePlatformDefaults: true, readableRoots: [repoRoot] },
          networkAccess: false,
          excludeTmpdirEnvVar: false,
          excludeSlashTmp: false,
        },
      });
    try {
      await startTurn(threadId);
    } catch (err) {
      if (!/thread not found/i.test(err.message || '')) throw err;
      appendSessionLog(session, 'codex', 'saved app-server thread was gone; starting a fresh thread');
      session.codexThreadId = null;
      threadId = await this.startThread(session);
      await startTurn(threadId);
    }
    updateSession(session, { phase: 'agent', status: 'running' });
  }

  stop() {
    try {
      this.ws?.close?.();
    } catch {}
    if (this.proc) this.proc.kill('SIGTERM');
  }
}

function parseJsonFromText(text) {
  const trimmed = text.trim().replace(/^```json\s*/i, '').replace(/```$/i, '').trim();
  try {
    return JSON.parse(trimmed);
  } catch {}
  const start = trimmed.indexOf('{');
  const end = trimmed.lastIndexOf('}');
  if (start >= 0 && end > start) {
    try {
      return JSON.parse(trimmed.slice(start, end + 1));
    } catch {}
  }
  return null;
}

function sessionArtifactPath(session, artifactIndex) {
  const artifact = session.artifacts?.[artifactIndex];
  if (!artifact?.path) return null;
  const path = isAbsolute(artifact.path) ? resolve(artifact.path) : resolve(session.dir, artifact.path);
  if (!isInsideRoot(path, session.dir)) return null;
  return path;
}

function serveFile(res, path) {
  if (!existsSync(path)) {
    return json(res, 404, { error: 'artifact not found' });
  }
  res.writeHead(200, {
    'content-type': contentTypeFor(path),
    'access-control-allow-origin': '*',
    'cache-control': 'no-cache',
  });
  createReadStream(path).pipe(res);
  return null;
}

const boardIntentSchema = {
  type: 'object',
  additionalProperties: false,
  required: ['slug', 'name', 'summary', 'board', 'functional_blocks', 'interfaces', 'power', 'mechanical', 'kicad_queries', 'assumptions'],
  properties: {
    slug: { type: 'string' },
    name: { type: 'string' },
    summary: { type: 'string' },
    board: {
      type: 'object',
      additionalProperties: false,
      required: ['width_mm', 'height_mm', 'layers'],
      properties: {
        width_mm: { type: 'number' },
        height_mm: { type: 'number' },
        layers: { type: 'integer' },
      },
    },
    functional_blocks: { type: 'array', items: { type: 'string' } },
    interfaces: { type: 'array', items: { type: 'string' } },
    power: { type: 'array', items: { type: 'string' } },
    mechanical: { type: 'array', items: { type: 'string' } },
    kicad_queries: { type: 'array', items: { type: 'string' } },
    assumptions: { type: 'array', items: { type: 'string' } },
  },
};

const codex = new CodexAppServer();
loadSessions();

const server = createServer(async (req, res) => {
  if (req.method === 'OPTIONS') return json(res, 204, {});
  const url = new URL(req.url || '/', `http://${req.headers.host || `${host}:${port}`}`);

  try {
    if (req.method === 'GET' && url.pathname === '/api/health') {
      return json(res, 200, {
        ok: true,
        repoRoot,
        stateRoot,
        codex: { ready: codex.ready, url: codexUrl, error: codex.error },
        resolver: {
          ready: componentIndex.ready,
          symbols: componentIndex.symbols.length,
          footprints: componentIndex.footprints.length,
          errors: componentIndex.errors,
        },
      });
    }

    if (req.method === 'GET' && url.pathname === '/api/components') {
      return json(res, 200, {
        ready: componentIndex.ready,
        results: searchComponents({
          q: url.searchParams.get('q') || '',
          type: url.searchParams.get('type') || 'all',
          limit: Number(url.searchParams.get('limit') || 40),
        }),
      });
    }

    if (req.method === 'POST' && url.pathname === '/api/sessions') {
      const body = await readBody(req);
      const prompt = String(body.prompt || '').trim();
      if (!prompt) return json(res, 400, { error: 'prompt is required' });
      const session = makeSession(prompt);
      appendSessionLog(session, 'builder', 'session created');
      codex.sendIntentTurn(session, prompt).catch((err) => {
        updateSession(session, { phase: 'error', status: 'failed' });
        appendSessionLog(session, 'codex', err.message);
      });
      return json(res, 201, publicSession(session));
    }

    if (req.method === 'GET' && url.pathname === '/api/sessions') {
      const items = [...sessions.values()]
        .sort((a, b) => String(b.updatedAt || '').localeCompare(String(a.updatedAt || '')))
        .slice(0, 40)
        .map((session) => ({
          id: session.id,
          prompt: session.prompt,
          phase: session.phase,
          status: session.status,
          updatedAt: session.updatedAt,
          design: session.design,
          pipeline: session.pipeline,
          artifactCount: session.artifacts?.length || 0,
        }));
      return json(res, 200, { sessions: items });
    }

    const sessionMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)$/);
    if (req.method === 'GET' && sessionMatch) {
      const session = sessions.get(sessionMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      return json(res, 200, publicSession(session));
    }

    const artifactMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)\/artifacts\/(\d+)$/);
    if (req.method === 'GET' && artifactMatch) {
      const session = sessions.get(artifactMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      const artifactPath = sessionArtifactPath(session, Number(artifactMatch[2]));
      if (!artifactPath) return json(res, 404, { error: 'artifact not found' });
      return serveFile(res, artifactPath);
    }

    const messageMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)\/message$/);
    if (req.method === 'POST' && messageMatch) {
      const session = sessions.get(messageMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      if (session.status === 'running' && session.phase === 'agent') {
        return json(res, 409, { error: 'agent turn already running' });
      }
      if (session.pipeline?.status === 'running') {
        return json(res, 409, { error: 'pipeline is still running' });
      }
      const body = await readBody(req);
      const message = String(body.message || '').trim();
      if (!message) return json(res, 400, { error: 'message is required' });
      codex.sendIntentTurn(session, message, { followUp: true }).catch((err) => {
        updateSession(session, { phase: 'error', status: 'failed' });
        appendSessionLog(session, 'codex', err.message);
      });
      updateSession(session, { phase: 'agent', status: 'running' });
      appendSessionLog(session, 'user', message);
      return json(res, 202, publicSession(session));
    }

    const designMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)\/design$/);
    if (req.method === 'POST' && designMatch) {
      const session = sessions.get(designMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      const design = compileDesign(session);
      return json(res, 200, { design: session.design, artifacts: publicSession(session).artifacts, board: design.board });
    }

    const pipelineMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)\/pipeline$/);
    if (req.method === 'POST' && pipelineMatch) {
      const session = sessions.get(pipelineMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      if (session.pipeline?.status === 'running') return json(res, 409, { error: 'pipeline already running' });
      runPipeline(session);
      return json(res, 202, { pipeline: session.pipeline });
    }

    const eventMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)\/events$/);
    if (req.method === 'GET' && eventMatch) {
      const session = sessions.get(eventMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      res.writeHead(200, {
        'content-type': 'text/event-stream; charset=utf-8',
        'cache-control': 'no-cache',
        connection: 'keep-alive',
        'access-control-allow-origin': '*',
      });
      let clients = clientsBySession.get(session.id);
      if (!clients) {
        clients = new Set();
        clientsBySession.set(session.id, clients);
      }
      clients.add(res);
      res.write(`event: status\ndata: ${JSON.stringify(publicSession(session))}\n\n`);
      req.on('close', () => clients.delete(res));
      return;
    }

    if (req.method === 'POST' && url.pathname === '/api/codex/start') {
      await codex.start();
      return json(res, 200, { ready: codex.ready, url: codexUrl });
    }

    return json(res, 404, { error: 'not found' });
  } catch (err) {
    return json(res, 500, { error: err.message });
  }
});

server.listen(port, host, () => {
  console.error(`board-builder daemon listening on http://${host}:${port}`);
  buildComponentIndex();
  codex.start().catch((err) => {
    codex.error = err.message;
    console.error(`codex app-server unavailable: ${err.message}`);
  });
});

for (const signal of ['SIGINT', 'SIGTERM']) {
  process.on(signal, () => {
    codex.stop();
    server.close(() => process.exit(0));
    setTimeout(() => process.exit(0), 1000).unref();
  });
}

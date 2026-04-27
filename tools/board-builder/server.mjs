#!/usr/bin/env node
import { createServer } from 'node:http';
import { spawn } from 'node:child_process';
import { createReadStream, existsSync, mkdirSync, readFileSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import { basename, dirname, extname, isAbsolute, join, relative, resolve } from 'node:path';
import { homedir } from 'node:os';
import { randomUUID } from 'node:crypto';
import { compileDesign, mountingToml, topLevelToml } from './templates.mjs';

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

let lcscCache = null;

function loadLcscCache() {
  if (lcscCache) return lcscCache;
  lcscCache = {};
  const path = join(repoRoot, 'site', 'src', 'data', 'lcsc-cache.json');
  try {
    lcscCache = JSON.parse(readFileSync(path, 'utf8'));
  } catch {}
  return lcscCache;
}

function stripTomlValue(value) {
  const trimmed = String(value || '').trim().replace(/\s+#.*$/, '');
  if (/^".*"$/.test(trimmed)) return trimmed.slice(1, -1).replace(/\\"/g, '"');
  if (/^'.*'$/.test(trimmed)) return trimmed.slice(1, -1);
  if (/^\d+(\.\d+)?$/.test(trimmed)) return Number(trimmed);
  if (trimmed === 'true') return true;
  if (trimmed === 'false') return false;
  return trimmed;
}

function parseComponentBlocks(tomlText) {
  const components = [];
  const blockRe = /\[\[component\]\]([\s\S]*?)(?=\n\[\[|\n\[|$)/g;
  let match;
  while ((match = blockRe.exec(tomlText))) {
    const component = {};
    for (const line of match[1].split(/\r?\n/)) {
      const kv = line.match(/^\s*([A-Za-z0-9_-]+)\s*=\s*(.+?)\s*$/);
      if (!kv) continue;
      component[kv[1]] = stripTomlValue(kv[2]);
    }
    if (component.ref) components.push(component);
  }
  return components.sort((a, b) => String(a.ref).localeCompare(String(b.ref), undefined, { numeric: true }));
}

function readArtifactJson(session, artifact) {
  if (!artifact) return null;
  const path = sessionArtifactPath(session, session.artifacts.findIndex((item) => item.path === artifact.path));
  if (!path) return null;
  try {
    return JSON.parse(readFileSync(path, 'utf8'));
  } catch {
    return null;
  }
}

function readArtifactText(session, artifact) {
  if (!artifact) return '';
  const path = sessionArtifactPath(session, session.artifacts.findIndex((item) => item.path === artifact.path));
  if (!path) return '';
  try {
    return readFileSync(path, 'utf8');
  } catch {
    return '';
  }
}

function summarizeDrc(raw) {
  if (!raw) {
    return {
      shorts: 0,
      unconnected: 0,
      parity: 0,
      total_violations: 0,
      by_type: [],
    };
  }
  const violations = Array.isArray(raw.violations) ? raw.violations : [];
  const unconnected = Array.isArray(raw.unconnected_items) ? raw.unconnected_items : [];
  const parity = Array.isArray(raw.schematic_parity) ? raw.schematic_parity : [];
  const typeCounts = new Map();
  let shorts = 0;
  for (const violation of violations) {
    const type = String(violation.type || 'unknown');
    const description = String(violation.description || type);
    const severity = String(violation.severity || 'warning');
    if (/short|copper.*short|net.*short/i.test(type) || /short/i.test(description)) shorts++;
    const entry = typeCounts.get(type);
    if (entry) entry.count++;
    else typeCounts.set(type, { description, severity, count: 1 });
  }
  return {
    shorts,
    unconnected: unconnected.length,
    parity: parity.length,
    total_violations: violations.length,
    by_type: [...typeCounts.entries()]
      .map(([type, entry]) => ({ type, ...entry }))
      .sort((a, b) => b.count - a.count),
    date: raw.date,
  };
}

function categoryForComponent(component) {
  const ref = String(component.ref || '');
  const footprint = String(component.footprint || '').toLowerCase();
  const symbol = String(component.symbol || '').toLowerCase();
  if (/^R/.test(ref)) return 'Resistor';
  if (/^C/.test(ref)) return 'Capacitor';
  if (/^D/.test(ref)) return symbol.includes('led') ? 'LED' : 'Diode';
  if (/^U/.test(ref)) return 'IC';
  if (/^Q/.test(ref)) return 'Transistor';
  if (/^J|^K/.test(ref) || footprint.includes('connector') || symbol.includes('connector')) return 'Connector';
  if (/^MH/.test(ref) || footprint.includes('mountinghole')) return 'Mechanical';
  return 'Component';
}

function packageForFootprint(footprint) {
  const text = String(footprint || '');
  const metric = text.match(/([A-Z]+_)?(0[2468]0[235]|1206|1210|2012Metric|1608Metric|3216Metric|3225Metric)/i);
  if (metric) return metric[0].replace(/^(R_|C_)/i, '');
  const last = text.split(':').pop() || text;
  return last.replace(/_/g, ' ');
}

function suggestedMpn(component) {
  if (component.mpn) return String(component.mpn);
  const footprint = String(component.footprint || '');
  if (/HRO_TYPE-C-31-M-12|TYPE-C-31-M-12/i.test(footprint)) return 'TYPE-C-31-M-12';
  return '';
}

function lcscEntryFor(component, mpn) {
  const cache = loadLcscCache();
  const keys = [
    mpn,
    component.mpn,
    component.value,
    String(component.footprint || '').split(/[/:]/).pop(),
  ].filter(Boolean).map((item) => String(item).trim());
  for (const key of keys) {
    if (cache[key] && !cache[key].miss) return cache[key];
  }
  return null;
}

function supplierLinks(search, cached) {
  const q = encodeURIComponent(search || '');
  const links = [];
  if (cached?.lcsc) {
    links.push({ label: `LCSC ${cached.lcsc}`, url: `https://www.lcsc.com/product-detail/${cached.lcsc}.html`, exact: true });
  } else if (q) {
    links.push({ label: 'Search LCSC', url: `https://www.lcsc.com/search?q=${q}`, exact: false });
  }
  if (q) {
    links.push({ label: 'Digi-Key', url: `https://www.digikey.com/en/products?keywords=${q}`, exact: false });
    links.push({ label: 'Mouser', url: `https://www.mouser.com/c/?q=${q}`, exact: false });
  }
  return links;
}

function buildBomRows(components) {
  const grouped = new Map();
  for (const component of components) {
    const mpn = suggestedMpn(component);
    const category = categoryForComponent(component);
    const pkg = packageForFootprint(component.footprint);
    const search = [mpn, component.value, pkg].filter(Boolean).join(' ');
    const key = [mpn || component.value || category, component.footprint || pkg].join('|');
    const cached = lcscEntryFor(component, mpn);
    let row = grouped.get(key);
    if (!row) {
      row = {
        ref: '',
        refs: [],
        qty: 0,
        mpn: mpn || '',
        value: component.value || '',
        category: cached?.category || category,
        description: component.value || component.symbol || category,
        footprint: component.footprint || '',
        package: cached?.package || pkg,
        symbol: component.symbol || '',
        mfr: cached?.mfr || '',
        unit_price_usd: cached?.headline_price_usd,
        stock_qty: cached?.stock,
        stock: cached?.stock == null ? 'unknown' : cached.stock === 0 ? 'oos' : cached.stock < 1000 ? 'low' : 'in',
        jlc_basic: cached?.is_basic,
        jlc_preferred: cached?.is_preferred,
        live_pricing_at: cached?.fetched_at,
        links: supplierLinks(search, cached),
      };
      grouped.set(key, row);
    }
    row.refs.push(component.ref);
    row.qty++;
    row.ref = row.refs.join(', ');
  }
  return [...grouped.values()].sort((a, b) => a.refs[0].localeCompare(b.refs[0], undefined, { numeric: true }));
}

function generatedProjectForSession(session) {
  const publicArtifacts = publicSession(session).artifacts;
  const board = session.design?.board || {};
  const intentBoard = session.intent?.board || {};
  const circuitArtifact = publicArtifacts.find((artifact) => artifact.exists && artifact.kind === 'circuit' && artifact.name?.endsWith('.toml'));
  const components = parseComponentBlocks(readArtifactText(session, circuitArtifact));
  const bom = buildBomRows(components);
  const drcArtifact = publicArtifacts.find((artifact) => artifact.exists && artifact.kind === 'drc' && artifact.name === 'drc-results.json')
    || publicArtifacts.find((artifact) => artifact.exists && artifact.kind === 'drc');
  const drc = summarizeDrc(readArtifactJson(session, drcArtifact));
  const slug = board.slug || session.intent?.slug || session.id;
  const width = board.width || intentBoard.width_mm;
  const height = board.height || intentBoard.height_mm;
  const layers = board.layers || intentBoard.layers;
  const glb = publicArtifacts.find((artifact) => artifact.exists && artifact.name?.endsWith('.glb'));
  const top = publicArtifacts.find((artifact) => artifact.exists && artifact.name === 'pcb-top.svg');
  const bottom = publicArtifacts.find((artifact) => artifact.exists && artifact.name === 'pcb-bottom.svg');
  const all = publicArtifacts.find((artifact) => artifact.exists && ['pipeline-render.svg', 'pcb-all-layers.svg'].includes(artifact.name));
  const caseScad = publicArtifacts.find((artifact) => artifact.exists && artifact.name?.endsWith('.scad'));
  const caseSvg = publicArtifacts.find((artifact) => artifact.exists && artifact.name === 'enclosure.svg')
    || publicArtifacts.find((artifact) => artifact.exists && artifact.name?.endsWith('.svg') && artifact.kind === 'enclosure');
  const schematicArtifacts = publicArtifacts.filter((artifact) => artifact.exists && artifact.kind === 'schematic');
  const features = [
    ...(session.intent?.functional_blocks || []).map((item, index) => ({ id: `block-${index}`, title: item, description: 'Functional block requested by the board intent.' })),
    ...(session.intent?.interfaces || []).map((item, index) => ({ id: `interface-${index}`, title: item, description: 'External interface that needs placement, routing, and mechanical access.' })),
    ...(session.intent?.power || []).map((item, index) => ({ id: `power-${index}`, title: item, description: 'Power path or rail requirement from the generated design.' })),
  ];
  const totalCost = bom.reduce((sum, row) => sum + (Number(row.unit_price_usd) || 0) * row.qty, 0);
  const project = {
    slug,
    code: `GEN-${slug}`,
    name: board.name || session.intent?.name || slug,
    tagline: board.description || session.intent?.summary || session.prompt || '',
    status: drc.total_violations || drc.unconnected || drc.parity ? 'designed-with-drc' : (session.pipeline?.status === 'done' ? 'designed' : 'concept'),
    generated_by: session.intent?.designgraph ? 'Codex app-server + DesignGraph' : 'Builder template + DesignGraph',
    spec: [
      width && height ? { key: 'Board', code: 'XY', value: `${width} x ${height} mm` } : null,
      layers ? { key: 'Layers', code: 'L', value: `${layers} layer` } : null,
      { key: 'Pipeline', code: 'PIPE', value: session.pipeline?.status || session.status || 'not run' },
      { key: 'Components', code: 'BOM', value: `${bom.length} rows / ${bom.reduce((sum, row) => sum + row.qty, 0)} placements` },
      totalCost > 0 ? { key: 'Known BOM', code: 'COST', value: `$${totalCost.toFixed(2)} / unit`, note: 'Only rows matched to the local LCSC cache are priced.' } : null,
      { key: 'DRC', code: 'DRC', value: `${drc.shorts} shorts / ${drc.unconnected} unconnected / ${drc.total_violations} violations` },
      board.cartouche ? { key: 'Cartouche', code: 'ID', value: 'included' } : null,
      board.includeMounting ? { key: 'Mounting', code: 'MH', value: 'included' } : null,
    ].filter(Boolean),
    feature: features,
    bom,
    drc,
    wiring: {
      notes: schematicArtifacts.length ? 'Generated KiCad schematic sheets from the DesignGraph export.' : 'No schematic SVG artifact has been emitted yet.',
      sheets: schematicArtifacts.map((artifact) => ({ name: artifact.label || artifact.name, src: artifact.url })),
    },
    mech: {
      notes: 'Generated artifacts from the local pipeline. Review DRC before fabrication.',
      dimensions_mm: width && height ? [width, height] : null,
      layers: layers || null,
      glb: glb?.url,
      pcb_top: top?.url,
      pcb_bottom: bottom?.url,
      copper_layers: all?.url,
      enclosure: caseScad || caseSvg ? {
        generator: 'TurboCase',
        scad: caseScad?.url,
        svg: caseSvg?.url,
      } : null,
    },
    artifacts: publicArtifacts.map((artifact) => ({
      kind: artifact.kind,
      label: artifact.label,
      name: artifact.name,
      url: artifact.url,
      size: artifact.size,
    })),
    status_done: [
      session.intent ? { text: 'Intent parsed into a board-level DesignGraph request.' } : null,
      session.design ? { text: 'DesignGraph TOML generated.' } : null,
      session.pipeline?.status === 'done' ? { text: 'KiCad project, renders, and validation artifacts generated.' } : null,
    ].filter(Boolean),
    status_todo: [
      drc.total_violations || drc.unconnected || drc.parity ? { text: 'Resolve DRC, unconnected, and schematic parity items before fabrication.' } : null,
      bom.some((row) => !row.mpn && row.links?.length) ? { text: 'Choose exact manufacturer part numbers for generic passive and commodity rows.' } : null,
      !glb ? { text: 'Emit a GLB render for default mechanical review.' } : null,
    ].filter(Boolean),
  };
  try {
    const manifestPath = join(session.dir, 'project.json');
    writeFileSync(manifestPath, JSON.stringify(project, null, 2));
    recordArtifact(session, { kind: 'project', label: 'Generated Project Manifest', path: manifestPath });
  } catch {}
  return project;
}

function buildPreviewArtifact(project, publicArtifacts) {
  const byName = (names) => publicArtifacts.find((artifact) => artifact.exists && names.includes(artifact.name));
  const bySuffix = (suffix) => publicArtifacts.find((artifact) => artifact.exists && artifact.name?.endsWith(suffix));
  return byName(['pcb-3d-top.png'])
    || byName(['pipeline-render.svg', 'pcb-top.svg'])
    || bySuffix('.glb')
    || project.artifacts?.find((artifact) => artifact.kind === 'schematic');
}

function buildSummaryForSession(session) {
  const project = generatedProjectForSession(session);
  const publicArtifacts = publicSession(session).artifacts;
  const preview = buildPreviewArtifact(project, publicArtifacts);
  const parts = project.bom.reduce((sum, row) => sum + row.qty, 0);
  const cost = project.bom.reduce((sum, row) => sum + (Number(row.unit_price_usd) || 0) * row.qty, 0);
  return {
    id: session.id,
    slug: project.slug,
    route: `/builds/review?id=${encodeURIComponent(session.id)}`,
    prompt: session.prompt,
    name: project.name,
    tagline: project.tagline,
    status: project.status,
    phase: session.phase,
    sessionStatus: session.status,
    updatedAt: session.updatedAt,
    createdAt: session.createdAt,
    pipeline: session.pipeline,
    generated_by: project.generated_by,
    preview: preview ? {
      kind: preview.kind,
      name: preview.name,
      label: preview.label,
      url: preview.url,
    } : null,
    counts: {
      bom_rows: project.bom.length,
      parts,
      artifacts: publicArtifacts.filter((artifact) => artifact.exists).length,
      schematics: project.wiring?.sheets?.length || 0,
    },
    cost_usd: cost || null,
    drc: project.drc,
    dimensions_mm: project.mech?.dimensions_mm,
    layers: project.mech?.layers,
  };
}

function sessionByBuildKey(key) {
  if (sessions.has(key)) return sessions.get(key);
  return [...sessions.values()]
    .filter((session) => session.design?.slug === key || session.intent?.slug === key)
    .sort((a, b) => String(b.updatedAt || '').localeCompare(String(a.updatedAt || '')))[0] || null;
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
    writeGeneratedDesign(session, compileDesign(session));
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
        'Do not edit files. Return only the requested structured board intent JSON plus generated DesignGraph TOML strings.',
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
        ? 'Revise the existing board intent JSON and generated DesignGraph TOML based on this follow-up. Preserve unchanged requirements.'
        : 'Convert this request into board intent JSON and generated DesignGraph TOML.',
      '',
      options.followUp && session.intent ? `Current board intent:\n${JSON.stringify(session.intent)}` : '',
      options.followUp && session.design ? `Current generated design slug: ${session.design.slug}` : '',
      '',
      `User request:\n${prompt}`,
      '',
      `Useful KiCad resolver hits:\n${resolverHint.join('\n') || '(index still warming)'}`,
      '',
      [
        'DesignGraph TOML requirements:',
        '- designgraph.circuit_toml must be one subcircuit TOML file containing [subcircuit], [ports], [[component]], and [[net]] tables.',
        '- designgraph.constraints_toml must contain placement constraints for edge connectors when useful; use refs like gen.J1.',
        '- Do not include top-level [board] or [imports] in circuit_toml; the builder writes main.toml.',
        '- Every [[net]].pins entry must be a real component pin in REF.PIN form; never put a net name such as GND in the pins array.',
        '- USB-C boards should be at least 45mm x 28mm unless the user explicitly asks for a smaller board.',
        '- Prefer actual visible components for the requested circuit function, not a generic demo circuit.',
        '- Use KiCad footprint identifiers from the resolver hits when possible.',
      ].join('\n'),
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
  required: ['slug', 'name', 'summary', 'board', 'functional_blocks', 'interfaces', 'power', 'mechanical', 'kicad_queries', 'assumptions', 'designgraph'],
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
    designgraph: {
      type: 'object',
      additionalProperties: false,
      required: ['circuit_toml', 'constraints_toml'],
      properties: {
        circuit_toml: { type: 'string' },
        constraints_toml: { type: 'string' },
      },
    },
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

    if (req.method === 'GET' && url.pathname === '/api/builds') {
      const limit = Math.max(1, Math.min(200, Number(url.searchParams.get('limit') || 100)));
      const items = [...sessions.values()]
        .filter((session) => session.design || session.intent || session.pipeline)
        .sort((a, b) => String(b.updatedAt || '').localeCompare(String(a.updatedAt || '')))
        .slice(0, limit)
        .map((session) => buildSummaryForSession(session));
      return json(res, 200, { builds: items });
    }

    const buildMatch = url.pathname.match(/^\/api\/builds\/([^/]+)$/);
    if (req.method === 'GET' && buildMatch) {
      const session = sessionByBuildKey(decodeURIComponent(buildMatch[1]));
      if (!session) return json(res, 404, { error: 'build not found' });
      return json(res, 200, {
        build: buildSummaryForSession(session),
        session: publicSession(session),
        project: generatedProjectForSession(session),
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

    const projectMatch = url.pathname.match(/^\/api\/sessions\/([^/]+)\/project$/);
    if (req.method === 'GET' && projectMatch) {
      const session = sessions.get(projectMatch[1]);
      if (!session) return json(res, 404, { error: 'session not found' });
      return json(res, 200, generatedProjectForSession(session));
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
      writeGeneratedDesign(session, design);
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

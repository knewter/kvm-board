import { parse as parseToml } from 'smol-toml';

// Vite glob: ?raw returns string; eager so this all happens at build time.
const tomlFiles = import.meta.glob('../projects/*.toml', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
const mdxFiles = import.meta.glob('../projects/*.mdx', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
const csvFiles = import.meta.glob('../projects/*.csv', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
const placementFiles = import.meta.glob('../projects/*-placement.json', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
const drcFiles = import.meta.glob('../projects/*-drc.json', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
const netsFiles = import.meta.glob('../projects/*-nets.json', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
// Edge connector constraints — read straight from the hardware design tree so
// edits to constraints.toml flow into the site automatically.
const edgeConstraintsFiles = import.meta.glob('../../../hardware/design/*/constraints.toml', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;
// kvm-board's constraints live at hardware/constraints.toml (legacy layout
// predates the per-slug design dirs). Pull it in as a special case.
const kvmBoardConstraints = import.meta.glob('../../../hardware/constraints.toml', { query: '?raw', import: 'default', eager: true }) as Record<string, string>;

// Live LCSC/JLCPCB pricing cache (populated by scripts/fetch_lcsc_pricing.py)
interface LcscCacheEntry {
  lcsc?: string;
  mfr?: string;
  package?: string;
  category?: string;
  stock?: number;
  is_basic?: boolean;
  is_preferred?: boolean;
  headline_price_usd?: number;
  tiers?: { qty_from: number | null; qty_to: number | null; price_usd: number | null }[];
  fetched_at?: string;
  miss?: boolean;
}
let lcscCache: Record<string, LcscCacheEntry> = {};
try {
  // Optional — site builds fine without it. Loader falls back to TOML/CSV prices.
  // eslint-disable-next-line @typescript-eslint/no-require-imports
  const cacheMod = import.meta.glob('../data/lcsc-cache.json', { eager: true }) as Record<string, { default: Record<string, LcscCacheEntry> }>;
  for (const v of Object.values(cacheMod)) {
    lcscCache = v.default;
  }
} catch { /* no cache yet */ }
export function getLcscEntry(mpn: string | undefined): LcscCacheEntry | undefined {
  if (!mpn) return undefined;
  return lcscCache[mpn];
}

const slugFromPath = (p: string) => p.split('/').pop()!.replace(/\.[^.]+$/, '');

export type ProjectStatus = 'concept' | 'designed' | 'fab' | 'built';

export interface SpecRow {
  key: string;
  code?: string;
  value: string;
  note?: string;
}

export interface FeatureCard {
  id: string;
  title: string;
  description: string;
}

export type StockStatus = 'in' | 'low' | 'oos' | 'unknown';

export interface BomRow {
  ref: string;
  mpn: string;
  qty: number;
  category?: string;
  description?: string;
  mouser?: string;
  digikey?: string;
  lcsc?: string;
  datasheet?: string;
  unit_price_usd?: number;
  stock?: StockStatus;
  stock_qty?: number;
  jlc_basic?: boolean;
  jlc_preferred?: boolean;
  live_pricing_at?: string;
}

export function stockBadgeClass(s: StockStatus | undefined): string {
  switch (s) {
    case 'in':  return 'text-success border-success/40 bg-success/10';
    case 'low': return 'text-warning border-warning/40 bg-warning/10';
    case 'oos': return 'text-error border-error/40 bg-error/10';
    default:    return 'opacity-40 border-base-300';
  }
}

export function stockBadgeLabel(s: StockStatus | undefined): string {
  switch (s) {
    case 'in':  return 'In stock';
    case 'low': return 'Low';
    case 'oos': return 'Out';
    default:    return '—';
  }
}

export interface WiringSheet {
  name: string;
  /** Filename stem under /schematics/ (kvm-board legacy path). */
  file?: string;
  /** Full URL or path to the SVG (preferred for per-project schematic dirs). */
  src?: string;
}

export interface Wiring {
  notes?: string;
  sheets: WiringSheet[];
}

export interface XrayLayer {
  id: string;
  label: string;
  file: string;
  default?: boolean;
  color?: string;
  locked?: boolean;
}

export interface Enclosure {
  generator?: string;         // e.g. TurboCase
  scad?: string;              // generated OpenSCAD artifact
  svg?: string;               // generated 2D case-outline preview
  prepared_pcb?: string;      // derived PCB with TurboCase annotations
  margin_mm?: number;        // outward offset from PCB outline
  height_mm?: number;        // total enclosure height
  pcb_thickness_mm?: number; // PCB thickness for visual scale
  mount_inset_mm?: number;   // distance from corner to mounting standoff center
  mount_dia_mm?: number;     // mounting standoff outer diameter
  hole_dia_mm?: number;      // mounting hole through-bore
  notes?: string;
}

export interface Mech {
  notes?: string;
  pcb_top?: string;
  pcb_bottom?: string;
  copper_layers?: string;
  glb?: string;
  dimensions_mm?: [number, number];
  layers?: number;
  xray?: XrayLayer[];
  enclosure?: Enclosure;
}

export interface ComponentPlacement {
  x: number;
  y: number;
  rot: number;
  w: number;
  h: number;
  value?: string;
  footprint?: string;
}

export interface Placement {
  board: { width: number; height: number; x_min: number; y_min: number; x_max: number; y_max: number };
  components: Record<string, ComponentPlacement>;
}

export interface InstructionStep {
  text: string;
  image?: string;
  caption?: string;
}

export interface InstructionPhase {
  phase: string;
  steps: (string | InstructionStep)[];
  tools?: string[];
  photos?: string[];
  video?: string;       // mp4 URL or YouTube watch/embed URL
  prereqs?: string[];   // text labels for prior phase outputs / required state
}

export interface StatusItem {
  text: string;
}

export interface Project {
  slug: string;
  code: string;
  name: string;
  tagline: string;
  status: ProjectStatus;
  description_mdx?: string;
  description_html?: string;
  repo?: string;
  hero?: { hero_image?: string; glb?: string };
  architecture?: { diagram?: string; mermaid?: string };
  spec: SpecRow[];
  feature: FeatureCard[];
  bom: BomRow[];
  wiring?: Wiring;
  mech?: Mech;
  instructions: InstructionPhase[];
  status_done: StatusItem[];
  status_todo: StatusItem[];
  placement?: Placement;
  drc?: DrcSummary;
  nets?: Record<string, string[]>;
  edges?: EdgeConstraint[];
}

export interface EdgeConstraint {
  ref: string;          // designgraph reference (e.g. "pd.J1")
  side: 'top' | 'bottom' | 'left' | 'right';
  align?: 'pcb_edge_marker' | 'flush' | 'inset' | 'center';
  rotation?: number;
  label?: string;
}

export interface DrcViolationGroup {
  type: string;
  description: string;
  severity: string;
  count: number;
}

export interface DrcSummary {
  shorts: number;
  unconnected: number;
  parity: number;
  total_violations: number;
  by_type: DrcViolationGroup[];
  date?: string;
}

function normalize(raw: any, slug: string): Project {
  return {
    slug: raw.slug ?? slug,
    code: raw.code ?? '',
    name: raw.name ?? slug,
    tagline: raw.tagline ?? '',
    status: raw.status ?? 'concept',
    description_mdx: raw.description_mdx,
    repo: raw.repo,
    hero: raw.hero,
    architecture: raw.architecture,
    spec: raw.spec ?? [],
    feature: raw.feature ?? [],
    bom: raw.bom ?? [],
    wiring: raw.wiring,
    mech: raw.mech,
    instructions: raw.instructions ?? [],
    status_done: raw.status_done ?? [],
    status_todo: raw.status_todo ?? [],
  };
}

const slugToToml = new Map<string, string>();
for (const [p, content] of Object.entries(tomlFiles)) {
  if (p.endsWith('.toml')) slugToToml.set(slugFromPath(p), content);
}
const mdxByName = new Map<string, string>();
for (const [p, content] of Object.entries(mdxFiles)) {
  mdxByName.set(slugFromPath(p) + '.mdx', content);
}
const csvBySlug = new Map<string, string>();
for (const [p, content] of Object.entries(csvFiles)) {
  // <slug>-bom.csv → <slug>
  const file = p.split('/').pop()!;
  const m = file.match(/^(.+)-bom\.csv$/);
  if (m) csvBySlug.set(m[1], content);
}

export function listProjectSlugs(): string[] {
  return [...slugToToml.keys()].sort();
}

export function loadProject(slug: string): Project {
  const tomlText = slugToToml.get(slug);
  if (!tomlText) throw new Error(`Project not found: ${slug}`);
  const raw = parseToml(tomlText) as any;
  const project = normalize(raw, slug);

  if (project.description_mdx) {
    const mdx = mdxByName.get(project.description_mdx);
    if (mdx) project.description_html = mdx;
  }

  // Auto-load BOM from sibling CSV if BOM not provided in TOML
  if (project.bom.length === 0) {
    const csv = csvBySlug.get(slug);
    if (csv) project.bom = parseBomCsv(csv);
  }

  // Auto-load placement.json (extracted from .kicad_pcb by extract_placement.py)
  for (const [p, content] of Object.entries(placementFiles)) {
    if (p.endsWith(`/${slug}-placement.json`)) {
      try { project.placement = JSON.parse(content); } catch {}
      break;
    }
  }

  // Auto-load drc-results.json (KiCad CLI DRC export)
  for (const [p, content] of Object.entries(drcFiles)) {
    if (p.endsWith(`/${slug}-drc.json`)) {
      try {
        const raw = JSON.parse(content);
        project.drc = summarizeDrc(raw);
      } catch {}
      break;
    }
  }

  // Auto-load <slug>-nets.json (built by scripts/build_net_membership.py)
  for (const [p, content] of Object.entries(netsFiles)) {
    if (p.endsWith(`/${slug}-nets.json`)) {
      try {
        project.nets = JSON.parse(content) as Record<string, string[]>;
      } catch {}
      break;
    }
  }

  // Auto-load edge connector constraints from hardware/design/<slug>/constraints.toml.
  // The slug here matches the design dir name. The file may also live as
  // <slug>/main.toml's edges, but constraints.toml is canonical.
  for (const [p, content] of Object.entries(edgeConstraintsFiles)) {
    if (p.endsWith(`/${slug}/constraints.toml`)) {
      try {
        const raw = parseToml(content) as Record<string, unknown>;
        const edges = (raw.edges as EdgeConstraint[] | undefined) ?? [];
        if (edges.length) project.edges = edges;
      } catch {}
      break;
    }
  }
  // Special-case kvm-board: its constraints live at hardware/constraints.toml.
  if (slug === 'kvm-board' && !project.edges) {
    for (const content of Object.values(kvmBoardConstraints)) {
      try {
        const raw = parseToml(content) as Record<string, unknown>;
        const edges = (raw.edges as EdgeConstraint[] | undefined) ?? [];
        if (edges.length) project.edges = edges;
      } catch {}
    }
  }
  return project;
}

function summarizeDrc(raw: any): DrcSummary {
  const violations: any[] = raw.violations ?? [];
  const unconnected: any[] = raw.unconnected_items ?? [];
  const parity: any[] = raw.schematic_parity ?? [];

  // KiCad encodes shorts as a violation type 'short' or similar; not all
  // versions report it the same way. Treat any violation whose type or
  // description mentions "short" as a short.
  let shorts = 0;
  const typeCounts = new Map<string, { description: string; severity: string; count: number }>();
  for (const v of violations) {
    const t = (v.type ?? 'unknown') as string;
    const desc = (v.description ?? t) as string;
    const sev = (v.severity ?? 'warning') as string;
    if (/short|copper.*short|net.*short/i.test(t) || /short/i.test(desc)) shorts++;
    const entry = typeCounts.get(t);
    if (entry) entry.count++;
    else typeCounts.set(t, { description: desc, severity: sev, count: 1 });
  }
  const by_type: DrcViolationGroup[] = [...typeCounts.entries()]
    .map(([type, v]) => ({ type, description: v.description, severity: v.severity, count: v.count }))
    .sort((a, b) => b.count - a.count);

  return {
    shorts,
    unconnected: unconnected.length,
    parity: parity.length,
    total_violations: violations.length,
    by_type,
    date: raw.date,
  };
}

export function listProjects(): Project[] {
  return listProjectSlugs().map(loadProject);
}

function parseCsvLine(line: string): string[] {
  const out: string[] = [];
  let cur = '';
  let inQuotes = false;
  for (let i = 0; i < line.length; i++) {
    const c = line[i];
    if (c === '"') {
      if (inQuotes && line[i + 1] === '"') { cur += '"'; i++; }
      else inQuotes = !inQuotes;
    } else if (c === ',' && !inQuotes) {
      out.push(cur); cur = '';
    } else {
      cur += c;
    }
  }
  out.push(cur);
  return out;
}

function parseBomCsv(text: string): BomRow[] {
  const lines = text.split(/\r?\n/).filter((l) => l.trim());
  if (lines.length < 2) return [];
  const headers = parseCsvLine(lines[0]).map((h) => h.trim().toLowerCase());

  const idx = (...names: string[]) => {
    for (const n of names) {
      const i = headers.indexOf(n.toLowerCase());
      if (i !== -1) return i;
    }
    return -1;
  };

  const refIdx = idx('reference', 'designator', 'refs', 'ref');
  const valIdx = idx('value', 'comment');
  const qtyIdx = idx('quantity', 'qty');
  const mpnIdx = idx('mpn', 'manufacturer part number', 'part number');
  const fpIdx = idx('footprint', 'package');
  const descIdx = idx('description', 'comment');
  const lcscIdx = idx('lcsc', 'lcsc part #', 'lcsc part#', 'lcsc part number', 'lcsc#');
  const dsIdx = idx('datasheet');
  const priceIdx = idx('unit price (usd)', 'unit price', 'price');
  const catIdx = idx('category');
  const stockIdx = idx('stock', 'stock_status', 'stock status');
  const stockQtyIdx = idx('stock_qty', 'stock qty', 'available');

  const rows: BomRow[] = [];
  for (let li = 1; li < lines.length; li++) {
    const c = parseCsvLine(lines[li]);
    if (c.length < 2) continue;
    const ref = refIdx !== -1 ? c[refIdx] : '';
    const mpn = (mpnIdx !== -1 ? c[mpnIdx] : '') || (valIdx !== -1 ? c[valIdx] : '');
    const qtyStr = qtyIdx !== -1 ? c[qtyIdx] : '1';
    const qty = parseInt(qtyStr, 10) || 1;
    const desc = descIdx !== -1 ? c[descIdx] : (valIdx !== -1 ? c[valIdx] : '');
    const fp = fpIdx !== -1 ? c[fpIdx] : undefined;
    const lcscRaw = lcscIdx !== -1 ? c[lcscIdx].trim() : '';
    const dsRaw = dsIdx !== -1 ? c[dsIdx].trim() : '';
    const priceRaw = priceIdx !== -1 ? c[priceIdx].trim() : '';
    const cat = catIdx !== -1 ? c[catIdx] : (fp ?? undefined);

    const stockRaw = stockIdx !== -1 ? c[stockIdx].trim().toLowerCase() : '';
    const stockQtyRaw = stockQtyIdx !== -1 ? c[stockQtyIdx].trim() : '';
    let stock: StockStatus | undefined;
    if (stockRaw === 'in' || stockRaw === 'in_stock' || stockRaw === 'in stock') stock = 'in';
    else if (stockRaw === 'low') stock = 'low';
    else if (stockRaw === 'oos' || stockRaw === 'out' || stockRaw === 'out_of_stock' || stockRaw === '0') stock = 'oos';
    else if (stockRaw === 'unknown') stock = 'unknown';
    const stockQty = stockQtyRaw ? parseInt(stockQtyRaw, 10) : undefined;
    if (!stock && Number.isFinite(stockQty)) {
      stock = (stockQty as number) === 0 ? 'oos' : (stockQty as number) < 100 ? 'low' : 'in';
    }

    const cached = getLcscEntry(mpn.trim());
    let livePrice = priceRaw ? parseFloat(priceRaw) : undefined;
    let liveStock = stock;
    let liveStockQty = Number.isFinite(stockQty) ? (stockQty as number) : undefined;
    if (cached && !cached.miss) {
      // Live JLC pricing wins over CSV (the CSV is hand-authored, JLC is authoritative).
      if (cached.headline_price_usd != null) {
        livePrice = cached.headline_price_usd;
      }
      if (cached.stock != null) {
        liveStockQty = cached.stock;
        if (cached.stock === 0) liveStock = 'oos';
        else if (cached.stock < 1000) liveStock = 'low';
        else liveStock = 'in';
      }
    }

    rows.push({
      ref: ref.replace(/^"|"$/g, ''),
      mpn: mpn.trim(),
      qty,
      category: cat?.trim() || undefined,
      description: desc.trim() || undefined,
      lcsc: lcscRaw ? `https://www.lcsc.com/search?q=${encodeURIComponent(lcscRaw)}` : undefined,
      datasheet: dsRaw || undefined,
      unit_price_usd: livePrice,
      stock: liveStock,
      stock_qty: liveStockQty,
      jlc_basic: cached?.is_basic,
      jlc_preferred: cached?.is_preferred,
      live_pricing_at: cached?.fetched_at,
    });
  }
  return rows;
}

export function statusBadgeClass(status: ProjectStatus): string {
  switch (status) {
    case 'concept':
      return 'opacity-40 border-base-300';
    case 'designed':
      return 'text-primary border-primary';
    case 'fab':
      return 'text-warning border-warning';
    case 'built':
      return 'text-success border-success';
  }
}

export interface PartUsage {
  project_slug: string;
  project_code: string;
  project_name: string;
  refs: string;
  qty: number;
}

export interface PinoutPin {
  n: number;
  name: string;
  kind?: string;
  note?: string;
}
export interface Pinout {
  name: string;
  package?: string;
  description?: string;
  pins: { left: PinoutPin[]; right: PinoutPin[] };
  voltage_table?: Record<string, string>[];
}

const pinoutModules = import.meta.glob<{ default: Pinout }>('../pinouts/*.json', { eager: true });
const pinoutsByMpn = new Map<string, Pinout>();
for (const [path, mod] of Object.entries(pinoutModules)) {
  const mpn = path.split('/').pop()!.replace(/\.json$/, '');
  pinoutsByMpn.set(mpn, mod.default);
}

export function getPinout(mpn: string): Pinout | undefined {
  return pinoutsByMpn.get(mpn);
}

export function listPinoutMpns(): string[] {
  return [...pinoutsByMpn.keys()];
}

export interface PartIndexRow {
  mpn: string;
  description: string;
  category?: string;
  total_qty: number;
  unit_price_usd?: number;
  datasheet?: string;
  lcsc?: string;
  used_in: PartUsage[];
  has_pinout?: boolean;
}

export function buildPartIndex(): PartIndexRow[] {
  const projects = listProjects();
  const byMpn = new Map<string, PartIndexRow>();
  for (const p of projects) {
    for (const row of p.bom) {
      const key = (row.mpn || row.description || '').trim();
      if (!key) continue;
      let entry = byMpn.get(key);
      if (!entry) {
        entry = {
          mpn: row.mpn,
          description: row.description ?? '',
          category: row.category,
          total_qty: 0,
          unit_price_usd: row.unit_price_usd,
          datasheet: row.datasheet,
          lcsc: row.lcsc,
          used_in: [],
          has_pinout: pinoutsByMpn.has(row.mpn),
        };
        byMpn.set(key, entry);
      }
      entry.total_qty += row.qty;
      entry.used_in.push({
        project_slug: p.slug,
        project_code: p.code,
        project_name: p.name,
        refs: row.ref,
        qty: row.qty,
      });
    }
  }
  return [...byMpn.values()].sort((a, b) => b.total_qty - a.total_qty);
}

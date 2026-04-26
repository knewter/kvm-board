# Blueprint.am Companion Site — Design Spec

Date: 2026-04-26
Status: Approved (verbal, this session)

## Goal

Turn the kvm-board project site into a multi-project showcase modeled on
[blueprint.am](https://blueprint.am). Long-term: a full Blueprint clone where users
prompt an LLM and get back a complete hardware design (BOM, wiring, mech,
instructions). Near-term: structured per-project pages, fed by hand-authored
TOML files that Josh generates with Claude locally. Once a few example projects
exist, the same data shape feeds the eventual prompt-to-design pipeline and the
site can be opened to public submissions.

## Non-goals (explicit)

- No live distributor pricing in this PR.
- No prompt input / LLM generation in this PR.
- No mechanical CAD output in this PR.
- The existing `/` route stays untouched; project routes are added in parallel.

## Architecture

### Project data file

One TOML per project under `site/src/projects/<slug>.toml`. Long-form prose
lives alongside as `<slug>.mdx` and is referenced by filename. The TOML schema:

```toml
slug = "kvm-board"
code = "KV-00"
name = "KVM Board"
tagline = "Remote keyboard, video, and mouse control over IP."
status = "designed"   # concept | designed | fab | built
description_mdx = "kvm-board.mdx"

[hero]
hero_image = "/pcb/pcb-hero.png"
glb = "/pcb/kvm-board.glb"

[[spec]]
key = "Compositor"
code = "MV-01"
value = "Milk-V Duo S"
note = "RISC-V SG2000, runs KVMD daemon"

[[bom]]
ref = "U1"
mpn = "TC358743XBG"
qty = 1
category = "Video"
description = "HDMI 1.4 → MIPI CSI-2"
mouser = ""
digikey = ""
datasheet = ""

[wiring]
sheets = [
  { name = "Power Supply", file = "power-supply" },
]

[mech]
pcb_top = "/pcb/pcb-3d-top.png"
pcb_bottom = "/pcb/pcb-3d-bottom.png"
copper_layers = "/pcb/pcb-copper.svg"
dimensions_mm = [120, 92]
layers = 4

[[instructions]]
phase = "Order PCBs"
steps = ["Send gerbers to JLCPCB"]
tools = []
```

This format is what Claude generates in the "fake it locally" workflow.

### Routes

- `/` — unchanged, current kvm-board landing page.
- `/projects` — index listing all projects as cards (code, name, tagline, status).
- `/projects/[slug]` — Astro dynamic route. Reads `<slug>.toml`, renders one
  long page with anchored sections matching Blueprint's tabs:
  INFO → BOM → WIRING → MECH → INSTRUCTIONS. Sticky in-page nav strip at top.
  Empty sections show "Not yet populated for this project."
- `/blueprint-roadmap` — feature catalog as a checklist, grouped by Blueprint
  area, with status pills (done / in-progress / todo) and links to live
  implementations on `/projects/kvm-board#bom` etc. when present.

Sections rather than real tabs because tabs hide content from search and feel
app-y; sections fit the existing doc-style aesthetic and the `* * *` divider
pattern already used on `/`.

### File layout

```
site/src/
  projects/
    kvm-board.toml
    kvm-board.mdx
  pages/
    projects/
      index.astro
      [slug].astro
    blueprint-roadmap.astro
  components/
    project/
      InfoSection.astro
      BomSection.astro
      WiringSection.astro
      MechSection.astro
      InstructionsSection.astro
      SectionNav.astro
  lib/
    projects.ts           # loader + types, used by both /projects routes
```

### Data loading

`lib/projects.ts` exports `loadProject(slug)` and `listProjects()`. TOML parsing
via the `smol-toml` dependency (zero-deps, ESM, works in Astro's Node build).
Validation is light (TS interface + runtime presence checks for required
fields); fail loudly at build time on malformed data.

## Roadmap page contents

The `/blueprint-roadmap` page renders the catalog brainstormed in Section 2 of
the conversation, grouped by Blueprint area:

- INFO — overview, long-form description, key specs
- BOM — structured data, live pricing, stock, datasheets, totals, CSV, categories
- WIRING — static SVGs, pannable viewer, interactive component cards, net highlight
- MECH — renders, 3D viewer, X-ray layer toggles, placement overlay, enclosure, dimensions
- INSTRUCTIONS — assembly steps, tools, build phases, photos
- PART — cross-project component catalog
- Cross-cutting — multi-project IA, data file format, status badges, prompt-to-design, iteration UI, public submission

Each row: status pill (✅ done / ◐ partial / ☐ todo), area code (e.g. `BOM-03`),
title, one-line note, optional `→ /projects/kvm-board#bom` link.

Status reflects what kvm-board already has at PR time.

## Styling

Reuse the existing aesthetic from `site/src/pages/index.astro`:
- `* * *` dividers between sections
- `text-[0.55rem] font-bold uppercase tracking-[0.2em] opacity-40` section labels
- DaisyUI `table table-sm` for spec/BOM tables
- Border-grid card layouts for feature lists
- Status bullets: filled green square (done), half square (in progress),
  hollow square (todo) — extending the pattern from index.astro's "Project Status"

## What this PR delivers

1. `kvm-board.toml` extracted from current index hardcoded data.
2. `lib/projects.ts` loader.
3. `/projects` and `/projects/[slug]` routes.
4. Five `project/*Section.astro` components.
5. `/blueprint-roadmap` page with the full catalog.
6. `/` left untouched.

## Out of scope (for follow-up PRs, tracked on roadmap page)

- Live distributor pricing API integration
- X-ray PCB layer toggle in 3D viewer
- Pannable schematic viewer with net highlighting
- Component placement overlay (BOM ↔ board)
- Instruction authoring tooling
- Cross-project PART browser
- Prompt-to-design LLM pipeline
- Public project submission

# PCB Design Automation — Agent Instructions

## Philosophy

Treat PCB design like software engineering. The user provides aesthetic direction and functional feedback. Everything else is automated. No manual KiCad steps except reviewing renders.

## PCB Pipeline

```
gen_schematics.py          →  layout_board.py            →  route_board.py             →  kicad-cli drc  →  kicad-cli render
(circuit + constraints)       (smart placement via kipy)     (KiCadRoutingTools)
```

All steps are scripted. `mise run kicad:build` runs the full pipeline end-to-end.

- **`gen_schematics.py`** — generates all `.kicad_sch` files from Python and defines placement constraints via `kvm_constraints()`
- **`layout_board.py`** — reads constraints from `gen_schematics.kvm_constraints()`, connects to KiCad via kipy IPC, executes the full placement pipeline
- **`route_board.py`** — invokes KiCadRoutingTools on the placed `.kicad_pcb`
- **`kicad-cli drc`** — design rule check; pipeline fails fast on violations
- **`kicad-cli render`** — produces PNG render for review

## Available APIs

### kipy (KiCad IPC API) — works now
- Real-time communication with running KiCad instance via `from kipy import KiCad`
- Placement, zone creation, board outline, silkscreen text, zone refill
- Item queries, bounding boxes, footprint updates
- **Cannot** do: Specctra export/import, interactive routing, DRC

### KiCadRoutingTools — primary router
- `scripts/kicad/route_board.py` wraps KiCadRoutingTools (cloned to `.tools/KiCadRoutingTools/`)
- Install with `scripts/kicad/install_router.sh`
- Replaces Freerouting as the primary autorouter

### Freerouting (Java autorouter) — fallback
- `mise run kicad:route` — Specctra DSN/SES exchange
- Use `-mt 1` (multi-threaded optimization has bugs)
- Known issues: NullPointerExceptions on inner layer vias, ~80-85% completion typical
- Good for initial pass, hand-route remainder

### kicad-cli — validation and output
- `kicad-cli sch erc` — schematic electrical rules check
- `kicad-cli pcb drc` — PCB design rules check
- `kicad-cli pcb render` — rasterise board to PNG

## Smart Placement Rules

Placement is constraint-driven. Constraints are declared in `gen_schematics.py:kvm_constraints()` and consumed by `layout_board.py`. The available constraint types are:

1. **`c.module(name, headers, spacing, edge)`** — place dual-row module socket headers flush to an edge, spaced by module width
2. **`c.edge(ref, side, align, label)`** — place an edge connector on a board side (`top`/`bottom`/`left`/`right`); `align` controls flush/inset/pcb_edge_marker positioning; `label` becomes silkscreen text
3. **`c.group(name, refs, zone, stack, spacing)`** — place a named group of refs into a zone (`under_module:X`, `center`, `top_strip`, etc.), stacked horizontally or vertically
4. **`c.near(ref, target, max_distance)`** — place a component within `max_distance` mm of a target ref (for decoupling caps, etc.)

When implementing or modifying placement:

- **Read footprint geometry first** — use `board.get_item_bounding_box(fp)` and pad positions. NEVER guess X/Y values.
- **Rotation awareness**: after rotating 180°, pad Y offsets flip — re-verify pad positions.
- **Clearance**: ≥2mm between connector bounding boxes and nearest components.
- **Zones**: always create GND plane (In1.Cu), power plane (In2.Cu), GND pour (F.Cu, B.Cu). Call `board.refill_zones()` after zone creation.
- **Verify programmatically**: after all placement, check every pad is inside the board outline. Print violations. Never ask the user to visually verify what can be checked in code.

## Silkscreen (USGC Aesthetic)

Follow `docs/design-aesthetic.md`. Silkscreen is automatically generated from the theme config in `board_config.py`. For PCB silkscreen specifically:

- **JetBrains Mono** always
- **Uppercase** labels with letter-spacing
- **USGC part-number convention**: `KV-01 HDMI IN`, `KV-02 PWR`, etc. — labels come from `c.edge(label=...)` in `kvm_constraints()`
- **Engineering cartouche** in bottom-right: ruled box with title (kehVM), description, REV, DATE cells — populated from `BoardConfig.theme`
- Board name must be visible when modules are seated (not under socketed modules)
- Back silkscreen: board name + `KVM.DBA.WTF` + `OPEN HARDWARE`

## Board Specifications

- 100mm × 80mm, 4-layer
- F.Cu / B.Cu: Signal routing + GND pour
- In1.Cu: GND plane (solid copper pour)
- In2.Cu: +3V3 plane (dominant power rail)
- Board origin: centered on A4 page with title block offset (see `BoardConfig.origin_x` / `origin_y`)
- **Change board dimensions in `board_config.py`** — everything downstream recalculates automatically

## Key Files

- `scripts/kicad/gen_schematics.py` — generates all schematic files; `kvm_constraints()` defines all placement constraints
- `scripts/kicad/layout_board.py` — declarative placement orchestrator (kipy IPC); reads constraints, executes full pipeline
- `scripts/kicad/route_board.py` — routing via KiCadRoutingTools
- `scripts/kicad/board_config.py` — `BoardConfig` dataclass: dimensions, layer stackup, USGC silkscreen theme
- `scripts/kicad/constraints.py` — `Constraints` class: edge/group/near/module constraint types
- `scripts/kicad/placer/` — placement sub-modules: `edge.py`, `groups.py`, `near.py`, `silkscreen.py`, `verify.py`, `zones.py`
- `scripts/kicad/install_router.sh` — clones KiCadRoutingTools to `.tools/`
- `mise.toml` — task definitions including `kicad:build`, `kicad:route`, `kicad:pcbnew`, `kicad:cli`

## Iteration Pattern

1. Edit constraints in `gen_schematics.py:kvm_constraints()` or board dimensions in `board_config.py`
2. Run `mise run kicad:build` (or run `layout_board.py` directly for placement-only iteration)
3. Verify programmatically — pad positions, bounding boxes, clearances are checked by `placer/verify.py`
4. DRC must pass (`kicad-cli pcb drc`) before proceeding to render
5. Render with `kicad-cli pcb render` and show user only when confident — minimize back-and-forth

## Anti-Patterns — Do NOT

- Guess connector positions — calculate from footprint pad geometry
- Place components without checking overlap with connectors
- Create zones without filling them
- Rely on Freerouting for power nets — use copper pours
- Ask user to press B, export DSN, or do manual steps — automate it
- Show user screenshots for every small change — batch verify first
- Use Freerouting as sole routing solution — it has bugs, prepare for partial results
- Hard-code board dimensions anywhere except `board_config.py`
- Define placement logic outside of `kvm_constraints()` / the `placer/` modules

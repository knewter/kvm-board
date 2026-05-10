# PCB Design Automation — Agent Instructions

## Fast local search: QMD

This project is indexed by **QMD** (Tobi Lütke's local hybrid-search engine
— github.com/tobi/qmd). The index covers all markdown files in the repo:
specs in `docs/superpowers/specs/`, plans in `docs/superpowers/plans/`,
this `AGENTS.md`, `CLAUDE.md`, design notes, etc.

**Use it for any "where did we discuss X" or "what do we know about Y"
question** — it's faster, more accurate, and uses fewer tokens than
running `grep -r` or spawning an Explore subagent for known concepts.

```bash
# Hybrid (recommended) — keyword + vector + LLM rerank, takes ~1-2s
qmd query "router hardening pass ordering"

# Lexical only — fastest, exact-string match (BM25)
qmd search "AVDD12_FILT"

# Vector only — semantic, slower
qmd vsearch "decoupling cap placement"

# Get full context around a hit
qmd get docs/superpowers/specs/2026-05-03-router-instrumentation-design.md:50 -l 30

# Re-index after adding new docs (e.g., after committing a new spec)
qmd update
```

**When to use which:**
- Looking up a specific identifier (`HDMICN`, `pick_padstack_for_span`,
  `AVDD12_FILT`) → `qmd search`
- Concept lookup ("how do we handle BGA escape contention") → `qmd query`
- "Show me line 50 of that spec" → `qmd get path:line`

**When NOT to use it:** for live code, prefer `Read`/`Grep` since QMD
indexes markdown only by default. The router/placer source under
`crates/` is NOT indexed; use `grep` or the Explore agent for code.

## Python Rules

**ALWAYS use `uv` for Python.** Never use `pip`, `pip install`, `python -m pip`, or bare `python3`. Use:
- `uv run script.py` — run a script with dependencies
- `uv pip install <pkg>` — install into current venv
- `uv venv` — create virtualenvs
- Inline script dependencies use `# /// script` metadata (PEP 723)

## Philosophy

Treat PCB design like software engineering. The user provides aesthetic direction and functional feedback. Everything else is automated. No manual KiCad steps except reviewing renders.

## Architectural direction — v2 (today) → v3 (target)

**Today (v2):** `pcb-engine` orchestrates Phase 1-5 stages with cross-stage
feedback at outer-round boundaries (Phase 4.7). The router (`crates/router/`
— our 3D-VG + A* + PathFinder + PNS shove; *not* third-party legacy) runs
as a synchronous batch call inside each Phase 4 round. The placer reads
Feedback variants from Phase 4 and adjusts its failure-heatmap between
outer rounds. This is **round-fluid**, ahead of every OSS PCB tool surveyed
in `docs/superpowers/specs/2026-05-10-pcb-engine-vs-sota-positioning.md`,
but not net-fluid.

**Target (v3):** **Full net-fluid co-optimization** — placement, escape,
and routing run as concurrent step-callable iterators sharing the
`SpatialWorld` continuously. Router emits `RouteEvent::{NetRouted,
NetFailed, CongestionHotspot}` as it works; placer reads forces and
adjusts position mid-route; escape allocator re-runs incrementally per
dirty component. Estimated ~10× speedup at equal/better quality. Full
vision in
`docs/superpowers/specs/2026-05-10-pcb-engine-v3-full-unification-vision.md`
with a 6-step milestone plan (~6-10 weeks).

**Strategy:** continue investing in v2 quality work (Phase 4.10:
rotation-aware gradients, BB-Nesterov, HDI padstacks, PinSwap
orchestrator). The v3 refactor is **eligible for background work** —
its biggest piece (the router state-machine / threaded-step
refactor in v3.1) is independent of v2 plans and can land
incrementally without breaking v2 benches. When the user signals
go-ahead, dispatch a subagent for v3.0 (streaming placer wrapper —
lowest risk, 1 week) as the first step.

**When to escalate to v3 explicitly:** v2 plateaus on wall-time
(currently ~2-4h per kvm Phase 4.7 bench after Phase 4.9.7 speed
knobs land) OR on quality (currently capped at the kvm structural
BGA wall, fab-tier limited per
`feedback_diff_pair_n_padstack_wall.md`). Neither is the case right
now — Phase 4.10 + Phase 4.9.7 completion still has measurable
returns at v2 cost.

**Anti-pattern:** don't say "unified engine" without qualifying.
v2 is **orchestrator-unified at round granularity**, not algorithm-
unified at net granularity. Memory:
`feedback_v2_is_round_fluid_not_net_fluid.md`.

## PCB Pipeline (canonical: pure Rust, deterministic)

```
TOML → DesignGraph → Rust placer → Rust router → kicad-cli DRC → board.kicad_pcb
hardware/design/   crates/         crates/        crates/         /tmp/kvm-bench/
kehvm.toml         designgraph     placer         router          <run-id>/
```

The canonical pipeline is the **Rust pcb-pipeline binary** at
`crates/pipeline/src/bin/pipeline.rs`. It runs from TOML to a fully-routed,
DRC-validated PCB without touching any in-tree file. Run it via:

- `mise run pipeline:zero [SEED] [ROUNDS] [MAX_ITERS]` — zero-state benchmark.
  Output PCB lands in `/tmp/kvm-bench/<run-id>/board.kicad_pcb`. Structured
  result lands in `bench-results/<git_sha>-s<seed>-r<rounds>-i<iters>-<unix_ts>.json`.
  Same TOML + same code + same seed = same numbers.
- `mise run kicad:pipeline` — same binary, but writes the routed board into
  `hardware/kvm-carrier.kicad_pcb` for in-tree development.

Current real baseline: `pipeline:zero 42 1 2000` → 0 shorts / 10 unconnected /
203 vias / 201 routes in 752s on commit `d722830`.

(The previous "0/0 / 17 vias / 43 traces" baseline at `c6469c2` was a
phantom: the placeholder PCB exporter wasn't emitting `(uuid …)` per
footprint, so `embed_footprints_in_pcb` skipped every footprint and the
finalized PCB had **0 pads in the file** — KiCad's DRC reported 0
unconnected because there was nothing to be unconnected. The
post-route validator inserted vias on top of routes that connected
component centers, not real pads. Fixed in `d722830`; real baseline is
now 0S/10U with 203 real vias on real pads.)

### Rust crates

- **`crates/designgraph/`** — unified data model: TOML → DesignGraph → KiCad
  export. PyO3 bindings.
- **`crates/placer/`** — analytical placer + canonical entry point used by the
  pipeline binary.
- **`crates/router/`** — visibility-graph router with 3D A* + Pathfinder
  negotiated congestion + recursive shove with PNS-style legality + post-route
  layer-transition via validator.
- **`crates/pipeline/`** — orchestrator that runs N rounds of place→route→DRC
  with per-round feedback weighting on failed nets.

Build: `cargo build --workspace`
Test: `cargo test --workspace`
Python bindings: `cd crates/designgraph && maturin develop --features python`
(use uv-managed Python).

### Python scripts (legacy / supporting)

The Python pipeline (`scripts/kicad/fast_loop.py` etc.) predates the Rust
pipeline and is no longer the canonical entry point for benchmarks. It
remains the fastest live-feedback iteration loop for placement
experimentation. Other Python scripts:

- **`scripts/kicad/gen_schematics.py`** — generates `.kicad_sch` files from
  Python; legacy schematic generator.
- **`scripts/kicad/sync_netlist.py`** — syncs pad-to-net assignments from
  schematic to PCB (used by the Python pipelines).
- **`scripts/kicad/layout_board.py`** — file-based placer used by
  `fast_loop.py` (CPU/GPU PyTorch analytical).
- **`scripts/kicad/validate_board.py`** — programmatic DRC + overlap detection.
- **`scripts/kicad/add_cartouche.py`** — engineering cartouche on F.SilkS.
- **`scripts/kicad/sexpr.py`** + **`scripts/kicad/pcb_editor.py`** — sexpr
  parser + PCBEditor abstraction. **Always use these for KiCad-file
  manipulation.** Never write a new regex over `.kicad_pcb` / `.kicad_sch` /
  `.kicad_mod` content; see `scripts/kicad/tests/test_sexpr.py` and
  `test_pcb_editor_*.py` for the migration tests.

## Key Files

- `hardware/design/kehvm.toml` — hierarchical TOML board definition (7 subcircuits)
- `hardware/constraints.toml` — placement constraints + routing steps
- `scripts/kicad/board_config.py` — board dimensions, layer stackup, placer parameters
- `scripts/kicad/placer/analytical.py` — PyTorch analytical placer (Nesterov GD)
- `scripts/kicad/placer/silkscreen.py` — collision-aware label placement
- `scripts/kicad/program.md` — autonomous optimization loop protocol

## Board Specifications

- 102.7mm × 91.4mm, **6-layer** (NOT 4 — older notes are stale)
- Signal layers: **F.Cu, In1.Cu, B.Cu** (3 signal layers)
- Plane layers: **In2.Cu:GND, In3.Cu:+3V3, In4.Cu:+1V2** (3 planes)
- Stackup is declared in `hardware/design/kehvm.toml` `[board].stackup`
- Per-GND-pad vias drop F.Cu pads to In2.Cu (the GND plane)
- Diff-pair / high-speed signals can use any of the 3 signal layers; do
  not assume only F.Cu/B.Cu are available when reasoning about layer
  congestion or assignment

## Anti-Patterns — Do NOT

- Use `pip` or `python3` directly — always `uv run` or `uv pip`.
- Hard-code pin positions — use `_extract_pin_positions()` from symbol
  library.
- **Regex KiCad sexprs.** For any structural reading or mutation of
  `.kicad_pcb` / `.kicad_sch` / `.kicad_sym` / `.kicad_mod`, use
  `scripts/kicad/sexpr.py` + `scripts/kicad/pcb_editor.py`. Indent-fragile
  regex like `^\t\(footprint\b` will silently miss space-indented blocks;
  property nesting like `(at 0 -1.5 0)` before the footprint's own
  `(at X Y rot)` will trick "first match wins" extractors. The unit
  tests under `scripts/kicad/tests/test_sexpr.py` and
  `test_pcb_editor_*.py` document the trap classes.
- Edit `.kicad_pcb` files manually — use `PCBEditor` or routing tools.
- Skip netlist sync after schematic changes — run `sync_netlist.py`.
- Use blanket GND stitching grids — use per-pad targeted vias.
- Run routing without pre-placing GND/power vias.
- Place labels without collision checking.
- Benchmark by overwriting `hardware/kvm-carrier.kicad_pcb` in place.
  Use `mise run pipeline:zero` so each run starts from nothing and
  results don't drift across invocations.

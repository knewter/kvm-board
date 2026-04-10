# Unified Rust Pipeline with Analytical Placer — Design Spec

**Date:** 2026-04-10
**Author:** Josh + Claude
**Status:** Draft for review

## Problem

The PCB pipeline currently routes through Python orchestration (`scripts/kicad/fast_loop.py`) calling a PyTorch analytical placer (GPU, non-deterministic due to CUDA `scatter_add_`) and then a Rust router (deterministic). The placer's non-determinism produces ±10 shorts variance run-to-run, making it impossible to measure whether routing fixes help. Additionally, the Python → subprocess → Python → subprocess chain is fragile and slow (~30s for a 53-component board).

## Goal

Replace the entire Python pipeline with a unified Rust binary that does TOML → place → legalize → route → DRC → feedback. Deterministic, single-threaded, ~5s target for the full loop on a 53-component board.

**Acceptance criteria:**
- `mise run kicad:pipeline` produces a routed `.kicad_pcb` with metrics matching or beating the Python pipeline
- Byte-identical output across repeated runs (deterministic)
- All existing unit tests pass
- `real_board_test` still 40/40+
- Pipeline runtime ≤ 10s per round (place + route + DRC)

## Scope decisions

| Decision | Choice |
|---|---|
| Placer scope | Full ecosystem (core + legalization + all constraints) |
| Integration model | Unified `crates/pipeline/` binary replaces `fast_loop.py` |
| Compute target | CPU-only, single-threaded v1 (`ndarray`) |
| Migration | 4 phases: A (placer core) → B (legalization + constraints) → C (pipeline orchestration) → D (replace fast_loop.py) |

## Architecture

### Dependency graph

```
crates/pipeline/  →  crates/placer/  (new)
                  →  crates/router/  (existing)
                  →  crates/designgraph/  (existing)
```

### Placer crate (`crates/placer/`)

~1800 LOC across 8 modules:

```
crates/placer/src/
├── lib.rs           (~50 LOC)
├── optimizer.rs     (~500 LOC)  Nesterov GD loop, adaptive weights, gamma schedule
├── gradient.rs      (~400 LOC)  WL-LSE + density tent + near-constraint analytical grads
├── legalize.rs      (~300 LOC)  Push-apart overlap removal + greedy fallback
├── constraints.rs   (~200 LOC)  Edge/module/near/exclusion zone evaluation
├── netlist.rs       (~150 LOC)  Pin-comp-idx array building from DesignGraph
├── density.rs       (~150 LOC)  Tent-based density grid, overflow computation
└── config.rs        (~100 LOC)  PlacerConfig with all tuning parameters
```

**Algorithm (port of `fast_placer.py::place_fast`):**
- Nesterov Accelerated Gradient, momentum 0.9
- Analytical gradients (manual, no autograd)
- WL-LSE wirelength (log-sum-exp smooth HPWL)
- Tent-based density penalty (ePlace-style adaptive weight)
- Near-constraint penalty (distance-based soft constraint)
- Gamma schedule: start `5.0 / max(board_w, board_h)`, double every 400 iters if overflow improving
- Board boundary clamping with zero-gradient projection
- Fixed component mask
- Exclusion zones modeled as 100% density in the grid
- Iterations: `max(500, min(2000, N*30))`

**Key types:**

```rust
pub struct PlacerInput {
    pub board_width: f64,                          // mm
    pub board_height: f64,                         // mm
    pub components: Vec<Component>,                // ref, width, height, fixed
    pub netlist: Netlist,                           // net → pins (comp_idx, offset_x, offset_y)
    pub near_pairs: Vec<(usize, usize, f64)>,      // (comp_a, comp_b, max_dist_mm)
    pub module_pairs: Vec<(usize, usize, f64)>,    // (comp_a, comp_b, spacing_mm)
    pub exclusion_zones: Vec<Rect>,
    pub bga_indices: Vec<usize>,
    pub bga_radii: Vec<f64>,
    pub initial_positions: Option<Vec<(f64, f64)>>, // from previous round
    pub net_weights: Option<Vec<f64>>,              // from routing feedback
}

pub struct PlacerOutput {
    pub positions: Vec<(f64, f64)>,  // (x_mm, y_mm) per component
    pub rotations: Vec<f64>,         // degrees
    pub diagnostics: PlacerDiagnostics,
}

pub struct PlacerConfig {
    pub max_iterations: usize,    // 2000
    pub gamma_step: usize,        // 400
    pub target_density: f64,      // 0.5
    pub density_bin_size: f64,    // 1.0 mm
    pub density_weight: f64,      // 2.0
    pub near_weight: f64,         // 1.0
    pub lr_scale: f64,            // 1.0
    pub momentum: f64,            // 0.9
    pub seed: u64,                // 42
}
```

**Legalization (port of `legalize.py`):**
1. Find all overlapping pairs (AABB test)
2. Push-apart loop: compute minimum displacement vector for each pair, move both apart (or one if fixed)
3. Repeat until no overlaps or stall/iteration limit
4. Fallback: `legalize_greedy()` — iteratively find nearest free position per overlapping component
5. Boundary clamping after each push

**Constraints (port of edge.py, groups.py, near_penalty.py):**
- Edge constraints: snap connectors to board edges with configured side + offset
- Module pairs: align Y-coords, separate X by spacing
- Near-pairs: evaluated as soft gradient during optimization AND hard check during legalization
- Exclusion zones: pre-fill density grid to 100%, components repelled by gradient
- BGA escape corridors: rectangles added to exclusion zones

### Pipeline crate (`crates/pipeline/`)

~800 LOC:

```
crates/pipeline/src/
├── bin/pipeline.rs  (~200 LOC)  CLI entry
├── lib.rs           (~50 LOC)
├── orchestrate.rs   (~300 LOC)  Main loop: place → legalize → route → DRC → feedback
├── feedback.rs      (~150 LOC)  DRC → per-net weights for placer re-run
└── pcb_io.rs        (~100 LOC)  Footprint embedding, netlist sync, pad extraction
```

**Orchestration loop:**

```rust
pub fn run_pipeline(design: &mut DesignGraph, config: &PipelineConfig) -> PipelineResult {
    let placer_input = build_placer_input(design, config);
    let mut net_weights: Option<Vec<f64>> = None;
    let mut best: Option<RoundResult> = None;

    for round in 0..config.max_rounds {
        // Place
        let placement = pcb_placer::place(&placer_input, &config.placer, net_weights.as_deref());
        // Legalize
        let legalized = pcb_placer::legalize(&placement, &placer_input);
        // Apply to DesignGraph
        apply_placement(design, &legalized);
        // Route
        let routing = pcb_router::router::route_design_v2_with_debug(design, &config.router, None);
        // Export .kicad_pcb
        design.to_kicad_pcb(&config.output_path);
        // DRC (subprocess to kicad-cli)
        let drc = run_kicad_drc(&config.output_path);
        // Score + best tracking
        let score = drc.shorts * 10000 + drc.unconnected;
        if best.as_ref().map_or(true, |b| score < b.score) {
            best = Some(RoundResult { round, placement, routing, drc, score });
        }
        // Feedback
        net_weights = Some(compute_feedback(&drc, &routing));
        eprintln!("R{}: {}S {}U score={}", round, drc.shorts, drc.unconnected, score);
        if score == 0 { break; }
    }
    best.unwrap()
}
```

**CLI:**

```
pipeline <design.toml> [output.kicad_pcb]
    --rounds N           (default 3)
    --constraints FILE   (default hardware/constraints.toml)
    --max-iters N        (placer iterations, default 2000)
    --target-density F   (default 0.5)
    --seed N             (default 42)
```

### `pcb_io.rs` — Footprint embedding + pad extraction

Port from `fast_loop.py`:
- `extract_pad_positions(pcb_path)` → read `.kicad_pcb`, extract per-net pad coordinates
- `embed_footprints(design)` → write footprints into PCB
- `sync_netlist(design)` → assign pad nets from TOML (including synthetic singleton nets for bare pads)
- `add_zones(design, plane_map)` → add GND/+3V3 copper pours

**NOTE:** Several of these already exist partially in `designgraph` or `bin/route.rs`. Reuse where possible, don't duplicate.

## Testing strategy

**Unit tests per module:**
- `optimizer.rs`: converges on a 4-component test case with known optimal HPWL
- `gradient.rs`: WL-LSE gradient matches finite-difference approximation; density gradient matches grid-based check
- `legalize.rs`: push-apart resolves all overlaps on 10-component dense test
- `constraints.rs`: edge snap, near-pair penalty
- `density.rs`: grid occupancy matches manual computation
- `netlist.rs`: pin tensor building round-trips DesignGraph data

**Integration tests:**
- `tests/place_kehvm.rs`: place the actual kehvm.toml board, verify no overlaps, HPWL within 2× optimal
- `tests/pipeline_kehvm.rs`: run full pipeline on kehvm.toml, verify DRC metrics match or beat Python pipeline

**Determinism test:**
- 3 runs of `pipeline kehvm.toml /tmp/out.kicad_pcb`, assert md5-identical output

## Migration phases

### Phase A: Placer core (~1200 LOC)
- `crates/placer/`: optimizer, gradient, netlist, density, config
- Unit tests: gradient correctness, convergence on toy board
- No integration yet

### Phase B: Legalization + constraints (~500 LOC)
- `crates/placer/`: legalize, constraints
- Integration test: place + legalize kehvm.toml, no overlaps

### Phase C: Pipeline orchestration (~800 LOC)
- `crates/pipeline/`: orchestrate, feedback, pcb_io, CLI
- Integration test: full pipeline on kehvm.toml
- Compare metrics to Python pipeline

### Phase D: Replace fast_loop.py (~50 LOC config)
- `mise run kicad:pipeline` → new binary
- Verify end-to-end
- Document Python pipeline as legacy

## Out of scope

- GPU acceleration (CPU is fast enough for 53 components)
- Parallel placement (single-threaded v1)
- Autograd / automatic differentiation (analytical gradients only)
- Silkscreen label placement (can stay in Python for now, or port later)
- Congestion estimation during placement (RUDY — can add as Phase E later)
- Net crossing penalty (optimization — can add later)

## Dependencies

- `ndarray` (2D array ops for position/gradient/density computations)
- `serde` + `toml` (config parsing — already in designgraph)
- `pcb-router` (existing, for routing)
- `designgraph` (existing, for TOML parsing + KiCad export)

## References

- `scripts/kicad/placer/fast_placer.py` — production Python placer (271 LOC, port target)
- `scripts/kicad/placer/fast_grad.py` — analytical gradients (230 LOC, port target)
- `scripts/kicad/placer/legalize.py` — legalization (509 LOC, port target)
- `scripts/kicad/placer/analytical.py` — older autograd version (649 LOC, reference only)
- `scripts/kicad/fast_loop.py` — Python pipeline being replaced
- `crates/router/src/placer.rs` — existing Rust SA placer (505 LOC, reference for types)
- ePlace paper: "ePlace: Electrostatics-Based Placement" (Lu et al., 2015)

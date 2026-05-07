# PCB Engine — Phase 3 (Global Router + Feedback Loop) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Implement `pcb-global-router` — a FastRoute/PathFinder-style g-cell maze router that produces a per-net topological route plan over a coarse grid, with negotiated congestion (history-bumping rip-up/reroute). Add `GlobalRouteOverflow` and `FailureHeatmap` cost terms to the placer. Wire round-loop orchestration in `pcb-engine` so the placer can consume global-router congestion as feedback.

**Phase 3 explicitly defers detailed-router integration to Phase 4.** The spec's "wire to legacy detailed router with global-route corridors as soft guides" requires the legacy `pcb-router` crate to read `pcb-world`, which is a Phase-4 rewire. Phase 3 stops at "global routes committed to world; placer feedback wired; round loop terminates."

**Architecture:** New `pcb-global-router` crate alongside `pcb-escape` and `pcb-placer-v2`. Reads pin world positions from the world (Components + Pads with offsets, committed by Phase 1). Builds per-net Steiner-like decompositions (minimum spanning tree over pin positions for Phase 3; FLUTE deferred). Routes each tree edge through a 2D g-cell grid with PathFinder maze: cost = base + history*α + present_factor * max(0, demand - capacity). Iteratively rips up overflowed nets, bumps history, reroutes. Layer assignment is a simple post-pass picking the layer with the lowest demand at each g-cell edge.

The placer gains a `GlobalRouteOverflow` cost term that reads g-cell demand from the world and a `FailureHeatmap` term that reads the validator's per-round failure footprints. Both wire into the existing `WeightedSum` in `Phase1PlaceStage`.

The orchestrator gains a round loop: run all stages once, validate, and if non-clean, feed structured `Feedback::RespreadRegion`/`BumpHistory` back to the placer for a second round. Bounded by `max_rounds` and a monotone-progress guard.

**Tech Stack:** Same as Phases 0-2.

**Spec:** `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md` ("Workstream 4: Negotiated Congestion / Rip-Up", "Routability Cost: Placer Math and Global Router", "Stages and Transaction Model").

**Phase 2.5 baseline:** tag `pcb-engine-phase2.5` (commit `8121c537`). All prior gates must continue to pass at every Phase 3 boundary.

---

## Phase 3 Acceptance (exit gate)

- `mise run pcb-engine:phase3 42` runs end-to-end on `hardware/design/kehvm.toml` and produces a `.kicad_pcb`.
- Synthetic fixtures pass:
  - 5×5 g-cell grid with 3 nets having known optimal routes: global router converges to overflow=0 in ≤5 PathFinder iterations.
  - 5×5 grid with deliberate over-capacity (4 nets through one channel of capacity 1): global router reports overflow but doesn't loop; rip-up/reroute halts after `max_pathfinder_iters`.
- `Phase1PlaceStage` accepts `GlobalRouteOverflow` weight via `Knobs` and produces same-or-better placement with the term enabled (HPWL doesn't increase by more than 10%).
- Round loop terminates on kvm within `max_rounds=3` with either `Committed` or `HardFailure(NoMonotonicProgress)`.
- kvm smoke gate (`#[ignore]` test): global router emits per-net path plans for ≥80% of nets in dense packages and reports its overflow as a finite number.
- Phase 1.5 + Phase 2 + Phase 2.5 kvm smoke gates still pass (placer's HPWL within prior tolerance, escape allocator coverage unchanged).
- Legacy `pipeline:zero` build clean.
- Tag: `pcb-engine-phase3`.

---

## File Structure

### New crate `crates/pcb-global-router/`

```
Cargo.toml
src/
  lib.rs                 — re-exports + crate docs
  topology.rs            — NetTopology: pins → MST → tree edges
  edge_grid.rs           — GCellEdge, GCellEdgeGrid (capacity/demand/history per edge)
  pathfinder.rs          — PathFinder cost + iterative rip-up/reroute loop
  maze.rs                — A* maze router for a single tree edge
  layer_assign.rs        — pick layer per g-cell edge based on demand balance
  commit.rs              — write per-net global-route paths into SpatialWorld
  stage.rs               — Phase3GlobalRouteStage (impls StageTrait)
tests/
  topology_test.rs
  edge_grid_test.rs
  maze_test.rs           — single-net maze on a 5×5 grid
  pathfinder_test.rs     — full negotiated-congestion convergence test
  layer_assign_test.rs
  commit_test.rs
  stage_test.rs
  fixture_5x5_test.rs    — 5×5 grid + 3 nets with overflow
```

### Modifications

```
crates/pcb-world/
  src/heatmap.rs         — NEW: FailureHeatmap data type
  src/lib.rs             — re-export FailureHeatmap
  src/world.rs           — add heatmap field + accessors

crates/pcb-placer-v2/
  src/cost/global_route.rs  — NEW: GlobalRouteOverflowCost
  src/cost/failure_heatmap.rs — NEW: FailureHeatmapCost
  src/cost/mod.rs        — declare new submodules
  src/stage.rs           — add the new cost terms to WeightedSum (gated by Knobs weights)
  src/knobs.rs           — already has weight_gr and weight_heat (set defaults to >0 only when Phase 3 wired)

crates/pcb-engine/
  Cargo.toml             — add pcb-global-router dep
  src/orchestrator.rs    — round loop with bounded feedback
  src/bin/pcb-engine.rs  — extend with --phase=3

mise.toml                — add pcb-engine:phase3 task

Cargo.toml (workspace)   — add crates/pcb-global-router to members
```

### NOT modified

Legacy crates. Existing tests must remain green.

---

## Task 1: Scaffold `pcb-global-router` crate

**Files:**
- Create: `crates/pcb-global-router/{Cargo.toml,src/lib.rs}`
- Create stub modules: `topology, edge_grid, pathfinder, maze, layer_assign, commit, stage`
- Modify: workspace `Cargo.toml`

### Steps

1. `Cargo.toml`:

```toml
[package]
name = "pcb-global-router"
version = "0.1.0"
edition = "2021"
description = "FastRoute/PathFinder-style global router with negotiated congestion"

[dependencies]
pcb-world = { path = "../pcb-world" }
designgraph = { path = "../designgraph" }
serde = { version = "1", features = ["derive"] }
serde_json = "1"
thiserror = "2"
rustc-hash = "2"
ordered-float = "4"
geo = "0.28"
geo-types = "0.7"

[dev-dependencies]
tempfile = "3"
```

2. `lib.rs` with module declarations + commented-out re-exports (Phase 0 pattern).

3. Create stub modules with single-line comments.

4. Add `crates/pcb-global-router` to workspace members.

5. `cargo build --workspace` clean.

6. ONE commit: "Scaffold pcb-global-router crate".

---

## Task 2: `GCellEdge` and `GCellEdgeGrid`

The Phase 0 `GCellGrid` stores per-cell capacity/demand/history. The global router needs per-EDGE capacity (between adjacent cells in the grid), since channels run between cells, not at cells. Add a parallel structure.

**Files:**
- Replace stub: `crates/pcb-global-router/src/edge_grid.rs`
- Create: `crates/pcb-global-router/tests/edge_grid_test.rs`

### Data types

```rust
use pcb_world::ids::GCellCoord;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum EdgeDir { East, North, /* up = layer transition handled separately */ }

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct GCellEdgeId {
    pub from: GCellCoord,
    pub dir: EdgeDir,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EdgeState {
    pub capacity: u32,
    pub demand: u32,
    pub history: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct GCellEdgeGrid {
    pub width: u16,
    pub height: u16,
    pub layers: u8,
    /// East edges: indexed by [layer][y][x] — edge from (x,y) to (x+1,y) on layer.
    /// Stored as flat Vec for cache locality.
    pub east: Vec<EdgeState>,
    /// North edges: from (x,y) to (x,y+1).
    pub north: Vec<EdgeState>,
}

impl GCellEdgeGrid {
    pub fn new(width: u16, height: u16, layers: u8, capacity: u32) -> Self { ... }
    pub fn get(&self, edge: GCellEdgeId, layer: u8) -> Option<&EdgeState> { ... }
    pub fn get_mut(&mut self, edge: GCellEdgeId, layer: u8) -> Option<&mut EdgeState> { ... }
    pub fn bump_demand(&mut self, edge: GCellEdgeId, layer: u8, delta: i32) { ... }
    pub fn bump_history(&mut self, edge: GCellEdgeId, layer: u8, delta: f64) { ... }
    pub fn iter_overflowed(&self) -> impl Iterator<Item = (GCellEdgeId, u8, &EdgeState)> { ... }
}
```

### Tests

```rust
#[test]
fn edge_grid_round_trips_demand() {
    let mut g = GCellEdgeGrid::new(5, 5, 1, 4);
    let e = GCellEdgeId { from: GCellCoord { layer: 0, x: 2, y: 2 }, dir: EdgeDir::East };
    g.bump_demand(e, 0, 3);
    assert_eq!(g.get(e, 0).unwrap().demand, 3);
}

#[test]
fn edge_grid_iter_overflowed() {
    let mut g = GCellEdgeGrid::new(3, 3, 1, 1);
    let e1 = GCellEdgeId { from: GCellCoord { layer: 0, x: 0, y: 0 }, dir: EdgeDir::East };
    g.bump_demand(e1, 0, 5);  // overflow
    let v: Vec<_> = g.iter_overflowed().collect();
    assert_eq!(v.len(), 1);
}
```

Commit: "Add GCellEdgeGrid for per-edge demand/history".

---

## Task 3: `NetTopology` — pin set → spanning tree

Build a minimum-spanning-tree (MST) from pin world positions. Each MST edge becomes a pair of grid endpoints to route.

**Files:**
- Replace stub: `crates/pcb-global-router/src/topology.rs`
- Create: `crates/pcb-global-router/tests/topology_test.rs`

### Data types

```rust
use pcb_world::ids::GCellCoord;
use pcb_world::NetId;

#[derive(Debug, Clone)]
pub struct NetTopology {
    pub net: NetId,
    /// Pin g-cells (one per pin in the net).
    pub pins: Vec<GCellCoord>,
    /// MST edges: pairs of pin indices into `pins`.
    pub mst_edges: Vec<(usize, usize)>,
}

pub fn build_topology(net: NetId, pin_positions: Vec<(f64, f64, u8)>, grid_origin: (f64, f64), pitch_mm: f64) -> NetTopology;
```

`pin_positions` is `Vec<(x_world_mm, y_world_mm, layer_idx)>`. Convert to `GCellCoord`s by `((x - origin_x) / pitch).floor() as u16`. Build MST using Prim's algorithm (n² is fine for up to ~50 pins/net).

### Tests

```rust
#[test]
fn topology_two_pin_net_has_one_mst_edge() {
    let topo = build_topology(
        NetId::from_str("/A"),
        vec![(0.0, 0.0, 0), (10.0, 0.0, 0)],
        (0.0, 0.0), 1.0,
    );
    assert_eq!(topo.pins.len(), 2);
    assert_eq!(topo.mst_edges.len(), 1);
}

#[test]
fn topology_three_pin_net_has_two_mst_edges() {
    let topo = build_topology(
        NetId::from_str("/A"),
        vec![(0.0, 0.0, 0), (5.0, 0.0, 0), (10.0, 0.0, 0)],
        (0.0, 0.0), 1.0,
    );
    assert_eq!(topo.mst_edges.len(), 2);
}
```

Commit: "Add NetTopology with MST decomposition".

---

## Task 4: Maze A* router for a single tree edge

**Files:**
- Replace stub: `crates/pcb-global-router/src/maze.rs`
- Create: `crates/pcb-global-router/tests/maze_test.rs`

A* over a 2D g-cell grid (per layer). Cost function takes the edge grid + a callback for per-edge cost. Returns the path as a `Vec<GCellCoord>` from start to end (inclusive) or None if no path.

```rust
use pcb_world::ids::GCellCoord;
use crate::edge_grid::{GCellEdgeId, GCellEdgeGrid, EdgeDir};

pub fn maze_route(
    grid: &GCellEdgeGrid,
    start: GCellCoord,
    end: GCellCoord,
    edge_cost: impl Fn(GCellEdgeId, u8) -> f64,
) -> Option<Vec<GCellCoord>>;
```

Standard A* with `dist + heuristic` (manhattan), BinaryHeap, prev-map for backtrack. Tiebreak by sorted (x, y) coordinate for determinism.

### Tests

```rust
#[test]
fn maze_finds_straight_path_unobstructed() {
    let g = GCellEdgeGrid::new(5, 5, 1, 4);
    let path = maze_route(&g,
        GCellCoord { layer: 0, x: 0, y: 0 },
        GCellCoord { layer: 0, x: 4, y: 0 },
        |_, _| 1.0,
    ).unwrap();
    assert_eq!(path.first().unwrap().x, 0);
    assert_eq!(path.last().unwrap().x, 4);
}

#[test]
fn maze_routes_around_high_cost_edge() {
    let g = GCellEdgeGrid::new(5, 5, 1, 4);
    // Make the edge at (2,0)→(3,0) prohibitively expensive.
    let blocker = GCellEdgeId { from: GCellCoord { layer: 0, x: 2, y: 0 }, dir: EdgeDir::East };
    let path = maze_route(&g,
        GCellCoord { layer: 0, x: 0, y: 0 },
        GCellCoord { layer: 0, x: 4, y: 0 },
        |edge, _| if edge == blocker { 1000.0 } else { 1.0 },
    ).unwrap();
    // Path should detour around — touches a y > 0 cell.
    assert!(path.iter().any(|c| c.y > 0));
}
```

Commit: "Implement A* maze router for single tree edge".

---

## Task 5: PathFinder iterative rip-up/reroute loop

**Files:**
- Replace stub: `crates/pcb-global-router/src/pathfinder.rs`
- Create: `crates/pcb-global-router/tests/pathfinder_test.rs`

The classic PathFinder negotiated-congestion algorithm:

```
for iter in 0..max_iters:
    for each net:
        for each tree edge in net.mst_edges:
            rip up the previous path (decrement edge.demand)
            new_path = maze_route(grid, edge.from_pin, edge.to_pin, |e, l| pathfinder_cost(e, l, iter))
            commit new path (increment edge.demand)
    if total_overflow == 0: break
    bump history on each overflowed edge
```

`pathfinder_cost(edge, layer, iter) = base + history * α + present_factor(iter) * max(0, demand - capacity)` where `present_factor(iter)` ramps from 1.0 at iter 0 to e.g. 100 at iter 50.

```rust
pub struct PathFinderConfig {
    pub max_iters: usize,
    pub history_bump: f64,
    pub present_factor_start: f64,
    pub present_factor_end: f64,
}

impl Default for PathFinderConfig { ... }

pub struct PathFinderResult {
    pub paths: Vec<NetPath>,            // one per net
    pub iters_run: usize,
    pub final_overflow: u32,
    pub converged: bool,
}

pub struct NetPath {
    pub net: NetId,
    /// One path per MST edge in the net's topology.
    pub edge_paths: Vec<Vec<GCellCoord>>,
}

pub fn pathfinder_route(
    grid: &mut GCellEdgeGrid,
    topologies: &[NetTopology],
    config: &PathFinderConfig,
) -> PathFinderResult;
```

### Tests

- 5×5 grid, 3 nets with disjoint optimal paths → converges with overflow=0 in 1 iter.
- 5×5 grid, 4 nets all needing to cross a 1-wide channel of capacity 1 → after `max_iters`, returns with overflow > 0 but `converged=false`. The router doesn't infinite-loop.
- Determinism: running twice with the same input produces identical paths.

Commit: "Implement PathFinder iterative rip-up/reroute loop".

---

## Task 6: Layer assignment

**Files:**
- Replace stub: `crates/pcb-global-router/src/layer_assign.rs`
- Create: `crates/pcb-global-router/tests/layer_assign_test.rs`

Phase 3 simplification: after the 2D-per-layer routing, pick the layer for each net's edge based on which layer has the most slack (lowest demand). One pass per net edge, no rip-up. (FastRoute does this via integer programming; Phase 3 uses a greedy heuristic.)

```rust
pub fn assign_layers(
    grid: &GCellEdgeGrid,
    paths: &mut Vec<NetPath>,
    available_layers: &[u8],
);
```

Each `GCellCoord` in `paths[*].edge_paths[*]` already has a `layer` field; this function may swap layers for paths that landed on overflowed layers, picking less-loaded alternatives. For Phase 3, if multiple layers exist and the path's layer has overflow, try moving the path to the lowest-demand alternate layer that still has capacity for the entire path.

Commit: "Add layer-assignment heuristic".

---

## Task 7: Commit global routes to SpatialWorld

**Files:**
- Replace stub: `crates/pcb-global-router/src/commit.rs`
- Create: `crates/pcb-global-router/tests/commit_test.rs`

For each `NetPath`, write the route plan into `SpatialWorld` as `WorldObject::Track` segments (one per g-cell-to-g-cell hop). Each track gets `commit: CommitState::Provisional` and `source: Stage::GlobalRoute`. Phase 4 (detailed router rewire) consumes these as soft guides.

Also bump `SpatialWorld`'s `gcell_grid` (per-cell demand) so subsequent reads of `query_gcell` reflect global-router state.

```rust
pub fn commit_global_routes(
    world: &mut SpatialWorld,
    paths: &[NetPath],
    grid: &GCellEdgeGrid,
);
```

Test: synthetic 5×5 grid with one routed net → world has N Track objects of source GlobalRoute.

Commit: "Commit global routes to SpatialWorld as provisional tracks".

---

## Task 8: `Phase3GlobalRouteStage`

**Files:**
- Replace stub: `crates/pcb-global-router/src/stage.rs`
- Create: `crates/pcb-global-router/tests/stage_test.rs`

Pulls everything together:

```rust
pub struct Phase3GlobalRouteStage {
    designgraph: DesignGraph,
    pub config: PathFinderConfig,
    pub gcell_pitch_mm: f64,
}

impl StageTrait for Phase3GlobalRouteStage {
    fn name(&self) -> &'static str { "phase3-global-route" }
    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
        // 1. Build edge grid sized to the board's bbox at gcell_pitch_mm.
        // 2. For each net in the world (Components → Pads → grouped by Pad.net),
        //    collect pin world positions and build NetTopology.
        //    Skip nets with <2 pins.
        // 3. Run pathfinder_route.
        // 4. Run assign_layers if multi-layer.
        // 5. commit_global_routes.
        // 6. Return Committed.
        // (Phase 3.5 may emit NeedsRework if final_overflow > 0; for Phase 3 we always
        //  commit and let the orchestrator's round loop decide based on the
        //  GlobalRouteOverflow cost in the next placer iter.)
    }
}
```

Test: synthetic 3-component world with 2 nets → stage.run produces ≥1 Track per net.

Commit: "Implement Phase3GlobalRouteStage".

---

## Task 9: `FailureHeatmap` in pcb-world

**Files:**
- Create: `crates/pcb-world/src/heatmap.rs`
- Modify: `crates/pcb-world/src/lib.rs` (add module + re-export)
- Modify: `crates/pcb-world/src/world.rs` (add field + accessors)
- Create: `crates/pcb-world/tests/heatmap_test.rs`

Heatmap is a 2D scalar field over the same g-cell grid the router uses. Each cell records a "pain" weight (0.0..1.0+) recording how often a net failed near it across rounds.

```rust
pub struct FailureHeatmap {
    pub width: u16,
    pub height: u16,
    pub origin: (f64, f64),
    pub pitch_mm: f64,
    pub values: Vec<f64>,  // width*height
}

impl FailureHeatmap {
    pub fn new(...) -> Self { ... }
    pub fn add_at(&mut self, world_pos: (f64, f64), weight: f64) { ... }
    pub fn sample(&self, world_pos: (f64, f64)) -> f64 { ... }
    pub fn decay(&mut self, factor: f64) { ... }  // multiplied per-round
}
```

Add `pub(crate) heatmap: FailureHeatmap` to `SpatialWorld`. Provide `world.heatmap()` and `world.heatmap_mut()` accessors.

Tests: round-trip add+sample; decay halves all values for factor=0.5; sampling outside bounds returns 0.0.

Commit: "Add FailureHeatmap to pcb-world".

---

## Task 10: `GlobalRouteOverflowCost` in placer-v2

**Files:**
- Create: `crates/pcb-placer-v2/src/cost/global_route.rs`
- Modify: `crates/pcb-placer-v2/src/cost/mod.rs`
- Create: `crates/pcb-placer-v2/tests/cost_global_route_test.rs`

Reads `world.gcell_grid()` (per-cell demand from Phase 0; used as a proxy for edge demand for Phase 3) and computes `Σ over_capacity²` summed across all cells touched by any committed track. Numerical gradient over (x, y) via central differences.

For Phase 3, the gradient is via finite differences (slow but correct). The placer applies this term only in late rounds (`weight_gr` ramps from 0 → target over `ramp_iters`).

```rust
pub struct GlobalRouteOverflowCost<'w> {
    world: &'w SpatialWorld,
}
impl<'w> CostFn for GlobalRouteOverflowCost<'w> { ... }
```

Tests: a world with no over-capacity returns energy ≈ 0; a world with N cells over capacity returns energy proportional to overflow²; gradient nudges components away from over-capacity regions.

Commit: "Add GlobalRouteOverflowCost".

---

## Task 11: `FailureHeatmapCost` in placer-v2

**Files:**
- Create: `crates/pcb-placer-v2/src/cost/failure_heatmap.rs`
- Modify: `crates/pcb-placer-v2/src/cost/mod.rs`
- Create: `crates/pcb-placer-v2/tests/cost_failure_heatmap_test.rs`

For each component, energy contribution = sum over component pads of `heatmap.sample(pad_world_pos) * pad_weight`. Gradient pulls components away from high-heat regions (numerical diff).

Tests: with a heatmap concentrated at (10, 10), a component placed at (10, 10) has positive energy; gradient pulls toward (0, 0).

Commit: "Add FailureHeatmapCost".

---

## Task 12: Wire new costs into `Phase1PlaceStage::WeightedSum`

**Files:**
- Modify: `crates/pcb-placer-v2/src/stage.rs`
- Modify: `crates/pcb-placer-v2/src/knobs.rs` if needed

Add the two new cost terms to the scoped block in `Phase1PlaceStage::run`. Default weights stay 0.0 (terms are inert in Phase 1 mode); Phase 3 mode sets them via `Knobs.weight_gr` and `Knobs.weight_heat` to nonzero.

Existing tests must remain green. Add ONE smoke test verifying that with `weight_gr = 0` the placer behaves identically to before (HPWL within 0.1% of pre-change baseline on the synthetic 2-component fixture).

Commit: "Wire GlobalRouteOverflow + FailureHeatmap into Phase1PlaceStage".

---

## Task 13: Round-loop in `Orchestrator`

**Files:**
- Modify: `crates/pcb-engine/src/orchestrator.rs`
- Extend: `crates/pcb-engine/tests/scaffold.rs` (or new test file)

Today's `Orchestrator::run` does a single linear pass through stages. Extend with an outer round loop:

```rust
pub struct OrchestratorConfig {
    pub max_rounds: usize,
    pub feedback_budget_per_round: usize,
}
impl Default for OrchestratorConfig {
    fn default() -> Self { Self { max_rounds: 1, feedback_budget_per_round: 3 } }
}

impl Orchestrator {
    pub fn run_with_rounds(&mut self, world: &mut SpatialWorld, cfg: &OrchestratorConfig) -> Result<OrchestratorReport, OrchestratorError> {
        let mut last_score = f64::INFINITY;
        for round in 0..cfg.max_rounds {
            let r = self.run(world)?;
            let score = world_score(world);  // some monotone proxy: overflow + DRC + unrouted nets
            if score < 1e-9 { return Ok(r); }
            if score >= last_score && round > 0 {
                return Err(OrchestratorError::NoMonotonicProgress);
            }
            last_score = score;
            // For Phase 3: if any stage emitted Feedback::RespreadRegion or BumpHistory,
            // apply them to the world (as world.gcell_bump_history) and continue.
        }
        Ok(OrchestratorReport::default())  // placeholder; real impl returns the latest
    }
}
```

`world_score`: sum over `GCellGrid` of `max(0, demand - capacity)` for Phase 3.

Tests: 1-round case behaves identically to single-pass `run`; 2-round case with feedback applied between rounds works.

Commit: "Add round loop with monotonic-progress guard to Orchestrator".

---

## Task 14: `Phase3GlobalRouteStage` test fixture (5×5 + 3 nets)

**Files:**
- Create: `crates/pcb-global-router/tests/fixture_5x5_test.rs`

Synthetic world with a 5×5 g-cell grid, 3 nets each spanning 2 pins on opposite sides. Run `Phase3GlobalRouteStage`, assert paths committed for all nets, overflow=0.

Then a second test: 4 nets all crossing one 1-wide channel of capacity 1. Assert overflow > 0 but stage doesn't panic; PathFinder returns within `max_iters`.

Commit: "Add 5×5 grid fixture for Phase3GlobalRouteStage".

---

## Task 15: `--phase=3` bin mode + mise task

**Files:**
- Modify: `crates/pcb-engine/Cargo.toml` (add pcb-global-router)
- Modify: `crates/pcb-engine/src/bin/pcb-engine.rs`
- Modify: `mise.toml`

Phase=3 chains Phase1 + Phase2 + Phase3 stages and runs the orchestrator round loop with `max_rounds=3`. Print final overflow, n_routes, n_unrouted.

mise task mirrors the phase2 task with `--phase 3`.

Commit: "Wire Phase3GlobalRouteStage into pcb-engine --phase=3".

---

## Task 16: kvm Phase 3 smoke gate

**Files:**
- Create: `crates/pcb-global-router/tests/kvm_smoke_test.rs`

`#[ignore]` test; loads kvm DG, runs Phase1+Phase2+Phase3, asserts:

- ≥80% of nets in dense packages have a non-empty path plan after global routing.
- Final overflow is finite and recorded.
- Phase 1.5/2.5 invariants still hold (placer didn't degrade; escape coverage unchanged).

If the gate fails, document the actual coverage and decide whether to relax thresholds (Phase 3.5 follow-up) or fix.

Commit: "Add kvm Phase 3 smoke gate".

---

## Task 17: Phase 3 exit gate + tag

- [ ] `cargo test --workspace` green.
- [ ] All four kvm smoke gates pass: phase1.5, phase2 (escape), phase2 (kvm coverage), phase3 (new).
- [ ] `mise run pcb-engine:phase3 42` produces .kicad_pcb with reported overflow.
- [ ] Legacy `pcb-pipeline --release` clean.

```bash
git tag pcb-engine-phase3
git commit --allow-empty -m "$(cat <<'EOF'
Phase 3 (global router + feedback loop) complete

pcb-global-router crate implements a FastRoute/PathFinder-style
g-cell maze router with negotiated congestion (history-bumping
rip-up/reroute, present-factor ramp). Phase3GlobalRouteStage runs
after Phase 2 escape allocator; produces per-net g-cell route plans
committed to SpatialWorld as Provisional tracks.

Placer (pcb-placer-v2) gained two new cost terms:
- GlobalRouteOverflowCost reads world g-cell demand
- FailureHeatmapCost reads pcb-world's FailureHeatmap

Orchestrator gained a round loop with monotonic-progress guard.

Detailed router integration deferred to Phase 4 per spec — Phase 3
stops at "global routes committed; placer feedback wired."

Verification:
- cargo test --workspace: green.
- pcb-global-router unit + fixture tests: green.
- All prior kvm smoke gates: green.
- kvm Phase 3 smoke: ≥80% nets have route plans.
- Legacy pipeline:zero: untouched.

Next: Phase 4 (detailed router rewire to read pcb-world).
EOF
)"
```

---

## Self-Review Notes

- **Spec coverage:** "Workstream 4: Negotiated Congestion / Rip-Up" implemented via PathFinder. "Routability cost — global router overflow + failure heatmap" wired into placer. Stage feedback machinery used for round-loop. Detailed router integration deferred to Phase 4 (per spec's phased migration).
- **Determinism:** PathFinder + maze + Steiner all use sorted-key iteration. Tests assert byte-identical paths for repeat runs.
- **Risk:** the kvm Phase 3 smoke gate may reveal that 80% net coverage isn't reachable on first pass — Phase 3.5 may be needed (similar pattern to Phase 1.5 / 2.5). The plan's exit-gate language explicitly allows this loop.
- **Performance:** PathFinder is O(nets × edges_per_net × maze_runtime × iters). For ~50 nets with avg 3 pins each, on a 100×80 g-cell grid, with 50 PathFinder iters: ~50 × 3 × 5ms × 50 = 37s. Acceptable for Phase 3; Phase 4 can profile and optimize.
- **Type consistency:** all new types use Phase 0/2 conventions (`GCellCoord` from pcb-world; sorted iteration; serde-derive).

# 3D Visibility-Graph Router — Design Spec

**Date:** 2026-04-09
**Author:** Josh + Claude
**Status:** Draft for review (corrected after Phase 0)
**Supersedes parts of:** 2026-04-06-state-of-art-router-design.md, 2026-04-06-zero-shorts-design.md, 2026-04-07-dogbone-fanout-design.md

## Architectural corrections (post Phase 0)

The original spec was based on incomplete exploration. After running Phase 0 and a thorough re-exploration of the actual codebase, the following corrections apply throughout this document:

1. **No PyO3.** The router crate has no Python bindings. Integration is **subprocess + JSON**: `scripts/kicad/fast_loop.py` shells out to `crates/router/src/bin/route.rs` (a CLI binary) with `--pad-positions <json> --multilayer ...` flags.
2. **Real entry point chain:** `fast_loop.py` → `bin/route.rs::main()` → `pcb_router::router::route_design_v2_with_debug()` → `pcb_router::router_engine::route_all_nets_with_debug()`. The function we are replacing is `route_all_nets_with_debug` in `router_engine.rs` (called from `route_design_v2_with_debug`), not a `route_all_nets` in `router.rs`.
3. **`scripts/kicad/route.py` does not exist.** All references to it in this spec mean `scripts/kicad/fast_loop.py` and/or `crates/router/src/bin/route.rs`.
4. **Pipeline command:** `mise run kicad:build` does NOT exercise the Rust router (it uses legacy KiCadRoutingTools). The canonical command for end-to-end runs that go through our router is **`mise run kicad:fast-converge`** (in-process placer + subprocess router + DRC feedback) or running `scripts/kicad/fast_loop.py` directly.
5. **Existing partial multilayer support.** `RoutingConfig` already has `multilayer: bool`, `via_cost: f64`, `num_signal_layers`, `signal_layers: Vec<String>`, `sibling_nets`, `layer_prefs`. The current `router_engine.rs::route_all_nets_with_debug` handles `--multilayer` mode by routing per-layer and using a `via_search()` for transitions — it is **2D-flat with post-hoc via insertion**, exactly the architecture we are replacing. The new 3D product-graph A* slots into the same call site.
6. **Stackup loading:** `bin/route.rs:66–87` already parses `design.board.stackup` (a `Vec<String>` from designgraph TOML, where strings containing `:` are plane layers). New padstack and cost model config flows through the **designgraph TOML schema** + **CLI args on `bin/route.rs`**, not PyO3.
7. **Board scale:** ~226 pin-net mappings with 40 routable nets (≥2 pads), not 800. Acceptance thresholds in Phase 9 are calibrated to this size.
8. **Baseline reality (R2-equivalent metrics):** Current state via `kicad:fast-converge` shows 9 shorts / 67 unconnected (per Phase 0 dump). The `mise run kicad:build` baseline (34 shorts / 107 unconnected) is from the legacy KiCadRoutingTools path and is not the right comparison point.

These corrections do not affect the **architecture** (product-graph VG, state = (node, layer), vias as edges, per-pair cost matrix). They only affect **integration plumbing and file paths**. The Rust crate work (phases 1, 3, 4) is unchanged.

## Problem

The current `crates/router/` (5,565 LOC across 8 files) routes in 2D and bolts on layer transitions as an afterthought. The A* loop runs once per layer (`router_engine.rs:678`), commits to a layer before searching, and patches endpoint vias post-hoc when the route layer differs from the pad layer (`router_engine.rs:706–801`). A "multi-layer via search" retry tries 7 via positions and runs 2 separate A* calls (`router_engine.rs:808–893`).

This is structurally wrong. It cannot discover mid-route vias — "go 3 mm on F.Cu, via, 10 mm on B.Cu, via back" — because the best layer is determined by the *whole-path* cost, and you need a single A* to see that tradeoff. Post-hoc endpoint-via insertion is provably suboptimal: it cannot create mid-route vias, which is where 80%+ of a real design's vias live.

**Current pipeline state (R2 baseline):** 5 shorts, 73 unconnected items (29 dangling tracks, 18 dangling vias, ~26 other clearance/connectivity items). The dangling tracks and vias are direct symptoms of post-hoc layer patching.

## Goal

Replace the per-layer 2D A* with a single product-graph A* over `(node_idx, layer)` that treats vias as first-class edges. Fold BGA fanout, power vias, and differential pair routing into the unified graph. Match the architecture every serious open-source autorouter (FreeRouting, KiCadRoutingTools, classical Lee, Dayan/TopoR rubber-band) has converged on for thirty years.

**Acceptance metrics (full pipeline `mise run kicad:build`):**
- 0 shorts (currently 5)
- 0 dangling tracks (currently 29)
- 0 dangling vias (currently 18)
- ≤ 5 unconnected nets (currently effectively 73 inflated by dangling)
- DRC clean except known plane-clearance items
- Routing step ≤ 6 minutes (currently ~3 min)
- Crate LOC ≤ 4,800 (currently 5,565; design targets ~4,005)

## SOTA basis

Survey of FreeRouting (`MazeSearchAlgo.java::expand_to_other_layers()`, `ExpansionDrill.java`, `AutorouteControl.add_via_costs[L][L]`), KiCadRoutingTools (per-layer grid A* with scalar `--via-cost 50`), classical Lee (3D grid with vertical via edges), Dayan rubber-band sketch, and Y.-W. Chang's canonical multi-layer maze routing notes confirms one architecture:

> **Layer is part of A\* state. Vias are A\* edges. Via cost is a per-layer-pair matrix.**

The differences between SOTA tools are only in the spatial primitive — expansion rooms (FreeRouting), grid cells (KiCadRoutingTools), VG nodes (us). Mathematically all are one product graph `G = (V_layer1 ∪ V_layer2 ∪ …) ∪ E_layer_i ∪ E_via` searched by a single A*.

KiCad's PNS router is **not applicable** — it is interactive, the user picks layers via the V key. PNS contributes useful data-model ideas (unified R-tree with layer-filtered queries, joint map keyed by `(x, y, layer)`) but no A* state design.

## Decisions captured during brainstorming

| # | Decision | Choice |
|---|---|---|
| 1 | Refactor scope | Replace 2D engine entirely (no flag, no parallel paths) |
| 2 | Graph topology | Product-graph VG (FreeRouting-style, simplified): single A* over `(node, layer)` |
| 3 | Routable layers | All 4 — F.Cu, In1.Cu (GND plane), In2.Cu (3V3 plane), B.Cu |
| 4 | Padstack model | Through + blind/buried (multiple padstack catalog) |
| 5 | Plane handling | Inner layers treated as free space; rely on KiCad zone refill voiding |
| 6 | Pipeline integration | Fold BGA fanout + power vias + diff pairs into unified router |
| 7 | Diff pair model | Pre-route P, then offset N twin trace; fall back to coupled A* with bonus reservoir |
| 8 | Diff pair coupling cost | Bonus reservoir (deducted at path reconstruction so A* never sees negative edges) |
| 9 | Bend cost | Fixed constants: `bend_cost_45 = 0.3`, `bend_cost_90 = 1.0` |
| 10 | Via cost matrix | Mm-equivalent: through 3.0, blind adjacent 2.0, blind skip 4.0, buried 5.0 |

## Architecture

### Mental model

```
Today:                              After refactor:
─────────────────────              ─────────────────────
for layer in [F.Cu, B.Cu]:          # one search, layer is state
    A*(2D obstacles for layer)      A*(node, layer):
endpoint_via_patch()                    on-layer edges (visibility)
multi_layer_via_retry()                 via edges (same xy, ±layer)
                                    # path naturally contains vias
```

### Product graph

- **Vertices:** `V = N × L` where:
  - `N` = the shared VG node set, computed from the union of obstacle corners across all layers + source pad point + target pad point. Typically 500–2000 nodes per route.
  - `L = {F.Cu, In1.Cu, In2.Cu, B.Cu}`. So `|V| ≈ 4 × |N|`.
- **Edges:** two flavors.
  - **On-layer edges** `(i, ℓ) ↔ (j, ℓ)` if segment from `pos(i)` to `pos(j)` is unblocked by any obstacle on layer `ℓ`. Cost = `octilinear_length × layer_trace_cost[ℓ] + bend_penalty`.
  - **Via edges** `(i, ℓ₁) ↔ (i, ℓ₂)` if a padstack spanning `ℓ₁..ℓ₂` fits at `pos(i)` without violating clearance on any spanned layer. Cost = `via_cost[ℓ₁][ℓ₂]` from a 4×4 matrix. Multiple padstack options (through, blind adjacent, blind skip, buried) → router picks cheapest valid.
- **Start/goal states:** `(src_node, src_pad_layer) → (tgt_node, tgt_pad_layer)`. PTH pads enter with zero-cost virtual edges from any layer their plating spans. **No more endpoint via patch** — start/goal layers are pinned in the search itself.

### Why the union-of-obstacles VG node trick

To make vias landable on any node, the VG node set must be the same `(x, y)` on every layer. We compute corners against `obstacles_all = obstacles_F ∪ obstacles_In1 ∪ obstacles_In2 ∪ obstacles_B` once per route. Per-layer routing only differs in which *edges* are blocked, not which *nodes* exist.

This is a slight loss of optimality vs per-layer node sets (a layer with fewer obstacles has more nodes than it strictly needs), but a big simplification — and it is exactly the trade FreeRouting makes via `ExpansionDrill.calculate_expansion_rooms()`, which intersects `room_arr[i]` across all layers in the drill's range.

### Heuristic

```rust
fn h(state: State, goal: State, model: &CostModel) -> f64 {
    let geo = octilinear_distance(pos(state.node), pos(goal.node));
    let layer_factor = model.layer_trace_cost.iter().cloned().fold(f64::INFINITY, f64::min);
    let layer_diff_cost = if state.layer != goal.layer {
        model.via_cost[state.layer][goal.layer]
    } else { 0.0 };
    geo * layer_factor + layer_diff_cost
}
```

Admissible: Euclidean × min layer multiplier under-estimates true trace cost on any layer; `via_cost[i][j]` is the cheapest direct way to reach the goal layer (any path requiring a layer change must pay at least this). Informative: pulls the search toward both spatial and layer alignment with the goal early.

## Module layout

Current: 8 files / 5,565 LOC. Target: 7 files / ~4,005 LOC.

```
crates/router/src/
├── geometry.rs          (~350 LOC, was 302)
│   - Add: Vertex { node_idx: u32, layer: u8 } packed key
│   - Add: ViaPadstack { from_layer, to_layer, drill, pad, clearance }
│   - Add: Stackup { num_layers, padstacks: Vec<ViaPadstack>, layer_costs: Vec<f64> }
│   - Existing Point/Segment/Rect stay
│
├── obstacles.rs         (~400 LOC, NEW — extracted from router_engine.rs)
│   - LayeredObstacles { per_layer: [Vec<Obstacle>; L], all_layer_index: RTree }
│   - build_from_pads_and_traces(...)
│   - blocks_segment_on_layer(seg, layer) -> bool
│   - via_fits_at(pos, padstack) -> bool   # checks all spanned layers
│   - net_aware_filter(query_net) -> view that hides own-net obstacles
│
├── vg_3d.rs             (~600 LOC, NEW — replaces 2D VG construction)
│   - build_vg_nodes(src, tgt, obstacles: &LayeredObstacles) -> Vec<Point>
│     # union-of-corners: walks ALL layers' obstacles, dedups (x,y)
│   - build_layer_edges(nodes, obstacles, layer) -> Vec<Vec<(u32, f32)>>
│     # per-layer adjacency, weighted by length × layer_multiplier + bend
│   - build_via_edges(nodes, obstacles, stackup) -> Vec<ViaEdge>
│     # for each node × each padstack: validity check + cost
│   - ProductGraph { nodes, layer_adj: [Vec<Adj>; L], via_edges: HashMap<u32, Vec<...>> }
│
├── astar_3d.rs          (~700 LOC, NEW — replaces router_engine.rs A* core)
│   - State: packed u32 = node_idx × L + layer
│   - astar(graph, start_state, goal_state, heuristic_cfg) -> Option<Path>
│   - Path = Vec<State>; via positions = consecutive states with different layer
│   - Negotiation/rip-up loop (preserved from router_engine.rs:543–605)
│   - Direction-change penalty (preserved)
│   - Endpoint escape from foreign obstacles (preserved, generalized per-layer)
│
├── router.rs            (~700 LOC, was 1168 — shrinks via fanout fold-in)
│   - Top-level orchestration: pad collection, padstack selection, net ordering
│   - route_all_nets() main loop with negotiation iterations
│   - DiffPair pre-route + offset-twin generation (sequential, fallback to coupling reward)
│   - Special-case net entry: BGA pads enter the graph through a "fanout-cheap" via discount
│   - Output: RoutingResult { routes: Vec<Route3D>, vias: Vec<Via>, failed: Vec<String> }
│
├── debug_viz.rs         (~750 LOC, was 654)
│   - Per-layer SVG rendering (4 stacked SVGs or 1 with layer toggle)
│   - Visualize via edges (not in current viz)
│   - Failed-net annotation
│
├── placer.rs            (505 LOC, KEPT — used by router-wasm SA placer demo)
│
└── DELETED:
    - router_engine.rs (1648 LOC → split into obstacles + vg_3d + astar_3d)
    - bga_fanout.rs (1160 LOC → fanout becomes padstack discount + sort-first)
    - power_vias.rs (128 LOC → 30-line GND-bias function in router.rs)
```

**Crate LOC delta:** +1,844 added (obstacles 400, vg_3d 600, astar_3d 700, geometry +48, debug_viz +96), −3,404 removed (router_engine 1648, bga_fanout 1160, power_vias 128, router shrink 468). Net 4,005 LOC (vs 5,565 today). Comfortably under the 4,800 LOC target.

### Public API (router.rs)

```rust
pub struct RoutingConfig {
    pub stackup: Stackup,                 // NEW: layers + padstacks
    pub via_cost_matrix: [[f64; L]; L],   // NEW: per-pair cost
    pub trace_widths: HashMap<String, f64>,
    pub clearances: ClearanceTable,
    pub diff_pairs: Vec<(String, String, f64)>,  // (p_net, n_net, gap)
    pub bga_pad_nets: HashSet<String>,    // for fanout discount
    pub pad_positions: HashMap<String, Vec<PadInfo>>,
    pub max_iters: usize,
    pub cost_model: CostModel,
}

pub struct RoutingResult {
    pub routes: Vec<Route3D>,
    pub vias: Vec<Via>,
    pub failed: Vec<String>,
    pub iterations: usize,
}

pub struct Route3D {
    pub net_name: String,
    pub segments: Vec<Segment3D>,         // each segment has its own layer
    pub width: f64,
}

pub struct Segment3D {
    pub a: (f64, f64),
    pub b: (f64, f64),
    pub layer: String,
}
```

`Route3D` is a breaking change to the public API. The old `RouteResult` was a 2D polyline + single layer. New routes are layer-changing polylines, so each segment carries its own layer. Consumers to update:

1. `scripts/kicad/route.py` — Python wrapper that calls the Rust router via PyO3 and writes traces to `.kicad_pcb`. Iterate `route.segments` instead of `route.points`, use each segment's layer for the kicad track.
2. `crates/router-wasm/src/lib.rs` — WASM bindings exposing routing to the web demo. Same iteration change.
3. `crates/router/src/debug_viz.rs` — internal, updated as part of the refactor.

(`grep -rn 'RouteResult\|route.points' crates scripts site` during Phase 0 to find any others.)

### Module boundaries

- `obstacles.rs` knows nothing about A* — pure spatial queries.
- `vg_3d.rs` knows nothing about A* — pure graph construction.
- `astar_3d.rs` knows nothing about pads, BGAs, or diff pairs — pure graph search.
- `router.rs` is the only file that knows about KiCad concepts (nets, pads, padstacks).

This means each can be unit-tested in isolation, and the A* core can be reused if we ever swap the graph builder.

## Data flow

End-to-end flow for one routing run:

```
1. Python pipeline (run_routing_pipeline.py) calls Rust router via PyO3
   ├─ inputs: pad positions per net, board outline, design rules, stackup,
   │          BGA pad list, diff pair list, padstack catalog
   └─ output: RoutingResult { routes: Vec<Route3D>, vias, failed }

2. router::route_all_nets()
   ├─ Build LayeredObstacles from pads + board edge + (initially empty) traces
   │   └─ Per layer: own R-tree of layer-specific obstacles
   │   └─ All-layer index: PTH pads, board edge
   ├─ Sort nets: shortest pin-to-pin first (existing logic)
   │   └─ Diff pair P always sorted before its N partner
   │   └─ BGA-source nets sorted toward the front for cheap fanout via use
   ├─ For iteration in 0..max_iters:
   │   ├─ For each net (failed-first on iter > 0):
   │   │   ├─ If diff pair N: try offset-twin-trace from already-routed P
   │   │   │   └─ if validation fails, fall through to A* with bonus reservoir
   │   │   ├─ Build per-route ProductGraph (vg_3d::build):
   │   │   │   ├─ Filter LayeredObstacles to hide own-net obstacles
   │   │   │   ├─ Build VG nodes from union of all-layer corners + src + tgt
   │   │   │   ├─ Build per-layer edges (visibility against per-layer obstacles)
   │   │   │   └─ Build via edges (padstack fit check at each node)
   │   │   ├─ Run astar_3d::search(graph, (src, src_layer), (tgt, tgt_layer))
   │   │   │   ├─ State = packed u32 (node_idx × L + layer)
   │   │   │   ├─ Priority queue: BinaryHeap<Reverse<(f, state)>>
   │   │   │   ├─ Heuristic: octilinear + via cost to target layer
   │   │   │   └─ Returns Path (Vec<State>) or None (failed)
   │   │   ├─ Reconstruct Route3D:
   │   │   │   ├─ Walk Path; consecutive same-layer states → segment on layer
   │   │   │   └─ Consecutive different-layer states → emit Via at (x,y) spanning those layers
   │   │   └─ On success: add Route3D's segments + vias as obstacles to LayeredObstacles
   │   │                  → next net in same iteration sees them
   │   ├─ Negotiation update: increase cost penalty on congested nodes (existing)
   │   └─ Record failed nets
   └─ Return RoutingResult

3. Python wrapper writes routes + vias to .kicad_pcb
   ├─ Each Route3D.segments[i] → kicad track on segments[i].layer
   └─ Each Via → kicad via with (from_layer, to_layer) padstack
```

### Key flow notes

- **Self-obstacles are masked, not removed.** When routing net N, any obstacle whose `net == N` is hidden during VG construction (a filter view, not a rebuild). This keeps the R-tree stable across nets in the same iteration.
- **Routes become obstacles immediately after success.** The next net in the same iteration sees them. This is why net ordering matters and why negotiation iterations exist.
- **Vias are the same.** When a net's path includes a via, that via's footprint becomes an all-layer obstacle for subsequent nets (they can't drop a via at the same spot, and traces can't cross it).
- **No more "BGA fanout phase".** A net whose source pad is in `bga_pad_nets` automatically gets a discounted micro-padstack as its first via option, courtesy of the padstack catalog. The 2-coloring trick from `bga_fanout.rs` reduces to net ordering — BGAs are routed first, sequential A* discovers the escape pattern.
- **No more "power via post-pass".** GND pads have a discounted F.Cu→In1.Cu (or B.Cu→In1.Cu) via edge in the per-route graph; the A* will use it because it's cheap. Power vias are just vias the router happens to like.

## Cost model

```rust
pub struct CostModel {
    // Base trace cost: per unit length, per layer
    pub layer_trace_cost: [f64; L],
    // default: [F.Cu=1.0, In1=1.5, In2=1.5, B.Cu=1.1]
    //   F.Cu cheapest (preferred), B.Cu slight bias against,
    //   inner layers penalized to preserve plane integrity

    // Via cost matrix: cost to insert via between layers (mm-equivalent)
    pub via_cost: [[f64; L]; L],
    // default:
    //   F<->B (through):    3.0
    //   F<->In1 (blind):    2.0  (cheap, preferred for fanout)
    //   F<->In2 (blind):    4.0  (skip-layer blind)
    //   In1<->B (blind):    4.0
    //   In2<->B (blind):    2.0
    //   In1<->In2 (buried): 5.0

    // Padstack discount per net class
    pub bga_via_discount: f64,               // default 0.5
    pub power_via_discount: f64,             // default 0.3

    // Bend penalty (fixed constants)
    pub bend_cost_45: f64,                   // 0.3 mm
    pub bend_cost_90: f64,                   // 1.0 mm

    // Negotiation penalty (preserved)
    pub negotiation_multiplier: f64,         // 1.5x per failed iter
}
```

### Default cost ordering invariant

```
straight_cost(1mm) = 1.0
bend_cost_45      = 0.3      (small detours OK)
bend_cost_90      = 1.0      (right-angle bends discouraged)
min_via_cost      = 2.0      (cheap blind via)
typical_via_cost  = 3.0      (through-via)
buried_via_cost   = 5.0      (avoid unless necessary)
```

This means: a 2 mm same-layer detour beats a F→In1 blind via (2 mm trace = 2.0 ≈ 2.0 via cost, plus bend cost 0.3–1.0). A 4 mm detour loses to a blind via. This is the right break-even for HDI fanout — micro-vias kick in for medium detours, through-vias for big ones.

### Diff pair coupling: bonus reservoir

When the offset-twin path fails and A* runs for the N net of a diff pair, edges within `2 × diff_gap` of the already-routed P trace would naturally want a *negative* cost bonus to encourage coupling. Negative edges break A*/Dijkstra optimality.

**Solution:** A* runs with normal positive costs only. A separate "coupling reward reservoir" tracks how much length the candidate path runs alongside P. At final path reconstruction, the reservoir is deducted from the reported g-cost (for ordering / acceptance only — not used during expansion). Pseudocode:

```rust
fn coupling_reservoir(path: &Path, p_route: &Route3D, gap: f64) -> f64 {
    let mut reservoir = 0.0;
    for seg in path.segments() {
        let coupled_len = seg.length_within(p_route, 2.0 * gap);
        reservoir += coupled_len * 0.5 * model.layer_trace_cost[seg.layer];
    }
    reservoir
}

// After A* returns a candidate path:
let g_reported = g_actual - coupling_reservoir(&path, &p_route, gap);
```

A* never sees a negative edge. The reservoir biases path *selection among candidates* (when comparing failed-first re-routes), not search expansion.

### Tuning knob exposure

All defaults live in `constraints.toml` under `[routing.cost_model]`. The Python pipeline reads them and passes via PyO3. Today's hardcoded values move into config so we can tune without recompiling Rust.

## Error handling & failure modes

### Failure taxonomy

| Failure | Cause | Recovery |
|---|---|---|
| **No path found** | A* exhausts open set, no goal state reached. Usually congestion or impossible geometry. | Mark net as failed. Continue routing remaining nets. Triggers next negotiation iteration. |
| **No VG nodes generated** | Source or target inside an obstacle with no escape direction (12-direction escape fails). | Pre-check fails before A* runs. Net marked failed with reason `endpoint_walled_in`. |
| **No padstack fits** | Via edge construction finds no padstack that satisfies clearance at any node. | Hard error — `RouterError::NoValidPadstack`. Don't silently route without vias. |
| **Diff pair offset twin invalid** | Offset N route hits obstacles P didn't. | Fall back to coupled-A* with bonus reservoir. |
| **Heuristic inconsistency** | Bug: g + h decreases between parent and child. | Detected via debug assertion in dev builds; tested in `tests/heuristic_admissibility.rs`. |
| **Negotiation diverges** | Max iterations reached, failed nets non-empty. | Return `RoutingResult` with `failed: Vec<String>`. Pipeline-level loop in convergence.py decides whether to re-place. |

### RouterError enum

```rust
#[derive(Debug, thiserror::Error)]
pub enum RouterError {
    #[error("net {net}: source pad at ({x},{y}) is walled in by obstacles on all layers")]
    EndpointWalledIn { net: String, x: f64, y: f64 },

    #[error("no valid padstack fits at any VG node — check clearance config")]
    NoValidPadstack,

    #[error("invalid stackup: {0}")]
    InvalidStackup(String),

    #[error("PyO3 input error: {0}")]
    InputError(String),
}
```

`route_all_nets()` returns `Result<RoutingResult, RouterError>`. Per-net failures (no path, diff pair fallback) are *not* errors — they go into `RoutingResult.failed`. Only structural problems (bad config, walled-in pad) return `Err`.

### Debug visibility on failure

- `debug_viz.rs` writes per-failed-net SVG with: VG nodes (color = layer), tried edges (color = explored / open / blocked), final open set, and the closest-to-goal state reached. Preserved from current 2D router, generalized to per-layer or layer-toggle.
- Per-iteration log: `iter=N routed=K failed=M congested_nodes=P`. Same format as today; consumed by `convergence.py`.

### No silent successes

If a route is generated but reconstruction emits zero segments (degenerate), error out — don't silently emit a zero-length route. This explains some of the dangling tracks today; current router allows degenerate routes.

## Testing strategy

### Tier 1 — Unit tests (in-crate, fast, ~50ms total)

```
crates/router/tests/
├── obstacles_test.rs      (~150 LOC)
│   - blocks_segment_on_layer: positive + negative cases per layer
│   - via_fits_at: padstack vs single-layer obstacle vs all-layer obstacle
│   - net_aware_filter: own-net obstacles hidden, others kept
│   - LayeredObstacles round-trip from pads + traces + vias
│
├── vg_3d_test.rs          (~250 LOC)
│   - build_vg_nodes: union-of-corners dedups (x,y) across layers
│   - build_layer_edges: 4-pad rectangle, F.Cu blocked diagonal, B.Cu free
│   - build_via_edges: padstack catalog produces correct edges per node
│   - graph node count == |nodes| × L (sanity)
│
├── astar_3d_test.rs       (~300 LOC)
│   - Single-layer A*: matches old 2D router output on a 4-pad case
│   - Forced via: pad on F.Cu, pad on B.Cu, no F.Cu path → expect 1 via
│   - Free choice: F.Cu blocked → expect via or detour based on cost
│   - Heuristic admissibility: random graphs, verify h <= true_cost
│   - Direction-change penalty: zigzag is more expensive than L-turn
│   - Bonus reservoir: diff-pair coupling reward never produces negative g
│
├── cost_model_test.rs     (~100 LOC)
│   - Cost ordering invariants: bend > 0, via > bend > 0, layer mults sane
│   - BGA discount applied only to BGA pads
│   - Power via discount applied only to GND/3V3 nets
│
└── router_integration_test.rs (~400 LOC, was commit 76ab4ca's "real board 392-obstacle test")
    - Load real board obstacles from JSON fixture
    - Run route_all_nets, assert no shorts, < N failed nets
    - Compare via count, total trace length to baseline (regression)
```

### Tier 2 — Real board integration (Rust test, ~5s)

Extend `tests/real_board.rs`:
- Load `hardware/design/kehvm/test_fixtures/route_input.json` snapshot
- Run new 3D router
- Assert: ≥ 95% of nets route, 0 shorts, dangling tracks ≤ 5 (today: 29), dangling vias ≤ 5 (today: 18)
- Snapshot vias-by-padstack-type to JSON; check in for diff-on-PR review
- **This is the gate** — refactor is not "done" until this beats today's numbers.

### Tier 3 — Full pipeline regression (`mise run kicad:build`, ~5 min)

After refactor:
- 0 shorts (current: 5)
- 0 dangling tracks (current: 29)
- 0 dangling vias (current: 18)
- ≤ 5 unconnected nets
- DRC clean except known plane-clearance items
- Render diff vs main for visual review

### Performance budget

- Today: ~3 min routing on 4-layer 800-net board
- Budget: ≤ 6 min after refactor
- If we blow this, optimization knobs: lazy via-edge construction (only enumerate via edges for nodes the search visits), A* upper-bound pruning, smaller VG node set via corner clustering.

### TDD discipline

Per `superpowers:test-driven-development`:
- Each module gets unit tests **written first**, before implementation
- Tests in `astar_3d_test.rs` define the contract — A* implementation built to make them pass
- Real board test gets a **failing baseline** committed first (asserts 0 shorts), then implementation iterates until it passes
- Negotiation iteration loop is the last thing added; tests pass with `iter=1` first

### Visual regression

`debug_viz.rs` SVGs committed to `tests/snapshots/` for 5 representative routes. Manual diff review on PR — not automated, but cheap to inspect.

## Migration plan

Per `feedback_no_worktrees.md`: work directly on main. Small commits, each leaves the pipeline runnable.

### Phases

```
Phase 0: Snapshot current baseline (safety net)
  - Commit: tests/real_board.rs fixture from current pad/obstacle state
  - Commit: tests/snapshots/baseline_metrics.json (5 shorts, 29 dangling, etc.)
  - Pipeline: still uses old router, still works

Phase 1: Extract obstacles.rs from router_engine.rs
  - Move Obstacle, blocks_segment, capsule logic into new module
  - LayeredObstacles wrapper struct (per-layer R-tree)
  - router_engine.rs still imports + uses it
  - Tests: obstacles_test.rs unit tests
  - Pipeline: still works, still old router

Phase 2: Add stackup + padstack catalog config
  - Stackup struct in geometry.rs
  - constraints.toml [routing.stackup] and [routing.padstacks]
  - PyO3 wiring to pass them in
  - RoutingConfig.stackup populated, but old router IGNORES it
  - Pipeline: still works, still old router

Phase 3: Build vg_3d.rs (new VG construction)
  - build_vg_nodes (union-of-corners)
  - build_layer_edges (per-layer visibility)
  - build_via_edges (padstack fit)
  - ProductGraph struct
  - Tests: vg_3d_test.rs
  - Pipeline: still works, still old router

Phase 4: Build astar_3d.rs (new A* core)
  - State packing, search, path reconstruction, bonus reservoir
  - Tests: astar_3d_test.rs (heuristic admissibility, forced via)
  - Pipeline: still works, still old router

Phase 5: Build new route_one_net entry point in router.rs
  - new fn route_one_net_3d(net) -> Option<Route3D>
  - Calls vg_3d::build + astar_3d::search
  - Old route_one_net (per-layer loop) still exists
  - Tests: small synthetic single-net cases
  - Pipeline: still works, still old router

Phase 6: Switch route_all_nets to new path
  - Change top-level loop to call route_one_net_3d
  - Output type changes RouteResult -> Route3D (BREAKING)
  - Update Python route.py to consume Route3D segments
  - Update router-wasm to consume Route3D
  - Update debug_viz.rs (per-layer SVGs)
  - Tests: tests/real_board.rs runs with new path, passes Tier 2 thresholds
  - !!! Pipeline: NEW ROUTER ACTIVE — first risk window
  - !!! Run mise run kicad:build, capture metrics, commit results
  - !!! If metrics worse than baseline: revert this commit, debug, retry

Phase 7: Delete dead code
  - Delete router_engine.rs (split contents now in obstacles + vg_3d + astar_3d)
  - Delete bga_fanout.rs (folded into padstack discount)
  - Delete power_vias.rs (folded into router.rs as 30-line function)
  - Delete the per-layer loop, post-hoc endpoint via insertion, multi-via retry
  - Tests: still pass
  - Pipeline: still works, much smaller crate

Phase 8: Diff pair offset-twin
  - router.rs: route P first, generate offset N, validate
  - Bonus reservoir fallback to coupled A*
  - Tests: diff pair routing produces matched-length parallel traces

Phase 9: Tune cost defaults & negotiation
  - Run pipeline, observe via count + failed net count
  - Adjust via_cost matrix until 0 dangling
  - Adjust negotiation_multiplier until convergence in <= 5 iters
  - Final acceptance: 0 shorts, 0 dangling, <= 5 failed nets
```

### Risk hot spots

1. **Phase 6 is the cliff.** Everything before Phase 6 is dark code; Phase 6 flips the switch. Mitigation: keep old router functions in place for one commit so we can flip back via revert. The `tests/real_board.rs` test in Tier 2 must pass *before* Phase 6 commits.

2. **Heuristic admissibility bugs are silent.** If `h > true_cost`, A* still finds a path but it's not optimal — you only notice via slightly worse routes. Mitigation: dedicated test in `astar_3d_test.rs` runs random graphs and verifies `h(s) ≤ shortest_path(s, goal)` for sampled goals. Run on every CI build.

3. **Padstack-fit clearance bugs.** If `via_fits_at` is too permissive, vias collide → DRC shorts. If too strict, no vias placed → routing fails. Mitigation: deterministic test fixtures with known-good and known-bad placements.

4. **Performance regression.** L=4 with via edges could blow A* node count 4–10×. Mitigation: Phase 6 must measure end-to-end runtime; if > 6 min, immediately add lazy via-edge construction (only enumerate via edges for nodes the search actually visits) before Phase 7.

5. **BGA fanout collapse.** "Fanout = padstack discount + sort BGAs first" is the most speculative claim. If A* doesn't naturally produce 2-coloring patterns, BGA escape will fail. Mitigation: compare BGA fanout result before/after on real board test; if fanout coverage drops, restore `bga_fanout.rs` as a pre-pass and revisit.

6. **Diff pair quality.** Offset-twin can be naive about bend matching. If quality degrades vs current KiCadRoutingTools-based diff routing, we keep the old diff pair pre-pass and fold it in later. (Phase 8 is the latest phase precisely because it's the most likely to regress.)

### Rollback plan

Each phase = one commit (or commit set). `git revert <phase-commit>` returns to previous phase. Phase 6 specifically: keep old router functions in scope for that commit; revert restores them.

### Definition of done

- All Phase 9 metrics met (Tier 3 acceptance)
- `cargo test --workspace` passes
- `mise run kicad:build` produces a clean board
- Crate LOC ≤ 4,800 (target ~4,005)
- Render diff vs main reviewed by user

## Out of scope

- Replacing the analytical placer (`scripts/kicad/placer/analytical.py`) — separate work
- Modifying the WASM SA placer (`crates/router/src/placer.rs`) — kept as-is
- Joint A* over `(node_p, node_n)` for diff pairs — too slow, not pursued
- Full topological/rubber-band sketch routing à la TopoR — out of scope, much bigger rewrite
- Auto-tuning the cost matrix via search — manual tuning in Phase 9 is sufficient
- HDI advanced features beyond blind/buried (sequential lamination, any-layer microvia stacks)
- Crosstalk-aware routing (vertical trace spacing model)
- Length matching beyond what existing diff pair routing already does

## References

- FreeRouting MazeSearchAlgo: github.com/freerouting/freerouting `src/main/java/app/freerouting/autoroute/MazeSearchAlgo.java`, `expand_to_other_layers()` ~lines 545–625
- FreeRouting ExpansionDrill: same repo, `ExpansionDrill.java` (`first_layer`, `last_layer`, `room_arr[]`, `calculate_expansion_rooms()`)
- FreeRouting via cost matrix: `AutorouteControl.java` (`add_via_costs: ViaCost[]`, nested `to_layer: int[]`)
- KiCadRoutingTools: github.com/drandyhaas/KiCadRoutingTools — per-layer grid A*, scalar `--via-cost`
- Y.-W. Chang lecture 6 (canonical multi-layer maze): cc.ee.ntu.edu.tw/~ywchang/Courses/EDA/lec6.pdf
- V-GR (modern 3D global routing, ASPDAC 2024): cse.cuhk.edu.hk/~byu/papers/C191-ASPDAC2024-VGR.pdf
- TopoR/Dayan rubber-band sketch dissertation
- Current router files referenced throughout: `crates/router/src/router_engine.rs`, `router.rs`, `bga_fanout.rs`, `power_vias.rs`, `geometry.rs`, `debug_viz.rs`, `placer.rs`

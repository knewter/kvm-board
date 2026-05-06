# Unified PCB Place-and-Route Engine — Design Spec

**Date:** 2026-05-06
**Status:** Draft for implementation
**Scope:** New parallel `pcb-engine` binary that replaces the loosely-coupled placer/router/pipeline split with a single coupled-stage engine over a shared world model. Validated on `hardware/design/kehvm.toml`; designed to generalize to any DesignGraph board.

## Goal

Make placement decisions accountable to routing outcomes by giving every stage of the pipeline access to the same world model and a structured, transactional feedback contract. Eliminate the current pattern where placement commits, hands geometry to the router, and the router spends minutes attempting microsurgery to fix placement-induced bottlenecks.

Concretely:
- Placement must optimize a routability cost that *predicts* router pain (pin-access feasibility, congestion, failure heatmaps), not just HPWL/density.
- Routing failures must propagate back to placement as concrete constraints (`RespreadRegion`, `RespreadCluster`, `ReescapePackage`), inside one round, transactionally.
- Board shrink must be a first-class engine concern, not an outer black-box rerun, and must support non-rectangular outlines.

## Background and Motivation

The current pipeline is loosely coupled:

1. The analytical placer optimizes mostly geometry (HPWL, density, edges, modules).
2. The router later discovers blocked BGA/HDMI/CSI escape lanes.
3. Top-level direct-patch ECO repair tries to move traces/vias/nets locally.
4. The placer never receives "move this cluster apart by 0.3mm because these pads lost legal escape sites."

Recent shrink attempts on the kvm carrier confirm the limit: at `91.2×102.7mm` the engine reaches `0 DRC / 3 unconnected` and ECO repair times out at 1500s on dense HDMI/CSI/AVDD/DDC blocker clusters. Memory entries `feedback_diff_pair_n_padstack_wall.md`, `feedback_seed_sweep_proves_structural_wall.md`, and `feedback_pinswap_proves_capacity_wall.md` document the structural nature of the wall: the placement induces an irrecoverable bottleneck, and no router-only repair can fix it.

The 2026-04-26 routability-driven minimization spec (`docs/superpowers/specs/2026-04-26-routability-driven-board-minimization-design.md`) proposed seven workstreams of incremental hardening. Several were partially landed (failure classifier, dense-package extraction, hardening-order fix), several were gated experiments that regressed (full plane reservations, geometry sanitizer, expanded plane exits, DRC geometry feedback). The pattern is clear: incrementally bolting routability-awareness onto a fundamentally decoupled architecture has hit diminishing returns.

This spec proposes a unified single-engine rewrite.

## SOTA References

Patterns explicitly adopted from prior art:

- **OpenROAD / RePlAce** — analytical global placement with electrostatic density model, congestion-driven overflow targeting, FastRoute-derived congestion as placer cost.
- **DREAMPlace** — pin-access feasibility scoring at dense pad clusters; the GPU FFT density solve is *not* adopted (non-determinism on CUDA `scatter_add_`).
- **FastRoute / NCTU-GR** — g-cell maze global router with monotonic + 3-bend refinement, integrated layer assignment, PathFinder-style negotiated congestion.
- **TritonRoute / KiCad PNS / FreeRouting** — detailed-router patterns already partially present in our existing router (negotiated congestion, push-and-shove with PNS legality).
- **Coloquinte + Coriolis** — single shared netlist+geometry world model, transactional commits, structural-sharing snapshots.
- **VPR / Pathfinder** — negotiated-congestion loop where conflicts are allowed early and penalized iteratively, not hard-blocked.
- **JITX** — feedback expressed as concrete component repositioning, not opaque router-side constraints.
- **Altium Situs** — topological autorouting strategy as a coordinator over multiple routing primitives.
- **Clipper2 / `geo`** — robust polygon offset for non-rectangular outline shrink.
- **FLUTE** — deterministic rectilinear Steiner trees for RUDY congestion and global router decomposition.

## Non-Negotiable Requirements

- No board-specific net names, refs, pad names, or coordinates anywhere in the engine.
- Plane-backed nets are discovered from stackup annotations like `In3.Cu:+3V3`.
- Dense-package handling is by pad pitch/count/area, not reference names.
- Edge connectors and mechanical keepouts come from constraints and footprint geometry.
- Fully deterministic given `(designgraph, seed, knobs)`. Determinism is CI-enforced.
- The legacy pipeline (`mise run pipeline:zero`) keeps producing the current 102.7×91.4mm clean baseline at every phase boundary until cutover.

## Architecture Overview

```
                    ┌─────────────────────────────────────┐
                    │       SpatialWorld (oracle)         │
                    │ pads, tracks, vias, planes, escapes,│
                    │ keepouts, reservations, congestion, │
                    │ heatmap, board polygon + SDF        │
                    │ — every object has owner+commit_state│
                    └─────────────────────────────────────┘
                              ▲   ▲   ▲   ▲   ▲
                              │   │   │   │   │  (all stages query+mutate one world)
                              │   │   │   │   │
   TOML / DesignGraph         │   │   │   │   │
        │                     │   │   │   │   │
        ▼                     │   │   │   │   │
   ┌──────────────┐           │   │   │   │   │
   │ Constraint   │           │   │   │   │   │
   │ normalizer   │           │   │   │   │   │
   └──────┬───────┘           │   │   │   │   │
          ▼                   │   │   │   │   │
   ┌──────────────┐           │   │   │   │   │
   │ Routability- │ ──────────┘   │   │   │   │
   │ aware placer │
   └──────┬───────┘
          ▼
   ┌──────────────┐
   │ Dense-pkg    │ ──────────────┐
   │ escape       │   feedback: pad-access infeasible → placer
   │ allocator    │
   └──────┬───────┘
          ▼
   ┌──────────────┐
   │ Global router│ ──────────────────┐
   │ (FastRoute-  │   feedback: g-cell overflow → placer/escape
   │  style)      │
   └──────┬───────┘
          ▼
   ┌──────────────┐
   │ Detailed     │ ──────────────────────┐
   │ router (PNS  │   feedback: blocker cluster → placer/escape/global
   │  shove + neg.│
   │  congestion) │
   └──────┬───────┘
          ▼
   ┌──────────────┐
   │ Validator +  │   diagnostics: failures, slack-per-edge, heatmap
   │ commit       │
   └──────┬───────┘
          ▼
   ┌──────────────┐
   │ ShrinkAdvance│   propose tighter outline → re-run round transactionally
   └──────┬───────┘
          ▼
     KiCad PCB
```

Five solver stages plus two helpers, all reading and mutating one `SpatialWorld`. Each stage is transactional: it opens a snapshot, mutates the world, and either commits (next stage runs) or aborts with structured `Feedback` (orchestrator routes to the appropriate prior stage). Shrink is a stage, not an outer driver.

## Data Model: `SpatialWorld`

The world is one Rust struct that owns every spatial object on the board. All stages take `&mut SpatialWorld` and use a small set of typed query/mutate APIs. No ad-hoc collections, no parallel "router internal state vs. placer output."

### Object types

Every variant carries `id`, `owner: Owner`, `commit: CommitState`, `source: Stage`:

```rust
enum WorldObject {
    Component { ref_des, footprint_id, pos, rotation, layer, courtyard, pads: Vec<PadId> },
    Pad        { component, name, net, layer_set, shape, plane_drop_layer: Option<Layer> },
    Track      { net, layer, polyline, width },
    Via        { net, span: (Layer, Layer), pos, padstack_id, drilled_pad: Option<PadId> },
    PlaneDrop  { net, plane_layer, pad },
    Reservation{ owner: Stage, region: Polygon, layers: LayerSet, kind: ReservationKind, expires_at: Stage },
    Keepout    { region, layers, source: KeepoutSource },
    BoardEdge  { polygon: Polygon },  // polyline, possibly multi-loop with cutouts
}

enum CommitState { Provisional, Committed, RippedUp }
enum Owner       { Stage(Stage), Net(NetId), Component(RefDes), DensePackage(PkgId) }
enum Stage       { Place, Escape, GlobalRoute, DetailedRoute, PostRoute }
```

Component rotation is a continuous `f32` (or `f64`) in radians. Not quantized, not snapped at legalization, not constrained to 45° steps unless the user supplies an explicit rotation constraint in DesignGraph.

### Queries

The only API surface for collision, congestion, and escape feasibility:

- `query_segment(line, layer, clearance) -> Vec<WorldObject>`
- `query_via(span, pos, padstack) -> Vec<WorldObject>` — same-net traversable iff actually electrically merged
- `query_pad_access(pad) -> PadAccess { legal_escape_dirs, legal_via_spans, blocked_by }`
- `query_gcell(coords) -> GCellState { capacity, demand, history }`
- `query_dense_package(pkg) -> EscapeState`
- `query_edge_sdf(point) -> f32` — signed distance to the board polygon (negative outside)
- `query_edge_slack() -> Vec<(SegmentId, f32)>` — per-edge-segment minimum distance to any committed object

### Congestion model

Lives in the world, not a stage:
- 2D grid of g-cells per signal layer; capacity computed from layer pitch and obstacles.
- `demand` updated transactionally when nets are routed, decremented on rip-up.
- `history` is the Pathfinder negotiated-congestion cost; bumped per overflow iteration; never decreases within a place→route round.
- `pin_access_supply` per dense-package edge — separate from g-cell capacity because BGA escape is dominated by pad-pitch geometry, not signal-layer pitch.

### Failure heatmap

Third routability signal, stored in world for placer feedback:
- Per round, the validator records geometric footprints of unrouted nets, blocker clusters, plane-via failures, and diff-pair fallbacks as decaying repulsive fields.
- Decay is per-round (50% default), so the placer sees stable signal across a single solve.

### Board polygon and SDF

- `BoardEdge.polygon` is an arbitrary polyline, possibly with internal cutouts. Rectangular, L-shaped, custom enclosure outlines are all just polygons.
- A signed-distance-field over the polygon is precomputed and cached; refreshed only when the polygon changes (i.e., on `ShrinkAdvance` commit).
- The SDF is consumed by the placer (edge-pressure cost), the escape allocator (don't propose escapes that exit the board), and the validator (per-edge-segment slack).

### Determinism contract

- World is deterministic given `(designgraph, seed, knobs)`.
- All ordered iteration uses sorted keys (RefDes, NetId, PkgId), never HashMap iteration order.
- All RNG draws go through a single seeded `WorldRng` whose draws are logged for replay.
- Snapshots use structural sharing (immutable arena + diff log), not deep clones, so they are cheap.

### Explicitly deferred

- GPU acceleration of the placer's density solve. DREAMPlace-style FFT density is faster but non-deterministic on CUDA `scatter_add_`. Start CPU-only; revisit only if placer time dominates.

## Stages and Transaction Model

Each stage is a function `fn run(&mut SpatialWorld, &Knobs) -> StageOutcome`. The orchestrator is a small loop that routes outcomes.

### Stage list

| # | Stage | Reads | Writes | Can request |
|---|---|---|---|---|
| 1 | Constraint normalize | DesignGraph | Components(provisional), Keepouts, BoardEdge, Reservations(stackup planes) | — |
| 2 | Routability-aware place | full world | Components(committed), congestion estimates | — |
| 3 | Dense-package escape allocator | full world | PlaneDrops, Vias(provisional), Reservations(escape corridors) | `RespreadCluster` → Place |
| 4 | Global route (FastRoute-style) | full world | g-cell demand, topological route plan per net | `RespreadRegion(box)` → Place; `ReescapePackage(pkg)` → Escape |
| 5 | Detailed route (PNS shove + neg. congestion) | full world | Tracks, Vias(committed), PlaneDrops(committed) | `RipupNet`, `EscalateRegion` → Global; `RespreadRegion` → Place |
| H1 | Validator | full world | Failure heatmap, structured diagnostics | — |
| 6 | ShrinkAdvance | full world | BoardEdge | (re-runs round transactionally) |

### `StageOutcome`

```rust
enum StageOutcome {
    Committed,                              // proceed to next stage
    NeedsRework(Vec<Feedback>),             // structured asks for prior stages
    HardFailure(FailureClass, Diagnostics), // outer loop only — no in-round recovery possible
}

enum Feedback {
    RespreadRegion { bbox, urgency, reason },
    RespreadCluster { components, min_separation, reason },
    ReescapePackage { pkg, forbidden_dirs, reason },
    ReorderNets(Vec<NetId>),
    BumpHistory { region, layer, amount },
    PinSwap { component, pad_a, pad_b, reason },
}
```

Each variant maps 1:1 to known router pain we already track. Anything new the router learns must be expressible here, or it stays in router-internal state.

### Transaction model

Each stage takes a snapshot id from the world before mutating. On `Committed`, the snapshot is dropped. On `NeedsRework`, the world rolls back to the snapshot and the orchestrator dispatches feedback. Snapshots are structural-sharing (immutable arena + diff log) — not deep clones — so they are cheap.

**Why transactional:** the current direct-patch ECO repair times out because it cannot safely propose "move U5 by 0.3mm AND reroute four nets" as one atomic change. With snapshots, exactly that is one transaction; if the resulting world has worse score, it rolls back.

**Rollback granularity:** per stage, not per net. A net-level rip-up inside the detailed router is the router's own concern (it happens all the time during PNS shove); only stage-level outcomes hit the orchestrator.

### Orchestration loop

```text
fn run_engine(world):
    for round in 0..max_rounds:
        outcome = run_stage(Place, world)

        for stage in [Escape, GlobalRoute, DetailedRoute]:
            outcome = run_stage(stage, world)
            match outcome:
                Committed -> continue
                NeedsRework(feedback) ->
                    apply_feedback_to_lowest_relevant_stage(feedback, world)
                    rollback_world_to(stage)
                    break  // restart from that stage next round
                HardFailure -> return Err

        outcome = run_stage(Validator, world)
        if outcome.clean:
            outcome = run_stage(ShrinkAdvance, world)
            match outcome:
                Committed   -> continue (next round with smaller outline)
                NeedsRework -> rollback shrink, try other axis/segment
                HardFailure -> return Ok (cannot shrink further)
        else:
            feed validator diagnostics into placer heatmap, next round
```

**Bounded fairness:** each stage may issue feedback at most `K=3` times per round to its prior stage before the orchestrator escalates to higher-blast-radius feedback (Respread → ReescapePackage → ReorderNets → HardFailure).

**Termination guarantee:** rounds are bounded; per-round feedback is bounded; each round either improves a monotone score (failed-net count + DRC + congestion-overflow) or the run is declared `HardFailure(NoMonotonicProgress)`. Today's pipeline lacks this contract — more rounds can monotonically *worsen* results.

### What this changes vs. today

- The 4306-line `pipeline/orchestrate.rs` becomes the orchestration loop above (a few hundred lines) plus per-stage modules.
- `feedback.rs`'s 1988 lines collapse: the geometric heatmap moves into `SpatialWorld`; the rest becomes `Feedback` variants.
- ECO/direct-patch repair *disappears as a top-level concept*. It is replaced by detailed-router feedback (`RespreadRegion` + `RipupNet`) handled inside the round loop, transactionally.

## Integrated Shrink and Non-Rectangular Outlines

Shrink is not an outer black-box driver. It is a stage in the same transaction model, and it works for arbitrary polygons.

### World support (already present in the data model)

- `BoardEdge.polygon` — arbitrary polyline, possibly multi-loop.
- `EdgePressure { target_bbox_or_polygon, urgency: f32 }` in `Knobs` — placer reads this every round.
- `ShrinkBudget { step_mm, min_step_mm, min_bbox_or_polygon, mode: ShrinkMode }` — engine's permission to shrink.

### `ShrinkAdvance` stage

Runs only after the validator declares clean. Picks the bottleneck region using validator diagnostics (where do failed-route footprints, blocker clusters, and high-history g-cells cluster?), opens a transaction, and:

1. Shrinks the polygon according to `ShrinkMode`.
2. Marks any object intersecting the new polygon as `Provisional`.
3. Re-runs Place→Escape→GlobalRoute→DetailedRoute→Validator inside the transaction. The same `NeedsRework` feedback machinery applies.
4. **Commit** if the validator stays clean → repeat with the new polygon.
5. **Rollback** if any stage `HardFailure`s or feedback budget is exhausted → restore previous polygon, mark this segment/axis "tried", try the next ranked one.
6. Stop when all candidates are tried, or `min_bbox_or_polygon` is hit, or `step_mm` falls below `min_step_mm`.

### `ShrinkMode`

| Mode | Behavior | When to use |
|---|---|---|
| `UniformOffset` | Erode entire polygon inward by `step_mm` (Clipper2 inset). | Default. Generic. |
| `PerEdgeSlack` | Validator ranks edge segments by slack. Shrink the slackest segment inward. Each segment tracks its own tried/locked state. | Bottleneck-directed. Best for tight irregular outlines. |
| `WrapToPlacement` | Re-derive the entire outline as the offset hull of all committed component courtyards + a configurable margin. | Minimum area, no shape constraint. |

Polygon offset uses Clipper2 or `geo`'s buffer ops. Concave corners can self-intersect at large offsets — handle by clamping `step_mm` to the local feature size.

### Outline as input

The user can supply a starting polygon (DXF, SVG, or TOML polygon spec). The engine treats it as `outline_max_envelope` — never grow past it, but free to shrink within. This matches how `enclosure/kvm-carrier.svg` constrains things today; the engine consumes it directly instead of inferring a bbox.

### Validator slack diagnostic is per-segment

Today's bottleneck-axis idea generalizes: validator reports slack per edge segment of the polygon. `PerEdgeSlack` shrink mode uses it directly. Other modes use it for telemetry.

### Explicitly deferred

- **Engine-proposed cutouts** (carve a hole out of the middle of the board). Possible extension of `WrapToPlacement` mode but adds complexity (cutout-vs-plane, cutout-vs-mechanical, manufacturing minimums) and not yet needed.
- **True curved edges.** The polygon model handles polyline approximations; manufacturers want polylines for CAM anyway.
- **Multi-board panelization.** Out of scope.

## Routability Cost: Placer Math and Global Router

This is where "placement does not cause grief for routing later" actually pays off. The placer's cost predicts router pain, and the global router measures it cheaply enough to run inside the placer's iteration loop in late rounds.

### Placer state and objective

Component state is `(x, y, θ)` — position and continuous rotation, all first-class optimization variables. All cost terms are differentiable analytically with respect to all three; the placer never uses finite-difference probes.

Objective:

```
Cost = w_hpwl · HPWL
     + w_dens · Density(target_overflow)        // RePlAce-style electrostatic density
     + w_pin  · PinAccessInfeasibility           // dense-package pad escape feasibility
     + w_rudy · RUDYOverflow                     // RSMT-derived congestion estimate
     + w_gr   · GlobalRouteOverflow              // real g-cell overflow (late rounds only)
     + w_heat · FailureHeatmap                   // prior-round router footprints
     + w_edge · EdgeSDFPenalty                   // shrink pressure
     + w_rot  · RotationCost                     // small regularizer toward 0°
```

Each term has a stage-of-rounds at which its weight ramps up. Early rounds use cheap terms (HPWL, density, pin-access, RUDY); late rounds add global-router and heatmap. This is the pattern from RePlAce / DREAMPlace ("congestion-driven" placement modes).

### Routability terms

**`PinAccessInfeasibility`** — the U5 BGA escape problem, made first-class.

For each dense package `pkg` (detected by pad-pitch < threshold AND pad count > threshold):
- Per-pad: enumerate legal escape candidates (in-pad microvia, dogbone in 8 directions, plane drop) given `pkg.pos`, `pkg.rotation`, and current obstacles.
- Per-pad: count of *feasible* candidates. Score `= Σ_pad max(0, min_required − feasible_count)^2`.
- Analytical gradient w.r.t. `(pkg.x, pkg.y, pkg.θ)`: pad world-positions are differentiable in θ via the rotation matrix; obstacle-avoidance terms are smoothed with sigmoid-style soft constraints that keep gradients well-defined.
- Weight ramps with each round; first round uses `min_required = 2` (relaxed), later rounds tighten.

**`RUDYOverflow`** — RSMT-based congestion.

- Build a rectilinear Steiner tree per net (FLUTE library, deterministic).
- Distribute each net's bounding box uniformly over the same g-cell grid the global router uses.
- Per g-cell: `overflow = max(0, demand − capacity)`, summed and squared.
- Cheap (~ms for 50-component boards). Captures crowded routing channels before any actual route is attempted.

**`GlobalRouteOverflow`** — real g-cell overflow from a fast global routing pass.

- Run FastRoute-style (or simpler: maze + Pathfinder) over the g-cell grid.
- Result: actual edge demand per g-cell edge.
- Feed `Σ overflow²` into the placer cost.
- Only enabled in late rounds because it costs hundreds of milliseconds.
- Determinism: deterministic given (world, seed); no hash iteration.

**`FailureHeatmap`** — memory of router pain.

- After each detailed-router round (whether validator clean or not), the world has a heatmap layer.
- Placer reads heatmap as a per-region repulsive potential.
- 50% decay per round so the heatmap does not dominate after several rounds.

### Global router (stage 4)

FastRoute-style: 2D maze on g-cells with layer assignment.

1. **G-cell grid** sized to BGA pad pitch (~0.5–1.0mm), per signal layer.
2. **Steiner tree** per net (FLUTE), edges decomposed into g-cell paths.
3. **Maze with Pathfinder cost**: `cost(edge) = base + history(edge) · α + pres_factor · max(0, demand − capacity) · β`.
4. **Iterations**: route → measure overflow → bump history on overflowed edges → rip-up overflowed nets → reroute. Standard PathFinder loop.
5. **Layer assignment** integrated (not a separate post-pass): each g-cell edge has a layer; layer transitions cost via penalty.
6. **Output**: per-net topological path through g-cells. The detailed router consumes this as a soft guide, not a hard constraint.

Key SOTA crib: in OpenROAD's flow, FastRoute's congestion map is what RePlAce reads to decide where to spread. We replicate that exact loop.

### Detailed router (stage 5)

The existing 3D VG router with PathFinder negotiated congestion + recursive shove with PNS legality + padstack-per-span, rewired:

- Reads the `WorldObject` arena, not its own internal collections.
- Reads the global router's per-net path as a soft guide (low-cost corridor).
- Emits structured `Feedback`, no more direct-patch ECO at top level.
- Internal rip-up/reroute stays internal; only stage-level outcomes hit the orchestrator.

The router's algorithms (negotiated congestion, padstack-per-span, BGA escape, recursive shove) are SOTA-class already. The rewrite is the *seam* (object ownership, transaction support, feedback emission), not the algorithms. This is the only solver that survives Phase 4 with its core untouched.

### Determinism

Every cost term is deterministic given `(world, seed)`. RNG comes from `WorldRng` only. Steiner tree (FLUTE) is deterministic. Maze tiebreaks use sorted keys. No HashMap iteration over costs.

### Performance budget

| Term | Cost | When |
|---|---|---|
| HPWL, Density | ms | every iter |
| PinAccessInfeasibility | ~10ms | every iter (memoized on a fine `(pkg, x, y, θ)` grid; committed values stay continuous) |
| RUDY | ~5ms | every 10 iters |
| GlobalRouteOverflow | ~200ms | every 100 iters, late rounds only |
| FailureHeatmap | μs | every iter (precomputed grid lookup) |
| Detailed router | seconds–minutes | once per round |

Target: full pipeline ≤ current `pipeline:zero` baseline of 752s on the kvm board.

## Testing and Benchmark Strategy

The biggest risk is silently regressing the 102.7×91.4mm clean baseline. Memory `feedback_commit_regularly.md` already has us burned by uncommitted router edits.

### Three levels of test

**Level 1 — synthetic unit fixtures** (cheap, fast, deterministic, run on every `cargo test`):
- `SpatialWorld` invariants: every mutation preserves owner+source+commit; snapshots round-trip cleanly; rollback restores arena exactly.
- Per-stage isolated tests: 4-component synthetic boards; assert each stage's outputs.
- Per-cost-term tests: pin-access infeasibility on a 4×4 BGA with one obstructed direction returns the expected `(x, y, θ)` gradient.
- Global router fixtures: 5×5 grid with deliberate over-capacity edge, assert PathFinder converges.
- Shrink stage: synthetic rectangular board, assert `UniformOffset` mode shrinks correctly and rolls back when an axis cannot fit.
- Polygon-edge fixtures: L-shaped outline, assert SDF computes correctly and per-segment slack ranks segments right.

These are hand-built fixtures, not kvm-derived. They protect the engine from regressions, not the board.

**Level 2 — kvm board golden** (slow, runs pre-merge and on `mise run pcb-engine:bench`):
- Deterministic golden: `pcb-engine` on `kehvm.toml` with seed 42, edge `102.7×91.4`, `min_bbox = current_promoted` → must produce 0 DRC / 0 unconnected.
- Stored as a `bench-results/<git_sha>-engine-baseline-s42.json` lockfile. CI compares.
- Includes structured diagnostics (unrouted nets, blocker classes, escape stats, shrink trace) so regressions point at *which stage* broke.
- A second golden at the current shrink boundary (whatever `pcb-engine` validates as smallest) — locks in shrink wins.

**Level 3 — cross-board sweep** (slowest, run at milestones):
- Run on the existing sub-projects (`pd-trigger`, `door-sec`, etc., per `project_subproject_pipeline.md`) plus 2–3 synthetic boards (a small sensor breakout, a midsize MCU board, a dense BGA stress test).
- Acceptance: each board reaches at least the quality of the legacy pipeline; no board regresses.

### Comparison harness

`mise run pcb-engine:bench-vs-legacy` runs both pipelines on the same TOML/seed and produces a side-by-side report: DRC, unconnected, vias, runtime, board area. This is the cutover gate — `pcb-engine` cuts over only when it wins or ties on every reported metric for kvm AND closes a smaller board.

### Determinism CI

A separate CI job runs `pcb-engine` on kvm with seed 42 *twice* and asserts byte-identical `WorldRng` log + byte-identical final `kicad_pcb`. Catches non-determinism early.

### Telemetry-as-test

The validator emits structured JSON: `failures_by_class`, `slack_per_edge_segment`, `feedback_count_per_stage`, `shrink_attempts`, `rollback_count`. Diff-compared between runs. Even on a clean run, if `feedback_count` doubles, that is a quiet regression worth catching before it becomes a dirty run on a tighter board.

### What is NOT tested

- KiCad GUI rendering — out of scope; we trust kicad-cli DRC.
- Manufacturing DFM rules beyond what kicad-cli validates — handled by the JLCPCB skill at order time.
- Physical signal integrity — out of scope for this engine.

## Migration Plan

The contract is **big-bang on a parallel binary**: the legacy pipeline keeps running, deterministic, validated, the entire time. `pcb-engine` lives next to it until it wins on the comparison harness, then the legacy code is deleted.

All work happens directly on `main`. No long-running branches, no worktrees (per `feedback_no_worktrees.md`). Each phase is a sequence of commits on `main`, gated by phase-end checks before moving on.

### Crate layout

```
crates/
  designgraph/        # unchanged — both engines read from here
  pcb-world/          # NEW — SpatialWorld, snapshots, queries, congestion model, SDF
  pcb-placer-v2/      # NEW — analytical placer with continuous (x, y, θ), routability cost
  pcb-global-router/  # NEW — FastRoute-style g-cell maze + PathFinder
  pcb-escape/         # NEW — coordinated dense-package escape allocator
  pcb-engine/         # NEW — orchestrator, stage contracts, transactions, ShrinkAdvance, validator wiring
  router/             # legacy detailed router — kept; rewired in Phase 4
  placer/             # legacy analytical placer — kept until cutover, then deleted
  pipeline/           # legacy orchestrator — kept until cutover, then deleted
```

`router` is the only legacy crate that survives cutover; its core algorithms stay, only the seam changes.

### Phases

**Phase 0 — Foundation (no behavior change)**
- Add `pcb-world` crate with `SpatialWorld`, object types, snapshot/rollback, query APIs.
- Add `pcb-engine` crate with the empty orchestrator and stage trait.
- Hook up `cargo test` for Level-1 unit fixtures.
- *Exit gate:* world model has 100% unit coverage; `mise run pipeline:zero` still produces baseline.

**Phase 1 — New placer in isolation**
- Implement `pcb-placer-v2` against `pcb-world`. Cost terms: HPWL, density, pin-access infeasibility, RUDY, EdgeSDF, rotation.
- Wire `pcb-engine` Phase-1 mode: Place → write to `pcb-world` → export to KiCad → handed to *legacy* detailed router for routing.
- New `mise run pcb-engine:phase1` benchmark; legacy `pipeline:zero` untouched.
- *Exit gate:* placer-v2 places kvm at 102.7×91.4 with HPWL within 5% of the legacy placer, no overlaps, all components inside outline. Legacy `pipeline:zero` unchanged.

**Phase 2 — Escape allocator**
- Implement `pcb-escape` reading dense-package detection from `pcb-world`. Coordinate signal/diff-pair/plane drops; emit reservations.
- Wire Phase-2 mode: Place → Escape → legacy detailed router (consumes reservations).
- *Exit gate:* escape allocator produces same-or-better dense-package coverage than legacy `power_vias` + BGA fanout, on kvm and synthetic 4×4 / 6×6 / 0.5mm-pitch BGA fixtures.

**Phase 3 — Global router + full feedback loop**
- Implement `pcb-global-router` (FastRoute + PathFinder). Add `GlobalRouteOverflow` and `FailureHeatmap` to placer cost.
- Wire Phase-3 mode: Place → Escape → GlobalRoute → legacy detailed router with global-route corridors as soft guides. Round-loop with feedback, transaction snapshots, monotonic-progress termination.
- *Exit gate:* engine reaches 0/0 on kvm at 102.7×91.4 deterministically. Comparison harness shows engine ≥ legacy on every metric.

**Phase 4 — Detailed router rewire**
- Refactor `router` crate to read `pcb-world` directly instead of its current internal collections. Algorithms unchanged. Emit structured `Feedback`. Remove direct-patch ECO from top level — all repair goes through stage feedback.
- *Exit gate:* legacy `pipeline:zero` deleted in this phase; `pipeline` and `placer` crates removed.

**Phase 5 — Integrated shrink**
- Implement `ShrinkAdvance` stage with `UniformOffset`, `PerEdgeSlack`, `WrapToPlacement` modes. Polygon offset via Clipper2 or `geo`.
- *Exit gate:* engine closes a smaller-than-102.7×91.4 board on kvm autonomously, deterministically, in one invocation.

**Phase 6 — Cleanup**
- Move `pcb-engine` to be the default for `mise run kicad:pipeline` and `mise run pipeline:zero`.
- Update `CLAUDE.md` and project docs.

### Per-phase risk gates

Every phase has a hard gate before its closing commits land on `main`:

1. Legacy `pipeline:zero` (seed 42, kvm, 1 round, 2000 iters) still produces 0 shorts / ≤10 unconnected, identical to the pre-phase baseline. Fail-stop if regressed.
2. New `pcb-engine:phase{N}` produces a deterministic golden (run twice, byte-identical).
3. Determinism CI green.

### Estimated scope

| Phase | Scale |
|---|---|
| 0 | small — data model + scaffolding |
| 1 | medium — analytical placer rewrite is the bulk |
| 2 | medium — escape allocator with diff-pair / plane integration |
| 3 | medium-large — global router is the new big chunk |
| 4 | medium — mostly mechanical refactor + Feedback wiring |
| 5 | small-medium — shrink stage + polygon offset |
| 6 | small — cleanup |

Multi-week effort with intermediate checkpoints at every phase. Pausable at any phase boundary because the legacy pipeline keeps working.

### Commit discipline

- Each phase merges its work to `main` in a sequence of small commits, with the phase-end gate run before the closing commit.
- Within a phase, commit per-stage gate passes (per `feedback_commit_regularly.md`).
- Phase 6 deletes the legacy crates in one commit; until then, both engines coexist on `main`.

## Acceptance Criteria

Generic acceptance:

- No board-specific names or coordinates in engine logic.
- Determinism CI green: byte-identical output on repeated seed-42 runs.
- New tests use synthetic boards/components plus the kvm benchmark.
- Existing clean board remains 0 DRC / 0 unconnected throughout migration.
- Every stage emits diagnostics consumable by validator and benchmark classification.

kvm acceptance:

- Maintain 102.7×91.4mm as clean fallback at every phase.
- After Phase 5: `pcb-engine` autonomously closes a smaller clean board than 102.7×91.4mm in a single invocation, OR produces a classified proof of the blocking category.

Cross-board acceptance:

- `pcb-engine` produces clean boards for all sub-projects (`pd-trigger`, `door-sec`, etc.) at least as quickly and cleanly as the legacy pipeline.

## Explicitly Rejected Approaches

- **Hard-precommitting plane drops before signal routing.** Already rejected in the prior spec; benchmark data confirms it regresses on tight boards. Plane access is a soft reservation through the escape allocator.
- **Single solver over place+escape simultaneously** (joint annealer / MILP). Considered and rejected in favor of coupled stages with a shared world model: easier to keep deterministic and fast, easier to debug, matches the OpenROAD/Coloquinte pattern that has the strongest empirical track record.
- **Salvage-and-rewire only** (keep both legacy solvers, only rebuild the seam). Considered and rejected: the analytical placer is the weak link (rotation-blind in practice, no native pin-access cost), and rewriting only the seam leaves the placer's cost function unable to consume the new routability signal.
- **GPU FFT density solve.** Faster but non-deterministic on CUDA `scatter_add_`. Determinism is non-negotiable.
- **Quantized rotation** (45° steps, snap-on-legalize). Modern PCB tooling supports continuous rotation; quantization throws away placer signal and is unnecessary.
- **Outer black-box shrink driver.** Replaced by integrated `ShrinkAdvance` stage that shares the world model and feedback machinery. The benchmark harness still does seed sweeps, but each invocation is one engine run that internally finds the smallest validated outline.

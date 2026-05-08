# PCB Engine — Phase 4 (Detailed Router Rewire) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Wire the legacy `pcb-router` crate (the SOTA-class 3D VG router with PathFinder negotiated congestion + recursive shove + padstack-per-span) to read from and write to `pcb-world`. Use the global router's per-net g-cell paths from Phase 3 as soft guides. Achieve the spec's `0 DRC / 0 unconnected` on kvm at 102.7×91.4mm, deterministically, and equal-or-better than the legacy `pipeline:zero` baseline.

**Architecture:** Phase 4 takes the **adapter-around-legacy** approach rather than rewriting the router. The legacy `pcb-router::route_design_v2(&DesignGraph, &RoutingConfig) -> RoutingResult` is preserved unchanged. A new stage `Phase4DetailedRouterStage` lives in a new `pcb-detailed-router` crate; it:
1. Reads `SpatialWorld` (Components, Pads with nets+offsets, BoardEdge, Phase 3 Provisional Tracks).
2. Builds an in-memory `DesignGraph` snapshot reflecting that world (placement positions, pin refs, dense-package annotations).
3. Builds a `RoutingConfig` (padstack list, BGA discount nets, soft guide hints from Phase 3 g-cell paths).
4. Calls `route_design_v2`.
5. Translates `RoutingResult` → `WorldObject::Track`/`Via` with `Source: Stage::DetailedRoute`, `Commit: Committed`.
6. Returns `StageOutcome::Committed` if the router succeeded, or `NeedsRework(Vec<Feedback>)` if the router reports unrouted nets / DRC violations.

This avoids touching the 30+ algorithmic modules in `crates/router/`. The risk is the adapter — making sure the DesignGraph snapshot is faithful enough that the router behaves as it did when called via the legacy `pipeline:zero`.

**Spec:** `docs/superpowers/specs/2026-05-06-unified-place-route-engine-design.md` (Phase 4: "Detailed router rewire").

**Phase 3.5 baseline:** tag `pcb-engine-phase3.5` (commit `79ec553`). Known follow-up: `commit_allocation` perf regression on kvm Phase 3 mise smoke (>10 min vs. 70s pre-fix). Phase 4 should not depend on the mise smoke for verification — use the unit-style kvm gate which doesn't go through the round loop multiple times.

---

## Phase 4 Acceptance (exit gate)

- New stage `Phase4DetailedRouterStage` runs in `pcb-engine --phase=4` after Phase1+Phase2+Phase3.
- New `mise run pcb-engine:phase4 42` produces a `.kicad_pcb` that, when validated by `kicad-cli sch erc` and `kicad-cli pcb drc` (or equivalent), passes with `0 errors`.
- The kvm Phase 4 smoke gate asserts:
  - All routable nets (those with ≥2 pads, ≥80% of which are in dense packages today, more with non-dense pads included) get committed Tracks from `Stage::DetailedRoute`.
  - Total committed track count is reasonable for kvm (target: within 50% of legacy `pipeline:zero`'s track count — both pipelines should produce similar route geometry on the same TOML).
- Phase 1.5/2/2.5/3 kvm gates still pass.
- Legacy `mise run pipeline:zero` still produces `0 DRC / 0 unconnected`.
- Determinism: run twice, .kicad_pcb byte-identical OR all routes byte-identical (trivial format differences in metadata are acceptable).
- Tag: `pcb-engine-phase4`.

---

## File Structure

### New crate `crates/pcb-detailed-router/`

```
Cargo.toml
src/
  lib.rs                 — re-exports
  world_to_designgraph.rs — SpatialWorld → DesignGraph snapshot
  result_to_world.rs     — RoutingResult → SpatialWorld objects
  config.rs              — Build RoutingConfig from DesignGraph + Phase 3 guides
  stage.rs               — Phase4DetailedRouterStage
tests/
  world_to_dg_test.rs    — round-trip: synthetic world → DG → routes preserved
  result_to_world_test.rs
  stage_test.rs          — synthetic 2-net world end-to-end
  kvm_smoke_test.rs      — `#[ignore]` kvm gate
```

### Modifications

```
crates/pcb-engine/
  Cargo.toml             — add pcb-detailed-router dep
  src/bin/pcb-engine.rs  — extend with --phase=4

mise.toml                — add pcb-engine:phase4 task
Cargo.toml (workspace)   — add pcb-detailed-router member
```

### NOT modified

`crates/router/` — its internals stay frozen. Phase 4 only USES the existing `route_design_v2` entry point. No edits to the algorithmic modules.

---

## Task 1: Scaffold `pcb-detailed-router` crate

Standard scaffold per Phase 0/2/3 pattern. Cargo.toml deps include `pcb-world`, `pcb-router` (path), `designgraph`, the usual serde/thiserror/etc. Add to workspace.

Commit: "Scaffold pcb-detailed-router crate".

---

## Task 2: SpatialWorld → DesignGraph adapter

**Files:**
- Replace stub: `crates/pcb-detailed-router/src/world_to_designgraph.rs`
- Create: `crates/pcb-detailed-router/tests/world_to_dg_test.rs`

### Goal

Convert a `&SpatialWorld` into a `DesignGraph` snapshot that the legacy router can consume. The DesignGraph must have:
- `board: Board` (width, height, layers, stackup, padstacks) — derived from world's BoardEdge polygon's bbox + the design's existing board record (passed in alongside the world).
- `components: Vec<Component>` with their `pins: IndexMap<String, String>` (pad_name → net) — derived from world's Pad objects.
- `placement: Some(Placement { positions: HashMap<RefDes, Position> })` — Component world positions from world.
- `nets: Vec<Net>` with pin refs — derived from grouping Pads by net.

### API

```rust
use pcb_world::SpatialWorld;
use designgraph::DesignGraph;

/// Snapshot the SpatialWorld into a DesignGraph the legacy router can consume.
/// `template` is the original DesignGraph loaded from TOML; we reuse its board
/// metadata (stackup, padstacks, net classes) verbatim. The world's Components
/// + Pads + their offsets reproduce the placement and pin-net mapping.
pub fn snapshot_to_designgraph(world: &SpatialWorld, template: &DesignGraph) -> DesignGraph;
```

### Implementation outline

1. Clone `template.board` for the board metadata.
2. Iterate world's `WorldObject::Component` to build `Vec<Component>`:
   - `ref_`: from `Component.ref_des`.
   - `value`, `mpn`, `model`, `subcircuit`: copy from template if a matching component exists; otherwise fill defaults.
   - `footprint`: from `Component.footprint_id`.
   - `pins`: built from world's `WorldObject::Pad` for that component (pad_name → net_name).
3. Build `Placement` from Component world positions (`pos`, `rotation_rad`, `layer`).
4. Build nets list from `BTreeMap<NetId, Vec<pin_ref>>` over Pads.

### Test

Synthetic 2-component world with 1 net spanning both → snapshot produces a DG with:
- 2 components, each with 1 pad mapped to the net.
- 1 net with 2 pin refs.
- Placement contains both components' positions.
- Board metadata copied from template.

Run-then-route smoke: snapshot the world, call `route_design_v2(&snapshot, &config)`, expect `RoutingResult.routes_ok > 0`. (Exact assertion can be loose; the point is the DG is well-formed enough that the router doesn't error out.)

Commit: "Implement SpatialWorld → DesignGraph snapshot".

---

## Task 3: RoutingConfig builder with Phase 3 soft guides

**Files:**
- Replace stub: `crates/pcb-detailed-router/src/config.rs`
- Create: `crates/pcb-detailed-router/tests/config_test.rs`

### Goal

Build a `RoutingConfig` (legacy router's input) that:
- Sets standard parameters (max_iters, BGA discount, padstacks).
- Optionally encodes Phase 3 g-cell paths as soft routing guides — turn each Phase 3 Track segment into a `RoutingHint` or weighted-corridor entry that the legacy router reads.
- Picks BGA discount nets from world's `dense_packages`.

### API

```rust
use pcb_world::SpatialWorld;
use designgraph::DesignGraph;
use pcb_router::route_planning::RoutingConfig;

pub fn build_routing_config(world: &SpatialWorld, dg: &DesignGraph, knobs: &Knobs) -> RoutingConfig;

pub struct Knobs {
    pub max_router_iters: usize,
    pub use_phase3_guides: bool,
    pub bga_discount: f64,
    // ... see crates/router/src/route_planning.rs for what the legacy expects
}
```

### Implementation outline

1. Inspect `crates/router/src/route_planning.rs` for `RoutingConfig`'s actual field set. Adapt this Knobs struct accordingly.
2. Set defaults that mirror what `pipeline:zero` uses today (peek `crates/pipeline/src/orchestrate.rs` or `crates/pipeline/src/bin/pipeline.rs` for the legacy's own RoutingConfig construction).
3. `bga_pad_nets`: walk world's `dense_packages`, collect their pad nets.
4. If `use_phase3_guides` is true and the world has Phase 3 Tracks, emit a soft cost reduction along those paths in the legacy router's cost model. **Phase 4 simplification:** if the legacy router has no native "soft guide" input, leave guides off for Phase 4 (use_phase3_guides=false default). Phase 4.5 can wire them if desired.

### Test

Build a config from a synthetic world with 1 dense package, assert `bga_pad_nets` is populated. No router invocation needed.

Commit: "Implement RoutingConfig builder for legacy router".

---

## Task 4: RoutingResult → SpatialWorld translator

**Files:**
- Replace stub: `crates/pcb-detailed-router/src/result_to_world.rs`
- Create: `crates/pcb-detailed-router/tests/result_to_world_test.rs`

### Goal

Convert `RoutingResult` from the legacy router into `WorldObject::Track`/`WorldObject::Via` insertions. Mark them `Source: Stage::DetailedRoute, Commit: Committed`.

### API

```rust
pub fn apply_result_to_world(world: &mut SpatialWorld, result: &pcb_router::route_planning::RoutingResult);
```

### Implementation outline

1. Inspect `RoutingResult`'s structure (peek `crates/router/src/route_planning.rs` or `route_design.rs`).
2. For each route in the result: insert `WorldObject::Track` with the route's polyline, layer, net, width.
3. For each via: insert `WorldObject::Via` with span, pos, padstack, drilled_pad.
4. Use `Owner::Net(net_id)` for both.

### Test

Hand-build a small `RoutingResult` with 1 route + 1 via, apply, assert the world gains 1 Track and 1 Via with correct fields.

Commit: "Implement RoutingResult → SpatialWorld translator".

---

## Task 5: `Phase4DetailedRouterStage`

**Files:**
- Replace stub: `crates/pcb-detailed-router/src/stage.rs`
- Create: `crates/pcb-detailed-router/tests/stage_test.rs`

### Goal

Pull Tasks 2-4 together. Stage owns the original DesignGraph as a template, calls `snapshot_to_designgraph(&world, &template)`, builds RoutingConfig, calls the legacy router, applies the result.

### API

```rust
pub struct Phase4DetailedRouterStage {
    template: DesignGraph,
    pub knobs: crate::config::Knobs,
}
impl StageTrait for Phase4DetailedRouterStage { ... }
```

### Behavior

```rust
fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
    let dg = snapshot_to_designgraph(world, &self.template);
    let config = build_routing_config(world, &dg, &self.knobs);
    let result = pcb_router::route_design::route_design_v2(&dg, &config);

    apply_result_to_world(world, &result);

    if result.routes_failed > 0 || result.shorts > 0 {
        // Translate router failures into structured Feedback for the orchestrator.
        // Phase 4 simplification: emit a single RespreadRegion over the failing
        // nets' bbox; Phase 4.5 can refine.
        let feedback = vec![Feedback::ReorderNets(failing_nets_from_result(&result))];
        return StageOutcome::NeedsRework(feedback);
    }

    StageOutcome::Committed
}
```

### Test

Synthetic 3-component world with 2 nets → run the stage → expect `Stage::DetailedRoute` Tracks committed in the world.

Commit: "Implement Phase4DetailedRouterStage".

---

## Task 6: Bin `--phase=4` + mise task

**Files:**
- Modify: `crates/pcb-engine/Cargo.toml` (add `pcb-detailed-router`)
- Modify: `crates/pcb-engine/src/bin/pcb-engine.rs` (add phase=4 branch chaining stages 1-4)
- Modify: `mise.toml`

Phase=4 chains Phase1+Phase2+Phase3+Phase4 stages and runs `run_with_rounds` with `max_rounds=3`.

Commit: "Wire Phase4DetailedRouterStage into pcb-engine --phase=4".

---

## Task 7: kvm Phase 4 smoke gate (the spec acceptance gate)

**Files:**
- Create: `crates/pcb-detailed-router/tests/kvm_smoke_test.rs`

### Goal

`#[ignore]` test (run with `--release -- --ignored`). Loads kvm DG, runs all 4 stages once, asserts:

1. **Coverage:** ≥80% of routable nets get at least one `Stage::DetailedRoute` Track in the world.
2. **No shorts proxy:** no two committed Tracks on the same layer cross with center-to-center distance < `clearance` (a loose check; full DRC is the next gate).
3. **Optional kicad-cli DRC:** if `kicad-cli` is on PATH, write the world to .kicad_pcb, run `kicad-cli pcb drc`, assert exit code 0 (or report DRC count).

If `kicad-cli` isn't on PATH, the test logs "DRC verification skipped" and just asserts on coverage + the loose short check.

### Implementation note

The legacy router's runtime on kvm is ~750s per the project README. Phase 4 mise smoke will be similar. Mark the test with `#[ignore]` and a clear `eprintln!` of timings so the user knows what to expect.

Commit: "Add kvm Phase 4 smoke gate".

---

## Task 8: Phase 4 exit gate + tag

- [ ] All workspace tests green.
- [ ] kvm Phase 4 smoke gate passes.
- [ ] Legacy `mise run pipeline:zero 42 1 200` clean.
- [ ] Determinism: re-run kvm Phase 4 smoke twice; assert byte-identical Tracks/Vias on the world (or just byte-identical .kicad_pcb).

```bash
git tag pcb-engine-phase4
git commit --allow-empty -m "$(cat <<'EOF'
Phase 4 (detailed router rewire) complete

pcb-detailed-router adapter crate wires legacy pcb-router's
route_design_v2 to read from and write to SpatialWorld:
- snapshot_to_designgraph builds a DesignGraph from the world.
- build_routing_config translates world's dense packages + Phase 3
  guides into RoutingConfig.
- apply_result_to_world commits Tracks + Vias from RoutingResult
  with Source: Stage::DetailedRoute.

Phase4DetailedRouterStage is the new bin --phase=4. Chains
Phase1+2+3+4 in the orchestrator's round loop.

Verification:
- All prior gates pass.
- kvm Phase 4 smoke: ≥80% routable nets get DetailedRoute tracks.
- Legacy pipeline:zero untouched.

Phase 4 exit completes the spec's "single-engine end-to-end" milestone.

Next: Phase 5 (integrated shrink) — outer loop for board minimization.
EOF
)"
```

---

## Self-Review Notes

- **Coverage:** Implements the spec's Phase 4 ("Detailed router rewire") via an adapter, not a rewrite. Algorithmic risk is low; integration risk lives entirely in the snapshot/config/result translation layers.
- **Risk:** The legacy `RoutingConfig` has many knobs the adapter must set correctly. If a knob is omitted or set to a non-default that breaks router behavior, kvm coverage will be lower than `pipeline:zero`. Phase 4 mitigates by mirroring the legacy `pipeline:zero` knob values in the adapter.
- **Performance:** Phase 4 inherits the legacy router's ~750s runtime on kvm. The kvm smoke gate is `#[ignore]` and intended to be run manually. CI should NOT run it on every commit.
- **Determinism:** the legacy router is documented as deterministic (per the project README and benchmark JSONs). The adapter must not introduce non-determinism (e.g., HashMap iteration). Use BTreeMap throughout.
- **Phase 4 explicitly skips** soft Phase 3 guide integration (Knobs.use_phase3_guides defaults false). Phase 4.5 can wire it if needed.
- **Phase 3.5 perf followup:** the kvm Phase 3 mise smoke regression is unrelated to Phase 4 work but will compound if Phase 4's stage adds more arena traffic. Phase 4 should be measured by the unit-style kvm smoke gate (single round), not the round-loop mise smoke.

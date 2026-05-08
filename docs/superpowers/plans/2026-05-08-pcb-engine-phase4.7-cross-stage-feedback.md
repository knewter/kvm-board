# PCB Engine — Phase 4.7 (Cross-Stage Feedback) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Deliver the spec's actual headline promise — when Phase 4 (detailed router) fails to route nets, the orchestrator translates those failures into structured `Feedback` variants, deposits them into the `SpatialWorld`'s `FailureHeatmap` and other consumable state, then **re-runs Phase 1 (placer)** so it physically moves components away from the failure region. Phases 2-4 re-run with the new placement. Repeat until convergence or no monotonic progress.

This is **cross-stage** feedback (Place ↔ Route round trips), not detailed-router-internal multi-round (which Phase 4.8 Layer A proved is a no-op on kvm).

**Phase 4.8 Layer A result (overnight, commit `0a9009a8`):** kvm coverage unchanged at 55.3% after a 60-min 2-round run. Round 1 produced byte-identical output to round 0; the legacy router's PathFinder already considers internal-state hints. The structural BGA-escape wall on kvm requires the **placement** to change.

---

## Phase 4.7 Acceptance (exit gate)

- New `Phase4_7Knobs` profile (or just a `feedback_mode: bool` flag) flips placer's `weight_heat` from 0.0 to a nonzero value.
- Phase 4 emits `Vec<Feedback>` with concrete `RespreadRegion`, `RespreadCluster`, `ReescapePackage` variants when nets fail.
- Orchestrator's `apply_feedback` modifies `SpatialWorld` (bumps `FailureHeatmap`, clears escape allocations as needed).
- Round loop runs Phase 1+2+3+4 with feedback applied between rounds; halts on clean OR `NoMonotonicProgress` OR `max_rounds`.
- New `pcb-engine:phase4.7` mise task (or `--phase=7` flag) wires the feedback loop end-to-end.
- **kvm coverage rises round-over-round** — the headline metric. Concretely: round 0 = 26 routed (55.3%, the Phase 4.6 baseline); round 1 should produce ≠26 (either better or worse, but moved). Byte-identical results between rounds = failure of the feedback contract.
- Final coverage ≥75% on kvm (Phase 5 unblocks).
- Tag: `pcb-engine-phase4.7` only on success.

The success bar is intentionally mild — even a 5pp coverage rise validates the architecture. Bigger wins come from tuning weight_heat / weight_gr / heatmap deposit kernels in follow-ups.

---

## Architecture overview

```
                     ┌──────────────────────────────────┐
                     │       SpatialWorld               │
                     │  • Components (Provisional/      │
                     │    Committed)                    │
                     │  • Pads, Tracks, Vias            │
                     │  • FailureHeatmap (NEW: bumped   │
                     │    by orchestrator's apply_      │
                     │    feedback)                     │
                     │  • G-cell grid                   │
                     └──────────────────────────────────┘
                           ▲                 ▲
                           │                 │
   ┌───────────────────┐   │                 │   ┌───────────────────┐
   │  Orchestrator     │───┘                 └───│  Stage trait impls │
   │  • round loop     │                         │  • Phase1: reads   │
   │  • apply_feedback │  ── snapshot/rollback ──│    heatmap via     │
   │  • monotonic      │                         │    FailureHeatmap- │
   │    progress check │                         │    Cost (weight    │
   │                   │  ── feedback dispatch ──│    nonzero in 4.7) │
   └───────────────────┘                         │  • Phase4: emits   │
            ▲                                    │    Feedback when   │
            │                                    │    nets fail       │
            │                                    └───────────────────┘
            └─── pcb-engine bin --phase=7 wires the loop
```

**Cycle:** Phase 1 places → Phase 2 escapes → Phase 3 globals → Phase 4 details. If Phase 4 has failed nets → returns `NeedsRework(Vec<Feedback>)` → orchestrator applies feedback to world (heatmap bumps, escape clears) → snapshot/rollback removes prior round's Provisional Tracks/Vias → restart Phase 1.

---

## File Structure

### Files to modify

```
crates/pcb-detailed-router/src/stage.rs
  • build Feedback list from result.failed + event_records
  • return StageOutcome::NeedsRework(feedback_list) when failed.len() > 0
  
crates/pcb-engine/src/orchestrator.rs
  • new fn apply_feedback(world: &mut SpatialWorld, feedback: &[Feedback])
  • round loop now: run stages, if any NeedsRework, accumulate feedback,
    apply, rollback Provisional objects, restart from Phase 1

crates/pcb-engine/src/lib.rs
  • re-export Phase4_7Knobs or feedback_mode
  • pub mod phase4_7 (new) — driver akin to phase5

crates/pcb-engine/src/phase4_7.rs (NEW)
  • run_phase4_7_with_feedback(world, dg, fp_dirs, knobs, max_rounds) -> Phase4_7Report

crates/pcb-engine/src/bin/pcb-engine.rs
  • new --phase=7 branch

mise.toml
  • new pcb-engine:phase4.7 task
```

### NOT modified

- Phase 1 placer (it already reads `FailureHeatmapCost` if `weight_heat > 0`; just needs the weight set).
- Phase 2 escape allocator (revisit only if RespreadCluster needs to clear escape state).
- Phase 3 global router.
- Legacy crates.

---

## Task 1: Phase 4 emits structured Feedback

**Files:**
- Modify: `crates/pcb-detailed-router/src/stage.rs`
- Test: `crates/pcb-detailed-router/tests/feedback_test.rs` (NEW)

### Goal

When `route_design_v2` returns `result.failed.len() > 0`, build a `Vec<Feedback>`:

1. **For each failed net:** look up its pad world positions from the world. Compute the pin-envelope bbox. Emit `Feedback::RespreadRegion { bbox, urgency, reason: format!("Phase 4: net {} failed to route", net) }`.

2. **For nets whose failures correlate with dense packages:** if any pad of a failed net is on a dense-package component, emit `Feedback::ReescapePackage { pkg, forbidden_dirs, reason }`. The `forbidden_dirs` come from `result.event_records` — `RoutingEventKind::ViaTrackCollisionDrop` records record the via position; classify each into one of the 8 escape directions relative to its package's centroid.

3. **For diff-pair failures:** if a failed net has a partner (DiffPairDetector), emit `Feedback::RespreadCluster { components: [c1, c2], min_separation: 1.0, reason }` to push the diff-pair endpoint components further apart on the next round.

4. **Always:** emit one `BumpHistory { region: bbox_of_all_failed_pin_envelopes, layer, amount: 1.0 }` so Phase 3's PathFinder sees the failed region as costly.

Return `StageOutcome::NeedsRework(feedback_list)` if any feedback was generated; `StageOutcome::Committed` otherwise.

### Test

Synthetic 2-pin world where Phase 4 fails to route → assert `Phase4DetailedRouterStage::run` returns `NeedsRework` with at least one `RespreadRegion`.

Commit: "Phase 4.7: Phase 4 emits structured Feedback on failed nets".

---

## Task 2: Orchestrator `apply_feedback`

**Files:**
- Modify: `crates/pcb-engine/src/orchestrator.rs`
- Test: `crates/pcb-engine/tests/feedback_apply_test.rs` (NEW)

### API

```rust
impl Orchestrator {
    pub fn apply_feedback(world: &mut SpatialWorld, feedback: &[Feedback]) -> AppliedSummary {
        let mut summary = AppliedSummary::default();
        for fb in feedback {
            match fb {
                Feedback::RespreadRegion { bbox, urgency, .. } => {
                    apply_respread_region(world, *bbox, *urgency);
                    summary.respread_regions += 1;
                }
                Feedback::RespreadCluster { components, min_separation, .. } => {
                    apply_respread_cluster(world, components, *min_separation);
                    summary.respread_clusters += 1;
                }
                Feedback::ReescapePackage { pkg, forbidden_dirs, .. } => {
                    apply_reescape(world, *pkg, forbidden_dirs);
                    summary.reescape_packages += 1;
                }
                Feedback::BumpHistory { region, layer: _, amount } => {
                    apply_bump_history(world, *region, *amount);
                    summary.history_bumps += 1;
                }
                _ => { /* ReorderNets, PinSwap deferred to a later phase */ }
            }
        }
        summary
    }
}
```

### Implementation

- `apply_respread_region(world, bbox, urgency)`: deposit heat into `world.heatmap_mut()` across the bbox at amplitude `urgency`. Use a Gaussian falloff or just constant-fill the bbox.
- `apply_respread_cluster(world, components, min_separation)`: for now, deposit heat at each component's current centroid (forces the placer to push them apart on next iter). Phase 4.7 simplification — proper "min_separation enforcement" would require placer constraints.
- `apply_reescape(world, pkg, forbidden_dirs)`: clear escape allocations for that package via `world.remove_where(predicate)` matching `Source: Stage::Escape, Owner: DensePackage(pkg)`. Phase 2's allocator will re-allocate next round.
- `apply_bump_history(world, region, amount)`: walk `world.gcell_grid()`'s cells in region; bump history.

### Test

- Insert 1 component at (10, 10), call `apply_respread_region` with bbox covering it → assert `heatmap.sample((10, 10)) > 0`.
- Insert 1 dense package's escape vias, call `apply_reescape` → assert those vias are removed from world.

Commit: "Phase 4.7: orchestrator apply_feedback function".

---

## Task 3: `Phase4_7` driver in pcb-engine

**Files:**
- Create: `crates/pcb-engine/src/phase4_7.rs`
- Modify: `crates/pcb-engine/src/lib.rs` (re-export)

### API

```rust
pub struct Phase4_7Report {
    pub round_results: Vec<RoundResult>,
    pub final_coverage: f64,
    pub final_routes: usize,
    pub converged: bool,
}

pub struct RoundResult {
    pub round: usize,
    pub coverage: f64,
    pub failed_nets: usize,
    pub feedback_applied: orchestrator::AppliedSummary,
}

pub fn run_phase4_7_with_feedback(
    world: &mut SpatialWorld,
    dg: &DesignGraph,
    footprint_dirs: &[PathBuf],
    knobs: &Knobs,
    max_rounds: usize,
) -> Phase4_7Report;
```

### Implementation

```rust
let mut round_results = Vec::new();
let mut last_failed = usize::MAX;
let mut knobs = knobs.clone();
knobs.weight_heat = 0.5;  // enable heatmap cost for Phase 4.7 mode

for round in 0..max_rounds {
    eprintln!("phase 4.7: round {round}");
    
    // Snapshot before running stages, so we can rollback Provisional objects
    // if this round produces no improvement.
    let snapshot = world.snapshot();
    
    let (clean, coverage, failed_nets, feedback_list) =
        run_phases_1_through_4_collecting_feedback(world, dg, footprint_dirs, &knobs);
    
    let applied = if !feedback_list.is_empty() {
        Orchestrator::apply_feedback(world, &feedback_list)
    } else {
        Default::default()
    };
    
    round_results.push(RoundResult {
        round, coverage,
        failed_nets,
        feedback_applied: applied.clone(),
    });
    
    if clean { return Phase4_7Report { ..., converged: true }; }
    if failed_nets >= last_failed && round > 0 {
        // No monotonic progress — stop.
        return Phase4_7Report { ..., converged: false };
    }
    last_failed = failed_nets;
    
    // Heatmap was bumped by apply_feedback; world's Tracks/Vias from this round
    // remain (they'll be cleared at top of next round when stages re-run on a
    // re-placed world).
}
```

`run_phases_1_through_4_collecting_feedback` is similar to phase5's helper but captures the `Vec<Feedback>` from Phase 4's `NeedsRework` outcome.

### Test

Synthetic 2-component fixture with deliberate routing failure → run with max_rounds=2 → assert round 1 produces different coverage than round 0 (proves feedback affected placement).

Commit: "Phase 4.7: round-loop driver with cross-stage feedback".

---

## Task 4: Bin `--phase=7` + mise task

**Files:**
- Modify: `crates/pcb-engine/src/bin/pcb-engine.rs`
- Modify: `mise.toml`

Add `--phase=7` branch that calls `run_phase4_7_with_feedback` with `max_rounds=4`. Print round-by-round summary.

mise task:
```toml
[tasks."pcb-engine:phase4.7"]
description = "Run pcb-engine Phase 1-4 with cross-stage feedback (4 rounds max)"
run = """
SEED="${1:-42}"
RUN_ID="phase4.7-$(date +%s)"
OUT_DIR="/tmp/kvm-bench/$RUN_ID"
mkdir -p "$OUT_DIR"
cargo run --release -p pcb-engine --bin pcb-engine -- \\
  --phase 7 \\
  --seed "$SEED" \\
  --design hardware/design/kehvm.toml \\
  --out "$OUT_DIR/board.kicad_pcb"
echo "Output: $OUT_DIR/board.kicad_pcb"
"""
```

Commit: "Phase 4.7: bin --phase=7 + mise task".

---

## Task 5: kvm Phase 4.7 gate

**Files:**
- Create: `crates/pcb-detailed-router/tests/kvm_phase4_7_smoke_test.rs`

`#[ignore]` test that runs `run_phase4_7_with_feedback` on real kvm, max_rounds=4. Asserts:

1. **Multiple rounds run** — `report.round_results.len() >= 2` (proves the round loop fired).
2. **Round-over-round change** — successive rounds have DIFFERENT failed_nets counts (the headline check; identical = feedback contract broken).
3. **Final coverage** — at least equal-or-better than the Phase 4.6 baseline of 26 routed (55.3%).

The test is `#[ignore]` because it's a long-running real-board test (~30 min × N rounds = up to 2 hours).

Commit: "Phase 4.7: kvm smoke gate (cross-stage feedback)".

---

## Task 6: Phase 4.7 exit gate + tag

- [ ] All workspace tests green.
- [ ] kvm Phase 4.7 gate passes (round-over-round change observed; final coverage ≥75%).

```bash
git tag pcb-engine-phase4.7
git commit --allow-empty -m "Phase 4.7 (cross-stage feedback) complete

Delivers the spec's headline promise: Phase 4 routing failures
propagate back to Phase 1 placement via FailureHeatmap deposits,
RespreadRegion / RespreadCluster / ReescapePackage feedback variants.

Round-loop architecture: Phase 1+2+3+4 → if Phase 4 has failed nets,
emit Vec<Feedback>, orchestrator applies to world, snapshot/rollback
provisional Tracks, restart Phase 1.

kvm result: round 0 = X routed, round 1 = Y routed, ..., final
coverage = Z%.

Phase 4.7 unblocks Phase 5 (the shrink loop now has a route loop
that actually improves between attempts) and validates the unified-
engine architecture's central bet: feedback as a first-class
contract between stages."
```

If kvm doesn't show round-over-round change: don't tag. Investigate why feedback isn't producing different placements (likely weight_heat too low or heatmap deposit kernel too narrow).

---

## Self-Review Notes

- **Spec coverage:** delivers the master spec's "Workstream 4 (Negotiated Congestion / Rip-Up)" cross-stage variant — the key architectural promise of the unified engine. Detailed-router-internal multi-round (Phase 4.8) is now relegated to a fallback option.
- **Risk 1: weight_heat too low.** If 0.5 doesn't move the placer enough to break the wall, sweep through {1.0, 2.0, 5.0} and pick the winner. The placer's HPWL term may dominate; the heatmap term needs to compete.
- **Risk 2: heatmap deposit kernel.** A bbox constant-fill may not be sharp enough. A Gaussian centered on the failed pin centroid with σ ≈ component diameter would be more focused. Phase 4.7 picks one and tunes in follow-ups.
- **Risk 3: round 1 produces same placement as round 0.** Means heatmap isn't influencing placer enough. Diagnostic: `world.heatmap().total()` after `apply_feedback` should be > 0 (sanity that deposits landed). If yes but placement unchanged, weight_heat needs bumping.
- **Determinism:** all helpers use sorted iteration. Heatmap `add_at` is associative. `apply_feedback` order matters but is deterministic given Vec<Feedback> input. Two runs same seed = same result.
- **Bounded fairness:** `max_rounds=4` matches the legacy's recovery round budget. After 4 rounds without convergence, return the best-so-far.
- **What this DOES NOT include:**
  - DRC integration (still Layer B / Phase 4.7.5).
  - Phase 2 re-allocation on `ReescapePackage` (just clears the package's existing escapes; Phase 2 re-runs and re-allocates with the new placement).
  - Pin-swap retry (Feedback::PinSwap variant exists but isn't applied here).

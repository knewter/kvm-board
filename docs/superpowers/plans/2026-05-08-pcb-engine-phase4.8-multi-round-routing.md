# PCB Engine — Phase 4.8 (Multi-Round Routing with DRC Feedback) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Run the legacy router multiple times with cross-round hints inside `Phase4DetailedRouterStage`, mirroring how `crates/pipeline/src/orchestrate.rs` recovers from failed nets. The first round always runs; subsequent rounds use hints derived from the prior round's DRC violations + structured failure events.

**Why:** Phase 4.5/4.6 hit a 55% kvm coverage wall. The `RoutingConfig` is fully populated; what's missing is **DRC-driven recovery passes** — the router internally does PathFinder rip-up/reroute, but the legacy's `kicad-cli pcb drc → build hints → reroute` outer loop catches things PathFinder doesn't (geometry conflicts, plane shorts, dangling vias). That outer loop is what closes the gap.

**Phase 4.6 baseline:** 55.3% coverage (26/47 nets); commit `548e5913`.

---

## Phase 4.8 Acceptance (exit gate)

- kvm Phase 4 coverage ≥ 75% on a single `cargo test phase4_kvm_smoke` run.
- Tag `pcb-engine-phase4.8` only on success. If kvm stays below 75%, document and plan Phase 4.7 (real cross-stage feedback — the bigger architectural item the user actually wants).

The user's explicit ask: deliver the spec's "fluid feedback between placement and routing". Phase 4.8 is **not yet that** — it's multi-round routing inside the detailed-router stage. Phase 4.7 is the cross-stage feedback (Place ↔ Route round trips). Phase 4.8 is a stepping stone that proves DRC-driven feedback is feasible before scaling it to cross-stage.

---

## Architecture

### Layer A: internal-state-only multi-round (cheap; deliverable in ~2 days)

Inside `Phase4DetailedRouterStage::run`:

```
let mut config = build_routing_config(world, dg, &knobs);
let mut best_result: Option<RoutingResult> = None;

for round in 0..max_router_rounds {
    let result = route_design_v2(&dg, &config);

    if result.failed.is_empty() { best_result = Some(result); break; }
    if best_result.as_ref().map_or(true, |r| result.failed.len() < r.failed.len()) {
        best_result = Some(result.clone());
    }

    // Build hints from internal state only (no DRC).
    config.escape_site_avoid_hints = build_escape_site_avoid_hints(
        &result.event_records,
        &config.stackup,
    );
    // Other internal-state hints if any (look in pcb_router::router for fns
    // that take &RoutingResult / &[RoutingEventRecord]).
}

apply_result_to_world(world, &best_result.unwrap_or(...));
```

Likely modest gains (~5-15pp on kvm) since the router's PathFinder already does its own rip-up/reroute. Worth measuring.

### Layer B: DRC-driven multi-round (real; ~1-2 weeks)

Adds:
1. **kicad_export improvement**: emit `(net N)` on `(via ...)` and `(segment ...)` lines so kicad-cli pcb drc can compute connectivity. Today the exporter notes "Phase 4 stub: no net assignment".
2. **DRC runner module** (`crates/pcb-engine/src/drc.rs`): write SpatialWorld → temp .kicad_pcb → run `kicad-cli pcb drc` → parse JSON → return `DrcResult` (or our own shape).
3. **Hint builders**: re-implement or adapt `build_short_repair_hints`, `build_direct_patch_hints`, `build_net_component_patch_hints` to take our DRC result.
4. **Multi-round loop**: rerun route_design_v2 with hints from the prior round's DRC.

This mirrors the legacy `pipeline:zero` outer loop. Should close the gap to ~80%+ coverage on kvm.

---

## Task 1 (Layer A): `max_router_rounds` knob

**Files:**
- Modify: `crates/pcb-detailed-router/src/config.rs` — add `max_router_rounds: usize` to `Knobs`, default 4.

Trivial. Commit: "Phase 4.8: add max_router_rounds knob (default 4)".

---

## Task 2 (Layer A): Multi-round loop with internal-state hints

**Files:**
- Modify: `crates/pcb-detailed-router/src/stage.rs`

Replace the single `route_design_v2` call with the loop above. Keep the best result (lowest `failed.len()`) and apply it to the world at the end.

`build_escape_site_avoid_hints` is in `crates/router/src/router.rs` (or similar — grep). Import and call.

### Test

Synthetic 2-net world end-to-end, asserting:
- `Phase4DetailedRouterStage` runs without panicking.
- `result.failed.is_empty()` or test still completes.
- World gains DetailedRoute tracks.

(Determinism is preserved if router is deterministic; it should be.)

Commit: "Phase 4.8: multi-round routing with internal-state escape_site_avoid hints".

---

## Task 3 (Layer A): Run kvm Phase 4 gate; measure delta

```
cargo test -p pcb-detailed-router --test kvm_smoke_test --release -- --ignored --nocapture 2>&1 | tee /tmp/p4.8a-gate.log
```

Expected: ~30-60 min wall (4 rounds × ~5min each, depending on whether router runs each round to full PathFinder convergence).

**Decision tree:**
- Coverage ≥ 80%: tag `pcb-engine-phase4.8`. Layer B deferred until needed.
- Coverage 70-79%: Layer A is partial; proceed to Layer B for the rest.
- Coverage stays at 55%: Layer A had no impact; the router's internal recovery already exhausts what's gettable from internal state. Skip Layer A in the implementation, jump directly to Layer B.

---

## Task 4 (Layer B, conditional): kicad_export emits nets

**Files:**
- Modify: `crates/pcb-engine/src/kicad_export.rs` — add `(net N)` to every `(via ...)` and `(segment ...)` line.

The export needs a net-id table: KiCad PCBs index nets as `(net 1 "/A") (net 2 "/B") ...` at the top of the file, then `(net 1)` references inside tracks/vias. Build the table from world's nets, deduplicating.

Add tests verifying the exported PCB contains `(net N "...")` declarations and per-segment `(net N)` references.

Commit: "Phase 4.8: kicad_export emits net assignments for tracks and vias".

---

## Task 5 (Layer B, conditional): DRC runner module

**Files:**
- Create: `crates/pcb-engine/src/drc.rs`

```rust
pub struct DrcReport {
    pub shorts: Vec<DrcShort>,
    pub unconnected: Vec<DrcUnconnected>,
}

pub fn run_kicad_drc(pcb_path: &Path) -> Result<DrcReport, DrcError>;
```

Calls `kicad-cli pcb drc <pcb_path> --format json --output <tmpfile>`, parses JSON.

If `kicad-cli` isn't on PATH: return DrcError; the router stage falls back to Layer A behavior.

Commit: "Phase 4.8: add kicad-cli DRC runner".

---

## Task 6 (Layer B, conditional): Hint builders from `DrcReport`

**Files:**
- Create: `crates/pcb-detailed-router/src/hint_builders.rs`

Re-implement (or adapt) the legacy's hint builders to take `&DrcReport` (our shape) instead of `&DrcResult` (legacy's). Likely just wrappers; the legacy's are public functions we can call.

```rust
pub fn build_short_repair_hints(drc: &DrcReport) -> Vec<ShortRepairHint>;
pub fn build_direct_patch_hints(drc: &DrcReport, ...) -> Vec<DirectPatchHint>;
pub fn build_net_component_patch_hints(drc: &DrcReport, ...) -> Vec<NetComponentPatchHint>;
```

Commit: "Phase 4.8: hint builders from DrcReport".

---

## Task 7 (Layer B, conditional): Wire DRC + hints into multi-round loop

**Files:**
- Modify: `crates/pcb-detailed-router/src/stage.rs`

Between rounds:
1. Apply current best result to world.
2. Export to temp pcb.
3. Run DRC.
4. Build hints.
5. Update config.
6. Reset world's DetailedRoute objects (or snapshot/rollback).
7. Re-run route_design_v2.

Commit: "Phase 4.8: DRC-driven cross-round hints for the detailed router".

---

## Task 8: kvm gate, tag

If layer A or A+B reaches ≥75%:
```bash
git tag pcb-engine-phase4.8
git commit --allow-empty -m "Phase 4.8 (multi-round routing) complete

[document layer A vs A+B path used; report final coverage; note Phase 4.7
remains for cross-stage feedback]"
```

If neither reaches: write Phase 4.7 plan, do the bigger architectural lift.

---

## Self-Review Notes

- **Risk:** the Layer A escape_site_avoid hints may not move the needle because PathFinder already considers the same blockers internally. Empirical-only — measure with kvm.
- **Risk:** kicad-cli on this machine — verified earlier (`/usr/share/kicad/footprints` exists from prior runs); flatpak'd KiCad's `kicad-cli` should be on PATH.
- **Architecture relative to user's stated goal:** Phase 4.8 doesn't deliver the spec's "fluid feedback" promise. It delivers multi-round routing INSIDE the detailed router. The bigger architectural item — feedback flowing from Phase 4 BACK to Phase 1 (place) and Phase 2 (escape) so they re-place / re-allocate based on routing failures — is Phase 4.7. Phase 4.8 is a stepping stone that proves DRC integration is feasible before Phase 4.7 scales it cross-stage.
- **Determinism preserved:** legacy hint builders use sorted iteration internally; multi-round routing is deterministic given identical inputs.

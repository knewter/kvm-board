# PCB Engine — Phase 5 (Integrated Shrink) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Implement `ShrinkAdvance` — a final stage that shrinks the board polygon, transactionally re-runs Place→Escape→GlobalRoute→DetailedRoute inside the round loop, and commits the smaller polygon if the result still validates. Phase 5 MVP supports rectangular bbox shrinking (`UniformOffset` mode) and per-axis slack-driven shrinking (`PerEdgeSlack` mode for rectangular polygons). True polygon-inset for non-rectangular boards (`WrapToPlacement`) is deferred to Phase 5.5.

**Phase 4.5 baseline:** tag `pcb-engine-phase4.5` (commit `566c45e`). kvm Phase 4 gate passes at 85.1% coverage on 102.7×91.4mm. The shrink loop's job is to find the smallest manufacturable bbox where this still holds.

**Why MVP focuses on rectangular shrink:** the kvm board is rectangular. The spec's `WrapToPlacement` mode for non-rectangular boards is genuinely useful but adds polygon-inset complexity (Clipper2 dep, self-intersection handling at concave corners). Phase 5 ships rectangular shrink first because it's the kvm prize, then Phase 5.5 generalizes if needed.

---

## Phase 5 Acceptance (exit gate)

- New stage `Phase5ShrinkStage` (or `ShrinkAdvance`) is added to `pcb-engine`.
- Bin `--phase=5` mode chains Phase1+Phase2+Phase3+Phase4+Phase5 in the orchestrator and runs shrink iterations until either:
  - `min_bbox` is reached, OR
  - Two consecutive axis attempts rolled back (no monotonic progress on shrinking).
- Synthetic 4-component fixture: shrink advances at least once on a deliberately oversized board.
- kvm Phase 5 smoke gate (`#[ignore]`):
  - Starting from 102.7×91.4mm, shrink advances at least 1mm on at least one axis (i.e., the engine commits a smaller-than-baseline outline).
  - Final placement still passes coverage ≥75% (slightly relaxed from 80% because a tighter board legitimately makes routing harder).
  - Run completes within 60min wall time (Phase 4 takes ~5min per attempt; allow ~12 attempts).
- Tag: `pcb-engine-phase5`.

---

## Architecture

### `ShrinkBudget` knobs

Added to `Knobs` (or a new `OrchestratorConfig` section):

```rust
pub struct ShrinkBudget {
    /// Smallest mm a single shrink step may advance. Stop when this is hit.
    pub min_step_mm: f64,
    /// Initial step size; the shrinker may bisect to smaller steps after rollback.
    pub initial_step_mm: f64,
    /// Lower bound: never shrink past this bbox.
    pub min_bbox: (f64, f64),
    /// Mode: UniformOffset, PerEdgeSlack, WrapToPlacement (5.5+).
    pub mode: ShrinkMode,
    /// Maximum total shrink attempts.
    pub max_attempts: usize,
}

pub enum ShrinkMode {
    UniformOffset,
    PerEdgeSlack,
    /// Phase 5.5 — non-rectangular polygon shrinkwrap.
    WrapToPlacement,
}
```

Defaults: `min_step_mm = 0.1`, `initial_step_mm = 1.0`, `min_bbox = (50.0, 50.0)`, `mode = PerEdgeSlack`, `max_attempts = 20`.

### `Phase5ShrinkStage`

Implements `StageTrait`. Doesn't fit the round-loop pattern cleanly because shrink happens AFTER a successful round. Instead, the bin's phase=5 branch wraps the orchestrator's `run_with_rounds` in a shrink driver:

```rust
loop {
    // 1. Run Phase1+2+3+4 once.
    let report = orch.run_with_rounds(&mut world, &cfg)?;
    let validation = validate_world(&world);
    if !validation.is_clean() {
        // Shrink isn't safe; rollback and stop.
        break;
    }
    // 2. Try a shrink step.
    let snapshot = world.snapshot();
    let next_polygon = propose_shrink(&world, &shrink_state);
    if next_polygon.is_none() {
        break;  // budget exhausted
    }
    world.set_board_edge(next_polygon.unwrap());
    // 3. Mark provisional what intersects the new polygon.
    invalidate_objects_outside_polygon(&mut world);
    // 4. Re-run Phase1+2+3+4 with the smaller polygon.
    // (the orchestrator will re-place + re-route on next iteration)
}
```

**Phase 5 simplification:** rather than a clean `StageTrait` impl, Phase 5 wires the shrink loop directly in the bin's phase=5 branch. The conceptual "stage" lives there. This avoids needing a "post-validator stage" hook in the orchestrator. Phase 5.5 can refactor if cleaner abstractions emerge.

---

## File Structure

### New files in `crates/pcb-world/`

```
src/shrink.rs           — NEW: ShrinkBudget, ShrinkMode, propose_shrink helpers
```

### Modifications

```
crates/pcb-world/src/lib.rs       — re-export ShrinkBudget, ShrinkMode
crates/pcb-engine/Cargo.toml      — already has all deps
crates/pcb-engine/src/bin/pcb-engine.rs — add --phase=5 branch with shrink loop
crates/pcb-detailed-router/tests/kvm_phase5_smoke_test.rs — NEW, #[ignore]
mise.toml                          — add pcb-engine:phase5
```

### NOT modified

- Legacy crates.
- Existing Phase 1-4 stages.

---

## Task 1: `ShrinkBudget` types in `pcb-world`

**Files:**
- Create: `crates/pcb-world/src/shrink.rs`
- Modify: `crates/pcb-world/src/lib.rs`
- Test: `crates/pcb-world/tests/shrink_test.rs`

### Implementation

```rust
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ShrinkMode {
    UniformOffset,
    PerEdgeSlack,
    WrapToPlacement,  // Phase 5.5+
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShrinkBudget {
    pub min_step_mm: f64,
    pub initial_step_mm: f64,
    pub min_bbox: (f64, f64),
    pub mode: ShrinkMode,
    pub max_attempts: usize,
}

impl Default for ShrinkBudget {
    fn default() -> Self {
        Self {
            min_step_mm: 0.1,
            initial_step_mm: 1.0,
            min_bbox: (50.0, 50.0),
            mode: ShrinkMode::PerEdgeSlack,
            max_attempts: 20,
        }
    }
}
```

### Test

Round-trip serde, default values sane.

### Commit

ONE commit: "Add ShrinkBudget and ShrinkMode types".

---

## Task 2: Bbox proposal helpers

**Files:**
- Modify: `crates/pcb-world/src/shrink.rs`
- Test: `crates/pcb-world/tests/shrink_test.rs`

Two functions:

```rust
use geo_types::{Coord, LineString, Polygon};

/// Compute the bounding box of a polygon's exterior.
pub fn polygon_bbox(p: &Polygon<f64>) -> ((f64, f64), (f64, f64));

/// Build a new rectangular bbox polygon shrunk by step_mm on the given axis.
/// `axis = 0` shrinks width (decreases max_x), `axis = 1` shrinks height (decreases max_y).
/// Returns None if the new bbox would violate `min_bbox`.
pub fn propose_axis_shrink(
    current: &Polygon<f64>,
    step_mm: f64,
    axis: u8,
    min_bbox: (f64, f64),
) -> Option<Polygon<f64>>;

/// Build a new rectangular bbox uniformly insetted by step_mm on all sides.
pub fn propose_uniform_shrink(
    current: &Polygon<f64>,
    step_mm: f64,
    min_bbox: (f64, f64),
) -> Option<Polygon<f64>>;
```

Both helpers treat the polygon as its bbox (Phase 5 MVP — rectangular boards). Phase 5.5 can replace these with real polygon-inset.

### Tests

- `polygon_bbox` returns expected (min, max).
- `propose_axis_shrink(axis=0, step=1)` returns polygon with width − 1mm.
- `propose_axis_shrink` returns None when step would violate min_bbox.
- `propose_uniform_shrink` reduces both axes.

### Commit

"Add polygon bbox-shrink helpers".

---

## Task 3: `Phase5` shrink loop in bin (`--phase=5`)

**Files:**
- Modify: `crates/pcb-engine/src/bin/pcb-engine.rs`
- Modify: `mise.toml` — add `pcb-engine:phase5` task

The bin's phase=5 branch:

1. Build the standard Phase1+2+3+4 orchestrator and config.
2. Run Phase 1-4 once → if any HardFailure, abort.
3. Validate the world (count routable nets vs routed nets; coverage threshold).
4. If clean and shrink budget remains:
   - Snapshot the world.
   - Try `propose_axis_shrink` (PerEdgeSlack mode picks the slack-axis; UniformOffset always shrinks both).
   - Set the new polygon on the world.
   - Re-run Phase 1-4.
   - Validate.
   - If still clean: COMMIT the snapshot and continue.
   - If not clean: ROLLBACK to the snapshot, mark this axis as "tried at this step", and try the other axis or smaller step.
5. Stop on: `min_bbox` reached, both axes tried at minimum step, or `max_attempts` hit.

**Phase 5 simplification:** Phase 5 starts with `UniformOffset` only (always shrink both axes by `step_mm`). `PerEdgeSlack` requires per-edge slack diagnostics from the validator — Phase 5.5 can add it. For the kvm prize (smaller rectangular board), uniform shrink is enough.

### State machine

```rust
struct ShrinkState {
    current_step_mm: f64,
    tried_axes_at_step: HashSet<u8>,  // empty = all axes available
    attempts: usize,
}

let mut state = ShrinkState {
    current_step_mm: budget.initial_step_mm,
    tried_axes_at_step: HashSet::new(),
    attempts: 0,
};

loop {
    if state.attempts >= budget.max_attempts { break; }
    if state.current_step_mm < budget.min_step_mm { break; }

    // Pick a candidate polygon: try uniform first; later add per-axis logic.
    let new_poly = match propose_uniform_shrink(world.board_edge().polygon.as_ref().unwrap(),
                                                state.current_step_mm,
                                                budget.min_bbox) {
        Some(p) => p,
        None => { break; }  // hit min_bbox
    };

    let snapshot = world.snapshot();
    world.set_board_edge(new_poly);

    // Re-run Phase 1-4 in a fresh round (rebuild stages each time because
    // stages take ownership of the DG; cheaper than persisting state).
    let success = run_phases_1_through_4(&mut world, dg.clone(), knobs.clone());

    if success {
        // Validate coverage.
        let cov = compute_coverage(&world);
        eprintln!("shrink advance: step={:.2}mm coverage={:.1}%", state.current_step_mm, cov * 100.0);
        if cov >= MIN_COVERAGE {
            // Commit; drop the snapshot and continue.
            // (We can't actually drop a snapshot with the current API, but it's
            // automatically reclaimed when next snapshot is taken or world goes out
            // of scope. Phase 5 simplification: ignore.)
            state.attempts += 1;
            continue;
        }
    }
    // Rolled back: shrink the step and try again.
    world.rollback(snapshot).expect("rollback");
    state.current_step_mm *= 0.5;
    state.attempts += 1;
}
```

### Output

Print the final shrunk polygon's bbox + coverage, and write the .kicad_pcb.

### Mise task

```toml
[tasks."pcb-engine:phase5"]
description = "Run pcb-engine Phase 1+2+3+4+5 (place + escape + global + detailed + shrink) on the kvm board"
run = """
SEED="${1:-42}"
RUN_ID="phase5-$(date +%s)"
OUT_DIR="/tmp/kvm-bench/$RUN_ID"
mkdir -p "$OUT_DIR"
cargo run --release -p pcb-engine --bin pcb-engine -- \\
  --phase 5 \\
  --seed "$SEED" \\
  --design hardware/design/kehvm.toml \\
  --out "$OUT_DIR/board.kicad_pcb"
echo "Output: $OUT_DIR/board.kicad_pcb"
"""
```

### Commit

ONE commit: "Wire Phase 5 shrink loop into pcb-engine --phase=5".

---

## Task 4: kvm Phase 5 smoke gate

**Files:**
- Create: `crates/pcb-detailed-router/tests/kvm_phase5_smoke_test.rs`

`#[ignore]` test that runs the full pipeline + shrink loop on the real kvm board and asserts:

- Final committed polygon's bbox is strictly smaller than 102.7×91.4mm on at least one axis.
- Final coverage ≥75%.
- Test completes within ~60 minutes wall time.

### Implementation note

The test is essentially: run the same logic as `bin/pcb-engine.rs`'s phase=5 branch but in test form. Refactor the shrink loop into a public function in `pcb-engine` lib that the test can call directly. e.g., `pcb_engine::run_phase5_shrink(dg, fp_db, knobs, shrink_budget) -> Phase5Report`.

### Commit

ONE commit: "Add kvm Phase 5 smoke gate (shrink integration)".

---

## Task 5: Phase 5 exit gate + tag

- [ ] All workspace tests green.
- [ ] kvm Phase 5 gate passes (≥1 mm shrink, ≥75% coverage).
- [ ] Legacy `pipeline:zero` build clean.

```bash
git tag pcb-engine-phase5
git commit --allow-empty -m "Phase 5 (integrated shrink) complete

Phase5 shrink loop iteratively shrinks the board polygon by uniform
offset (Phase 5 MVP — rectangular bbox) and re-runs Phase1+2+3+4.
Successful shrinks commit; failures roll back and bisect the step size.

Phase 5.5 will add per-edge-slack-driven shrinking and true polygon
inset (Clipper2) for non-rectangular boards.

kvm Phase 5 result: shrunk from 102.7x91.4mm to X×Y mm with ≥Y%
final coverage.

Next: Phase 5.5 (perEdgeSlack + WrapToPlacement) or Phase 6 (cleanup
legacy pipeline)."
```

---

## Self-Review Notes

- **Coverage:** spec's "Workstream 6: Board-Size Optimization Loop" + "Integrated Shrink and Non-Rectangular Outlines" — covered for rectangular boards. Non-rectangular polygon inset deferred to Phase 5.5.
- **Risk:** the shrink loop may not converge on the first run because Phase 1's placer convergence is not aware of the new polygon size — components placed at the bbox edge may slosh around. The hard clamp + bounds-aware legalize from Phase 1.5 mitigates this.
- **Performance:** each Phase 1-4 run is ~5 min on kvm (Phase 1+2+3 ≈ 130s, Phase 4 ≈ 130s). 12 attempts = ~60 min. The kvm gate's wall-time bound is 60 min.
- **Determinism:** the shrink loop is deterministic given (initial polygon, seed, budget). Each shrink attempt builds a fresh DG and runs Phase 1-4 deterministically.
- **API limitation:** SpatialWorld has snapshot/rollback but no "discard prior snapshot" — so each shrink attempt accumulates a snapshot. For 20 attempts on a kvm-sized world, that's 20 × ~2000 objects = 40k stored. Acceptable for Phase 5; Phase 6 cleanup can address.

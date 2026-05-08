# PCB Engine — Phase 5.5 (Shape-Aware Shrink) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Add `PerEdgeSlack` and `WrapToPlacement` shrink modes to Phase 5. Per-edge-slack mode picks the polygon edge with the most slack and shrinks it inward; wrap-to-placement uses a real polygon-inset library (Clipper2) so the shrinker works on non-rectangular boards.

**Phase 5 baseline:** tag `pcb-engine-phase5` (commit `51a2cbc6`). Phase 5 MVP supports `UniformOffset` for rectangular boards. The kvm board is rectangular, so this is sufficient for the kvm prize. Phase 5.5 generalizes to:
- Tighter shrinks driven by where the placement actually has slack (not blunt uniform).
- Non-rectangular boards (custom enclosure outlines, L-shaped, with cutouts).

---

## Phase 5.5 Acceptance (exit gate)

- `PerEdgeSlack` mode: shrinks the polygon edge with the most slack from committed geometry; on kvm with tight HDMI clusters this should pick the side opposite the BGA cluster.
- `WrapToPlacement` mode: real polygon inset via `clipper2` crate; handles concave self-intersection by clamping `step_mm` to local feature size.
- Synthetic L-shaped fixture: per-edge-slack mode shrinks the L's vertical leg if that's where the slack is, and the horizontal leg otherwise.
- kvm Phase 5 gate (rerun with `ShrinkMode::PerEdgeSlack`): shrinks more total area than `UniformOffset` did (tighter result).
- Tag: `pcb-engine-phase5.5`.

---

## Task 1: `propose_per_edge_shrink` helper

**Files:**
- Modify: `crates/pcb-world/src/shrink.rs`
- Modify: `crates/pcb-world/tests/shrink_test.rs`

```rust
/// Shrink a single edge of the polygon's bbox by step_mm, picked by index
/// (0=south, 1=east, 2=north, 3=west — matches CCW polygon traversal from min).
/// Phase 5.5 MVP: still bbox-based; Phase 5.6 can do real edge-segment shrinking.
/// Returns None if the new bbox would violate min_bbox.
pub fn propose_edge_shrink(
    current: &Polygon<f64>,
    step_mm: f64,
    edge: u8,
    min_bbox: (f64, f64),
) -> Option<Polygon<f64>>;
```

`edge=0` reduces `min.y` (raises south edge inward); `edge=2` reduces `max.y`; etc. Each individual edge can shrink while the others stay; this lets the shrinker pick the loosest edge.

Tests:
- South-edge shrink raises min.y by step_mm (board base moves up).
- East-edge shrink reduces max.x (board right moves left). Same as `propose_axis_shrink(axis=0)`.
- All four edges produce non-overlapping changes.

Commit: "Add per-edge bbox shrink helper".

---

## Task 2: `pick_slackest_edge` from validator output

**Files:**
- Modify: `crates/pcb-world/src/shrink.rs`
- Modify: `crates/pcb-world/tests/shrink_test.rs`

`SpatialWorld::query_edge_slack()` already exists from Phase 0 — it returns `Vec<(SegmentId, f64)>` (one entry per polygon exterior segment, with minimum distance from the segment to any committed object). Use it.

```rust
pub fn pick_slackest_edge(slacks: &[(SegmentId, f64)]) -> Option<SegmentId>;
```

Returns the segment id with the largest slack. Ties broken by lowest SegmentId.

Tests: feed a Vec of slacks, assert the picker returns the max.

Commit: "Add slackest-edge picker".

---

## Task 3: Wire `PerEdgeSlack` mode into Phase 5 driver

**Files:**
- Modify: `crates/pcb-engine/src/phase5.rs`

Inside `run_phase5_shrink`, when `budget.mode == ShrinkMode::PerEdgeSlack`:

```rust
match budget.mode {
    ShrinkMode::UniformOffset => {
        // existing logic
        propose_uniform_shrink(&current_poly, current_step, budget.min_bbox)
    }
    ShrinkMode::PerEdgeSlack => {
        let slacks = pcb_world::query::query_edge_slack(world);
        let edge = pcb_world::pick_slackest_edge(&slacks)
            .map(|s| (s.0 % 4) as u8)
            .unwrap_or(0);
        propose_edge_shrink(&current_poly, current_step, edge, budget.min_bbox)
    }
    ShrinkMode::WrapToPlacement => {
        propose_wrap_to_placement(world, &current_poly, current_step, budget.min_bbox)
    }
}
```

Add a flag-flip test in the bin or via env var so the user can switch modes without recompiling.

Commit: "Wire PerEdgeSlack mode into Phase 5 driver".

---

## Task 4: Add Clipper2 dep + `propose_wrap_to_placement`

**Files:**
- Modify: `crates/pcb-world/Cargo.toml` — add `clipper2 = "0.4"` (or whatever version supports `geo_types::Polygon` interop)
- Modify: `crates/pcb-world/src/shrink.rs`

```rust
/// Inset the polygon uniformly via Clipper2. Handles concave corners and
/// self-intersection by clamping step_mm if the inset would self-intersect.
/// Returns None if the result would violate min_bbox or self-intersect catastrophically.
pub fn propose_wrap_to_placement(
    _world: &SpatialWorld,  // currently unused; future: use bbox of committed objects
    current: &Polygon<f64>,
    step_mm: f64,
    min_bbox: (f64, f64),
) -> Option<Polygon<f64>>;
```

Clipper2's `inflate` function with negative delta does inset. For Phase 5.5, signature accepts `f64` step and returns the result polygon (or None on degenerate result).

Tests:
- Rectangle insets to a smaller rectangle.
- L-shape insets correctly (concave corner stays concave).
- Step too large for the local feature size returns None.

Commit: "Add Clipper2-based propose_wrap_to_placement".

---

## Task 5: WrapToPlacement mode in Phase 5

**Files:**
- Modify: `crates/pcb-engine/src/phase5.rs`

Wire `WrapToPlacement` arm of the match. Same snapshot/rollback semantics; the proposal function does the heavy lifting.

Commit: "Wire WrapToPlacement mode into Phase 5".

---

## Task 6: Synthetic L-shaped fixture test

**Files:**
- Create: `crates/pcb-engine/tests/phase5_lshape_test.rs`

```rust
// L-shape: 100×80mm board with a 40×30mm rectangular cutout in the upper-right corner.
//
//  +------------+------+
//  |            |      |    (cutout removes the upper-right 40x30)
//  +------+-----+      |
//         |            |
//  +------+            |
//  |                   |
//  +-------------------+
```

Place 4 components on the L. Verify per-edge slack picks the correct side based on where the components landed. Verify wrap-to-placement insets the L correctly.

Commit: "Add L-shaped polygon fixture test".

---

## Task 7: Phase 5.5 exit gate + tag

- [ ] All workspace tests green.
- [ ] L-shape fixture passes (per-edge picker works on non-rectangular polygons).
- [ ] kvm Phase 5 gate rerun with `PerEdgeSlack` and `WrapToPlacement` modes; both at least match `UniformOffset`'s shrinkage.

```bash
git tag pcb-engine-phase5.5
git commit --allow-empty -m "Phase 5.5 (shape-aware shrink) complete

PerEdgeSlack mode: shrinks the polygon edge with the most slack
(via existing query_edge_slack diagnostic). Tighter result than
uniform shrink because it doesn't waste reduction on already-tight
edges.

WrapToPlacement mode: real polygon inset via Clipper2. Works on
non-rectangular boards (L-shape, custom outlines, cutouts). Clamps
step size on concave corners to avoid self-intersection.

kvm result: PerEdgeSlack shrunk X×Y mm vs UniformOffset's A×B mm.

Verification:
- cargo test --workspace: green.
- L-shape synthetic fixture: per-edge picker + wrap-to-placement
  both pass.
- kvm Phase 5 gate (PerEdgeSlack mode): tighter result than Phase 5
  baseline.

Phase 5.5 closes the spec's 'integrated shrink and non-rectangular
outlines' workstream. Phase 6 (cleanup) is the only remaining phase."
```

---

## Self-Review Notes

- **Scope:** generalizes Phase 5 to non-rectangular boards and slack-driven shrinking. No algorithm changes elsewhere.
- **Risk:** `clipper2` crate's geo-types interop. If the conversion isn't ergonomic, fallback is `geo` crate's buffer (which uses GEOS under the hood; needs the `geos` feature on `geo`). Check both before committing to Clipper2.
- **Determinism:** Clipper2 is deterministic given input + parameters.
- **kvm relevance:** kvm is rectangular, so Phase 5.5 doesn't change kvm wins meaningfully — but it makes the engine usable for any board with a custom outline (e.g., the user's custom carrier shapes).

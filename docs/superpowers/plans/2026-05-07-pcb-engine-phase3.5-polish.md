# PCB Engine — Phase 3.5 (Global Router Polish) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development.

**Goal:** Tighten Phase 3 along two specific axes: plumb the real g-cell grid origin/pitch through to `GlobalRouteOverflowCost` (currently assumes (0,0) and 1.0mm), and diagnose/dedupe the unexpectedly high via count on kvm (1047 vias, far more than the ~50 components warrant).

**Phase 3 baseline:** tag `pcb-engine-phase3` (commit `25eabc15`). All Phase 3 gates pass with the recent wiring fixes (Phase 3 coverage now 100% on kvm).

---

## Phase 3.5 Acceptance (exit gate)

- `GCellGrid` carries explicit `origin: (f64, f64)` field; `init_gcell_grid` takes it; `GlobalRouteOverflowCost` reads grid.origin instead of assuming `(0, 0)`.
- kvm Phase 3 mise smoke (`mise run pcb-engine:phase3 42`) reports a via count proportional to component count + escape vias + global-route vias — not 20× component count. Specific target: `n_vias ≤ 5 × n_components` (kvm has ~50 components → expect ≤ 250 vias).
- All prior gates remain green; coverage stays ≥80% (currently 100%).
- Tag: `pcb-engine-phase3.5`.

---

## Task 1: Plumb grid origin/pitch through GlobalRouteOverflowCost

**Files:**
- Modify: `crates/pcb-world/src/gcell.rs` — add `pub origin: (f64, f64)` field.
- Modify: `crates/pcb-world/src/world.rs` — `init_gcell_grid` takes origin parameter.
- Modify: callers of `init_gcell_grid` to pass an origin (Phase 3 stage, prior tests). Default `(0.0, 0.0)` is fine for tests that don't care.
- Modify: `crates/pcb-placer-v2/src/cost/global_route.rs` — read `grid.origin` and `grid.pitch_mm` in `sample_overflow_at`.
- Modify: tests in `crates/pcb-placer-v2/tests/cost_global_route_test.rs` if they assumed origin (0,0).

### Steps

1. Add `pub origin: (f64, f64)` to `GCellGrid` struct, default `(0.0, 0.0)`.

2. Update `GCellGrid::new` signature to take `origin: (f64, f64)` *OR* leave the new field exposed and have callers set it directly (less API churn — pick whichever feels less invasive). Recommended: add a constructor `GCellGrid::with_origin(width, height, layers, pitch, origin)` and keep the old `new` for back-compat (sets origin to (0,0)).

3. Update `SpatialWorld::init_gcell_grid` signature: `fn init_gcell_grid(&mut self, w: u16, h: u16, layers: u8, pitch_mm: f64, origin: (f64, f64))`. This is a breaking change. Find all callers (grep `init_gcell_grid`) and add `(0.0, 0.0)` as the new arg. The Phase 3 stage in `crates/pcb-global-router/src/stage.rs` should pass the actual `(min_x, min_y)`.

4. In `crates/pcb-placer-v2/src/cost/global_route.rs`'s `sample_overflow_at`: replace the hardcoded `world_x.floor()` with `((world_x - grid.origin.0) / grid.pitch_mm).floor()`. Same for y.

5. Run all tests; fix any test fixtures that broke (most should still pass since they used (0,0) implicitly).

6. ONE commit: "Plumb g-cell grid origin/pitch through GlobalRouteOverflowCost".

---

## Task 2: Dedupe vias on kvm

**Files:**
- Modify: `crates/pcb-escape/src/commit.rs` — guard against duplicate via positions when the world already has a via at the same `(net, span, pos)`.
- Possibly: `crates/pcb-global-router/src/commit.rs` — the global router currently doesn't emit vias (only Tracks), so this may not need changes. Verify.

### Background

The Phase 3 kvm run reports 1047 vias for ~50 components. Even if every component is a multi-pad BGA (the dense ones aren't all of them), 1047 is suspicious. Likely causes:

- **Phase 2 escape allocator emits a Via per pad** — for a 36-pad BGA, that's 36 vias just from escape. Across the 7 dense packages (188 dense-package pads), that's 188 escape vias. So 188 of the 1047 are likely correct.
- **Plus** Phase 1's pad commits (which don't emit vias).
- **Plus** Phase 3 global router commits (no vias from global router today; only Tracks).

So 1047 is wrong — but where do the extras come from? Hypothesis: the Phase 2 stage runs once but the world's `dense_packages` list grows on subsequent calls, so re-runs in the round loop re-commit. OR: each MST tree-edge in the global router is being committed as a Track but with implicit endpoint vias. Investigate.

### Steps

1. **Diagnose.** Add a debug print to the bin's phase=3 branch that breaks out via counts by `Source` (`Stage::Place`, `Stage::Escape`, `Stage::GlobalRoute`):

   ```rust
   let mut via_by_stage: std::collections::HashMap<pcb_world::Stage, usize> = Default::default();
   for (_, e) in world.iter() {
       if matches!(e.object, pcb_world::WorldObject::Via { .. }) {
           *via_by_stage.entry(e.source).or_insert(0) += 1;
       }
   }
   eprintln!("vias by stage: {via_by_stage:?}");
   ```

   Run `mise run pcb-engine:phase3 42` and report which stage produced the most vias.

2. **Likely fix (if Phase 2 is the culprit):**
   - The round loop calls each stage repeatedly. Phase 2's `commit_allocation` does not check whether a via for the same pad already exists, so each round adds a new copy.
   - Make `commit_allocation` idempotent: before inserting a Via for pad X, check whether a Via with `drilled_pad == Some(X)` already exists in the world. If so, skip.

   Concretely:
   ```rust
   fn pad_already_has_via(world: &SpatialWorld, pad_id: &PadId) -> bool {
       world.iter().any(|(_, e)| matches!(&e.object,
           WorldObject::Via { drilled_pad: Some(p), .. } if p == pad_id))
   }
   ```
   Use this before inserting in commit.rs.

3. **Alternate likely fix (if Phase 3 is the culprit):**
   - The global router commits Tracks per MST edge. If each MST edge accidentally emits a Via at each endpoint (it shouldn't — only Tracks per the Phase 3 plan), dedupe similarly.

4. **Verify.** After the fix, re-run `mise run pcb-engine:phase3 42`. Expected: `n_vias` drops dramatically (target ≤ 250 for kvm).

5. **Re-run all gates:** Phase 1.5, Phase 2 escape, Phase 2 coverage, Phase 3 — all must remain green.

6. ONE commit: "Dedupe vias across rounds in escape commit".

---

## Task 3: Phase 3.5 exit gate + tag

- [ ] All workspace tests green.
- [ ] All four kvm smoke gates pass.
- [ ] `mise run pcb-engine:phase3 42` reports `n_vias ≤ 5 × n_components` (≤ 250 for kvm).
- [ ] Tag and complete:

```bash
git tag pcb-engine-phase3.5
git commit --allow-empty -m "$(cat <<'EOF'
Phase 3.5 (global router polish) complete

- GCellGrid carries explicit origin field; init_gcell_grid takes it;
  GlobalRouteOverflowCost reads grid.origin instead of assuming (0,0).
- Phase 2 escape commit_allocation is now idempotent across rounds:
  pads with an existing via in the world don't get a duplicate.
  kvm via count dropped from N to N' (within target).

Verification: all prior gates green; via count proportional to
real geometry; kvm Phase 3 coverage stays at 100%.

Next: Phase 4 (detailed router rewire to read pcb-world).
EOF
)"
```

---

## Self-Review Notes

- **Coverage:** Closes both polish items from Phase 3's exit notes. The third (4 nets missing global tracks) was already resolved by the wiring fixes in commit `96a594b3`.
- **Risk:** Task 2's dedupe could mask real bugs if escape allocator legitimately wants to emit multiple vias per pad for some reason (e.g., parallel paths). Phase 4 detailed router will tell us.
- **Type consistency:** Adds one field to `GCellGrid`; updates one constructor signature. Low blast radius.

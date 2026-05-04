# Rotation as a first-class placer constraint — design

**Date:** 2026-05-03
**Owner:** Josh
**Goal:** Make component rotation a true placer degree of freedom under
flexible per-component constraints (fixed, discrete set, snap-to-N°,
or fully smooth/continuous), so the placer can break out of local
minima it can't escape with translation-only moves.

## Background

The current placer treats rotation as an externally-set value:
- Edge connectors get `fixed_rotations: HashMap<comp_idx, f64>` from
  `pcb_io.rs:497` based on their edge constraint.
- All other components default to 0°.
- Routing-failure feedback (`orchestrate.rs:3298-3334`) suggests
  rotation hints between rounds; those are unconditionally written
  back into `fixed_rotations`.
- The placer's HPWL gradient consumes the current rotation via
  `placer_input.rotation_hints` (in `netlist.rs::PinArrays::build_with_rotations`),
  which rotates pin offsets. But the placer never *changes* rotation
  during optimization.

We've burned through a lot of router-side improvements (0S/8U → 0S/3U)
and the remaining N-side BGA escape failures appear to be local-minimum
in the current placement. Adding rotation as a degree of freedom gives
the placer more options to escape: rotating U5, the HDMI connector,
or filter clusters by 90° / 45° / arbitrary angles can break the
deadlock without manual schematic edits.

The user's framing: "we should be able to constrain it like 45 degree
increments only or we should be able to let it be smooth and weird and
just eat the compute time." Constraints are first-class — the placer
respects whatever the user/component spec dictates.

## Scope

- Add `RotationConstraint` enum to placer types: `Fixed`, `Discrete`,
  `SnapStep` (with `step = 0.0` meaning continuous/smooth).
- Per-component override + board-level default in TOML.
- Optimizer integration: continuous gradient w.r.t. θ in WL-LSE, plus
  discrete refinement in SA refine pass.
- Migrate `fixed_rotations: HashMap` to per-component
  `Component.rotation_constraint`.
- Backward-compatible default cascade so the existing kvm-board TOML
  works unchanged.

**Out of scope:**
- Schematic pin-swap optimization (separate spec).
- "Selective inflation" — we considered anchoring components on
  pressured nets to prevent the placer from displacing decoupling caps,
  but the wirelength gradient already handles this implicitly. No
  hand-anchoring needed.
- KiCad symbol/footprint metadata for rotation constraints (could be a
  follow-up; for now we drive everything from design TOML).
- Per-net rotation-friendliness hints (future feature).
- Constraint inheritance across hierarchical TOML circuits (each circuit
  stands alone).

## Architecture

```
TOML  ─────────────────────►  pcb_io::build_placer_input
hardware/design/...                  │
component.rotation = { ... }         ▼
[board].default_rotation     PlacerInput
                                  │
                                  ▼
                             optimizer.rs::place
                              ├── Nesterov gradient (incl. ∂WL/∂θ)
                              ├── density / near-pair / module-pair
                              ├── snap θ to RotationConstraint each step
                              ▼
                             optimizer.rs::sa_refine
                              ├── per-component try-each-discrete-θ
                              ├── accept if score improves
                              ▼
                             legalize::legalize
                              ├── re-snap θ to constraint
                              ▼
                             PlacerOutput { positions, rotations }
```

Existing routing-failure feedback (`orchestrate.rs::run_pipeline` round
loop) still suggests rotations between rounds, but each suggestion is
snapped to the destination component's `RotationConstraint` before
being applied.

## Component 1: `RotationConstraint` type

### New type in `crates/placer/src/types.rs`

```rust
/// A rotation constraint applied to one or more components.
///
/// All angles are in degrees, in the range [0, 360). The placer's
/// optimizer respects the constraint at every step:
///   - Fixed:    skipped from rotation optimization entirely
///   - Discrete: SA-style try-each at refinement; gradient ignored
///   - SnapStep: continuous gradient if step < 1.0, else post-snap
///               to nearest multiple of step at refinement
#[derive(Debug, Clone, PartialEq)]
pub enum RotationConstraint {
    Fixed(f64),
    Discrete(Vec<f64>),
    SnapStep(f64),
}

impl RotationConstraint {
    /// Default for a generic SMD component on a typical PCB:
    /// orthogonal-only rotation in 90° increments.
    pub fn default_orthogonal() -> Self {
        RotationConstraint::SnapStep(90.0)
    }

    /// Snap an arbitrary angle to the nearest constraint-valid value.
    pub fn snap(&self, theta: f64) -> f64 { /* impl */ }

    /// Iterate the discrete set of legal rotations, if any.
    /// Returns None for SnapStep(< 5.0) — too dense to SA-enumerate;
    /// SA-refine should defer to gradient for those. Returns Some with
    /// up to 72 entries for SnapStep(N≥5). Returns the explicit set
    /// for Discrete (capped at 36 entries).
    pub fn discrete_set(&self) -> Option<Vec<f64>> { /* impl */ }

    /// True if rotation is a free parameter under this constraint.
    pub fn is_optimizable(&self) -> bool {
        !matches!(self, RotationConstraint::Fixed(_))
    }
}
```

### New fields

- `Component.rotation_constraint: RotationConstraint`
- `PlacerInput.default_rotation_constraint: RotationConstraint`

### Default cascade

In `pcb_io.rs::build_placer_input`:
1. Hardcoded fallback: `RotationConstraint::default_orthogonal()` (90° snap).
2. Apply `[board].default_rotation` if set.
3. Apply per-component `rotation` override if set.
4. Edge connectors with positional constraints get
   `RotationConstraint::Fixed(angle)` directly (replacing today's
   `HashMap<comp_idx, f64>` return).

### Sentinel: empty `Discrete`

`Discrete(vec![])` is treated as `Fixed(0.0)` (no rotation allowed).
Documented; tested.

### Tests

- `rotation_constraint_default_orthogonal_is_snap_90` — default helper.
- `rotation_constraint_snap_to_discrete_set_picks_nearest` — given
  `Discrete([0, 90, 180, 270])`, `snap(47.0) == 0.0`, `snap(46.0) == 0.0`,
  `snap(45.0) == 0.0` (tie → smaller).
- `rotation_constraint_snap_step_zero_is_identity` —
  `SnapStep(0.0).snap(47.3) == 47.3` (no snapping).
- `rotation_constraint_snap_step_90_to_grid` —
  `SnapStep(90).snap(47.3) == 0.0`, `SnapStep(90).snap(120.0) == 90.0`.
- `rotation_constraint_fixed_is_not_optimizable` —
  `Fixed(0).is_optimizable() == false`; all others true.
- `rotation_constraint_discrete_empty_treated_as_fixed_zero` —
  `Discrete(vec![]).snap(45.0) == 0.0`, `is_optimizable() == false`.

## Component 2: Continuous gradient

### Math

For a pin at offset `(ox, oy)` from component center rotated by θ:
```
pin_world.x = comp.x + ox·cos(θ) - oy·sin(θ)
pin_world.y = comp.y + ox·sin(θ) + oy·cos(θ)
∂pin_world.x/∂θ = -ox·sin(θ) - oy·cos(θ)
∂pin_world.y/∂θ =  ox·cos(θ) - oy·sin(θ)
```

The WL-LSE gradient (`gradient.rs::wl_lse_grad`) sums smoothed log-sum-exp
over all pins in each net. Chain rule gives `∂WL/∂θ` per component as the
sum over the component's pins of `∂WL/∂pin_world · ∂pin_world/∂θ`.

Density and near-pair / module-pair gradients operate on component
*centers* — they have no rotation contribution.

### Integration in `optimizer.rs::place`

- New `vel_θ: Vec<f64>`, `grad_θ: Vec<f64>` (length n).
- New scalar `lr_rot` (rotation learning rate, in degrees per step).
  Initial value `0.5` — for a 10mm-wide component, 0.5° rotation moves
  a corner pin by ~87µm, comparable to translation lr's 50µm/step.
- `wl_lse_grad` extended to return `grad_θ` alongside `grad_x`/`grad_y`.
- Inside the existing iteration loop:
  ```rust
  for i in 0..n {
      if !components[i].rotation_constraint.is_optimizable() {
          grad_θ[i] = 0.0;
          continue;
      }
      // Nesterov step on θ.
      vel_θ[i] = beta * vel_θ[i] - lr_rot * grad_θ[i];
      θ[i] += vel_θ[i];
      // Snap to constraint after each step (lazy snapping; final-state
      // snap also at legalize). Cheap.
      θ[i] = components[i].rotation_constraint.snap(θ[i]);
  }
  ```
- For `Fixed` constraints, gradient is zeroed and θ is held at its
  fixed value (which is set once at initialization via the constraint).

### Active for which constraints

The threshold for "is this constraint dense enough that SA-refine should
try every candidate?" is `step ≥ 5.0°` — that gives at most 72
candidates per component, tractable for SA. Below 5° (1°, 0.5°, 0.1°,
or pure 0.0 continuous), gradient handles it; SA skips.

- `SnapStep(0.0)` — continuous, no snap. Pure gradient. SA skips.
- `SnapStep(N) for 0 < N < 5.0` — gradient runs continuously, snapped
  at the end of each iteration to the fine grid (0.1°, 0.5°, 1°, etc).
  User pays compute time as agreed. SA skips.
- `SnapStep(N≥5.0)` — gradient runs continuously *between* SA-refine
  passes; SA-refine tries each candidate from the implicit grid
  `[0, N, 2N, ..., 360-N]` (max 72 entries at N=5).
- `Discrete(...)` — gradient ignored (the candidates are not
  necessarily on a regular grid); only SA-refine adjusts θ. Maximum
  candidate set size capped at 36 — TOML with more is a hard error
  at parse time (unlikely; just defensive).
- `Fixed` — never optimized.

### Tests

- `rotation_gradient_descends_to_optimum_for_smooth_constraint` —
  synthetic 2-pin net where optimum is at 45°, single component with
  `SnapStep(0)`. Run gradient. Final θ within 1° of 45°.
- `rotation_gradient_zeroed_for_fixed_components` — component with
  `Fixed(0)`, gradient run, θ unchanged.

## Component 3: Discrete refinement

### Integration in `optimizer.rs::sa_refine`

The existing SA refine pass perturbs positions and accepts/rejects by
score. Extend: at each SA iteration, also try rotating each non-Fixed
component to each angle in `constraint.discrete_set()`, accept if score
improves.

```rust
for comp_idx in 0..n {
    let constraint = &components[comp_idx].rotation_constraint;
    let Some(candidates) = constraint.discrete_set() else {
        continue;  // SnapStep < 1.0; gradient handles it
    };
    let original_θ = θ[comp_idx];
    let original_score = score(...);
    let mut best_θ = original_θ;
    let mut best_score = original_score;
    for cand_θ in candidates {
        θ[comp_idx] = cand_θ;
        let s = score(...);
        if s < best_score {
            best_score = s;
            best_θ = cand_θ;
        }
    }
    θ[comp_idx] = best_θ;
}
```

### Why both gradient and discrete

- Continuous gradient finds smooth optima but stalls in local minima
  where a 90° flip would unstick things.
- Discrete refinement explicitly tries those flips.
- SOTA tools (DREAMPlace, Replace, RippleFPGA) do both.

### `discrete_set()` for `SnapStep(N≥1.0)`

Returns `[0, N, 2N, ..., 360-N]` — the implicit discrete set of the
snap grid. SA-refine treats this as a discrete option set even though
the user wrote `SnapStep`.

### Tests

- `discrete_refinement_picks_better_orientation` — component with
  asymmetric pin layout where 90° rotation reduces WL. Run SA refine.
  Final rotation = 90°.
- `discrete_refinement_skips_continuous_constraints` — component with
  `SnapStep(0.5)`, SA refine runs but no rotation candidate is tried
  for that component (continuous).
- `snap_step_90_discrete_set_is_orthogonal_quartet` —
  `SnapStep(90).discrete_set() == Some(vec![0, 90, 180, 270])`.

## Component 4: Legalization

`legalize.rs::legalize` snaps components to legal positions to clear
overlaps. After legalization:
- Re-snap each component's θ to its constraint via
  `RotationConstraint::snap(θ)`. No-op if already snapped (cheap).
- Ensures floating-point drift during gradient doesn't leave a
  component slightly off its constraint.

### Test

- `legalize_resnaps_rotation_to_constraint` — component with
  `SnapStep(90)` and θ=89.99 after gradient. After legalize, θ exactly
  90.0.

## Component 5: TOML schema

### Per-component

In `hardware/design/circuits/*.toml` (or main `kehvm.toml`):

```toml
# Edge connector — physically constrained orientation
[[component]]
ref = "J1_USB"
mpn = "USB4090-30-A"
rotation = { fixed = 0.0 }

# BGA — orthogonal only
[[component]]
ref = "U5"
mpn = "TC358743XBG"
rotation = { snap_step = 90.0 }

# Generic SMD where 45° is fine
[[component]]
ref = "Q1"
mpn = "DMG2305UX-7"
rotation = { snap_step = 45.0 }

# Mystery component — let it find any angle
[[component]]
ref = "U7_FERRITE_BEAD"
rotation = { snap_step = 0.0 }   # smooth/continuous

# Custom set
[[component]]
ref = "FB1"
rotation = { discrete = [0.0, 90.0, 180.0, 270.0] }
```

### Board-level default

```toml
[board]
default_rotation = { snap_step = 90.0 }
```

If absent, fallback is `SnapStep(90.0)` — matches today's behavior so
the kvm-board's existing TOML works unchanged.

### Serde representation

```rust
#[derive(Debug, Clone, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RotationConstraintToml {
    Fixed(f64),
    Discrete(Vec<f64>),
    SnapStep(f64),
}
```

`From<RotationConstraintToml> for RotationConstraint` for the conversion.

### Test

`rotation_constraint_toml_roundtrip` — write a representative TOML
with all four forms (Fixed, Discrete, SnapStep continuous, SnapStep
orthogonal); parse; assert per-component constraints match expected;
assert default cascade picks board default for unset components.

## Component 6: Migration of existing `fixed_rotations` HashMap

### Today
- `pcb_io.rs:497` builds `fixed_rotations: HashMap<usize, f64>`
  from edge constraints.
- Returned alongside `PlacerInput` and `ConstraintSet`.
- Used in `orchestrate.rs:1890, 2022, 3299, 3328`.

### After
- `pcb_io.rs::build_placer_input` returns `(PlacerInput, ConstraintSet)`
  — the HashMap is dropped from the return tuple.
- Edge connector's fixed rotation goes into
  `Component.rotation_constraint = Fixed(angle)` directly.
- `orchestrate.rs` migrates:
  - `for (&idx, &rot) in &fixed_rotations { rotations[idx] = rot; }` →
    walk `placer_input.components[idx].rotation_constraint`; if `Fixed(angle)`,
    use that, else use the placer output's discovered rotation.
  - The round-feedback rotation-hints loop (line 3298-3334) snaps each
    suggested rotation to the destination component's `RotationConstraint`
    before applying. If the constraint is `Fixed`, the hint is logged
    as info-only and not applied.

## Verification

### Unit tests

Per-component listed in each section above.

### Integration tests

`tests/rotation_constraint_integration.rs`:
- 2-component synthetic design, asymmetric pin layout, default
  `SnapStep(90)`. Run full placer. Final rotations are multiples of 90°.
- Same design with `SnapStep(0)` board-default. Final rotations are
  arbitrary floats (continuous).
- Same design with `Fixed(0)` per-component. Final rotations all 0.

### End-to-end bench

`mise run pipeline:zero 42 1 2000`:
- With `[board].default_rotation = { snap_step = 90.0 }` (matches
  current implicit default): result must match the 0S/3U baseline at
  commit `9f004e3` ± 1U.
- Stretch: with U5 set to `SnapStep(45)`: the placer can rotate U5 by
  45° at most. If 45° rotation helps escape HDMI N-side contention,
  result improves below 0S/3U.

### Stop conditions

- Default config benchmark regresses by more than 1U vs `9f004e3`:
  halt and reassess.
- `cargo test --workspace --lib` non-green: fix before merging.

## Implementation order (for the plan)

1. `RotationConstraint` type + helpers + tests (Component 1).
2. Migrate `Component.rotation_constraint` field; update `pcb_io.rs`
   to populate it; remove `fixed_rotations` HashMap return; migrate
   orchestrator call sites (Component 6).
3. Bench: must match 0S/3U baseline (no behavior change yet).
4. SA refine extension: discrete rotation candidates (Component 3).
5. Bench: with default `SnapStep(90)`, may improve slightly via SA flips.
6. Continuous gradient on θ (Component 2).
7. Bench: smooth optimization should match or improve SA-only result.
8. Legalization re-snap (Component 4).
9. TOML schema + parsing + roundtrip test (Component 5).
10. Bench: with U5 `SnapStep(45)` per spec, see if 45° helps.

## Estimated scope

- Component 1 (type + helpers): ~150 LOC + ~80 LOC tests
- Component 2 (gradient): ~80 LOC + ~60 LOC tests
- Component 3 (SA refine): ~80 LOC + ~60 LOC tests
- Component 4 (legalize re-snap): ~30 LOC + ~30 LOC tests
- Component 5 (TOML + serde): ~100 LOC + ~60 LOC tests
- Component 6 (migration): ~150 LOC across pcb_io.rs and orchestrate.rs

**Total: ~590 LOC + ~290 LOC tests.**

## References

- Existing rotation infrastructure:
  `crates/placer/src/netlist.rs::PinArrays::build_with_rotations`
  (applies rotation_hints to pin offsets).
- Existing `fixed_rotations` HashMap:
  `crates/pipeline/src/pcb_io.rs:497`,
  `crates/pipeline/src/orchestrate.rs:1890, 2022, 3299, 3328`.
- Routing-failure heatmap (already committed, composes with this):
  commits `bd49a05`, `2fa6a41`, `1e548ad`.
- Current 0S/3U baseline: commit `9f004e3`.
- SOTA: DREAMPlace + Replace use gradient on rotation; RippleFPGA uses
  SA-style discrete refinement; both treat rotation as a first-class
  placer parameter.

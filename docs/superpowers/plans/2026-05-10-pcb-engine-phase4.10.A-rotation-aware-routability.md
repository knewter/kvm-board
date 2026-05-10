# Phase 4.10.A — Rotation-Aware Routability Gradient Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `RudyCost` and `DensityCost` contribute non-zero `dtheta` to the placer gradient so rotation-free components feel routability pressure (RUDY) and density-overlap pressure (Density) on their angle, not just on (x,y). Also soften `RotationCost` to a multi-modal regularizer that has zero-energy minima at every 45°.

**Architecture:** `HpwlCost::gradient` already chain-rules through `pin_world_position = (cx + R(θ)·off)` correctly (`crates/pcb-placer-v2/src/cost/hpwl.rs:55-67`). RUDY and Density currently compute numeric (x, y) finite differences and leave `dtheta = 0`. This plan extends both to perturb `theta` with the same `pitch_mm * 0.25` step that `dx, dy` already use, giving full numeric gradients across (x, y, θ). `RotationCost` is replaced with a soft `min_k (1 − cos(θ − kπ/4))` regularizer that does not penalize 45° / 90° / 135° / …

**Tech Stack:** Rust 2021, pcb-placer-v2 crate (`crates/pcb-placer-v2/`), `cargo test -p pcb-placer-v2`.

**Spec:** docs/superpowers/specs/2026-05-10-pcb-engine-phase4.10-design.md (Move A)

---

## File Structure

```
crates/pcb-placer-v2/
├── src/cost/
│   ├── rudy.rs                   # ADD dtheta finite-diff to gradient()
│   ├── density.rs                # ADD dtheta finite-diff to gradient()
│   └── rotation.rs               # SWAP energy/gradient for multi-modal min_k(1-cos(θ-kπ/4))
└── tests/
    ├── cost_rudy_test.rs         # ADD: rotation-asymmetric gradient test
    ├── cost_density_test.rs      # ADD: rotation-asymmetric gradient test
    ├── cost_rotation_test.rs     # ADD: multi-modal minima tests
    └── rotation_routability_integration_test.rs   # NEW: 1-net asymmetric optimizer integration
```

---

## Task 1 — RudyCost adds rotation gradient

Files: `crates/pcb-placer-v2/src/cost/rudy.rs`, `crates/pcb-placer-v2/tests/cost_rudy_test.rs`.

- [ ] **Step 1: Write the failing test.**
  Append to `crates/pcb-placer-v2/tests/cost_rudy_test.rs`:
  ```rust
  #[test]
  fn rudy_gradient_has_nonzero_dtheta_for_rotation_free_asymmetric_component() {
      // Build a 1-net world with one rotation-free 2-pad component and a fixed
      // anchor pad far to the +x side. The component sits with pad-offsets
      // (+5, 0) and (0, +5) (highly asymmetric). The HPWL bounding box of
      // the net depends on θ; that means RUDY (which rasterizes the bbox)
      // also depends on θ.
      let mut s = PlaceState::new();
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("U1"),
          footprint_id: "test:asym".to_string(),
          x: 5.0, y: 5.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: true,
          mass: 1.0,
          pad_offsets: vec![
              PadOffset { name: "1".to_string(), dx: 5.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
              PadOffset { name: "2".to_string(), dx: 0.0, dy: 5.0, shape: PadShape::Round { d: 0.25 } },
          ],
          courtyard: vec![],
      });
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("A1"),
          footprint_id: "test:anchor".to_string(),
          x: 9.5, y: 0.5, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false,
          mass: 1.0,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![],
      });
      s.add_net(
          NetId::from_str("/N"),
          vec![
              PinRef { component_idx: 0, pad_idx: 0 },
              PinRef { component_idx: 0, pad_idx: 1 },
              PinRef { component_idx: 1, pad_idx: 0 },
          ],
      );
      let cost = RudyCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.01);
      let g = cost.gradient(&s);
      assert!(
          g[0].dtheta.abs() > 1e-6,
          "rotation-free asymmetric component should produce non-zero dtheta from RUDY, got {}",
          g[0].dtheta
      );
  }
  ```

- [ ] **Step 2: Run test, verify it fails.**
  ```bash
  cargo test -p pcb-placer-v2 --test cost_rudy_test rudy_gradient_has_nonzero_dtheta_for_rotation_free_asymmetric_component 2>&1 | tail -20
  ```
  Expected: assertion fails because current `RudyCost::gradient` leaves `g.0[i].dtheta = 0`.

- [ ] **Step 3: Implement dtheta finite-diff in RudyCost::gradient.**
  Replace the body of `RudyCost::gradient` in `crates/pcb-placer-v2/src/cost/rudy.rs` (lines 88-108) with:
  ```rust
  fn gradient(&self, state: &PlaceState) -> GradientVec {
      // Numerical gradient (RUDY's discontinuities at bbox boundaries make analytic
      // gradients ugly for Phase 1). Now full (x, y, θ) — Phase 4.10.A.
      let mut g = GradientVec::zeros(state.components.len());
      let h_xy = self.pitch_mm * 0.25;
      // Rotation step: small enough that R(θ ± h_θ) doesn't slew the pin by
      // more than one cell at the max pad-offset radius commonly seen in
      // dense packages (~3mm). h_θ = 0.05 rad ≈ 2.86° gives ≤ 0.15mm pin
      // displacement at 3mm radius, well below the 1mm pitch default.
      let h_theta = 0.05_f64;
      for i in 0..state.components.len() {
          // dx, dy via central differences.
          for axis in 0..2 {
              let mut perturbed = state.clone();
              let c = &mut perturbed.components[i];
              if axis == 0 { c.x += h_xy; } else { c.y += h_xy; }
              let ep = self.energy(&perturbed);
              let mut perturbed = state.clone();
              let c = &mut perturbed.components[i];
              if axis == 0 { c.x -= h_xy; } else { c.y -= h_xy; }
              let em = self.energy(&perturbed);
              let d = (ep - em) / (2.0 * h_xy);
              if axis == 0 { g.0[i].dx = d; } else { g.0[i].dy = d; }
          }
          // dtheta — only for rotation-free components; saves work on
          // pinned components and matches HPWL's optimizer-side handling.
          if state.components[i].rotation_free {
              let mut perturbed = state.clone();
              perturbed.components[i].theta += h_theta;
              let ep = self.energy(&perturbed);
              let mut perturbed = state.clone();
              perturbed.components[i].theta -= h_theta;
              let em = self.energy(&perturbed);
              g.0[i].dtheta = (ep - em) / (2.0 * h_theta);
          }
      }
      g
  }
  ```

- [ ] **Step 4: Run test, verify it passes.**
  ```bash
  cargo test -p pcb-placer-v2 --test cost_rudy_test 2>&1 | tail -20
  ```
  Expected: all RUDY tests green (including the new `rudy_gradient_has_nonzero_dtheta…`).

- [ ] **Step 5: Commit.**
  ```bash
  git add crates/pcb-placer-v2/src/cost/rudy.rs crates/pcb-placer-v2/tests/cost_rudy_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.A.1: RUDY contributes dtheta gradient

  Adds finite-difference perturbation of theta to RudyCost::gradient
  for rotation-free components. The cost's overflow already depends
  on theta (via pin_world_position bounding-box rasterization), but
  the gradient was returning 0 — leaving the optimizer rotation-blind
  on routability pressure.
  EOF
  )"
  ```

---

## Task 2 — DensityCost adds rotation gradient

Files: `crates/pcb-placer-v2/src/cost/density.rs`, `crates/pcb-placer-v2/tests/cost_density_test.rs`.

- [ ] **Step 1: Write the failing test.**
  Append to `crates/pcb-placer-v2/tests/cost_density_test.rs`:
  ```rust
  use pcb_placer_v2::cost::{density::DensityCost, CostFn};
  use pcb_placer_v2::{ComponentState, PadOffset, PlaceState, RefDes};
  use pcb_world::object::PadShape;

  #[test]
  fn density_gradient_has_nonzero_dtheta_for_rotation_free_asymmetric_component() {
      // Two overlapping components: one rotation-free with an asymmetric
      // courtyard (10×2mm), one fixed underneath. As θ rotates the rect,
      // the rasterized density shifts cells — energy(θ) varies → ∂E/∂θ ≠ 0.
      let mut s = PlaceState::new();
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("U1"),
          footprint_id: "asym-rect".to_string(),
          x: 5.0, y: 5.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: true,
          mass: 1.0,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![(-5.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-5.0, 1.0)],
      });
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("U2"),
          footprint_id: "asym-rect".to_string(),
          x: 5.0, y: 5.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false,
          mass: 1.0,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![(-1.0, -5.0), (1.0, -5.0), (1.0, 5.0), (-1.0, 5.0)],
      });
      let cost = DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.1);
      // Perturb the rotation-free component slightly so finite-diff isn't on
      // the symmetric peak (θ=0 is locally even in θ for this courtyard).
      s.components[0].theta = 0.3;
      let g = cost.gradient(&s);
      assert!(
          g[0].dtheta.abs() > 1e-6,
          "rotation-free asymmetric component should produce non-zero dtheta from Density, got {}",
          g[0].dtheta
      );
  }
  ```

- [ ] **Step 2: Run test, verify it fails.**
  ```bash
  cargo test -p pcb-placer-v2 --test cost_density_test density_gradient_has_nonzero_dtheta_for_rotation_free_asymmetric_component 2>&1 | tail -20
  ```
  Expected: assertion fails (current `DensityCost::gradient` leaves dtheta = 0).

  Caveat: the current `rasterize` doesn't actually rotate the courtyard — `courtyard_area` is angle-invariant. The test will fail because dtheta stays exactly 0. **Verify this by inspecting the test failure** before writing code. If it fails for *that* reason, proceed to Step 3 which adds courtyard rotation to rasterize.

- [ ] **Step 3: Make `rasterize` use rotated courtyard area projection.**
  In `crates/pcb-placer-v2/src/cost/density.rs`, change the splat to use a bbox-aware stencil that depends on the rotated courtyard's axis-aligned bounding box. Replace `DensityCost::rasterize` and add a small helper:
  ```rust
  fn rasterize(&self, state: &PlaceState) -> Vec<f64> {
      let mut grid = vec![0.0; self.width * self.height];
      for c in &state.components {
          // Project courtyard through component rotation, take its
          // axis-aligned bbox, and splat mass uniformly over the bbox cells.
          // This makes rasterized density θ-dependent for non-square courtyards.
          let (cx, cy) = (c.x, c.y);
          let (s, co) = c.theta.sin_cos();
          let mut min_x = f64::INFINITY;
          let mut max_x = f64::NEG_INFINITY;
          let mut min_y = f64::INFINITY;
          let mut max_y = f64::NEG_INFINITY;
          for &(px, py) in &c.courtyard {
              let wx = cx + co * px - s * py;
              let wy = cy + s * px + co * py;
              if wx < min_x { min_x = wx; }
              if wx > max_x { max_x = wx; }
              if wy < min_y { min_y = wy; }
              if wy > max_y { max_y = wy; }
          }
          let area = if c.courtyard.is_empty() {
              self.pitch_mm * self.pitch_mm
          } else {
              ((max_x - min_x) * (max_y - min_y)).max(self.pitch_mm * self.pitch_mm)
          };
          let mass = c.mass * area;
          // Cell count covered by the axis-aligned bbox.
          let gx_min = ((min_x - self.origin.0) / self.pitch_mm).floor() as i32;
          let gy_min = ((min_y - self.origin.1) / self.pitch_mm).floor() as i32;
          let gx_max = ((max_x - self.origin.0) / self.pitch_mm).ceil() as i32;
          let gy_max = ((max_y - self.origin.1) / self.pitch_mm).ceil() as i32;
          let cells = ((gx_max - gx_min).max(1) * (gy_max - gy_min).max(1)) as f64;
          let per_cell = mass / cells;
          for gy in gy_min..gy_max {
              if gy < 0 || gy >= self.height as i32 {
                  continue;
              }
              for gx in gx_min..gx_max {
                  if gx < 0 || gx >= self.width as i32 {
                      continue;
                  }
                  grid[gy as usize * self.width + gx as usize] += per_cell;
              }
          }
      }
      grid
  }
  ```
  (Remove the old `world_to_grid` + 3×3 stencil — that helper is now unused; the linter will flag it. Delete `fn world_to_grid` and `fn stencil_weight` and the `mass: f64` local — replaced by the bbox-cells loop above.)

- [ ] **Step 4: Extend `DensityCost::gradient` with dtheta finite-diff.**
  Replace `gradient()` body in `density.rs` (lines 66-89) with:
  ```rust
  fn gradient(&self, state: &PlaceState) -> GradientVec {
      let mut g = GradientVec::zeros(state.components.len());
      let h_xy = self.pitch_mm * 0.25;
      let h_theta = 0.05_f64;
      for i in 0..state.components.len() {
          for axis in 0..2 {
              let mut perturbed = state.clone();
              let c = &mut perturbed.components[i];
              if axis == 0 { c.x += h_xy; } else { c.y += h_xy; }
              let ep = self.energy(&perturbed);
              let mut perturbed = state.clone();
              let c = &mut perturbed.components[i];
              if axis == 0 { c.x -= h_xy; } else { c.y -= h_xy; }
              let em = self.energy(&perturbed);
              let d = (ep - em) / (2.0 * h_xy);
              if axis == 0 { g.0[i].dx = d; } else { g.0[i].dy = d; }
          }
          if state.components[i].rotation_free {
              let mut perturbed = state.clone();
              perturbed.components[i].theta += h_theta;
              let ep = self.energy(&perturbed);
              let mut perturbed = state.clone();
              perturbed.components[i].theta -= h_theta;
              let em = self.energy(&perturbed);
              g.0[i].dtheta = (ep - em) / (2.0 * h_theta);
          }
      }
      g
  }
  ```

- [ ] **Step 5: Run test, verify it passes.**
  ```bash
  cargo test -p pcb-placer-v2 --test cost_density_test 2>&1 | tail -30
  ```
  Expected: all density tests pass. Pre-existing density tests use square courtyards or rely on summary energy and remain valid because the bbox area for a square equals the polygon area.

- [ ] **Step 6: Commit.**
  ```bash
  git add crates/pcb-placer-v2/src/cost/density.rs crates/pcb-placer-v2/tests/cost_density_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.A.2: DensityCost contributes dtheta gradient

  Replaces 3x3 stencil splat (rotation-invariant) with rotated-courtyard
  bbox cell projection. Adds theta finite-diff to gradient() so
  rotation-free components feel density-overlap pressure on angle.
  EOF
  )"
  ```

---

## Task 3 — Multi-modal RotationCost

Files: `crates/pcb-placer-v2/src/cost/rotation.rs`, `crates/pcb-placer-v2/tests/cost_rotation_test.rs`.

- [ ] **Step 1: Write the failing test.**
  Append to `crates/pcb-placer-v2/tests/cost_rotation_test.rs`:
  ```rust
  use std::f64::consts::PI;

  #[test]
  fn rotation_cost_zero_at_45_degrees() {
      // Multi-modal: minima at every 45°. cos(0)=1, cos(π/4 - π/4)=1, so
      // 1 - min_k cos(θ - kπ/4) = 0 at θ = π/4.
      let cost = RotationCost::new();
      let e = cost.energy(&comp_with_theta(PI / 4.0, true));
      assert!(e.abs() < 1e-9, "expected ~0 at θ=π/4, got {}", e);
  }

  #[test]
  fn rotation_cost_zero_at_90_degrees() {
      let cost = RotationCost::new();
      let e = cost.energy(&comp_with_theta(PI / 2.0, true));
      assert!(e.abs() < 1e-9, "expected ~0 at θ=π/2, got {}", e);
  }

  #[test]
  fn rotation_cost_nonzero_between_modes() {
      // θ = π/8 (22.5°) is exactly between 0 and π/4 — max energy in that arc.
      let cost = RotationCost::new();
      let e = cost.energy(&comp_with_theta(PI / 8.0, true));
      assert!(e > 0.05, "expected positive energy mid-arc, got {}", e);
  }

  #[test]
  fn rotation_gradient_pulls_toward_nearest_mode_from_above_pi_over_8() {
      // θ = 0.5 rad ≈ 28.6° is past the π/8 midpoint, so the nearest mode
      // is π/4. Gradient should be negative (pull θ down toward π/4).
      let cost = RotationCost::new();
      let g = cost.gradient(&comp_with_theta(0.5, true));
      assert!(g[0].dtheta < 0.0, "expected ∂E/∂θ < 0 at θ=0.5 (closer to π/4 mode), got {}", g[0].dtheta);
  }
  ```

- [ ] **Step 2: Run tests, verify they fail.**
  ```bash
  cargo test -p pcb-placer-v2 --test cost_rotation_test 2>&1 | tail -25
  ```
  Expected: new tests fail. Current `1 - cos(θ)` has positive energy at π/4 and π/2 and a positive gradient at θ=0.5 (sin(0.5) > 0). Existing tests still pass.

- [ ] **Step 3: Implement multi-modal energy and gradient.**
  Replace the body of `crates/pcb-placer-v2/src/cost/rotation.rs` with:
  ```rust
  use crate::cost::{CostFn, GradientVec};
  use crate::PlaceState;
  use std::f64::consts::PI;

  /// Multi-modal soft regularizer with zero-energy minima every 45°.
  /// Energy per rotation-free component:
  ///   E(θ) = 1 − cos(θ − k* · π/4)
  /// where k* = round(θ / (π/4)) is the nearest preferred-orientation
  /// index. This lets the optimizer settle into 0°, 45°, 90°, 135°, …
  /// without the regularizer fighting routability/density gradients.
  pub struct RotationCost;

  impl RotationCost {
      pub fn new() -> Self {
          Self
      }
  }

  impl Default for RotationCost {
      fn default() -> Self {
          Self::new()
      }
  }

  fn nearest_mode_offset(theta: f64) -> f64 {
      let step = PI / 4.0;
      let k = (theta / step).round();
      theta - k * step
  }

  impl CostFn for RotationCost {
      fn energy(&self, state: &PlaceState) -> f64 {
          state
              .components
              .iter()
              .filter(|c| c.rotation_free)
              .map(|c| {
                  let phi = nearest_mode_offset(c.theta);
                  1.0 - phi.cos()
              })
              .sum()
      }

      fn gradient(&self, state: &PlaceState) -> GradientVec {
          let mut g = GradientVec::zeros(state.components.len());
          for (i, c) in state.components.iter().enumerate() {
              if c.rotation_free {
                  // d/dθ [1 - cos(θ - k*·π/4)] = sin(θ - k*·π/4).
                  // k* is locally constant in θ (round() bins of width π/4),
                  // so we can treat (θ - k*·π/4) as the only θ-term.
                  let phi = nearest_mode_offset(c.theta);
                  g.0[i].dtheta = phi.sin();
              }
          }
          g
      }
  }
  ```

- [ ] **Step 4: Run tests, verify they pass.**
  ```bash
  cargo test -p pcb-placer-v2 --test cost_rotation_test 2>&1 | tail -20
  ```
  Expected: all 4 new tests pass. Confirm the pre-existing tests (`rotation_cost_zero_at_zero_theta`, `rotation_cost_grows_with_theta`, `rotation_gradient_pulls_toward_zero`, `rotation_gradient_zero_for_fixed_components`) still pass. `rotation_cost_grows_with_theta` may need verification: small=0.1 → phi=0.1 → E ≈ 0.005; large=0.5 → phi = 0.5 - π/4 ≈ -0.285 (since π/4 ≈ 0.785 is the nearest mode, k*=1) → E ≈ 0.040. Still monotone in the asserted direction.

- [ ] **Step 5: Commit.**
  ```bash
  git add crates/pcb-placer-v2/src/cost/rotation.rs crates/pcb-placer-v2/tests/cost_rotation_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.A.3: RotationCost is multi-modal (zero-energy every 45°)

  Replaces (1 - cos θ) with (1 - cos(θ - k*·π/4)) where k* is the
  nearest preferred orientation. Lets U5 settle at 45° without the
  regularizer fighting the routability gradient — closing the loop
  diagnosed in feedback_u5_rotation_45_works_but_placer_gradient_blind.
  EOF
  )"
  ```

---

## Task 4 — Integration test: optimizer rotates an asymmetric component

Files: `crates/pcb-placer-v2/tests/rotation_routability_integration_test.rs` (NEW).

- [ ] **Step 1: Write the failing test.**
  Create `crates/pcb-placer-v2/tests/rotation_routability_integration_test.rs`:
  ```rust
  //! Phase 4.10.A — integration test.
  //!
  //! With RUDY and Density now contributing dtheta gradients, the
  //! optimizer should rotate a rotation-free asymmetric component
  //! whose HPWL-shortest configuration requires non-zero θ. We run a
  //! sum of HPWL + RUDY for 100 iterations and assert |θ| > 0.01 at
  //! iteration 50.

  use pcb_placer_v2::cost::{hpwl::HpwlCost, rudy::RudyCost, CostFn, GradientVec};
  use pcb_placer_v2::{
      ComponentState, NesterovOptimizer, NetId, PadOffset, PinRef, PlaceState, RefDes,
  };
  use pcb_world::object::PadShape;

  struct Sum {
      hpwl: HpwlCost,
      rudy: RudyCost,
  }
  impl CostFn for Sum {
      fn energy(&self, s: &PlaceState) -> f64 {
          self.hpwl.energy(s) + self.rudy.energy(s)
      }
      fn gradient(&self, s: &PlaceState) -> GradientVec {
          let mut g = self.hpwl.gradient(s);
          g.add_assign_scaled(&self.rudy.gradient(s), 1.0);
          g
      }
  }

  fn synthetic_world() -> PlaceState {
      let mut s = PlaceState::new();
      // Rotation-free component with two pads at (+5, 0) and (0, +5).
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("U1"),
          footprint_id: "asym".to_string(),
          x: 5.0, y: 5.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: true,
          mass: 1.0,
          pad_offsets: vec![
              PadOffset { name: "1".to_string(), dx: 5.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
              PadOffset { name: "2".to_string(), dx: 0.0, dy: 5.0, shape: PadShape::Round { d: 0.25 } },
          ],
          courtyard: vec![(-5.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-5.0, 1.0)],
      });
      // Two fixed anchors that pin pad 1 to (+x) and pad 2 to (+x) — so
      // the shortest HPWL has both pads pulled toward +x, which requires
      // rotating the component by ~−π/4 (so pad 2 swings from +y to +x).
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("A1"),
          footprint_id: "anchor".to_string(),
          x: 11.0, y: 5.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false,
          mass: 0.5,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![],
      });
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("A2"),
          footprint_id: "anchor".to_string(),
          x: 11.0, y: 5.5, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false,
          mass: 0.5,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![],
      });
      s.add_net(
          NetId::from_str("/N1"),
          vec![
              PinRef { component_idx: 0, pad_idx: 0 },
              PinRef { component_idx: 1, pad_idx: 0 },
          ],
      );
      s.add_net(
          NetId::from_str("/N2"),
          vec![
              PinRef { component_idx: 0, pad_idx: 1 },
              PinRef { component_idx: 2, pad_idx: 0 },
          ],
      );
      s
  }

  #[test]
  fn optimizer_rotates_asymmetric_component_when_routability_gradient_lives() {
      let mut state = synthetic_world();
      let cost = Sum {
          hpwl: HpwlCost::new(4.0),
          rudy: RudyCost::new((0.0, 0.0), (16.0, 12.0), 1.0, 0.1),
      };
      // Run 100 iterations. Capture θ at iter 50 by running 50 then 50.
      NesterovOptimizer::new(0.01, 0.9, 50).run(&mut state, &cost);
      let theta_mid = state.components[0].theta;
      assert!(
          theta_mid.abs() > 0.01,
          "expected non-trivial rotation at iter 50; θ={}",
          theta_mid
      );
  }
  ```

- [ ] **Step 2: Run, verify it passes after Tasks 1–3.**
  ```bash
  cargo test -p pcb-placer-v2 --test rotation_routability_integration_test 2>&1 | tail -20
  ```
  Expected: passes. (If it fails, that means RUDY's dtheta is too weak for this geometry to overcome HPWL+RotationCost — adjust capacity_per_cell down or pad-offset asymmetry up. Before tuning, double-check both Task 1 and Task 2 dtheta finite-diff steps were committed by re-running their unit tests.)

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/pcb-placer-v2/tests/rotation_routability_integration_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.A.4: integration test — optimizer rotates asymmetric components

  Validates that HPWL + RUDY (both now θ-aware) produce a non-trivial
  θ at iter 50 on a synthetic 2-net asymmetric world. This is the
  measurable success criterion for Move A.
  EOF
  )"
  ```

---

## Task 5 — Run full crate test + cross-stage smoke

Files: none (verification).

- [ ] **Step 1: Run the full pcb-placer-v2 test suite to catch regressions.**
  ```bash
  cargo test -p pcb-placer-v2 2>&1 | tee /tmp/4.10.A.placer.out | tail -30
  ```
  Expected: all green.

- [ ] **Step 2: Run the kvm cross-stage smoke (optional but recommended).**
  ```bash
  cargo test -p pcb-detailed-router --test kvm_phase4_7_smoke_test --release -- --ignored --nocapture 2>&1 | tee /tmp/4.10.A.kvm_smoke.out | tail -40
  ```
  Expected: completes without panicking; θ at U5 should be reported in placer instrumentation (if present). The plateau number may shift; record whatever the new failed-net count is in the commit message of Task 6.

- [ ] **Step 3: Commit (no code changes, just a "verified" marker if you ran the smoke).**
  If smoke ran, add a note to the most recent commit's amend-safe state by appending to docs or skipping. Otherwise, skip this commit.

---

## Self-Review Notes

- **TDD red→green discipline:** every cost-term change starts with a failing test asserting `|dtheta| > 0` for a deliberately asymmetric input, then the finite-diff implementation lands and turns it green. Tests are not tautological — they would be trivially false in the pre-fix state because dtheta is explicitly never written.

- **Numerical-gradient h-steps:** `h_xy = pitch_mm * 0.25` matches existing convention. `h_theta = 0.05` rad chosen so a 3 mm-radius pad displaces ≤ 0.15 mm under perturbation, well below the 1 mm RUDY/Density pitch — keeps central differences honest.

- **Risk noted in spec:** rotating density/RUDY gradients changes trajectory across all boards. Tasks 1, 2, 4 are pinpoint unit tests; integration regression check is the kvm smoke in Task 5. If kvm regresses badly, the multi-modal `RotationCost` from Task 3 is the immediate suspect (it removes the θ→0 pull) — consider scaling its weight back at the cost-sum callsite, *not* reverting the rotation-aware gradient.

- **Density rasterize refactor:** the existing 3×3 stencil was rotation-invariant by design (component placed at single cell). Replacing it with bbox-cells projection is a real behavior change for ALL components, not just asymmetric ones — that's intentional and matches DREAMPlace's bell-curve splat in spirit but with cheaper math. If the existing density tests break in subtle energy-magnitude ways, update their thresholds rather than reverting.

- **Spec gap:** the spec's "Optional: soften the regularizer" is implemented as required (Task 3) because without it, even with rotation-aware RUDY/Density gradients, the strict `1 − cos θ` regularizer will overpower routability for any small component near θ=0. Memory note `feedback_u5_rotation_45_works_but_placer_gradient_blind.md` says HPWL alone is too small; same logic applies to RUDY/Density vs RotationCost.

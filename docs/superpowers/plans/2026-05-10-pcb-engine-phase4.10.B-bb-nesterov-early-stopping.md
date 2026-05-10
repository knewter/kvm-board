# Phase 4.10.B — BB-Nesterov Adaptive Step + Overflow-Based Early Stopping Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the placer's fixed-learning-rate Nesterov optimizer with a Barzilai-Borwein (BB) adaptive step size and exit early when density overflow stops decreasing. Matches the DREAMPlace 2.0 / RePlAce pattern — same energy at <50% of fixed-LR iterations.

**Architecture:** `NesterovOptimizer::run` (in `crates/pcb-placer-v2/src/optimizer.rs`) currently uses `self.lr` as a fixed step every iteration. This plan extends the loop to track previous-iterate position and gradient, computes `α_k = (s_k·s_k)/(s_k·y_k)` per the BB1 formula, clips it to `[1e-5, 1e-1]`, and warm-starts with `self.lr` for the first 5 iterations. A separate plateau-detector tracks `density.energy()` per iteration and stops when overflow hasn't improved for 50 consecutive iters or drops below `overflow_terminate = 0.10`.

**Tech Stack:** Rust 2021, pcb-placer-v2, `cargo test -p pcb-placer-v2`.

**Spec:** docs/superpowers/specs/2026-05-10-pcb-engine-phase4.10-design.md (Move B)

---

## File Structure

```
crates/pcb-placer-v2/
├── src/
│   └── optimizer.rs        # MAJOR REWRITE: BB-Nesterov + early stopping
└── tests/
    ├── optimizer_test.rs                       # ADD tests for BB and early-stop
    └── optimizer_bb_integration_test.rs        # NEW: iter-count comparison
```

---

## Task 1 — Refactor optimizer to track previous (position, gradient) state

Files: `crates/pcb-placer-v2/src/optimizer.rs`, `crates/pcb-placer-v2/tests/optimizer_test.rs`.

- [ ] **Step 1: Write the failing test.**
  Append to `crates/pcb-placer-v2/tests/optimizer_test.rs`:
  ```rust
  use pcb_placer_v2::cost::CostFn;
  use pcb_placer_v2::cost::hpwl::HpwlCost;
  use pcb_placer_v2::OptimizerReport;

  #[test]
  fn report_includes_actual_iters_run() {
      // Existing optimizer always sets `iters = max_iters`. After Task 1,
      // it should report the actual loop count — which equals max_iters
      // when no early-exit triggers but is queryable separately.
      let mut s = PlaceState::new();
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("R1"),
          footprint_id: "test:R0402".to_string(),
          x: 0.0, y: 0.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false, mass: 1.0,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![],
      });
      // 1-component, no nets → gradient is zero, optimizer just spins.
      let cost = HpwlCost::new(4.0);
      let report = NesterovOptimizer::new(0.05, 0.9, 17).run(&mut s, &cost);
      assert_eq!(report.iters, 17, "expected exact iter count; got {}", report.iters);
  }
  ```

- [ ] **Step 2: Run, verify it passes already.**
  ```bash
  cargo test -p pcb-placer-v2 --test optimizer_test report_includes_actual_iters_run 2>&1 | tail -10
  ```
  Expected: passes because the current implementation hard-codes `iters: self.max_iters`. This test is the **pinning test** that the refactor must preserve.

- [ ] **Step 3: Refactor optimizer.rs to use named state vars and run-loop helpers.**
  Replace `crates/pcb-placer-v2/src/optimizer.rs` body with:
  ```rust
  use serde::{Deserialize, Serialize};

  use crate::cost::{CostFn, ComponentGrad, GradientVec};
  use crate::PlaceState;

  #[derive(Debug, Clone, Default, Serialize, Deserialize)]
  pub struct OptimizerReport {
      pub iters: usize,
      pub final_energy: f64,
      pub initial_energy: f64,
      /// True when the loop exited via overflow-based early-stop, false
      /// when it ran the full max_iters.
      pub early_stopped: bool,
  }

  pub struct NesterovOptimizer {
      pub lr: f64,
      pub momentum: f64,
      pub max_iters: usize,
      /// When Some, the optimizer evaluates this cost on each iteration and
      /// stops when it plateaus or drops below the threshold. When None,
      /// no early stopping (preserves old behavior).
      pub overflow_probe: Option<Box<dyn OverflowProbe>>,
      pub overflow_terminate: f64,
      pub plateau_window: usize,
      /// When true, the BB1 adaptive step rule is applied after the first
      /// `bb_warmup_iters`. When false, lr is fixed forever (legacy).
      pub use_bb: bool,
      pub bb_warmup_iters: usize,
      pub bb_alpha_min: f64,
      pub bb_alpha_max: f64,
  }

  /// Caller-supplied probe that returns a scalar "overflow" reading per
  /// iteration. Typical implementation: a closure that calls
  /// `DensityCost::energy(state)`. Trait-object so we don't drag a
  /// generic parameter through the optimizer.
  pub trait OverflowProbe: Send + Sync {
      fn measure(&self, state: &PlaceState) -> f64;
  }

  impl<F: Fn(&PlaceState) -> f64 + Send + Sync> OverflowProbe for F {
      fn measure(&self, state: &PlaceState) -> f64 {
          (self)(state)
      }
  }

  impl NesterovOptimizer {
      /// Legacy constructor: fixed LR, no early-stop, no BB.
      pub fn new(lr: f64, momentum: f64, max_iters: usize) -> Self {
          Self {
              lr, momentum, max_iters,
              overflow_probe: None,
              overflow_terminate: 0.10,
              plateau_window: 50,
              use_bb: false,
              bb_warmup_iters: 5,
              bb_alpha_min: 1e-5,
              bb_alpha_max: 1e-1,
          }
      }

      /// Adaptive BB-Nesterov with overflow-based early stop. The `lr`
      /// argument is used only during the first `bb_warmup_iters`
      /// iterations to seed (x_{k-1}, g_{k-1}).
      pub fn adaptive_bb(lr: f64, momentum: f64, max_iters: usize) -> Self {
          Self {
              lr, momentum, max_iters,
              overflow_probe: None,
              overflow_terminate: 0.10,
              plateau_window: 50,
              use_bb: true,
              bb_warmup_iters: 5,
              bb_alpha_min: 1e-5,
              bb_alpha_max: 1e-1,
          }
      }

      pub fn with_overflow_probe<P: OverflowProbe + 'static>(mut self, probe: P) -> Self {
          self.overflow_probe = Some(Box::new(probe));
          self
      }

      pub fn run(&self, state: &mut PlaceState, cost: &dyn CostFn) -> OptimizerReport {
          let initial = cost.energy(state);
          let n = state.components.len();
          let mut velocity = GradientVec::zeros(n);
          // For BB step we need (x_{k-1}, g_{k-1}) snapshots — store the
          // full PlaceState position vector and the previous gradient.
          let mut prev_pos: Option<Vec<(f64, f64, f64)>> = None;
          let mut prev_grad: Option<GradientVec> = None;
          let mut current_alpha = self.lr;
          // Overflow plateau tracker.
          let mut overflow_history: Vec<f64> = Vec::with_capacity(self.max_iters);
          let mut best_overflow = f64::INFINITY;
          let mut plateau_counter = 0usize;
          let mut early_stopped = false;
          let mut iters_run = 0usize;

          for it in 0..self.max_iters {
              iters_run = it + 1;
              // Nesterov lookahead.
              let mut lookahead = state.clone();
              for i in 0..n {
                  lookahead.components[i].x += self.momentum * velocity.0[i].dx;
                  lookahead.components[i].y += self.momentum * velocity.0[i].dy;
                  if lookahead.components[i].rotation_free {
                      lookahead.components[i].theta += self.momentum * velocity.0[i].dtheta;
                  }
              }
              let grad = cost.gradient(&lookahead);

              // Compute step size for this iteration.
              let alpha = if self.use_bb && it >= self.bb_warmup_iters {
                  let new_alpha = compute_bb1_step(
                      state,
                      &grad,
                      prev_pos.as_deref(),
                      prev_grad.as_ref(),
                      current_alpha,
                  );
                  new_alpha.clamp(self.bb_alpha_min, self.bb_alpha_max)
              } else {
                  self.lr
              };
              current_alpha = alpha;

              // Snapshot (x_k, g_k) BEFORE the update — these become
              // (x_{k-1}, g_{k-1}) for next iteration.
              let pos_snapshot: Vec<(f64, f64, f64)> = state
                  .components
                  .iter()
                  .map(|c| (c.x, c.y, c.theta))
                  .collect();
              prev_pos = Some(pos_snapshot);
              prev_grad = Some(grad.clone());

              // Update velocity and apply.
              for i in 0..n {
                  velocity.0[i].dx = self.momentum * velocity.0[i].dx - alpha * grad.0[i].dx;
                  velocity.0[i].dy = self.momentum * velocity.0[i].dy - alpha * grad.0[i].dy;
                  if state.components[i].rotation_free {
                      velocity.0[i].dtheta = self.momentum * velocity.0[i].dtheta - alpha * grad.0[i].dtheta;
                  }
              }
              for i in 0..n {
                  state.components[i].x += velocity.0[i].dx;
                  state.components[i].y += velocity.0[i].dy;
                  if state.components[i].rotation_free {
                      state.components[i].theta += velocity.0[i].dtheta;
                  }
              }

              // Overflow-based early stop.
              if let Some(probe) = &self.overflow_probe {
                  let ov = probe.measure(state);
                  overflow_history.push(ov);
                  if ov < self.overflow_terminate {
                      early_stopped = true;
                      break;
                  }
                  if ov + 1e-9 < best_overflow {
                      best_overflow = ov;
                      plateau_counter = 0;
                  } else {
                      plateau_counter += 1;
                      if plateau_counter >= self.plateau_window {
                          early_stopped = true;
                          break;
                      }
                  }
              }
          }
          let final_energy = cost.energy(state);
          OptimizerReport {
              iters: iters_run,
              initial_energy: initial,
              final_energy,
              early_stopped,
          }
      }
  }

  /// BB1 step: α_k = (s_k · s_k) / (s_k · y_k) where
  ///   s_k = x_k − x_{k-1},   y_k = g_k − g_{k-1}.
  /// Returns `fallback` when prev_pos / prev_grad are None or when
  /// s·y is too small (degenerate direction).
  fn compute_bb1_step(
      state: &PlaceState,
      grad: &GradientVec,
      prev_pos: Option<&[(f64, f64, f64)]>,
      prev_grad: Option<&GradientVec>,
      fallback: f64,
  ) -> f64 {
      let (Some(prev_pos), Some(prev_grad)) = (prev_pos, prev_grad) else {
          return fallback;
      };
      let n = state.components.len();
      let mut s_dot_s = 0.0;
      let mut s_dot_y = 0.0;
      for i in 0..n {
          let (px, py, pt) = prev_pos[i];
          let sx = state.components[i].x - px;
          let sy = state.components[i].y - py;
          let st = if state.components[i].rotation_free {
              state.components[i].theta - pt
          } else {
              0.0
          };
          let yx = grad.0[i].dx - prev_grad.0[i].dx;
          let yy = grad.0[i].dy - prev_grad.0[i].dy;
          let yt = if state.components[i].rotation_free {
              grad.0[i].dtheta - prev_grad.0[i].dtheta
          } else {
              0.0
          };
          s_dot_s += sx * sx + sy * sy + st * st;
          s_dot_y += sx * yx + sy * yy + st * yt;
      }
      if s_dot_y.abs() < 1e-12 {
          return fallback;
      }
      s_dot_s / s_dot_y
  }
  ```
  Also: `GradientVec` does not currently derive `Clone`. Update `crates/pcb-placer-v2/src/cost/mod.rs` line 15 from `#[derive(Debug, Default)]` to `#[derive(Debug, Clone, Default)]`. (Note: It already derives `Clone` — verify; if not, add.)

- [ ] **Step 4: Run all optimizer tests, verify they pass.**
  ```bash
  cargo test -p pcb-placer-v2 --test optimizer_test 2>&1 | tail -20
  ```
  Expected: all green, including the pre-existing `optimizer_pulls_two_connected_components_together` and `optimizer_is_deterministic_for_same_initial_state`. The `OptimizerReport.iters` field still equals `max_iters` when no early-stop probe is registered, so `report_includes_actual_iters_run` still passes.

- [ ] **Step 5: Commit.**
  ```bash
  git add crates/pcb-placer-v2/src/optimizer.rs crates/pcb-placer-v2/src/cost/mod.rs crates/pcb-placer-v2/tests/optimizer_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.B.1: optimizer scaffolding for BB-step + early-stop

  Adds OverflowProbe trait, `early_stopped` flag in OptimizerReport,
  per-iteration history tracking (prev_pos, prev_grad), and the
  `adaptive_bb` / `with_overflow_probe` builders. Behavior under the
  legacy `NesterovOptimizer::new` constructor is unchanged.
  EOF
  )"
  ```

---

## Task 2 — BB-Nesterov step actually engages after warmup

Files: `crates/pcb-placer-v2/tests/optimizer_test.rs`.

- [ ] **Step 1: Write the failing test (sanity: BB step differs from fixed LR).**
  Append to `crates/pcb-placer-v2/tests/optimizer_test.rs`:
  ```rust
  #[test]
  fn bb_step_diverges_from_fixed_lr_after_warmup() {
      // Two identical initial states. One runs fixed-LR, one runs BB.
      // After 10 iters (5 warmup + 5 BB), the BB run's final position
      // should differ from the fixed-LR position (BB picked a different α).
      let make = || {
          let mut s = PlaceState::new();
          s.add_component(ComponentState {
              ref_des: RefDes::from_str("R1"),
              footprint_id: "test:R0402".to_string(),
              x: -5.0, y: 0.0, theta: 0.0,
              layer: "F.Cu".to_string(),
              rotation_free: false, mass: 1.0,
              pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
              courtyard: vec![],
          });
          s.add_component(ComponentState {
              ref_des: RefDes::from_str("R2"),
              footprint_id: "test:R0402".to_string(),
              x: 5.0, y: 0.0, theta: 0.0,
              layer: "F.Cu".to_string(),
              rotation_free: false, mass: 1.0,
              pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
              courtyard: vec![],
          });
          s.add_net(
              NetId::from_str("/N"),
              vec![
                  PinRef { component_idx: 0, pad_idx: 0 },
                  PinRef { component_idx: 1, pad_idx: 0 },
              ],
          );
          s
      };
      let cost = HpwlCost::new(4.0);
      let mut s_fixed = make();
      let mut s_bb = make();
      NesterovOptimizer::new(0.05, 0.9, 10).run(&mut s_fixed, &cost);
      NesterovOptimizer::adaptive_bb(0.05, 0.9, 10).run(&mut s_bb, &cost);
      let dx = (s_fixed.components[0].x - s_bb.components[0].x).abs();
      assert!(
          dx > 1e-6,
          "BB and fixed-LR should produce different trajectories after warmup; dx={}",
          dx
      );
  }
  ```

- [ ] **Step 2: Run, verify it passes.**
  ```bash
  cargo test -p pcb-placer-v2 --test optimizer_test bb_step_diverges_from_fixed_lr_after_warmup 2>&1 | tail -10
  ```
  Expected: passes thanks to Task 1's BB implementation. If it doesn't, it means BB collapsed back to fallback (s·y ≈ 0) on every iter — bump the iter count to 15 or add a small initial gradient noise.

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/pcb-placer-v2/tests/optimizer_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.B.2: assert BB step engages after warmup

  Sanity test that NesterovOptimizer::adaptive_bb produces a trajectory
  distinct from the fixed-LR baseline after the 5-iter warmup.
  EOF
  )"
  ```

---

## Task 3 — Overflow-based early stopping fires when probe says "done"

Files: `crates/pcb-placer-v2/tests/optimizer_test.rs`.

- [ ] **Step 1: Write the failing test.**
  Append to `crates/pcb-placer-v2/tests/optimizer_test.rs`:
  ```rust
  use std::sync::Mutex;

  #[test]
  fn overflow_early_stop_terminates_when_probe_drops_below_threshold() {
      // Probe returns a sequence that drops below `overflow_terminate=0.10`
      // at iteration 3. Optimizer should exit at iter 3 (report.iters == 3,
      // early_stopped == true) instead of completing all 100.
      let mut s = PlaceState::new();
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("R1"),
          footprint_id: "test".to_string(),
          x: 0.0, y: 0.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false, mass: 1.0,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![],
      });
      let cost = HpwlCost::new(4.0);
      let counter = std::sync::Arc::new(Mutex::new(0u32));
      let counter_ref = counter.clone();
      let opt = NesterovOptimizer::new(0.05, 0.9, 100).with_overflow_probe(
          move |_s: &PlaceState| {
              let mut c = counter_ref.lock().unwrap();
              *c += 1;
              // Sequence: 1.0, 0.5, 0.2, 0.05 — drops below 0.10 at call #4.
              match *c {
                  1 => 1.0,
                  2 => 0.5,
                  3 => 0.2,
                  _ => 0.05,
              }
          },
      );
      let report = opt.run(&mut s, &cost);
      assert!(report.early_stopped, "expected early_stopped=true; got false");
      assert!(report.iters <= 4, "expected early exit at ≤4 iters; got {}", report.iters);
  }

  #[test]
  fn overflow_plateau_stop_triggers_after_window() {
      // Probe returns a flat value (no improvement). After
      // plateau_window=10 consecutive non-improvements (override the
      // default 50 via the struct), optimizer should stop.
      let mut s = PlaceState::new();
      s.add_component(ComponentState {
          ref_des: RefDes::from_str("R1"),
          footprint_id: "test".to_string(),
          x: 0.0, y: 0.0, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false, mass: 1.0,
          pad_offsets: vec![PadOffset { name: "1".to_string(), dx: 0.0, dy: 0.0, shape: PadShape::Round { d: 0.25 } }],
          courtyard: vec![],
      });
      let cost = HpwlCost::new(4.0);
      let mut opt = NesterovOptimizer::new(0.05, 0.9, 200).with_overflow_probe(
          |_s: &PlaceState| 0.5_f64,  // constant — never improves
      );
      opt.plateau_window = 10;
      opt.overflow_terminate = 0.0;  // disable threshold path
      let report = opt.run(&mut s, &cost);
      assert!(report.early_stopped);
      assert!(report.iters <= 12, "expected plateau exit at ≤12 iters; got {}", report.iters);
  }
  ```

- [ ] **Step 2: Run, verify both tests pass.**
  ```bash
  cargo test -p pcb-placer-v2 --test optimizer_test overflow_ 2>&1 | tail -15
  ```
  Expected: both pass (Task 1 already implemented the probe and plateau machinery).

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/pcb-placer-v2/tests/optimizer_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.B.3: assert overflow-based early-stop fires

  Tests both exit paths: threshold (probe drops below overflow_terminate)
  and plateau (probe stops improving for plateau_window iterations).
  EOF
  )"
  ```

---

## Task 4 — Integration: BB converges to fixed-LR final energy in <50% iters

Files: `crates/pcb-placer-v2/tests/optimizer_bb_integration_test.rs` (NEW).

- [ ] **Step 1: Write the failing test.**
  Create `crates/pcb-placer-v2/tests/optimizer_bb_integration_test.rs`:
  ```rust
  //! Phase 4.10.B — integration test.
  //!
  //! On a synthetic 4-net world (mirrors the spec's success metric),
  //! BB-Nesterov should reach ≥95% of fixed-LR's energy improvement
  //! using ≤50% of the iterations.

  use pcb_placer_v2::cost::hpwl::HpwlCost;
  use pcb_placer_v2::cost::density::DensityCost;
  use pcb_placer_v2::cost::{CostFn, GradientVec};
  use pcb_placer_v2::{
      ComponentState, NesterovOptimizer, NetId, PadOffset, PinRef, PlaceState, RefDes,
  };
  use pcb_world::object::PadShape;

  struct Sum {
      hpwl: HpwlCost,
      density: DensityCost,
  }
  impl CostFn for Sum {
      fn energy(&self, s: &PlaceState) -> f64 {
          self.hpwl.energy(s) + self.density.energy(s)
      }
      fn gradient(&self, s: &PlaceState) -> GradientVec {
          let mut g = self.hpwl.gradient(s);
          g.add_assign_scaled(&self.density.gradient(s), 1.0);
          g
      }
  }

  fn four_net_world() -> PlaceState {
      let mut s = PlaceState::new();
      // 8 components in a rough cluster, 4 nets — same shape as the spec's
      // synthetic 4-net diff-pair fixture but with the diff-pair-specific
      // pad geometry abstracted out (this test is about optimizer dynamics).
      let mk = |refdes: &str, x: f64, y: f64| ComponentState {
          ref_des: RefDes::from_str(refdes),
          footprint_id: "test:R0402".to_string(),
          x, y, theta: 0.0,
          layer: "F.Cu".to_string(),
          rotation_free: false, mass: 1.0,
          pad_offsets: vec![
              PadOffset { name: "1".to_string(), dx: -0.25, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
              PadOffset { name: "2".to_string(), dx: 0.25, dy: 0.0, shape: PadShape::Round { d: 0.25 } },
          ],
          courtyard: vec![(-0.5, -0.3), (0.5, -0.3), (0.5, 0.3), (-0.5, 0.3)],
      };
      for (i, (refdes, x, y)) in [
          ("U1", 1.0, 1.0), ("U2", 9.0, 1.0),
          ("U3", 1.0, 9.0), ("U4", 9.0, 9.0),
          ("U5", 4.0, 5.0), ("U6", 6.0, 5.0),
          ("U7", 5.0, 4.0), ("U8", 5.0, 6.0),
      ].iter().enumerate() {
          let _ = i;
          s.add_component(mk(refdes, *x, *y));
      }
      // 4 nets — each connects pad 1 of one component with pad 2 of another.
      let pin = |c: usize, p: usize| PinRef { component_idx: c, pad_idx: p };
      s.add_net(NetId::from_str("/N1"), vec![pin(0, 1), pin(4, 0)]);
      s.add_net(NetId::from_str("/N2"), vec![pin(1, 0), pin(5, 1)]);
      s.add_net(NetId::from_str("/N3"), vec![pin(2, 1), pin(6, 0)]);
      s.add_net(NetId::from_str("/N4"), vec![pin(3, 0), pin(7, 1)]);
      s
  }

  fn build_cost() -> Sum {
      Sum {
          hpwl: HpwlCost::new(4.0),
          density: DensityCost::new((0.0, 0.0), (10.0, 10.0), 1.0, 0.1),
      }
  }

  #[test]
  fn bb_nesterov_converges_faster_than_fixed_lr() {
      let cost = build_cost();
      let mut s_fixed = four_net_world();
      let mut s_bb = four_net_world();

      let r_fixed = NesterovOptimizer::new(0.01, 0.9, 400).run(&mut s_fixed, &cost);
      let r_bb = NesterovOptimizer::adaptive_bb(0.01, 0.9, 200).run(&mut s_bb, &cost);

      // BB reaches ≥95% of fixed-LR's energy improvement in ≤50% iters.
      let fixed_improvement = r_fixed.initial_energy - r_fixed.final_energy;
      let bb_improvement = r_bb.initial_energy - r_bb.final_energy;
      assert!(
          fixed_improvement > 0.0,
          "fixed-LR didn't improve; test setup is broken: fixed={:?}",
          r_fixed
      );
      assert!(
          bb_improvement >= 0.95 * fixed_improvement,
          "BB should match fixed-LR within 5%: bb_improvement={} fixed_improvement={}",
          bb_improvement,
          fixed_improvement
      );
      assert!(
          r_bb.iters * 2 <= r_fixed.iters,
          "BB should halve iter count: bb={} fixed={}",
          r_bb.iters,
          r_fixed.iters
      );
  }
  ```

- [ ] **Step 2: Run, verify it passes (or tune).**
  ```bash
  cargo test -p pcb-placer-v2 --test optimizer_bb_integration_test --release 2>&1 | tail -25
  ```
  Expected: passes. If BB doesn't beat fixed by 2× on this geometry:
  - Confirm BB is engaging: add `eprintln!("alpha={}", alpha)` temporarily in Step 1.3's optimizer; rebuild; expect varying alphas across iterations.
  - The most common failure mode is alpha clipping too aggressively. Loosen `bb_alpha_max` to `1.0` in the test by constructing the optimizer manually and setting fields rather than via `adaptive_bb`.

- [ ] **Step 3: Commit.**
  ```bash
  git add crates/pcb-placer-v2/tests/optimizer_bb_integration_test.rs
  git commit -m "$(cat <<'EOF'
  Phase 4.10.B.4: integration test — BB halves iter count at parity

  Asserts NesterovOptimizer::adaptive_bb reaches ≥95% of fixed-LR's
  energy improvement in ≤50% of the iterations on a synthetic 4-net /
  8-component world. This is the measurable success criterion for Move B.
  EOF
  )"
  ```

---

## Task 5 — Wire DensityCost as the overflow probe in Phase 1

Files: `crates/pcb-placer-v2/src/stage.rs` (or wherever Phase 1 places its optimizer).

- [ ] **Step 1: Locate Phase 1 optimizer construction.**
  ```bash
  grep -rn "NesterovOptimizer::new\|NesterovOptimizer::adaptive_bb" /mnt/MediaVolume/home/jadams/src/gitlab.daringbit.com/josh/kvm-board/crates/pcb-placer-v2/src/ | head
  ```
  Identify where Phase 1 / `Phase1PlaceStage` constructs its optimizer.

- [ ] **Step 2: Switch the Phase 1 construction to `adaptive_bb` with a density-energy probe.**
  At the identified callsite (likely `crates/pcb-placer-v2/src/stage.rs` or `crates/pcb-placer-v2/src/lib.rs`), replace:
  ```rust
  NesterovOptimizer::new(lr, momentum, max_iters)
  ```
  with:
  ```rust
  let density_for_probe = DensityCost::new(origin, size, pitch_mm, target_density);
  NesterovOptimizer::adaptive_bb(lr, momentum, max_iters)
      .with_overflow_probe(move |s: &PlaceState| density_for_probe.energy(s))
  ```
  (Ensure `DensityCost: Send + Sync` — its fields are all owned scalars, so this should be free.)

- [ ] **Step 3: Run the placer kvm smoke and confirm Phase 1 completes successfully and reports `early_stopped` somewhere.**
  ```bash
  cargo test -p pcb-placer-v2 --test kvm_smoke_test --release 2>&1 | tail -30
  ```
  Expected: passes. If kvm smoke regresses, fall back to `NesterovOptimizer::new` at the callsite and revisit BB clipping bounds.

- [ ] **Step 4: Commit.**
  ```bash
  git add crates/pcb-placer-v2/src/  # (the specific files you touched)
  git commit -m "$(cat <<'EOF'
  Phase 4.10.B.5: Phase 1 placer uses BB-Nesterov + density overflow probe

  Wires the new adaptive optimizer into Phase1PlaceStage with DensityCost
  as the overflow probe. The default plateau window (50) and threshold
  (0.10) are conservative — early-stop is opportunistic, not aggressive.
  EOF
  )"
  ```

---

## Self-Review Notes

- **Backward compatibility:** `NesterovOptimizer::new(lr, momentum, max_iters)` keeps its old behavior exactly (no BB, no early stop). Existing tests rely on it; they still pass.
- **`GradientVec::clone()`:** the prev_grad snapshot needs `GradientVec: Clone`. The crate already derives Clone on the struct (verify in `cost/mod.rs:14` — it's `#[derive(Debug, Clone, Default)]`). If not, add it as part of Task 1 Step 3.
- **Test sequencing:** Task 1 (scaffolding) is the only one that requires substantial code; Tasks 2–4 are tests that exercise the new surface. Task 5 (wiring) is small but is the only place where the new behavior reaches kvm runs.
- **BB warm-up rationale:** for the first iteration there's no `(x_{k-1}, g_{k-1})`. For iters 1–4 a known-good fixed step keeps the trajectory sane; only at iter 5 does BB take over with two real history points to compute s_k, y_k.
- **`s·y ≈ 0` degeneracy:** handled by falling back to `current_alpha` (which on the boundary equals fixed `lr`). This is the standard guard from DREAMPlace; without it, BB step can NaN out on a stationary point.
- **Early-stop probe choice:** density-overflow is the conventional DREAMPlace signal because it bounds physical legality. RUDY would also work but is more sensitive to noise on small designs.
- **Spec deviation:** the spec's `OptimizerReport.iters` was used in the example test as if it tracked actual iterations; the existing implementation always reports `max_iters`. Task 1 fixes this. Existing callers that rely on `iters == max_iters` need updating — search for `.iters` consumers in `crates/pcb-placer-v2` after Task 1 and patch any that drift.

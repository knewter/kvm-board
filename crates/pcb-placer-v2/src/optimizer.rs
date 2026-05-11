use serde::{Deserialize, Serialize};

use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct OptimizerReport {
    pub iters: usize,
    pub final_energy: f64,
    pub initial_energy: f64,
    /// True when the loop exited via overflow-based early-stop, false
    /// when it ran the full max_iters.
    #[serde(default)]
    pub early_stopped: bool,
}

/// Caller-supplied probe that returns a scalar "overflow" reading per
/// iteration. Typical implementation: a closure that calls
/// `DensityCost::energy(state)`. Trait-object so we don't drag a generic
/// parameter through the optimizer.
pub trait OverflowProbe: Send + Sync {
    fn measure(&self, state: &PlaceState) -> f64;
}

impl<F: Fn(&PlaceState) -> f64 + Send + Sync> OverflowProbe for F {
    fn measure(&self, state: &PlaceState) -> f64 {
        (self)(state)
    }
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

impl NesterovOptimizer {
    /// Legacy constructor: fixed LR, no early-stop, no BB.
    pub fn new(lr: f64, momentum: f64, max_iters: usize) -> Self {
        Self {
            lr,
            momentum,
            max_iters,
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
    /// argument seeds the first `bb_warmup_iters` iterations before BB
    /// takes over.
    pub fn adaptive_bb(lr: f64, momentum: f64, max_iters: usize) -> Self {
        Self {
            lr,
            momentum,
            max_iters,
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

    /// Batch entry point. When no adaptive features are enabled, delegates
    /// to `PlacerStream` for byte-identical behavior with v3.0. Otherwise
    /// runs the inline BB / early-stop loop.
    pub fn run(&self, state: &mut PlaceState, cost: &dyn CostFn) -> OptimizerReport {
        let initial = cost.energy(state);

        // Fast path: legacy behavior — delegate to PlacerStream so the
        // streaming and batch APIs stay byte-identical.
        if !self.use_bb && self.overflow_probe.is_none() {
            let mut stream =
                PlacerStream::new(state, cost, self.max_iters, self.lr, self.momentum);
            while stream.step().is_some() {}
            let iters = stream.iter();
            let final_energy = cost.energy(state);
            return OptimizerReport {
                iters,
                initial_energy: initial,
                final_energy,
                early_stopped: false,
            };
        }

        // Adaptive path: inline loop with BB1 step and / or early stop.
        let n = state.components.len();
        let mut velocity = GradientVec::zeros(n);
        let mut prev_pos: Option<Vec<(f64, f64, f64)>> = None;
        let mut prev_grad: Option<GradientVec> = None;
        let mut current_alpha = self.lr;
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

            // Compute step size.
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
                    velocity.0[i].dtheta =
                        self.momentum * velocity.0[i].dtheta - alpha * grad.0[i].dtheta;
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

/// One report record per `PlacerStream::step()` call. Useful for outer-loop
/// orchestrators that want to detect convergence or peek at the current energy
/// without re-evaluating the cost function.
#[derive(Debug, Clone)]
pub struct StepReport {
    /// 1-based iteration number that this step just completed (i.e. the value
    /// of `iter()` after this step returns).
    pub iter: usize,
    /// Energy at the post-step state. NOTE: cost is re-evaluated at end of step.
    pub energy: f64,
    /// Maximum L2 norm of per-component velocity vectors `(dx, dy, dtheta)`.
    pub max_velocity_norm: f64,
    /// True iff `max_velocity_norm < 1e-9` — i.e. this step produced
    /// effectively no state change. Outer loops can treat this as a soft
    /// convergence signal; `PlacerStream::step()` does NOT stop on its own.
    pub converged_now: bool,
}

/// Streaming wrapper around `NesterovOptimizer`'s inner loop. Lets a caller
/// take one Nesterov iteration at a time — useful for v3-style co-optimization
/// where the placer is interleaved with router / escape stages.
///
/// One step = one forward pass + one gradient evaluation + one velocity and
/// state update. The semantics are byte-identical to
/// `NesterovOptimizer::run`'s inner loop body (fixed-LR path).
pub struct PlacerStream<'a> {
    state: &'a mut PlaceState,
    cost: &'a dyn CostFn,
    velocity: GradientVec,
    iter: usize,
    max_iters: usize,
    lr: f64,
    momentum: f64,
}

impl<'a> PlacerStream<'a> {
    pub fn new(
        state: &'a mut PlaceState,
        cost: &'a dyn CostFn,
        max_iters: usize,
        lr: f64,
        momentum: f64,
    ) -> Self {
        let n = state.components.len();
        Self {
            state,
            cost,
            velocity: GradientVec::zeros(n),
            iter: 0,
            max_iters,
            lr,
            momentum,
        }
    }

    /// Take one Nesterov step. Returns `None` when `iter() >= max_iters`,
    /// signalling that the outer loop should terminate.
    pub fn step(&mut self) -> Option<StepReport> {
        if self.iter >= self.max_iters {
            return None;
        }
        let n = self.state.components.len();

        // Nesterov lookahead: evaluate gradient at state + momentum*velocity, then step.
        let mut lookahead = self.state.clone();
        for i in 0..n {
            lookahead.components[i].x += self.momentum * self.velocity.0[i].dx;
            lookahead.components[i].y += self.momentum * self.velocity.0[i].dy;
            if lookahead.components[i].rotation_free {
                lookahead.components[i].theta += self.momentum * self.velocity.0[i].dtheta;
            }
        }
        let grad = self.cost.gradient(&lookahead);
        for i in 0..n {
            self.velocity.0[i].dx =
                self.momentum * self.velocity.0[i].dx - self.lr * grad.0[i].dx;
            self.velocity.0[i].dy =
                self.momentum * self.velocity.0[i].dy - self.lr * grad.0[i].dy;
            if self.state.components[i].rotation_free {
                self.velocity.0[i].dtheta =
                    self.momentum * self.velocity.0[i].dtheta - self.lr * grad.0[i].dtheta;
            }
        }
        let mut max_velocity_norm: f64 = 0.0;
        for i in 0..n {
            let v = &self.velocity.0[i];
            // For rotation-locked components, dtheta is always 0 (never
            // updated above), so squaring it is fine and matches the
            // intuition of "what's the max movement this step".
            let norm = (v.dx * v.dx + v.dy * v.dy + v.dtheta * v.dtheta).sqrt();
            if norm > max_velocity_norm {
                max_velocity_norm = norm;
            }
            self.state.components[i].x += v.dx;
            self.state.components[i].y += v.dy;
            if self.state.components[i].rotation_free {
                self.state.components[i].theta += v.dtheta;
            }
        }
        self.iter += 1;
        let energy = self.cost.energy(self.state);
        Some(StepReport {
            iter: self.iter,
            energy,
            max_velocity_norm,
            converged_now: max_velocity_norm < 1e-9,
        })
    }

    /// How many `step()` calls have completed.
    pub fn iter(&self) -> usize {
        self.iter
    }

    /// Re-evaluate `cost.energy(state)` without advancing the iteration.
    pub fn current_energy(&self) -> f64 {
        self.cost.energy(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cost::{ComponentGrad, CostFn, GradientVec};
    use crate::state::{ComponentState, PlaceState};
    use pcb_world::RefDes;

    /// Synthetic cost that returns a fixed gradient regardless of state. Energy
    /// is computed as the sum of component x-coordinates so tests can confirm
    /// energy is being re-evaluated (and so it changes across iterations).
    struct SyntheticTestCost {
        grad_dx: f64,
        grad_dy: f64,
        grad_dtheta: f64,
    }

    impl CostFn for SyntheticTestCost {
        fn energy(&self, state: &PlaceState) -> f64 {
            state.components.iter().map(|c| c.x + c.y).sum()
        }
        fn gradient(&self, state: &PlaceState) -> GradientVec {
            GradientVec(
                (0..state.components.len())
                    .map(|_| ComponentGrad {
                        dx: self.grad_dx,
                        dy: self.grad_dy,
                        dtheta: self.grad_dtheta,
                    })
                    .collect(),
            )
        }
    }

    fn build_synthetic_state() -> PlaceState {
        let mk = |name: &str, x: f64, y: f64, rotation_free: bool| ComponentState {
            ref_des: RefDes::from_str(name),
            footprint_id: "test:synth".to_string(),
            x,
            y,
            theta: 0.0,
            layer: "F.Cu".to_string(),
            rotation_free,
            mass: 1.0,
            pad_offsets: vec![],
            courtyard: vec![],
        };
        let mut s = PlaceState::new();
        s.add_component(mk("U1", 0.0, 0.0, true));
        s.add_component(mk("U2", 1.0, 2.0, false));
        s.add_component(mk("U3", -3.0, 4.0, true));
        s
    }

    #[test]
    fn streaming_placer_byte_identical_to_batch() {
        let cost = SyntheticTestCost {
            grad_dx: 0.1,
            grad_dy: -0.05,
            grad_dtheta: 0.02,
        };
        let initial = build_synthetic_state();

        // Batch run via NesterovOptimizer::run (which itself now delegates to
        // PlacerStream — this asserts that the *external* contract still works
        // and matches a hand-rolled stream loop).
        let mut batch_state = initial.clone();
        let batch_report = NesterovOptimizer::new(0.01, 0.9, 50).run(&mut batch_state, &cost);

        // Hand-rolled stream loop.
        let mut stream_state = initial.clone();
        let iters: usize;
        {
            let mut stream = PlacerStream::new(&mut stream_state, &cost, 50, 0.01, 0.9);
            while stream.step().is_some() {}
            iters = stream.iter();
        }

        assert_eq!(batch_report.iters, iters);
        assert_eq!(batch_report.iters, 50);
        for (b, s) in batch_state
            .components
            .iter()
            .zip(stream_state.components.iter())
        {
            assert_eq!(b.x.to_bits(), s.x.to_bits(), "x mismatch for {:?}", b.ref_des);
            assert_eq!(b.y.to_bits(), s.y.to_bits(), "y mismatch for {:?}", b.ref_des);
            assert_eq!(
                b.theta.to_bits(),
                s.theta.to_bits(),
                "theta mismatch for {:?}",
                b.ref_des
            );
        }
    }

    #[test]
    fn streaming_placer_can_pause_and_resume() {
        let cost = SyntheticTestCost {
            grad_dx: 0.1,
            grad_dy: -0.05,
            grad_dtheta: 0.02,
        };
        let initial = build_synthetic_state();

        // Reference: run a full 20-iteration stream without pausing.
        let mut ref_state = initial.clone();
        {
            let mut stream = PlacerStream::new(&mut ref_state, &cost, 20, 0.01, 0.9);
            while stream.step().is_some() {}
        }

        // Now do the same 20 iterations, but pause after 5 (observe state)
        // and then keep going until done.
        let mut paused_state = initial.clone();
        let snapshot_at_5: PlaceState;
        let final_iter: usize;
        {
            let mut stream = PlacerStream::new(&mut paused_state, &cost, 20, 0.01, 0.9);
            for _ in 0..5 {
                let r = stream.step().expect("should have steps");
                assert!(r.iter <= 5);
            }
            assert_eq!(stream.iter(), 5);
            snapshot_at_5 = stream.state.clone();
            // Continue.
            while stream.step().is_some() {}
            final_iter = stream.iter();
        }
        assert_eq!(final_iter, 20);

        // Snapshot at 5 should *not* equal the final state (we made progress).
        let any_diff = snapshot_at_5
            .components
            .iter()
            .zip(paused_state.components.iter())
            .any(|(a, b)| a.x != b.x || a.y != b.y || a.theta != b.theta);
        assert!(any_diff, "expected state to change after iter 5");

        // Paused-and-resumed run must byte-match the unpaused reference.
        for (r, p) in ref_state
            .components
            .iter()
            .zip(paused_state.components.iter())
        {
            assert_eq!(r.x.to_bits(), p.x.to_bits());
            assert_eq!(r.y.to_bits(), p.y.to_bits());
            assert_eq!(r.theta.to_bits(), p.theta.to_bits());
        }
    }

    #[test]
    fn streaming_placer_yields_control_per_step() {
        let cost = SyntheticTestCost {
            grad_dx: 0.1,
            grad_dy: -0.05,
            grad_dtheta: 0.02,
        };
        let initial = build_synthetic_state();

        // Batch (one call) reference.
        let mut batch_state = initial.clone();
        NesterovOptimizer::new(0.01, 0.9, 30).run(&mut batch_state, &cost);

        // External-loop run: caller drives step() one at a time. Mimics a v3
        // orchestrator that takes one placer step, does other work, repeats.
        let mut ext_state = initial.clone();
        let mut external_work_counter = 0usize;
        let mut last_energy = f64::INFINITY;
        {
            let mut stream = PlacerStream::new(&mut ext_state, &cost, 30, 0.01, 0.9);
            loop {
                // Caller-side: simulate yielding to another stage by reading
                // current_energy() between step() calls.
                let _peek = stream.current_energy();
                match stream.step() {
                    Some(r) => {
                        external_work_counter += 1;
                        last_energy = r.energy;
                        // current_energy() right after step must equal
                        // the energy reported in the StepReport (state is
                        // not mutated between).
                        assert_eq!(stream.current_energy().to_bits(), r.energy.to_bits());
                    }
                    None => break,
                }
            }
        }

        assert_eq!(external_work_counter, 30);
        assert!(last_energy.is_finite());

        // Final state must match the batch run.
        for (b, e) in batch_state
            .components
            .iter()
            .zip(ext_state.components.iter())
        {
            assert_eq!(b.x.to_bits(), e.x.to_bits());
            assert_eq!(b.y.to_bits(), e.y.to_bits());
            assert_eq!(b.theta.to_bits(), e.theta.to_bits());
        }
    }

    #[test]
    fn streaming_placer_step_returns_none_after_max_iters() {
        let cost = SyntheticTestCost {
            grad_dx: 0.1,
            grad_dy: 0.0,
            grad_dtheta: 0.0,
        };
        let mut state = build_synthetic_state();
        let mut stream = PlacerStream::new(&mut state, &cost, 3, 0.01, 0.9);
        assert!(stream.step().is_some());
        assert!(stream.step().is_some());
        assert!(stream.step().is_some());
        assert!(stream.step().is_none());
        assert!(stream.step().is_none());
        assert_eq!(stream.iter(), 3);
    }

    #[test]
    fn streaming_placer_converged_now_flag_fires_for_zero_gradient() {
        // Zero gradient → velocity stays zero → converged_now should be true
        // every step.
        struct ZeroCost;
        impl CostFn for ZeroCost {
            fn energy(&self, _state: &PlaceState) -> f64 {
                0.0
            }
            fn gradient(&self, state: &PlaceState) -> GradientVec {
                GradientVec::zeros(state.components.len())
            }
        }
        let cost = ZeroCost;
        let mut state = build_synthetic_state();
        let mut stream = PlacerStream::new(&mut state, &cost, 5, 0.01, 0.9);
        while let Some(r) = stream.step() {
            assert!(r.converged_now, "expected converged_now at iter {}", r.iter);
            assert_eq!(r.max_velocity_norm, 0.0);
        }
    }
}

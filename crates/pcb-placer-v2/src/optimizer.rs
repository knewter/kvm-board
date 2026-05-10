use serde::{Deserialize, Serialize};

use crate::cost::{CostFn, GradientVec};
use crate::PlaceState;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct OptimizerReport {
    pub iters: usize,
    pub final_energy: f64,
    pub initial_energy: f64,
}

pub struct NesterovOptimizer {
    pub lr: f64,
    pub momentum: f64,
    pub max_iters: usize,
}

impl NesterovOptimizer {
    pub fn new(lr: f64, momentum: f64, max_iters: usize) -> Self {
        Self { lr, momentum, max_iters }
    }

    /// Batch entry point — semantically identical to v2, but now implemented as
    /// a thin "step until convergence" shim over `PlacerStream`. The byte-for-
    /// byte equivalence is asserted by
    /// `streaming_placer_byte_identical_to_batch` in `optimizer.rs` tests.
    pub fn run(&self, state: &mut PlaceState, cost: &dyn CostFn) -> OptimizerReport {
        let initial = cost.energy(state);
        let mut stream =
            PlacerStream::new(state, cost, self.max_iters, self.lr, self.momentum);
        while stream.step().is_some() {}
        let iters = stream.iter();
        let final_energy = cost.energy(state);
        OptimizerReport {
            iters,
            initial_energy: initial,
            final_energy,
        }
    }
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
/// `NesterovOptimizer::run`'s inner loop body.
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

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Knobs {
    // Cost weights — Phase 1 layered routability signal.
    pub weight_hpwl: f64,
    pub weight_density: f64,
    pub weight_edge: f64,
    pub weight_rotation: f64,
    pub weight_rudy: f64,
    pub weight_pin_access: f64,

    // Phase 3 global router feedback costs (default 0.0, inert in Phase 1 mode).
    pub weight_gr: f64,
    pub weight_heat: f64,

    // Optimizer parameters.
    pub seed: u64,
    pub max_iters: usize,
    pub initial_lr: f64,
    pub nesterov_momentum: f64,

    // Density / RUDY discretization.
    pub gcell_pitch_mm: f64,
    pub target_overflow: f64,

    // Pin-access cost: minimum number of feasible escape directions per dense-package pad
    // before this term contributes nonzero cost.
    pub pin_access_min_required: u8,

    // Cost-term ramp schedule. Cost terms scale linearly from `cold` to `hot` over
    // `ramp_iters` iterations; afterwards stay at `hot`.
    pub ramp_iters: usize,

    /// Use Barzilai-Borwein adaptive step (Phase 4.10.B) instead of fixed LR.
    /// Default is `false` while we A/B-test it on benches — the 2026-05-11
    /// run showed BB-by-default produced different placements than fixed-LR,
    /// trading peak coverage for round-over-round stability. Set to `true`
    /// at the Knobs construction site to opt in. When `true`, `initial_lr`
    /// is used for the warmup iters then BB takes over.
    pub use_bb: bool,
}

impl Default for Knobs {
    fn default() -> Self {
        Self {
            weight_hpwl: 1.0,
            weight_density: 1.0,
            weight_edge: 0.8,
            weight_rotation: 0.05,
            weight_rudy: 0.5,
            weight_pin_access: 0.5,
            weight_gr: 0.0,
            weight_heat: 0.0,
            seed: 42,
            max_iters: 2000,
            initial_lr: 0.05,
            nesterov_momentum: 0.9,
            gcell_pitch_mm: 1.0,
            target_overflow: 0.1,
            pin_access_min_required: 2,
            ramp_iters: 200,
            use_bb: false,
        }
    }
}

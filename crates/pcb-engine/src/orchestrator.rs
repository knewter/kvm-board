use pcb_world::{ids::GCellCoord, Feedback, Owner, SpatialWorld, Stage as WorldStage, WorldObject};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::stage::{Stage, StageOutcome};

pub struct Orchestrator {
    stages: Vec<Box<dyn Stage>>,
}

#[derive(Debug, Default, Serialize, Deserialize)]
pub struct OrchestratorReport {
    pub stages_run: usize,
    pub feedback: Vec<Feedback>,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AppliedSummary {
    pub respread_regions: usize,
    pub respread_clusters: usize,
    pub reescape_packages: usize,
    pub history_bumps: usize,
    pub heatmap_total_added: f64,
    /// Phase 4.10.D — PinSwap feedback applied this round.
    pub pin_swaps_applied: usize,
    /// Phase 4.10.D — PinSwap feedback rejected because PinSwapHistory
    /// already recorded the canonical (component, pad_lo, pad_hi).
    pub pin_swaps_skipped_due_to_history: usize,
    /// Phase 4.10.D — PinSwap feedback applied then reverted because the
    /// post-swap score did not strictly decrease.
    pub pin_swaps_reverted: usize,
}

/// Records pin swaps already applied to a given world, so the
/// orchestrator can refuse to apply the inverse on the next round
/// (preventing A↔B↔A loops). Lives in the orchestrator's per-run
/// state; serialized into the report for diagnostics.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct PinSwapHistory {
    /// Each entry is a canonical-ordered (component, pad_lo, pad_hi).
    /// Insertion-ordered so we can replay in case of revert.
    pub applied: Vec<(String, String, String)>,
}

impl PinSwapHistory {
    fn key(
        component: &pcb_world::RefDes,
        pad_a: &str,
        pad_b: &str,
    ) -> (String, String, String) {
        let (lo, hi) = if pad_a < pad_b {
            (pad_a, pad_b)
        } else {
            (pad_b, pad_a)
        };
        (component.as_str().to_string(), lo.to_string(), hi.to_string())
    }

    pub fn already_applied(
        &self,
        component: &pcb_world::RefDes,
        pad_a: &str,
        pad_b: &str,
    ) -> bool {
        let k = Self::key(component, pad_a, pad_b);
        self.applied.contains(&k)
    }

    pub fn record(
        &mut self,
        component: &pcb_world::RefDes,
        pad_a: &str,
        pad_b: &str,
    ) {
        self.applied.push(Self::key(component, pad_a, pad_b));
    }

    pub fn forget(
        &mut self,
        component: &pcb_world::RefDes,
        pad_a: &str,
        pad_b: &str,
    ) {
        let k = Self::key(component, pad_a, pad_b);
        self.applied.retain(|e| e != &k);
    }
}

#[derive(Debug, Error)]
pub enum OrchestratorError {
    #[error("stage {stage} hard failure: {reason}")]
    HardFailure { stage: String, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OrchestratorConfig {
    pub max_rounds: usize,
    pub feedback_budget_per_round: usize,
}

impl Default for OrchestratorConfig {
    fn default() -> Self {
        Self {
            max_rounds: 1,
            feedback_budget_per_round: 3,
        }
    }
}

impl Orchestrator {
    pub fn new() -> Self {
        Self { stages: Vec::new() }
    }

    pub fn add_stage(&mut self, stage: Box<dyn Stage>) {
        self.stages.push(stage);
    }

    pub fn run(&mut self, world: &mut SpatialWorld) -> Result<OrchestratorReport, OrchestratorError> {
        let mut report = OrchestratorReport::default();
        for stage in self.stages.iter_mut() {
            match stage.run(world) {
                StageOutcome::Committed => report.stages_run += 1,
                StageOutcome::NeedsRework(feedback) => {
                    report.stages_run += 1;
                    report.feedback.extend(feedback);
                }
                StageOutcome::HardFailure(reason) => {
                    return Err(OrchestratorError::HardFailure {
                        stage: stage.name().to_string(),
                        reason,
                    });
                }
            }
        }
        Ok(report)
    }

    /// Run the orchestrator with up to `cfg.max_rounds` rounds. Each round runs all
    /// stages once. After each round, computes a monotone score (sum of squared overflow
    /// across all g-cells); if the score doesn't improve from one round to the next,
    /// returns HardFailure with reason "no monotonic progress". Returns the most-recent
    /// OrchestratorReport.
    ///
    /// PinSwap feedback emitted by any stage is funneled through
    /// `apply_pinswap_with_revert`, which re-runs Phase 2 (the escape
    /// allocator — the stage whose `name()` is `"phase2-escape"`) on the
    /// post-swap world so the score reflects what the swap actually
    /// achieved, not merely the prior round's stage progress. If no
    /// stage in the pipeline is named `"phase2-escape"` the post-swap
    /// re-run is skipped and the swap is gated solely on the
    /// pad-net-only score delta (which for the synthetic test stage is
    /// effectively a no-op).
    pub fn run_with_rounds(
        &mut self,
        world: &mut SpatialWorld,
        cfg: &OrchestratorConfig,
    ) -> Result<OrchestratorReport, OrchestratorError> {
        let mut last_score = f64::INFINITY;
        let mut last_report: Option<OrchestratorReport> = None;
        let mut pin_swap_history = PinSwapHistory::default();
        for round in 0..cfg.max_rounds {
            let r = self.run(world)?;
            // Score *after the round's stages have run* but *before any
            // pin-swap is applied*. This is the baseline the swap must
            // strictly beat; the swap then re-runs Phase 2 to produce a
            // genuinely post-swap measurement.
            let prior_score = world_score(world);
            let pin_swap_fbs: Vec<Feedback> = r
                .feedback
                .iter()
                .filter(|fb| matches!(fb, Feedback::PinSwap { .. }))
                .cloned()
                .collect();
            if !pin_swap_fbs.is_empty() {
                // Locate the Phase 2 escape stage so we can re-run it
                // after each tentative swap. Search by stable name.
                let phase2_idx = self
                    .stages
                    .iter()
                    .position(|s| s.name() == "phase2-escape");
                if let Some(idx) = phase2_idx {
                    // Split-mut trick: hand a mutable ref to the Phase 2
                    // stage into the closure without aliasing the rest
                    // of `self`.
                    let (head, tail) = self.stages.split_at_mut(idx);
                    let _ = head; // unused; kept for symmetry/clarity
                    let phase2: &mut Box<dyn Stage> = &mut tail[0];
                    let mut re_run = |w: &mut SpatialWorld| {
                        let _ = phase2.run(w);
                    };
                    Self::apply_pinswap_with_revert(
                        world,
                        &pin_swap_fbs,
                        &mut pin_swap_history,
                        prior_score,
                        &world_score,
                        Some(&mut re_run),
                    );
                } else {
                    Self::apply_pinswap_with_revert(
                        world,
                        &pin_swap_fbs,
                        &mut pin_swap_history,
                        prior_score,
                        &world_score,
                        None::<&mut dyn FnMut(&mut SpatialWorld)>,
                    );
                }
            }
            let score = world_score(world);
            if score < 1e-9 {
                return Ok(r); // converged
            }
            if round > 0 && score >= last_score {
                return Err(OrchestratorError::HardFailure {
                    stage: "orchestrator".to_string(),
                    reason: format!(
                        "no monotonic progress: round {round} score={score:.3} >= prev {last_score:.3}"
                    ),
                });
            }
            last_score = score;
            last_report = Some(r);
        }
        Ok(last_report.unwrap_or_default())
    }

    /// Backward-compatible wrapper that runs `apply_feedback_with_history` with
    /// a throwaway history. Use this from call-sites that don't care about
    /// pin-swap loop prevention.
    pub fn apply_feedback(
        world: &mut SpatialWorld,
        feedback: &[Feedback],
    ) -> AppliedSummary {
        let mut hist = PinSwapHistory::default();
        Self::apply_feedback_with_history(world, feedback, &mut hist)
    }

    /// Apply feedback to the world, modifying heatmaps, escape allocations, and g-cell history.
    /// Returns an AppliedSummary with counts of each feedback type applied.
    pub fn apply_feedback_with_history(
        world: &mut SpatialWorld,
        feedback: &[Feedback],
        history: &mut PinSwapHistory,
    ) -> AppliedSummary {
        let mut summary = AppliedSummary::default();
        let mut total_added = 0.0;

        // Initialize the world's heatmap if it hasn't been initialized yet.
        // Pick the heatmap grid from the board polygon's bbox + a 1mm pitch.
        if world.heatmap().pitch_mm <= 0.0 {
            if let Some(poly) = world.board_edge().polygon.as_ref() {
                let xs: Vec<f64> = poly
                    .exterior()
                    .points()
                    .map(|p| p.x())
                    .collect();
                let ys: Vec<f64> = poly
                    .exterior()
                    .points()
                    .map(|p| p.y())
                    .collect();
                let min_x = xs.iter().cloned().fold(f64::INFINITY, f64::min);
                let min_y = ys.iter().cloned().fold(f64::INFINITY, f64::min);
                let max_x = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let max_y = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let w = ((max_x - min_x).ceil() as u16).max(1);
                let h = ((max_y - min_y).ceil() as u16).max(1);
                world.init_heatmap(w, h, (min_x, min_y), 1.0);
            }
        }

        for fb in feedback {
            match fb {
                Feedback::RespreadRegion {
                    bbox,
                    urgency,
                    reason: _,
                } => {
                    // Deposit heat over the bbox at amplitude `urgency`.
                    // For Phase 4.7 MVP: constant-fill the bbox.
                    let pitch = world.heatmap().pitch_mm.max(0.5);
                    let x_steps = ((bbox.1.0 - bbox.0.0) / pitch).ceil() as i32;
                    let y_steps = ((bbox.1.1 - bbox.0.1) / pitch).ceil() as i32;
                    for ix in 0..=x_steps {
                        for iy in 0..=y_steps {
                            let x = bbox.0.0 + (ix as f64) * pitch;
                            let y = bbox.0.1 + (iy as f64) * pitch;
                            world.heatmap_mut().add_at((x, y), *urgency);
                            total_added += *urgency;
                        }
                    }
                    summary.respread_regions += 1;
                }
                Feedback::RespreadCluster {
                    components,
                    min_separation: _,
                    reason: _,
                } => {
                    // For Phase 4.7 MVP: deposit heat at each component's centroid
                    // so they show up as repulsive on next placer iter.
                    let component_positions: Vec<(f64, f64)> = world
                        .iter()
                        .filter_map(|(_, e)| match &e.object {
                            WorldObject::Component {
                                ref_des,
                                pos,
                                ..
                            } if components.iter().any(|c| c == ref_des) => Some(*pos),
                            _ => None,
                        })
                        .collect();
                    for pos in component_positions {
                        world.heatmap_mut().add_at(pos, 0.5);
                        total_added += 0.5;
                    }
                    summary.respread_clusters += 1;
                }
                Feedback::ReescapePackage {
                    pkg,
                    forbidden_dirs: _,
                    reason: _,
                } => {
                    // Clear escape allocations for this package: remove any
                    // WorldObject::{Via,Track,PlaneDrop,Reservation} with
                    // Source=Stage::Escape and Owner=DensePackage(pkg_id).
                    let target_pkg = pcb_world::ids::PkgId(*pkg);
                    let _removed = world.remove_where(|_, e| {
                        matches!(e.source, WorldStage::Escape)
                            && matches!(e.owner, Owner::DensePackage(pid) if pid == target_pkg)
                    });
                    summary.reescape_packages += 1;
                }
                Feedback::BumpHistory {
                    region,
                    layer: _,
                    amount,
                } => {
                    // Bump g-cell history values within the region.
                    // Phase 4.7 MVP: walk the gcell grid; bump cells whose
                    // world-position centers fall within the region.
                    let grid = world.gcell_grid();
                    let pitch = grid.pitch_mm.max(0.5);
                    let origin = grid.origin;
                    let width = grid.width;
                    let height = grid.height;
                    let layers = grid.layers;
                    let mut to_bump: Vec<pcb_world::ids::GCellCoord> = Vec::new();
                    for layer in 0..layers {
                        for y in 0..height {
                            for x in 0..width {
                                let wx = origin.0 + (x as f64 + 0.5) * pitch;
                                let wy = origin.1 + (y as f64 + 0.5) * pitch;
                                if wx >= region.0.0
                                    && wx <= region.1.0
                                    && wy >= region.0.1
                                    && wy <= region.1.1
                                {
                                    to_bump.push(pcb_world::ids::GCellCoord { layer, x, y });
                                }
                            }
                        }
                    }
                    for c in to_bump {
                        world.gcell_bump_history(c, *amount);
                    }
                    summary.history_bumps += 1;
                }
                Feedback::PinSwap {
                    component,
                    pad_a,
                    pad_b,
                    reason: _,
                } => {
                    if history.already_applied(component, pad_a, pad_b) {
                        summary.pin_swaps_skipped_due_to_history += 1;
                        continue;
                    }
                    let did_swap = swap_pad_nets_in_world(world, component, pad_a, pad_b);
                    if did_swap {
                        history.record(component, pad_a, pad_b);
                        summary.pin_swaps_applied += 1;
                    }
                }
                Feedback::ReorderNets(_) => {
                    // Deferred: not applied in Phase 4.7 MVP.
                }
            }
        }

        summary.heatmap_total_added = total_added;
        summary
    }
}

/// Scoring proxy: sum of squared overflow across all g-cells.
fn world_score(world: &SpatialWorld) -> f64 {
    let grid = world.gcell_grid();
    let mut total = 0.0;
    for layer in 0..grid.layers {
        for y in 0..grid.height {
            for x in 0..grid.width {
                let c = GCellCoord {
                    layer,
                    x,
                    y,
                };
                if let Some(s) = grid.get(c) {
                    let over = (s.demand as f64 - s.capacity as f64).max(0.0);
                    total += over * over;
                }
            }
        }
    }
    total
}

impl Orchestrator {
    /// Apply PinSwap feedback with strict-decrease safety.
    ///
    /// For each PinSwap:
    /// 1. Snapshot the world.
    /// 2. Swap the two pad nets.
    /// 3. If `post_swap_action` is `Some`, invoke it on the mutated
    ///    world. The intent is to re-run the Phase 2 escape allocator
    ///    so the post-swap score reflects what the swap actually
    ///    achieved (escape allocations may now succeed where they were
    ///    previously Deferred). Without this, the score delta would
    ///    only measure the bare pad-net rename, which is invisible to
    ///    the g-cell-overflow scoring proxy.
    /// 4. Score the world via `post_score_fn`.
    /// 5. If `post_score < prior_score` (strict decrease), keep the swap
    ///    and record it in `history`. Otherwise roll back the snapshot
    ///    (which also reverts the Phase 2 re-run output) and do NOT
    ///    record history, allowing a later round to retry once the
    ///    heatmap/placement landscape has shifted.
    ///
    /// Non-PinSwap entries in `feedback` are silently ignored — feed the same
    /// vec into `apply_feedback_with_history` for the rest.
    pub fn apply_pinswap_with_revert<F>(
        world: &mut pcb_world::SpatialWorld,
        feedback: &[Feedback],
        history: &mut PinSwapHistory,
        prior_score: f64,
        post_score_fn: &F,
        mut post_swap_action: Option<&mut dyn FnMut(&mut pcb_world::SpatialWorld)>,
    ) -> AppliedSummary
    where
        F: Fn(&pcb_world::SpatialWorld) -> f64,
    {
        let mut summary = AppliedSummary::default();
        for fb in feedback {
            if let Feedback::PinSwap {
                component,
                pad_a,
                pad_b,
                ..
            } = fb
            {
                if history.already_applied(component, pad_a, pad_b) {
                    summary.pin_swaps_skipped_due_to_history += 1;
                    continue;
                }
                let snap = world.snapshot();
                let did_swap = swap_pad_nets_in_world(world, component, pad_a, pad_b);
                if !did_swap {
                    continue;
                }
                if let Some(action) = post_swap_action.as_deref_mut() {
                    action(world);
                }
                let post = post_score_fn(world);
                if post < prior_score {
                    history.record(component, pad_a, pad_b);
                    summary.pin_swaps_applied += 1;
                } else {
                    world
                        .rollback(snap)
                        .expect("snapshot must still be valid (just taken)");
                    summary.pin_swaps_reverted += 1;
                }
            }
        }
        summary
    }
}

impl Default for Orchestrator {
    fn default() -> Self {
        Self::new()
    }
}

/// Exchange the `net` field on two pads of the same component.
/// Returns true if both pads were found and exchanged. The exchange is
/// unconditional once both pads are located (we don't compare nets,
/// since a pre-applied swap may legally land them in the "wrong" order
/// from the caller's perspective and an inverse-swap is the correct
/// reaction).
fn swap_pad_nets_in_world(
    world: &mut pcb_world::SpatialWorld,
    component: &pcb_world::RefDes,
    pad_a: &str,
    pad_b: &str,
) -> bool {
    let mut id_a = None;
    let mut id_b = None;
    for (id, e) in world.iter() {
        if let pcb_world::WorldObject::Pad {
            component: c, name, ..
        } = &e.object
        {
            if c == component {
                if name == pad_a {
                    id_a = Some(id);
                } else if name == pad_b {
                    id_b = Some(id);
                }
            }
        }
    }
    let (Some(id_a), Some(id_b)) = (id_a, id_b) else {
        return false;
    };
    let net_a = match world.get(id_a).map(|e| &e.object) {
        Some(pcb_world::WorldObject::Pad { net, .. }) => net.clone(),
        _ => return false,
    };
    let net_b = match world.get(id_b).map(|e| &e.object) {
        Some(pcb_world::WorldObject::Pad { net, .. }) => net.clone(),
        _ => return false,
    };
    if let Some(entry) = world.get_mut(id_a) {
        if let pcb_world::WorldObject::Pad { net, .. } = &mut entry.object {
            *net = net_b;
        }
    }
    if let Some(entry) = world.get_mut(id_b) {
        if let pcb_world::WorldObject::Pad { net, .. } = &mut entry.object {
            *net = net_a;
        }
    }
    true
}

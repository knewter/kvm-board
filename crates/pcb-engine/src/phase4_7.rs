//! Phase 4.7: round-loop driver with cross-stage feedback.
//!
//! Runs Phase 1+2+3+4 in a loop, with `Orchestrator::apply_feedback` between rounds.
//! Each round produces Feedback from Phase 4 (failed nets) that gets applied to modify
//! the world's heatmap, escape state, and g-cell history. The placer reads the heatmap
//! on the next round to avoid failure regions.

use std::path::PathBuf;
use std::collections::BTreeMap;

use designgraph::DesignGraph;
use pcb_placer_v2::{FootprintDatabase, KicadModFootprintDb, Knobs, Phase1PlaceStage, SyntheticFootprintDb};
use pcb_escape::Phase2EscapeStage;
use pcb_global_router::Phase3GlobalRouteStage;
use pcb_detailed_router::Phase4DetailedRouterStage;
use pcb_world::{
    Feedback, NetId, SpatialWorld, Stage as WorldStage, StageOutcome, StageTrait, WorldObject,
};

use crate::{AppliedSummary, Orchestrator};

/// Report from a Phase 4.7 round-loop run.
#[derive(Debug, Clone, Default)]
pub struct Phase4_7Report {
    /// Results from each round.
    pub round_results: Vec<RoundResult>,
    /// Coverage of the LAST round executed (informational; may be from a
    /// regressing round if the monotonic guard caught one before exiting).
    /// Tests and acceptance gates should prefer `best_coverage()` since
    /// cross-stage feedback typically peaks in a middle round.
    pub final_coverage: f64,
    /// Failed-net count of the last round executed (informational; see
    /// `best_failed()` for the cross-round best).
    pub final_failed: usize,
    /// Whether the loop converged (0 failed nets in some round).
    pub converged: bool,
}

impl Phase4_7Report {
    /// Highest coverage observed across all rounds. This is the value
    /// tests and gates should consume — `final_coverage` reflects the
    /// last round only, which can be a regressing round caught by the
    /// monotonic-progress guard.
    pub fn best_coverage(&self) -> f64 {
        self.round_results
            .iter()
            .map(|r| r.coverage)
            .fold(0.0_f64, f64::max)
    }

    /// Lowest failed-net count observed across all rounds.
    pub fn best_failed(&self) -> usize {
        self.round_results
            .iter()
            .map(|r| r.failed_nets)
            .min()
            .unwrap_or(usize::MAX)
    }
}

/// Result of one round in the Phase 4.7 loop.
#[derive(Debug, Clone)]
pub struct RoundResult {
    /// Round number (0-indexed).
    pub round: usize,
    /// Routing coverage after Phase 4.
    pub coverage: f64,
    /// Number of failed nets after Phase 4.
    pub failed_nets: usize,
    /// Number of feedback items collected from Phase 4.
    pub feedback_count: usize,
    /// Summary of applied feedback modifications to the world.
    pub feedback_applied: AppliedSummary,
}

/// Run Phase 1+2+3+4 in a feedback loop. Between rounds, applies Feedback from Phase 4
/// to the world's heatmap and other state, then re-runs Phase 1 (which reads the heatmap
/// to avoid failure regions).
///
/// Stops on:
/// - convergence (0 failed nets)
/// - no monotonic progress (failed_nets didn't improve)
/// - max_rounds reached
///
/// Returns a Phase4_7Report with per-round coverage, feedback counts, and final metrics.
pub fn run_phase4_7_with_feedback(
    world: &mut SpatialWorld,
    dg: &DesignGraph,
    footprint_dirs: &[PathBuf],
    knobs: &Knobs,
    max_rounds: usize,
) -> Phase4_7Report {
    let mut report = Phase4_7Report::default();

    // Bump weight_heat and weight_gr so the placer reads the heatmap and g-cell overflow.
    // Default knobs.weight_heat is 0.0 (inert); Phase 4.7 enables it.
    let mut knobs = knobs.clone();
    if knobs.weight_heat == 0.0 {
        knobs.weight_heat = 0.5;
    }
    if knobs.weight_gr == 0.0 {
        knobs.weight_gr = 0.3;
    }

    let mut last_failed = usize::MAX;

    for round in 0..max_rounds {
        eprintln!("phase 4.7: round {round} starting");

        // Run Phase 1+2+3+4 with the current world state (heatmap may have been
        // bumped by prior round's apply_feedback).
        let (failed_nets, coverage, feedback_list) =
            run_one_round(world, dg, footprint_dirs, &knobs);

        let applied = if !feedback_list.is_empty() {
            Orchestrator::apply_feedback(world, &feedback_list)
        } else {
            AppliedSummary::default()
        };

        eprintln!(
            "phase 4.7: round {round} -> {failed_nets} failed, {:.1}% coverage, {} feedback ({}+{}+{}+{} R/C/E/H), heat += {:.2}",
            coverage * 100.0,
            feedback_list.len(),
            applied.respread_regions, applied.respread_clusters,
            applied.reescape_packages, applied.history_bumps,
            applied.heatmap_total_added,
        );

        let round_result = RoundResult {
            round,
            coverage,
            failed_nets,
            feedback_count: feedback_list.len(),
            feedback_applied: applied,
        };
        report.round_results.push(round_result);

        if failed_nets == 0 {
            report.final_coverage = coverage;
            report.final_failed = 0;
            report.converged = true;
            return report;
        }

        // Monotonic-progress guard: stop if no improvement.
        if round > 0 && failed_nets >= last_failed {
            eprintln!(
                "phase 4.7: no monotonic progress (round {round}: {failed_nets} >= prior {last_failed})"
            );
            report.final_coverage = coverage;
            report.final_failed = failed_nets;
            return report;
        }

        // Empty-feedback guard: if Phase 4 didn't emit any actionable
        // Feedback variants, re-running Phase 1 with no heatmap delta will
        // produce the same placement → same routing → same failures. Save
        // a ~2-hour outer iteration and stop here.
        if feedback_list.is_empty() {
            eprintln!(
                "phase 4.7: no feedback emitted by round {round} — stopping outer loop"
            );
            report.final_coverage = coverage;
            report.final_failed = failed_nets;
            return report;
        }
        last_failed = failed_nets;

        // Clear prior round's Provisional Tracks/Vias before re-running Phase 1.
        // Phase 1 re-places (with bumped heatmap), Phase 2-3 re-do their work.
        // For Phase 4.7 simplification: drop ALL non-DesignGraph-derived objects
        // (i.e., everything from Stages Place/Escape/GlobalRoute/DetailedRoute).
        // The placer re-creates Components+Pads. Heatmap is preserved across rounds.
        world.remove_where(|_, e| {
            matches!(
                e.source,
                WorldStage::Place
                    | WorldStage::Escape
                    | WorldStage::GlobalRoute
                    | WorldStage::DetailedRoute
            )
        });
    }

    // Reached max_rounds without convergence.
    if let Some(last) = report.round_results.last() {
        report.final_coverage = last.coverage;
        report.final_failed = last.failed_nets;
    }
    report
}

/// Run Phase 1+2+3+4 once. Returns (failed_nets_count, coverage, feedback_from_phase4).
fn run_one_round(
    world: &mut SpatialWorld,
    dg: &DesignGraph,
    footprint_dirs: &[PathBuf],
    knobs: &Knobs,
) -> (usize, f64, Vec<Feedback>) {
    let fp_db: Box<dyn FootprintDatabase> = if footprint_dirs.is_empty() {
        Box::new(SyntheticFootprintDb::with_fixtures())
    } else {
        Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs.to_vec()))
    };

    // Phase 1: placement
    let mut p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs.clone());
    if !matches!(p1.run(world), StageOutcome::Committed) {
        return (usize::MAX, 0.0, Vec::new());
    }

    // Phase 2: escape
    let mut p2 = Phase2EscapeStage::new(dg.clone());
    if !matches!(p2.run(world), StageOutcome::Committed) {
        return (usize::MAX, 0.0, Vec::new());
    }

    // Phase 3: global route
    let mut p3 = Phase3GlobalRouteStage::new(dg.clone());
    if !matches!(p3.run(world), StageOutcome::Committed) {
        return (usize::MAX, 0.0, Vec::new());
    }

    // Phase 4: detailed route
    let mut p4 = Phase4DetailedRouterStage::new(dg.clone());
    let p4_outcome = p4.run(world);

    let feedback = match &p4_outcome {
        StageOutcome::NeedsRework(fb) => fb.clone(),
        _ => Vec::new(),
    };

    let (failed_nets_count, coverage) = compute_coverage(world);
    (failed_nets_count, coverage, feedback)
}

/// Compute routing coverage: count nets with ≥2 pads that have at least one DetailedRoute track.
fn compute_coverage(world: &SpatialWorld) -> (usize, f64) {
    let mut nets_with_pads: BTreeMap<NetId, usize> = Default::default();
    let mut nets_with_tracks: std::collections::BTreeSet<NetId> = Default::default();

    for (_, e) in world.iter() {
        match &e.object {
            WorldObject::Pad { net: Some(n), .. } => {
                *nets_with_pads.entry(n.clone()).or_insert(0) += 1;
            }
            WorldObject::Track { net, .. } if matches!(e.source, WorldStage::DetailedRoute) => {
                nets_with_tracks.insert(net.clone());
            }
            _ => {}
        }
    }

    let routable: usize = nets_with_pads.values().filter(|c| **c >= 2).count();
    let routed: usize = nets_with_pads
        .iter()
        .filter(|(_, c)| **c >= 2)
        .filter(|(n, _)| nets_with_tracks.contains(n))
        .count();

    let failed = routable.saturating_sub(routed);
    let coverage = routed as f64 / routable.max(1) as f64;
    (failed, coverage)
}

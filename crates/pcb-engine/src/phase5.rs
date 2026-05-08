//! Phase 5 shrink loop: iteratively shrinks the board polygon and re-validates.
//!
//! This module extracts the shrink-loop logic into a reusable library function
//! that the binary and tests can call.

use std::path::PathBuf;
use std::collections::BTreeMap;

use designgraph::DesignGraph;
use pcb_placer_v2::{FootprintDatabase, KicadModFootprintDb, Knobs, Phase1PlaceStage, SyntheticFootprintDb};
use pcb_escape::Phase2EscapeStage;
use pcb_global_router::Phase3GlobalRouteStage;
use pcb_detailed_router::Phase4DetailedRouterStage;
use pcb_world::{
    polygon_bbox, propose_uniform_shrink, NetId, ShrinkBudget, SpatialWorld, Stage, StageOutcome,
    StageTrait, WorldObject,
};

/// Report from a Phase 5 shrink run.
#[derive(Debug, Clone)]
pub struct Phase5Report {
    /// Initial board edge bounding box: ((min_x, min_y), (max_x, max_y)).
    pub initial_bbox: ((f64, f64), (f64, f64)),
    /// Final committed bounding box after shrink loop.
    pub final_bbox: ((f64, f64), (f64, f64)),
    /// Number of successful (committed) shrink steps.
    pub successful_shrinks: usize,
    /// Final coverage (routed nets / routable nets).
    pub final_coverage: f64,
}

/// Run Phase 1+2+3+4 once and return (is_clean, coverage).
/// `is_clean = coverage >= 0.75` (threshold from Phase 4.5 work).
pub fn run_phases_1_through_4_inline(
    world: &mut SpatialWorld,
    dg: &DesignGraph,
    footprint_dirs: &[PathBuf],
    knobs: &Knobs,
) -> (bool, f64) {
    let fp_db: Box<dyn FootprintDatabase> = if footprint_dirs.is_empty() {
        Box::new(SyntheticFootprintDb::with_fixtures())
    } else {
        Box::new(KicadModFootprintDb::with_search_dirs(footprint_dirs.to_vec()))
    };

    // Phase 1
    let mut p1 = Phase1PlaceStage::new(dg.clone(), fp_db, knobs.clone());
    if !matches!(p1.run(world), StageOutcome::Committed) {
        return (false, 0.0);
    }

    // Phase 2
    let mut p2 = Phase2EscapeStage::new(dg.clone());
    if !matches!(p2.run(world), StageOutcome::Committed) {
        return (false, 0.0);
    }

    // Phase 3
    let mut p3 = Phase3GlobalRouteStage::new(dg.clone());
    if !matches!(p3.run(world), StageOutcome::Committed) {
        return (false, 0.0);
    }

    // Phase 4
    let mut p4 = Phase4DetailedRouterStage::new(dg.clone());
    let _ = p4.run(world);
    // Phase 4 may return NeedsRework with failed nets but still produce useful tracks.
    // Coverage threshold is the actual gate.

    // Coverage check: count nets with ≥2 pads that have at least one DetailedRoute track.
    let mut nets_with_pads: BTreeMap<NetId, usize> = Default::default();
    let mut nets_with_tracks: std::collections::BTreeSet<NetId> = Default::default();
    for (_, e) in world.iter() {
        match &e.object {
            WorldObject::Pad {
                net: Some(n),
                ..
            } => {
                *nets_with_pads.entry(n.clone()).or_insert(0) += 1;
            }
            WorldObject::Track { net, .. } if matches!(e.source, Stage::DetailedRoute) => {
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
    let coverage = routed as f64 / routable.max(1) as f64;
    eprintln!(
        "  attempt coverage: {:.1}% ({}/{})",
        coverage * 100.0,
        routed,
        routable
    );
    let is_clean = coverage >= 0.75;
    (is_clean, coverage)
}

/// Run the Phase 5 shrink loop: iteratively shrink the board polygon and re-validate.
///
/// Starting from a successful Phase 1-4 baseline, this loop:
/// 1. Proposes a smaller board polygon (using `propose_uniform_shrink`).
/// 2. Snapshots the world and sets the new polygon.
/// 3. Re-runs Phase 1-4 (placement, escape, global route, detailed route).
/// 4. If coverage ≥75%, commits the shrink and continues.
/// 5. If coverage <75%, rolls back and tries a smaller step (50% of current).
/// 6. Stops when: max_attempts reached, min_step_mm undercut, or min_bbox violated.
pub fn run_phase5_shrink(
    world: &mut SpatialWorld,
    dg: &DesignGraph,
    footprint_dirs: &[PathBuf],
    knobs: &Knobs,
    budget: &ShrinkBudget,
) -> Phase5Report {
    let mut current_step = budget.initial_step_mm;
    let mut attempts = 0usize;
    let mut total_committed_shrinks = 0usize;
    let mut initial_bbox: Option<((f64, f64), (f64, f64))> = None;
    let mut final_bbox: Option<((f64, f64), (f64, f64))> = None;
    let mut final_coverage = 0.0;

    eprintln!("phase 5 shrink loop starting...");

    // Run Phase 1-4 initially (should already be clean before calling this).
    let (initial_clean, initial_coverage) =
        run_phases_1_through_4_inline(world, dg, footprint_dirs, knobs);
    final_coverage = initial_coverage;
    if !initial_clean {
        eprintln!(
            "phase 5: initial routing not clean (coverage {:.1}%); aborting shrink",
            initial_coverage * 100.0
        );
        if let Some(poly) = world.board_edge().polygon.as_ref() {
            initial_bbox = Some(polygon_bbox(poly));
            final_bbox = initial_bbox;
        }
        return Phase5Report {
            initial_bbox: initial_bbox.unwrap_or(((0.0, 0.0), (0.0, 0.0))),
            final_bbox: final_bbox.unwrap_or(((0.0, 0.0), (0.0, 0.0))),
            successful_shrinks: 0,
            final_coverage,
        };
    }

    initial_bbox = world.board_edge().polygon.as_ref().map(|p| polygon_bbox(p));
    eprintln!("phase 5: initial bbox {:?}", initial_bbox);

    loop {
        if attempts >= budget.max_attempts {
            eprintln!("phase 5: max attempts reached");
            break;
        }
        if current_step < budget.min_step_mm {
            eprintln!("phase 5: step below min");
            break;
        }

        let Some(current_poly) = world.board_edge().polygon.clone() else {
            break;
        };
        let Some(new_poly) = propose_uniform_shrink(&current_poly, current_step, budget.min_bbox) else {
            eprintln!("phase 5: hit min_bbox");
            break;
        };

        let snapshot = world.snapshot();
        world.set_board_edge(new_poly);

        let (attempt_clean, coverage) = run_phases_1_through_4_inline(world, dg, footprint_dirs, knobs);
        if attempt_clean {
            let new_bbox = world.board_edge().polygon.as_ref().map(|p| polygon_bbox(p));
            eprintln!(
                "phase 5: shrink committed, step={current_step:.2}mm, bbox={:?}, coverage={:.1}%",
                new_bbox,
                coverage * 100.0
            );
            final_bbox = new_bbox;
            final_coverage = coverage;
            total_committed_shrinks += 1;
            attempts += 1;
        } else {
            eprintln!("phase 5: rollback at step={current_step:.2}mm");
            world.rollback(snapshot).expect("rollback");
            current_step *= 0.5;
            attempts += 1;
        }
    }

    eprintln!(
        "phase 5: {total_committed_shrinks} successful shrinks; final bbox {:?}",
        final_bbox
    );

    Phase5Report {
        initial_bbox: initial_bbox.unwrap_or(((0.0, 0.0), (0.0, 0.0))),
        final_bbox: final_bbox.unwrap_or(((0.0, 0.0), (0.0, 0.0))),
        successful_shrinks: total_committed_shrinks,
        final_coverage,
    }
}

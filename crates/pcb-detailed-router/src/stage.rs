//! Phase4DetailedRouterStage: wires the legacy pcb-router into SpatialWorld.

use designgraph::DesignGraph;
use pcb_world::{SpatialWorld, StageOutcome, StageTrait};
use pcb_router::route_design::route_design_v2;
use pcb_router::routing_types::RoutingResult;

use crate::config::Knobs;
use crate::result_to_world::apply_result_to_world;
use crate::world_to_designgraph::snapshot_to_designgraph;
use crate::config::build_routing_config;
use crate::hint_builders::build_escape_site_avoid_hints;

/// Phase4DetailedRouterStage: Orchestrates the legacy pcb-router's route_design_v2
/// to read from and write to a SpatialWorld.
///
/// Workflow:
/// 1. Snapshot the world to a DesignGraph (Task 2).
/// 2. Build a RoutingConfig from world state + knobs (Task 3).
/// 3. Call the legacy router.
/// 4. Apply the result back to the world (Task 4).
/// 5. Return Committed if no failures, or NeedsRework with structured feedback.
pub struct Phase4DetailedRouterStage {
    template: DesignGraph,
    pub knobs: Knobs,
}

impl Phase4DetailedRouterStage {
    pub fn new(template: DesignGraph) -> Self {
        Self {
            template,
            knobs: Knobs::default(),
        }
    }
}

impl StageTrait for Phase4DetailedRouterStage {
    fn name(&self) -> &'static str {
        "phase4-detailed-route"
    }

    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
        // 1. Snapshot the world to a DesignGraph.
        let dg = snapshot_to_designgraph(world, &self.template);

        // 2. Build initial routing config.
        let mut config = build_routing_config(world, &dg, &self.knobs);

        // 3. Multi-round routing loop.
        let mut best_result: Option<RoutingResult> = None;
        let mut best_failed = usize::MAX;

        for round in 0..self.knobs.max_router_rounds {
            eprintln!("phase4: routing round {round}");
            let result = route_design_v2(&dg, &config);
            let failed_count = result.failed.len();
            eprintln!(
                "phase4: round {round} produced {} routes, {} vias, {} failed",
                result.routes.len(),
                result.vias.len(),
                failed_count
            );

            if failed_count == 0 {
                best_result = Some(result);
                break;
            }

            if failed_count < best_failed {
                best_result = Some(result.clone());
                best_failed = failed_count;
            } else {
                // No improvement; stop early.
                eprintln!("phase4: no improvement in round {round}, stopping");
                break;
            }

            // Build internal-state-only hints from the failed result.
            let avoid_hints = build_escape_site_avoid_hints(&result.event_records, &config.stackup);
            eprintln!("phase4: round {round} built {} avoid hints", avoid_hints.len());
            config.escape_site_avoid_hints = avoid_hints;
        }

        let result = best_result.unwrap_or_else(|| {
            // Fallback: empty result with no routes (router never produced anything; rare).
            RoutingResult {
                routes: vec![],
                vias: vec![],
                failed: vec![],
                iterations: 0,
                fragment_index: Default::default(),
                event_records: vec![],
                blocker_oracle: Default::default(),
                swapped_pairs: vec![],
            }
        });

        // 4. Apply the best result to the world.
        apply_result_to_world(world, &result);

        // 5. Return outcome.
        let best_failed_count = result.failed.len();

        if best_failed_count > 0 {
            // Build structured feedback from the failed result.
            let feedback_list = crate::feedback_builder::build_feedback_from_result(
                world,
                &self.template,
                &result,
            );
            eprintln!(
                "phase4: emitting {} feedback variants for {} failed nets",
                feedback_list.len(),
                best_failed_count
            );
            StageOutcome::NeedsRework(feedback_list)
        } else {
            StageOutcome::Committed
        }
    }
}

//! Phase2EscapeStage: coordinated escape allocator for dense packages.
//!
//! Task 8: Runs the escape allocator end-to-end against a SpatialWorld
//! populated by Phase1PlaceStage.

use designgraph::DesignGraph;
use pcb_world::{
    ids::PadId,
    object::Layer,
    SpatialWorld, StageOutcome, StageTrait, WorldObject,
};

use crate::classify::PadClassifier;
use crate::commit::commit_allocation;
use crate::diff_pair::DiffPairDetector;
use crate::generator::GeneratorParams;
use crate::solver::greedy_allocate;

/// Phase 2: Escape allocator stage.
///
/// Detects dense packages (if needed), classifies pads, generates candidates,
/// and commits a non-conflicting allocation to the world.
pub struct Phase2EscapeStage {
    designgraph: DesignGraph,
    pub params: GeneratorParams,
}

impl Phase2EscapeStage {
    /// Create a new escape stage from a DesignGraph.
    pub fn new(designgraph: DesignGraph) -> Self {
        let stackup = designgraph
            .board
            .stackup
            .clone()
            .unwrap_or_default();
        Self {
            params: GeneratorParams {
                stackup,
                ..GeneratorParams::default()
            },
            designgraph,
        }
    }
}

impl StageTrait for Phase2EscapeStage {
    fn name(&self) -> &'static str {
        "phase2-escape"
    }

    fn run(&mut self, world: &mut SpatialWorld) -> StageOutcome {
        // 1. Detect dense packages if needed.
        if world.dense_packages().count() == 0 {
            world.detect_dense_packages(8, 0.6);
        }

        // 2. Build diff-pair detector and classifier.
        let diff_pairs = DiffPairDetector::from_designgraph(&self.designgraph);
        let classifier = PadClassifier::new(&self.designgraph, &diff_pairs);
        let padstacks = self.designgraph.board.stackup_vias.clone();

        // Build a flat (component ref → swappable pad groups) lookup so the
        // emit pass below doesn't re-scan self.designgraph.components.
        let swap_groups: rustc_hash::FxHashMap<pcb_world::RefDes, Vec<Vec<String>>> = self
            .designgraph
            .components
            .iter()
            .map(|c| {
                (
                    pcb_world::RefDes::from_str(&c.ref_),
                    c.swappable_pad_groups.clone(),
                )
            })
            .collect();

        let mut emitted: Vec<pcb_world::Feedback> = Vec::new();

        // 3. For each dense package: collect pads, classify, allocate, commit.
        let pkg_ids: Vec<_> = world
            .dense_packages()
            .map(|p| (p.id, p.component.clone()))
            .collect();

        for (pkg_id, comp_ref) in pkg_ids {
            // Find Component pos (for pad-pos lookup) and collect pads.
            let comp_pos: (f64, f64) = world
                .iter()
                .find_map(|(_, e)| match &e.object {
                    WorldObject::Component { ref_des, pos, .. } if ref_des == &comp_ref => {
                        Some(*pos)
                    }
                    _ => None,
                })
                .unwrap_or((0.0, 0.0));

            let mut pads_in_package: Vec<(PadId, (f64, f64), Layer, _)> = Vec::new();
            for (_, e) in world.iter() {
                if let WorldObject::Pad {
                    component,
                    name,
                    layer_set,
                    offset,
                    ..
                } = &e.object
                {
                    if component == &comp_ref {
                        let pad_id = PadId {
                            component: comp_ref.clone(),
                            pad_name: name.clone(),
                        };
                        let layer = layer_set
                            .first()
                            .cloned()
                            .unwrap_or_else(|| "F.Cu".to_string());
                        let class = classifier.classify(world, &pad_id);
                        // Calculate absolute pad position: component position + offset
                        let pad_pos = (comp_pos.0 + offset.0, comp_pos.1 + offset.1);
                        pads_in_package.push((pad_id, pad_pos, layer, class));
                    }
                }
            }

            // Run greedy allocator and inspect for Deferred candidates on
            // swappable pads before committing.
            let allocation = greedy_allocate(world, &pads_in_package, &padstacks, &self.params);

            let groups = swap_groups.get(&comp_ref).cloned().unwrap_or_default();
            if !groups.is_empty() {
                for (pad_id, _, _, _) in &pads_in_package {
                    let kind = allocation.get(pad_id).map(|c| &c.kind);
                    if !matches!(kind, Some(crate::candidate::EscapeKind::Deferred)) {
                        continue;
                    }
                    // Find a partner pad inside any swap group containing this pad.
                    for group in &groups {
                        if !group.contains(&pad_id.pad_name) {
                            continue;
                        }
                        for partner_name in group {
                            if partner_name == &pad_id.pad_name {
                                continue;
                            }
                            emitted.push(pcb_world::Feedback::PinSwap {
                                component: comp_ref.clone(),
                                pad_a: pad_id.pad_name.clone(),
                                pad_b: partner_name.clone(),
                                reason: format!(
                                    "pad {} escape Deferred; swappable group with {}",
                                    pad_id.pad_name, partner_name
                                ),
                            });
                            break; // emit one swap per deferred pad
                        }
                        break;
                    }
                }
            }

            commit_allocation(world, pkg_id, &allocation, &padstacks);
        }

        if emitted.is_empty() {
            StageOutcome::Committed
        } else {
            StageOutcome::NeedsRework(emitted)
        }
    }
}

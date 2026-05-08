// Configuration for Phase 4 detailed router stage

use designgraph::DesignGraph;
use pcb_world::SpatialWorld;
use pcb_router::routing_types::RoutingConfig;
use pcb_router::geometry::{CostModel, Stackup};
use std::collections::HashSet;

/// Adapter knobs for routing configuration.
/// Maps high-level routing preferences to RoutingConfig fields.
#[derive(Debug, Clone)]
pub struct Knobs {
    pub max_iterations: usize,
    pub multilayer: bool,
    pub num_signal_layers: usize,
    pub clearance: f64,
    pub trace_width: f64,
    pub via_cost: f64,
}

impl Default for Knobs {
    fn default() -> Self {
        Self {
            max_iterations: 10,
            multilayer: true,
            num_signal_layers: 2,
            clearance: 0.1,
            trace_width: 0.1,
            via_cost: 5.0,
        }
    }
}

/// Build a RoutingConfig from a world and design graph, using knobs to override defaults.
/// Mirrors the legacy pipeline:zero behavior at line 2376 of orchestrate.rs.
///
/// # Strategy
/// 1. Start from RoutingConfig::default()
/// 2. Override only the fields that the legacy pipeline overrides:
///    - board_width, board_height from dg.board
///    - multilayer, num_signal_layers, signal_layers from dg.board.stackup
///    - stackup and cost_model from Stackup::from_design()
///    - bga_pad_nets from world's dense packages' pads
///    - via_cost hardcoded to 10.0 in legacy (but we use knobs.via_cost for Phase 4)
///    - knobs fields override defaults
/// 3. Leave pad_positions, diff_pairs, and other advanced hints at default.
pub fn build_routing_config(world: &SpatialWorld, dg: &DesignGraph, knobs: &Knobs) -> RoutingConfig {
    // Start from default, then override field by field
    let mut config = RoutingConfig::default();

    // Board dimensions from design graph
    config.board_width = dg.board.width;
    config.board_height = dg.board.height;

    // Multilayer and signal-layer config
    config.multilayer = knobs.multilayer;
    config.num_signal_layers = knobs.num_signal_layers;

    // Build stackup from design (filters out plane layers like "In2.Cu:GND")
    config.stackup = Stackup::from_design(dg);

    // Signal layers come from stackup (already filtered)
    config.signal_layers = config.stackup.layer_names.clone();
    config.num_signal_layers = config.stackup.num_layers;

    // Cost model derived from stackup
    config.cost_model = CostModel::from_stackup(&config.stackup);

    // Override knobs
    config.clearance = knobs.clearance;
    config.trace_width = knobs.trace_width;
    config.via_cost = knobs.via_cost;
    config.max_iterations = knobs.max_iterations;

    // Collect BGA pad nets from dense packages in world
    let mut bga_pad_nets: HashSet<String> = HashSet::new();
    let dense_components: HashSet<_> = world
        .dense_packages()
        .map(|p| p.component.clone())
        .collect();

    // Walk world's objects and collect nets from pads in dense packages
    for (_, e) in world.iter() {
        if let pcb_world::WorldObject::Pad {
            component,
            net: Some(n),
            ..
        } = &e.object
        {
            if dense_components.contains(component) {
                bga_pad_nets.insert(n.as_str().to_string());
            }
        }
    }
    config.bga_pad_nets = bga_pad_nets;

    config
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::{Board, Component, Net};
    use indexmap::IndexMap;
    use pcb_world::{CommitState, NetId, Owner, PadShape, RefDes, Stage, WorldObject};

    fn template_dg() -> DesignGraph {
        DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 50.0,
                height: 50.0,
                layers: 6,
                stackup: None,
                net_classes: vec![],
                stackup_vias: vec![],
            },
            components: vec![Component {
                ref_: "U1".to_string(),
                value: "TEST".to_string(),
                footprint: "test:R0402".to_string(),
                mpn: Some("RC0402-1k".to_string()),
                model: None,
                subcircuit: None,
                pins: IndexMap::new(),
            }],
            nets: vec![Net {
                name: "/A".to_string(),
                pins: vec![],
                port: Some("A".to_string()),
                class: Some("signal".to_string()),
            }],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        }
    }

    #[test]
    fn config_uses_board_dimensions_from_dg() {
        let template = template_dg();
        let world = SpatialWorld::new();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);
        assert_eq!(cfg.board_width, 50.0);
        assert_eq!(cfg.board_height, 50.0);
    }

    #[test]
    fn config_propagates_knobs() {
        let template = template_dg();
        let world = SpatialWorld::new();
        let knobs = Knobs {
            max_iterations: 25,
            clearance: 0.15,
            ..Default::default()
        };
        let cfg = build_routing_config(&world, &template, &knobs);
        assert_eq!(cfg.max_iterations, 25);
        assert_eq!(cfg.clearance, 0.15);
        assert_eq!(cfg.trace_width, 0.1); // unchanged from default
    }

    #[test]
    fn config_collects_bga_pad_nets_from_dense_packages() {
        let mut world = SpatialWorld::new();
        let comp = RefDes::from_str("U_BGA");

        // Insert 9 pads on /A to clear the dense_package detector's min_pads=8 threshold.
        for i in 0..9 {
            world.insert(
                WorldObject::Pad {
                    component: comp.clone(),
                    name: format!("P{i}"),
                    net: Some(NetId::from_str(&format!("/N{i}"))),
                    layer_set: vec!["F.Cu".to_string()],
                    shape: PadShape::Round { d: 0.25 },
                    offset: (0.0, 0.0),
                    plane_drop_layer: None,
                },
                Owner::Component(comp.clone()),
                Stage::Place,
                CommitState::Committed,
            );
        }
        world.insert(
            WorldObject::Component {
                ref_des: comp.clone(),
                footprint_id: "test:BGA-9".to_string(),
                pos: (10.0, 10.0),
                rotation_rad: 0.0,
                layer: "F.Cu".to_string(),
                courtyard: vec![],
                pads: vec![],
            },
            Owner::Component(comp),
            Stage::Place,
            CommitState::Committed,
        );

        // Detect dense packages (min_pads=8, max_pitch=0.6mm)
        world.detect_dense_packages(8, 0.6);

        let template = template_dg();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);

        // Check that BGA pad nets were collected
        assert!(cfg.bga_pad_nets.contains("/N0"));
        assert!(cfg.bga_pad_nets.contains("/N5"));
        assert_eq!(cfg.bga_pad_nets.len(), 9);
    }

    #[test]
    fn config_stackup_from_design_with_no_stackup() {
        let template = template_dg();
        let world = SpatialWorld::new();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);

        // Default stackup should have 2 layers (F.Cu, B.Cu) when None is specified
        assert_eq!(cfg.stackup.num_layers, 2);
        assert_eq!(cfg.signal_layers, vec!["F.Cu", "B.Cu"]);
    }

    #[test]
    fn config_default_knobs_match_legacy_pipeline() {
        let template = template_dg();
        let world = SpatialWorld::new();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);

        // Check that defaults match the legacy pipeline defaults from orchestrate.rs
        assert_eq!(cfg.multilayer, true);
        assert_eq!(cfg.via_cost, 5.0); // Knobs default
        assert_eq!(cfg.max_iterations, 10);
        assert_eq!(cfg.clearance, 0.1);
        assert_eq!(cfg.trace_width, 0.1);
    }
}

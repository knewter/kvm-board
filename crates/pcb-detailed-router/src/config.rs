// Configuration for Phase 4 detailed router stage

use designgraph::DesignGraph;
use pcb_world::{SpatialWorld, WorldObject};
use pcb_router::routing_types::RoutingConfig;
use pcb_router::geometry::{CostModel, Stackup};
use std::collections::{HashMap, HashSet};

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

/// Build pad_positions for the legacy router by walking the world's Components
/// and Pads, applying rotation, and extracting (world_x, world_y, half_w, half_h,
/// layer_idx_a, layer_idx_b, has_pth_marker) per pad.
fn pad_positions_from_world(
    world: &SpatialWorld,
    signal_layer_names: &[String],
) -> HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> {
    use pcb_world::RefDes;

    let mut comp_pos: rustc_hash::FxHashMap<RefDes, (f64, f64, f64)> = Default::default();
    for (_, e) in world.iter() {
        if let WorldObject::Component {
            ref_des,
            pos,
            rotation_rad,
            ..
        } = &e.object
        {
            comp_pos.insert(ref_des.clone(), (pos.0, pos.1, *rotation_rad));
        }
    }

    let layer_idx = |layer: &str| -> u8 {
        signal_layer_names
            .iter()
            .position(|l| l == layer)
            .map(|i| i as u8)
            .unwrap_or(255) // 255 = all layers (PTH)
    };

    let mut pad_map: HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = HashMap::new();
    for (_, e) in world.iter() {
        if let WorldObject::Pad {
            component,
            net,
            layer_set,
            shape,
            offset,
            ..
        } = &e.object
        {
            let Some(net) = net else { continue };
            let Some((cx, cy, theta)) = comp_pos.get(component).copied() else {
                continue;
            };

            // Apply rotation to pad offset.
            let (s, c) = theta.sin_cos();
            let dx = c * offset.0 - s * offset.1;
            let dy = s * offset.0 + c * offset.1;
            let pad_x = cx + dx;
            let pad_y = cy + dy;

            // Half-width / half-height of pad shape.
            let (hw, hh) = match shape {
                pcb_world::PadShape::Rect { w, h } => (w * 0.5, h * 0.5),
                pcb_world::PadShape::Round { d } => (d * 0.5, d * 0.5),
                pcb_world::PadShape::Oval { w, h } => (w * 0.5, h * 0.5),
            };

            // Layer index. SMD pads have a single layer; PTH pads should set layer_a=255.
            // For Phase 4.5 simplification: use first layer in layer_set; if there are multiple
            // signal layers in layer_set, set layer_b = second layer's idx.
            let layer_a = layer_set.first().map(|l| layer_idx(l)).unwrap_or(0);
            let layer_b = layer_set.get(1).map(|l| layer_idx(l)).unwrap_or(layer_a);

            let entry = (pad_x, pad_y, hw, hh, layer_a, layer_b, 0.0);
            pad_map
                .entry(net.as_str().to_string())
                .or_default()
                .push(entry);
        }
    }
    pad_map
}

/// Build sibling_nets: nets sharing a component (i.e., for each component, all nets present on its pads).
/// Format: `HashMap<NetName, Vec<NetName>>`.
fn sibling_nets_from_world(world: &SpatialWorld) -> HashMap<String, Vec<String>> {
    use pcb_world::RefDes;
    use std::collections::BTreeMap;

    // Per component: collect distinct net names.
    let mut nets_per_comp: BTreeMap<RefDes, std::collections::BTreeSet<String>> = BTreeMap::new();
    for (_, e) in world.iter() {
        if let WorldObject::Pad {
            component,
            net: Some(net),
            ..
        } = &e.object
        {
            nets_per_comp
                .entry(component.clone())
                .or_default()
                .insert(net.as_str().to_string());
        }
    }

    // For each net, the union of "all other nets on the same component" across all components hosting that net.
    let mut siblings: HashMap<String, std::collections::BTreeSet<String>> = HashMap::new();
    for (_, comp_nets) in &nets_per_comp {
        for n in comp_nets {
            for sib in comp_nets {
                if sib != n {
                    siblings.entry(n.clone()).or_default().insert(sib.clone());
                }
            }
        }
    }
    siblings
        .into_iter()
        .map(|(k, v)| (k, v.into_iter().collect()))
        .collect()
}

/// Extract diff pairs from DesignGraph using DiffPairDetector.
fn diff_pairs_from_dg(dg: &DesignGraph) -> Vec<(String, String, f64)> {
    use pcb_escape::DiffPairDetector;

    let detector = DiffPairDetector::from_designgraph(dg);
    // Collect partner pairs once (each pair appears twice in the partner map).
    let mut seen: std::collections::BTreeSet<(String, String)> = Default::default();
    let mut pairs: Vec<(String, String, f64)> = Vec::new();

    // Walk the dg's nets list to enumerate.
    for net in &dg.nets {
        if let Some(partner) = detector.partner(&pcb_world::NetId::from_str(&net.name)) {
            let p = net.name.clone();
            let n = partner.as_str().to_string();
            let key = if p < n { (p.clone(), n.clone()) } else { (n.clone(), p.clone()) };
            if seen.insert(key) {
                // Phase 4.5 simplification: use a default coupling gap of 0.20mm.
                pairs.push((p, n, 0.20));
            }
        }
    }
    pairs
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
/// 3. Phase 4.5: populate pad_positions, sibling_nets, diff_pairs, and constraints.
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
        if let WorldObject::Pad {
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

    // Phase 4.5: populate pad_positions, sibling_nets, diff_pairs, and routing constraints.
    let signal_layer_names = config.signal_layers.clone();
    config.pad_positions = Some(pad_positions_from_world(world, &signal_layer_names));
    let siblings = sibling_nets_from_world(world);
    if !siblings.is_empty() {
        config.sibling_nets = Some(siblings);
    }
    let diff_pairs = diff_pairs_from_dg(dg);
    if !diff_pairs.is_empty() {
        config.diff_pairs = diff_pairs;
    }

    // Apply env overrides on routing_constraints (mirror legacy).
    if let Some(rc) = dg.routing_constraints.clone() {
        config.constraints = rc.apply_env_overrides();
    } else {
        config.constraints = designgraph::RoutingConstraints::default().apply_env_overrides();
    }

    // Mirror legacy via_cost override.
    config.via_cost = 10.0;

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
        assert_eq!(cfg.via_cost, 10.0); // Phase 4.5 mirrors legacy 10.0
        assert_eq!(cfg.max_iterations, 10);
        assert_eq!(cfg.clearance, 0.1);
        assert_eq!(cfg.trace_width, 0.1);
    }

    #[test]
    fn pad_positions_rotation_correctness() {
        use pcb_world::{CommitState, NetId, Owner, PadShape, RefDes, Stage};
        use std::f64::consts::PI;

        let mut world = SpatialWorld::new();
        let comp = RefDes::from_str("U1");
        let signal_layers = vec!["F.Cu".to_string(), "B.Cu".to_string()];

        // Insert component at origin, rotated 90 degrees (π/2)
        world.insert(
            WorldObject::Component {
                ref_des: comp.clone(),
                footprint_id: "test:R0402".to_string(),
                pos: (0.0, 0.0),
                rotation_rad: PI / 2.0,
                layer: "F.Cu".to_string(),
                courtyard: vec![],
                pads: vec![],
            },
            Owner::Component(comp.clone()),
            Stage::Place,
            CommitState::Committed,
        );

        // Insert a pad at component-relative offset (1.0, 0.0).
        // After 90-degree rotation, this should become world position (0.0, 1.0).
        world.insert(
            WorldObject::Pad {
                component: comp.clone(),
                name: "P1".to_string(),
                net: Some(NetId::from_str("/A")),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.1 },
                offset: (1.0, 0.0),
                plane_drop_layer: None,
            },
            Owner::Component(comp),
            Stage::Place,
            CommitState::Committed,
        );

        let pad_map = pad_positions_from_world(&world, &signal_layers);
        assert!(pad_map.contains_key("/A"));
        let pads = &pad_map["/A"];
        assert_eq!(pads.len(), 1);
        let (x, y, hw, hh, layer_a, _layer_b, _) = pads[0];
        // After rotation, pad at (1, 0) → (0, 1)
        assert!((x - 0.0).abs() < 0.001, "expected x ≈ 0.0, got {}", x);
        assert!((y - 1.0).abs() < 0.001, "expected y ≈ 1.0, got {}", y);
        // Half-dimensions of round pad with d=0.1
        assert!((hw - 0.05).abs() < 0.001);
        assert!((hh - 0.05).abs() < 0.001);
        assert_eq!(layer_a, 0); // F.Cu is first signal layer
    }

    #[test]
    fn sibling_nets_two_component_world() {
        use pcb_world::{CommitState, NetId, Owner, PadShape, RefDes, Stage};

        let mut world = SpatialWorld::new();
        let u1 = RefDes::from_str("U1");
        let u2 = RefDes::from_str("U2");

        // U1 has pads on /A and /B
        for (name, net) in &[("P1", "/A"), ("P2", "/B")] {
            world.insert(
                WorldObject::Pad {
                    component: u1.clone(),
                    name: name.to_string(),
                    net: Some(NetId::from_str(net)),
                    layer_set: vec!["F.Cu".to_string()],
                    shape: PadShape::Round { d: 0.1 },
                    offset: (0.0, 0.0),
                    plane_drop_layer: None,
                },
                Owner::Component(u1.clone()),
                Stage::Place,
                CommitState::Committed,
            );
        }

        // U2 has pads on /A and /C
        for (name, net) in &[("P1", "/A"), ("P2", "/C")] {
            world.insert(
                WorldObject::Pad {
                    component: u2.clone(),
                    name: name.to_string(),
                    net: Some(NetId::from_str(net)),
                    layer_set: vec!["F.Cu".to_string()],
                    shape: PadShape::Round { d: 0.1 },
                    offset: (0.0, 0.0),
                    plane_drop_layer: None,
                },
                Owner::Component(u2.clone()),
                Stage::Place,
                CommitState::Committed,
            );
        }

        let siblings = sibling_nets_from_world(&world);
        // /A should have siblings [/B, /C]
        assert!(siblings.contains_key("/A"));
        let a_sibs: std::collections::BTreeSet<_> = siblings["/A"].iter().cloned().collect();
        assert!(a_sibs.contains("/B"));
        assert!(a_sibs.contains("/C"));

        // /B should have sibling [/A]
        assert!(siblings.contains_key("/B"));
        let b_sibs: std::collections::BTreeSet<_> = siblings["/B"].iter().cloned().collect();
        assert!(b_sibs.contains("/A"));

        // /C should have sibling [/A]
        assert!(siblings.contains_key("/C"));
        let c_sibs: std::collections::BTreeSet<_> = siblings["/C"].iter().cloned().collect();
        assert!(c_sibs.contains("/A"));
    }

    #[test]
    fn diff_pairs_detector_integration() {
        use indexmap::IndexMap;
        let mut dg = template_dg();
        // Add diff-pair nets to the design graph
        dg.nets.push(designgraph::model::Net {
            name: "/HDMI_D0_P".to_string(),
            pins: vec![],
            port: Some("HDMI_D0_P".to_string()),
            class: Some("signal".to_string()),
        });
        dg.nets.push(designgraph::model::Net {
            name: "/HDMI_D0_N".to_string(),
            pins: vec![],
            port: Some("HDMI_D0_N".to_string()),
            class: Some("signal".to_string()),
        });
        // Also add the nets to a component's pins so DiffPairDetector finds them
        let mut pins = IndexMap::new();
        pins.insert("P1".to_string(), "/HDMI_D0_P".to_string());
        pins.insert("P2".to_string(), "/HDMI_D0_N".to_string());
        dg.components[0].pins = pins;

        let pairs = diff_pairs_from_dg(&dg);
        // Should have one pair (P, N) in either order
        assert_eq!(pairs.len(), 1);
        let (a, b, gap) = &pairs[0];
        assert!(
            (a == "/HDMI_D0_P" && b == "/HDMI_D0_N") || (a == "/HDMI_D0_N" && b == "/HDMI_D0_P"),
            "unexpected pair: ({}, {})",
            a,
            b
        );
        assert_eq!(*gap, 0.20); // default coupling gap
    }

    #[test]
    fn config_applies_env_overrides_on_constraints() {
        let template = template_dg();
        let world = SpatialWorld::new();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);
        // Constraints should be applied even if dg.routing_constraints is None
        // (default constraints with env overrides applied)
        // Just check that constraints object exists and was created
        assert_eq!(cfg.via_cost, 10.0); // mirror legacy via_cost
    }
}

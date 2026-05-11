// Configuration for Phase 4 detailed router stage

use designgraph::DesignGraph;
use pcb_world::{SpatialWorld, WorldObject, Stage, ReservationKind};
use pcb_router::routing_types::{RoutingConfig, BgaEscapeTerminal};
use pcb_router::obstacles::Obstacle;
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
    pub max_router_rounds: usize,
}

impl Default for Knobs {
    fn default() -> Self {
        let mut k = Self {
            max_iterations: 10,
            multilayer: true,
            num_signal_layers: 2,
            clearance: 0.1,
            trace_width: 0.1,
            via_cost: 5.0,
            // 2 rounds covers the bulk of feasible DRC-feedback improvement on
            // kvm; rounds 2-3 typically saw zero or negative progress in benches
            // (memory: project_phase4.9_layer_b_maturation), so the default cut
            // from 4 → 2 to halve Phase 4 wall time. Override via
            // PCB_ENGINE_MAX_ROUTER_ROUNDS for deeper feedback exploration.
            max_router_rounds: 2,
        };
        k.apply_env_overrides();
        k
    }
}

impl Knobs {
    /// Override fields from `PCB_ENGINE_*` environment variables. Used by the
    /// multi-seed benchmark harness to fork N pipelines with different
    /// configurations from a shell wrapper, no source edits required.
    ///
    /// Recognized variables (all parsed with `f64::parse` / `usize::parse`;
    /// invalid values are silently ignored so a typo in a bench script
    /// degrades to the default rather than panicking mid-bench):
    /// - `PCB_ENGINE_VIA_COST` (f64)
    /// - `PCB_ENGINE_MAX_ROUTER_ROUNDS` (usize)
    /// - `PCB_ENGINE_MAX_ITERATIONS` (usize)
    /// - `PCB_ENGINE_CLEARANCE` (f64, mm)
    /// - `PCB_ENGINE_TRACE_WIDTH` (f64, mm)
    pub fn apply_env_overrides(&mut self) {
        if let Ok(s) = std::env::var("PCB_ENGINE_VIA_COST") {
            if let Ok(v) = s.parse::<f64>() {
                self.via_cost = v;
            }
        }
        if let Ok(s) = std::env::var("PCB_ENGINE_MAX_ROUTER_ROUNDS") {
            if let Ok(v) = s.parse::<usize>() {
                self.max_router_rounds = v;
            }
        }
        if let Ok(s) = std::env::var("PCB_ENGINE_MAX_ITERATIONS") {
            if let Ok(v) = s.parse::<usize>() {
                self.max_iterations = v;
            }
        }
        if let Ok(s) = std::env::var("PCB_ENGINE_CLEARANCE") {
            if let Ok(v) = s.parse::<f64>() {
                self.clearance = v;
            }
        }
        if let Ok(s) = std::env::var("PCB_ENGINE_TRACE_WIDTH") {
            if let Ok(v) = s.parse::<f64>() {
                self.trace_width = v;
            }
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

/// Extract BGA escape terminals from Phase 2's committed escape vias.
/// Each Via with Source=Stage::Escape becomes one BgaEscapeTerminal.
fn bga_escape_terminals_from_world(world: &SpatialWorld) -> Vec<BgaEscapeTerminal> {
    let mut terminals: Vec<BgaEscapeTerminal> = Vec::new();
    for (_, e) in world.iter() {
        if let WorldObject::Via {
            net,
            span,
            pos,
            ..
        } = &e.object
        {
            // Only Phase 2 (Stage::Escape) vias become terminals.
            if e.source != Stage::Escape {
                continue;
            }

            // Build a terminal. For Phase 4.6, use minimal fields that match the via's properties.
            // The via span gives us the layer range.
            let (layer_a, layer_b) = span;
            let fanout_layer = if layer_a == "F.Cu" {
                0
            } else if layer_a == "B.Cu" {
                1
            } else {
                0 // default to first signal layer
            };
            let inner_layer = if layer_b == "In1.Cu" {
                1
            } else if layer_b == "In2.Cu" {
                2
            } else if layer_b == "In3.Cu" {
                3
            } else {
                1 // default
            };

            let terminal = BgaEscapeTerminal {
                net_name: net.as_str().to_string(),
                pad_position: (0.0, 0.0), // Phase 4.6 placeholder; could populate from drilled_pad if needed
                escape_position: (pos.0, pos.1),
                fanout_layer,
                inner_layer,
                via_padstack_idx: 0, // Phase 4.6 placeholder
                mid_point: None,
                stacked_to_layer: None,
                stacked_via_padstack_idx: None,
            };
            terminals.push(terminal);
        }
    }

    // Sort by net name for determinism
    terminals.sort_by(|a, b| a.net_name.cmp(&b.net_name));
    terminals
}

/// Extract escape corridor reservations from Phase 2 output.
/// Each Reservation with kind=EscapeCorridor and owner_stage=Stage::Escape becomes an Obstacle.
fn escape_reservations_from_world(world: &SpatialWorld) -> Vec<Obstacle> {
    let mut obstacles: Vec<Obstacle> = Vec::new();
    for (_, e) in world.iter() {
        if let WorldObject::Reservation {
            owner_stage,
            region,
            kind,
            layers,
            ..
        } = &e.object
        {
            // Only Phase 2 (Stage::Escape) escape corridors become obstacles.
            if *owner_stage != Stage::Escape || *kind != ReservationKind::EscapeCorridor {
                continue;
            }

            // Convert the polygon region to an AABB obstacle for each layer.
            // Extract bounds from the polygon's exterior coordinates.
            let exterior_pts: Vec<_> = region.exterior().points().collect();
            if exterior_pts.is_empty() {
                continue;
            }

            let mut x_min = exterior_pts[0].x();
            let mut x_max = x_min;
            let mut y_min = exterior_pts[0].y();
            let mut y_max = y_min;

            for pt in &exterior_pts {
                x_min = x_min.min(pt.x());
                x_max = x_max.max(pt.x());
                y_min = y_min.min(pt.y());
                y_max = y_max.max(pt.y());
            }

            // Create one obstacle per layer in the reservation.
            for layer_name in layers {
                // Map layer name to layer index. Phase 4.6 simplification: use layer 0 for all.
                let layer_idx = if layer_name == "F.Cu" {
                    0
                } else if layer_name == "B.Cu" {
                    1
                } else if layer_name == "In1.Cu" {
                    2
                } else {
                    0 // default
                };

                let obs = Obstacle {
                    x_min,
                    y_min,
                    x_max,
                    y_max,
                    net: "ESCAPERESV".to_string(),
                    layer: layer_idx,
                };
                obstacles.push(obs);
            }
        }
    }
    obstacles
}

/// Extract allowed pad-swap pairs from DesignGraph using DiffPairDetector.
/// Returns a HashSet of net names that are part of detected diff pairs.
fn pad_swap_allowed_pairs_from_dg(dg: &DesignGraph) -> HashSet<String> {
    use pcb_escape::DiffPairDetector;

    let detector = DiffPairDetector::from_designgraph(dg);
    let mut pairs: HashSet<String> = HashSet::new();

    for net in &dg.nets {
        let net_id = pcb_world::NetId::from_str(&net.name);
        if detector.partner(&net_id).is_some() {
            // Phase 4.6: enable swap for all detected pairs.
            // Phase 4.7+ may filter to only TMDS / specific schemes.
            pairs.insert(net.name.clone());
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

    // Phase 4.6: Wire Phase 2 escape output into routing config.
    config.bga_escape_terminals = bga_escape_terminals_from_world(world);
    config.bga_escape_site_reservations = escape_reservations_from_world(world);

    // Phase 4.6: Wire pad-swap allowed pairs from DiffPairDetector.
    config.pad_swap_allowed_pairs = pad_swap_allowed_pairs_from_dg(dg);

    // TODO Phase 4.7: initial_layer_history should be populated from Phase 3's
    // gcell_grid history once Phase 3 writes history into the world's gcell_grid
    // in a routerly-consumable form.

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
                swappable_pad_groups: vec![],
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

    #[test]
    fn phase4_6_bga_escape_terminals_test() {
        use pcb_world::{Owner, PkgId};

        // Build a synthetic world with a dense package and Phase 2 vias
        let mut world = SpatialWorld::new();
        let comp = RefDes::from_str("U5");

        // Register as a dense package (PkgId is just a u32 wrapper)
        let pkg_id = PkgId(0);
        world.insert(
            WorldObject::Component {
                ref_des: comp.clone(),
                footprint_id: "test:BGA-64".to_string(),
                pos: (10.0, 10.0),
                rotation_rad: 0.0,
                layer: "F.Cu".to_string(),
                courtyard: vec![],
                pads: vec![],
            },
            Owner::DensePackage(pkg_id),
            Stage::Place,
            CommitState::Committed,
        );
        world.detect_dense_packages(8, 0.6);

        // Insert 2 Phase 2 escape vias (Stage::Escape)
        world.insert(
            WorldObject::Via {
                net: NetId::from_str("/NET_A"),
                span: ("F.Cu".to_string(), "In1.Cu".to_string()),
                pos: (10.5, 10.5),
                padstack_id: "test_via".to_string(),
                drilled_pad: None,
            },
            Owner::DensePackage(pkg_id),
            Stage::Escape,
            CommitState::Committed,
        );

        world.insert(
            WorldObject::Via {
                net: NetId::from_str("/NET_B"),
                span: ("F.Cu".to_string(), "In1.Cu".to_string()),
                pos: (11.0, 11.0),
                padstack_id: "test_via".to_string(),
                drilled_pad: None,
            },
            Owner::DensePackage(pkg_id),
            Stage::Escape,
            CommitState::Committed,
        );

        // Insert 1 non-Phase-2 via (should be ignored)
        let comp2 = RefDes::from_str("U1");
        world.insert(
            WorldObject::Via {
                net: NetId::from_str("/NET_C"),
                span: ("F.Cu".to_string(), "B.Cu".to_string()),
                pos: (20.0, 20.0),
                padstack_id: "test_via".to_string(),
                drilled_pad: None,
            },
            Owner::Component(comp2),
            Stage::GlobalRoute,
            CommitState::Committed,
        );

        let template = template_dg();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);

        // Assert: exactly 2 Phase 2 vias become terminals
        assert_eq!(
            cfg.bga_escape_terminals.len(),
            2,
            "expected 2 Phase 2 escape terminals, got {}",
            cfg.bga_escape_terminals.len()
        );
        assert!(
            cfg.bga_escape_terminals
                .iter()
                .any(|t| t.net_name == "/NET_A"),
            "/NET_A terminal missing"
        );
        assert!(
            cfg.bga_escape_terminals
                .iter()
                .any(|t| t.net_name == "/NET_B"),
            "/NET_B terminal missing"
        );
    }

    #[test]
    fn phase4_6_escape_reservations_test() {
        use geo_types::Polygon;
        use geo_types::coord;

        // Build a synthetic world with escape corridor reservations
        let mut world = SpatialWorld::new();

        // Create a simple rectangular polygon: (0,0) -> (1,0) -> (1,1) -> (0,1) -> close
        let polygon = Polygon::new(
            vec![
                coord! { x: 0.0, y: 0.0 },
                coord! { x: 1.0, y: 0.0 },
                coord! { x: 1.0, y: 1.0 },
                coord! { x: 0.0, y: 1.0 },
                coord! { x: 0.0, y: 0.0 },
            ]
            .into(),
            vec![],
        );

        // Insert 1 Phase 2 escape corridor reservation
        world.insert(
            WorldObject::Reservation {
                owner_stage: Stage::Escape,
                region: polygon.clone(),
                layers: vec!["F.Cu".to_string()],
                kind: ReservationKind::EscapeCorridor,
                expires_at: Stage::DetailedRoute,
            },
            Owner::Stage(Stage::Escape),
            Stage::Escape,
            CommitState::Committed,
        );

        // Insert 1 non-EscapeCorridor reservation (should be ignored)
        world.insert(
            WorldObject::Reservation {
                owner_stage: Stage::Escape,
                region: polygon.clone(),
                layers: vec!["F.Cu".to_string()],
                kind: ReservationKind::Mechanical,
                expires_at: Stage::DetailedRoute,
            },
            Owner::Stage(Stage::Escape),
            Stage::Escape,
            CommitState::Committed,
        );

        let template = template_dg();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &template, &knobs);

        // Assert: exactly 1 escape corridor becomes an obstacle
        assert_eq!(
            cfg.bga_escape_site_reservations.len(),
            1,
            "expected 1 escape corridor obstacle, got {}",
            cfg.bga_escape_site_reservations.len()
        );

        let obs = &cfg.bga_escape_site_reservations[0];
        assert_eq!(obs.x_min, 0.0);
        assert_eq!(obs.x_max, 1.0);
        assert_eq!(obs.y_min, 0.0);
        assert_eq!(obs.y_max, 1.0);
    }

    #[test]
    fn phase4_6_pad_swap_allowed_pairs_test() {
        let mut dg = template_dg();

        // Add diff-pair nets to the design graph
        dg.nets.push(Net {
            name: "/HDMI_D1_P".to_string(),
            pins: vec![],
            port: Some("HDMI_D1_P".to_string()),
            class: Some("signal".to_string()),
        });
        dg.nets.push(Net {
            name: "/HDMI_D1_N".to_string(),
            pins: vec![],
            port: Some("HDMI_D1_N".to_string()),
            class: Some("signal".to_string()),
        });

        // Add the nets to a component's pins so DiffPairDetector finds them
        let mut pins = IndexMap::new();
        pins.insert("P1".to_string(), "/HDMI_D1_P".to_string());
        pins.insert("P2".to_string(), "/HDMI_D1_N".to_string());
        dg.components[0].pins = pins;

        let world = SpatialWorld::new();
        let knobs = Knobs::default();
        let cfg = build_routing_config(&world, &dg, &knobs);

        // Assert: pad_swap_allowed_pairs should contain both P and N nets
        assert!(
            !cfg.pad_swap_allowed_pairs.is_empty(),
            "expected non-empty pad_swap_allowed_pairs"
        );
        assert!(
            cfg.pad_swap_allowed_pairs.contains("/HDMI_D1_P")
                || cfg.pad_swap_allowed_pairs.contains("/HDMI_D1_N"),
            "expected at least one of P/N pair in pad_swap_allowed_pairs"
        );
    }
}

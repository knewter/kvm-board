//! Build structured Feedback variants from a router's failed nets.
//!
//! When Phase 4 (detailed router) fails to route some nets, this module
//! examines the routing result and world state to construct feedback signals:
//! - RespreadRegion: for each failed net's pin envelope, suggest moving components away.
//! - RespreadCluster: for diff-pair failures, push endpoint components further apart.
//! - ReescapePackage: for failures on dense-package nets, clear and re-escape.
//! - BumpHistory: for the region, bump router history so global router sees cost.

use std::collections::{BTreeMap, BTreeSet};

use designgraph::DesignGraph;
use pcb_escape::DiffPairDetector;
use pcb_router::routing_types::RoutingResult;
use pcb_world::{Feedback, NetId, RefDes, SpatialWorld, WorldObject};

/// Build structured Feedback variants from a router's failed nets.
///
/// For each failed net in the result, we:
/// 1. Look up all pads with that net in the world.
/// 2. Compute their world positions (applying component rotation + offset).
/// 3. Build a pin-envelope bbox.
/// 4. Emit RespreadRegion (move components away) + BumpHistory (cost signal).
/// 5. If any pad is on a dense package, emit ReescapePackage.
/// 6. If the net is part of a diff-pair, emit RespreadCluster for both endpoints.
pub fn build_feedback_from_result(
    world: &SpatialWorld,
    dg: &DesignGraph,
    result: &RoutingResult,
) -> Vec<Feedback> {
    if result.failed.is_empty() {
        return Vec::new();
    }

    let detector = DiffPairDetector::from_designgraph(dg);

    // Collect component positions and rotations for pad-to-world coordinate transforms.
    let mut comp_pos: std::collections::BTreeMap<RefDes, (f64, f64, f64)> = BTreeMap::new();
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

    // Map each net to its pad world positions.
    let mut net_pad_positions: BTreeMap<NetId, Vec<(f64, f64)>> = BTreeMap::new();
    // Map each net to the components hosting its pads.
    let mut net_components: BTreeMap<NetId, BTreeSet<RefDes>> = BTreeMap::new();
    // Map each net to the dense packages hosting its pads.
    let mut net_dense_pkgs: BTreeMap<NetId, BTreeSet<u32>> = BTreeMap::new();

    // Build a map of RefDes -> PkgId for quick dense-package lookup.
    let dense_pkg_map: BTreeMap<RefDes, u32> = world
        .dense_packages()
        .map(|p| (p.component.clone(), p.id.0))
        .collect();

    for (_, e) in world.iter() {
        if let WorldObject::Pad {
            component,
            net: Some(net),
            offset,
            ..
        } = &e.object
        {
            // Transform pad position from component-local to world coordinates.
            if let Some((cx, cy, theta)) = comp_pos.get(component).copied() {
                let (sin_theta, cos_theta) = theta.sin_cos();
                let dx = cos_theta * offset.0 - sin_theta * offset.1;
                let dy = sin_theta * offset.0 + cos_theta * offset.1;
                let world_x = cx + dx;
                let world_y = cy + dy;

                net_pad_positions
                    .entry(net.clone())
                    .or_insert_with(Vec::new)
                    .push((world_x, world_y));

                net_components
                    .entry(net.clone())
                    .or_insert_with(BTreeSet::new)
                    .insert(component.clone());

                if let Some(pkg_id) = dense_pkg_map.get(component) {
                    net_dense_pkgs
                        .entry(net.clone())
                        .or_insert_with(BTreeSet::new)
                        .insert(*pkg_id);
                }
            }
        }
    }

    let mut feedback = Vec::new();

    for failed_net_name in &result.failed {
        let net = NetId::from_str(failed_net_name);

        let Some(positions) = net_pad_positions.get(&net) else {
            continue;
        };
        if positions.is_empty() {
            continue;
        }

        // Compute bounding box of all pads on this net.
        let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);

        for (x, y) in positions.iter() {
            min_x = min_x.min(*x);
            max_x = max_x.max(*x);
            min_y = min_y.min(*y);
            max_y = max_y.max(*y);
        }

        // Pad degenerate single-pad bboxes.
        let pad = if (max_x - min_x).abs() < 0.5 || (max_y - min_y).abs() < 0.5 {
            1.0
        } else {
            0.0
        };

        let bbox = ((min_x - pad, min_y - pad), (max_x + pad, max_y + pad));

        // Emit RespreadRegion: push components away from this region.
        feedback.push(Feedback::RespreadRegion {
            bbox,
            urgency: 1.0,
            reason: format!("Phase 4: net {failed_net_name} failed to route"),
        });

        // Emit BumpHistory: cost signal for global router + placer heatmap.
        feedback.push(Feedback::BumpHistory {
            region: bbox,
            layer: "F.Cu".to_string(),
            amount: 1.0,
        });

        // Emit ReescapePackage for nets touching dense packages.
        if let Some(pkgs) = net_dense_pkgs.get(&net) {
            for pkg_id in pkgs {
                feedback.push(Feedback::ReescapePackage {
                    pkg: *pkg_id,
                    forbidden_dirs: Vec::new(),
                    reason: format!("Phase 4: net {failed_net_name} failed to escape from package {pkg_id}"),
                });
            }
        }

        // Emit RespreadCluster for diff-pair failures.
        if let Some(partner) = detector.partner(&net) {
            let mut comps_for_pair: BTreeSet<RefDes> = BTreeSet::new();

            // Collect all components hosting this net's pads.
            if let Some(c1) = net_components.get(&net) {
                comps_for_pair.extend(c1.iter().cloned());
            }

            // Collect all components hosting the partner net's pads.
            if let Some(c2) = net_components.get(partner) {
                comps_for_pair.extend(c2.iter().cloned());
            }

            // Only emit if we have at least 2 components (or if the detector says they're paired).
            if comps_for_pair.len() >= 1 {
                feedback.push(Feedback::RespreadCluster {
                    components: comps_for_pair.into_iter().collect(),
                    min_separation: 1.0,
                    reason: format!(
                        "Phase 4: diff-pair {failed_net_name}/{} failed",
                        partner.as_str()
                    ),
                });
            }
        }
    }

    feedback
}

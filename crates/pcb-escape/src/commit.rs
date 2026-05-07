use geo_types::{Coord, LineString, Polygon};
use pcb_world::{
    ids::{NetId, PadId, PkgId},
    object::{ReservationKind, WorldObject},
    CommitState, Owner, SpatialWorld, Stage,
};

use crate::candidate::{EscapeAllocation, EscapeKind};

/// Check if a pad already has a via in the world (idempotency guard for round loops).
fn pad_already_has_via(world: &SpatialWorld, pad_id: &PadId) -> bool {
    world.iter().any(|(_, e)| {
        matches!(&e.object,
            WorldObject::Via { drilled_pad: Some(p), .. } if p == pad_id)
    })
}

/// Look up the pad's world position by finding the matching Pad's owning Component
/// and returning the Component's position.
fn pad_world_pos(world: &SpatialWorld, pad_id: &PadId) -> (f64, f64) {
    for (_, e) in world.iter() {
        if let WorldObject::Component { ref_des, pos, .. } = &e.object {
            if ref_des == &pad_id.component {
                return *pos;
            }
        }
    }
    (0.0, 0.0) // fallback
}

/// Look up the pad's net, returning either the pad's assigned net or a sentinel "/no-net".
fn pad_net(world: &SpatialWorld, pad_id: &PadId) -> NetId {
    for (_, e) in world.iter() {
        if let WorldObject::Pad {
            component,
            name,
            net,
            ..
        } = &e.object
        {
            if component == &pad_id.component && name == &pad_id.pad_name {
                return net
                    .clone()
                    .unwrap_or_else(|| NetId::from_str("/no-net"));
            }
        }
    }
    NetId::from_str("/no-net")
}

/// Generate a small circle polygon for Reservation regions.
fn small_circle_polygon(center: (f64, f64), radius: f64) -> Polygon<f64> {
    let n = 8;
    let coords: Vec<Coord> = (0..=n)
        .map(|i| {
            let angle = (i as f64) * 2.0 * std::f64::consts::PI / (n as f64);
            Coord {
                x: center.0 + radius * angle.cos(),
                y: center.1 + radius * angle.sin(),
            }
        })
        .collect();
    Polygon::new(LineString(coords), vec![])
}

/// Translate an EscapeAllocation into WorldObject insertions in SpatialWorld.
pub fn commit_allocation(
    world: &mut SpatialWorld,
    pkg_id: PkgId,
    allocation: &EscapeAllocation,
) {
    // Deduplicate: remove any existing Phase 2 objects for this package to ensure idempotency
    // across multiple rounds in the orchestrator round loop.
    let ids_to_remove: Vec<_> = world
        .iter()
        .filter(|(_, e)| {
            matches!(e.source, Stage::Escape)
                && matches!(e.owner, Owner::DensePackage(pid) if pid == pkg_id)
        })
        .map(|(id, _)| id)
        .collect();

    for id in ids_to_remove {
        world.remove(id);
    }

    for (pad_id, candidate) in allocation.iter() {
        let net = pad_net(world, pad_id);
        let pad_world_pos_val = pad_world_pos(world, pad_id);

        match &candidate.kind {
            EscapeKind::InPadMicrovia { via_span } => {
                world.insert(
                    WorldObject::Via {
                        net,
                        span: via_span.clone(),
                        pos: pad_world_pos_val,
                        padstack_id: "v0.45_d0.25".to_string(),
                        drilled_pad: Some(pad_id.clone()),
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );
            }

            EscapeKind::Dogbone {
                direction_deg: _,
                via_span,
                via_pos,
            } => {
                // Insert track from pad to via position
                world.insert(
                    WorldObject::Track {
                        net: net.clone(),
                        layer: candidate.layer.clone(),
                        polyline: vec![pad_world_pos_val, *via_pos],
                        width: 0.15,
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );

                // Insert via at via position
                world.insert(
                    WorldObject::Via {
                        net,
                        span: via_span.clone(),
                        pos: *via_pos,
                        padstack_id: "v0.45_d0.25".to_string(),
                        drilled_pad: None,
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );
            }

            EscapeKind::PlaneDrop {
                plane_layer,
                via_span,
                via_pos,
            } => {
                // Insert via at via position
                world.insert(
                    WorldObject::Via {
                        net: net.clone(),
                        span: via_span.clone(),
                        pos: *via_pos,
                        padstack_id: "v0.45_d0.25".to_string(),
                        drilled_pad: None,
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );

                // Insert plane drop
                world.insert(
                    WorldObject::PlaneDrop {
                        net,
                        plane_layer: plane_layer.clone(),
                        pad: pad_id.clone(),
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );
            }

            EscapeKind::Surface { end_pos } => {
                world.insert(
                    WorldObject::Track {
                        net,
                        layer: candidate.layer.clone(),
                        polyline: vec![pad_world_pos_val, *end_pos],
                        width: 0.15,
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );
            }

            EscapeKind::NoEscape => {
                // No-op: no objects added
            }

            EscapeKind::Deferred => {
                world.insert(
                    WorldObject::Reservation {
                        owner_stage: Stage::Escape,
                        region: small_circle_polygon(pad_world_pos_val, 0.5),
                        layers: vec![candidate.layer.clone()],
                        kind: ReservationKind::EscapeCorridor,
                        expires_at: Stage::DetailedRoute,
                    },
                    Owner::DensePackage(pkg_id),
                    Stage::Escape,
                    CommitState::Committed,
                );
            }
        }
    }
}

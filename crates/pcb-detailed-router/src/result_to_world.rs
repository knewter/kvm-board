//! Apply routing results to SpatialWorld state

use pcb_router::routing_types::{RoutingResult, ViaResult};
use pcb_world::{
    object::WorldObject, CommitState, NetId, Owner, SpatialWorld, Stage,
};

/// Translate a RoutingResult into SpatialWorld Track and Via objects.
///
/// Each RouteResult becomes a WorldObject::Track marked as Stage::DetailedRoute
/// and Committed. Each ViaResult becomes a WorldObject::Via with the same metadata.
/// The net ownership is derived from each result's net_name via NetId::from_str.
pub fn apply_result_to_world(world: &mut SpatialWorld, result: &RoutingResult) {
    // Apply routed traces to world
    for route in &result.routes {
        let net = NetId::from_str(&route.net_name);
        world.insert(
            WorldObject::Track {
                net: net.clone(),
                layer: route.layer.clone(),
                polyline: route.points.clone(),
                width: route.width,
            },
            Owner::Net(net),
            Stage::DetailedRoute,
            CommitState::Committed,
        );
    }

    // Apply vias to world
    for via in &result.vias {
        let net = NetId::from_str(&via.net_name);
        let span = via_span(via);
        world.insert(
            WorldObject::Via {
                net: net.clone(),
                span,
                pos: (via.x, via.y),
                padstack_id: format!("v{:.2}_d{:.2}", via.diameter, via.drill),
                drilled_pad: None,
            },
            Owner::Net(net),
            Stage::DetailedRoute,
            CommitState::Committed,
        );
    }
}

/// Extract the layer span (from_layer, to_layer) from a ViaResult.
///
/// ViaResult stores layers as a tuple (from_layer, to_layer) representing
/// the layer pair the via traverses. This returns it directly.
fn via_span(via: &ViaResult) -> (String, String) {
    // ViaResult has a `layers: (String, String)` field that already contains
    // the from/to layer pair. Use it directly.
    via.layers.clone()
}

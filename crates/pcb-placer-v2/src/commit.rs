use pcb_world::{
    ids::PadId,
    object::WorldObject,
    CommitState, Owner, SpatialWorld, Stage, NetId,
};
use rustc_hash::FxHashMap;

use crate::PlaceState;

pub fn commit_to_world(state: &PlaceState, world: &mut SpatialWorld) {
    // Build (component_idx, pad_idx) -> NetId lookup from state.nets.
    let mut pad_to_net: FxHashMap<(usize, usize), NetId> = FxHashMap::default();
    for (net, pins) in &state.nets {
        for pin in pins {
            pad_to_net.insert((pin.component_idx, pin.pad_idx), net.clone());
        }
    }

    for (comp_idx, c) in state.components.iter().enumerate() {
        let ref_des = c.ref_des.clone();
        // Pads first, so we can collect PadIds for the Component object.
        let mut pad_ids: Vec<PadId> = Vec::new();
        for (pad_idx, off) in c.pad_offsets.iter().enumerate() {
            let pad_id = PadId {
                component: ref_des.clone(),
                pad_name: off.name.clone(),
            };
            let net = pad_to_net.get(&(comp_idx, pad_idx)).cloned();
            world.insert(
                WorldObject::Pad {
                    component: ref_des.clone(),
                    name: off.name.clone(),
                    net,
                    layer_set: vec![c.layer.clone()],
                    shape: off.shape.clone(),
                    plane_drop_layer: None,
                    offset: (off.dx, off.dy),
                },
                Owner::Component(ref_des.clone()),
                Stage::Place,
                CommitState::Committed,
            );
            pad_ids.push(pad_id);
        }
        world.insert(
            WorldObject::Component {
                ref_des: ref_des.clone(),
                footprint_id: c.footprint_id.clone(),
                pos: (c.x, c.y),
                rotation_rad: c.theta,
                layer: c.layer.clone(),
                courtyard: c.courtyard.clone(),
                pads: pad_ids,
            },
            Owner::Component(ref_des),
            Stage::Place,
            CommitState::Committed,
        );
    }
}

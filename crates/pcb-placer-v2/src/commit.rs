use pcb_world::{
    ids::PadId,
    object::{PadShape, WorldObject},
    CommitState, Owner, SpatialWorld, Stage,
};

use crate::PlaceState;

pub fn commit_to_world(state: &PlaceState, world: &mut SpatialWorld) {
    for c in &state.components {
        let ref_des = c.ref_des.clone();
        // Pads first, so we can collect PadIds for the Component object.
        let mut pad_ids: Vec<PadId> = Vec::new();
        for off in &c.pad_offsets {
            let pad_id = PadId {
                component: ref_des.clone(),
                pad_name: off.name.clone(),
            };
            world.insert(
                WorldObject::Pad {
                    component: ref_des.clone(),
                    name: off.name.clone(),
                    net: None,
                    layer_set: vec![c.layer.clone()],
                    shape: PadShape::Round { d: 0.25 }, // Phase 1 stub: real shapes come from footprint info
                    plane_drop_layer: None,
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

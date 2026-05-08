use pcb_world::{CommitState, NetId, ObjectId, Owner, PadShape, RefDes, Stage};

#[test]
fn ids_are_distinct_and_orderable() {
    let a = ObjectId::from_raw(1);
    let b = ObjectId::from_raw(2);
    assert_ne!(a, b);
    assert!(a < b);
}

#[test]
fn net_id_round_trips_string() {
    let n = NetId::from_str("/hdmi/AVDD12_FILT");
    assert_eq!(n.as_str(), "/hdmi/AVDD12_FILT");
}

#[test]
fn ref_des_is_string_typed() {
    let r = RefDes::from_str("U5");
    assert_eq!(r.as_str(), "U5");
}

#[test]
fn meta_enums_serialize() {
    assert_eq!(format!("{:?}", CommitState::Provisional), "Provisional");
    assert_eq!(format!("{:?}", Owner::Stage(Stage::Place)), "Stage(Place)");
}

use pcb_world::WorldObject;

#[test]
fn world_object_component_round_trip() {
    let obj = WorldObject::Component {
        ref_des: pcb_world::RefDes::from_str("U5"),
        footprint_id: "BGA-100-0.5mm".to_string(),
        pos: (10.0, 20.0),
        rotation_rad: 0.0,
        layer: "F.Cu".to_string(),
        courtyard: vec![(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0)],
        pads: vec![],
    };
    let s = serde_json::to_string(&obj).unwrap();
    let back: WorldObject = serde_json::from_str(&s).unwrap();
    assert_eq!(obj, back);
}

#[test]
fn world_object_via_round_trip() {
    let obj = WorldObject::Via {
        net: pcb_world::NetId::from_str("/hdmi/CEC"),
        span: ("F.Cu".to_string(), "B.Cu".to_string()),
        pos: (1.5, 2.5),
        padstack_id: "v0.45_d0.25".to_string(),
        drilled_pad: None,
    };
    let s = serde_json::to_string(&obj).unwrap();
    let back: WorldObject = serde_json::from_str(&s).unwrap();
    assert_eq!(obj, back);
}

#[test]
fn world_object_board_edge_polygon() {
    use geo_types::{Coord, LineString, Polygon};
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    let poly = Polygon::new(outer, vec![]);
    let obj = WorldObject::BoardEdge { polygon: poly };
    let s = serde_json::to_string(&obj).unwrap();
    let _back: WorldObject = serde_json::from_str(&s).unwrap();
}

use pcb_world::SpatialWorld;

#[test]
fn arena_insert_and_get() {
    let mut world = SpatialWorld::new();
    let id = world.insert(
        WorldObject::Via {
            net: pcb_world::NetId::from_str("VCC"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (0.0, 0.0),
            padstack_id: "v".to_string(),
            drilled_pad: None,
        },
        pcb_world::Owner::Stage(Stage::DetailedRoute),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let obj = world.get(id).expect("inserted");
    assert!(matches!(obj.object, WorldObject::Via { .. }));
    assert_eq!(obj.commit, CommitState::Committed);
}

#[test]
fn arena_iter_is_sorted_by_id() {
    let mut world = SpatialWorld::new();
    let ids: Vec<_> = (0..10)
        .map(|i| {
            world.insert(
                WorldObject::Via {
                    net: pcb_world::NetId::from_str(&format!("N{i}")),
                    span: ("F.Cu".to_string(), "B.Cu".to_string()),
                    pos: (i as f64, 0.0),
                    padstack_id: "v".to_string(),
                    drilled_pad: None,
                },
                pcb_world::Owner::Stage(Stage::DetailedRoute),
                Stage::DetailedRoute,
                CommitState::Provisional,
            )
        })
        .collect();
    let observed: Vec<_> = world.iter().map(|(id, _)| id).collect();
    assert_eq!(observed, ids);
}

#[test]
fn remove_where_drops_matching_entries_in_single_pass() {
    let mut world = SpatialWorld::new();
    for i in 0..100 {
        world.insert(
            WorldObject::Pad {
                component: RefDes::from_str(&format!("U{i}")),
                name: "1".to_string(),
                net: Some(NetId::from_str(&format!("/N{i}"))),
                layer_set: vec!["F.Cu".to_string()],
                shape: PadShape::Round { d: 0.25 },
                offset: (0.0, 0.0),
                plane_drop_layer: None,
            },
            Owner::Stage(if i % 2 == 0 { Stage::Place } else { Stage::Escape }),
            if i % 2 == 0 { Stage::Place } else { Stage::Escape },
            CommitState::Committed,
        );
    }
    assert_eq!(world.len(), 100);

    let removed = world.remove_where(|_, e| matches!(e.source, Stage::Escape));
    assert_eq!(removed, 50);
    assert_eq!(world.len(), 50);
    // Survivors are all Place-source.
    for (_, e) in world.iter() {
        assert!(matches!(e.source, Stage::Place));
    }
}

use geo_types::{Coord, LineString, Polygon};
use pcb_engine::kicad_export::export_to_kicad_pcb;
use pcb_world::{
    CommitState, Owner, RefDes, SpatialWorld, Stage, WorldObject, NetId,
};

#[test]
fn export_emits_outline_components_and_layers() {
    let mut world = SpatialWorld::new();
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));
    world.insert(
        WorldObject::Component {
            ref_des: RefDes::from_str("U1"),
            footprint_id: "Test:R0402".to_string(),
            pos: (10.0, 20.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(RefDes::from_str("U1")),
        Stage::Place,
        CommitState::Committed,
    );

    let pcb = export_to_kicad_pcb(&world);
    assert!(pcb.contains("(kicad_pcb"));
    assert!(pcb.contains("(footprint"));
    assert!(pcb.contains("U1"));
    assert!(pcb.contains("Edge.Cuts") || pcb.contains("(gr_line") || pcb.contains("(gr_poly"));
}

#[test]
fn export_emits_vias() {
    use pcb_world::Stage;

    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/A"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (5.0, 7.5),
            padstack_id: "v0.45_d0.25".to_string(),
            drilled_pad: None,
        },
        Owner::Stage(Stage::Escape),
        Stage::Escape,
        CommitState::Committed,
    );
    let pcb = export_to_kicad_pcb(&world);
    assert!(pcb.contains("(via "), "expected (via line; got:\n{pcb}");
    assert!(pcb.contains("5"), "expected via x coord");
    assert!(pcb.contains("7.5"), "expected via y coord");
}

#[test]
fn export_emits_vias_when_world_has_them() {
    let mut world = SpatialWorld::new();
    // Outline + one via
    let outer = LineString(vec![
        Coord { x: 0.0, y: 0.0 },
        Coord { x: 100.0, y: 0.0 },
        Coord { x: 100.0, y: 80.0 },
        Coord { x: 0.0, y: 80.0 },
        Coord { x: 0.0, y: 0.0 },
    ]);
    world.set_board_edge(Polygon::new(outer, vec![]));
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/N"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (50.0, 40.0),
            padstack_id: "v0.45_d0.25".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("/N")),
        Stage::Escape,
        CommitState::Committed,
    );
    let pcb = export_to_kicad_pcb(&world);
    assert!(
        pcb.contains("(via (at 50") || pcb.contains("(via (at 50.0"),
        "expected via at x=50; got:\n{pcb}"
    );
    assert!(
        pcb.contains("\"F.Cu\"") && pcb.contains("\"B.Cu\""),
        "expected via layers F.Cu and B.Cu; got:\n{pcb}"
    );
}

#[test]
fn export_emits_microvia_size_for_microvia_padstack() {
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/N"),
            span: ("F.Cu".to_string(), "In1.Cu".to_string()),
            pos: (1.0, 1.0),
            padstack_id: "microvia_v0.30_d0.20".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("/N")),
        Stage::Escape,
        CommitState::Committed,
    );
    let pcb = export_to_kicad_pcb(&world);
    assert!(
        pcb.contains("0.3") || pcb.contains("0.30"),
        "expected microvia size 0.30; got:\n{pcb}"
    );
}

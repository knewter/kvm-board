use geo_types::{Coord, LineString, Polygon};
use pcb_engine::kicad_export::export_to_kicad_pcb;
use pcb_world::{
    CommitState, Owner, RefDes, SpatialWorld, Stage, WorldObject, NetId, PadShape,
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
    // The padstack_id schema is `v{pad}_d{drill}` set by the escape stage's
    // catalog lookup. A 0.23mm BGA microvia should round-trip through the
    // exporter as a 0.23 / 0.10 via in the .kicad_pcb output.
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/N"),
            span: ("F.Cu".to_string(), "In1.Cu".to_string()),
            pos: (1.0, 1.0),
            padstack_id: "v0.23_d0.10".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("/N")),
        Stage::Escape,
        CommitState::Committed,
    );
    let pcb = export_to_kicad_pcb(&world);
    assert!(
        pcb.contains("(size 0.23)") && pcb.contains("(drill 0.1)"),
        "expected microvia size 0.23 / drill 0.10; got:\n{pcb}"
    );
    // Span F.Cu↔In1.Cu with drill ≤ 0.15 must be tagged `micro` so kicad-cli
    // checks against min_uvia_diameter rather than min_via_diameter.
    assert!(
        pcb.contains("(via micro "),
        "expected `(via micro ` keyword on F.Cu↔In1.Cu microvia; got:\n{pcb}"
    );
}

#[test]
fn export_tags_thru_via_as_bare_via() {
    // Full F.Cu↔B.Cu span with default thru-via drill (≥0.18) gets bare
    // `(via ` (KiCad's thru-via keyword).
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/N"),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (5.0, 5.0),
            padstack_id: "v0.45_d0.20".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("/N")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let pcb = export_to_kicad_pcb(&world);
    assert!(
        pcb.contains("(via (at 5 5)"),
        "expected bare `(via ` for F→B thru-via; got:\n{pcb}"
    );
    assert!(
        !pcb.contains("(via micro "),
        "thru-via must NOT be tagged micro; got:\n{pcb}"
    );
    assert!(
        !pcb.contains("(via blind "),
        "thru-via must NOT be tagged blind; got:\n{pcb}"
    );
}

#[test]
fn export_skips_global_route_tracks() {
    // Phase 3 GlobalRoute writes 1mm-gcell tracks as routing intent.
    // These must NOT be exported to the .kicad_pcb because kicad-cli
    // would flag overlapping power-net global routes as tracks_crossing.
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("/A"),
            layer: "F.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (1.0, 0.0)],
            width: 0.15,
        },
        Owner::Net(NetId::from_str("/A")),
        Stage::GlobalRoute,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Track {
            net: NetId::from_str("/B"),
            layer: "F.Cu".to_string(),
            polyline: vec![(5.0, 0.0), (6.0, 0.0)],
            width: 0.15,
        },
        Owner::Net(NetId::from_str("/B")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );

    let pcb = export_to_kicad_pcb(&world);
    // The DetailedRoute track is at x=5 — must be in the export.
    assert!(
        pcb.contains("(start 5 0)") || pcb.contains("(start 5.0 0.0)"),
        "DetailedRoute track must be exported; got:\n{pcb}"
    );
    // The GlobalRoute track is at x=0..1 — must NOT be in the export.
    assert!(
        !pcb.contains("(start 0 0)") && !pcb.contains("(start 0.0 0.0)"),
        "GlobalRoute track must NOT be exported; got:\n{pcb}"
    );
}

#[test]
fn export_tags_partial_span_as_blind_via() {
    // Span In1.Cu↔B.Cu (skipping plane layers) — partial span, not adjacent
    // signal layers. Must be `blind`, not `micro` (KiCad reserves `micro`
    // for adjacent-layer laser-drilled vias).
    let mut world = SpatialWorld::new();
    world.insert(
        WorldObject::Via {
            net: NetId::from_str("/N"),
            span: ("In1.Cu".to_string(), "B.Cu".to_string()),
            pos: (3.0, 3.0),
            padstack_id: "v0.25_d0.15".to_string(),
            drilled_pad: None,
        },
        Owner::Net(NetId::from_str("/N")),
        Stage::DetailedRoute,
        CommitState::Committed,
    );
    let pcb = export_to_kicad_pcb(&world);
    assert!(
        pcb.contains("(via blind "),
        "expected `(via blind ` for In1↔B partial-span via; got:\n{pcb}"
    );
}

#[test]
fn export_emits_net_declarations() {
    let mut world = SpatialWorld::new();
    let comp = RefDes::from_str("U1");
    world.insert(
        WorldObject::Component {
            ref_des: comp.clone(),
            footprint_id: "test:R0402".to_string(),
            pos: (10.0, 10.0),
            rotation_rad: 0.0,
            layer: "F.Cu".to_string(),
            courtyard: vec![],
            pads: vec![],
        },
        Owner::Component(comp.clone()),
        Stage::Place,
        CommitState::Committed,
    );
    world.insert(
        WorldObject::Pad {
            component: comp.clone(),
            name: "P1".to_string(),
            net: Some(NetId::from_str("/MYVDD")),
            layer_set: vec!["F.Cu".to_string()],
            shape: PadShape::Round { d: 0.25 },
            offset: (0.5, 0.0),
            plane_drop_layer: None,
        },
        Owner::Component(comp),
        Stage::Place,
        CommitState::Committed,
    );

    let pcb = export_to_kicad_pcb(&world);
    // Net 0 (blank) must always be present
    assert!(pcb.contains("(net 0 \"\")"), "expected (net 0 \"\"); got:\n{pcb}");
    // /MYVDD should get net id 1 (only non-blank net)
    assert!(pcb.contains("(net 1 \"/MYVDD\")"), "expected (net 1 \"/MYVDD\"); got:\n{pcb}");
}

#[test]
fn export_emits_segment_with_net() {
    let mut world = SpatialWorld::new();
    let net = NetId::from_str("/SIGNET");
    world.insert(
        WorldObject::Track {
            net: net.clone(),
            layer: "F.Cu".to_string(),
            polyline: vec![(0.0, 0.0), (5.0, 5.0)],
            width: 0.1,
        },
        Owner::Net(net),
        Stage::DetailedRoute,
        CommitState::Committed,
    );

    let pcb = export_to_kicad_pcb(&world);
    assert!(pcb.contains("(segment"), "expected (segment; got:\n{pcb}");
    assert!(pcb.contains("(net 1)"), "expected (net 1) on segment; got:\n{pcb}");
    assert!(pcb.contains("(net 1 \"/SIGNET\")"), "expected net declaration; got:\n{pcb}");
}

#[test]
fn export_emits_via_with_net() {
    let mut world = SpatialWorld::new();
    let net = NetId::from_str("/VNET");
    world.insert(
        WorldObject::Via {
            net: net.clone(),
            span: ("F.Cu".to_string(), "B.Cu".to_string()),
            pos: (3.0, 4.0),
            padstack_id: "v0.45_d0.25".to_string(),
            drilled_pad: None,
        },
        Owner::Net(net),
        Stage::DetailedRoute,
        CommitState::Committed,
    );

    let pcb = export_to_kicad_pcb(&world);
    assert!(pcb.contains("(via"), "expected (via; got:\n{pcb}");
    assert!(pcb.contains("(net 1)"), "expected (net 1) on via; got:\n{pcb}");
}

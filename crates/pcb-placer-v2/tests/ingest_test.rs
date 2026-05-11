use designgraph::DesignGraph;
use pcb_placer_v2::{ingest_designgraph, PlaceState, SyntheticFootprintDb};
use pcb_world::{NetId, RefDes};

fn minimal_designgraph() -> DesignGraph {
    // Build a minimal DesignGraph by hand: 2 components, 1 net joining their first pads.
    use designgraph::model::{Board, Component};
    use indexmap::IndexMap;

    let mut dg = DesignGraph {
        board: Board::default(),
        components: Vec::new(),
        nets: Vec::new(),
        constraints: None,
        placement: None,
        routing: None,
        violations: Vec::new(),
        routing_constraints: None,
    };

    let mut pins_u1 = IndexMap::new();
    pins_u1.insert("1".to_string(), "/VCC".to_string());
    pins_u1.insert("2".to_string(), "/SIG".to_string());
    pins_u1.insert("3".to_string(), "/SIG".to_string());
    pins_u1.insert("4".to_string(), "/GND".to_string());

    dg.components.push(Component {
        ref_: "U1".to_string(),
        value: "TEST".to_string(),
        footprint: "test:QFN-4".to_string(),
        mpn: None,
        model: None,
        subcircuit: None,
        pins: pins_u1,
        swappable_pad_groups: vec![],
    });

    let mut pins_u2 = IndexMap::new();
    pins_u2.insert("1".to_string(), "/VCC".to_string());
    pins_u2.insert("2".to_string(), "/SIG".to_string());
    pins_u2.insert("3".to_string(), "/SIG".to_string());
    pins_u2.insert("4".to_string(), "/GND".to_string());

    dg.components.push(Component {
        ref_: "U2".to_string(),
        value: "TEST".to_string(),
        footprint: "test:QFN-4".to_string(),
        mpn: None,
        model: None,
        subcircuit: None,
        pins: pins_u2,
        swappable_pad_groups: vec![],
    });
    dg
}

#[test]
fn ingest_produces_components_and_nets() {
    let dg = minimal_designgraph();
    let fp = SyntheticFootprintDb::with_fixtures();
    let state: PlaceState = ingest_designgraph(&dg, &fp).expect("ingest");

    assert_eq!(state.components.len(), 2);
    assert_eq!(state.components[0].ref_des, RefDes::from_str("U1"));
    assert_eq!(state.components[0].pad_offsets.len(), 4);

    // Three nets (/SIG with 4 pins, /VCC with 2 pins, /GND with 2 pins → 3 nets total).
    assert_eq!(state.nets.len(), 3);
    let sig_net = state
        .nets
        .iter()
        .find(|(n, _)| n == &NetId::from_str("/SIG"))
        .unwrap();
    assert_eq!(sig_net.1.len(), 4);
}

#[test]
fn ingest_errors_when_footprint_missing() {
    let mut dg = minimal_designgraph();
    dg.components[0].footprint = "nonexistent:UNKNOWN".to_string();
    let fp = SyntheticFootprintDb::with_fixtures();
    assert!(ingest_designgraph(&dg, &fp).is_err());
}

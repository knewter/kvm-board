use pcb_world::{CommitState, NetId, ObjectId, Owner, RefDes, Stage};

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

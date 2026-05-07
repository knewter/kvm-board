use pcb_placer_v2::{FootprintDatabase, FootprintInfo, SyntheticFootprintDb};

#[test]
fn synthetic_db_returns_known_footprints() {
    let db = SyntheticFootprintDb::with_fixtures();
    let info = db.lookup("test:QFN-4").expect("known fixture");
    assert_eq!(info.pad_offsets.len(), 4);
    assert!(info.courtyard.len() >= 4);
}

#[test]
fn synthetic_db_returns_none_for_unknown() {
    let db = SyntheticFootprintDb::with_fixtures();
    assert!(db.lookup("nonexistent:foo").is_none());
}

#[test]
fn synthetic_db_can_register_custom() {
    use pcb_placer_v2::PadOffset;
    let mut db = SyntheticFootprintDb::new();
    db.register(
        "custom:R0402".to_string(),
        FootprintInfo {
            pad_offsets: vec![
                PadOffset { name: "1".to_string(), dx: -0.5, dy: 0.0 },
                PadOffset { name: "2".to_string(), dx: 0.5, dy: 0.0 },
            ],
            courtyard: vec![(-0.6, -0.3), (0.6, -0.3), (0.6, 0.3), (-0.6, 0.3)],
        },
    );
    let info = db.lookup("custom:R0402").unwrap();
    assert_eq!(info.pad_offsets.len(), 2);
}

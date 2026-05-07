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

#[test]
fn kicad_mod_parser_extracts_pad_offsets() {
    use pcb_placer_v2::KicadModFootprintDb;
    use std::io::Write;

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("Test.pretty/QFN-4.kicad_mod");
    std::fs::create_dir_all(path.parent().unwrap()).unwrap();
    let mut f = std::fs::File::create(&path).unwrap();
    write!(
        f,
        "(footprint \"QFN-4\" (layer \"F.Cu\")
  (pad \"1\" smd rect (at -1.0 -1.0) (size 0.4 0.4) (layers \"F.Cu\"))
  (pad \"2\" smd rect (at 1.0 -1.0) (size 0.4 0.4) (layers \"F.Cu\"))
  (pad \"3\" smd rect (at 1.0 1.0) (size 0.4 0.4) (layers \"F.Cu\"))
  (pad \"4\" smd rect (at -1.0 1.0) (size 0.4 0.4) (layers \"F.Cu\"))
  (fp_line (start -1.5 -1.5) (end 1.5 -1.5) (layer \"F.CrtYd\"))
  (fp_line (start 1.5 -1.5) (end 1.5 1.5) (layer \"F.CrtYd\"))
  (fp_line (start 1.5 1.5) (end -1.5 1.5) (layer \"F.CrtYd\"))
  (fp_line (start -1.5 1.5) (end -1.5 -1.5) (layer \"F.CrtYd\"))
)"
    ).unwrap();

    let db = KicadModFootprintDb::from_pretty_dirs(&[dir.path().join("Test.pretty")]).unwrap();
    let info = db.lookup("Test:QFN-4").expect("loaded");
    assert_eq!(info.pad_offsets.len(), 4);
    assert!(info.pad_offsets.iter().any(|p| p.name == "1" && p.dx == -1.0 && p.dy == -1.0));
    assert!(info.courtyard.len() >= 4);
}

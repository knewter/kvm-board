//! Phase 4.10.D.1 — Component.swappable_pad_groups round-trip.

use designgraph::model::Component;

#[test]
fn component_deserializes_swappable_pad_groups_from_toml() {
    let toml_str = r#"
        ref = "U5"
        value = "TC358743XBG"
        footprint = "Package_BGA:csBGA-64"
        swappable_pad_groups = [["D1", "D2"], ["E1", "E2"], ["F1", "F2"]]

        [pins]
        A1 = "GND"
    "#;
    let c: Component = toml::from_str(toml_str).expect("parse");
    assert_eq!(c.swappable_pad_groups.len(), 3);
    assert_eq!(
        c.swappable_pad_groups[0],
        vec!["D1".to_string(), "D2".to_string()]
    );
}

#[test]
fn component_defaults_swappable_pad_groups_to_empty_when_absent() {
    let toml_str = r#"
        ref = "R1"
        value = "10k"
        footprint = "Resistor_SMD:R_0402"

        [pins]
        "1" = "VCC"
        "2" = "GND"
    "#;
    let c: Component = toml::from_str(toml_str).expect("parse");
    assert!(c.swappable_pad_groups.is_empty());
}

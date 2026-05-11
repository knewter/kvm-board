//! Phase 4.10.D.1 — Component.swappable_pad_groups round-trip.

use designgraph::model::Component;
use designgraph::toml_parser::resolve::resolve_subcircuit;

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

/// Round-trip via the *full* loader path: subcircuit TOML →
/// `ComponentDef` → `resolve_components` → `Component`. This covers
/// the production code path, not just the bare `Component` Deserialize
/// impl. Without this, a regression in `resolve_components` (e.g.
/// forgetting to clone `swappable_pad_groups`) would slip through.
#[test]
fn subcircuit_componentdef_resolves_into_component_with_swappable_pad_groups() {
    let subcircuit_toml = r#"
[subcircuit]
name = "video_bridge"

[ports]

[[component]]
ref = "U5"
value = "TC358743XBG"
footprint = "Package_BGA:csBGA-64"
swappable_pad_groups = [["D1", "D2"], ["E1", "E2"]]

[component.pins]
A1 = "GND"
"#;
    let tmp = tempfile::tempdir().expect("tempdir");
    let path = tmp.path().join("video_bridge.toml");
    std::fs::write(&path, subcircuit_toml).expect("write");

    let resolved = resolve_subcircuit(tmp.path(), "vb", "video_bridge.toml")
        .expect("resolve_subcircuit");
    assert_eq!(resolved.components.len(), 1);
    let c = &resolved.components[0];
    assert_eq!(c.ref_, "vb.U5", "ref_ should be alias-prefixed");
    assert_eq!(c.swappable_pad_groups.len(), 2);
    assert_eq!(
        c.swappable_pad_groups[0],
        vec!["D1".to_string(), "D2".to_string()]
    );
    assert_eq!(
        c.swappable_pad_groups[1],
        vec!["E1".to_string(), "E2".to_string()]
    );
}

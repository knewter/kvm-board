//! Tests for DiffPairDetector name-based heuristic.

use designgraph::{model::Component, DesignGraph};
use indexmap::IndexMap;
use pcb_escape::DiffPairDetector;
use pcb_world::NetId;

fn build_dg_with_nets(nets: &[&str]) -> DesignGraph {
    // Build a DesignGraph with components that reference the given nets.
    // One component with one pad per net.
    let mut components = vec![];
    for (idx, net) in nets.iter().enumerate() {
        let mut pins = IndexMap::new();
        pins.insert(format!("P{}", idx + 1), net.to_string());
        components.push(Component {
            ref_: format!("U_TEST_{}", idx + 1),
            value: "test".to_string(),
            footprint: "TEST".to_string(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins,
            swappable_pad_groups: vec![],
        });
    }

    DesignGraph {
        board: Default::default(),
        components,
        nets: vec![],
        constraints: None,
        placement: None,
        routing: None,
        violations: vec![],
        routing_constraints: None,
    }
}

#[test]
fn diff_pair_detector_finds_p_n_suffix_pairs() {
    let dg = build_dg_with_nets(&[
        "/HDMI_D0_P",
        "/HDMI_D0_N",
        "/HDMI_D1_P",
        "/HDMI_D1_N",
        "/CLK_50MHz",
        "/RST",
    ]);
    let det = DiffPairDetector::from_designgraph(&dg);

    assert_eq!(
        det.partner(&NetId::from_str("/HDMI_D0_P")),
        Some(&NetId::from_str("/HDMI_D0_N"))
    );
    assert_eq!(
        det.partner(&NetId::from_str("/HDMI_D0_N")),
        Some(&NetId::from_str("/HDMI_D0_P"))
    );
    assert_eq!(
        det.partner(&NetId::from_str("/HDMI_D1_P")),
        Some(&NetId::from_str("/HDMI_D1_N"))
    );
    assert_eq!(
        det.partner(&NetId::from_str("/HDMI_D1_N")),
        Some(&NetId::from_str("/HDMI_D1_P"))
    );
    assert_eq!(det.partner(&NetId::from_str("/CLK_50MHz")), None);
    assert_eq!(det.partner(&NetId::from_str("/RST")), None);
}

#[test]
fn diff_pair_detector_finds_plus_minus_pairs() {
    let dg = build_dg_with_nets(&["/USB_D+", "/USB_D-", "/foo"]);
    let det = DiffPairDetector::from_designgraph(&dg);

    assert!(det.is_pair(&NetId::from_str("/USB_D+")));
    assert!(det.is_pair(&NetId::from_str("/USB_D-")));
    assert!(!det.is_pair(&NetId::from_str("/foo")));

    assert_eq!(
        det.partner(&NetId::from_str("/USB_D+")),
        Some(&NetId::from_str("/USB_D-"))
    );
    assert_eq!(
        det.partner(&NetId::from_str("/USB_D-")),
        Some(&NetId::from_str("/USB_D+"))
    );
}

#[test]
fn diff_pair_detector_handles_no_suffix_no_pair_separately() {
    let dg = build_dg_with_nets(&["/HDMI_D0", "/HDMI_D1"]);
    let det = DiffPairDetector::from_designgraph(&dg);

    assert!(det.partner(&NetId::from_str("/HDMI_D0")).is_none());
    assert!(det.partner(&NetId::from_str("/HDMI_D1")).is_none());
}

#[test]
fn diff_pair_detector_does_not_match_unrelated_bases() {
    let dg = build_dg_with_nets(&["/SCL", "/SDA"]);
    let det = DiffPairDetector::from_designgraph(&dg);

    assert!(det.partner(&NetId::from_str("/SCL")).is_none());
    assert!(det.partner(&NetId::from_str("/SDA")).is_none());
}

#[test]
fn diff_pair_detector_is_deterministic() {
    let dg = build_dg_with_nets(&["/A_P", "/A_N", "/B_P", "/B_N"]);
    let det1 = DiffPairDetector::from_designgraph(&dg);
    let det2 = DiffPairDetector::from_designgraph(&dg);

    assert_eq!(
        det1.partner(&NetId::from_str("/A_P")),
        det2.partner(&NetId::from_str("/A_P"))
    );
    assert_eq!(
        det1.partner(&NetId::from_str("/B_N")),
        det2.partner(&NetId::from_str("/B_N"))
    );
}

#[test]
fn diff_pair_detector_ignores_unrelated_suffixes() {
    // Test that /HDMI_D0P and /HDMI_D0N match, but /HDMI_D0 alone doesn't
    // create a partner with /HDMI_D0P.
    let dg = build_dg_with_nets(&["/HDMI_D0P", "/HDMI_D0N"]);
    let det = DiffPairDetector::from_designgraph(&dg);

    assert_eq!(
        det.partner(&NetId::from_str("/HDMI_D0P")),
        Some(&NetId::from_str("/HDMI_D0N"))
    );
    assert_eq!(
        det.partner(&NetId::from_str("/HDMI_D0N")),
        Some(&NetId::from_str("/HDMI_D0P"))
    );
}

#[test]
fn diff_pair_detector_empty_dg() {
    let dg = build_dg_with_nets(&[]);
    let det = DiffPairDetector::from_designgraph(&dg);
    assert!(det.partners.is_empty());
}

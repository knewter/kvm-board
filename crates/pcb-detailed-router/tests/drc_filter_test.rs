//! Phase 4.9.4: DrcFilter drops rounding-noise violations.

use pcb_detailed_router::drc::apply_drc_filter;
use pcb_pipeline::feedback::DrcResult;
use std::io::Write;

fn empty_drc(other: usize) -> DrcResult {
    DrcResult {
        shorts: 0,
        unconnected: 0,
        other_violations: other,
        failed_nets: vec![],
        failed_ref_pairs: vec![],
        failed_connections: vec![],
        shorting_items: vec![],
        violation_points: vec![],
    }
}

#[test]
fn drc_filter_drops_annular_width_within_tolerance() {
    // 50 annular_width violations on Via descriptions with actual within 0.02mm of min.
    let json = serde_json::json!({
        "violations": (0..50).map(|i| serde_json::json!({
            "type": "annular_width",
            "description": format!("Annular width (board setup constraints min annular width 0.1000 mm; actual 0.0850 mm), via {i}"),
            "items": [
                {"description": format!("Via [+5V] on F.Cu - B.Cu, idx {i}"),
                 "pos": {"x": i as f64, "y": 0.0}}
            ],
            "severity": "error"
        })).collect::<Vec<_>>(),
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = empty_drc(50);
    let filtered = apply_drc_filter(raw, tmp.path());

    assert_eq!(filtered.filtered_reasons.len(), 50, "all 50 should be filtered");
    assert_eq!(filtered.other_filtered(), 0, "none remain after filter");
}

#[test]
fn drc_filter_keeps_violations_outside_tolerance() {
    let json = serde_json::json!({
        "violations": [{
            "type": "annular_width",
            "description": "Annular width (board setup constraints min annular width 0.1000 mm; actual 0.0500 mm)",
            "items": [{"description": "Via [+5V] on F.Cu - B.Cu", "pos": {"x": 0, "y": 0}}],
            "severity": "error"
        }],
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = empty_drc(1);
    let filtered = apply_drc_filter(raw, tmp.path());

    assert_eq!(filtered.filtered_reasons.len(), 0);
    assert_eq!(filtered.other_filtered(), 1);
}

#[test]
fn drc_filter_drops_clearance_within_tolerance() {
    let json = serde_json::json!({
        "violations": [{
            "type": "clearance",
            "description": "Clearance (board setup constraints min clearance 0.1000 mm; actual 0.0950 mm)",
            "items": [{"description": "Track [+5V] on F.Cu", "pos": {"x": 0, "y": 0}}],
            "severity": "error"
        }],
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = empty_drc(1);
    let filtered = apply_drc_filter(raw, tmp.path());

    assert_eq!(filtered.filtered_reasons.len(), 1, "clearance within 0.01mm should drop");
    assert_eq!(filtered.other_filtered(), 0);
}

#[test]
fn drc_filter_bypassed_via_env_var() {
    // Cleanup: ensure the env var is unset for other tests
    std::env::set_var("PCB_ENGINE_DRC_FILTER_NOISE", "0");

    let json = serde_json::json!({
        "violations": [{
            "type": "annular_width",
            "description": "Annular width (board setup constraints min annular width 0.1000 mm; actual 0.0950 mm)",
            "items": [{"description": "Via [+5V] on F.Cu - B.Cu", "pos": {"x": 0, "y": 0}}],
            "severity": "error"
        }],
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = empty_drc(1);
    let filtered = apply_drc_filter(raw, tmp.path());

    assert_eq!(filtered.filtered_reasons.len(), 0, "filter must be bypassed when env=0");

    std::env::remove_var("PCB_ENGINE_DRC_FILTER_NOISE");
}

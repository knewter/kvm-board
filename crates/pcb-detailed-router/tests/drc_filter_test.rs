//! Phase 4.9.4: DrcFilter drops rounding-noise violations.

use pcb_detailed_router::drc::apply_drc_filter;
use pcb_pipeline::feedback::DrcResult;
use std::io::Write;
use std::sync::Mutex;

// All tests in this file share the env var PCB_ENGINE_DRC_FILTER_NOISE,
// which Rust integration tests run in parallel within one process. Serialize
// access so the bypass test doesn't leak its env=0 into the others.
static ENV_LOCK: Mutex<()> = Mutex::new(());

/// RAII guard that restores an env var to its previous value (or removes it)
/// when dropped. Ensures a panicking test cannot leave a modified env var
/// visible to concurrently-scheduled tests.
struct EnvGuard {
    key: &'static str,
    prev: Option<String>,
}

impl EnvGuard {
    fn set(key: &'static str, value: &str) -> Self {
        let prev = std::env::var(key).ok();
        std::env::set_var(key, value);
        Self { key, prev }
    }
}

impl Drop for EnvGuard {
    fn drop(&mut self) {
        match &self.prev {
            Some(v) => std::env::set_var(self.key, v),
            None => std::env::remove_var(self.key),
        }
    }
}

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
    let _g = ENV_LOCK.lock().unwrap();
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
    let _g = ENV_LOCK.lock().unwrap();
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
    let _g = ENV_LOCK.lock().unwrap();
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
    let _g = ENV_LOCK.lock().unwrap();
    let _env = EnvGuard::set("PCB_ENGINE_DRC_FILTER_NOISE", "0");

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
    // EnvGuard restores the env var (removes it) on drop — no manual cleanup needed.
}

#[test]
fn drc_filter_keeps_annular_width_on_non_router_items() {
    let _g = ENV_LOCK.lock().unwrap();
    // annular_width on a footprint pad (not router-emitted via) should NOT be filtered
    let json = serde_json::json!({
        "violations": [{
            "type": "annular_width",
            "description": "Annular width (board setup constraints min annular width 0.1000 mm; actual 0.0900 mm)",
            "items": [{
                "description": "Pad 1 [+5V] of footprint U7 on F.Cu",
                "pos": {"x": 0, "y": 0}
            }],
            "severity": "error"
        }],
        "unconnected_items": [],
    });
    let mut tmp = tempfile::NamedTempFile::new().unwrap();
    write!(tmp, "{}", json).unwrap();

    let raw = empty_drc(1);
    let filtered = apply_drc_filter(raw, tmp.path());

    // Even though actual=0.09 is within 0.02mm of rule=0.10, the item is a
    // Pad, not a Via — the filter must keep it for hint generation.
    assert_eq!(
        filtered.filtered_reasons.len(),
        0,
        "annular_width on pads (not vias) must not be filtered"
    );
    assert_eq!(filtered.other_filtered(), 1);
}

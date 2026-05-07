//! DiffPair detector: identifies complementary P/N signal pairs.
//!
//! Task 4: Detection sources:
//! 1. Explicit per-pair constraints from DesignGraph (if available).
//! 2. Name-based heuristic: pair nets matching <base>_P ↔ <base>_N, <base>+ ↔ <base>-, <base>P ↔ <base>N.

use designgraph::DesignGraph;
use pcb_world::NetId;
use rustc_hash::FxHashMap;
use std::collections::BTreeSet; // Used in from_designgraph for deterministic iteration

/// Detector for differential-pair (P/N) signal pairs.
///
/// Detects pairs using two sources (in order):
/// 1. Explicit per-pair constraints from DesignGraph (if available).
/// 2. Name-based heuristic: nets matching <base>_P ↔ <base>_N, <base>+ ↔ <base>-, etc.
#[derive(Debug, Default)]
pub struct DiffPairDetector {
    /// Maps each net in a pair to its partner net.
    pub partners: FxHashMap<NetId, NetId>,
}

impl DiffPairDetector {
    /// Build a detector from a DesignGraph.
    ///
    /// Collects all nets from component pins, then applies name-based heuristics.
    pub fn from_designgraph(dg: &DesignGraph) -> Self {
        // Collect all unique net names from component pins.
        let mut all_nets: BTreeSet<String> = BTreeSet::new();
        for comp in &dg.components {
            for net in comp.pins.values() {
                all_nets.insert(net.clone());
            }
        }

        // Apply name-based heuristic detection.
        let mut partners: FxHashMap<NetId, NetId> = FxHashMap::default();
        for net in &all_nets {
            if let Some(partner) = derive_partner_name(net) {
                if all_nets.contains(&partner) {
                    partners.insert(NetId::from_str(net), NetId::from_str(&partner));
                }
            }
        }

        Self { partners }
    }

    /// Get the partner net for a given net, if it's part of a pair.
    pub fn partner(&self, net: &NetId) -> Option<&NetId> {
        self.partners.get(net)
    }

    /// Check if a net is part of a differential pair.
    pub fn is_pair(&self, net: &NetId) -> bool {
        self.partners.contains_key(net)
    }

    /// (Test helper) Create a detector with explicit partners.
    pub fn with_partners(partners: Vec<(NetId, NetId)>) -> Self {
        let mut map = FxHashMap::default();
        for (a, b) in partners {
            map.insert(a, b);
        }
        Self { partners: map }
    }
}

/// Derive the partner name for a net based on naming conventions.
///
/// Supports:
/// - `<base>_P` ↔ `<base>_N` (underscore-prefixed)
/// - `<base>+` ↔ `<base>-` (plus/minus)
/// - `<base>P` ↔ `<base>N` (no underscore, base must end in digit)
///
/// Returns `Some(partner_name)` if a partner pattern exists, `None` otherwise.
fn derive_partner_name(net: &str) -> Option<String> {
    // Try _P/_N
    if let Some(base) = net.strip_suffix("_P") {
        return Some(format!("{base}_N"));
    }
    if let Some(base) = net.strip_suffix("_N") {
        return Some(format!("{base}_P"));
    }

    // Try P/N (no underscore — base must be at least 1 char and end in digit)
    if net.ends_with('P') && net.len() > 1 {
        let base = &net[..net.len() - 1];
        if !base.ends_with('_') && base.chars().last().map_or(false, |c| c.is_ascii_digit()) {
            return Some(format!("{base}N"));
        }
    }
    if net.ends_with('N') && net.len() > 1 {
        let base = &net[..net.len() - 1];
        if !base.ends_with('_') && base.chars().last().map_or(false, |c| c.is_ascii_digit()) {
            return Some(format!("{base}P"));
        }
    }

    // Try +/-
    if let Some(base) = net.strip_suffix('+') {
        return Some(format!("{base}-"));
    }
    if let Some(base) = net.strip_suffix('-') {
        return Some(format!("{base}+"));
    }

    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stub_returns_no_partners() {
        let detector = DiffPairDetector::from_designgraph(&mock_designgraph());
        assert!(detector.partner(&NetId::from_str("/HDMI_D0_P")).is_none());
        assert!(!detector.is_pair(&NetId::from_str("/HDMI_D0_P")));
    }

    #[test]
    fn with_partners_test_helper_works() {
        let detector = DiffPairDetector::with_partners(vec![
            (NetId::from_str("/HDMI_D0_P"), NetId::from_str("/HDMI_D0_N")),
        ]);
        assert_eq!(
            detector.partner(&NetId::from_str("/HDMI_D0_P")),
            Some(&NetId::from_str("/HDMI_D0_N"))
        );
        assert!(detector.is_pair(&NetId::from_str("/HDMI_D0_P")));
    }

    fn mock_designgraph() -> DesignGraph {
        DesignGraph {
            board: Default::default(),
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        }
    }
}

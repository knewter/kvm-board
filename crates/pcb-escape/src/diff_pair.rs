//! DiffPair detector: identifies complementary P/N signal pairs.
//!
//! Task 4 populates real detection logic (explicit constraints + name heuristics).
//! Task 3 provides a stub that returns empty partners.

use designgraph::DesignGraph;
use pcb_world::NetId;
use rustc_hash::FxHashMap;

/// Detector for differential-pair (P/N) signal pairs.
///
/// Task 3: stub implementation returns no partners.
/// Task 4: will populate from designgraph constraints + name heuristics.
#[derive(Debug, Default)]
pub struct DiffPairDetector {
    /// Maps each net in a pair to its partner net.
    pub partners: FxHashMap<NetId, NetId>,
}

impl DiffPairDetector {
    /// Build a detector from a DesignGraph.
    ///
    /// Task 3: empty stub.
    /// Task 4: will extract explicit constraints and apply name heuristics.
    pub fn from_designgraph(_dg: &DesignGraph) -> Self {
        Self::default()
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

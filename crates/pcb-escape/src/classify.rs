//! Pad classification for escape prioritization.
//!
//! Classifies each pad by its electrical role: plane-backed, diff-pair, signal, power, no-connect.
//! Escape priority ordering: PlaneBacked > DiffPair > Signal > PowerNonPlane > NoConnect.

use designgraph::DesignGraph;
use pcb_world::{
    ids::PadId,
    object::{Layer, WorldObject},
    NetId, SpatialWorld,
};
use rustc_hash::{FxHashMap, FxHashSet};
use std::marker::PhantomData;

use crate::diff_pair::DiffPairDetector;

/// Classification of a pad's electrical role for escape routing.
#[derive(Debug, Clone, PartialEq)]
pub enum PadClass {
    /// Pad's net is backed by an internal plane layer (GND, +3V3, etc).
    PlaneBacked { plane_layer: Layer },
    /// Pad's net is part of a differential pair (HDMI_D0_P ↔ HDMI_D0_N).
    DiffPair { partner_net: NetId },
    /// Regular signal net.
    Signal,
    /// Power net without a matching plane layer (rare; uses dogbone escape).
    PowerNonPlane,
    /// No net assigned or mounting hole.
    NoConnect,
}

/// Classifier that determines a pad's escape role based on designgraph stackup
/// and diff-pair detection.
pub struct PadClassifier<'a> {
    /// Map of net → plane layer (built from designgraph stackup entries like "In2.Cu:GND").
    plane_nets: FxHashMap<NetId, Layer>,
    /// Power-class nets without a matching plane layer.
    power_non_plane: FxHashSet<NetId>,
    /// Diff-pair partner lookup.
    diff_pairs: &'a DiffPairDetector,
    _phantom: PhantomData<&'a ()>,
}

impl<'a> PadClassifier<'a> {
    /// Create a classifier from a DesignGraph and diff-pair detector.
    pub fn new(dg: &'a DesignGraph, diff_pairs: &'a DiffPairDetector) -> Self {
        // Build plane_nets from stackup entries like "In2.Cu:GND".
        let mut plane_nets = FxHashMap::default();
        if let Some(stackup) = &dg.board.stackup {
            for entry in stackup {
                if let Some((layer_name, plane_net_name)) = entry.split_once(':') {
                    // Stackup uses bare names ("GND"), but designgraph nets use slash-prefixed ("/GND").
                    // Map both forms.
                    let bare_net = NetId::from_str(plane_net_name);
                    let slash_net = NetId::from_str(&format!("/{}", plane_net_name));

                    plane_nets.insert(bare_net, layer_name.to_string());
                    plane_nets.insert(slash_net, layer_name.to_string());
                }
            }
        }

        // Build power_non_plane from nets with class "power" that don't have a plane.
        // Phase 2 stub: empty. Task 3 doesn't iterate net_classes yet (that's a future refinement).
        let power_non_plane = FxHashSet::default();

        Self {
            plane_nets,
            power_non_plane,
            diff_pairs,
            _phantom: PhantomData,
        }
    }

    /// Classify a pad given its ID and the spatial world.
    ///
    /// Returns the pad's role (plane-backed, diff-pair, signal, etc).
    pub fn classify(&self, world: &SpatialWorld, pad_id: &PadId) -> PadClass {
        // Find the pad's net by searching the world.
        let pad_net = world
            .iter()
            .find_map(|(_, entry)| {
                if let WorldObject::Pad { component, name, net, .. } = &entry.object {
                    if component == &pad_id.component && name == &pad_id.pad_name {
                        return Some(net.clone());
                    }
                }
                None
            });

        // Match on the net.
        match pad_net {
            None => PadClass::NoConnect,
            Some(None) => PadClass::NoConnect,
            Some(Some(net)) => {
                // Check plane-backed first (highest priority).
                if let Some(plane_layer) = self.plane_nets.get(&net) {
                    return PadClass::PlaneBacked {
                        plane_layer: plane_layer.clone(),
                    };
                }

                // Check diff-pair next.
                if let Some(partner) = self.diff_pairs.partner(&net) {
                    return PadClass::DiffPair {
                        partner_net: partner.clone(),
                    };
                }

                // Check power non-plane.
                if self.power_non_plane.contains(&net) {
                    return PadClass::PowerNonPlane;
                }

                // Default to signal.
                PadClass::Signal
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pcb_world::{
        ids::RefDes,
        meta::{CommitState, Owner, Stage},
        object::{PadShape, WorldObject},
    };

    fn make_world_with_pads(
        pads: Vec<(RefDes, String, Option<NetId>, Vec<String>)>,
    ) -> SpatialWorld {
        let mut world = SpatialWorld::new();
        for (component, name, net, layers) in pads {
            let obj = WorldObject::Pad {
                component,
                name,
                net,
                layer_set: layers,
                shape: PadShape::Round { d: 0.5 },
                plane_drop_layer: None,
                offset: (0.0, 0.0),  // test helper: pads at component origin
            };
            world.insert(obj, Owner::Stage(Stage::Place), Stage::Place, CommitState::Committed);
        }
        world
    }

    fn make_dg_with_stackup(stackup: Vec<String>) -> DesignGraph {
        let mut board = designgraph::model::Board::default();
        board.stackup = Some(stackup);

        DesignGraph {
            board,
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
            routing_constraints: None,
        }
    }

    #[test]
    fn plane_backed_pad() {
        let dg = make_dg_with_stackup(vec!["F.Cu".to_string(), "In2.Cu:GND".to_string()]);
        let detector = DiffPairDetector::default();
        let classifier = PadClassifier::new(&dg, &detector);

        let world = make_world_with_pads(vec![(
            RefDes::from_str("U5"),
            "A1".to_string(),
            Some(NetId::from_str("/GND")),
            vec!["F.Cu".to_string()],
        )]);

        let pad_id = PadId {
            component: RefDes::from_str("U5"),
            pad_name: "A1".to_string(),
        };

        match classifier.classify(&world, &pad_id) {
            PadClass::PlaneBacked { plane_layer } => {
                assert_eq!(plane_layer, "In2.Cu");
            }
            other => panic!("expected PlaneBacked, got {:?}", other),
        }
    }

    #[test]
    fn diff_pair_pad() {
        let dg = make_dg_with_stackup(vec!["F.Cu".to_string()]);
        let detector = DiffPairDetector::with_partners(vec![(
            NetId::from_str("/HDMI_D0_P"),
            NetId::from_str("/HDMI_D0_N"),
        )]);
        let classifier = PadClassifier::new(&dg, &detector);

        let world = make_world_with_pads(vec![(
            RefDes::from_str("U5"),
            "B1".to_string(),
            Some(NetId::from_str("/HDMI_D0_P")),
            vec!["F.Cu".to_string()],
        )]);

        let pad_id = PadId {
            component: RefDes::from_str("U5"),
            pad_name: "B1".to_string(),
        };

        match classifier.classify(&world, &pad_id) {
            PadClass::DiffPair { partner_net } => {
                assert_eq!(partner_net, NetId::from_str("/HDMI_D0_N"));
            }
            other => panic!("expected DiffPair, got {:?}", other),
        }
    }

    #[test]
    fn signal_pad() {
        let dg = make_dg_with_stackup(vec!["F.Cu".to_string()]);
        let detector = DiffPairDetector::default();
        let classifier = PadClassifier::new(&dg, &detector);

        let world = make_world_with_pads(vec![(
            RefDes::from_str("U5"),
            "C1".to_string(),
            Some(NetId::from_str("/CLK_50MHz")),
            vec!["F.Cu".to_string()],
        )]);

        let pad_id = PadId {
            component: RefDes::from_str("U5"),
            pad_name: "C1".to_string(),
        };

        assert_eq!(classifier.classify(&world, &pad_id), PadClass::Signal);
    }

    #[test]
    fn no_connect_pad() {
        let dg = make_dg_with_stackup(vec!["F.Cu".to_string()]);
        let detector = DiffPairDetector::default();
        let classifier = PadClassifier::new(&dg, &detector);

        let world = make_world_with_pads(vec![(
            RefDes::from_str("U5"),
            "D1".to_string(),
            None,
            vec!["F.Cu".to_string()],
        )]);

        let pad_id = PadId {
            component: RefDes::from_str("U5"),
            pad_name: "D1".to_string(),
        };

        assert_eq!(classifier.classify(&world, &pad_id), PadClass::NoConnect);
    }
}

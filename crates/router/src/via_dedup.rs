//! Via deduplication against same-net PTH pads and prior emitted vias.
//!
//! Background: `power_vias.rs` already does this dedup inline before
//! emitting power vias (commit `1f2ffe9`). The remaining via emission
//! paths — signal-route A* vias, BGA-fanout blind vias, rescue/ripup
//! re-routes — were leaving stacked-on-PTH vias in the result, tripping
//! DRC `holes_co_located` (e.g. signal via [+5V] on PTH pad 2 of J1).
//!
//! This module factors the dedup into a result-pass filter: builds a
//! same-net PTH index from `RoutingConfig.pad_positions`, walks the
//! emitted via list, and drops any via colocated with a same-net PTH
//! pad.
//!
//! Phase 2 (same-net hole_to_hole cluster dedup) was prototyped but
//! deferred: a naive 0.25 mm hole-edge minimum drops legitimate
//! BGA-fanout offset escape vias at 0.35 mm centers (drill 0.15 mm →
//! edge gap 0.20 mm). Distinguishing "rescue offset escape" (keep)
//! from "redundant GND stitch" (drop) needs context the result-pass
//! filter doesn't have. Track A/3 follow-up.
//!
//! Same-net duplicate-XY vias are merged earlier by
//! `routing_result::canonicalize_via_results`, which preserves the
//! widest layer span. This pass runs AFTER canonicalization to operate
//! on already-merged geometry.
//!
//! The dedup is conservative: only same-net structures are considered.
//! Inter-net co-location is handled by router obstacle-fit checks; if
//! one slips through, it indicates a real DRC bug and dropping it would
//! mask the symptom.

use std::collections::{HashMap, HashSet};

use crate::routing_types::{RoutingConfig, ViaResult};

/// Pads with `layer == 255` are PTH/all-layer (drilled). The Python pipeline
/// rekeys plane-backed nets to `__pad_obstacle__<net>` so the signal router
/// treats them as obstacles; the real net name (used by `ViaResult`) is the
/// stripped form. Mirror the same strip here so the index keys match.
const PAD_OBSTACLE_PREFIX: &str = "__pad_obstacle__";

/// Bucket coordinates at 0.05 mm granularity. Matches the dedup key used
/// inline in `power_vias.rs` (commit `1f2ffe9`) so the two passes agree
/// on what "same XY" means.
fn xy_key(x: f64, y: f64) -> (i64, i64) {
    ((x * 20.0).round() as i64, (y * 20.0).round() as i64)
}

/// Build a `net -> {(xy_key)}` index of through-hole pads. Returns an
/// empty map if the config has no pad_positions populated (legacy unit
/// tests pass `None`).
fn build_pth_index(config: &RoutingConfig) -> HashMap<String, HashSet<(i64, i64)>> {
    let mut by_net: HashMap<String, HashSet<(i64, i64)>> = HashMap::new();
    let Some(pad_positions) = config.pad_positions.as_ref() else {
        return by_net;
    };
    for (net, pads) in pad_positions {
        let real_net: &str = net.strip_prefix(PAD_OBSTACLE_PREFIX).unwrap_or(net);
        for &(x, y, _hw, _hh, layer, _, _) in pads {
            if layer == 255 {
                by_net
                    .entry(real_net.to_string())
                    .or_default()
                    .insert(xy_key(x, y));
            }
        }
    }
    by_net
}

/// Filter `vias` against the same-net PTH index.
///
/// Drops vias whose XY (rounded to 0.05 mm) collides with a same-net
/// PTH pad — the through-hole already provides full-stack
/// connectivity, so a stacked via just trips DRC `holes_co_located`.
///
/// Order: stable — earlier entries in `vias` are preferred. Callers
/// upstream sort by net name for determinism, so the kept set is
/// deterministic across runs.
pub(crate) fn filter_vias(vias: Vec<ViaResult>, config: &RoutingConfig) -> Vec<ViaResult> {
    let pth_by_net = build_pth_index(config);
    if pth_by_net.is_empty() {
        return vias;
    }
    let mut out: Vec<ViaResult> = Vec::with_capacity(vias.len());
    for via in vias {
        if let Some(pth_set) = pth_by_net.get(&via.net_name) {
            if pth_set.contains(&xy_key(via.x, via.y)) {
                continue;
            }
        }
        out.push(via);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Stackup;
    use std::collections::HashMap as Map;

    fn config_with_pads(
        pads: Vec<(String, Vec<(f64, f64, f64, f64, u8, u8, f64)>)>,
    ) -> RoutingConfig {
        let mut cfg = RoutingConfig::default();
        let mut map: Map<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>> = Map::new();
        for (net, p) in pads {
            map.insert(net, p);
        }
        cfg.pad_positions = Some(map);
        cfg.stackup = Stackup::synthetic_4layer();
        cfg
    }

    fn via(net: &str, x: f64, y: f64) -> ViaResult {
        ViaResult {
            net_name: net.to_string(),
            x,
            y,
            diameter: 0.45,
            drill: 0.2,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }
    }

    #[test]
    fn drops_via_on_same_net_pth_pad() {
        // PTH pad at (10, 5) on net +5V; via on +5V at the same spot.
        let cfg = config_with_pads(vec![(
            "+5V".to_string(),
            vec![(10.0, 5.0, 0.5, 0.5, 255, 0, 0.0)],
        )]);
        let vias = vec![via("+5V", 10.0, 5.0)];
        let out = filter_vias(vias, &cfg);
        assert!(
            out.is_empty(),
            "via on PTH pad of same net should be dropped"
        );
    }

    #[test]
    fn keeps_via_on_pth_pad_of_different_net() {
        // PTH pad at (10, 5) on GND; via on +5V at the same spot — keep
        // (this would be a real inter-net DRC bug, not something to mask).
        let cfg = config_with_pads(vec![(
            "GND".to_string(),
            vec![(10.0, 5.0, 0.5, 0.5, 255, 0, 0.0)],
        )]);
        let vias = vec![via("+5V", 10.0, 5.0)];
        let out = filter_vias(vias, &cfg);
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn keeps_via_far_from_pth_pad() {
        let cfg = config_with_pads(vec![(
            "+5V".to_string(),
            vec![(10.0, 5.0, 0.5, 0.5, 255, 0, 0.0)],
        )]);
        // Via 1mm away — well past the 0.05mm xy_key tolerance.
        let vias = vec![via("+5V", 11.0, 5.0)];
        let out = filter_vias(vias, &cfg);
        assert_eq!(out.len(), 1);
    }

    #[test]
    fn drops_via_co_located_within_xy_key_tolerance() {
        let cfg = config_with_pads(vec![(
            "+5V".to_string(),
            vec![(10.0, 5.0, 0.5, 0.5, 255, 0, 0.0)],
        )]);
        // Via offset by 0.02mm — still hits the same xy_key bucket
        // (10.0 * 20 = 200; 10.02 * 20 = 200.4 → 200). The bucket size
        // is 0.05mm, so half-bucket (0.025mm) is the effective
        // tolerance for this kind of collision detection.
        let vias = vec![via("+5V", 10.02, 5.0)];
        let out = filter_vias(vias, &cfg);
        assert!(out.is_empty());
    }

    #[test]
    fn ignores_smd_pads() {
        // SMD pad on layer 0 (F.Cu) — NOT a through-hole, so a via on top
        // is fine (it just provides the layer transition).
        let cfg = config_with_pads(vec![(
            "+5V".to_string(),
            vec![(10.0, 5.0, 0.5, 0.5, 0, 0, 0.0)],
        )]);
        let vias = vec![via("+5V", 10.0, 5.0)];
        let out = filter_vias(vias, &cfg);
        assert_eq!(out.len(), 1, "SMD pad shouldn't trigger PTH dedup");
    }

    #[test]
    fn strips_pad_obstacle_prefix_when_indexing() {
        // Plane-backed nets are rekeyed to __pad_obstacle__<real>; PTH pad
        // index must use the real name to match emitted ViaResult.net_name.
        let cfg = config_with_pads(vec![(
            "__pad_obstacle__GND".to_string(),
            vec![(10.0, 5.0, 0.5, 0.5, 255, 0, 0.0)],
        )]);
        let vias = vec![via("GND", 10.0, 5.0)];
        let out = filter_vias(vias, &cfg);
        assert!(
            out.is_empty(),
            "PTH dedup must strip __pad_obstacle__ prefix"
        );
    }

    #[test]
    fn empty_pad_positions_is_noop() {
        // No pad_positions populated (e.g. legacy test). Filter is a
        // pass-through.
        let mut cfg = RoutingConfig::default();
        cfg.pad_positions = None;
        let vias = vec![via("+5V", 10.0, 5.0), via("GND", 0.0, 0.0)];
        let out = filter_vias(vias, &cfg);
        assert_eq!(out.len(), 2);
    }

    #[test]
    fn keeps_offset_escape_via_near_existing_same_net_via() {
        // Regression: rescue may emit a same-net offset escape via at
        // ~0.35mm from an existing via. This must NOT be dropped (it's
        // the new connection, not a duplicate). Phase 2 cluster dedup
        // would have killed this; deferred.
        let cfg = config_with_pads(vec![]);
        let vias = vec![via("BGA_NET", 0.0, 0.0), via("BGA_NET", 0.0, 0.35)];
        let out = filter_vias(vias, &cfg);
        assert_eq!(out.len(), 2, "offset escape via at 0.35mm must survive");
    }
}

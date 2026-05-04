//! Post-route dangling-track prune pass.
//!
//! After all routing iterations (pathfinder negotiation, ripup, diff-pair
//! rescue, post-route via validator) complete, the router occasionally
//! leaves stranded segments behind: a ripup peeled some segments back but
//! missed an orphan whose only remaining endpoint has no reason to exist
//! (no pad on this net, no via on this net, and no neighboring segment).
//! KiCad DRC reports these as `track_dangling`.
//!
//! This module provides a defensive prune pass that:
//!   1. Builds a per-net graph (nodes = unique endpoint coords, edges =
//!      segments).
//!   2. Iteratively removes any segment whose free end (degree-1 endpoint)
//!      doesn't terminate at a pad of this net or a via of this net.
//!   3. Repeats until stable — pruning a segment can leave its other
//!      endpoint dangling too.
//!
//! Coordinate equality uses a 0.05 mm tolerance, matching KiCad's
//! internal connectivity-cluster threshold.
//!
//! The pass operates on the legacy `Vec<RouteResult>` + `Vec<ViaResult>`
//! representation (one segment per `RouteResult` after `route3d_to_results`)
//! and the same `net_pins: &[(String, Vec<Point>)]` slice that
//! `route_all_nets_3d` already consumes.

use crate::geometry::Point;
use crate::routing_types::{RouteResult, ViaResult};
use std::collections::HashMap;

/// Tolerance (in mm) for treating two coordinates as the "same" node when
/// building the connectivity graph. Matches KiCad's internal cluster
/// threshold for trace endpoints.
const COORD_TOL_MM: f64 = 0.05;

/// Quantize an XY coordinate to a hashable grid key at COORD_TOL_MM
/// resolution. Two coordinates within ~half a tol of each other land on
/// the same key.
#[inline]
fn quantize(x: f64, y: f64) -> (i64, i64) {
    // Round to the nearest 0.05 mm: divide by tol, round, cast.
    // (We use 0.05 mm = 50 micrometres; multiply by 20 to get integer
    // units of 1/20 mm.)
    let kx = (x / COORD_TOL_MM).round() as i64;
    let ky = (y / COORD_TOL_MM).round() as i64;
    (kx, ky)
}

/// Run the dangling-track prune pass. Mutates `routes` in place.
///
/// Returns the number of segments pruned.
pub fn prune_dangling_tracks(
    routes: &mut Vec<RouteResult>,
    vias: &[ViaResult],
    net_pins: &[(String, Vec<Point>)],
) -> usize {
    if routes.is_empty() {
        return 0;
    }

    // Group segment indices by (net_name, layer). Each RouteResult is
    // already a single segment after route3d_to_results, but we still
    // accept multi-point traces defensively (treat each consecutive pair
    // as one logical segment for connectivity, but never split the
    // RouteResult itself; we just keep or drop the whole thing based on
    // whether *both* endpoints are anchored).
    //
    // Anchors per (net, layer-or-any) come from:
    //   - pads on this net (any layer; PTH pads are layer-agnostic)
    //   - vias on this net (anchor at via XY for both `from` and `to` layers)

    // Index pads by net.
    let mut pad_anchors: HashMap<&str, Vec<(i64, i64)>> = HashMap::new();
    for (net_name, pins) in net_pins {
        let entry = pad_anchors.entry(net_name.as_str()).or_default();
        for p in pins {
            entry.push(quantize(p.x, p.y));
        }
    }

    // Index vias by net (vias anchor on every layer they span — but we
    // don't need to disambiguate by layer here; a via's XY is a valid
    // termination on any signal layer it actually spans, and
    // segments-meet-via at exactly that XY).
    let mut via_anchors: HashMap<&str, Vec<(i64, i64)>> = HashMap::new();
    for v in vias {
        via_anchors
            .entry(v.net_name.as_str())
            .or_default()
            .push(quantize(v.x, v.y));
    }

    // Iterate to a fixed point.
    let mut total_pruned = 0;
    loop {
        let pruned_this_pass = prune_once(routes, &pad_anchors, &via_anchors);
        if pruned_this_pass == 0 {
            break;
        }
        total_pruned += pruned_this_pass;
    }
    total_pruned
}

/// One sweep: count endpoint degrees per (net, layer), drop any segment
/// whose free end is not anchored to a pad/via of the same net.
fn prune_once(
    routes: &mut Vec<RouteResult>,
    pad_anchors: &HashMap<&str, Vec<(i64, i64)>>,
    via_anchors: &HashMap<&str, Vec<(i64, i64)>>,
) -> usize {
    // Per (net, layer) endpoint-degree map.
    // Key: (net_name, layer, quantized_xy). Value: degree count.
    let mut degree: HashMap<(String, String, (i64, i64)), usize> = HashMap::new();
    for r in routes.iter() {
        if r.points.len() < 2 {
            continue;
        }
        // Each adjacent pair of points is one segment edge.
        for window in r.points.windows(2) {
            let a = quantize(window[0].0, window[0].1);
            let b = quantize(window[1].0, window[1].1);
            *degree
                .entry((r.net_name.clone(), r.layer.clone(), a))
                .or_default() += 1;
            *degree
                .entry((r.net_name.clone(), r.layer.clone(), b))
                .or_default() += 1;
        }
    }

    let mut keep: Vec<bool> = vec![true; routes.len()];
    let mut pruned = 0;
    for (i, r) in routes.iter().enumerate() {
        if r.points.len() < 2 {
            // Degenerate; drop it.
            keep[i] = false;
            pruned += 1;
            continue;
        }
        let a = quantize(r.points.first().unwrap().0, r.points.first().unwrap().1);
        let b = quantize(r.points.last().unwrap().0, r.points.last().unwrap().1);
        let deg_a = *degree
            .get(&(r.net_name.clone(), r.layer.clone(), a))
            .unwrap_or(&0);
        let deg_b = *degree
            .get(&(r.net_name.clone(), r.layer.clone(), b))
            .unwrap_or(&0);

        let net = r.net_name.as_str();
        let pads = pad_anchors.get(net);
        let vias_n = via_anchors.get(net);
        let anchored = |q: (i64, i64)| -> bool {
            if let Some(list) = pads {
                if list.iter().any(|&p| p == q) {
                    return true;
                }
            }
            if let Some(list) = vias_n {
                if list.iter().any(|&p| p == q) {
                    return true;
                }
            }
            false
        };

        // A segment is dangling if either endpoint has degree 1 (only
        // touched by this segment) AND that endpoint is not anchored to
        // a pad or via of the same net.
        let a_free = deg_a <= 1 && !anchored(a);
        let b_free = deg_b <= 1 && !anchored(b);
        if a_free || b_free {
            keep[i] = false;
            pruned += 1;
        }
    }

    if pruned > 0 {
        let mut idx = 0;
        routes.retain(|_| {
            let k = keep[idx];
            idx += 1;
            k
        });
    }
    pruned
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;

    fn seg(net: &str, layer: &str, a: (f64, f64), b: (f64, f64)) -> RouteResult {
        RouteResult {
            net_name: net.to_string(),
            points: vec![a, b],
            layer: layer.to_string(),
            width: 0.2,
        }
    }

    #[test]
    fn prunes_rotated_orphan_iteratively() {
        // Spec-shaped test: a 3-segment path where segment 2 is rotated
        // 90° at the end leading to a free node, segment 1 connects to
        // a pad.
        //
        //   pad@(0,0) ─seg1→ (1,0) ─seg2→ (1,1) ─seg3→ (1,2)
        //                              (90° turn)    (free node)
        //
        // The free node at (1,2) anchors nothing. After seg3 is pruned,
        // (1,1) becomes a degree-1 unanchored endpoint, so seg2 is
        // pruned next iteration. After seg2 is pruned, (1,0) is also
        // unanchored degree-1, so seg1 is pruned too. Iterative prune
        // collapses the whole stub. (This matches the
        // feedback_no_half_measures invariant: the prune doesn't stop
        // after one pass.)
        let mut routes = vec![
            seg("NET1", "F.Cu", (0.0, 0.0), (1.0, 0.0)),
            seg("NET1", "F.Cu", (1.0, 0.0), (1.0, 1.0)),
            seg("NET1", "F.Cu", (1.0, 1.0), (1.0, 2.0)),
        ];
        let vias: Vec<ViaResult> = vec![];
        let net_pins = vec![("NET1".to_string(), vec![Point::new(0.0, 0.0)])];

        let pruned = prune_dangling_tracks(&mut routes, &vias, &net_pins);
        // All three segments form one unanchored stub off a single pad.
        // Without a second anchor (other pad / via), nothing terminates,
        // so the entire chain is dangling and gets pruned.
        assert_eq!(pruned, 3, "iterative prune cascades through the stub");
        assert!(routes.is_empty());
    }

    #[test]
    fn prunes_segment2_keeps_segment1_when_segment1_has_two_anchors() {
        // Variant where segment 1 is sandwiched between two anchors so
        // only the rotated free spur (segment 2) gets pruned.
        //
        //   pad@(0,0) ─seg1→ via@(1,0) ─seg2 (90° rotated)→ (1,1) free
        //
        // seg2 is the dangling rotated spur; seg1 stays.
        let mut routes = vec![
            seg("NET1", "F.Cu", (0.0, 0.0), (1.0, 0.0)),
            seg("NET1", "F.Cu", (1.0, 0.0), (1.0, 1.0)),
        ];
        let vias = vec![ViaResult {
            net_name: "NET1".to_string(),
            x: 1.0,
            y: 0.0,
            diameter: 0.6,
            drill: 0.3,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }];
        let net_pins = vec![("NET1".to_string(), vec![Point::new(0.0, 0.0)])];

        let pruned = prune_dangling_tracks(&mut routes, &vias, &net_pins);
        assert_eq!(pruned, 1, "only the rotated free spur should be pruned");
        assert_eq!(routes.len(), 1);
        // Surviving segment is the pad→via one.
        assert_eq!(routes[0].points, vec![(0.0, 0.0), (1.0, 0.0)]);
    }

    #[test]
    fn keeps_pad_to_pad_route() {
        // Pad@(0,0) → (1,0) → pad@(2,0). Three segments, two of which
        // are anchored at pads, the middle one connects them. All
        // should survive.
        let mut routes = vec![
            seg("NET1", "F.Cu", (0.0, 0.0), (1.0, 0.0)),
            seg("NET1", "F.Cu", (1.0, 0.0), (2.0, 0.0)),
        ];
        let vias: Vec<ViaResult> = vec![];
        let net_pins = vec![(
            "NET1".to_string(),
            vec![Point::new(0.0, 0.0), Point::new(2.0, 0.0)],
        )];

        let pruned = prune_dangling_tracks(&mut routes, &vias, &net_pins);
        assert_eq!(pruned, 0);
        assert_eq!(routes.len(), 2);
    }

    #[test]
    fn prunes_orphan_off_pad_to_via_chain() {
        // Pad@(0,0) → (1,0) → via@(2,0).
        // Plus an orphan segment branch: (1,0) → (1,1) (90° rotation,
        // free end). The orphan should be pruned; the main path stays.
        let mut routes = vec![
            seg("NET1", "F.Cu", (0.0, 0.0), (1.0, 0.0)),
            seg("NET1", "F.Cu", (1.0, 0.0), (2.0, 0.0)),
            seg("NET1", "F.Cu", (1.0, 0.0), (1.0, 1.0)),
        ];
        let vias = vec![ViaResult {
            net_name: "NET1".to_string(),
            x: 2.0,
            y: 0.0,
            diameter: 0.6,
            drill: 0.3,
            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
        }];
        let net_pins = vec![("NET1".to_string(), vec![Point::new(0.0, 0.0)])];

        let pruned = prune_dangling_tracks(&mut routes, &vias, &net_pins);
        assert_eq!(pruned, 1, "only the orphan spur should be pruned");
        assert_eq!(routes.len(), 2);
        // The orphan (1,0) -> (1,1) is the one removed.
        for r in &routes {
            let last = r.points.last().unwrap();
            assert!(
                !(last.0 == 1.0 && last.1 == 1.0),
                "orphan stub should have been pruned"
            );
        }
    }

    #[test]
    fn coord_tolerance_treats_close_points_as_same_node() {
        // Two segments meeting at a point that's within tolerance but
        // not byte-equal: (1.0, 0.0) and (1.02, 0.0) should be the
        // same node.
        let mut routes = vec![
            seg("NET1", "F.Cu", (0.0, 0.0), (1.0, 0.0)),
            seg("NET1", "F.Cu", (1.02, 0.0), (2.0, 0.0)),
        ];
        let vias: Vec<ViaResult> = vec![];
        let net_pins = vec![(
            "NET1".to_string(),
            vec![Point::new(0.0, 0.0), Point::new(2.0, 0.0)],
        )];

        let pruned = prune_dangling_tracks(&mut routes, &vias, &net_pins);
        assert_eq!(
            pruned, 0,
            "endpoints within 0.05mm should be treated as connected"
        );
        assert_eq!(routes.len(), 2);
    }
}

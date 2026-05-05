//! TMDS-style pad-swap mechanism for differential pairs.
//!
//! ## Deprecated
//!
//! Disabled by default as of the direct DRC endpoint repair work. The retry
//! was making the kehVM benchmark slower and worse by perturbing dense BGA
//! escapes before the exact DRC patch phases could repair them. Treat this
//! module as historical plumbing: re-enable only with `KVM_PAD_SWAP_RETRY=1`,
//! and rebuild the algorithm around exact DRC gating and current escape
//! reservations before relying on it again.
//!
//! ## Historical intent
//!
//! On dense BGA escapes, the canonical (P-then-N) routing order can paint
//! the N-side into a corner: the P pad sits in the outer column with an
//! easy escape, claims it, and the N pad in the inner column has nowhere
//! left to go. On the kehVM HDMI lanes (HDMID0/1/2/CN at U5 BGA), this
//! produces a stable 0S/3U plateau on the unconnected counter.
//!
//! TMDS lanes carry differential signals; swapping P↔N at *both*
//! endpoints inverts the lane polarity, which is signal-equivalent to a
//! schematic-level swap *plus* setting the per-lane polarity-invert bit
//! on the receiver IC (TC358743 et al support this via I2C). For boards
//! that opt in (`allow_pad_swap = true` per diff-pair group), the router
//! is allowed to swap pads when the canonical ordering fails to route
//! the N-side.
//!
//! ## Mechanism
//!
//! The swap is a **pure pad-coordinate exchange**: for a pair
//! `(P_NET, N_NET)`, exchange the entire `Vec<Point>` value list under
//! both keys in `net_pins`. Because the pin list contains **both**
//! endpoints of the lane (BGA pin AND connector pin), one swap atomically
//! flips polarity at both ends — there is no way to do it asymmetrically.
//!
//! The same exchange is applied to:
//!   - `EscapeOverride` map values keyed by net name (the BGA fanout
//!     pre-pass computed escape positions per pad coordinate; after a
//!     pad swap, the escape that *was* for the P-side coord must travel
//!     with whichever net name now owns that coord — i.e., we swap the
//!     map values).
//!   - `BgaEscapeTerminal` records' `net_name` field (whichever net now
//!     owns the pad position should own the terminal).
//!
//! The `pad_swap_allowed_pairs` field on `RoutingConfig` (default empty)
//! contains the P-net names of opted-in pair groups. The retry policy
//! lives in `route_design.rs`; this module exposes pure helpers and a
//! state machine for "have we already retried this pair?".
//!
//! ## Output PCB consequences
//!
//! After a swap, the routes labelled `HDMID0P` physically land on the
//! pads originally labelled `HDMID0N`, and vice versa. KiCad's
//! connectivity check requires the `.kicad_pcb` pad-net assignments to
//! match the routes. The `RoutingResult::swapped_pairs` field carries
//! the list of swaps to the finalizer, which rewrites pad-net names on
//! the affected footprints. The schematic netlist is not modified;
//! firmware sets the receiver IC's polarity-invert bit at runtime.

use crate::bga_fanout::BgaEscape;
use crate::obstacles::Obstacle;
use crate::routing_types::{BgaEscapeTerminal, EscapeOverride, RouteResult, ViaResult};
use std::collections::{HashMap, HashSet};

/// Apply a pad-swap to `net_pins` for one diff-pair group.
///
/// Exchanges the per-net point lists for `p_net` and `n_net`. Returns
/// `true` if both nets were present and the swap was applied; `false`
/// if either was missing (no-op in that case).
pub fn swap_net_pins(
    net_pins: &mut [(String, Vec<crate::geometry::Point>)],
    p_net: &str,
    n_net: &str,
) -> bool {
    let p_idx = net_pins.iter().position(|(n, _)| n == p_net);
    let n_idx = net_pins.iter().position(|(n, _)| n == n_net);
    match (p_idx, n_idx) {
        (Some(pi), Some(ni)) if pi != ni => {
            let p_points = std::mem::take(&mut net_pins[pi].1);
            let n_points = std::mem::take(&mut net_pins[ni].1);
            net_pins[pi].1 = n_points;
            net_pins[ni].1 = p_points;
            true
        }
        _ => false,
    }
}

/// Apply a pad-swap to a `HashMap<net_name, EscapeOverride>`. The
/// `EscapeOverride` records were computed against the original pad
/// coordinates by the BGA fanout pre-pass. After a pad swap, whichever
/// net now owns a given coord should own the corresponding override —
/// so we swap the map values keyed under the two names.
///
/// If only one net has an override, the override migrates to the other
/// net (the one that now owns the original pad coord).
pub fn swap_escape_overrides(
    overrides: &mut HashMap<String, EscapeOverride>,
    p_net: &str,
    n_net: &str,
) {
    let p_val = overrides.remove(p_net);
    let n_val = overrides.remove(n_net);
    if let Some(v) = n_val {
        overrides.insert(p_net.to_string(), v);
    }
    if let Some(v) = p_val {
        overrides.insert(n_net.to_string(), v);
    }
}

/// Apply a pad-swap to a list of `BgaEscapeTerminal` records, rewriting
/// `net_name` on any terminal that referenced either side of the pair.
/// A terminal originally tagged `p_net` becomes tagged `n_net` (because
/// the pad it sits on now belongs to `n_net` post-swap), and vice versa.
pub fn swap_bga_escape_terminals(terminals: &mut [BgaEscapeTerminal], p_net: &str, n_net: &str) {
    for term in terminals.iter_mut() {
        if term.net_name == p_net {
            term.net_name = n_net.to_string();
        } else if term.net_name == n_net {
            term.net_name = p_net.to_string();
        }
    }
}

/// Rewrite `net_name` on any `RouteResult` / `ViaResult` /
/// `BgaEscape` / `Obstacle` whose net matches either side of the pair.
/// A record originally tagged `p_net` becomes `n_net` and vice versa.
/// Used to migrate BGA fanout artefacts (stub traces, microvias,
/// pad/via obstacles) onto the post-swap net naming so the downstream
/// router sees a self-consistent obstacle set.
pub fn swap_route_results(routes: &mut [RouteResult], p_net: &str, n_net: &str) {
    for r in routes.iter_mut() {
        if r.net_name == p_net {
            r.net_name = n_net.to_string();
        } else if r.net_name == n_net {
            r.net_name = p_net.to_string();
        }
    }
}

pub fn swap_via_results(vias: &mut [ViaResult], p_net: &str, n_net: &str) {
    for v in vias.iter_mut() {
        if v.net_name == p_net {
            v.net_name = n_net.to_string();
        } else if v.net_name == n_net {
            v.net_name = p_net.to_string();
        }
    }
}

pub fn swap_bga_escapes(escapes: &mut [BgaEscape], p_net: &str, n_net: &str) {
    for e in escapes.iter_mut() {
        if e.net_name == p_net {
            e.net_name = n_net.to_string();
        } else if e.net_name == n_net {
            e.net_name = p_net.to_string();
        }
    }
}

pub fn swap_obstacle_nets(obstacles: &mut [Obstacle], p_net: &str, n_net: &str) {
    for o in obstacles.iter_mut() {
        if o.net == p_net {
            o.net = n_net.to_string();
        } else if o.net == n_net {
            o.net = p_net.to_string();
        }
    }
}

/// Identify diff-pair groups whose N-side failed to route AND whose
/// group is opted in to pad-swap retry. Returns the list of `(p_net,
/// n_net)` pairs eligible for a swap retry.
pub fn eligible_pairs_for_swap_retry(
    failed_nets: &[String],
    diff_pairs: &[(String, String, f64)],
    pad_swap_allowed_pairs: &HashSet<String>,
    already_swapped: &HashSet<String>,
) -> Vec<(String, String)> {
    let failed: HashSet<&str> = failed_nets.iter().map(|s| s.as_str()).collect();
    let mut out = Vec::new();
    for (p, n, _gap) in diff_pairs {
        if !pad_swap_allowed_pairs.contains(p) {
            continue;
        }
        if already_swapped.contains(p) {
            continue;
        }
        // Eligible when EITHER side failed — typically N (the inner-column
        // pin), but P can fail in alternate orderings too.
        if failed.contains(n.as_str()) || failed.contains(p.as_str()) {
            out.push((p.clone(), n.clone()));
        }
    }
    out
}

/// All artefacts the route_design entry point holds that may need
/// rewriting when a diff-pair undergoes a TMDS-style pad swap. Bundled
/// in one struct so the swap caller doesn't have to manage seven
/// separate parameters and so the swap is atomic by construction.
pub struct SwapState<'a> {
    pub net_pins: &'a mut Vec<(String, Vec<crate::geometry::Point>)>,
    pub escape_overrides: &'a mut HashMap<String, EscapeOverride>,
    pub bga_escape_terminals: &'a mut Vec<BgaEscapeTerminal>,
    pub bga_escape_site_reservations: &'a mut Vec<Obstacle>,
    pub fanout_route_results: &'a mut Vec<RouteResult>,
    pub fanout_via_results: &'a mut Vec<ViaResult>,
    pub fanout_escapes: &'a mut Vec<BgaEscape>,
    pub initial_obs: &'a mut Vec<Obstacle>,
}

/// Apply a TMDS-style pad swap atomically across every routing artefact
/// touched by the BGA fanout pre-pass and the main net_pins input.
/// After this call, the net previously named `p_net` is everywhere
/// associated with the pad coords/escape sites/obstacles that used to
/// belong to `n_net`, and vice versa. Both endpoints (BGA + connector)
/// flip together because the swap operates on the entire pin list under
/// each net key.
///
/// Returns `true` if the swap was applied (both nets present in
/// `net_pins`), `false` otherwise.
pub fn apply_pad_swap(state: SwapState<'_>, p_net: &str, n_net: &str) -> bool {
    if !swap_net_pins(state.net_pins, p_net, n_net) {
        return false;
    }
    swap_escape_overrides(state.escape_overrides, p_net, n_net);
    swap_bga_escape_terminals(state.bga_escape_terminals, p_net, n_net);
    swap_obstacle_nets(state.bga_escape_site_reservations, p_net, n_net);
    swap_route_results(state.fanout_route_results, p_net, n_net);
    swap_via_results(state.fanout_via_results, p_net, n_net);
    swap_bga_escapes(state.fanout_escapes, p_net, n_net);
    swap_obstacle_nets(state.initial_obs, p_net, n_net);
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;

    fn pt(x: f64, y: f64, layer: u8) -> Point {
        Point::with_layer(x, y, layer)
    }

    #[test]
    fn pad_swap_disabled_no_op() {
        // With pad_swap_allowed_pairs empty, no eligible pair is reported
        // even when an N net failed. This guarantees byte-identical
        // routing behaviour on boards that haven't opted in.
        let failed = vec!["HDMID0N".to_string()];
        let diff_pairs = vec![("HDMID0P".to_string(), "HDMID0N".to_string(), 0.15)];
        let allowed: HashSet<String> = HashSet::new(); // OPT-IN ABSENT
        let already_swapped: HashSet<String> = HashSet::new();

        let eligible =
            eligible_pairs_for_swap_retry(&failed, &diff_pairs, &allowed, &already_swapped);

        assert!(
            eligible.is_empty(),
            "with empty allowed set, no pair should be eligible for swap"
        );
    }

    #[test]
    fn pad_swap_swaps_pads_when_n_fails() {
        // Synthetic two-pair diff-pair scenario:
        //   HDMID0P at (1,0) F.Cu (BGA) and (10,0) F.Cu (connector)
        //   HDMID0N at (2,0) F.Cu (BGA) and (10,1) F.Cu (connector)
        // Pre-swap: P at column 1 (outer), N at column 2 (inner).
        // After swap_net_pins: net "HDMID0P" routes to (2,0)+(10,1) and
        // "HDMID0N" routes to (1,0)+(10,0). Both endpoints flip
        // simultaneously.
        let mut net_pins = vec![
            (
                "HDMID0P".to_string(),
                vec![pt(1.0, 0.0, 0), pt(10.0, 0.0, 0)],
            ),
            (
                "HDMID0N".to_string(),
                vec![pt(2.0, 0.0, 0), pt(10.0, 1.0, 0)],
            ),
        ];

        let did_swap = swap_net_pins(&mut net_pins, "HDMID0P", "HDMID0N");
        assert!(did_swap, "swap should succeed when both nets are present");

        let p_pins = &net_pins.iter().find(|(n, _)| n == "HDMID0P").unwrap().1;
        let n_pins = &net_pins.iter().find(|(n, _)| n == "HDMID0N").unwrap().1;

        // P now owns the original N coordinates (2,0) and (10,1).
        assert!((p_pins[0].x - 2.0).abs() < 1e-9 && (p_pins[0].y - 0.0).abs() < 1e-9);
        assert!((p_pins[1].x - 10.0).abs() < 1e-9 && (p_pins[1].y - 1.0).abs() < 1e-9);
        // N now owns the original P coordinates (1,0) and (10,0).
        assert!((n_pins[0].x - 1.0).abs() < 1e-9 && (n_pins[0].y - 0.0).abs() < 1e-9);
        assert!((n_pins[1].x - 10.0).abs() < 1e-9 && (n_pins[1].y - 0.0).abs() < 1e-9);

        // Eligibility helper agrees this pair is swap-eligible when N
        // failed and the group is opted in.
        let failed = vec!["HDMID0N".to_string()];
        let diff_pairs = vec![("HDMID0P".to_string(), "HDMID0N".to_string(), 0.15)];
        let mut allowed = HashSet::new();
        allowed.insert("HDMID0P".to_string());
        let already_swapped: HashSet<String> = HashSet::new();
        let eligible =
            eligible_pairs_for_swap_retry(&failed, &diff_pairs, &allowed, &already_swapped);
        assert_eq!(
            eligible,
            vec![("HDMID0P".to_string(), "HDMID0N".to_string())]
        );

        // Already-swapped pairs are excluded so we don't loop.
        let mut already_swapped = HashSet::new();
        already_swapped.insert("HDMID0P".to_string());
        let eligible2 =
            eligible_pairs_for_swap_retry(&failed, &diff_pairs, &allowed, &already_swapped);
        assert!(eligible2.is_empty(), "already-swapped pair must not retry");
    }

    #[test]
    fn pad_swap_overrides_swap_values_by_key() {
        // Overrides keyed by net name should swap values when their pair
        // is swapped. The override that was computed for the pad coord
        // originally owned by P moves to the net that now owns that coord.
        let mut overrides = HashMap::new();
        overrides.insert(
            "HDMID0P".to_string(),
            EscapeOverride {
                x: 1.0,
                y: 2.0,
                inner_layer: 1,
                stacked_to_layer: None,
            },
        );
        overrides.insert(
            "HDMID0N".to_string(),
            EscapeOverride {
                x: 3.0,
                y: 4.0,
                inner_layer: 1,
                stacked_to_layer: None,
            },
        );

        swap_escape_overrides(&mut overrides, "HDMID0P", "HDMID0N");

        // The (1,2) escape was for P's original pad. After swap, whichever
        // net owns that pad coord (now N) gets the override.
        assert!((overrides["HDMID0N"].x - 1.0).abs() < 1e-9);
        assert!((overrides["HDMID0P"].x - 3.0).abs() < 1e-9);
    }

    #[test]
    fn pad_swap_terminal_net_names_flip() {
        let mut terminals = vec![
            BgaEscapeTerminal {
                net_name: "HDMID0P".to_string(),
                pad_position: (1.0, 0.0),
                escape_position: (1.5, 0.5),
                fanout_layer: 0,
                inner_layer: 1,
                via_padstack_idx: 0,
                mid_point: None,
                stacked_to_layer: None,
                stacked_via_padstack_idx: None,
            },
            BgaEscapeTerminal {
                net_name: "HDMID0N".to_string(),
                pad_position: (2.0, 0.0),
                escape_position: (2.5, 0.5),
                fanout_layer: 0,
                inner_layer: 1,
                via_padstack_idx: 0,
                mid_point: None,
                stacked_to_layer: None,
                stacked_via_padstack_idx: None,
            },
            BgaEscapeTerminal {
                net_name: "OTHER".to_string(),
                pad_position: (3.0, 0.0),
                escape_position: (3.5, 0.5),
                fanout_layer: 0,
                inner_layer: 1,
                via_padstack_idx: 0,
                mid_point: None,
                stacked_to_layer: None,
                stacked_via_padstack_idx: None,
            },
        ];

        swap_bga_escape_terminals(&mut terminals, "HDMID0P", "HDMID0N");

        // P-tagged terminal becomes N-tagged (the pad it sits on now
        // belongs to N) and vice versa. Untouched: foreign terminals.
        assert_eq!(terminals[0].net_name, "HDMID0N");
        assert!((terminals[0].pad_position.0 - 1.0).abs() < 1e-9);
        assert_eq!(terminals[1].net_name, "HDMID0P");
        assert!((terminals[1].pad_position.0 - 2.0).abs() < 1e-9);
        assert_eq!(terminals[2].net_name, "OTHER");
    }
}

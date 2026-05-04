//! BGA fanout pre-pass — emits microvia escapes for nets that originate
//! at BGA balls, producing per-net `EscapeOverride` entries that the
//! main routing loop consumes as substitute pin-0 positions.
//!
//! Runs once at the start of `route_design_v2_with_debug` before the
//! pathfinder loop. Tries plated-over-filled-via (POFV) at the pad
//! first; falls back to L-shaped escape with optional stacked microvia
//! to give A* a deeper-layer start when the inner channel is blocked.

use crate::geometry::Point;
use crate::geometry::Stackup;
use crate::obstacles::LayeredObstacles;

pub const PIN_ACCESS_V3_OFFSET_RADII_MM: [f64; 7] = [0.18, 0.25, 0.35, 0.50, 0.75, 1.00, 1.50];
pub const PIN_ACCESS_V3_OFFSET_DIRS: [(f64, f64); 8] = [
    (
        std::f64::consts::FRAC_1_SQRT_2,
        std::f64::consts::FRAC_1_SQRT_2,
    ),
    (
        std::f64::consts::FRAC_1_SQRT_2,
        -std::f64::consts::FRAC_1_SQRT_2,
    ),
    (
        -std::f64::consts::FRAC_1_SQRT_2,
        std::f64::consts::FRAC_1_SQRT_2,
    ),
    (
        -std::f64::consts::FRAC_1_SQRT_2,
        -std::f64::consts::FRAC_1_SQRT_2,
    ),
    (1.0, 0.0),
    (-1.0, 0.0),
    (0.0, 1.0),
    (0.0, -1.0),
];

pub fn pin_access_v3_offset_candidates(x: f64, y: f64) -> Vec<(f64, f64)> {
    let mut candidates =
        Vec::with_capacity(PIN_ACCESS_V3_OFFSET_RADII_MM.len() * PIN_ACCESS_V3_OFFSET_DIRS.len());
    for radius in PIN_ACCESS_V3_OFFSET_RADII_MM {
        for (dx, dy) in PIN_ACCESS_V3_OFFSET_DIRS {
            candidates.push((x + dx * radius, y + dy * radius));
        }
    }
    candidates
}

/// A BGA escape emitted by the fanout pre-pass: the original BGA pad is
/// "moved" to `escape_position` on `inner_layer` via a microvia stub.
#[derive(Debug, Clone)]
pub struct BgaEscape {
    pub net_name: String,
    pub pad_position: (f64, f64),
    pub escape_position: (f64, f64),
    pub fanout_layer: u8,
    pub inner_layer: u8,
    pub via_padstack_idx: u32,
    /// For L-shaped escapes: intermediate turn point between pad and escape.
    pub mid_point: Option<(f64, f64)>,
    /// Stacked microvia: optional second via from inner_layer to a
    /// deeper layer (typically B.Cu). When set, the router's A* can
    /// continue routing on EITHER inner_layer or stacked_to_layer,
    /// doubling the effective escape channel capacity. None if no
    /// stacked padstack fits at the escape location.
    pub stacked_to_layer: Option<u8>,
    pub stacked_via_padstack_idx: Option<u32>,
}

/// Result of the BGA fanout pre-pass: list of escapes that successfully
/// routed from a BGA pad to an escape point where a microvia drops to
/// the inner layer.
#[derive(Debug, Clone, Default)]
pub struct BgaFanoutResult {
    pub escapes: Vec<BgaEscape>,
}

/// Replace BGA pad terminals with their emitted escape terminals for nets
/// that have more than one escaped BGA ball.
///
/// A net-level `EscapeOverride` can only describe one source point. Multi-ball
/// BGA nets need every escaped ball to remain a routing terminal, otherwise
/// promoting escapes through a `HashMap<net, EscapeOverride>` silently drops
/// all but one ball. The fanout stubs/vias still connect each pad to its escape
/// point; this function makes the global router connect those escape points
/// together and onward to the rest of the net.
pub fn substitute_multiball_escape_pins(
    net_pins: &mut [(String, Vec<Point>)],
    escapes: &[BgaEscape],
) -> usize {
    let mut counts = std::collections::HashMap::<&str, usize>::new();
    for escape in escapes {
        *counts.entry(escape.net_name.as_str()).or_default() += 1;
    }

    let mut replacements = 0usize;
    for (net_name, pins) in net_pins.iter_mut() {
        if counts.get(net_name.as_str()).copied().unwrap_or(0) < 2 {
            continue;
        }
        for escape in escapes.iter().filter(|escape| escape.net_name == *net_name) {
            if let Some(pin) = pins.iter_mut().find(|pin| {
                (pin.x - escape.pad_position.0).abs() < 1e-6
                    && (pin.y - escape.pad_position.1).abs() < 1e-6
            }) {
                *pin = Point::with_layer(
                    escape.escape_position.0,
                    escape.escape_position.1,
                    escape.inner_layer,
                );
                replacements += 1;
            }
        }
    }
    replacements
}

/// Reserve every emitted BGA escape landing site on every signal routing
/// layer. The reservation is owned by the escaped net, so that net can still
/// use the site, but sibling nets cannot consume the same pad/via column
/// before late rescue gets a chance to stack or extend the escape.
pub fn bga_escape_site_reservation_obstacles(
    escapes: &[BgaEscape],
    stackup: &Stackup,
    crossing_trace_half_width: f64,
) -> Vec<crate::obstacles::Obstacle> {
    let mut reservations = Vec::new();
    for escape in escapes {
        let Some(padstack) = stackup.padstacks.get(escape.via_padstack_idx as usize) else {
            continue;
        };
        let via_half = padstack.pad_diameter / 2.0;
        for layer in 0..stackup.num_layers {
            reservations.push(crate::obstacles::Obstacle::from_pad(
                escape.escape_position.0,
                escape.escape_position.1,
                via_half,
                via_half,
                padstack.clearance + crossing_trace_half_width,
                &escape.net_name,
                layer as u8,
            ));
        }
    }
    reservations
}

pub fn bga_escape_offset_site_reservation_obstacles(
    escapes: &[BgaEscape],
    stackup: &Stackup,
    obstacles: &LayeredObstacles,
    max_per_escape: usize,
) -> Vec<crate::obstacles::Obstacle> {
    let mut reservations = Vec::new();
    if max_per_escape == 0 {
        return reservations;
    }
    let deepest = stackup.num_layers.saturating_sub(1) as u8;
    for escape in escapes {
        if escape.inner_layer >= deepest {
            continue;
        }
        let Some((_, padstack)) = stackup
            .padstacks
            .iter()
            .enumerate()
            .filter(|(_, ps)| {
                let lo = ps.from_layer.min(ps.to_layer);
                let hi = ps.from_layer.max(ps.to_layer);
                lo == escape.inner_layer && hi == deepest
            })
            .min_by(|a, b| {
                a.1.pad_diameter
                    .partial_cmp(&b.1.pad_diameter)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
        else {
            continue;
        };

        let mut kept = 0usize;
        let lo = padstack.from_layer.min(padstack.to_layer);
        let hi = padstack.from_layer.max(padstack.to_layer);
        let via_half = padstack.pad_diameter / 2.0;
        for (x, y) in
            pin_access_v3_offset_candidates(escape.escape_position.0, escape.escape_position.1)
        {
            if kept >= max_per_escape {
                break;
            }
            if !obstacles.via_fits_at(x, y, padstack, Some(&escape.net_name)) {
                continue;
            }
            if obstacles.blocks_segment_on_layer_ignoring_pth(
                escape.escape_position.0,
                escape.escape_position.1,
                x,
                y,
                escape.inner_layer,
                Some(&escape.net_name),
            ) {
                continue;
            }
            for layer in lo..=hi {
                reservations.push(crate::obstacles::Obstacle::from_pad(
                    x,
                    y,
                    via_half,
                    via_half,
                    padstack.clearance,
                    &escape.net_name,
                    layer,
                ));
            }
            kept += 1;
        }
    }
    reservations
}

/// Compute the centroid of all BGA pads for inside-out ordering.
fn compute_bga_center(
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
) -> (f64, f64) {
    let (mut sx, mut sy, mut n) = (0.0, 0.0, 0.0);
    // Sort HashSet iteration: f64 addition is not associative, so BGA-center
    // depends on iteration order. HashSet order is randomized per process.
    let mut bga_sorted: Vec<&String> = bga_pad_nets.iter().collect();
    bga_sorted.sort();
    for net in bga_sorted {
        if let Some(pads) = pad_positions.get(net.as_str()) {
            for &(x, y, hw, _, layer, _, _) in pads {
                if layer == 0 && hw <= 0.20 {
                    sx += x;
                    sy += y;
                    n += 1.0;
                }
            }
        }
    }
    if n > 0.0 {
        (sx / n, sy / n)
    } else {
        (0.0, 0.0)
    }
}

/// Compute the bounding box of all BGA balls (small F.Cu pads) across all
/// BGA nets. Returns Some((xmin, ymin, xmax, ymax)) when at least one ball
/// exists, otherwise None.
///
/// Used to classify each ball in a pair as "inner-column" or
/// "outer-column" relative to its nearest bbox edge — see
/// `is_inner_column_relative`.
fn compute_bga_bbox(
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
) -> Option<(f64, f64, f64, f64)> {
    let mut xmin = f64::INFINITY;
    let mut ymin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut found = false;
    let mut bga_sorted: Vec<&String> = bga_pad_nets.iter().collect();
    bga_sorted.sort();
    for net in bga_sorted {
        if let Some(pads) = pad_positions.get(net.as_str()) {
            for &(x, y, hw, hh, layer, _, _) in pads {
                // BGA-ball detection mirrors callers: F.Cu, small (<=0.20mm)
                // square-ish pads.
                if layer == 0 && hw <= 0.20 && hh <= 0.20 && (hw - hh).abs() < 0.05 {
                    if x < xmin {
                        xmin = x;
                    }
                    if y < ymin {
                        ymin = y;
                    }
                    if x > xmax {
                        xmax = x;
                    }
                    if y > ymax {
                        ymax = y;
                    }
                    found = true;
                }
            }
        }
    }
    if found {
        Some((xmin, ymin, xmax, ymax))
    } else {
        None
    }
}

/// Classify `my_ball` as inner-column relative to `partner_ball` for the
/// given BGA bbox. The "column" here is the escape direction implied by the
/// ball's nearest bbox edge: a ball whose partner is closer to the same
/// edge has the partner blocking the shallow inner-layer escape lane, so
/// `my_ball` should escape on a deeper layer to bypass the threading
/// problem.
///
/// Returns true iff `partner_ball`'s perpendicular distance to `my_ball`'s
/// nearest edge is strictly less than `my_ball`'s own distance to that
/// edge. False on equal distances or when partner is farther from the
/// edge.
fn is_inner_column_relative(
    my_ball: (f64, f64),
    partner_ball: (f64, f64),
    bbox: (f64, f64, f64, f64),
) -> bool {
    let (xmin, ymin, xmax, ymax) = bbox;
    // Perpendicular distances from my_ball to each of the four edges.
    let d_w = (my_ball.0 - xmin).abs();
    let d_e = (xmax - my_ball.0).abs();
    let d_s = (my_ball.1 - ymin).abs();
    let d_n = (ymax - my_ball.1).abs();
    // Pick the smallest — this is the escape direction my_ball would pick.
    // Ordering ties consistently: W, E, S, N (deterministic).
    let (my_d, partner_d) = {
        let mut best: (f64, f64) = (d_w, (partner_ball.0 - xmin).abs());
        if d_e < best.0 {
            best = (d_e, (xmax - partner_ball.0).abs());
        }
        if d_s < best.0 {
            best = (d_s, (partner_ball.1 - ymin).abs());
        }
        if d_n < best.0 {
            best = (d_n, (ymax - partner_ball.1).abs());
        }
        best
    };
    partner_d < my_d
}

/// Distance of the closest BGA pad of a net from the BGA center.
fn bga_net_distance_from_center(
    net: &str,
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    center: (f64, f64),
) -> f64 {
    pad_positions
        .get(net)
        .map(|pads| {
            pads.iter()
                .map(|&(x, y, hw, _, _, _, _)| {
                    if hw > 0.20 {
                        f64::INFINITY
                    } else {
                        ((x - center.0).powi(2) + (y - center.1).powi(2)).sqrt()
                    }
                })
                .fold(f64::INFINITY, f64::min)
        })
        .unwrap_or(f64::INFINITY)
}

/// Detect a stacked microvia padstack: starts at `target_layer` (where the
/// primary microvia lands) and goes deeper, with a BGA-pitch-compatible
/// keepout (pad/2 + clearance <= 0.22mm). Returns Some((deeper_layer, idx))
/// iff such a padstack exists AND it physically fits at (x, y) given the
/// current obstacle set. Prefers the deepest deeper layer (typically B.Cu)
/// because that's where the extra routing channel is most valuable.
fn detect_stacked_microvia(
    stackup: &Stackup,
    obstacles: &LayeredObstacles,
    target_layer: u8,
    x: f64,
    y: f64,
    net_name: &str,
) -> (Option<u8>, Option<u32>) {
    let mut best: Option<(u8, u32)> = None;
    for (idx, ps) in stackup.padstacks.iter().enumerate() {
        let ps_from = ps.from_layer.min(ps.to_layer);
        let ps_to = ps.from_layer.max(ps.to_layer);
        if ps_from == target_layer && ps_to > target_layer {
            let keepout = ps.pad_diameter / 2.0 + ps.clearance;
            if keepout <= 0.22 && obstacles.via_fits_at(x, y, ps, Some(net_name)) {
                // Prefer the deepest target (maximizes routing reach)
                if best.map_or(true, |(lt, _)| ps_to > lt) {
                    best = Some((ps_to, idx as u32));
                }
            }
        }
    }
    match best {
        Some((tl, idx)) => (Some(tl), Some(idx)),
        None => (None, None),
    }
}

fn push_stacked_via_obstacles(
    stackup: &Stackup,
    obstacles: &mut LayeredObstacles,
    x: f64,
    y: f64,
    net_name: &str,
    stacked_to_layer: u8,
    stacked_padstack_idx: u32,
) -> usize {
    let Some(padstack) = stackup.padstacks.get(stacked_padstack_idx as usize) else {
        return 0;
    };
    let via_half = padstack.pad_diameter / 2.0;
    let lo = padstack.from_layer.min(stacked_to_layer);
    let hi = padstack.from_layer.max(stacked_to_layer);
    let mut pushed = 0usize;
    for layer in lo..=hi {
        obstacles.push(crate::obstacles::Obstacle::from_pad(
            x,
            y,
            via_half,
            via_half,
            padstack.clearance,
            net_name,
            layer,
        ));
        pushed += 1;
    }
    pushed
}

fn pop_obstacles(obstacles: &mut LayeredObstacles, count: usize) {
    for _ in 0..count {
        obstacles.pop();
    }
}

fn detect_pair_stacked_microvias(
    stackup: &Stackup,
    obstacles: &mut LayeredObstacles,
    target_layer: u8,
    p_site: (f64, f64),
    p_net: &str,
    n_site: (f64, f64),
    n_net: &str,
) -> (Option<(u8, u32)>, Option<(u8, u32)>) {
    let p_raw =
        detect_stacked_microvia(stackup, obstacles, target_layer, p_site.0, p_site.1, p_net);
    let p_stacked = p_raw.0.zip(p_raw.1);
    let Some((p_to, p_idx)) = p_stacked else {
        return (None, None);
    };

    let pushed =
        push_stacked_via_obstacles(stackup, obstacles, p_site.0, p_site.1, p_net, p_to, p_idx);
    let n_raw =
        detect_stacked_microvia(stackup, obstacles, target_layer, n_site.0, n_site.1, n_net);
    pop_obstacles(obstacles, pushed);

    match n_raw.0.zip(n_raw.1) {
        Some((n_to, n_idx)) => (Some((p_to, p_idx)), Some((n_to, n_idx))),
        None => (None, None),
    }
}

/// Pair-aware escape helper (Yan-Wong median-line): emit two parallel
/// stubs + two adjacent vias at gap-separated escape points for a
/// diff-pair (P, N). Picks a SINGLE escape direction based on the combined
/// destination centroid of both nets, then offsets the two escape points
/// perpendicular to that direction by `gap`. Returns true on success and
/// commits all obstacles + escape records atomically; returns false on
/// any via-fit / stub-clear failure without mutating `obstacles` or
/// `result`.
#[allow(clippy::too_many_arguments)]
fn try_pair_escape(
    p_net: &str,
    n_net: &str,
    gap: f64,
    p_ball: &(f64, f64),
    n_ball: &(f64, f64),
    p_pads: &[(f64, f64, f64, f64, u8, u8, f64)],
    n_pads: &[(f64, f64, f64, f64, u8, u8, f64)],
    obstacles: &mut LayeredObstacles,
    stackup: &Stackup,
    target_layers: &[(u8, usize)],
    bga_bbox: Option<(f64, f64, f64, f64)>,
    trace_width: f64,
    f_cu: u8,
    result: &mut BgaFanoutResult,
) -> bool {
    use crate::obstacles::Obstacle;

    // 1. Combined destination centroid: average of non-BGA pads of both nets.
    let dest_pads: Vec<(f64, f64)> = p_pads
        .iter()
        .chain(n_pads.iter())
        .filter(|p| !(p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05))
        .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
        .collect();
    let dest_centroid = if dest_pads.is_empty() {
        None
    } else {
        let sx: f64 = dest_pads.iter().map(|p| p.0).sum();
        let sy: f64 = dest_pads.iter().map(|p| p.1).sum();
        Some((sx / dest_pads.len() as f64, sy / dest_pads.len() as f64))
    };

    // 2. Pair midpoint.
    let mid = ((p_ball.0 + n_ball.0) / 2.0, (p_ball.1 + n_ball.1) / 2.0);

    // 3. Escape direction priority: sort 8 compass dirs by projection onto
    // (dest - mid). We try them in descending order; if the best direction
    // is blocked for one half of the pair (e.g., neighboring BGA ball
    // keepout on one side only), we fall back to the next-best direction.
    let diag = std::f64::consts::FRAC_1_SQRT_2;
    let all_dirs: [(f64, f64); 8] = [
        (1.0, 0.0),
        (0.0, 1.0),
        (-1.0, 0.0),
        (0.0, -1.0),
        (diag, diag),
        (diag, -diag),
        (-diag, diag),
        (-diag, -diag),
    ];
    let dir_priority: Vec<(f64, f64)> = match dest_centroid {
        Some((dx, dy)) => {
            let vx = dx - mid.0;
            let vy = dy - mid.1;
            let mag = (vx * vx + vy * vy).sqrt().max(1e-9);
            let (nvx, nvy) = (vx / mag, vy / mag);
            let mut v: Vec<(f64, (f64, f64))> = all_dirs
                .iter()
                .map(|&d| (-(d.0 * nvx + d.1 * nvy), d))
                .collect();
            v.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            v.into_iter().map(|(_, d)| d).collect()
        }
        None => all_dirs.to_vec(),
    };

    // 4b. Inner-column classification (generic, geometric — no hardcoded
    // layers/nets). For each ball, find its nearest BGA-bbox edge; if the
    // partner is closer to that same edge, the partner's escape lane
    // blocks ours on the shallow inner layer. Such "inner-column" balls
    // benefit from escaping on the DEEPEST available target layer (a
    // through-via at BGA pitch when the catalog provides one), bypassing
    // the lane-threading problem entirely. In a typical inner-vs-outer
    // BGA-edge config exactly one of the two will be inner-column.
    let (p_inner, n_inner) = match bga_bbox {
        Some(b) => (
            is_inner_column_relative(*p_ball, *n_ball, b),
            is_inner_column_relative(*n_ball, *p_ball, b),
        ),
        None => (false, false),
    };

    // Build per-pad target-layer iteration order: inner-column pads try
    // the DEEPEST entry first (target_layers is sorted ascending, so
    // last is deepest); outer-column pads keep the shallow-first order.
    let p_layer_order: Vec<(u8, usize)> = if p_inner {
        target_layers.iter().rev().copied().collect()
    } else {
        target_layers.to_vec()
    };
    let n_layer_order: Vec<(u8, usize)> = if n_inner {
        target_layers.iter().rev().copied().collect()
    } else {
        target_layers.to_vec()
    };

    // Build candidate (p_layer, n_layer) pair list. When neither pad is
    // inner-column the candidate list collapses to the original symmetric
    // shallow-first iteration. When one is inner-column, the asymmetric
    // (deep, shallow) or (shallow, deep) pair leads, then symmetric
    // fallbacks follow.
    let mut pair_candidates: Vec<((u8, usize), (u8, usize))> = Vec::new();
    let mut seen: std::collections::HashSet<((u8, usize), (u8, usize))> =
        std::collections::HashSet::new();
    if p_inner != n_inner {
        // Asymmetric leader: each pad's preferred (first) layer.
        if let (Some(&pl), Some(&nl)) = (p_layer_order.first(), n_layer_order.first()) {
            if pl != nl {
                pair_candidates.push((pl, nl));
                seen.insert((pl, nl));
            }
        }
    }
    // Symmetric fallbacks (and primary path when neither is inner): both
    // pads on the same target layer, shallow-to-deep.
    for &tl in target_layers {
        let pair = (tl, tl);
        if seen.insert(pair) {
            pair_candidates.push(pair);
        }
    }

    // 5. POFV-at-each-ball first: if both vias fit at the ball centers,
    // emit a pair of zero-length stubs. This is the cheapest escape for
    // interior BGA balls where lateral escape is geometrically impossible
    // (neighboring balls' keepouts surround each ball). Because both
    // halves land at their own ball centers, parallel diff-pair geometry
    // is preserved by construction (ball pitch ≡ pair spacing).
    for &((p_target_layer, p_padstack_idx), (n_target_layer, n_padstack_idx)) in &pair_candidates {
        let p_via_ps = &stackup.padstacks[p_padstack_idx];
        let n_via_ps = &stackup.padstacks[n_padstack_idx];
        let p_fits = obstacles.via_fits_at(p_ball.0, p_ball.1, p_via_ps, Some(p_net));
        let n_fits = obstacles.via_fits_at(n_ball.0, n_ball.1, n_via_ps, Some(n_net));
        if p_fits && n_fits {
            // Stacked-microvia detection. For symmetric pairs use the
            // pair helper (cross-conflict pre-check between p and n
            // stacks). For asymmetric pairs the stacks start on different
            // inner_layers so we detect each independently.
            let (p_stacked, n_stacked) = if p_target_layer == n_target_layer {
                detect_pair_stacked_microvias(
                    stackup,
                    obstacles,
                    p_target_layer,
                    *p_ball,
                    p_net,
                    *n_ball,
                    n_net,
                )
            } else {
                let p_raw = detect_stacked_microvia(
                    stackup,
                    obstacles,
                    p_target_layer,
                    p_ball.0,
                    p_ball.1,
                    p_net,
                );
                let n_raw = detect_stacked_microvia(
                    stackup,
                    obstacles,
                    n_target_layer,
                    n_ball.0,
                    n_ball.1,
                    n_net,
                );
                (p_raw.0.zip(p_raw.1), n_raw.0.zip(n_raw.1))
            };
            eprintln!(
                "  pair-escape POFV: {} L{} / {} L{} (via-in-pad at both balls; p_inner={} n_inner={})",
                p_net, p_target_layer, n_net, n_target_layer, p_inner, n_inner
            );
            result.escapes.push(BgaEscape {
                net_name: p_net.to_string(),
                pad_position: *p_ball,
                escape_position: *p_ball,
                fanout_layer: f_cu,
                inner_layer: p_target_layer,
                via_padstack_idx: p_padstack_idx as u32,
                mid_point: None,
                stacked_to_layer: p_stacked.map(|(to, _)| to),
                stacked_via_padstack_idx: p_stacked.map(|(_, idx)| idx),
            });
            result.escapes.push(BgaEscape {
                net_name: n_net.to_string(),
                pad_position: *n_ball,
                escape_position: *n_ball,
                fanout_layer: f_cu,
                inner_layer: n_target_layer,
                via_padstack_idx: n_padstack_idx as u32,
                mid_point: None,
                stacked_to_layer: n_stacked.map(|(to, _)| to),
                stacked_via_padstack_idx: n_stacked.map(|(_, idx)| idx),
            });
            let p_via_half = p_via_ps.pad_diameter / 2.0;
            let n_via_half = n_via_ps.pad_diameter / 2.0;
            // Each pad's via stub spans F.Cu + its own target_layer.
            for &l in &[f_cu, p_target_layer] {
                obstacles.push(Obstacle::from_pad(
                    p_ball.0,
                    p_ball.1,
                    p_via_half,
                    p_via_half,
                    p_via_ps.clearance,
                    p_net,
                    l,
                ));
            }
            for &l in &[f_cu, n_target_layer] {
                obstacles.push(Obstacle::from_pad(
                    n_ball.0,
                    n_ball.1,
                    n_via_half,
                    n_via_half,
                    n_via_ps.clearance,
                    n_net,
                    l,
                ));
            }
            return true;
        }
    }

    // 6. Lateral pair-escape: each ball emits a straight stub in a
    // shared direction, so the two escape points stay ball_sep apart
    // along the perpendicular — preserving parallel, pitch-matched
    // diff-pair geometry. We iterate compass directions in priority
    // order (best first) and fall back when neighboring-ball keepouts
    // block one half.
    let _ = gap;
    const FANOUT_DISTANCES: [f64; 9] = [0.4, 0.7, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0, 4.0];

    for &((p_target_layer, p_padstack_idx), (n_target_layer, n_padstack_idx)) in &pair_candidates {
        let p_via_ps = &stackup.padstacks[p_padstack_idx];
        let n_via_ps = &stackup.padstacks[n_padstack_idx];

        for &dir in &dir_priority {
            for &dist in &FANOUT_DISTANCES {
                let p_esc = (p_ball.0 + dir.0 * dist, p_ball.1 + dir.1 * dist);
                let n_esc = (n_ball.0 + dir.0 * dist, n_ball.1 + dir.1 * dist);

                // Both vias must fit at their escape points (with their
                // own per-pad padstack — asymmetric when one pad is
                // inner-column relative to the BGA bbox).
                if !obstacles.via_fits_at(p_esc.0, p_esc.1, p_via_ps, Some(p_net)) {
                    continue;
                }
                if !obstacles.via_fits_at(n_esc.0, n_esc.1, n_via_ps, Some(n_net)) {
                    continue;
                }
                // Both stubs must clear.
                if obstacles.blocks_segment_on_layer(
                    p_ball.0,
                    p_ball.1,
                    p_esc.0,
                    p_esc.1,
                    f_cu,
                    Some(p_net),
                ) {
                    continue;
                }
                if obstacles.blocks_segment_on_layer(
                    n_ball.0,
                    n_ball.1,
                    n_esc.0,
                    n_esc.1,
                    f_cu,
                    Some(n_net),
                ) {
                    continue;
                }
                // Stacked-microvia detection. Symmetric pairs use the
                // pair helper (cross-conflict pre-check between p and n
                // stacks); asymmetric pairs detect independently because
                // each stack starts on a different inner_layer.
                let (p_stacked, n_stacked) = if p_target_layer == n_target_layer {
                    detect_pair_stacked_microvias(
                        stackup,
                        obstacles,
                        p_target_layer,
                        p_esc,
                        p_net,
                        n_esc,
                        n_net,
                    )
                } else {
                    let p_raw = detect_stacked_microvia(
                        stackup,
                        obstacles,
                        p_target_layer,
                        p_esc.0,
                        p_esc.1,
                        p_net,
                    );
                    let n_raw = detect_stacked_microvia(
                        stackup,
                        obstacles,
                        n_target_layer,
                        n_esc.0,
                        n_esc.1,
                        n_net,
                    );
                    (p_raw.0.zip(p_raw.1), n_raw.0.zip(n_raw.1))
                };

                // SUCCESS — commit both escapes atomically.
                eprintln!(
                    "  pair-escape: {} L{} / {} L{} direction=({:.2},{:.2}) dist={:.2} (p_inner={} n_inner={})",
                    p_net, p_target_layer, n_net, n_target_layer, dir.0, dir.1, dist, p_inner, n_inner
                );

                result.escapes.push(BgaEscape {
                    net_name: p_net.to_string(),
                    pad_position: *p_ball,
                    escape_position: p_esc,
                    fanout_layer: f_cu,
                    inner_layer: p_target_layer,
                    via_padstack_idx: p_padstack_idx as u32,
                    mid_point: None,
                    stacked_to_layer: p_stacked.map(|(to, _)| to),
                    stacked_via_padstack_idx: p_stacked.map(|(_, idx)| idx),
                });
                result.escapes.push(BgaEscape {
                    net_name: n_net.to_string(),
                    pad_position: *n_ball,
                    escape_position: n_esc,
                    fanout_layer: f_cu,
                    inner_layer: n_target_layer,
                    via_padstack_idx: n_padstack_idx as u32,
                    mid_point: None,
                    stacked_to_layer: n_stacked.map(|(to, _)| to),
                    stacked_via_padstack_idx: n_stacked.map(|(_, idx)| idx),
                });

                let stub_half = trace_width / 2.0;
                obstacles.push(Obstacle::from_segment(
                    p_ball.0, p_ball.1, p_esc.0, p_esc.1, stub_half, p_net, f_cu,
                ));
                obstacles.push(Obstacle::from_segment(
                    n_ball.0, n_ball.1, n_esc.0, n_esc.1, stub_half, n_net, f_cu,
                ));
                let p_via_half = p_via_ps.pad_diameter / 2.0;
                let n_via_half = n_via_ps.pad_diameter / 2.0;
                for &l in &[f_cu, p_target_layer] {
                    obstacles.push(Obstacle::from_pad(
                        p_esc.0,
                        p_esc.1,
                        p_via_half,
                        p_via_half,
                        p_via_ps.clearance,
                        p_net,
                        l,
                    ));
                }
                for &l in &[f_cu, n_target_layer] {
                    obstacles.push(Obstacle::from_pad(
                        n_esc.0,
                        n_esc.1,
                        n_via_half,
                        n_via_half,
                        n_via_ps.clearance,
                        n_net,
                        l,
                    ));
                }
                return true;
            } // end distance loop
        } // end direction loop
    }
    false
}

/// BGA fanout pre-pass (Phase 1 Task 1.3).
///
/// For every net in `bga_pad_nets` that does NOT have a power-plane entry,
/// attempt to route a short stub from each BGA ball pad outward by
/// `fanout_distance` on F.Cu, then drop a microvia (padstack index 0) to
/// the inner layer. The stub + via obstacles are pushed into `obstacles`
/// so downstream routing treats the escape as committed geometry.
///
/// Direction selection uses a simple 2-coloring: (grid_y + grid_x) parity
/// picks the primary axis order so neighboring BGA balls escape in opposite
/// directions (a "dog-bone" pattern). Candidates are tried in priority
/// order and the first valid (via fits, stub clear) escape wins.
///
/// SOTA: Nets are sorted inside-out (inner balls first) so inner pads
/// escape before outer pads create blocking obstacles.
pub fn bga_fanout_pass(
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    bga_pad_nets: &std::collections::HashSet<String>,
    obstacles: &mut LayeredObstacles,
    stackup: &Stackup,
    plane_map: &std::collections::HashMap<String, String>,
    diff_pairs: &[(String, String, f64)],
    trace_width: f64,
    _bga_escape_clearance: f64,
) -> BgaFanoutResult {
    use crate::obstacles::Obstacle;

    const FANOUT_DISTANCES: [f64; 9] = [0.4, 0.7, 1.0, 1.3, 1.6, 2.0, 2.5, 3.0, 4.0];

    let mut result = BgaFanoutResult::default();
    if stackup.padstacks.is_empty() {
        return result;
    }

    // Build a symmetric pair-lookup keyed by either half of the pair. Used
    // below to trigger pair-aware escape before the per-ball greedy logic.
    let pair_partner: std::collections::HashMap<&str, (&str, f64)> = {
        let mut m = std::collections::HashMap::new();
        for (p, n, gap) in diff_pairs {
            m.insert(p.as_str(), (n.as_str(), *gap));
            m.insert(n.as_str(), (p.as_str(), *gap));
        }
        m
    };

    // Track nets already handled by pair-escape so we don't double-process
    // the N-partner in the single-net loop below.
    let mut processed: std::collections::HashSet<String> = std::collections::HashSet::new();

    // Resolve F.Cu once from the stackup — the BGA fanout pass always
    // operates on the top signal layer regardless of the stackup's
    // specific layer ordering.
    let f_cu = stackup.index_of("F.Cu").expect("stackup must contain F.Cu");

    // Build target layers: find all padstacks that span from F.Cu (layer 0)
    // to an inner/back layer.  Try them in order of ascending target layer
    // (In1.Cu first = shortest via, then In4.Cu, then B.Cu).
    let mut target_layers: Vec<(u8, usize)> = Vec::new();
    for (idx, ps) in stackup.padstacks.iter().enumerate() {
        let (lo, hi) = (
            ps.from_layer.min(ps.to_layer),
            ps.from_layer.max(ps.to_layer),
        );
        if lo == 0 && hi > 0 {
            // Avoid duplicates — keep the padstack with the smallest via
            // (pad_diameter) for each target layer.
            if let Some(pos) = target_layers.iter().position(|&(tl, _)| tl == hi) {
                let existing_ps = &stackup.padstacks[target_layers[pos].1];
                if ps.pad_diameter < existing_ps.pad_diameter {
                    target_layers[pos] = (hi, idx);
                }
            } else {
                target_layers.push((hi, idx));
            }
        }
    }
    target_layers.sort_by_key(|&(tl, _)| tl);
    if target_layers.is_empty() {
        // Fallback: original behavior
        target_layers.push((1, 0));
    }
    eprintln!("  BGA fanout target layers: {:?}", target_layers);

    // Inside-out BGA fanout: inner balls escape first (SOTA technique).
    let bga_center = compute_bga_center(pad_positions, bga_pad_nets);
    // Bbox over all BGA balls — used to classify each pair-escape pad as
    // inner-column or outer-column relative to its nearest bbox edge.
    let bga_bbox = compute_bga_bbox(pad_positions, bga_pad_nets);
    let mut nets_sorted: Vec<&String> = bga_pad_nets.iter().collect();
    nets_sorted.sort_by(|a, b| {
        let da = bga_net_distance_from_center(a, pad_positions, bga_center);
        let db = bga_net_distance_from_center(b, pad_positions, bga_center);
        da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
    });

    for net_name in nets_sorted {
        // Skip power/plane nets — they connect via power plane drops, not traces.
        if plane_map.contains_key(net_name.as_str()) {
            continue;
        }
        // Skip nets that have already been emitted by a pair-escape.
        if processed.contains(net_name.as_str()) {
            continue;
        }
        let pads = match pad_positions.get(net_name.as_str()) {
            Some(p) => p,
            None => continue,
        };

        // Pair-aware escape (Yan-Wong median-line): if this net has a
        // diff-pair partner that is ALSO a BGA net, attempt to emit both
        // halves with a shared escape direction and perpendicular gap
        // offset. On success mark both processed and continue. On failure
        // fall through to per-ball greedy escape for this net; the partner
        // will run its own per-ball escape when the outer loop reaches it.
        if let Some(&(partner_name, gap)) = pair_partner.get(net_name.as_str()) {
            if gap > 0.0
                && bga_pad_nets.contains(partner_name)
                && !plane_map.contains_key(partner_name)
            {
                if let Some(partner_pads) = pad_positions.get(partner_name) {
                    let my_balls: Vec<(f64, f64)> = pads
                        .iter()
                        .filter(|p| {
                            p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05
                        })
                        .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
                        .collect();
                    let partner_balls: Vec<(f64, f64)> = partner_pads
                        .iter()
                        .filter(|p| {
                            p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05
                        })
                        .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
                        .collect();

                    if !my_balls.is_empty() && !partner_balls.is_empty() {
                        // Find the closest ball-pair across both nets; pair-escape
                        // only makes sense when P and N balls are adjacent (<=1.5mm).
                        let mut best_pair: Option<((f64, f64), (f64, f64), f64)> = None;
                        for &pb in &my_balls {
                            for &nb in &partner_balls {
                                let d = ((pb.0 - nb.0).powi(2) + (pb.1 - nb.1).powi(2)).sqrt();
                                if best_pair.map(|b| d < b.2).unwrap_or(true) {
                                    best_pair = Some((pb, nb, d));
                                }
                            }
                        }
                        if let Some((p_ball, n_ball, sep)) = best_pair {
                            if sep <= 1.5 {
                                if try_pair_escape(
                                    net_name.as_str(),
                                    partner_name,
                                    gap,
                                    &p_ball,
                                    &n_ball,
                                    pads,
                                    partner_pads,
                                    obstacles,
                                    stackup,
                                    &target_layers,
                                    bga_bbox,
                                    trace_width,
                                    f_cu,
                                    &mut result,
                                ) {
                                    processed.insert(net_name.clone());
                                    processed.insert(partner_name.to_string());
                                    continue;
                                }
                            }
                        }
                    }
                }
            }
        }

        // Enumerate ALL BGA-like pads on this net. For single-ball nets this
        // is one pad; for multi-ball nets (e.g., AVDD12_FILT spanning U5.B2
        // and U5.D3) we need to emit an escape for EACH ball so the
        // downstream A* can route between them on an inner layer with
        // microvias, rather than falling back to through-vias (which
        // violate 0.5mm BGA pitch clearance).
        let bga_balls: Vec<(f64, f64)> = pads
            .iter()
            .filter(|p| p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05)
            .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
            .collect();

        // Destination centroid: average of pad positions that are NOT BGA
        // balls. Used for destination-aware escape direction (SOTA: Allegro
        // / Yan-Wong median-line). Falls back to None for net with only
        // BGA-ball pads, in which case the compass_proj term is zero and
        // parity alone determines order.
        let dest_centroid: Option<(f64, f64)> = {
            let non_bga_pads: Vec<(f64, f64)> = pads
                .iter()
                .filter(|p| {
                    !(p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05)
                })
                .map(|&(cx, cy, _, _, _, _, _)| (cx, cy))
                .collect();
            if non_bga_pads.is_empty() {
                None
            } else {
                let sx: f64 = non_bga_pads.iter().map(|p| p.0).sum();
                let sy: f64 = non_bga_pads.iter().map(|p| p.1).sum();
                let n = non_bga_pads.len() as f64;
                Some((sx / n, sy / n))
            }
        };

        // Track whether ANY ball escaped — used for the net-level L-shape
        // fallback below. emitted_any stays false only if no ball succeeded.
        let mut emitted_any = false;

        // Per-ball escape loop. For each BGA ball, try POFV then lateral
        // escape across target_layers, then break to the next ball.
        for &(cx, cy) in &bga_balls {
            let mut ball_emitted = false;
            'layer_loop: for &(target_layer, padstack_idx) in &target_layers {
                let via_ps = &stackup.padstacks[padstack_idx];

                // F3: POFV (via-in-pad) attempt first. Interior BGA balls at
                // 0.5mm pitch have neighbors in every cardinal direction
                // within the microvia keepout ring, so lateral escape is
                // geometrically impossible. Try dropping the via directly at
                // the pad center; if it fits, emit a zero-length-stub escape.
                if obstacles.via_fits_at(cx, cy, via_ps, Some(net_name.as_str())) {
                    // SOTA: do NOT emit a speculative stacked microvia here.
                    // Stacked vias are committed on-demand during A* when
                    // they're actually needed; speculative emission forces
                    // hard obstacles across the layer span that only ~30% of
                    // routes use, regressing DRC score ~20 points.
                    result.escapes.push(BgaEscape {
                        net_name: net_name.clone(),
                        pad_position: (cx, cy),
                        escape_position: (cx, cy),
                        fanout_layer: f_cu,
                        inner_layer: target_layer,
                        via_padstack_idx: padstack_idx as u32,
                        mid_point: None,
                        stacked_to_layer: None,
                        stacked_via_padstack_idx: None,
                    });
                    let via_half = via_ps.pad_diameter / 2.0;
                    for l in [f_cu, target_layer] {
                        obstacles.push(Obstacle::from_pad(
                            cx,
                            cy,
                            via_half,
                            via_half,
                            via_ps.clearance,
                            net_name,
                            l,
                        ));
                    }
                    ball_emitted = true;
                    emitted_any = true;
                    break 'layer_loop;
                }

                // 2-coloring parity from BGA grid cell (0.5mm pitch assumed).
                // Used as tiebreak among directions with equal destination
                // projection, preserving the dog-bone property when two
                // compass directions project equally onto the destination
                // vector.
                let gx = (cx / 0.5).round() as i64;
                let gy = (cy / 0.5).round() as i64;
                let parity = (gx + gy).rem_euclid(2);

                let diag: f64 = std::f64::consts::FRAC_1_SQRT_2;
                let all_dirs: [(f64, f64); 8] = [
                    (1.0, 0.0),
                    (0.0, 1.0),
                    (-1.0, 0.0),
                    (0.0, -1.0),
                    (diag, diag),
                    (diag, -diag),
                    (-diag, diag),
                    (-diag, -diag),
                ];

                // Destination-aware direction priority (SOTA: Allegro /
                // Yan-Wong median-line). Sort 8 compass directions by dot
                // product with normalized (dest_centroid - ball_position).
                // Parity-based dog-bone is preserved as a tiebreak among
                // directions with equal projection — this kills the 45-97
                // variance that came from random net-ordering × parity
                // coin-flips while still breaking symmetry locally.
                let candidates: Vec<(f64, f64)> = {
                    let mut scored: Vec<(f64, usize, (f64, f64))> = all_dirs
                        .iter()
                        .enumerate()
                        .map(|(i, &d)| {
                            let proj = match dest_centroid {
                                Some((dx, dy)) => {
                                    let vx = dx - cx;
                                    let vy = dy - cy;
                                    let mag = (vx * vx + vy * vy).sqrt();
                                    if mag > 1e-9 {
                                        d.0 * (vx / mag) + d.1 * (vy / mag)
                                    } else {
                                        0.0
                                    }
                                }
                                None => 0.0,
                            };
                            // Parity tiebreak: parity-0 prefers cardinals in
                            // the X,Y,-X,-Y order (index 0-3); parity-1
                            // swaps so Y comes before X. Diagonals (4-7)
                            // keep a fixed preference.
                            let parity_rank: usize = if parity == 0 {
                                i
                            } else {
                                match i {
                                    0 => 1,
                                    1 => 0,
                                    2 => 3,
                                    3 => 2,
                                    k => k,
                                }
                            };
                            (-proj, parity_rank, d) // negative: higher proj sorts first
                        })
                        .collect();
                    scored.sort_by(|a, b| {
                        a.0.partial_cmp(&b.0)
                            .unwrap_or(std::cmp::Ordering::Equal)
                            .then_with(|| a.1.cmp(&b.1))
                    });
                    scored.into_iter().map(|(_, _, d)| d).collect()
                };

                'dir_loop: for (dx, dy) in candidates.iter() {
                    for &dist in FANOUT_DISTANCES.iter() {
                        let ex = cx + dx * dist;
                        let ey = cy + dy * dist;

                        if !obstacles.via_fits_at(ex, ey, via_ps, Some(net_name.as_str())) {
                            continue;
                        }
                        if obstacles.blocks_segment_on_layer(
                            cx,
                            cy,
                            ex,
                            ey,
                            f_cu,
                            Some(net_name.as_str()),
                        ) {
                            continue;
                        }

                        // SOTA: do NOT speculatively emit a stacked microvia
                        // here. See detect_stacked_microvia() for rationale.
                        result.escapes.push(BgaEscape {
                            net_name: net_name.clone(),
                            pad_position: (cx, cy),
                            escape_position: (ex, ey),
                            fanout_layer: f_cu,
                            inner_layer: target_layer,
                            via_padstack_idx: padstack_idx as u32,
                            mid_point: None,
                            stacked_to_layer: None,
                            stacked_via_padstack_idx: None,
                        });

                        let stub_half = trace_width / 2.0;
                        obstacles.push(Obstacle::from_segment(
                            cx, cy, ex, ey, stub_half, net_name, f_cu,
                        ));
                        let via_half = via_ps.pad_diameter / 2.0;
                        for l in [f_cu, target_layer] {
                            obstacles.push(Obstacle::from_pad(
                                ex,
                                ey,
                                via_half,
                                via_half,
                                via_ps.clearance,
                                net_name,
                                l,
                            ));
                        }
                        ball_emitted = true;
                        emitted_any = true;
                        break 'dir_loop;
                    }
                }
                if ball_emitted {
                    break 'layer_loop;
                }
            }

            // Per-ball L-shaped escape: the old fallback was net-level, so a
            // multi-pad BGA net with one successful ball could silently leave
            // another ball isolated. Each ball now gets the same second-chance
            // dogbone search before the net-level legacy fallback runs.
            if !ball_emitted {
                let clearance = _bga_escape_clearance;
                let turn_distances: [f64; 6] = [0.2, 0.3, 0.4, 0.5, 0.7, 1.0];
                let escape_distances: [f64; 7] = [0.3, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0];
                let cardinal_dirs: [(f64, f64); 4] =
                    [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];

                'ball_l_outer: for &(target_layer, padstack_idx) in &target_layers {
                    let via_ps = &stackup.padstacks[padstack_idx];
                    for &(dx1, dy1) in &cardinal_dirs {
                        for &turn_d in &turn_distances {
                            let mid_x = cx + dx1 * turn_d;
                            let mid_y = cy + dy1 * turn_d;

                            if obstacles.blocks_segment_on_layer(
                                cx,
                                cy,
                                mid_x,
                                mid_y,
                                f_cu,
                                Some(net_name.as_str()),
                            ) {
                                continue;
                            }

                            let perp_dirs: [(f64, f64); 2] = if dx1.abs() > 0.5 {
                                [(0.0, 1.0), (0.0, -1.0)]
                            } else {
                                [(1.0, 0.0), (-1.0, 0.0)]
                            };

                            for &(dx2, dy2) in &perp_dirs {
                                for &esc_d in &escape_distances {
                                    let ex = mid_x + dx2 * esc_d;
                                    let ey = mid_y + dy2 * esc_d;

                                    if obstacles.blocks_segment_on_layer(
                                        mid_x,
                                        mid_y,
                                        ex,
                                        ey,
                                        f_cu,
                                        Some(net_name.as_str()),
                                    ) {
                                        continue;
                                    }
                                    if !obstacles.via_fits_at(
                                        ex,
                                        ey,
                                        via_ps,
                                        Some(net_name.as_str()),
                                    ) {
                                        continue;
                                    }

                                    result.escapes.push(BgaEscape {
                                        net_name: net_name.clone(),
                                        pad_position: (cx, cy),
                                        escape_position: (ex, ey),
                                        fanout_layer: f_cu,
                                        inner_layer: target_layer,
                                        via_padstack_idx: padstack_idx as u32,
                                        mid_point: Some((mid_x, mid_y)),
                                        stacked_to_layer: None,
                                        stacked_via_padstack_idx: None,
                                    });

                                    let stub_half = trace_width / 2.0 + clearance;
                                    obstacles.push(Obstacle::from_segment(
                                        cx, cy, mid_x, mid_y, stub_half, net_name, f_cu,
                                    ));
                                    obstacles.push(Obstacle::from_segment(
                                        mid_x, mid_y, ex, ey, stub_half, net_name, f_cu,
                                    ));

                                    let via_half = via_ps.pad_diameter / 2.0;
                                    for l in [f_cu, target_layer] {
                                        obstacles.push(Obstacle::from_pad(
                                            ex,
                                            ey,
                                            via_half,
                                            via_half,
                                            via_ps.clearance,
                                            net_name,
                                            l,
                                        ));
                                    }

                                    ball_emitted = true;
                                    emitted_any = true;
                                    break 'ball_l_outer;
                                }
                            }
                        }
                    }
                }
            }
            let _ = ball_emitted; // per-ball success state used within the loop
        }

        // Legacy variable used by the L-shape fallback block below. Mutable
        // because the L-shape branch still writes to it on success.
        let mut emitted = emitted_any;

        // L-shaped escape: two segments with a 90-degree turn.
        // Tried only when straight-line escape failed for all layers/directions.
        if !emitted {
            let clearance = _bga_escape_clearance;
            let turn_distances: [f64; 6] = [0.2, 0.3, 0.4, 0.5, 0.7, 1.0];
            let escape_distances: [f64; 7] = [0.3, 0.5, 0.7, 1.0, 1.5, 2.0, 3.0];
            let cardinal_dirs: [(f64, f64); 4] = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)];

            'l_outer: for &(target_layer, padstack_idx) in &target_layers {
                let via_ps = &stackup.padstacks[padstack_idx];
                for &(dx1, dy1) in &cardinal_dirs {
                    for &turn_d in &turn_distances {
                        let (cx, cy) = match pads.iter().find(|p| {
                            p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05
                        }) {
                            Some(&(x, y, _, _, _, _, _)) => (x, y),
                            None => break 'l_outer,
                        };

                        let mid_x = cx + dx1 * turn_d;
                        let mid_y = cy + dy1 * turn_d;

                        if obstacles.blocks_segment_on_layer(
                            cx,
                            cy,
                            mid_x,
                            mid_y,
                            f_cu,
                            Some(net_name.as_str()),
                        ) {
                            continue;
                        }

                        let perp_dirs: [(f64, f64); 2] = if dx1.abs() > 0.5 {
                            [(0.0, 1.0), (0.0, -1.0)]
                        } else {
                            [(1.0, 0.0), (-1.0, 0.0)]
                        };

                        for &(dx2, dy2) in &perp_dirs {
                            for &esc_d in &escape_distances {
                                let ex = mid_x + dx2 * esc_d;
                                let ey = mid_y + dy2 * esc_d;

                                if obstacles.blocks_segment_on_layer(
                                    mid_x,
                                    mid_y,
                                    ex,
                                    ey,
                                    f_cu,
                                    Some(net_name.as_str()),
                                ) {
                                    continue;
                                }
                                if !obstacles.via_fits_at(ex, ey, via_ps, Some(net_name.as_str())) {
                                    continue;
                                }

                                // SOTA: do NOT speculatively emit a stacked
                                // microvia here. See detect_stacked_microvia()
                                // for rationale.
                                result.escapes.push(BgaEscape {
                                    net_name: net_name.clone(),
                                    pad_position: (cx, cy),
                                    escape_position: (ex, ey),
                                    fanout_layer: f_cu,
                                    inner_layer: target_layer,
                                    via_padstack_idx: padstack_idx as u32,
                                    mid_point: Some((mid_x, mid_y)),
                                    stacked_to_layer: None,
                                    stacked_via_padstack_idx: None,
                                });

                                let stub_half = trace_width / 2.0 + clearance;
                                obstacles.push(Obstacle::from_segment(
                                    cx, cy, mid_x, mid_y, stub_half, net_name, f_cu,
                                ));
                                obstacles.push(Obstacle::from_segment(
                                    mid_x, mid_y, ex, ey, stub_half, net_name, f_cu,
                                ));

                                let via_half = via_ps.pad_diameter / 2.0;
                                for l in [f_cu, target_layer] {
                                    obstacles.push(Obstacle::from_pad(
                                        ex,
                                        ey,
                                        via_half,
                                        via_half,
                                        via_ps.clearance,
                                        net_name,
                                        l,
                                    ));
                                }

                                emitted = true;
                                break 'l_outer;
                            }
                        }
                    }
                }
            }
        }
        if !emitted {
            // Detailed failure diagnostic: why can't this ball escape?
            if let Some(&(cx, cy, hw, _, _, _, _)) = pads
                .iter()
                .find(|p| p.4 == f_cu && p.2 <= 0.20 && p.3 <= 0.20 && (p.2 - p.3).abs() < 0.05)
            {
                // Check POFV on each layer
                let mut pofv_diag = Vec::new();
                for &(tl, pi) in &target_layers {
                    let ps = &stackup.padstacks[pi];
                    let fits = obstacles.via_fits_at(cx, cy, ps, Some(net_name.as_str()));
                    pofv_diag.push(format!("L{}:{}", tl, if fits { "ok" } else { "BLOCKED" }));
                }
                // Check straight escape in 4 dirs at 0.4mm on F.Cu
                let mut dir_diag = Vec::new();
                for &(dx, dy) in &[(1.0f64, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                    let ex = cx + dx * 0.4;
                    let ey = cy + dy * 0.4;
                    let seg_ok = !obstacles.blocks_segment_on_layer(
                        cx,
                        cy,
                        ex,
                        ey,
                        f_cu,
                        Some(net_name.as_str()),
                    );
                    dir_diag.push(format!(
                        "({:.0},{:.0}):{}",
                        dx,
                        dy,
                        if seg_ok { "clear" } else { "BLOCKED" }
                    ));
                }
                eprintln!(
                    "  BGA escape FAILED for {} at ({:.3}, {:.3}) hw={:.2}",
                    net_name, cx, cy, hw
                );
                eprintln!("    POFV: {}", pofv_diag.join(", "));
                eprintln!("    dirs@0.4mm: {}", dir_diag.join(", "));
            }
        }
        let _ = emitted;
    }

    result
}

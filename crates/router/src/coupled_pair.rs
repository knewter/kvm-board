//! Coupled diff-pair routing — P-leader A* with twin-legality predicate.
//!
//! Routes the P leg of a differential pair under the constraint that
//! its corresponding N twin (offset perpendicular by `gap`) must also
//! fit. Two perpendicular signs (+1.0 / -1.0) are tried independently;
//! the cheaper successful pair wins. After P routes, its segments and
//! vias are mirrored to N and re-validated against the obstacle set.
//!
//! The synthetic-test API `route_coupled_pair_3d` returns both halves;
//! the gated main-loop integration in
//! `route_all_nets_3d_with_overrides_and_suppression` reuses the
//! helpers exposed at `pub(crate)` (`twin_segment`, `coupled_safe_offset`)
//! but assembles its own per-sign loop with live routing context
//! (committed_routes, congestion, p_fac).

use crate::astar_3d::{EdgeQuery, LegalityPredicate};
use crate::geometry::{CostModel, Stackup};
use crate::obstacles::LayeredObstacles;
use crate::router::{
    route_one_net_3d_with_locks_internal, Route3D, Segment3D, Via,
};

/// Result of a coupled diff-pair routing attempt.
///
/// Both halves of the pair are emitted at once, with `twin_sign` recording
/// which perpendicular direction (+1 = CCW, -1 = CW) was used to derive N
/// from P. Callers wiring this into the main routing loop should commit
/// both halves together and treat them as a single atomic decision.
#[derive(Debug, Clone)]
pub struct CoupledRoute {
    pub p_route: Route3D,
    pub p_vias: Vec<Via>,
    pub n_route: Route3D,
    pub n_vias: Vec<Via>,
    /// Perpendicular sign chosen for the twin (+1.0 = CCW, -1.0 = CW).
    pub twin_sign: f64,
}

/// Compute the offset twin segment for a P-segment under perpendicular
/// sign `sign`. Returns `(twin_a, twin_b)` at the requested gap.
pub(crate) fn twin_segment(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    gap: f64,
    sign: f64,
) -> Option<((f64, f64), (f64, f64))> {
    let dx = bx - ax;
    let dy = by - ay;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-9 {
        return None;
    }
    // +90° CCW = (-dy, dx); -90° CW = (dy, -dx).
    let nx = -dy / len * sign;
    let ny = dx / len * sign;
    Some((
        (ax + nx * gap, ay + ny * gap),
        (bx + nx * gap, by + ny * gap),
    ))
}

/// Effective twin offset distance. The configured diff-pair `gap` is the
/// centerline-to-centerline target, but the P trace's own clearance ring
/// would put the twin centerline inside that ring at the requested gap.
/// Use the larger of (`gap`, obstacle-safe-separation) so the twin lands
/// outside the P obstacle's halo. Mirrors the same calculation in
/// `offset_twin`.
pub(crate) fn coupled_safe_offset(gap: f64, trace_width: f64) -> f64 {
    let p_obstacle_half_w = trace_width * 0.5 + 0.05;
    let twin_obstacle_half_w = trace_width * 0.5 + 0.05;
    (p_obstacle_half_w + twin_obstacle_half_w + 0.01).max(gap)
}

/// Mirror P's vias to N at the perpendicular offset. Uses the same
/// `pick_padstack_for` heuristic as offset_twin so the twin via inherits
/// P's padstack span. Validates each twin via through `via_fits_at`.
/// Returns `None` if any twin via collides; the caller should fall through
/// to the next sign.
#[allow(clippy::too_many_arguments)]
fn mirror_p_vias_to_n(
    p_route: &Route3D,
    p_vias: &[Via],
    sign: f64,
    effective_gap: f64,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    n_net: &str,
) -> Option<Vec<Via>> {
    use crate::obstacles::ViaPadstack;

    let pick_padstack_for = |p_via: &Via| -> Option<(usize, &ViaPadstack)> {
        let from_layer = p_via.from_layer;
        let to_layer = p_via.to_layer;
        let (lo, hi) = (from_layer.min(to_layer), from_layer.max(to_layer));
        stackup
            .padstacks
            .iter()
            .enumerate()
            .filter(|(_, ps)| {
                let p_lo = ps.from_layer.min(ps.to_layer);
                let p_hi = ps.from_layer.max(ps.to_layer);
                p_lo <= lo && p_hi >= hi
            })
            .min_by(|a, b| {
                let span_a = a.1.from_layer.abs_diff(a.1.to_layer);
                let span_b = b.1.from_layer.abs_diff(b.1.to_layer);
                span_a
                    .cmp(&span_b)
                    .then_with(|| a.1.pad_diameter.partial_cmp(&b.1.pad_diameter).unwrap())
            })
    };

    let avg_dir = if let Some(first) = p_route.segments.first() {
        let dx = first.b.0 - first.a.0;
        let dy = first.b.1 - first.a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-9 {
            (1.0, 0.0)
        } else {
            (dx / len, dy / len)
        }
    } else {
        (1.0, 0.0)
    };

    let mut out: Vec<Via> = Vec::with_capacity(p_vias.len());
    for p_via in p_vias {
        // Find nearest P segment for local tangent.
        let (mut best_dx, mut best_dy) = avg_dir;
        let mut best_dist_sq = f64::INFINITY;
        for seg in &p_route.segments {
            let sx = seg.b.0 - seg.a.0;
            let sy = seg.b.1 - seg.a.1;
            let len_sq = sx * sx + sy * sy;
            if len_sq < 1e-20 {
                continue;
            }
            let t = (((p_via.x - seg.a.0) * sx + (p_via.y - seg.a.1) * sy) / len_sq)
                .clamp(0.0, 1.0);
            let qx = seg.a.0 + t * sx;
            let qy = seg.a.1 + t * sy;
            let d_sq = (p_via.x - qx).powi(2) + (p_via.y - qy).powi(2);
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                let len = len_sq.sqrt();
                best_dx = sx / len;
                best_dy = sy / len;
            }
        }
        let nx = -best_dy * sign;
        let ny = best_dx * sign;
        let twin_x = p_via.x + nx * effective_gap;
        let twin_y = p_via.y + ny * effective_gap;
        let (padstack_idx, padstack) = pick_padstack_for(p_via)?;
        if !obstacles.via_fits_at(twin_x, twin_y, padstack, Some(n_net)) {
            return None;
        }
        out.push(Via {
            net_name: n_net.to_string(),
            x: twin_x,
            y: twin_y,
            from_layer: p_via.from_layer,
            to_layer: p_via.to_layer,
            padstack_idx: padstack_idx as u32,
        });
    }
    Some(out)
}

/// Mirror P's segments to N at the perpendicular offset. Returns None if
/// any twin segment collides (defense-in-depth — the legality predicate
/// already rejected such P paths during A*).
fn mirror_p_segments_to_n(
    p_route: &Route3D,
    sign: f64,
    effective_gap: f64,
    obstacles: &LayeredObstacles,
    n_net: &str,
) -> Option<Route3D> {
    let mut segments: Vec<Segment3D> = Vec::with_capacity(p_route.segments.len());
    for seg in &p_route.segments {
        let (oa, ob) = twin_segment(seg.a.0, seg.a.1, seg.b.0, seg.b.1, effective_gap, sign)?;
        if obstacles.blocks_segment_on_layer(oa.0, oa.1, ob.0, ob.1, seg.layer, Some(n_net)) {
            return None;
        }
        segments.push(Segment3D {
            a: oa,
            b: ob,
            layer: seg.layer,
        });
    }
    if segments.is_empty() {
        return None;
    }
    Some(Route3D {
        net_name: n_net.to_string(),
        segments,
        width: p_route.width,
    })
}

/// Endpoint score: average distance from N's offset endpoints to N's
/// declared pad positions. Used to reject coupled solutions whose twin
/// landed on the geometrically-wrong side. Mirrors the tolerance check in
/// `offset_twin`.
fn n_endpoint_error(n_route: &Route3D, n_src: (f64, f64), n_tgt: (f64, f64)) -> f64 {
    let first = match n_route.segments.first() {
        Some(s) => s,
        None => return f64::INFINITY,
    };
    let last = match n_route.segments.last() {
        Some(s) => s,
        None => return f64::INFINITY,
    };
    let d_src = ((first.a.0 - n_src.0).powi(2) + (first.a.1 - n_src.1).powi(2)).sqrt();
    let d_tgt = ((last.b.0 - n_tgt.0).powi(2) + (last.b.1 - n_tgt.1).powi(2)).sqrt();
    let d_src_r = ((first.a.0 - n_tgt.0).powi(2) + (first.a.1 - n_tgt.1).powi(2)).sqrt();
    let d_tgt_r = ((last.b.0 - n_src.0).powi(2) + (last.b.1 - n_src.1).powi(2)).sqrt();
    (d_src + d_tgt).min(d_src_r + d_tgt_r)
}

/// Coupled diff-pair routing: route P with a per-edge twin-legality
/// predicate so the chosen P path leaves room for its N partner.
///
/// Implementation: P-leader A* (Option C in the plan). Tries both
/// perpendicular signs independently; for each, the legality predicate
/// rejects A* edges whose corresponding N twin would collide with the
/// obstacle set. After P routes, mirror its segments and vias to N at the
/// chosen sign and validate. Returns the cheaper successful pair, or None
/// if neither sign yields a legal pair.
#[allow(clippy::too_many_arguments)]
pub fn route_coupled_pair_3d(
    p_net: &str,
    n_net: &str,
    gap: f64,
    p_src: (f64, f64, u8),
    p_tgt: (f64, f64, u8),
    n_src: (f64, f64, u8),
    n_tgt: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    cost_model: &CostModel,
    width: f64,
    corner_inflate: f64,
) -> Option<CoupledRoute> {
    let effective_gap = coupled_safe_offset(gap, width);
    let endpoint_tolerance = (effective_gap * 4.0).max(1.0);
    let n_src_xy = (n_src.0, n_src.1);
    let n_tgt_xy = (n_tgt.0, n_tgt.1);

    let mut best: Option<(f64, CoupledRoute)> = None;

    // Try both perpendicular signs; the cheaper successful pair wins.
    // Iterating in [+1, -1] is deterministic and matches the convention
    // used by `offset_twin`.
    for &sign in &[1.0f64, -1.0f64] {
        // Per-edge twin-legality closure. Captures obstacles + gap + sign +
        // n_net so that A* can prune any P-edge whose offset-twin segment
        // is blocked. Vias are validated post-A* during the mirror step,
        // so the closure approves all via edges (returning true).
        let legality = |q: &EdgeQuery| -> bool {
            match *q {
                EdgeQuery::Trace { ax, ay, bx, by, layer } => {
                    if let Some((oa, ob)) =
                        twin_segment(ax, ay, bx, by, effective_gap, sign)
                    {
                        !obstacles.blocks_segment_on_layer(
                            oa.0,
                            oa.1,
                            ob.0,
                            ob.1,
                            layer,
                            Some(n_net),
                        )
                    } else {
                        // Zero-length segments don't constrain the twin.
                        true
                    }
                }
                EdgeQuery::Via { .. } => true,
            }
        };

        let p_result = route_one_net_3d_with_locks_internal(
            p_net,
            p_src,
            p_tgt,
            obstacles,
            stackup,
            cost_model,
            width,
            corner_inflate,
            false,
            false,
            None,
            0.0,
            &[],
            0.0,
            true,
            true,
            None,
            Some(&legality as LegalityPredicate),
        );
        let Some((p_route, p_vias)) = p_result else {
            continue;
        };

        // Mirror P → N. Both segments and vias are validated against the
        // obstacle set. The legality predicate already rejected illegal
        // segment edges, so the segment-mirror should succeed; the via
        // validation is the meaningful filter here.
        let Some(n_route) = mirror_p_segments_to_n(&p_route, sign, effective_gap, obstacles, n_net)
        else {
            continue;
        };
        let n_vias =
            match mirror_p_vias_to_n(&p_route, &p_vias, sign, effective_gap, obstacles, stackup, n_net) {
                Some(v) => v,
                None => continue,
            };

        // Endpoint sanity: reject pairings where the twin endpoints land
        // far from N's declared pads (wrong-side coincidence).
        let endpoint_err = n_endpoint_error(&n_route, n_src_xy, n_tgt_xy);
        if endpoint_err > endpoint_tolerance {
            continue;
        }

        // Score by P path length plus endpoint error so wrong-but-legal
        // sign coincidences lose to the side that matches N's pads.
        let p_len: f64 = p_route
            .segments
            .iter()
            .map(|s| ((s.b.0 - s.a.0).powi(2) + (s.b.1 - s.a.1).powi(2)).sqrt())
            .sum();
        let score = p_len + endpoint_err;

        let candidate = CoupledRoute {
            p_route,
            p_vias,
            n_route,
            n_vias,
            twin_sign: sign,
        };
        if best.as_ref().map_or(true, |(s, _)| score < *s) {
            best = Some((score, candidate));
        }
    }

    best.map(|(_, c)| c)
}

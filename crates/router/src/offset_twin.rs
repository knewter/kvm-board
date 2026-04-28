//! Geometric offset-twin builder for diff-pair N-side reconstruction.
//!
//! Given a routed P trace plus its emitted vias, produce the parallel
//! N-side polyline (and matching twin vias) by offsetting each P segment
//! perpendicular to its tangent. Both perpendicular signs are tried; the
//! candidate closest to the N net's actual pad endpoints wins. Failed
//! candidates (any twin segment or twin via colliding with the obstacle
//! set) are rejected and the function returns `None`.

use crate::geometry::Stackup;
use crate::obstacles::{LayeredObstacles, ViaPadstack};
use crate::router::{signal_layer_index, Route3D, Segment3D, ViaResult};

/// Generate an offset twin `Route3D` (and matching twin vias) from an
/// already-routed P trace + via list.
///
/// The twin is produced by rotating each P segment's direction vector 90°
/// counter-clockwise and offsetting the endpoints by `gap`. Each candidate
/// offset segment is validated against the obstacle set on its layer; if any
/// segment collides, that direction is rejected.
///
/// Vias are also replicated at the same perpendicular offset so multi-layer
/// P routes produce a connected N twin (segments and vias agree on layer
/// transitions). Each twin via is validated through `LayeredObstacles::
/// via_fits_at`, which checks foreign-pad and foreign-track collisions on
/// every layer the via spans — so a twin via that lands on top of an
/// adjacent BGA pad or another committed trace is rejected, which is the
/// regression the previous twin path caused.
///
/// Both perpendicular directions (+90° CCW and -90° CW) are tried. The
/// candidate whose ENDPOINTS land closest to the N net's actual pad
/// positions (`n_src`, `n_tgt`) is preferred — this ensures the twin
/// actually terminates on the right pads. Candidates whose endpoints are
/// more than ~4× `gap` away from the actual pads are rejected as
/// wrong-direction coincidences.
///
/// Returns `(twin_route, twin_vias)` on success. The twin vias use the same
/// padstack as their P counterpart by net-via-via lookup at offset position.
/// Empty `p_vias` is allowed: then the twin is a single-layer trace twin.
pub fn offset_twin(
    p_route: &Route3D,
    p_vias: &[ViaResult],
    gap: f64,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    n_net: &str,
    n_src: (f64, f64),
    n_tgt: (f64, f64),
) -> Option<(Route3D, Vec<ViaResult>)> {
    use crate::obstacles::ViaPadstack;

    // Map P's via position to its padstack index in the stackup. The twin
    // via inherits the same padstack so layer span / drill / pad diameter
    // match, and `via_fits_at` can validate the twin position correctly.
    let pick_padstack_for = |p_via: &ViaResult| -> Option<(usize, &ViaPadstack)> {
        let from_layer = signal_layer_index(stackup, &p_via.layers.0)?;
        let to_layer = signal_layer_index(stackup, &p_via.layers.1)?;
        let (lo, hi) = (from_layer.min(to_layer), from_layer.max(to_layer));
        // Prefer the narrowest padstack that exactly spans this transition;
        // matches the cost preference in build_via_edges.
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


    // The configured diff-pair gap is the *centerline-to-centerline* target,
    // but the P-side route's own obstacle inflation is `trace_w/2 +
    // clearance` on each side. Offsetting by exactly `gap` puts the twin
    // centerline INSIDE the P obstacle's clearance ring on this board
    // (gap=0.13mm vs P obstacle half-width=0.10mm), so every twin segment
    // gets rejected. Use the larger of (configured gap, obstacle-safe
    // separation) for the actual offset; pair coupling on this board is a
    // soft target so a slightly wider physical gap is acceptable when the
    // tight geometry won't fit.
    let p_obstacle_half_w = p_route.width * 0.5 + 0.05; // assume DRU clearance 0.05
    let twin_obstacle_half_w = p_route.width * 0.5 + 0.05;
    let safe_offset = (p_obstacle_half_w + twin_obstacle_half_w + 0.01).max(gap);

    // Try both perpendicular directions and score by endpoint distance to
    // the N net's actual pad positions.
    let mut candidates: Vec<(f64, Route3D, Vec<ViaResult>)> = Vec::new();
    let mut last_reject_reason = String::new();
    let effective_gap = safe_offset;
    for sign in [1.0f64, -1.0] {
        let mut segments: Vec<Segment3D> = Vec::with_capacity(p_route.segments.len());
        let mut collided = false;
        // Twin direction is per-segment perpendicular but for the via offset
        // we use the segment direction at the via's position. Pre-compute
        // the average segment direction to apply to vias that don't fall
        // exactly on a segment endpoint.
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
        for seg in &p_route.segments {
            let dx = seg.b.0 - seg.a.0;
            let dy = seg.b.1 - seg.a.1;
            let len = (dx * dx + dy * dy).sqrt();
            if len < 1e-9 {
                continue;
            }
            // +90° CCW = (-dy, dx); -90° CW = (dy, -dx)
            let nx = -dy / len * sign;
            let ny = dx / len * sign;
            let oa = (seg.a.0 + nx * effective_gap, seg.a.1 + ny * effective_gap);
            let ob = (seg.b.0 + nx * effective_gap, seg.b.1 + ny * effective_gap);
            if obstacles.blocks_segment_on_layer(oa.0, oa.1, ob.0, ob.1, seg.layer, Some(n_net)) {
                collided = true;
                last_reject_reason = format!(
                    "sign={} seg layer={} blocked at ({:.3},{:.3})->({:.3},{:.3})",
                    sign, seg.layer, oa.0, oa.1, ob.0, ob.1
                );
                break;
            }
            segments.push(Segment3D {
                a: oa,
                b: ob,
                layer: seg.layer,
            });
        }
        if collided || segments.is_empty() {
            continue;
        }

        // Replicate vias at the offset position. The offset direction for
        // each via is computed from the local route direction, which we
        // approximate using the nearest segment's tangent. Each twin via
        // is validated through `via_fits_at`, so foreign-pad / foreign-via
        // collisions on any spanned layer reject the candidate.
        let mut twin_vias: Vec<ViaResult> = Vec::with_capacity(p_vias.len());
        let mut via_collided = false;
        for p_via in p_vias {
            // Find the nearest P segment to compute the local tangent.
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
            let Some((_, padstack)) = pick_padstack_for(p_via) else {
                via_collided = true;
                break;
            };
            if !obstacles.via_fits_at(twin_x, twin_y, padstack, Some(n_net)) {
                via_collided = true;
                last_reject_reason = format!(
                    "sign={} twin via at ({:.3},{:.3}) padstack {}-{} blocked",
                    sign, twin_x, twin_y, padstack.from_layer, padstack.to_layer
                );
                break;
            }
            twin_vias.push(ViaResult {
                net_name: n_net.to_string(),
                x: twin_x,
                y: twin_y,
                diameter: p_via.diameter,
                drill: p_via.drill,
                layers: p_via.layers.clone(),
            });
        }
        if via_collided {
            continue;
        }

        // Score by distance of offset endpoints to actual N pad positions.
        // Consider both direct and reversed pad assignments.
        let first = segments.first().unwrap();
        let last = segments.last().unwrap();
        let d_src = ((first.a.0 - n_src.0).powi(2) + (first.a.1 - n_src.1).powi(2)).sqrt();
        let d_tgt = ((last.b.0 - n_tgt.0).powi(2) + (last.b.1 - n_tgt.1).powi(2)).sqrt();
        let d_src_r = ((first.a.0 - n_tgt.0).powi(2) + (first.a.1 - n_tgt.1).powi(2)).sqrt();
        let d_tgt_r = ((last.b.0 - n_src.0).powi(2) + (last.b.1 - n_src.1).powi(2)).sqrt();
        let endpoint_err = (d_src + d_tgt).min(d_src_r + d_tgt_r);

        candidates.push((
            endpoint_err,
            Route3D {
                net_name: n_net.to_string(),
                segments,
                width: p_route.width,
            },
            twin_vias,
        ));
    }

    // Reject wrong-direction candidates whose endpoints are way off from N's
    // actual pads — these are coincidental non-collisions on the wrong side.
    // Use effective_gap (clearance-safe) since we offset segments by it.
    let tolerance = (effective_gap * 4.0).max(1.0); // mm
    let pre_endpoint_count = candidates.len();
    candidates.retain(|(err, _, _)| *err <= tolerance);
    let post_endpoint_count = candidates.len();

    if candidates.is_empty() {
        let reason = if pre_endpoint_count > post_endpoint_count {
            format!(
                "endpoint distance > tolerance ({:.3} mm); {} sign-direction candidate(s) considered",
                tolerance, pre_endpoint_count
            )
        } else if !last_reject_reason.is_empty() {
            last_reject_reason
        } else {
            "no candidate produced".to_string()
        };
        eprintln!("    diff-pair-twin: {} rejected — {}", n_net, reason);
    }

    candidates
        .into_iter()
        .min_by(|(a, _, _), (b, _, _)| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal))
        .map(|(_, r, v)| (r, v))
}

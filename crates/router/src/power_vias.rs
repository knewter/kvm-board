//! GND/power via placement after routing.
//!
//! For each pad on a net that has an associated plane layer, drop a via from
//! the pad's outer copper layer (F.Cu or B.Cu) to the plane layer, avoiding
//! collisions with existing pads, vias, and traces.
//!
//! Phase 5 (dense-BGA fallback): try the microvia padstack *in-pad* first
//! before falling back to an expanded radial search. This fixes the failure
//! mode where the standard via padstack (0.45 mm pad) has no legal landing
//! position around a 0.5 mm-pitch BGA pad because every slot in the fan
//! collides with a neighbouring pad.
//!
//! NOTE: this module works in 2D only. The real board has a 6-layer stackup
//! whose plane layer names (e.g. "In2.Cu", "In3.Cu") are NOT mirrored into
//! the reduced signal-layer `Stackup::layer_names` seen by the router, so
//! layer-aware collision checks via `LayeredObstacles` would be unreliable.
//! Physical-layer clearance is handled separately by the router, and the
//! power vias only need to steer clear of other copper in 2D.

use crate::geometry::Stackup;
use crate::router::{RouteResult, ViaResult};
use std::collections::HashMap;

/// A circular keepout for 2D via placement:
/// `(x, y, radius, own_net)` where `own_net` is the net the keepout belongs
/// to (so we can ignore same-net collisions).
#[derive(Clone)]
struct Keepout {
    x: f64,
    y: f64,
    r: f64,
    net: String,
}

/// A rectangular pad obstacle for 2D keepout check.
#[derive(Clone)]
struct Obs {
    x_min: f64,
    y_min: f64,
    x_max: f64,
    y_max: f64,
    net: String,
}

/// A trace segment with half-width, for accurate capsule-vs-circle clearance.
#[derive(Clone)]
struct Seg {
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    half_w: f64,
    net: String,
}

/// True iff the circle `(cx, cy, r)` overlaps the rectangle.
fn circle_vs_rect(cx: f64, cy: f64, r: f64, o: &Obs) -> bool {
    let nx = cx.clamp(o.x_min, o.x_max);
    let ny = cy.clamp(o.y_min, o.y_max);
    let dx = cx - nx;
    let dy = cy - ny;
    dx * dx + dy * dy < r * r
}

/// Check if a segment (capsule with half-width `hw`) overlaps a rectangle.
/// Uses Minkowski sum: expand the rect by `hw` on each side, then check if
/// the segment intersects the expanded rect.
fn segment_vs_rect(x1: f64, y1: f64, x2: f64, y2: f64, hw: f64, o: &Obs) -> bool {
    // Expand rect by half-width
    let ex_min = o.x_min - hw;
    let ey_min = o.y_min - hw;
    let ex_max = o.x_max + hw;
    let ey_max = o.y_max + hw;

    // Check if either endpoint is inside expanded rect
    if x1 >= ex_min && x1 <= ex_max && y1 >= ey_min && y1 <= ey_max {
        return true;
    }
    if x2 >= ex_min && x2 <= ex_max && y2 >= ey_min && y2 <= ey_max {
        return true;
    }

    // Check segment vs each edge of expanded rect using parametric intersection
    let dx = x2 - x1;
    let dy = y2 - y1;

    // Helper: does segment cross a horizontal line y=yv between x=xa..xb?
    let crosses_h = |yv: f64, xa: f64, xb: f64| -> bool {
        if dy.abs() < 1e-12 { return false; }
        let t = (yv - y1) / dy;
        if t < 0.0 || t > 1.0 { return false; }
        let xi = x1 + t * dx;
        xi >= xa && xi <= xb
    };
    // Helper: does segment cross a vertical line x=xv between y=ya..yb?
    let crosses_v = |xv: f64, ya: f64, yb: f64| -> bool {
        if dx.abs() < 1e-12 { return false; }
        let t = (xv - x1) / dx;
        if t < 0.0 || t > 1.0 { return false; }
        let yi = y1 + t * dy;
        yi >= ya && yi <= yb
    };

    crosses_h(ey_min, ex_min, ex_max)
        || crosses_h(ey_max, ex_min, ex_max)
        || crosses_v(ex_min, ey_min, ey_max)
        || crosses_v(ex_max, ey_min, ey_max)
}

/// Check if a stub trace (capsule) from (sx,sy) to (ex,ey) with half-width `hw`
/// crosses any foreign obstacle (rect, segment, or circular via).
fn stub_crosses_foreign(
    sx: f64, sy: f64, ex: f64, ey: f64, hw: f64,
    own_net: &str,
    rect_obs: &[Obs],
    seg_obs: &[Seg],
    circle_obs: &[Keepout],
) -> bool {
    // Check vs rectangular pad obstacles
    for o in rect_obs {
        if o.net == own_net { continue; }
        if segment_vs_rect(sx, sy, ex, ey, hw, o) {
            return true;
        }
    }
    // Check vs trace segments: minimum distance between two segments must exceed
    // sum of half-widths.
    for s in seg_obs {
        if s.net == own_net { continue; }
        let min_d = hw + s.half_w;
        if segments_min_dist2(sx, sy, ex, ey, s.x1, s.y1, s.x2, s.y2) < min_d * min_d {
            return true;
        }
    }
    // Check vs circular via keepouts
    let stub_seg = Seg { x1: sx, y1: sy, x2: ex, y2: ey, half_w: hw, net: String::new() };
    for v in circle_obs {
        if v.net == own_net { continue; }
        let min_d = hw + v.r;
        if point_seg_dist2(v.x, v.y, &stub_seg) < min_d * min_d {
            return true;
        }
    }
    false
}

/// Squared minimum distance between two line segments.
fn segments_min_dist2(
    ax1: f64, ay1: f64, ax2: f64, ay2: f64,
    bx1: f64, by1: f64, bx2: f64, by2: f64,
) -> f64 {
    // Check if segments intersect (distance = 0)
    if segments_intersect(ax1, ay1, ax2, ay2, bx1, by1, bx2, by2) {
        return 0.0;
    }
    // Min of point-to-segment distances for all 4 endpoint combinations
    let sa = Seg { x1: ax1, y1: ay1, x2: ax2, y2: ay2, half_w: 0.0, net: String::new() };
    let sb = Seg { x1: bx1, y1: by1, x2: bx2, y2: by2, half_w: 0.0, net: String::new() };
    let d1 = point_seg_dist2(ax1, ay1, &sb);
    let d2 = point_seg_dist2(ax2, ay2, &sb);
    let d3 = point_seg_dist2(bx1, by1, &sa);
    let d4 = point_seg_dist2(bx2, by2, &sa);
    d1.min(d2).min(d3).min(d4)
}

/// Do two line segments intersect?
fn segments_intersect(
    ax1: f64, ay1: f64, ax2: f64, ay2: f64,
    bx1: f64, by1: f64, bx2: f64, by2: f64,
) -> bool {
    let cross = |ox: f64, oy: f64, dx: f64, dy: f64, px: f64, py: f64| -> f64 {
        dx * (py - oy) - dy * (px - ox)
    };
    let dx_a = ax2 - ax1;
    let dy_a = ay2 - ay1;
    let dx_b = bx2 - bx1;
    let dy_b = by2 - by1;
    let d1 = cross(ax1, ay1, dx_a, dy_a, bx1, by1);
    let d2 = cross(ax1, ay1, dx_a, dy_a, bx2, by2);
    let d3 = cross(bx1, by1, dx_b, dy_b, ax1, ay1);
    let d4 = cross(bx1, by1, dx_b, dy_b, ax2, ay2);
    if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
        return true;
    }
    false
}

/// Squared distance from a point to a line segment.
fn point_seg_dist2(px: f64, py: f64, s: &Seg) -> f64 {
    let dx = s.x2 - s.x1;
    let dy = s.y2 - s.y1;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-20 {
        let ex = px - s.x1;
        let ey = py - s.y1;
        return ex * ex + ey * ey;
    }
    let t = ((px - s.x1) * dx + (py - s.y1) * dy) / l2;
    let t = t.clamp(0.0, 1.0);
    let qx = s.x1 + t * dx;
    let qy = s.y1 + t * dy;
    let ex = px - qx;
    let ey = py - qy;
    ex * ex + ey * ey
}

/// Place power-plane drop vias for any net that has a plane layer entry in
/// `plane_map`.
///
/// `plane_map` maps net name → plane layer name (e.g.
/// `{"GND": "In2.Cu", "+3V3": "In3.Cu"}`). Nets not in the map are skipped;
/// they are assumed to be routed as ordinary signals.
///
/// Pads with `layer == 255` are through-hole and already connect all layers,
/// so no extra via is needed. SMD pads with `layer == 3` are on B.Cu, all
/// other SMD pads are treated as F.Cu.
///
/// `stackup` is consulted only for padstack geometry — `padstacks[0]` is the
/// BGA microvia added in Phase 1 (0.25 mm pad, 0.15 mm drill, 0.09 mm
/// clearance). Phase 5 tries this microvia IN-PAD first, then falls back to
/// an expanded radial search with a larger through-via padstack.
/// Result of power via placement: vias + stub traces connecting radial vias
/// back to their source pads on the outer copper layer.
pub struct PowerViaResult {
    pub vias: Vec<ViaResult>,
    /// Short trace stubs from pad center to radial via position (same net,
    /// same outer layer, microvia width).  Without these, radial power vias
    /// are "dangling" on the outer layer.
    pub stubs: Vec<RouteResult>,
}

/// Optional board boundary for filtering out off-board pads.
pub struct BoardBounds {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
}

pub fn place_power_vias(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
) -> PowerViaResult {
    place_power_vias_bounded(routes, existing_vias, pad_positions, plane_map, stackup, None)
}

pub fn place_power_vias_bounded(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
    stackup: &Stackup,
    board_bounds: Option<&BoardBounds>,
) -> PowerViaResult {
    // ------------------------------------------------------------------
    // Padstack catalog
    // ------------------------------------------------------------------
    // Phase 1 puts the BGA microvia at index 0 of the default stackup.
    // For robustness we still fall back to hard-coded defaults if the
    // caller passed a stackup without any padstacks.
    let micro_pad_d = stackup.padstacks.get(0).map(|p| p.pad_diameter).unwrap_or(0.25);
    let micro_drill = stackup.padstacks.get(0).map(|p| p.drill).unwrap_or(0.15);
    let micro_clear = stackup.padstacks.get(0).map(|p| p.clearance).unwrap_or(0.09);

    // Standard (through) via — index 1 in the default catalog.
    let std_pad_d = stackup.padstacks.get(1).map(|p| p.pad_diameter).unwrap_or(0.45);
    let std_drill = stackup.padstacks.get(1).map(|p| p.drill).unwrap_or(0.20);
    let std_clear = stackup.padstacks.get(1).map(|p| p.clearance).unwrap_or(0.15);

    // Determinism: HashMap iteration order is unstable. Sort by net name so
    // obstacle placement (and thus subsequent via positions) is reproducible.
    let mut pad_positions_sorted: Vec<_> = pad_positions.iter().collect();
    pad_positions_sorted.sort_by(|a, b| a.0.cmp(b.0));

    // ------------------------------------------------------------------
    // Build initial 2D obstacle set
    // ------------------------------------------------------------------
    let mut rect_obs: Vec<Obs> = Vec::new();
    for (net, pads) in &pad_positions_sorted {
        // Net name used for "ignore own net" matching. The Python pipeline
        // rekeys plane-backed nets to `__pad_obstacle__<real>` so the signal
        // router treats them as avoid-only. We strip that prefix here so a
        // power via on the same real net (e.g. GND) does NOT trip over its
        // own pad obstacles.
        //
        // `__pth_obstacle__...` and `__pad_obstacle__nonet_...` /
        // `__pad_obstacle__unconnected-(...)` / `__pad_obstacle__Net-(...)`
        // stand-ins remain distinct — they're not same-net with anything.
        let obs_net = if let Some(rest) = net.strip_prefix("__pad_obstacle__") {
            if rest.starts_with("nonet_")
                || rest.starts_with("unconnected-(")
                || rest.starts_with("Net-(")
            {
                (*net).clone()
            } else {
                rest.to_string()
            }
        } else if net.starts_with("__pth_obstacle__") {
            (*net).clone()
        } else {
            (*net).clone()
        };
        for &(x, y, hw, hh, _layer, _, _) in *pads {
            rect_obs.push(Obs {
                x_min: x - hw,
                y_min: y - hh,
                x_max: x + hw,
                y_max: y + hh,
                net: obs_net.clone(),
            });
        }
    }
    // Trace segments as real segments so we can do capsule-vs-circle
    // clearance. AABB-based checks over-approximate diagonal traces and
    // block the whole BGA area.
    let mut seg_obs: Vec<Seg> = Vec::new();
    for r in routes {
        let hw = r.width / 2.0;
        for w in r.points.windows(2) {
            let (x1, y1) = w[0];
            let (x2, y2) = w[1];
            seg_obs.push(Seg {
                x1,
                y1,
                x2,
                y2,
                half_w: hw,
                net: r.net_name.clone(),
            });
        }
    }
    // Pre-existing vias as circular keepouts
    let mut circle_obs: Vec<Keepout> = Vec::new();
    for v in existing_vias {
        circle_obs.push(Keepout {
            x: v.x,
            y: v.y,
            r: v.diameter / 2.0,
            net: v.net_name.clone(),
        });
    }

    // Clearance check: circle at (cx, cy) with padstack clearance `clear`.
    // Its keep-out radius is `pad_radius + clear`; a foreign obstacle must
    // stay at least `clear` away from the pad edge.
    //
    // Returns Ok(()) on success or Err(reason_string) identifying which
    // obstacle blocked — the error string is used for diagnostic logging
    // when all attempts fail.
    let fits_debug = |cx: f64,
                      cy: f64,
                      pad_r: f64,
                      clear: f64,
                      own_net: &str,
                      rect_obs: &[Obs],
                      seg_obs: &[Seg],
                      circle_obs: &[Keepout]|
     -> Result<(), String> {
        let keep_r = pad_r + clear;
        // Rectangular pad obstacles
        for o in rect_obs {
            if o.net == own_net {
                continue;
            }
            if circle_vs_rect(cx, cy, keep_r, o) {
                return Err(format!(
                    "rect {} @ ({:.3}..{:.3}, {:.3}..{:.3})",
                    o.net, o.x_min, o.x_max, o.y_min, o.y_max
                ));
            }
        }
        // Trace segment obstacles — capsule-vs-circle
        for s in seg_obs {
            if s.net == own_net {
                continue;
            }
            let min_d = keep_r + s.half_w;
            if point_seg_dist2(cx, cy, s) < min_d * min_d {
                return Err(format!(
                    "seg {} ({:.3},{:.3})→({:.3},{:.3}) hw={:.3}",
                    s.net, s.x1, s.y1, s.x2, s.y2, s.half_w
                ));
            }
        }
        // Circular via keepouts
        for v in circle_obs {
            if v.net == own_net {
                continue;
            }
            let d2 = (cx - v.x).powi(2) + (cy - v.y).powi(2);
            let min_d = pad_r + v.r + clear;
            if d2 < min_d * min_d {
                return Err(format!(
                    "via {} @ ({:.3}, {:.3}) r={:.3}",
                    v.net, v.x, v.y, v.r
                ));
            }
        }
        Ok(())
    };
    let fits = |cx: f64,
                cy: f64,
                pad_r: f64,
                clear: f64,
                own_net: &str,
                rect_obs: &[Obs],
                seg_obs: &[Seg],
                circle_obs: &[Keepout]|
     -> bool {
        fits_debug(cx, cy, pad_r, clear, own_net, rect_obs, seg_obs, circle_obs).is_ok()
    };

    // Expanded radial fallback: 8 radii × 8 octilinear angles (0°/45°/90°/etc).
    // Must use only octilinear angles so stub traces are at 45° increments.
    let radii: [f64; 8] = [0.3, 0.4, 0.5, 0.6, 0.7, 0.85, 1.0, 1.25];
    let angle_count: usize = 8;

    let mut result_vias: Vec<ViaResult> = Vec::new();
    let mut result_stubs: Vec<RouteResult> = Vec::new();
    let mut failed_pads: usize = 0;
    let mut microvia_in_pad_hits: usize = 0;
    let mut radial_hits: usize = 0;

    for (net_name, pads) in &pad_positions_sorted {
        // The Python pipeline rekeys plane-backed nets (GND, +3V3) from their
        // real net name to `__pad_obstacle__<net>` so the signal router
        // treats those pads as obstacles rather than routing them. Strip the
        // prefix before consulting plane_map, and emit the resulting via on
        // the ORIGINAL net name so it shows up in the correct KiCad net.
        let real_net: String = if let Some(stripped) =
            net_name.strip_prefix("__pad_obstacle__")
        {
            stripped.to_string()
        } else {
            (*net_name).clone()
        };
        let plane_layer = match plane_map.get(&real_net) {
            Some(p) => p,
            None => continue, // not a plane-connected net
        };

        for &(px, py, _, _, layer, _, _) in *pads {
            // PTH pads already connect F.Cu ↔ B.Cu through the plane layers.
            if layer == 255 {
                continue;
            }
            // Skip pads outside the board boundary — their power vias would
            // be dangling because the zone fill can't reach them.
            if let Some(bb) = board_bounds {
                if px < bb.x_min || px > bb.x_max || py < bb.y_min || py > bb.y_max {
                    continue;
                }
            }
            let copper_layer = if layer == 3 { "B.Cu" } else { "F.Cu" };

            // --- 1. Microvia IN-PAD first ---------------------------------
            // At 0.5 mm BGA pitch the microvia (0.25 mm pad + 0.09 mm
            // clearance) fits where the standard via cannot.
            if fits(
                px,
                py,
                micro_pad_d / 2.0,
                micro_clear,
                &real_net,
                &rect_obs,
                &seg_obs,
                &circle_obs,
            ) {
                result_vias.push(ViaResult {
                    net_name: real_net.clone(),
                    x: px,
                    y: py,
                    diameter: micro_pad_d,
                    drill: micro_drill,
                    layers: (copper_layer.to_string(), plane_layer.clone()),
                });
                // Anchor stub: a minimal-length trace from the via position so
                // KiCad DRC sees the via as connected on the outer copper layer.
                // Without this, in-pad vias are "dangling" when the pad they
                // sit on lacks a net assignment (power net sync issue).
                result_stubs.push(RouteResult {
                    net_name: real_net.clone(),
                    points: vec![(px, py), (px + 0.001, py)],
                    layer: copper_layer.to_string(),
                    width: micro_pad_d,
                });
                circle_obs.push(Keepout {
                    x: px,
                    y: py,
                    r: micro_pad_d / 2.0,
                    net: real_net.clone(),
                });
                microvia_in_pad_hits += 1;
                continue;
            }

            // --- 2. Expanded radial search, smallest padstack first -------
            // At each (radius, angle) try microvia, then standard via.
            let candidates: [(f64, f64, f64); 2] = [
                (micro_pad_d, micro_drill, micro_clear),
                (std_pad_d, std_drill, std_clear),
            ];
            let mut placed = false;
            'outer: for &radius in &radii {
                for i in 0..angle_count {
                    let angle = (i as f64) * (360.0 / angle_count as f64);
                    let rad = angle.to_radians();
                    let vx = px + radius * rad.cos();
                    let vy = py + radius * rad.sin();
                    for &(pad_d, drill, clear) in &candidates {
                        if fits(vx, vy, pad_d / 2.0, clear, &real_net, &rect_obs, &seg_obs, &circle_obs) {
                            // Check the stub trace from pad to via doesn't cross
                            // any foreign obstacle — this prevents power via stubs
                            // from shorting across BGA pads of a different net.
                            let stub_hw = micro_pad_d / 2.0;
                            if stub_crosses_foreign(
                                px, py, vx, vy, stub_hw,
                                &real_net, &rect_obs, &seg_obs, &circle_obs,
                            ) {
                                continue; // try next candidate padstack or angle
                            }
                            result_vias.push(ViaResult {
                                net_name: real_net.clone(),
                                x: vx,
                                y: vy,
                                diameter: pad_d,
                                drill,
                                layers: (copper_layer.to_string(), plane_layer.clone()),
                            });
                            // Stub trace from pad center to radial via on the
                            // outer copper layer so the via isn't "dangling".
                            result_stubs.push(RouteResult {
                                net_name: real_net.clone(),
                                points: vec![(px, py), (vx, vy)],
                                layer: copper_layer.to_string(),
                                width: micro_pad_d,  // match microvia pad diameter
                            });
                            circle_obs.push(Keepout {
                                x: vx,
                                y: vy,
                                r: pad_d / 2.0,
                                net: real_net.clone(),
                            });
                            placed = true;
                            radial_hits += 1;
                            break 'outer;
                        }
                    }
                }
            }

            if !placed {
                failed_pads += 1;
                // Diagnostic: first few failures include what blocked the
                // in-pad attempt so we can see whether it was a neighbour
                // pad, a trace, or a previously placed via.
                if failed_pads <= 5 {
                    let in_pad_reason = fits_debug(
                        px,
                        py,
                        micro_pad_d / 2.0,
                        micro_clear,
                        &real_net,
                        &rect_obs,
                        &seg_obs,
                        &circle_obs,
                    )
                    .err()
                    .unwrap_or_else(|| "<ok>".into());
                    eprintln!(
                        "  power_vias: failed to place via for {} pad at ({:.3}, {:.3}) — in-pad blocked by {}",
                        real_net, px, py, in_pad_reason
                    );
                } else {
                    eprintln!(
                        "  power_vias: failed to place via for {} pad at ({:.3}, {:.3})",
                        real_net, px, py
                    );
                }
            }
        }
    }

    eprintln!(
        "  power_vias: {} in-pad microvias, {} radial ({} stubs), {} failed",
        microvia_in_pad_hits, radial_hits, result_stubs.len(), failed_pads
    );

    PowerViaResult {
        vias: result_vias,
        stubs: result_stubs,
    }
}

/// Distance from point (px, py) to line segment (sx,sy)→(ex,ey).
#[cfg(test)]
pub(crate) fn point_to_seg_dist(px: f64, py: f64, sx: f64, sy: f64, ex: f64, ey: f64) -> f64 {
    let dx = ex - sx;
    let dy = ey - sy;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return ((px - sx).powi(2) + (py - sy).powi(2)).sqrt();
    }
    let t = ((px - sx) * dx + (py - sy) * dy) / l2;
    let t = t.clamp(0.0, 1.0);
    ((px - sx - t * dx).powi(2) + (py - sy - t * dy).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gnd_plane_map() -> HashMap<String, String> {
        let mut m = HashMap::new();
        m.insert("GND".to_string(), "In2.Cu".to_string());
        m.insert("+3V3".to_string(), "In3.Cu".to_string());
        m
    }

    #[test]
    fn places_gnd_via_near_smd_pad() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(!pv.vias.is_empty(), "should place at least one GND via");
        let via = &pv.vias[0];
        let dist = ((via.x - 10.0).powi(2) + (via.y - 10.0).powi(2)).sqrt();
        assert!(dist < 2.0, "via should be near the GND pad, dist={}", dist);
        assert_eq!(via.layers, ("F.Cu".to_string(), "In2.Cu".to_string()));
    }

    #[test]
    fn places_3v3_via_near_smd_pad() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("+3V3".to_string(), vec![(5.0, 5.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(!pv.vias.is_empty(), "should place at least one +3V3 via");
        let via = &pv.vias[0];
        assert_eq!(via.net_name, "+3V3");
        assert_eq!(via.layers, ("F.Cu".to_string(), "In3.Cu".to_string()));
    }

    #[test]
    fn bcu_pad_emits_bcu_to_plane_via() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 3u8, 0u8, 0.0)]);
        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(!pv.vias.is_empty(), "should place at least one GND via");
        let via = &pv.vias[0];
        assert_eq!(via.layers, ("B.Cu".to_string(), "In2.Cu".to_string()));
    }

    #[test]
    fn skips_pth_pads() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 255u8, 0u8, 0.0)]);
        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(pv.vias.is_empty(), "PTH pads already connect all layers");
    }

    #[test]
    fn skips_nets_without_plane() {
        // +5V has no plane entry → should get no power vias.
        let mut pad_positions = HashMap::new();
        pad_positions.insert("+5V".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        assert!(pv.vias.is_empty(), "+5V has no plane, should not place via");
    }

    #[test]
    fn respects_clearance_from_traces() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let routes = vec![crate::router::RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(10.3, 8.0), (10.3, 12.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }];
        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&routes, &[], &pad_positions, &gnd_plane_map(), &stackup);
        if !pv.vias.is_empty() {
            let via = &pv.vias[0];
            let trace_dist = point_to_seg_dist(via.x, via.y, 10.3, 8.0, 10.3, 12.0);
            assert!(trace_dist > 0.05, "via too close to trace: {}", trace_dist);
        }
    }

    #[test]
    fn microvia_in_pad_for_dense_bga() {
        // Simulate a dense BGA: the target GND pad surrounded by four
        // foreign-net neighbour pads at 0.5 mm pitch. The standard via
        // (0.45 mm + 0.15 mm clearance) cannot fit anywhere in a radial
        // fan without colliding, but the microvia (0.25 mm + 0.09 mm)
        // fits IN-PAD.
        let mut pad_positions = HashMap::new();
        pad_positions.insert(
            "GND".to_string(),
            vec![(10.0, 10.0, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI1".to_string(),
            vec![(10.5, 10.0, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI2".to_string(),
            vec![(9.5, 10.0, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI3".to_string(),
            vec![(10.0, 10.5, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );
        pad_positions.insert(
            "NEI4".to_string(),
            vec![(10.0, 9.5, 0.125, 0.125, 0u8, 0u8, 0.0)],
        );

        let stackup = Stackup::default_4layer();
        let pv = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map(), &stackup);
        let gnd_via = pv.vias.iter().find(|v| v.net_name == "GND");
        assert!(gnd_via.is_some(), "should place GND via in dense BGA pad");
        let v = gnd_via.unwrap();
        // Must be the microvia, placed IN-PAD.
        assert!((v.x - 10.0).abs() < 1e-9);
        assert!((v.y - 10.0).abs() < 1e-9);
        assert!((v.diameter - 0.25).abs() < 1e-9, "diameter={}", v.diameter);
        // In-pad via generates an anchor stub so KiCad DRC sees it as connected
        assert_eq!(pv.stubs.len(), 1, "in-pad via should have anchor stub");
    }
}

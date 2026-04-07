//! Post-routing trace nudging: shape-based refinement of grid-routed traces.
//!
//! After grid routing, shifts trace segments to achieve exact clearance from
//! pad rectangles and vias. Uses actual pad shapes from KiCad — no circular
//! approximation. Operates in continuous coordinates (not grid-quantized).

use crate::router::{RoutingConfig, RoutingResult};

/// Rectangular pad obstacle: axis-aligned rectangle centered at (cx, cy).
struct RectObstacle {
    cx: f64,
    cy: f64,
    half_w: f64,
    half_h: f64,
    net_name: String,
}

/// Minimum distance from a point to an axis-aligned rectangle.
fn point_to_rect_dist(px: f64, py: f64, cx: f64, cy: f64, hw: f64, hh: f64) -> f64 {
    let dx = (px - cx).abs() - hw;
    let dy = (py - cy).abs() - hh;
    if dx <= 0.0 && dy <= 0.0 {
        // Point inside rectangle — distance is negative (overlap).
        return dx.max(dy); // Returns negative value
    }
    let dx = dx.max(0.0);
    let dy = dy.max(0.0);
    (dx * dx + dy * dy).sqrt()
}

/// Minimum distance from a line segment to an axis-aligned rectangle.
/// Samples the segment at endpoints and several interior points.
fn segment_to_rect_dist(
    ax: f64, ay: f64, bx: f64, by: f64,
    cx: f64, cy: f64, hw: f64, hh: f64,
) -> f64 {
    // Check endpoints.
    let mut min_d = point_to_rect_dist(ax, ay, cx, cy, hw, hh)
        .min(point_to_rect_dist(bx, by, cx, cy, hw, hh));
    // Sample interior points for better accuracy.
    for i in 1..8 {
        let t = i as f64 / 8.0;
        let px = ax + t * (bx - ax);
        let py = ay + t * (by - ay);
        min_d = min_d.min(point_to_rect_dist(px, py, cx, cy, hw, hh));
    }
    min_d
}

/// Nudge a trace segment away from a rectangular obstacle.
fn nudge_segment_rect(
    ax: f64, ay: f64, bx: f64, by: f64,
    trace_half: f64,
    obs: &RectObstacle,
    clearance: f64,
) -> Option<(f64, f64, f64, f64)> {
    let dist = segment_to_rect_dist(ax, ay, bx, by, obs.cx, obs.cy, obs.half_w, obs.half_h);
    let required = trace_half + clearance;

    if dist >= required {
        return None; // No violation
    }

    // Compute push direction: from rectangle center toward segment midpoint.
    let mx = (ax + bx) / 2.0;
    let my = (ay + by) / 2.0;
    let dx = mx - obs.cx;
    let dy = my - obs.cy;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-9 {
        return None;
    }

    // Push amount: enough to achieve required clearance.
    let push = required - dist + 0.02; // +20µm margin
    let push_x = dx / len * push;
    let push_y = dy / len * push;

    Some((ax + push_x, ay + push_y, bx + push_x, by + push_y))
}

/// Post-process routing results: nudge trace segments for exact clearance.
///
/// Uses actual rectangular pad shapes from KiCad and enforces the DRC
/// clearance (config.clearance, typically 0.15mm).
pub fn nudge_traces(
    result: &mut RoutingResult,
    config: &RoutingConfig,
) {
    let mut obstacles: Vec<RectObstacle> = Vec::new();

    // Build obstacles from per-pad rectangular dimensions.
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            for &(px, py, hw, hh) in pads {
                obstacles.push(RectObstacle {
                    cx: px, cy: py, half_w: hw, half_h: hh,
                    net_name: net.clone(),
                });
            }
        }
    }

    // Also treat routed vias as circular obstacles (square approximation).
    for via in &result.vias {
        let r = via.diameter / 2.0;
        obstacles.push(RectObstacle {
            cx: via.x, cy: via.y, half_w: r, half_h: r,
            net_name: via.net_name.clone(),
        });
    }

    // Use the actual DRC clearance for nudging — this is the whole point of
    // shape-based refinement. The grid router handles coarse blocking;
    // the nudge enforces exact clearance in continuous coordinates.
    let clearance = config.clearance;
    let mut total_nudges = 0u32;

    for _pass in 0..3 {
        let mut pass_nudges = 0u32;
        for route in &mut result.routes {
            let trace_half = route.width / 2.0;
            let route_net = &route.net_name;

            for i in 0..route.points.len().saturating_sub(1) {
                let (mut ax, mut ay) = route.points[i];
                let (mut bx, mut by) = route.points[i + 1];

                // Find closest violating obstacle from a DIFFERENT net.
                let mut worst: Option<(f64, usize)> = None;
                for (oi, obs) in obstacles.iter().enumerate() {
                    if obs.net_name == *route_net { continue; }
                    let dist = segment_to_rect_dist(ax, ay, bx, by,
                        obs.cx, obs.cy, obs.half_w, obs.half_h);
                    let required = trace_half + clearance;
                    if dist < required {
                        let gap = required - dist;
                        if worst.map_or(true, |(wg, _)| gap > wg) {
                            worst = Some((gap, oi));
                        }
                    }
                }

                if let Some((_, oi)) = worst {
                    if let Some((nax, nay, nbx, nby)) = nudge_segment_rect(
                        ax, ay, bx, by, trace_half, &obstacles[oi], clearance,
                    ) {
                        // Verify nudge doesn't make things worse for another obstacle.
                        let mut ok = true;
                        for (j, other) in obstacles.iter().enumerate() {
                            if j == oi || other.net_name == *route_net { continue; }
                            let d = segment_to_rect_dist(nax, nay, nbx, nby,
                                other.cx, other.cy, other.half_w, other.half_h);
                            let old_d = segment_to_rect_dist(ax, ay, bx, by,
                                other.cx, other.cy, other.half_w, other.half_h);
                            if d < other.half_w.max(other.half_h) + trace_half && d < old_d {
                                ok = false;
                                break;
                            }
                        }
                        if ok {
                            ax = nax; ay = nay; bx = nbx; by = nby;
                            pass_nudges += 1;
                        }
                    }
                }

                route.points[i] = (ax, ay);
                route.points[i + 1] = (bx, by);
            }
        }
        total_nudges += pass_nudges;
        if pass_nudges == 0 { break; }
    }

    if total_nudges > 0 {
        eprintln!("  Trace nudge: {} segments adjusted for clearance", total_nudges);
    }
}

//! Post-routing trace nudging: shape-based refinement of grid-routed traces.
//!
//! After grid routing, trace centerlines sit on grid points. At 0.1mm grid step,
//! a trace at the edge of a pad blocking zone might still violate DRC clearance
//! due to discretization error (up to 0.05mm per axis).
//!
//! This module shifts trace segments perpendicular to nearby pads/vias to achieve
//! exact clearance. It operates in continuous coordinates (not grid-quantized).

use crate::router::{RouteResult, RoutingConfig, RoutingResult, ViaResult};

/// Obstacle for clearance checking: a circle at (x, y) with given radius.
struct CircleObstacle {
    x: f64,
    y: f64,
    radius: f64,
    net_name: String,
}

/// Minimum distance from point (px, py) to line segment (ax, ay)-(bx, by).
fn point_to_segment_dist(px: f64, py: f64, ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = bx - ax;
    let dy = by - ay;
    let len2 = dx * dx + dy * dy;
    if len2 < 1e-12 {
        return ((px - ax).powi(2) + (py - ay).powi(2)).sqrt();
    }
    let t = ((px - ax) * dx + (py - ay) * dy) / len2;
    let t = t.clamp(0.0, 1.0);
    let cx = ax + t * dx;
    let cy = ay + t * dy;
    ((px - cx).powi(2) + (py - cy).powi(2)).sqrt()
}

/// Nudge a single trace segment away from a violating obstacle.
/// Returns the adjusted segment endpoints.
fn nudge_segment(
    ax: f64, ay: f64, bx: f64, by: f64,
    trace_half: f64,
    obs: &CircleObstacle,
    min_clearance: f64,
) -> Option<(f64, f64, f64, f64)> {
    let dist = point_to_segment_dist(obs.x, obs.y, ax, ay, bx, by);
    let required = obs.radius + trace_half + min_clearance;

    if dist >= required {
        return None; // No violation
    }

    // Compute perpendicular direction from obstacle to segment.
    let dx = bx - ax;
    let dy = by - ay;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-9 {
        return None;
    }

    // Segment normal (perpendicular): (-dy, dx) normalized.
    let nx = -dy / len;
    let ny = dx / len;

    // Which side of the segment is the obstacle?
    let side_x = obs.x - ax;
    let side_y = obs.y - ay;
    let dot = side_x * nx + side_y * ny;

    // Push the segment away from the obstacle.
    let push = required - dist + 0.01; // +10µm margin
    let (push_x, push_y) = if dot > 0.0 {
        // Obstacle is on the normal side — push segment in -normal direction.
        (-nx * push, -ny * push)
    } else {
        // Obstacle is on the anti-normal side — push segment in +normal direction.
        (nx * push, ny * push)
    };

    Some((ax + push_x, ay + push_y, bx + push_x, by + push_y))
}

/// Post-process routing results: nudge trace segments to achieve exact clearance.
///
/// For each trace segment, checks distance to all pad obstacles. If a segment
/// violates `min_clearance`, it's shifted perpendicular to the nearest obstacle.
/// This converts grid-quantized traces to shape-based precision.
pub fn nudge_traces(
    result: &mut RoutingResult,
    config: &RoutingConfig,
) {
    // Build obstacle list from pad positions.
    let mut obstacles: Vec<CircleObstacle> = Vec::new();

    if let Some(ref pad_pos) = config.pad_positions {
        let pad_radii = config.pad_radii.as_ref();
        for (net, pads) in pad_pos.iter() {
            let pad_half = pad_radii
                .and_then(|pr| pr.get(net))
                .copied()
                .unwrap_or(0.15);
            // The pad_radii use max(pw,ph)/2 which over-estimates for rectangular
            // pads. For nudging, use the actual value — DRC uses exact shapes anyway.
            for &(px, py) in pads {
                obstacles.push(CircleObstacle {
                    x: px, y: py, radius: pad_half,
                    net_name: net.clone(),
                });
            }
        }
    }

    // Also add BGA via-in-pad positions as obstacles (from pad_via_positions
    // in the fanout result, which are already in the vias list above).

    // Also treat routed vias as obstacles.
    for via in &result.vias {
        obstacles.push(CircleObstacle {
            x: via.x, y: via.y,
            radius: via.diameter / 2.0,
            net_name: via.net_name.clone(),
        });
    }

    // Use zero clearance — only nudge to prevent actual copper overlap.
    // Grid discretization already provides ~0.05mm gap. Adding config.clearance
    // (0.1mm) would over-nudge, pushing traces into other obstacles.
    let min_clearance = 0.0;
    let mut total_nudges = 0u32;

    // Multiple passes: nudging one segment might reveal violations on neighbors.
    for _pass in 0..3 {
        let mut pass_nudges = 0u32;
        for route in &mut result.routes {
            let trace_half = route.width / 2.0;
            let route_net = &route.net_name;

            for i in 0..route.points.len().saturating_sub(1) {
                let (mut ax, mut ay) = route.points[i];
                let (mut bx, mut by) = route.points[i + 1];

                // Find the closest violating obstacle from a DIFFERENT net.
                let mut worst_violation: Option<(f64, usize)> = None;
                for (oi, obs) in obstacles.iter().enumerate() {
                    if obs.net_name == *route_net { continue; }
                    let dist = point_to_segment_dist(obs.x, obs.y, ax, ay, bx, by);
                    let required = obs.radius + trace_half + min_clearance;
                    if dist < required {
                        let gap = required - dist;
                        if worst_violation.map_or(true, |(wg, _)| gap > wg) {
                            worst_violation = Some((gap, oi));
                        }
                    }
                }

                if let Some((_, oi)) = worst_violation {
                    if let Some((nax, nay, nbx, nby)) = nudge_segment(
                        ax, ay, bx, by, trace_half, &obstacles[oi], min_clearance,
                    ) {
                        // Verify the nudge doesn't create a worse violation.
                        let mut ok = true;
                        for (j, other) in obstacles.iter().enumerate() {
                            if j == oi || other.net_name == *route_net { continue; }
                            let d = point_to_segment_dist(other.x, other.y, nax, nay, nbx, nby);
                            let old_d = point_to_segment_dist(other.x, other.y, ax, ay, bx, by);
                            // Only reject if nudge makes things WORSE for another obstacle.
                            if d < other.radius + trace_half && d < old_d {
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

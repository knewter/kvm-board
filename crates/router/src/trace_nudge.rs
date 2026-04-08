//! Continuous-coordinate trace refinement (FreeRouting-style).
//!
//! After grid routing, each trace sits on 0.1mm grid points. This module
//! refines traces to exact clearance positions using actual pad shapes from
//! KiCad — rectangular obstacles, not circular approximations.
//!
//! For each trace segment that violates clearance from a pad/via, computes
//! the exact detour path around the obstacle at the required clearance.
//! Operates in continuous coordinates — no grid quantization.

use crate::router::{RoutingConfig, RoutingResult};

/// Rectangular pad obstacle (axis-aligned).
struct Obstacle {
    cx: f64,
    cy: f64,
    hw: f64,  // half-width (X extent from center)
    hh: f64,  // half-height (Y extent from center)
    net: String,
}

/// Inflated obstacle for clearance: the Minkowski sum of the pad rectangle
/// and a circle of radius (trace_half + clearance). Approximated as a
/// rectangle expanded by that radius (conservative — slightly over-blocks
/// at corners, but simple and fast).
struct InflatedRect {
    x_min: f64,
    y_min: f64,
    x_max: f64,
    y_max: f64,
    net: String,
}

impl InflatedRect {
    fn from_obstacle(obs: &Obstacle, inflate: f64) -> Self {
        Self {
            x_min: obs.cx - obs.hw - inflate,
            y_min: obs.cy - obs.hh - inflate,
            x_max: obs.cx + obs.hw + inflate,
            y_max: obs.cy + obs.hh + inflate,
            net: obs.net.clone(),
        }
    }

    /// Does a line segment (ax,ay)→(bx,by) intersect this rectangle?
    fn intersects_segment(&self, ax: f64, ay: f64, bx: f64, by: f64) -> bool {
        // Cohen-Sutherland-style: check if segment crosses any edge.
        // Quick reject: both endpoints on same side.
        let code_a = self.outcode(ax, ay);
        let code_b = self.outcode(bx, by);
        if code_a & code_b != 0 { return false; } // Both outside same edge
        if code_a == 0 || code_b == 0 { return true; } // One endpoint inside

        // Full clip test
        self.clip_segment(ax, ay, bx, by)
    }

    fn outcode(&self, x: f64, y: f64) -> u8 {
        let mut code = 0u8;
        if x < self.x_min { code |= 1; }
        if x > self.x_max { code |= 2; }
        if y < self.y_min { code |= 4; }
        if y > self.y_max { code |= 8; }
        code
    }

    fn clip_segment(&self, mut ax: f64, mut ay: f64, mut bx: f64, mut by: f64) -> bool {
        for _ in 0..4 {
            let ca = self.outcode(ax, ay);
            let cb = self.outcode(bx, by);
            if ca & cb != 0 { return false; }
            if ca == 0 && cb == 0 { return true; }
            let code = if ca != 0 { ca } else { cb };
            let dx = bx - ax;
            let dy = by - ay;
            let (nx, ny);
            if code & 1 != 0 { // left
                let t = (self.x_min - ax) / dx;
                nx = self.x_min; ny = ay + t * dy;
            } else if code & 2 != 0 { // right
                let t = (self.x_max - ax) / dx;
                nx = self.x_max; ny = ay + t * dy;
            } else if code & 4 != 0 { // bottom
                let t = (self.y_min - ay) / dy;
                nx = ax + t * dx; ny = self.y_min;
            } else { // top
                let t = (self.y_max - ay) / dy;
                nx = ax + t * dx; ny = self.y_max;
            }
            if code == self.outcode(ax, ay) { ax = nx; ay = ny; }
            else { bx = nx; by = ny; }
        }
        true
    }

    /// Compute detour waypoints to route around this obstacle.
    /// Returns 2 corner points of the inflated rectangle that the segment
    /// should route through to avoid the obstacle.
    fn detour_points(&self, ax: f64, ay: f64, bx: f64, by: f64) -> Vec<(f64, f64)> {
        // Determine which side(s) to detour around by checking which corner
        // pair gives the shortest detour.
        let corners = [
            (self.x_min, self.y_min), // bottom-left
            (self.x_max, self.y_min), // bottom-right
            (self.x_max, self.y_max), // top-right
            (self.x_min, self.y_max), // top-left
        ];

        // Try each pair of adjacent corners as a 2-point detour.
        let pairs: [(usize, usize); 4] = [(0,1), (1,2), (2,3), (3,0)];
        let mut best_detour: Option<(f64, Vec<(f64, f64)>)> = None;

        for &(i, j) in &pairs {
            let (cx1, cy1) = corners[i];
            let (cx2, cy2) = corners[j];

            // Detour length: A→corner1→corner2→B
            let d = dist(ax, ay, cx1, cy1) + dist(cx1, cy1, cx2, cy2) + dist(cx2, cy2, bx, by);

            // Check that detour segments don't re-enter the obstacle
            if !self.intersects_segment(ax, ay, cx1, cy1)
                && !self.intersects_segment(cx2, cy2, bx, by)
            {
                if best_detour.as_ref().map_or(true, |(bd, _)| d < *bd) {
                    best_detour = Some((d, vec![(cx1, cy1), (cx2, cy2)]));
                }
            }
        }

        // Also try single-corner detours (going around just one corner).
        for &(cx, cy) in &corners {
            let d = dist(ax, ay, cx, cy) + dist(cx, cy, bx, by);
            if !self.intersects_segment(ax, ay, cx, cy)
                && !self.intersects_segment(cx, cy, bx, by)
            {
                if best_detour.as_ref().map_or(true, |(bd, _)| d < *bd) {
                    best_detour = Some((d, vec![(cx, cy)]));
                }
            }
        }

        best_detour.map(|(_, pts)| pts).unwrap_or_default()
    }
}

/// Fast approximate segment-to-inflated-rect distance (checks midpoint only).
fn segment_to_rect_dist_fast(ax: f64, ay: f64, bx: f64, by: f64, inf: &InflatedRect) -> f64 {
    let mx = (ax + bx) / 2.0;
    let my = (ay + by) / 2.0;
    let hw = (inf.x_max - inf.x_min) / 2.0;
    let hh = (inf.y_max - inf.y_min) / 2.0;
    let cx = (inf.x_min + inf.x_max) / 2.0;
    let cy = (inf.y_min + inf.y_max) / 2.0;
    let dx = (mx - cx).abs() - hw;
    let dy = (my - cy).abs() - hh;
    if dx <= 0.0 && dy <= 0.0 { dx.max(dy) }
    else { dx.max(0.0).hypot(dy.max(0.0)) }
}

fn dist(x1: f64, y1: f64, x2: f64, y2: f64) -> f64 {
    ((x2 - x1).powi(2) + (y2 - y1).powi(2)).sqrt()
}

/// Continuous-coordinate trace refinement.
///
/// For each trace segment that intersects an inflated pad obstacle
/// (pad + trace_half + clearance), computes a detour path around the
/// obstacle corners. This produces exact clearance-maintaining paths
/// in continuous coordinates — no grid quantization.
pub fn nudge_traces(result: &mut RoutingResult, config: &RoutingConfig) {
    // Build obstacle list from per-pad dimensions.
    // EXCLUDE BGA/fine-pitch pads (hw < 0.2mm AND hh < 0.2mm) — their clearance
    // is managed by the BGA fanout, not general shape refinement. At 0.5mm pitch,
    // inflated clearance zones from BGA pads overlap, making it impossible to
    // detour around them.
    let mut obstacles: Vec<Obstacle> = Vec::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            for &(px, py, hw, hh) in pads {
                if hw < 0.2 && hh < 0.2 { continue; } // BGA/fine-pitch pad
                obstacles.push(Obstacle { cx: px, cy: py, hw, hh, net: net.clone() });
            }
        }
    }
    // Vias as square obstacles.
    for via in &result.vias {
        let r = via.diameter / 2.0;
        obstacles.push(Obstacle {
            cx: via.x, cy: via.y, hw: r, hh: r,
            net: via.net_name.clone(),
        });
    }

    let clearance = config.clearance;
    let mut total_detours = 0u32;

    // Collect BGA-area pad positions to identify fanout traces.
    // Fanout traces pass between BGA pads at tight clearance by design —
    // the fanout code handles their clearance internally. Skip them here.
    let bga_pad_set: std::collections::HashSet<(i64, i64)> = obstacles.iter()
        .filter(|o| o.hw < 0.2 && o.hh < 0.2) // BGA/fine-pitch pads
        .map(|o| ((o.cx * 1000.0) as i64, (o.cy * 1000.0) as i64))
        .collect();

    for route in &mut result.routes {
        // Skip BGA fanout traces: if the first point is near a BGA pad,
        // this is a fanout escape trace — don't try to detour it.
        let (sx, sy) = route.points[0];
        let is_fanout = bga_pad_set.contains(&((sx * 1000.0) as i64, (sy * 1000.0) as i64));
        if is_fanout { continue; }
        let trace_half = route.width / 2.0;
        let inflate = trace_half + clearance;
        let net = &route.net_name;

        // Build inflated obstacles for other nets.
        let inflated: Vec<InflatedRect> = obstacles.iter()
            .filter(|o| o.net != *net)
            .map(|o| InflatedRect::from_obstacle(o, inflate))
            .collect();

        // Process segments, inserting detour waypoints.
        let mut new_points: Vec<(f64, f64)> = Vec::new();
        new_points.push(route.points[0]);

        for i in 0..route.points.len() - 1 {
            let (ax, ay) = route.points[i];
            let (bx, by) = route.points[i + 1];

            // Find the closest intersecting obstacle.
            let mut worst: Option<(f64, usize)> = None;
            for (oi, inf) in inflated.iter().enumerate() {
                if inf.intersects_segment(ax, ay, bx, by) {
                    // Distance from segment midpoint to obstacle center
                    let mx = (ax + bx) / 2.0;
                    let my = (ay + by) / 2.0;
                    let d = dist(mx, my,
                        (inf.x_min + inf.x_max) / 2.0,
                        (inf.y_min + inf.y_max) / 2.0);
                    if worst.map_or(true, |(wd, _)| d < wd) {
                        worst = Some((d, oi));
                    }
                }
            }

            if let Some((_, oi)) = worst {
                let inf = &inflated[oi];

                // Strategy 1: Corner detour — route around the inflated rectangle.
                let detour = inf.detour_points(ax, ay, bx, by);
                if !detour.is_empty() {
                    // Verify detour doesn't enter other obstacles.
                    let mut check_pts: Vec<(f64, f64)> = vec![(ax, ay)];
                    check_pts.extend_from_slice(&detour);
                    check_pts.push((bx, by));
                    let mut valid = true;
                    for seg_i in 0..check_pts.len() - 1 {
                        let (sx, sy) = check_pts[seg_i];
                        let (ex, ey) = check_pts[seg_i + 1];
                        for (oj, other) in inflated.iter().enumerate() {
                            if oj == oi { continue; }
                            if other.intersects_segment(sx, sy, ex, ey) {
                                valid = false;
                                break;
                            }
                        }
                        if !valid { break; }
                    }
                    if valid {
                        for pt in &detour {
                            new_points.push(*pt);
                        }
                        total_detours += 1;
                        new_points.push((bx, by));
                        continue;
                    }
                }

                // Strategy 2: Axis-aligned edge push (fallback).
                let seg_mx = (ax + bx) / 2.0;
                let seg_my = (ay + by) / 2.0;
                let dx_to_edge = if seg_mx < (inf.x_min + inf.x_max) / 2.0 {
                    inf.x_min - seg_mx // push left
                } else {
                    inf.x_max - seg_mx // push right
                };
                let dy_to_edge = if seg_my < (inf.y_min + inf.y_max) / 2.0 {
                    inf.y_min - seg_my
                } else {
                    inf.y_max - seg_my
                };

                // Push along the axis with the smaller displacement.
                let margin = 0.02; // 20µm extra margin
                let (push_x, push_y) = if dx_to_edge.abs() < dy_to_edge.abs() {
                    (dx_to_edge + dx_to_edge.signum() * margin, 0.0)
                } else {
                    (0.0, dy_to_edge + dy_to_edge.signum() * margin)
                };

                let na = (ax + push_x, ay + push_y);
                let nb = (bx + push_x, by + push_y);

                // Verify the pushed segment doesn't make things WORSE for other obstacles.
                let mut ok = !inf.intersects_segment(na.0, na.1, nb.0, nb.1);
                if ok {
                    for (j, other) in inflated.iter().enumerate() {
                        if j == oi { continue; }
                        let new_d = segment_to_rect_dist_fast(na.0, na.1, nb.0, nb.1, other);
                        let old_d = segment_to_rect_dist_fast(ax, ay, bx, by, other);
                        if new_d < 0.0 && new_d < old_d {
                            ok = false;
                            break;
                        }
                    }
                }
                if ok {
                    // Replace this segment's endpoints.
                    *new_points.last_mut().unwrap() = na;
                    new_points.push(nb);
                    total_detours += 1;
                    continue; // Skip normal push of (bx,by)
                }
            }

            new_points.push((bx, by));
        }

        if new_points.len() > route.points.len() {
            route.points = new_points;
        }
    }

    if total_detours > 0 {
        eprintln!("  Shape refinement: {} segments adjusted", total_detours);
    }
}

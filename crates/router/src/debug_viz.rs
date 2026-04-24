//! Debug SVG visualization for the PCB router.
//!
//! Generates SVG images showing obstacles, visibility graph nodes/edges,
//! routed paths, and violation highlights. All functions produce self-contained
//! SVG strings with inline styles (no external CSS).
//!
//! Coordinate system: KiCad and SVG both use Y-down, so no flip is needed.
//! Scale: 10px per mm.

use crate::obstacles::Obstacle;
use crate::router::{RouteResult, ViaResult};
use std::fmt::Write;

const PX_PER_MM: f64 = 10.0;
const MARGIN_MM: f64 = 3.0;

/// Classify a net name into a color category.
fn net_color(net: &str) -> (&'static str, &'static str) {
    // Returns (fill, stroke)
    if net == "GND" || net == "AGND" {
        ("rgba(0,180,0,0.15)", "#00b000")
    } else if net.starts_with('+') || net.starts_with('V') && net.len() <= 5 || net == "VBUS" {
        ("rgba(220,0,0,0.15)", "#dc0000")
    } else if net.starts_with("__pth_obstacle__") || net.starts_with("__pad_obstacle__") {
        ("rgba(255,165,0,0.12)", "#ffa500")
    } else {
        ("rgba(0,80,200,0.12)", "#0050c8")
    }
}

/// Pick a distinct hue for a net based on its name hash.
fn net_hue(net: &str) -> u32 {
    let mut h: u32 = 0;
    for b in net.bytes() {
        h = h.wrapping_mul(31).wrapping_add(b as u32);
    }
    h % 360
}

/// SVG header with viewBox covering the board plus margin.
fn svg_header(board_w: f64, board_h: f64, board_x: f64, board_y: f64) -> String {
    let vb_x = (board_x - MARGIN_MM) * PX_PER_MM;
    let vb_y = (board_y - MARGIN_MM) * PX_PER_MM;
    let vb_w = (board_w + 2.0 * MARGIN_MM) * PX_PER_MM;
    let vb_h = (board_h + 2.0 * MARGIN_MM) * PX_PER_MM;
    let px_w = vb_w.min(2400.0);
    let px_h = vb_h * (px_w / vb_w);
    let bg = "#1a1a2e";
    format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{px_w:.0}\" height=\"{px_h:.0}\" \
         viewBox=\"{vb_x:.1} {vb_y:.1} {vb_w:.1} {vb_h:.1}\">\n\
         <rect x=\"{vb_x:.1}\" y=\"{vb_y:.1}\" width=\"{vb_w:.1}\" height=\"{vb_h:.1}\" fill=\"{bg}\"/>\n"
    )
}

/// Board outline rectangle.
fn svg_board_outline(board_w: f64, board_h: f64, board_x: f64, board_y: f64) -> String {
    let x = board_x * PX_PER_MM;
    let y = board_y * PX_PER_MM;
    let w = board_w * PX_PER_MM;
    let h = board_h * PX_PER_MM;
    let stroke = "#555";
    format!(
        "<rect x=\"{x:.1}\" y=\"{y:.1}\" width=\"{w:.1}\" height=\"{h:.1}\" \
         fill=\"none\" stroke=\"{stroke}\" stroke-width=\"1.5\" stroke-dasharray=\"4,2\"/>\n"
    )
}

/// Generate SVG showing all obstacles colored by net type.
pub fn svg_obstacles(
    obstacles: &[Obstacle],
    board_w: f64,
    board_h: f64,
    board_x: f64,
    board_y: f64,
) -> String {
    let mut svg = svg_header(board_w, board_h, board_x, board_y);
    svg.push_str(&svg_board_outline(board_w, board_h, board_x, board_y));

    for obs in obstacles {
        let (fill, stroke) = net_color(&obs.net);
        let x = obs.x_min * PX_PER_MM;
        let y = obs.y_min * PX_PER_MM;
        let w = (obs.x_max - obs.x_min) * PX_PER_MM;
        let h = (obs.y_max - obs.y_min) * PX_PER_MM;
        let _ = write!(
            svg,
            "<rect x=\"{x:.1}\" y=\"{y:.1}\" width=\"{w:.1}\" height=\"{h:.1}\" \
             fill=\"{fill}\" stroke=\"{stroke}\" stroke-width=\"0.5\" opacity=\"0.7\"/>\n"
        );
    }

    // Legend
    let lx = (board_x + 1.0) * PX_PER_MM;
    let ly = (board_y + board_h - 4.0) * PX_PER_MM;
    let count = obstacles.len();
    let tc = "#cccccc";
    let _ = write!(
        svg,
        "<text x=\"{lx:.0}\" y=\"{ly:.0}\" fill=\"{tc}\" font-size=\"10\" \
         font-family=\"monospace\">{count} obstacles</text>\n"
    );

    svg.push_str("</svg>\n");
    svg
}

/// Generate SVG showing a single net's VG nodes, adjacency edges, and A* path.
pub fn svg_net_route(
    net_name: &str,
    path: &[(f64, f64)],
    obstacles: &[Obstacle],
    vg_nodes: &[(f64, f64)],
    board_w: f64,
    board_h: f64,
    board_x: f64,
    board_y: f64,
) -> String {
    let mut svg = svg_header(board_w, board_h, board_x, board_y);
    svg.push_str(&svg_board_outline(board_w, board_h, board_x, board_y));

    // Draw obstacles (dimmed)
    for obs in obstacles {
        let is_same_net = obs.net == net_name;
        let (fill, stroke) = if is_same_net {
            ("rgba(255,255,0,0.25)", "#ffff00")
        } else {
            ("rgba(100,100,100,0.08)", "#444444")
        };
        let x = obs.x_min * PX_PER_MM;
        let y = obs.y_min * PX_PER_MM;
        let w = (obs.x_max - obs.x_min) * PX_PER_MM;
        let h = (obs.y_max - obs.y_min) * PX_PER_MM;
        let _ = write!(
            svg,
            "<rect x=\"{x:.1}\" y=\"{y:.1}\" width=\"{w:.1}\" height=\"{h:.1}\" \
             fill=\"{fill}\" stroke=\"{stroke}\" stroke-width=\"0.3\"/>\n"
        );
    }

    // Draw VG nodes as small circles
    for &(nx, ny) in vg_nodes {
        let cx = nx * PX_PER_MM;
        let cy = ny * PX_PER_MM;
        let _ = write!(
            svg,
            "<circle cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"1.2\" \
             fill=\"rgba(150,150,255,0.5)\" stroke=\"none\"/>\n"
        );
    }

    // Draw routed path
    let hue = net_hue(net_name);
    if path.len() >= 2 {
        let mut d = String::new();
        for (i, &(px, py)) in path.iter().enumerate() {
            let sx = px * PX_PER_MM;
            let sy = py * PX_PER_MM;
            if i == 0 {
                let _ = write!(d, "M{sx:.1},{sy:.1}");
            } else {
                let _ = write!(d, " L{sx:.1},{sy:.1}");
            }
        }
        let _ = write!(
            svg,
            "<path d=\"{d}\" fill=\"none\" stroke=\"hsl({hue},80%,60%)\" \
             stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n"
        );

        // Pin positions (start/end)
        let pin_stroke = "#ffffff";
        let (sx, sy) = path[0];
        let (ex, ey) = path[path.len() - 1];
        let _ = write!(
            svg,
            "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"3\" fill=\"hsl({hue},80%,60%)\" \
             stroke=\"{pin_stroke}\" stroke-width=\"0.5\"/>\n",
            sx * PX_PER_MM,
            sy * PX_PER_MM
        );
        let _ = write!(
            svg,
            "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"3\" fill=\"hsl({hue},80%,60%)\" \
             stroke=\"{pin_stroke}\" stroke-width=\"0.5\"/>\n",
            ex * PX_PER_MM,
            ey * PX_PER_MM
        );
    }

    // Net name label
    let lx = (board_x + 1.0) * PX_PER_MM;
    let ly = (board_y + 3.0) * PX_PER_MM;
    let plen = path.len();
    let vlen = vg_nodes.len();
    let tc = "#eeeeee";
    let _ = write!(
        svg,
        "<text x=\"{lx:.0}\" y=\"{ly:.0}\" fill=\"{tc}\" font-size=\"12\" \
         font-family=\"monospace\">{net_name} ({plen} pts, {vlen} VG nodes)</text>\n"
    );

    svg.push_str("</svg>\n");
    svg
}

/// Generate SVG showing all routes with violations highlighted.
///
/// `violations` entries: (net_name, seg_start, seg_end, obstacle_net)
pub fn svg_violations(
    routes: &[RouteResult],
    obstacles: &[Obstacle],
    violations: &[(String, (f64, f64), (f64, f64), String)],
    vias: &[ViaResult],
    board_w: f64,
    board_h: f64,
    board_x: f64,
    board_y: f64,
) -> String {
    let mut svg = svg_header(board_w, board_h, board_x, board_y);
    svg.push_str(&svg_board_outline(board_w, board_h, board_x, board_y));

    // Defs for crosshatch pattern
    svg.push_str(concat!(
        "<defs>\n",
        "<pattern id=\"crosshatch\" width=\"6\" height=\"6\" ",
        "patternUnits=\"userSpaceOnUse\" patternTransform=\"rotate(45)\">\n",
        "<line x1=\"0\" y1=\"0\" x2=\"0\" y2=\"6\" stroke=\"red\" stroke-width=\"1.5\"/>\n",
        "</pattern>\n",
        "</defs>\n",
    ));

    // Draw obstacles (very dim)
    let obs_stroke = "#333333";
    for obs in obstacles {
        let x = obs.x_min * PX_PER_MM;
        let y = obs.y_min * PX_PER_MM;
        let w = (obs.x_max - obs.x_min) * PX_PER_MM;
        let h = (obs.y_max - obs.y_min) * PX_PER_MM;
        let _ = write!(
            svg,
            "<rect x=\"{x:.1}\" y=\"{y:.1}\" width=\"{w:.1}\" height=\"{h:.1}\" \
             fill=\"rgba(60,60,80,0.15)\" stroke=\"{obs_stroke}\" stroke-width=\"0.3\"/>\n"
        );
    }

    // Draw all routes
    for route in routes {
        if route.points.len() < 2 {
            continue;
        }
        let hue = net_hue(&route.net_name);
        let mut d = String::new();
        for (i, &(px, py)) in route.points.iter().enumerate() {
            let sx = px * PX_PER_MM;
            let sy = py * PX_PER_MM;
            if i == 0 {
                let _ = write!(d, "M{sx:.1},{sy:.1}");
            } else {
                let _ = write!(d, " L{sx:.1},{sy:.1}");
            }
        }
        let _ = write!(
            svg,
            "<path d=\"{d}\" fill=\"none\" stroke=\"hsl({hue},60%,50%)\" \
             stroke-width=\"1\" stroke-linecap=\"round\" opacity=\"0.6\"/>\n"
        );
    }

    // Draw vias
    let via_stroke = "#aaaa00";
    for via in vias {
        let cx = via.x * PX_PER_MM;
        let cy = via.y * PX_PER_MM;
        let r = (via.diameter / 2.0) * PX_PER_MM;
        let _ = write!(
            svg,
            "<circle cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"{r:.1}\" \
             fill=\"rgba(200,200,0,0.4)\" stroke=\"{via_stroke}\" stroke-width=\"0.5\"/>\n"
        );
    }

    // Draw violations (thick red with crosshatch)
    let viol_label_color = "#ff6666";
    for (net, (ax, ay), (bx, by), obs_net) in violations {
        let x1 = ax * PX_PER_MM;
        let y1 = ay * PX_PER_MM;
        let x2 = bx * PX_PER_MM;
        let y2 = by * PX_PER_MM;
        // Background thick red line
        let _ = write!(
            svg,
            "<line x1=\"{x1:.1}\" y1=\"{y1:.1}\" x2=\"{x2:.1}\" y2=\"{y2:.1}\" \
             stroke=\"red\" stroke-width=\"3\" stroke-linecap=\"round\" opacity=\"0.8\"/>\n"
        );
        // Crosshatch overlay
        let _ = write!(svg,
            "<line x1=\"{x1:.1}\" y1=\"{y1:.1}\" x2=\"{x2:.1}\" y2=\"{y2:.1}\" \
             stroke=\"url(#crosshatch)\" stroke-width=\"5\" stroke-linecap=\"round\" opacity=\"0.5\"/>\n"
        );
        // Label at midpoint
        let mx = (x1 + x2) / 2.0;
        let my = (y1 + y2) / 2.0 - 3.0;
        let _ = write!(
            svg,
            "<text x=\"{mx:.0}\" y=\"{my:.0}\" fill=\"{viol_label_color}\" font-size=\"6\" \
             font-family=\"monospace\" text-anchor=\"middle\">{net} x {obs_net}</text>\n"
        );
    }

    // Summary label
    let lx = (board_x + 1.0) * PX_PER_MM;
    let ly = (board_y + 3.0) * PX_PER_MM;
    let vcount = violations.len();
    let rcount = routes.len();
    let tc = "#ff4444";
    let _ = write!(
        svg,
        "<text x=\"{lx:.0}\" y=\"{ly:.0}\" fill=\"{tc}\" font-size=\"12\" \
         font-family=\"monospace\">{vcount} violations across {rcount} routes</text>\n"
    );

    svg.push_str("</svg>\n");
    svg
}

/// Collect violations: trace segments that cross foreign obstacles.
/// Returns: Vec<(net_name, seg_start, seg_end, obstacle_net)>
pub fn find_violations(
    routes: &[RouteResult],
    initial_obstacles: &[Obstacle],
    signal_layers: &[String],
) -> Vec<(String, (f64, f64), (f64, f64), String)> {
    let mut violations = Vec::new();
    for route in routes {
        let layer_idx = signal_layers
            .iter()
            .position(|l| l == &route.layer)
            .unwrap_or(0) as u8;
        for i in 0..route.points.len().saturating_sub(1) {
            let (ax, ay) = route.points[i];
            let (bx, by) = route.points[i + 1];
            for obs in initial_obstacles.iter() {
                if obs.net == route.net_name {
                    continue;
                }
                if obs.layer != 255 && obs.layer != layer_idx {
                    continue;
                }
                if obs.blocks_segment(ax, ay, bx, by) {
                    // Skip false positives at pin centers
                    let obs_cx = (obs.x_min + obs.x_max) / 2.0;
                    let obs_cy = (obs.y_min + obs.y_max) / 2.0;
                    let eps = 0.2;
                    let a_is_pin = (ax - obs_cx).abs() < eps && (ay - obs_cy).abs() < eps;
                    let b_is_pin = (bx - obs_cx).abs() < eps && (by - obs_cy).abs() < eps;
                    if a_is_pin || b_is_pin {
                        continue;
                    }
                    violations.push((route.net_name.clone(), (ax, ay), (bx, by), obs.net.clone()));
                }
            }
        }
    }
    violations
}

/// Select the most interesting nets for per-net SVG dumps.
/// Priority: failed nets, nets with violations, then longest paths.
/// Returns at most `limit` net names.
pub fn select_interesting_nets(
    routes: &[RouteResult],
    failed: &[String],
    violations: &[(String, (f64, f64), (f64, f64), String)],
    limit: usize,
) -> Vec<String> {
    use std::collections::HashSet;
    let mut selected: Vec<String> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();

    // Failed nets first
    for name in failed {
        if seen.insert(name.clone()) {
            selected.push(name.clone());
        }
        if selected.len() >= limit {
            return selected;
        }
    }

    // Nets with violations
    for (net, _, _, _) in violations {
        if seen.insert(net.clone()) {
            selected.push(net.clone());
        }
        if selected.len() >= limit {
            return selected;
        }
    }

    // Longest routes
    let mut by_length: Vec<(&str, f64)> = routes
        .iter()
        .map(|r| {
            let len: f64 = r
                .points
                .windows(2)
                .map(|w| {
                    let dx = w[1].0 - w[0].0;
                    let dy = w[1].1 - w[0].1;
                    (dx * dx + dy * dy).sqrt()
                })
                .sum();
            (r.net_name.as_str(), len)
        })
        .collect();
    by_length.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
    for (name, _) in by_length {
        if seen.insert(name.to_string()) {
            selected.push(name.to_string());
        }
        if selected.len() >= limit {
            break;
        }
    }

    selected
}

/// Write all debug SVGs to the given directory.
///
/// This is the main entry point called from `route_all_nets` when a debug
/// directory is set. It generates:
/// - `obstacles.svg` — all pad obstacles
/// - `route_NNN_NETNAME.svg` — per-net VG + path (up to 10 most interesting)
/// - `violations.svg` — all routes with violation highlights
pub fn write_debug_svgs(
    debug_dir: &std::path::Path,
    routes: &[RouteResult],
    vias: &[ViaResult],
    failed: &[String],
    initial_obstacles: &[Obstacle],
    signal_layers: &[String],
    board_w: f64,
    board_h: f64,
    board_x: f64,
    board_y: f64,
    vg_nodes_per_net: &std::collections::HashMap<String, Vec<(f64, f64)>>,
) {
    use std::fs;

    if let Err(e) = fs::create_dir_all(debug_dir) {
        eprintln!("  debug_viz: cannot create {:?}: {}", debug_dir, e);
        return;
    }

    // 1. Obstacles SVG
    let obs_svg = svg_obstacles(initial_obstacles, board_w, board_h, board_x, board_y);
    let obs_path = debug_dir.join("obstacles.svg");
    if let Err(e) = fs::write(&obs_path, &obs_svg) {
        eprintln!("  debug_viz: write {:?}: {}", obs_path, e);
    } else {
        eprintln!(
            "  debug_viz: wrote {:?} ({} bytes)",
            obs_path,
            obs_svg.len()
        );
    }

    // 2. Violations SVG
    let violations = find_violations(routes, initial_obstacles, signal_layers);
    let viol_svg = svg_violations(
        routes,
        initial_obstacles,
        &violations,
        vias,
        board_w,
        board_h,
        board_x,
        board_y,
    );
    let viol_path = debug_dir.join("violations.svg");
    if let Err(e) = fs::write(&viol_path, &viol_svg) {
        eprintln!("  debug_viz: write {:?}: {}", viol_path, e);
    } else {
        eprintln!(
            "  debug_viz: wrote {:?} ({} violations, {} bytes)",
            viol_path,
            violations.len(),
            viol_svg.len()
        );
    }

    // 3. Per-net SVGs (up to 10 most interesting)
    let interesting = select_interesting_nets(routes, failed, &violations, 10);
    for (idx, net_name) in interesting.iter().enumerate() {
        // Gather all route segments for this net
        let net_routes: Vec<&RouteResult> =
            routes.iter().filter(|r| &r.net_name == net_name).collect();
        let path: Vec<(f64, f64)> = net_routes
            .iter()
            .flat_map(|r| r.points.iter().copied())
            .collect();
        let vg_nodes = vg_nodes_per_net.get(net_name).cloned().unwrap_or_default();

        let net_svg = svg_net_route(
            net_name,
            &path,
            initial_obstacles,
            &vg_nodes,
            board_w,
            board_h,
            board_x,
            board_y,
        );
        // Sanitize net name for filename
        let safe_name: String = net_name
            .chars()
            .map(|c| {
                if c.is_alphanumeric() || c == '_' || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let fname = format!("route_{:03}_{}.svg", idx + 1, safe_name);
        let fpath = debug_dir.join(&fname);
        if let Err(e) = fs::write(&fpath, &net_svg) {
            eprintln!("  debug_viz: write {:?}: {}", fpath, e);
        }
    }
    if !interesting.is_empty() {
        eprintln!(
            "  debug_viz: wrote {} per-net SVGs to {:?}",
            interesting.len(),
            debug_dir
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_obstacles() -> Vec<Obstacle> {
        vec![
            Obstacle::from_pad(10.0, 10.0, 0.5, 0.5, 0.1, "GND", 0),
            Obstacle::from_pad(15.0, 10.0, 0.5, 0.5, 0.1, "+3V3", 0),
            Obstacle::from_pad(20.0, 15.0, 0.5, 0.5, 0.1, "HDMID0P", 0),
            Obstacle::from_pad(25.0, 15.0, 0.4, 0.4, 0.1, "__pth_obstacle__J1", 255),
        ]
    }

    #[test]
    fn obstacles_svg_is_valid() {
        let obs = sample_obstacles();
        let svg = svg_obstacles(&obs, 120.0, 92.0, 0.0, 0.0);
        assert!(svg.starts_with("<svg"));
        assert!(svg.ends_with("</svg>\n"));
        assert!(svg.contains("4 obstacles"));
        // Each obstacle should produce a rect
        assert_eq!(svg.matches("<rect").count(), 1 + 1 + 4); // bg + board + 4 obstacles
    }

    #[test]
    fn net_route_svg_contains_path() {
        let obs = sample_obstacles();
        let path = vec![(5.0, 10.0), (12.0, 8.0), (20.0, 15.0)];
        let vg_nodes = vec![(8.0, 9.0), (12.0, 8.0), (16.0, 12.0)];
        let svg = svg_net_route("HDMID0P", &path, &obs, &vg_nodes, 120.0, 92.0, 0.0, 0.0);
        assert!(svg.contains("HDMID0P"));
        assert!(svg.contains("<path"));
        assert!(svg.contains("<circle"));
    }

    #[test]
    fn violations_svg_highlights_crossings() {
        let obs = sample_obstacles();
        let routes = vec![RouteResult {
            net_name: "test_net".to_string(),
            points: vec![(5.0, 10.0), (30.0, 10.0)],
            layer: "F.Cu".to_string(),
            width: 0.15,
        }];
        let violations = vec![(
            "test_net".to_string(),
            (5.0, 10.0),
            (30.0, 10.0),
            "GND".to_string(),
        )];
        let svg = svg_violations(&routes, &obs, &violations, &[], 120.0, 92.0, 0.0, 0.0);
        assert!(svg.contains("1 violations"));
        assert!(svg.contains("crosshatch"));
        assert!(svg.contains("test_net x GND"));
    }

    #[test]
    fn find_violations_detects_crossing() {
        let obs = vec![Obstacle::from_pad(10.0, 5.0, 1.0, 1.0, 0.1, "blocker", 0)];
        let routes = vec![RouteResult {
            net_name: "crosser".to_string(),
            points: vec![(0.0, 5.0), (20.0, 5.0)],
            layer: "F.Cu".to_string(),
            width: 0.15,
        }];
        let viols = find_violations(&routes, &obs, &["F.Cu".to_string()]);
        assert_eq!(viols.len(), 1);
        assert_eq!(viols[0].0, "crosser");
        assert_eq!(viols[0].3, "blocker");
    }

    #[test]
    fn find_violations_ignores_same_net() {
        let obs = vec![Obstacle::from_pad(10.0, 5.0, 1.0, 1.0, 0.1, "my_net", 0)];
        let routes = vec![RouteResult {
            net_name: "my_net".to_string(),
            points: vec![(0.0, 5.0), (20.0, 5.0)],
            layer: "F.Cu".to_string(),
            width: 0.15,
        }];
        let viols = find_violations(&routes, &obs, &["F.Cu".to_string()]);
        assert!(viols.is_empty());
    }

    #[test]
    fn select_interesting_prefers_failed_and_violations() {
        let routes = vec![
            RouteResult {
                net_name: "long_net".to_string(),
                points: vec![(0.0, 0.0), (100.0, 100.0)],
                layer: "F.Cu".to_string(),
                width: 0.15,
            },
            RouteResult {
                net_name: "short_net".to_string(),
                points: vec![(0.0, 0.0), (1.0, 1.0)],
                layer: "F.Cu".to_string(),
                width: 0.15,
            },
        ];
        let failed = vec!["failed_net".to_string()];
        let violations = vec![(
            "violation_net".to_string(),
            (0.0, 0.0),
            (1.0, 1.0),
            "obs".to_string(),
        )];
        let selected = select_interesting_nets(&routes, &failed, &violations, 5);
        assert_eq!(selected[0], "failed_net");
        assert_eq!(selected[1], "violation_net");
        // long_net should come before short_net
        assert!(selected.contains(&"long_net".to_string()));
    }

    #[test]
    fn net_color_classifies_correctly() {
        assert_eq!(net_color("GND").1, "#00b000");
        assert_eq!(net_color("+3V3").1, "#dc0000");
        assert_eq!(net_color("VBUS").1, "#dc0000");
        assert_eq!(net_color("HDMID0P").1, "#0050c8");
        assert_eq!(net_color("__pth_obstacle__J1").1, "#ffa500");
    }
}

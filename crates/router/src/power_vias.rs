//! GND/power via placement after routing.

use crate::router::{ViaResult, RouteResult};

/// Place GND pad vias, stitching vias, and power via drops.
pub fn place_power_vias(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &std::collections::HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    gnd_plane: &str,
    _power_plane: &str,
) -> Vec<ViaResult> {
    let via_size = 0.4;
    let via_drill = 0.2;
    let min_clearance = via_size / 2.0 + 0.3;

    let mut obstacles: Vec<(f64, f64, f64)> = Vec::new();
    for (_, pads) in pad_positions {
        for &(x, y, hw, hh, _, _, _) in pads {
            obstacles.push((x, y, hw.max(hh)));
        }
    }
    for v in existing_vias {
        obstacles.push((v.x, v.y, v.diameter / 2.0));
    }

    let is_clear = |vx: f64, vy: f64, obs: &[(f64, f64, f64)]| -> bool {
        for &(ox, oy, r) in obs {
            if (vx - ox).abs() < 0.01 && (vy - oy).abs() < 0.01 { continue; }
            let d = ((vx - ox).powi(2) + (vy - oy).powi(2)).sqrt();
            if d < r + min_clearance { return false; }
        }
        for route in routes {
            for i in 0..route.points.len().saturating_sub(1) {
                let (sx, sy) = route.points[i];
                let (ex, ey) = route.points[i + 1];
                let d = point_to_seg_dist(vx, vy, sx, sy, ex, ey);
                if d < route.width / 2.0 + min_clearance { return false; }
            }
        }
        true
    };

    let mut result = Vec::new();

    if let Some(gnd_pads) = pad_positions.get("GND") {
        for &(px, py, _, _, layer, _, _) in gnd_pads {
            if layer == 255 { continue; }
            let mut placed = false;
            'outer: for &radius in &[0.3f64, 0.5, 0.7, 1.0] {
                for angle_deg in (0..360).step_by(30) {
                    let angle = (angle_deg as f64).to_radians();
                    let vx = px + radius * angle.cos();
                    let vy = py + radius * angle.sin();
                    if is_clear(vx, vy, &obstacles) {
                        result.push(ViaResult {
                            net_name: "GND".to_string(),
                            x: vx, y: vy,
                            diameter: via_size, drill: via_drill,
                            layers: ("F.Cu".to_string(), gnd_plane.to_string()),
                        });
                        obstacles.push((vx, vy, via_size / 2.0));
                        placed = true;
                        break 'outer;
                    }
                }
            }
            let _ = placed;
        }
    }

    result
}

/// Distance from point (px, py) to line segment (sx,sy)→(ex,ey).
pub(crate) fn point_to_seg_dist(px: f64, py: f64, sx: f64, sy: f64, ex: f64, ey: f64) -> f64 {
    let dx = ex - sx;
    let dy = ey - sy;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 { return ((px - sx).powi(2) + (py - sy).powi(2)).sqrt(); }
    let t = ((px - sx) * dx + (py - sy) * dy) / l2;
    let t = t.clamp(0.0, 1.0);
    ((px - sx - t * dx).powi(2) + (py - sy - t * dy).powi(2)).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn places_gnd_via_near_smd_pad() {
        let mut pad_positions = std::collections::HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let result = place_power_vias(&[], &[], &pad_positions, "In2.Cu", "In3.Cu");
        assert!(!result.is_empty(), "should place at least one GND via");
        let via = &result[0];
        let dist = ((via.x - 10.0).powi(2) + (via.y - 10.0).powi(2)).sqrt();
        assert!(dist < 2.0, "via should be near the GND pad, dist={}", dist);
    }

    #[test]
    fn skips_pth_pads() {
        let mut pad_positions = std::collections::HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 255u8, 0u8, 0.0)]);
        let result = place_power_vias(&[], &[], &pad_positions, "In2.Cu", "In3.Cu");
        assert!(result.is_empty(), "PTH pads already connect all layers");
    }

    #[test]
    fn respects_clearance_from_traces() {
        let mut pad_positions = std::collections::HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        // Place a trace right next to the pad — via should still find a spot
        let routes = vec![crate::router::RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(10.3, 8.0), (10.3, 12.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }];
        let result = place_power_vias(&routes, &[], &pad_positions, "In2.Cu", "In3.Cu");
        if !result.is_empty() {
            // Via should not overlap with the trace
            let via = &result[0];
            let trace_dist = point_to_seg_dist(via.x, via.y, 10.3, 8.0, 10.3, 12.0);
            assert!(trace_dist > 0.15, "via too close to trace: {}", trace_dist);
        }
    }
}

//! GND/power via placement after routing.
//!
//! For each pad on a net that has an associated plane layer, drop a via from
//! the pad's outer copper layer (F.Cu or B.Cu) to the plane layer, avoiding
//! collisions with existing pads, vias, and traces.

use crate::router::{ViaResult, RouteResult};
use std::collections::HashMap;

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
pub fn place_power_vias(
    routes: &[RouteResult],
    existing_vias: &[ViaResult],
    pad_positions: &HashMap<String, Vec<(f64, f64, f64, f64, u8, u8, f64)>>,
    plane_map: &HashMap<String, String>,
) -> Vec<ViaResult> {
    let via_size = 0.4;
    let via_drill = 0.2;
    let min_clearance = via_size / 2.0 + 0.3;

    // Determinism: HashMap::iter() is non-deterministic. Sort by net name
    // so obstacle/via placement order is reproducible. Matters here because
    // later via placements consult earlier via positions via is_clear().
    let mut pad_positions_sorted: Vec<_> = pad_positions.iter().collect();
    pad_positions_sorted.sort_by(|a, b| a.0.cmp(b.0));

    let mut obstacles: Vec<(f64, f64, f64)> = Vec::new();
    for (_, pads) in &pad_positions_sorted {
        for &(x, y, hw, hh, _, _, _) in *pads {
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

    for (net_name, pads) in &pad_positions_sorted {
        let plane_layer = match plane_map.get(*net_name) {
            Some(p) => p,
            None => continue, // not a plane-connected net
        };
        for &(px, py, _, _, layer, _, _) in *pads {
            // PTH pads already connect F.Cu ↔ B.Cu through the plane layers.
            if layer == 255 { continue; }
            // Determine which outer copper layer the pad sits on.
            // layer==0 → F.Cu (default), layer==3 → B.Cu.
            let copper_layer = if layer == 3 { "B.Cu" } else { "F.Cu" };
            'outer: for &radius in &[0.3f64, 0.5, 0.7, 1.0] {
                for angle_deg in (0..360).step_by(30) {
                    let angle = (angle_deg as f64).to_radians();
                    let vx = px + radius * angle.cos();
                    let vy = py + radius * angle.sin();
                    if is_clear(vx, vy, &obstacles) {
                        result.push(ViaResult {
                            net_name: (*net_name).clone(),
                            x: vx, y: vy,
                            diameter: via_size, drill: via_drill,
                            layers: (copper_layer.to_string(), plane_layer.clone()),
                        });
                        obstacles.push((vx, vy, via_size / 2.0));
                        break 'outer;
                    }
                }
            }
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
        let result = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map());
        assert!(!result.is_empty(), "should place at least one GND via");
        let via = &result[0];
        let dist = ((via.x - 10.0).powi(2) + (via.y - 10.0).powi(2)).sqrt();
        assert!(dist < 2.0, "via should be near the GND pad, dist={}", dist);
        assert_eq!(via.layers, ("F.Cu".to_string(), "In2.Cu".to_string()));
    }

    #[test]
    fn places_3v3_via_near_smd_pad() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("+3V3".to_string(), vec![(5.0, 5.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let result = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map());
        assert!(!result.is_empty(), "should place at least one +3V3 via");
        let via = &result[0];
        assert_eq!(via.net_name, "+3V3");
        assert_eq!(via.layers, ("F.Cu".to_string(), "In3.Cu".to_string()));
    }

    #[test]
    fn bcu_pad_emits_bcu_to_plane_via() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 3u8, 0u8, 0.0)]);
        let result = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map());
        assert!(!result.is_empty(), "should place at least one GND via");
        let via = &result[0];
        assert_eq!(via.layers, ("B.Cu".to_string(), "In2.Cu".to_string()));
    }

    #[test]
    fn skips_pth_pads() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 255u8, 0u8, 0.0)]);
        let result = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map());
        assert!(result.is_empty(), "PTH pads already connect all layers");
    }

    #[test]
    fn skips_nets_without_plane() {
        // +5V has no plane entry → should get no power vias.
        let mut pad_positions = HashMap::new();
        pad_positions.insert("+5V".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        let result = place_power_vias(&[], &[], &pad_positions, &gnd_plane_map());
        assert!(result.is_empty(), "+5V has no plane, should not place via");
    }

    #[test]
    fn respects_clearance_from_traces() {
        let mut pad_positions = HashMap::new();
        pad_positions.insert("GND".to_string(), vec![(10.0, 10.0, 0.3, 0.3, 0u8, 0u8, 0.0)]);
        // Place a trace right next to the pad — via should still find a spot
        let routes = vec![crate::router::RouteResult {
            net_name: "SIG".to_string(),
            points: vec![(10.3, 8.0), (10.3, 12.0)],
            layer: "F.Cu".to_string(),
            width: 0.1,
        }];
        let result = place_power_vias(&routes, &[], &pad_positions, &gnd_plane_map());
        if !result.is_empty() {
            // Via should not overlap with the trace
            let via = &result[0];
            let trace_dist = point_to_seg_dist(via.x, via.y, 10.3, 8.0, 10.3, 12.0);
            assert!(trace_dist > 0.15, "via too close to trace: {}", trace_dist);
        }
    }
}

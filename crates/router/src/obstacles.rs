use crate::geometry::{Point, Rect, Segment};
use designgraph::DesignGraph;

/// A rectangular obstacle on the PCB (a placed component footprint).
#[derive(Debug, Clone)]
pub struct Obstacle {
    /// Unique obstacle index.
    pub id: usize,
    /// Bounding rectangle in board coordinates (mm).
    pub rect: Rect,
    /// Component reference designator (e.g. "R1", "U3").
    pub component_ref: String,
    /// Layer name (e.g. "F.Cu").
    pub layer: String,
}

/// A trace segment obstacle — stores the actual centerline so visibility
/// checks can test line-segment crossing instead of AABB containment.
#[derive(Debug, Clone)]
pub struct TraceSegmentObstacle {
    /// The trace centerline segment.
    pub segment: Segment,
    /// Half-width of the trace (trace_width/2 + clearance).
    pub half_width: f64,
    /// Net name this trace belongs to.
    pub net_name: String,
    /// Layer.
    pub layer: String,
}

/// The board outline as an axis-aligned bounding box.
#[derive(Debug, Clone, Copy)]
pub struct BoardBounds {
    /// Top-left origin of the board.
    pub origin: Point,
    /// Board width in mm.
    pub width: f64,
    /// Board height in mm.
    pub height: f64,
}

impl BoardBounds {
    pub fn new(origin: Point, width: f64, height: f64) -> Self {
        Self { origin, width, height }
    }

    /// Check whether a point lies within the board bounds.
    pub fn contains(&self, p: &Point) -> bool {
        p.x >= self.origin.x - 1e-10
            && p.x <= self.origin.x + self.width + 1e-10
            && p.y >= self.origin.y - 1e-10
            && p.y <= self.origin.y + self.height + 1e-10
    }

    /// Return the board outline as a Rect.
    pub fn as_rect(&self) -> Rect {
        Rect::new(self.origin.x, self.origin.y, self.width, self.height)
    }
}

/// Estimate footprint physical dimensions (width_mm, height_mm) from the
/// footprint name string. Returns reasonable defaults for common packages.
pub fn estimate_footprint_size(footprint: &str) -> (f64, f64) {
    let fp = footprint.to_uppercase();

    // Check for common passive sizes (Imperial codes)
    if fp.contains("0201") {
        return (0.6, 0.3);
    }
    if fp.contains("0402") {
        return (1.0, 0.5);
    }
    if fp.contains("0603") {
        return (1.6, 0.8);
    }
    if fp.contains("0805") {
        return (2.0, 1.25);
    }
    if fp.contains("1206") {
        return (3.2, 1.6);
    }
    if fp.contains("1210") {
        return (3.2, 2.5);
    }
    if fp.contains("2010") {
        return (5.0, 2.5);
    }
    if fp.contains("2512") {
        return (6.3, 3.2);
    }

    // SOT packages
    if fp.contains("SOT-23") {
        return (3.0, 1.75);
    }
    if fp.contains("SOT-223") {
        return (6.5, 3.5);
    }
    if fp.contains("SOT-363") || fp.contains("SC-70-6") {
        return (2.0, 1.25);
    }

    // QFP / QFN packages
    if fp.contains("QFN") || fp.contains("DFN") {
        // Try to extract size from name like QFN-24-1EP_4x4mm
        if let Some(size) = extract_mm_size(&fp) {
            return size;
        }
        return (6.0, 6.0);
    }
    if fp.contains("QFP") || fp.contains("TQFP") || fp.contains("LQFP") {
        if let Some(size) = extract_mm_size(&fp) {
            return size;
        }
        return (10.0, 10.0);
    }

    // BGA
    if fp.contains("BGA") {
        if let Some(size) = extract_mm_size(&fp) {
            return size;
        }
        return (5.0, 5.0);
    }

    // SOP / SOIC / SSOP / TSSOP / MSOP
    if fp.contains("SOIC") || fp.contains("SOP") {
        if fp.contains("SSOP") || fp.contains("TSSOP") || fp.contains("MSOP") {
            return (5.0, 3.0);
        }
        return (5.0, 4.0);
    }

    // USB connectors
    if fp.contains("USB") {
        return (9.0, 7.0);
    }

    // Pin headers
    if fp.contains("PINHEADER") || fp.contains("PIN_HEADER") || fp.contains("CONN") {
        // Rough guess based on typical 2.54mm pitch headers
        return (5.0, 5.0);
    }

    // HDMI
    if fp.contains("HDMI") {
        return (14.0, 10.0);
    }

    // RJ45 / Ethernet
    if fp.contains("RJ45") {
        return (16.0, 14.0);
    }

    // SD card
    if fp.contains("SD") || fp.contains("MICRO_SD") || fp.contains("MICROSD") {
        return (12.0, 11.0);
    }

    // Crystal / oscillator
    if fp.contains("CRYSTAL") || fp.contains("ABM") {
        return (3.2, 2.5);
    }

    // Default: small generic component
    (3.0, 3.0)
}

/// Try to extract NxM mm dimensions from a footprint string (e.g. "4x4mm" or "5.0x5.0").
fn extract_mm_size(fp: &str) -> Option<(f64, f64)> {
    // Look for patterns like 4x4, 5.0x5.0, 4x4mm, etc.
    let fp_lower = fp.to_lowercase();
    for segment in fp_lower.split(&['_', '-', ' '][..]) {
        if let Some(idx) = segment.find('x') {
            let left = segment[..idx].trim_end_matches("mm");
            let right = segment[idx + 1..].trim_end_matches("mm");
            if let (Ok(w), Ok(h)) = (left.parse::<f64>(), right.parse::<f64>()) {
                if w > 0.0 && h > 0.0 && w < 100.0 && h < 100.0 {
                    return Some((w, h));
                }
            }
        }
    }
    None
}

/// Extract obstacles (component bounding boxes) and board bounds from a DesignGraph.
///
/// Requires that `design.placement` is `Some`. Components without placement
/// positions are silently skipped.
pub fn extract_obstacles(design: &DesignGraph) -> (Vec<Obstacle>, BoardBounds) {
    let bounds = BoardBounds::new(
        Point::new(0.0, 0.0),
        design.board.width,
        design.board.height,
    );

    let placement = match &design.placement {
        Some(p) => p,
        None => return (Vec::new(), bounds),
    };

    let mut obstacles = Vec::new();

    for component in &design.components {
        if let Some(pos) = placement.positions.get(&component.ref_) {
            let (fw, fh) = estimate_footprint_size(&component.footprint);

            // Centre the footprint rectangle on the placement position.
            let rect = Rect::new(
                pos.x - fw / 2.0,
                pos.y - fh / 2.0,
                fw,
                fh,
            );

            obstacles.push(Obstacle {
                id: obstacles.len(),
                rect,
                component_ref: component.ref_.clone(),
                layer: "F.Cu".to_string(),
            });
        }
    }

    (obstacles, bounds)
}

/// Create rectangular obstacles from a routed trace's line segments.
///
/// Each segment of the trace becomes a thin axis-aligned bounding box
/// expanded by `half_width` (trace_width/2) on each side. This ensures
/// subsequent nets maintain clearance from already-routed traces.
///
/// `next_id` is the starting obstacle ID; returns the obstacles and the
/// next available ID.
pub fn obstacles_from_trace(
    points: &[(f64, f64)],
    half_width: f64,
    layer: &str,
    net_name: &str,
    next_id: usize,
) -> Vec<Obstacle> {
    let mut obstacles = Vec::new();
    let mut id = next_id;
    for window in points.windows(2) {
        let (x0, y0) = window[0];
        let (x1, y1) = window[1];
        // Bounding box of the segment, expanded by half_width on all sides.
        let min_x = x0.min(x1) - half_width;
        let max_x = x0.max(x1) + half_width;
        let min_y = y0.min(y1) - half_width;
        let max_y = y0.max(y1) + half_width;
        let w = max_x - min_x;
        let h = max_y - min_y;
        // Skip degenerate segments.
        if w < 1e-6 && h < 1e-6 {
            continue;
        }
        obstacles.push(Obstacle {
            id,
            rect: Rect::new(min_x, min_y, w, h),
            component_ref: format!("trace:{}", net_name),
            layer: layer.to_string(),
        });
        id += 1;
    }
    obstacles
}

/// Create trace segment obstacles from a routed path.
/// These store the actual centerline for accurate crossing checks.
pub fn trace_segments_from_path(
    points: &[(f64, f64)],
    half_width: f64,
    layer: &str,
    net_name: &str,
) -> Vec<TraceSegmentObstacle> {
    points.windows(2)
        .filter_map(|w| {
            let (x0, y0) = w[0];
            let (x1, y1) = w[1];
            if (x1 - x0).abs() < 1e-6 && (y1 - y0).abs() < 1e-6 {
                return None;
            }
            Some(TraceSegmentObstacle {
                segment: Segment::new(Point::new(x0, y0), Point::new(x1, y1)),
                half_width,
                net_name: net_name.to_string(),
                layer: layer.to_string(),
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::*;

    fn make_test_design() -> DesignGraph {
        use std::collections::HashMap;
        use indexmap::IndexMap;
        use designgraph::model::placement::{Placement, Position};

        let mut positions = HashMap::new();
        positions.insert("R1".to_string(), Position { x: 10.0, y: 20.0, rotation: 0.0 });
        positions.insert("U1".to_string(), Position { x: 50.0, y: 40.0, rotation: 0.0 });

        DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0805_2012Metric".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: IndexMap::new(),
                },
                Component {
                    ref_: "U1".to_string(),
                    value: "STM32".to_string(),
                    footprint: "Package_QFP:LQFP-48_7x7mm_P0.5mm".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: IndexMap::new(),
                },
                Component {
                    ref_: "C99".to_string(),
                    value: "100n".to_string(),
                    footprint: "Capacitor_SMD:C_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: IndexMap::new(),
                },
            ],
            nets: vec![],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        }
    }

    #[test]
    fn extract_finds_placed_components() {
        let design = make_test_design();
        let (obstacles, bounds) = extract_obstacles(&design);

        // C99 has no placement position, so only R1 and U1 should appear
        assert_eq!(obstacles.len(), 2);
        assert_eq!(bounds.width, 100.0);
        assert_eq!(bounds.height, 80.0);

        let r1 = obstacles.iter().find(|o| o.component_ref == "R1").unwrap();
        // 0805 -> 2.0 x 1.25, centred on (10, 20)
        assert!((r1.rect.w - 2.0).abs() < 0.01);
        assert!((r1.rect.h - 1.25).abs() < 0.01);
        assert!((r1.rect.x - (10.0 - 1.0)).abs() < 0.01);
        assert!((r1.rect.y - (20.0 - 0.625)).abs() < 0.01);
    }

    #[test]
    fn extract_qfp_size_from_name() {
        let (w, h) = estimate_footprint_size("Package_QFP:LQFP-48_7x7mm_P0.5mm");
        assert!((w - 7.0).abs() < 0.01);
        assert!((h - 7.0).abs() < 0.01);
    }

    #[test]
    fn extract_bga_default() {
        let (w, h) = estimate_footprint_size("BGA-256");
        assert!((w - 5.0).abs() < 0.01);
        assert!((h - 5.0).abs() < 0.01);
    }

    #[test]
    fn extract_no_placement() {
        let mut design = make_test_design();
        design.placement = None;
        let (obstacles, _) = extract_obstacles(&design);
        assert!(obstacles.is_empty());
    }

    #[test]
    fn board_bounds_contains() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 100.0, 80.0);
        assert!(bounds.contains(&Point::new(50.0, 40.0)));
        assert!(bounds.contains(&Point::new(0.0, 0.0)));
        assert!(!bounds.contains(&Point::new(-1.0, 0.0)));
        assert!(!bounds.contains(&Point::new(50.0, 81.0)));
    }

    #[test]
    fn obstacles_from_trace_creates_rects() {
        let points = vec![(10.0, 20.0), (30.0, 20.0), (30.0, 40.0)];
        let obs = obstacles_from_trace(&points, 0.5, "F.Cu", "net1", 100);
        assert_eq!(obs.len(), 2);
        // First segment: horizontal from (10,20) to (30,20), half_width=0.5
        assert!((obs[0].rect.x - 9.5).abs() < 1e-6);
        assert!((obs[0].rect.y - 19.5).abs() < 1e-6);
        assert!((obs[0].rect.w - 21.0).abs() < 1e-6); // 30-10 + 1.0
        assert!((obs[0].rect.h - 1.0).abs() < 1e-6);  // 0 + 1.0
        assert_eq!(obs[0].component_ref, "trace:net1");
        assert_eq!(obs[0].layer, "F.Cu");
        assert_eq!(obs[0].id, 100);
        assert_eq!(obs[1].id, 101);
    }

    #[test]
    fn estimate_sot223() {
        let (w, h) = estimate_footprint_size("Package_TO_SOT_SMD:SOT-223-3_TabPin2");
        assert!((w - 6.5).abs() < 0.01);
        assert!((h - 3.5).abs() < 0.01);
    }
}

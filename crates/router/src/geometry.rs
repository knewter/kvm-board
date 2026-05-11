use ordered_float::OrderedFloat;
use std::fmt;

/// A 2D point on the PCB plane (millimetres), optionally with copper layer.
#[derive(Clone, Copy)]
pub struct Point {
    pub x: f64,
    pub y: f64,
    /// Copper layer: None = any layer (PTH), Some(0) = F.Cu, Some(3) = B.Cu, etc.
    pub layer: Option<u8>,
}

impl Point {
    pub fn new(x: f64, y: f64) -> Self {
        Self { x, y, layer: None }
    }

    pub fn with_layer(x: f64, y: f64, layer: u8) -> Self {
        Self {
            x,
            y,
            layer: if layer == 255 { None } else { Some(layer) },
        }
    }

    /// Euclidean distance to another point.
    pub fn distance_to(&self, other: &Point) -> f64 {
        ((self.x - other.x).powi(2) + (self.y - other.y).powi(2)).sqrt()
    }
}

impl fmt::Debug for Point {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({:.3}, {:.3})", self.x, self.y)
    }
}

impl PartialEq for Point {
    fn eq(&self, other: &Self) -> bool {
        OrderedFloat(self.x) == OrderedFloat(other.x)
            && OrderedFloat(self.y) == OrderedFloat(other.y)
    }
}

impl Eq for Point {}

impl std::hash::Hash for Point {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        OrderedFloat(self.x).hash(state);
        OrderedFloat(self.y).hash(state);
    }
}

/// A line segment between two points.
#[derive(Debug, Clone, Copy)]
pub struct Segment {
    pub p1: Point,
    pub p2: Point,
}

impl Segment {
    pub fn new(p1: Point, p2: Point) -> Self {
        Self { p1, p2 }
    }

    /// Test whether this segment intersects another using the cross-product
    /// orientation method. Returns true for proper intersections (segments
    /// cross each other). Collinear overlaps are treated as non-intersecting
    /// for visibility graph purposes.
    pub fn intersects(&self, other: &Segment) -> bool {
        let d1 = cross_sign(other.p1, other.p2, self.p1);
        let d2 = cross_sign(other.p1, other.p2, self.p2);
        let d3 = cross_sign(self.p1, self.p2, other.p1);
        let d4 = cross_sign(self.p1, self.p2, other.p2);

        if ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))
        {
            return true;
        }

        // Check collinear cases — point on segment
        if d1 == 0 && on_segment(other.p1, other.p2, self.p1) {
            return true;
        }
        if d2 == 0 && on_segment(other.p1, other.p2, self.p2) {
            return true;
        }
        if d3 == 0 && on_segment(self.p1, self.p2, other.p1) {
            return true;
        }
        if d4 == 0 && on_segment(self.p1, self.p2, other.p2) {
            return true;
        }

        false
    }
}

impl Segment {
    /// Minimum distance from a point to this segment.
    pub fn distance_to_point(&self, p: &Point) -> f64 {
        let dx = self.p2.x - self.p1.x;
        let dy = self.p2.y - self.p1.y;
        let len_sq = dx * dx + dy * dy;
        if len_sq < 1e-20 {
            return p.distance_to(&self.p1);
        }
        // Project p onto the segment, clamped to [0,1]
        let t = ((p.x - self.p1.x) * dx + (p.y - self.p1.y) * dy) / len_sq;
        let t = t.clamp(0.0, 1.0);
        let proj = Point::new(self.p1.x + t * dx, self.p1.y + t * dy);
        p.distance_to(&proj)
    }

    /// Minimum distance between two segments.
    pub fn min_distance_to(&self, other: &Segment) -> f64 {
        // If they intersect, distance is 0
        if self.intersects(other) {
            return 0.0;
        }
        // Otherwise, minimum of all endpoint-to-segment distances
        let d1 = self.distance_to_point(&other.p1);
        let d2 = self.distance_to_point(&other.p2);
        let d3 = other.distance_to_point(&self.p1);
        let d4 = other.distance_to_point(&self.p2);
        d1.min(d2).min(d3).min(d4)
    }
}

/// Sign of cross product (p2-p1) x (p3-p1).
/// Returns 1, -1, or 0.
fn cross_sign(p1: Point, p2: Point, p3: Point) -> i8 {
    let val = (p2.x - p1.x) * (p3.y - p1.y) - (p2.y - p1.y) * (p3.x - p1.x);
    if val > 1e-10 {
        1
    } else if val < -1e-10 {
        -1
    } else {
        0
    }
}

/// Check if point r lies on segment pq (given they are collinear).
fn on_segment(p: Point, q: Point, r: Point) -> bool {
    r.x >= p.x.min(q.x) - 1e-10
        && r.x <= p.x.max(q.x) + 1e-10
        && r.y >= p.y.min(q.y) - 1e-10
        && r.y <= p.y.max(q.y) + 1e-10
}

/// An axis-aligned rectangle.
#[derive(Debug, Clone, Copy)]
pub struct Rect {
    /// X coordinate of the left edge.
    pub x: f64,
    /// Y coordinate of the top edge.
    pub y: f64,
    /// Width (positive, extends rightward).
    pub w: f64,
    /// Height (positive, extends downward).
    pub h: f64,
}

impl Rect {
    pub fn new(x: f64, y: f64, w: f64, h: f64) -> Self {
        Self { x, y, w, h }
    }

    /// The four corners: top-left, top-right, bottom-right, bottom-left.
    pub fn corners(&self) -> [Point; 4] {
        [
            Point::new(self.x, self.y),
            Point::new(self.x + self.w, self.y),
            Point::new(self.x + self.w, self.y + self.h),
            Point::new(self.x, self.y + self.h),
        ]
    }

    /// The four edges as segments (top, right, bottom, left).
    pub fn edges(&self) -> [Segment; 4] {
        let c = self.corners();
        [
            Segment::new(c[0], c[1]),
            Segment::new(c[1], c[2]),
            Segment::new(c[2], c[3]),
            Segment::new(c[3], c[0]),
        ]
    }

    /// Check whether a point lies inside or on the boundary of this rectangle.
    pub fn contains(&self, p: &Point) -> bool {
        p.x >= self.x - 1e-10
            && p.x <= self.x + self.w + 1e-10
            && p.y >= self.y - 1e-10
            && p.y <= self.y + self.h + 1e-10
    }

    /// Return a new rectangle expanded by `margin` on each side.
    pub fn expanded(&self, margin: f64) -> Rect {
        Rect {
            x: self.x - margin,
            y: self.y - margin,
            w: self.w + 2.0 * margin,
            h: self.h + 2.0 * margin,
        }
    }
}

// ============================================================================
// Stackup and CostModel — added Task 2.1 for the 3D VG router refactor.
// ============================================================================

pub use crate::obstacles::ViaPadstack;

/// Board stackup definition: layer names + padstack catalog.
#[derive(Debug, Clone)]
pub struct Stackup {
    pub num_layers: usize,
    pub layer_names: Vec<String>, // ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
    pub padstacks: Vec<ViaPadstack>,
}

impl Stackup {
    /// Build a 4-layer synthetic stackup for testing, benchmarks, and the
    /// WASM shim. Production code should use `Stackup::from_design`.
    /// Layers: F.Cu=0, In1.Cu=1, In2.Cu=2, B.Cu=3.
    /// Padstacks are JLCPCB-compatible (BGA microvia, through, blind, buried).
    pub fn synthetic_4layer() -> Self {
        Stackup {
            num_layers: 4,
            layer_names: vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu".into(),
                "B.Cu".into(),
            ],
            padstacks: vec![
                // BGA microvia (Phase 1 Task 1.1) — fits at 0.5mm BGA pitch
                // Math: keepout 0.125+0.09=0.215, neighbor 0.15+0.09=0.24, pitch 0.5 → gap +0.045mm ✓
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.25,
                    drill: 0.15,
                    clearance: 0.09,
                },
                // Through via
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 3,
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                },
                // Blind F-In1 (preferred for fanout)
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 1,
                    pad_diameter: 0.30,
                    drill: 0.15,
                    clearance: 0.15,
                },
                // Blind F-In2 (skip layer)
                ViaPadstack {
                    from_layer: 0,
                    to_layer: 2,
                    pad_diameter: 0.40,
                    drill: 0.20,
                    clearance: 0.15,
                },
                // Blind In1-B
                ViaPadstack {
                    from_layer: 1,
                    to_layer: 3,
                    pad_diameter: 0.40,
                    drill: 0.20,
                    clearance: 0.15,
                },
                // Blind In2-B (preferred for B-side fanout)
                ViaPadstack {
                    from_layer: 2,
                    to_layer: 3,
                    pad_diameter: 0.30,
                    drill: 0.15,
                    clearance: 0.15,
                },
                // Buried In1-In2
                ViaPadstack {
                    from_layer: 1,
                    to_layer: 2,
                    pad_diameter: 0.40,
                    drill: 0.20,
                    clearance: 0.15,
                },
            ],
        }
    }
}

impl Stackup {
    /// Build a Stackup from a parsed TOML design. Layer names come from
    /// `design.board.stackup` with plane annotations stripped
    /// (e.g. "In2.Cu:GND" is excluded; only signal layers remain).
    /// Padstacks come from `design.board.stackup_vias`, with their
    /// `from`/`to` layer NAMES resolved to signal-only indices.
    /// Padstacks referencing plane layers are silently skipped.
    pub fn from_design(design: &designgraph::model::DesignGraph) -> Self {
        let layer_names: Vec<String> = design
            .board
            .stackup
            .as_ref()
            .map(|entries| {
                entries
                    .iter()
                    .filter(|e| !e.contains(':'))
                    .cloned()
                    .collect()
            })
            .unwrap_or_else(|| vec!["F.Cu".into(), "B.Cu".into()]);

        let num_layers = layer_names.len();
        let index_of = |name: &str| -> Option<u8> {
            layer_names.iter().position(|n| n == name).map(|i| i as u8)
        };

        let mut skipped_count = 0usize;
        let padstacks: Vec<ViaPadstack> = design.board.stackup_vias.iter()
            .filter_map(|v| {
                let from_layer = index_of(&v.from);
                let to_layer = index_of(&v.to);
                match (from_layer, to_layer) {
                    (Some(f), Some(t)) => Some(ViaPadstack {
                        from_layer: f, to_layer: t,
                        pad_diameter: v.pad_diameter,
                        drill: v.drill,
                        clearance: v.clearance,
                    }),
                    _ => {
                        skipped_count += 1;
                        eprintln!(
                            "warning: skipping stackup_via [{}: {} → {}] — layer name(s) not in signal stackup",
                            v.name.as_deref().unwrap_or("?"),
                            v.from, v.to
                        );
                        None
                    }
                }
            })
            .collect();

        if skipped_count > 0 {
            eprintln!(
                "  Stackup::from_design: {} padstacks skipped (unresolved layer names)",
                skipped_count
            );
        }

        Stackup {
            num_layers,
            layer_names,
            padstacks,
        }
    }

    /// Look up a signal-layer index by name (case-sensitive exact match).
    /// Returns None if the name isn't in this stackup.
    pub fn index_of(&self, name: &str) -> Option<u8> {
        self.layer_names
            .iter()
            .position(|n| n == name)
            .map(|i| i as u8)
    }

    /// Inverse of `index_of`: get the layer name at a given index.
    pub fn layer_name_at(&self, idx: u8) -> Option<&str> {
        self.layer_names.get(idx as usize).map(|s| s.as_str())
    }

    /// The top signal layer (smallest index). By convention F.Cu, but this
    /// helper doesn't assume that — it returns whatever is at index 0.
    pub fn top_signal_layer(&self) -> u8 {
        0
    }

    /// The bottom signal layer (largest index). By convention B.Cu, but
    /// this helper returns whatever is at num_layers - 1.
    pub fn bottom_signal_layer(&self) -> u8 {
        (self.num_layers - 1) as u8
    }
}

/// Cost model for the 3D product-graph A*.
#[derive(Debug, Clone)]
pub struct CostModel {
    /// Per-layer trace cost multiplier (per unit length). One entry per
    /// layer in the stackup.
    pub layer_trace_cost: Vec<f64>,
    /// Via cost matrix (mm-equivalent of trace length).
    /// `via_cost[from][to]` is symmetric; diagonal is 0.0.
    /// Size is num_layers × num_layers.
    pub via_cost: Vec<Vec<f64>>,
    /// Discount multiplier for vias on BGA-source nets (e.g. 0.5 = half cost).
    pub bga_via_discount: f64,
    /// Discount multiplier for power vias (GND, +3V3) (e.g. 0.3).
    pub power_via_discount: f64,
    /// Bend cost in mm-equivalent.
    pub bend_cost_45: f64,
    pub bend_cost_90: f64,
    /// Negotiation: per-iteration cost multiplier on congested nodes.
    pub negotiation_multiplier: f64,
}

impl CostModel {
    /// Build a default cost model sized to the given stackup. Costs
    /// default to unit-length trace cost 1.0 per layer, via cost
    /// proportional to layer span (|from - to|) with a floor of 1.5.
    /// Callers may override values after construction.
    pub fn from_stackup(stackup: &Stackup) -> Self {
        let n = stackup.num_layers;
        let layer_trace_cost = vec![1.0; n];
        let mut via_cost = vec![vec![f64::INFINITY; n]; n];
        for i in 0..n {
            via_cost[i][i] = 0.0;
            for j in 0..n {
                if i == j {
                    continue;
                }
                let span = (i as f64 - j as f64).abs();
                // Quadratic penalty on span: a single F→B through-via
                // (span=5) costs more than two stacked microvias
                // F→In1 + In1→B (spans 1 + 4). At 0.5mm BGA pitch this
                // matters because the through-via padstack (0.45mm pad)
                // doesn't fit at adjacent BGA pad columns; the router
                // must prefer the stacked-microvia path that uses
                // smaller padstacks (BGA microvia 0.23mm + stacked
                // In1-B microvia 0.25mm).
                via_cost[i][j] = (1.5 * span * span).max(1.5);
            }
        }
        CostModel {
            layer_trace_cost,
            via_cost,
            bga_via_discount: 0.7,
            power_via_discount: 0.3,
            bend_cost_45: 0.5,
            bend_cost_90: 1.49,
            negotiation_multiplier: 1.5,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_distance() {
        let a = Point::new(0.0, 0.0);
        let b = Point::new(3.0, 4.0);
        assert!((a.distance_to(&b) - 5.0).abs() < 1e-10);
    }

    #[test]
    fn point_eq_hash() {
        use std::collections::HashSet;
        let a = Point::new(1.0, 2.0);
        let b = Point::new(1.0, 2.0);
        let c = Point::new(1.0, 3.0);
        assert_eq!(a, b);
        assert_ne!(a, c);

        let mut set = HashSet::new();
        set.insert(a);
        assert!(set.contains(&b));
        assert!(!set.contains(&c));
    }

    #[test]
    fn segment_crossing() {
        // X-shaped crossing
        let s1 = Segment::new(Point::new(0.0, 0.0), Point::new(4.0, 4.0));
        let s2 = Segment::new(Point::new(0.0, 4.0), Point::new(4.0, 0.0));
        assert!(s1.intersects(&s2));
    }

    #[test]
    fn segment_parallel_no_cross() {
        let s1 = Segment::new(Point::new(0.0, 0.0), Point::new(4.0, 0.0));
        let s2 = Segment::new(Point::new(0.0, 1.0), Point::new(4.0, 1.0));
        assert!(!s1.intersects(&s2));
    }

    #[test]
    fn segment_t_touch() {
        // T-junction: endpoint of s2 touches s1
        let s1 = Segment::new(Point::new(0.0, 0.0), Point::new(4.0, 0.0));
        let s2 = Segment::new(Point::new(2.0, -1.0), Point::new(2.0, 0.0));
        assert!(s1.intersects(&s2));
    }

    #[test]
    fn segment_non_crossing_l() {
        let s1 = Segment::new(Point::new(0.0, 0.0), Point::new(2.0, 0.0));
        let s2 = Segment::new(Point::new(3.0, 0.0), Point::new(3.0, 2.0));
        assert!(!s1.intersects(&s2));
    }

    #[test]
    fn rect_contains() {
        let r = Rect::new(1.0, 1.0, 4.0, 3.0);
        assert!(r.contains(&Point::new(2.0, 2.0)));
        assert!(r.contains(&Point::new(1.0, 1.0))); // corner
        assert!(r.contains(&Point::new(5.0, 4.0))); // opposite corner
        assert!(!r.contains(&Point::new(0.0, 0.0)));
        assert!(!r.contains(&Point::new(6.0, 2.0)));
    }

    #[test]
    fn rect_expanded() {
        let r = Rect::new(2.0, 3.0, 4.0, 5.0);
        let e = r.expanded(1.0);
        assert!((e.x - 1.0).abs() < 1e-10);
        assert!((e.y - 2.0).abs() < 1e-10);
        assert!((e.w - 6.0).abs() < 1e-10);
        assert!((e.h - 7.0).abs() < 1e-10);
    }

    #[test]
    fn rect_edges_form_closed_loop() {
        let r = Rect::new(0.0, 0.0, 3.0, 2.0);
        let edges = r.edges();
        // Each edge's end should be the next edge's start
        for i in 0..4 {
            let next = (i + 1) % 4;
            assert_eq!(edges[i].p2, edges[next].p1);
        }
    }

    #[test]
    fn segment_intersects_rect_edge() {
        let r = Rect::new(2.0, 0.0, 2.0, 2.0);
        // Line from (0,1) to (5,1) should cross left and right edges
        let line = Segment::new(Point::new(0.0, 1.0), Point::new(5.0, 1.0));
        let edges = r.edges();
        let crossings: Vec<_> = edges.iter().filter(|e| line.intersects(e)).collect();
        assert_eq!(crossings.len(), 2);
    }
}

#[cfg(test)]
mod stackup_helpers_tests {
    use super::*;

    fn build_stackup(names: &[&str]) -> Stackup {
        Stackup {
            num_layers: names.len(),
            layer_names: names.iter().map(|s| s.to_string()).collect(),
            padstacks: Vec::new(),
        }
    }

    #[test]
    fn index_of_finds_layer_by_name() {
        let s = build_stackup(&["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]);
        assert_eq!(s.index_of("F.Cu"), Some(0));
        assert_eq!(s.index_of("In1.Cu"), Some(1));
        assert_eq!(s.index_of("B.Cu"), Some(3));
        assert_eq!(s.index_of("Does.Not.Exist"), None);
    }

    #[test]
    fn layer_name_at_returns_name_or_none() {
        let s = build_stackup(&["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(s.layer_name_at(0), Some("F.Cu"));
        assert_eq!(s.layer_name_at(2), Some("B.Cu"));
        assert_eq!(s.layer_name_at(5), None);
    }

    #[test]
    fn top_and_bottom_signal_layers() {
        let s = build_stackup(&["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(s.top_signal_layer(), 0);
        assert_eq!(s.bottom_signal_layer(), 2);
    }
}

#[cfg(test)]
mod cost_model_runtime_tests {
    use super::*;

    #[test]
    fn cost_model_from_stackup_sizes_matrix_correctly() {
        let s = Stackup {
            num_layers: 3,
            layer_names: vec!["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()],
            padstacks: Vec::new(),
        };
        let cm = CostModel::from_stackup(&s);
        assert_eq!(cm.layer_trace_cost.len(), 3);
        assert_eq!(cm.via_cost.len(), 3);
        assert_eq!(cm.via_cost[0].len(), 3);
    }

    #[test]
    fn cost_model_from_stackup_diagonal_is_zero() {
        let s = Stackup {
            num_layers: 6,
            layer_names: vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu".into(),
                "In3.Cu".into(),
                "In4.Cu".into(),
                "B.Cu".into(),
            ],
            padstacks: Vec::new(),
        };
        let cm = CostModel::from_stackup(&s);
        for i in 0..6 {
            assert_eq!(cm.via_cost[i][i], 0.0, "diagonal[{}] must be 0", i);
        }
    }
}

#[cfg(test)]
mod from_design_tests {
    use super::*;
    use designgraph::model::board::{Board, ViaPadstackSpec};
    use designgraph::model::DesignGraph;

    fn minimal_design_with_stackup(
        stackup: Vec<String>,
        vias: Vec<ViaPadstackSpec>,
    ) -> DesignGraph {
        DesignGraph {
            board: Board {
                name: "test".into(),
                description: None,
                revision: None,
                width: 100.0,
                height: 100.0,
                layers: stackup.len() as u8,
                stackup: Some(stackup),
                net_classes: Vec::new(),
                stackup_vias: vias,
            },
            components: Vec::new(),
            nets: Vec::new(),
            constraints: None,
            placement: None,
            routing: None,
            violations: Vec::new(),
            routing_constraints: None,
        }
    }

    #[test]
    fn from_design_strips_plane_annotations_from_layer_names() {
        let design = minimal_design_with_stackup(
            vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu:GND".into(),
                "B.Cu".into(),
            ],
            Vec::new(),
        );
        let stackup = Stackup::from_design(&design);
        // Signal layers only (plane stripped)
        assert_eq!(stackup.layer_names, vec!["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(stackup.num_layers, 3);
        assert_eq!(stackup.padstacks.len(), 0);
    }

    #[test]
    fn from_design_resolves_padstack_layer_names_to_signal_indices() {
        let design = minimal_design_with_stackup(
            vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu:GND".into(),
                "In3.Cu:+3V3".into(),
                "In4.Cu:+1V2".into(),
                "B.Cu".into(),
            ],
            vec![
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "In1.Cu".into(),
                    pad_diameter: 0.25,
                    drill: 0.15,
                    clearance: 0.09,
                    name: Some("microvia".into()),
                },
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "B.Cu".into(),
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                    name: Some("through".into()),
                },
            ],
        );
        let stackup = Stackup::from_design(&design);
        // 6-layer TOML with 3 planes → 3 signal layers
        assert_eq!(stackup.layer_names, vec!["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(stackup.num_layers, 3);
        assert_eq!(stackup.padstacks.len(), 2);
        // microvia: F.Cu (0) → In1.Cu (1)
        assert_eq!(stackup.padstacks[0].from_layer, 0);
        assert_eq!(stackup.padstacks[0].to_layer, 1);
        assert!((stackup.padstacks[0].pad_diameter - 0.25).abs() < 1e-9);
        // through: F.Cu (0) → B.Cu (2 — signal-only index)
        assert_eq!(stackup.padstacks[1].from_layer, 0);
        assert_eq!(stackup.padstacks[1].to_layer, 2);
    }

    #[test]
    fn from_design_skips_padstacks_referencing_plane_layers() {
        // A padstack that references a plane layer (In2.Cu) by name can't
        // resolve because planes are stripped. Should be silently dropped
        // with a warning.
        let design = minimal_design_with_stackup(
            vec!["F.Cu".into(), "In2.Cu:GND".into(), "B.Cu".into()],
            vec![
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "In2.Cu".into(),
                    pad_diameter: 0.30,
                    drill: 0.15,
                    clearance: 0.15,
                    name: None,
                },
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "B.Cu".into(),
                    pad_diameter: 0.45,
                    drill: 0.20,
                    clearance: 0.15,
                    name: None,
                },
            ],
        );
        let stackup = Stackup::from_design(&design);
        // Only the F.Cu→B.Cu padstack resolves; F.Cu→In2.Cu is skipped.
        assert_eq!(stackup.padstacks.len(), 1);
        assert!((stackup.padstacks[0].pad_diameter - 0.45).abs() < 1e-9);
    }

    #[test]
    fn from_design_picks_up_hdi_microvia_variants_for_existing_spans() {
        // Simulates the post-Phase-4.10.C kehvm catalog: 6-layer stackup
        // with 3 planes; signal-layer spans F.Cu↔In1.Cu and In1.Cu↔B.Cu
        // each have BOTH the legacy 0.23/0.10 padstack AND a new 0.175/0.075
        // HDI variant.
        let design = minimal_design_with_stackup(
            vec![
                "F.Cu".into(),
                "In1.Cu".into(),
                "In2.Cu:GND".into(),
                "In3.Cu:+3V3".into(),
                "In4.Cu:+1V2".into(),
                "B.Cu".into(),
            ],
            vec![
                // Legacy F→In1
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "In1.Cu".into(),
                    pad_diameter: 0.23,
                    drill: 0.10,
                    clearance: 0.07,
                    name: Some("BGA microvia".into()),
                },
                // New HDI F→In1
                ViaPadstackSpec {
                    from: "F.Cu".into(),
                    to: "In1.Cu".into(),
                    pad_diameter: 0.175,
                    drill: 0.075,
                    clearance: 0.05,
                    name: Some("HDI microvia F-In1 (tight)".into()),
                },
                // Legacy In1→B
                ViaPadstackSpec {
                    from: "In1.Cu".into(),
                    to: "B.Cu".into(),
                    pad_diameter: 0.25,
                    drill: 0.15,
                    clearance: 0.09,
                    name: Some("Stacked microvia In1-B (HDI)".into()),
                },
                // New HDI In1→B
                ViaPadstackSpec {
                    from: "In1.Cu".into(),
                    to: "B.Cu".into(),
                    pad_diameter: 0.175,
                    drill: 0.075,
                    clearance: 0.05,
                    name: Some("HDI microvia In1-B (tight)".into()),
                },
            ],
        );
        let stackup = Stackup::from_design(&design);
        // 6-layer TOML with 3 planes → 3 signal layers F, In1, B at signal indices 0, 1, 2.
        assert_eq!(stackup.layer_names, vec!["F.Cu", "In1.Cu", "B.Cu"]);
        assert_eq!(stackup.num_layers, 3);
        // All 4 padstacks resolve (none reference planes).
        assert_eq!(stackup.padstacks.len(), 4);

        // Verify each HDI variant survives the resolution.
        let tight_f_in1 = stackup.padstacks.iter().find(|p| {
            p.from_layer == 0 && p.to_layer == 1 && (p.pad_diameter - 0.175).abs() < 1e-9
        });
        assert!(tight_f_in1.is_some(), "tight F→In1 HDI padstack missing");

        let tight_in1_b = stackup.padstacks.iter().find(|p| {
            p.from_layer == 1 && p.to_layer == 2 && (p.pad_diameter - 0.175).abs() < 1e-9
        });
        assert!(tight_in1_b.is_some(), "tight In1→B HDI padstack missing");
    }
}

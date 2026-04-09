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
        Self { x, y, layer: if layer == 255 { None } else { Some(layer) } }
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

        if ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0))
            && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))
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

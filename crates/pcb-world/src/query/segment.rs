use crate::ids::{NetId, ObjectId};
use crate::object::{Layer, Point, WorldObject};
use crate::SpatialWorld;

#[derive(Debug, Clone, PartialEq)]
pub enum SegmentHit {
    Track { id: ObjectId, net: NetId },
    Via { id: ObjectId, net: NetId },
    Pad { id: ObjectId },
    Keepout { id: ObjectId },
}

pub fn query_segment(
    world: &SpatialWorld,
    seg: (Point, Point),
    layer: &Layer,
    clearance: f64,
) -> Vec<SegmentHit> {
    let mut out = Vec::new();
    for (id, entry) in world.iter() {
        match &entry.object {
            WorldObject::Track {
                net,
                layer: tlayer,
                polyline,
                width,
            } if tlayer == layer => {
                if track_segment_within(seg, polyline, *width, clearance) {
                    out.push(SegmentHit::Track {
                        id,
                        net: net.clone(),
                    });
                }
            }
            WorldObject::Via { net, span, pos, .. } if span.0 == *layer || span.1 == *layer => {
                if point_to_segment_distance(*pos, seg.0, seg.1) < clearance {
                    out.push(SegmentHit::Via {
                        id,
                        net: net.clone(),
                    });
                }
            }
            _ => {}
        }
    }
    out
}

fn track_segment_within(
    seg: (Point, Point),
    polyline: &[Point],
    width: f64,
    clearance: f64,
) -> bool {
    let total_clearance = width * 0.5 + clearance;
    polyline.windows(2).any(|w| {
        min_distance_between_segments(seg, (w[0], w[1])) <= total_clearance
    })
}

/// Computes the minimum distance between two line segments.
/// If the segments intersect, returns 0.0.
fn min_distance_between_segments(seg1: (Point, Point), seg2: (Point, Point)) -> f64 {
    // Check if segments intersect
    if segments_intersect(seg1, seg2) {
        return 0.0;
    }

    let (p1, p2) = seg1;
    let (q1, q2) = seg2;

    // Distance from p1 to seg2
    let d1 = point_to_segment_distance(p1, q1, q2);
    // Distance from p2 to seg2
    let d2 = point_to_segment_distance(p2, q1, q2);
    // Distance from q1 to seg1
    let d3 = point_to_segment_distance(q1, p1, p2);
    // Distance from q2 to seg1
    let d4 = point_to_segment_distance(q2, p1, p2);

    d1.min(d2).min(d3).min(d4)
}

/// Check if two line segments intersect or touch.
/// Uses the orientation method.
fn segments_intersect(seg1: (Point, Point), seg2: (Point, Point)) -> bool {
    let (p1, q1) = seg1;
    let (p2, q2) = seg2;

    let o1 = orientation(p1, q1, p2);
    let o2 = orientation(p1, q1, q2);
    let o3 = orientation(p2, q2, p1);
    let o4 = orientation(p2, q2, q1);

    // General case: different orientations
    if o1 != o2 && o3 != o4 {
        return true;
    }

    // Special cases: collinear and on segment
    if o1 == 0 && on_segment(p1, p2, q1) {
        return true;
    }
    if o2 == 0 && on_segment(p1, q2, q1) {
        return true;
    }
    if o3 == 0 && on_segment(p2, p1, q2) {
        return true;
    }
    if o4 == 0 && on_segment(p2, q1, q2) {
        return true;
    }

    false
}

/// Computes orientation of triplet (p, q, r).
/// Returns: 0 if collinear, 1 if clockwise, 2 if counterclockwise
fn orientation(p: Point, q: Point, r: Point) -> i32 {
    let val = (q.1 - p.1) * (r.0 - q.0) - (q.0 - p.0) * (r.1 - q.1);
    if val.abs() < 1e-9 {
        0
    } else if val > 0.0 {
        1
    } else {
        2
    }
}

/// Check if point q lies on segment pr (given that p, q, r are collinear)
fn on_segment(p: Point, q: Point, r: Point) -> bool {
    q.0 <= p.0.max(r.0)
        && q.0 >= p.0.min(r.0)
        && q.1 <= p.1.max(r.1)
        && q.1 >= p.1.min(r.1)
}

/// Distance from a point to a line segment.
/// Finds the closest point on the segment to the given point and returns the distance.
fn point_to_segment_distance(p: Point, a: Point, b: Point) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;

    if len2 == 0.0 {
        // Segment is a point
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }

    // Project point onto the line; clamp to segment bounds
    let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
    let t = t.clamp(0.0, 1.0);

    let closest = (a.0 + t * dx, a.1 + t * dy);
    ((p.0 - closest.0).powi(2) + (p.1 - closest.1).powi(2)).sqrt()
}

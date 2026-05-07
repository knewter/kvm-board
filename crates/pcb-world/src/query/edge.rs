use crate::ids::SegmentId;
use crate::object::{Point, WorldObject};
use crate::SpatialWorld;

pub fn query_edge_sdf(world: &SpatialWorld, point: Point) -> f64 {
    world.board_edge().signed_distance(point)
}

pub fn query_edge_slack(world: &SpatialWorld) -> Vec<(SegmentId, f64)> {
    let Some(poly) = &world.board_edge().polygon else {
        return Vec::new();
    };
    let exterior_pts: Vec<Point> = poly
        .exterior()
        .points()
        .map(|p| (p.x(), p.y()))
        .collect();
    if exterior_pts.len() < 2 {
        return Vec::new();
    }

    let mut object_points: Vec<Point> = Vec::new();
    for (_id, entry) in world.iter() {
        match &entry.object {
            WorldObject::Track { polyline, .. } => object_points.extend(polyline.iter().cloned()),
            WorldObject::Via { pos, .. } => object_points.push(*pos),
            WorldObject::Component { pos, courtyard, .. } => {
                object_points.push(*pos);
                object_points.extend(courtyard.iter().cloned());
            }
            _ => {}
        }
    }

    let mut out = Vec::new();
    for (i, w) in exterior_pts.windows(2).enumerate() {
        let seg = (w[0], w[1]);
        let mut min_d = f64::INFINITY;
        for p in &object_points {
            let d = point_to_seg_distance(*p, seg);
            if d < min_d {
                min_d = d;
            }
        }
        out.push((SegmentId(i as u32), if min_d.is_finite() { min_d } else { 0.0 }));
    }
    out
}

fn point_to_seg_distance(p: Point, seg: (Point, Point)) -> f64 {
    let (a, b) = seg;
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 == 0.0 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }
    let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
    let t = t.clamp(0.0, 1.0);
    let proj = (a.0 + t * dx, a.1 + t * dy);
    ((p.0 - proj.0).powi(2) + (p.1 - proj.1).powi(2)).sqrt()
}

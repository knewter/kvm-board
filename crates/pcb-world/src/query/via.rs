use crate::ids::{NetId, ObjectId};
use crate::object::{Layer, Point, WorldObject};
use crate::SpatialWorld;

#[derive(Debug, Clone, PartialEq)]
pub enum ViaHit {
    Via { id: ObjectId, net: NetId },
    Pad { id: ObjectId },
    Keepout { id: ObjectId },
    Track { id: ObjectId, net: NetId },
}

pub fn query_via(
    world: &SpatialWorld,
    span: (Layer, Layer),
    pos: Point,
    keepout_radius: f64,
) -> Vec<ViaHit> {
    let mut out = Vec::new();
    for (id, entry) in world.iter() {
        match &entry.object {
            WorldObject::Via {
                net,
                span: other_span,
                pos: other_pos,
                ..
            } if spans_overlap(&span, other_span) => {
                let d = (pos.0 - other_pos.0).hypot(pos.1 - other_pos.1);
                if d < keepout_radius {
                    out.push(ViaHit::Via {
                        id,
                        net: net.clone(),
                    });
                }
            }
            WorldObject::Track {
                net,
                layer: tlayer,
                polyline,
                width,
            } if *tlayer == span.0 || *tlayer == span.1 => {
                let half = *width * 0.5 + keepout_radius;
                if polyline.windows(2).any(|w| {
                    point_to_seg_distance(pos, (w[0], w[1])) < half
                }) {
                    out.push(ViaHit::Track {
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

fn spans_overlap(a: &(Layer, Layer), b: &(Layer, Layer)) -> bool {
    a.0 == b.0 || a.0 == b.1 || a.1 == b.0 || a.1 == b.1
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

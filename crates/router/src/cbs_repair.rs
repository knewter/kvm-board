//! CBS (Conflict-Based Search) local repair for same-layer crossings.

use crate::geometry::{Point, Segment};
use crate::router::RouteResult;

#[derive(Debug, Clone)]
pub struct Conflict {
    pub net_a: String,
    pub net_b: String,
    pub layer: String,
    pub cross_x: f64,
    pub cross_y: f64,
}

/// Detect all same-layer crossings in routed traces.
pub fn detect_conflicts(routes: &[RouteResult]) -> Vec<Conflict> {
    let mut conflicts = Vec::new();
    for i in 0..routes.len() {
        for j in (i+1)..routes.len() {
            let ri = &routes[i];
            let rj = &routes[j];
            if ri.layer != rj.layer || ri.net_name == rj.net_name { continue; }
            for wi in ri.points.windows(2) {
                let si = Segment::new(Point::new(wi[0].0, wi[0].1), Point::new(wi[1].0, wi[1].1));
                for wj in rj.points.windows(2) {
                    let sj = Segment::new(Point::new(wj[0].0, wj[0].1), Point::new(wj[1].0, wj[1].1));
                    if si.intersects(&sj) {
                        conflicts.push(Conflict {
                            net_a: ri.net_name.clone(),
                            net_b: rj.net_name.clone(),
                            layer: ri.layer.clone(),
                            cross_x: (wi[0].0 + wi[1].0 + wj[0].0 + wj[1].0) / 4.0,
                            cross_y: (wi[0].1 + wi[1].1 + wj[0].1 + wj[1].1) / 4.0,
                        });
                    }
                }
            }
        }
    }
    // Deduplicate by net pair
    conflicts.sort_by(|a, b| (&a.net_a, &a.net_b).cmp(&(&b.net_a, &b.net_b)));
    conflicts.dedup_by(|a, b| a.net_a == b.net_a && a.net_b == b.net_b);
    conflicts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_crossing_traces() {
        let routes = vec![
            RouteResult {
                net_name: "net1".to_string(),
                points: vec![(0.0, 5.0), (10.0, 5.0)],
                layer: "F.Cu".to_string(),
                width: 0.15,
            },
            RouteResult {
                net_name: "net2".to_string(),
                points: vec![(5.0, 0.0), (5.0, 10.0)],
                layer: "F.Cu".to_string(),
                width: 0.15,
            },
        ];
        let conflicts = detect_conflicts(&routes);
        assert_eq!(conflicts.len(), 1);
        assert_eq!(conflicts[0].net_a, "net1");
    }

    #[test]
    fn no_conflict_different_layers() {
        let routes = vec![
            RouteResult {
                net_name: "net1".to_string(),
                points: vec![(0.0, 5.0), (10.0, 5.0)],
                layer: "F.Cu".to_string(),
                width: 0.15,
            },
            RouteResult {
                net_name: "net2".to_string(),
                points: vec![(5.0, 0.0), (5.0, 10.0)],
                layer: "B.Cu".to_string(),
                width: 0.15,
            },
        ];
        assert_eq!(detect_conflicts(&routes).len(), 0);
    }
}

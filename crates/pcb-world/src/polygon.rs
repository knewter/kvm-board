use geo::algorithm::contains::Contains;
use geo::algorithm::euclidean_distance::EuclideanDistance;
use geo_types::{Point as GeoPoint, Polygon};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BoardEdgePolygon {
    pub polygon: Option<Polygon<f64>>,
}

impl BoardEdgePolygon {
    pub fn set(&mut self, poly: Polygon<f64>) {
        self.polygon = Some(poly);
    }

    pub fn signed_distance(&self, point: (f64, f64)) -> f64 {
        let Some(poly) = &self.polygon else {
            return 0.0;
        };
        let p = GeoPoint::new(point.0, point.1);
        let d = poly.exterior().euclidean_distance(&p);
        if poly.contains(&p) {
            d
        } else {
            -d
        }
    }
}

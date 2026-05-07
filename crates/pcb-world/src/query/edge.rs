use crate::object::Point;
use crate::SpatialWorld;

pub fn query_edge_sdf(world: &SpatialWorld, point: Point) -> f64 {
    world.board_edge().signed_distance(point)
}

use crate::gcell::GCellState;
use crate::ids::GCellCoord;
use crate::SpatialWorld;

pub fn query_gcell(world: &SpatialWorld, coord: GCellCoord) -> Option<GCellState> {
    world.gcell_grid().get(coord).copied()
}

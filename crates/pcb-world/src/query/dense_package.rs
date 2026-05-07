use crate::dense_package::EscapeState;
use crate::ids::PkgId;
use crate::SpatialWorld;

pub fn query_dense_package(world: &SpatialWorld, id: PkgId) -> Option<EscapeState> {
    let pkg = world.dense_package(id)?;
    Some(EscapeState {
        pkg_id: pkg.id,
        pad_count: pkg.pad_count,
        feasible_escapes_per_pad: vec![0; pkg.pad_count],
    })
}

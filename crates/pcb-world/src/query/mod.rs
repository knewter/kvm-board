pub mod edge;
pub mod pad;
pub mod segment;
pub mod via;

pub use edge::{query_edge_sdf, query_edge_slack};
pub use pad::{query_pad_access, EscapeDir, PadAccess};
pub use segment::{query_segment, SegmentHit};
pub use via::{query_via, ViaHit};

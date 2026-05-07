use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Snapshot(pub u64);

#[derive(Debug, Error)]
pub enum SnapshotError {
    #[error("snapshot {0:?} is stale or unknown")]
    Stale(Snapshot),
}

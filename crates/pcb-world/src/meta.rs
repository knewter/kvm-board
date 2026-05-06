use serde::{Deserialize, Serialize};

use crate::ids::{NetId, PkgId, RefDes};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CommitState {
    Provisional,
    Committed,
    RippedUp,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Stage {
    Place,
    Escape,
    GlobalRoute,
    DetailedRoute,
    PostRoute,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Owner {
    Stage(Stage),
    Net(NetId),
    Component(RefDes),
    DensePackage(PkgId),
}

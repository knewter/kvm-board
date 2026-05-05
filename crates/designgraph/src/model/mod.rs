pub mod board;
pub mod component;
pub mod constraint;
pub mod net;
pub mod placement;
pub mod routing;
pub mod routing_constraints;
pub mod violation;

pub use board::{Board, NetClass};
pub use component::Component;
pub use constraint::Constraints;
pub use net::Net;
pub use placement::Placement;
pub use routing::Routing;
pub use routing_constraints::{
    DiffPairConstraints, EndpointAccessConstraints, LayerAssignmentConstraints, RoutingConstraints,
    TopologyConstraints, ValidationConstraints,
};
pub use violation::Violation;

#[derive(Debug, Clone)]
pub struct DesignGraph {
    pub board: Board,
    pub components: Vec<Component>,
    pub nets: Vec<Net>,
    pub constraints: Option<Constraints>,
    pub placement: Option<Placement>,
    pub routing: Option<Routing>,
    pub violations: Vec<Violation>,
    /// Typed routing-engine constraints. `None` means defaults are used
    /// (preserving behaviour for boards that haven't migrated their TOML).
    pub routing_constraints: Option<RoutingConstraints>,
}

use std::collections::HashSet;
use std::fmt;

use crate::model::DesignGraph;

/// A validation error found in a `DesignGraph`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ValidationError {
    pub kind: ValidationErrorKind,
    pub message: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ValidationErrorKind {
    DuplicateRef,
    UnknownRefInNet,
    UnknownRefInConstraint,
    InvalidBoardDimensions,
}

impl fmt::Display for ValidationError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}: {}", self.kind, self.message)
    }
}

impl DesignGraph {
    /// Validate the design graph for structural correctness.
    ///
    /// Returns `Ok(())` if valid, or `Err(errors)` with all problems found.
    pub fn validate(&self) -> Result<(), Vec<ValidationError>> {
        let mut errors = Vec::new();

        self.check_board_dimensions(&mut errors);

        let valid_refs = self.check_duplicate_refs(&mut errors);

        self.check_net_pin_refs(&valid_refs, &mut errors);

        self.check_constraint_refs(&valid_refs, &mut errors);

        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors)
        }
    }

    /// Board width and height must be positive.
    fn check_board_dimensions(&self, errors: &mut Vec<ValidationError>) {
        if self.board.width <= 0.0 {
            errors.push(ValidationError {
                kind: ValidationErrorKind::InvalidBoardDimensions,
                message: format!("board width must be > 0, got {}", self.board.width),
            });
        }
        if self.board.height <= 0.0 {
            errors.push(ValidationError {
                kind: ValidationErrorKind::InvalidBoardDimensions,
                message: format!("board height must be > 0, got {}", self.board.height),
            });
        }
    }

    /// Check for duplicate component refs. Returns the set of valid (unique) refs.
    fn check_duplicate_refs(&self, errors: &mut Vec<ValidationError>) -> HashSet<String> {
        let mut seen = HashSet::new();
        let mut valid = HashSet::new();
        for comp in &self.components {
            if !seen.insert(comp.ref_.clone()) {
                errors.push(ValidationError {
                    kind: ValidationErrorKind::DuplicateRef,
                    message: format!("duplicate component ref: {}", comp.ref_),
                });
            } else {
                valid.insert(comp.ref_.clone());
            }
        }
        valid
    }

    /// Check that net pin references point to existing components.
    ///
    /// Pin refs have the form `"COMP.pin"` — we extract the component part
    /// and verify it exists in the component list.
    fn check_net_pin_refs(&self, valid_refs: &HashSet<String>, errors: &mut Vec<ValidationError>) {
        for net in &self.nets {
            for pin_ref in &net.pins {
                let comp_ref = extract_component_ref(pin_ref);
                if !valid_refs.contains(comp_ref) {
                    errors.push(ValidationError {
                        kind: ValidationErrorKind::UnknownRefInNet,
                        message: format!(
                            "net '{}' references unknown component '{}' (from pin '{}')",
                            net.name, comp_ref, pin_ref
                        ),
                    });
                }
            }
        }
    }

    /// Check that constraint refs point to existing components.
    fn check_constraint_refs(
        &self,
        valid_refs: &HashSet<String>,
        errors: &mut Vec<ValidationError>,
    ) {
        let constraints = match &self.constraints {
            Some(c) => c,
            None => return,
        };

        // Edge constraints
        if let Some(edges) = &constraints.edge {
            for edge in edges {
                if !valid_refs.contains(&edge.ref_) {
                    errors.push(ValidationError {
                        kind: ValidationErrorKind::UnknownRefInConstraint,
                        message: format!(
                            "edge constraint references unknown component '{}'",
                            edge.ref_
                        ),
                    });
                }
            }
        }

        // Module constraints — check header refs
        if let Some(modules) = &constraints.module {
            for module in modules {
                for header in &module.headers {
                    if !valid_refs.contains(header) {
                        errors.push(ValidationError {
                            kind: ValidationErrorKind::UnknownRefInConstraint,
                            message: format!(
                                "module '{}' references unknown header '{}'",
                                module.name, header
                            ),
                        });
                    }
                }
            }
        }

        // Group constraints
        if let Some(groups) = &constraints.group {
            for group in groups {
                for r in &group.refs {
                    if !valid_refs.contains(r) {
                        errors.push(ValidationError {
                            kind: ValidationErrorKind::UnknownRefInConstraint,
                            message: format!(
                                "group '{}' references unknown component '{}'",
                                group.name, r
                            ),
                        });
                    }
                }
            }
        }

        // Near constraints
        if let Some(nears) = &constraints.near {
            for near in nears {
                if !valid_refs.contains(&near.ref_) {
                    errors.push(ValidationError {
                        kind: ValidationErrorKind::UnknownRefInConstraint,
                        message: format!(
                            "near constraint references unknown component '{}'",
                            near.ref_
                        ),
                    });
                }
                if !valid_refs.contains(&near.target) {
                    errors.push(ValidationError {
                        kind: ValidationErrorKind::UnknownRefInConstraint,
                        message: format!(
                            "near constraint references unknown target '{}'",
                            near.target
                        ),
                    });
                }
            }
        }

        // Fixed placement constraints
        if let Some(fixed) = &constraints.fixed {
            for fc in fixed {
                if !valid_refs.contains(&fc.ref_) {
                    errors.push(ValidationError {
                        kind: ValidationErrorKind::UnknownRefInConstraint,
                        message: format!(
                            "fixed constraint references unknown component '{}'",
                            fc.ref_
                        ),
                    });
                }
            }
        }
    }
}

/// Extract the component ref from a pin reference like `"U1.VIN"` or `"psu.U1.VIN"`.
///
/// For simple refs like `"U1.VIN"`, returns `"U1"`.
/// For subcircuit-prefixed refs like `"psu.U1.VIN"`, returns `"psu.U1"`.
/// The last dot-separated segment is always the pin name.
fn extract_component_ref(pin_ref: &str) -> &str {
    match pin_ref.rfind('.') {
        Some(pos) => &pin_ref[..pos],
        None => pin_ref,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::constraint::{
        EdgeConstraint, FixedConstraint, GroupConstraint, NearConstraint,
    };
    use crate::model::{Board, Component, Constraints, Net};
    use indexmap::IndexMap;

    fn minimal_board() -> Board {
        Board {
            name: "test".into(),
            description: None,
            revision: None,
            width: 100.0,
            height: 80.0,
            layers: 4,
            stackup: None,
            net_classes: Vec::new(),
            stackup_vias: Vec::new(),
        }
    }

    fn make_component(ref_: &str) -> Component {
        Component {
            ref_: ref_.into(),
            value: "100nF".into(),
            footprint: "0402".into(),
            mpn: None,
            model: None,
            subcircuit: None,
            pins: IndexMap::new(),
            swappable_pad_groups: Vec::new(),
        }
    }

    fn valid_graph() -> DesignGraph {
        DesignGraph {
            board: minimal_board(),
            components: vec![
                make_component("U1"),
                make_component("C1"),
                make_component("R1"),
            ],
            nets: vec![Net {
                name: "VCC".into(),
                pins: vec!["U1.VIN".into(), "C1.1".into()],
                port: None,
                class: None,
            }],
            constraints: Some(Constraints {
                edge: Some(vec![EdgeConstraint {
                    ref_: "U1".into(),
                    side: "top".into(),
                    align: None,
                    label: None,
                    pcb_edge_offset: None,
                    rotation: None,
                }]),
                module: None,
                group: Some(vec![GroupConstraint {
                    name: "caps".into(),
                    refs: vec!["C1".into(), "R1".into()],
                    zone: None,
                    stack: None,
                    spacing: None,
                }]),
                near: Some(vec![NearConstraint {
                    ref_: "C1".into(),
                    target: "U1".into(),
                    max_distance: Some(5.0),
                }]),
                fixed: Some(vec![FixedConstraint {
                    ref_: "R1".into(),
                    x: 10.0,
                    y: 20.0,
                    rotation: None,
                }]),
            }),
            placement: None,
            routing: None,
            violations: Vec::new(),
            routing_constraints: None,
        }
    }

    #[test]
    fn test_valid_graph_passes() {
        let graph = valid_graph();
        assert!(graph.validate().is_ok());
    }

    #[test]
    fn test_unknown_component_in_net() {
        let mut graph = valid_graph();
        graph.nets.push(Net {
            name: "SIG".into(),
            pins: vec!["U1.OUT".into(), "MISSING.IN".into()],
            port: None,
            class: None,
        });

        let errors = graph.validate().unwrap_err();
        assert!(errors.iter().any(|e| {
            e.kind == ValidationErrorKind::UnknownRefInNet && e.message.contains("MISSING")
        }));
    }

    #[test]
    fn test_duplicate_ref() {
        let mut graph = valid_graph();
        graph.components.push(make_component("U1")); // duplicate

        let errors = graph.validate().unwrap_err();
        assert!(errors
            .iter()
            .any(|e| { e.kind == ValidationErrorKind::DuplicateRef && e.message.contains("U1") }));
    }

    #[test]
    fn test_invalid_board_dimensions() {
        let mut graph = valid_graph();
        graph.board.width = 0.0;
        graph.board.height = -5.0;

        let errors = graph.validate().unwrap_err();
        let dim_errors: Vec<_> = errors
            .iter()
            .filter(|e| e.kind == ValidationErrorKind::InvalidBoardDimensions)
            .collect();
        assert_eq!(dim_errors.len(), 2);
    }

    #[test]
    fn test_unknown_ref_in_edge_constraint() {
        let mut graph = valid_graph();
        if let Some(ref mut constraints) = graph.constraints {
            constraints.edge = Some(vec![EdgeConstraint {
                ref_: "GHOST".into(),
                side: "top".into(),
                align: None,
                label: None,
                pcb_edge_offset: None,
                rotation: None,
            }]);
        }

        let errors = graph.validate().unwrap_err();
        assert!(errors.iter().any(|e| {
            e.kind == ValidationErrorKind::UnknownRefInConstraint && e.message.contains("GHOST")
        }));
    }

    #[test]
    fn test_unknown_ref_in_near_constraint() {
        let mut graph = valid_graph();
        if let Some(ref mut constraints) = graph.constraints {
            constraints.near = Some(vec![NearConstraint {
                ref_: "C1".into(),
                target: "PHANTOM".into(),
                max_distance: Some(5.0),
            }]);
        }

        let errors = graph.validate().unwrap_err();
        assert!(errors.iter().any(|e| {
            e.kind == ValidationErrorKind::UnknownRefInConstraint && e.message.contains("PHANTOM")
        }));
    }

    #[test]
    fn test_unknown_ref_in_group_constraint() {
        let mut graph = valid_graph();
        if let Some(ref mut constraints) = graph.constraints {
            constraints.group = Some(vec![GroupConstraint {
                name: "bad_group".into(),
                refs: vec!["C1".into(), "NOPE".into()],
                zone: None,
                stack: None,
                spacing: None,
            }]);
        }

        let errors = graph.validate().unwrap_err();
        assert!(errors.iter().any(|e| {
            e.kind == ValidationErrorKind::UnknownRefInConstraint && e.message.contains("NOPE")
        }));
    }

    #[test]
    fn test_unknown_ref_in_fixed_constraint() {
        let mut graph = valid_graph();
        if let Some(ref mut constraints) = graph.constraints {
            constraints.fixed = Some(vec![FixedConstraint {
                ref_: "NOPE".into(),
                x: 10.0,
                y: 20.0,
                rotation: None,
            }]);
        }

        let errors = graph.validate().unwrap_err();
        assert!(errors.iter().any(|e| {
            e.kind == ValidationErrorKind::UnknownRefInConstraint && e.message.contains("NOPE")
        }));
    }

    #[test]
    fn test_no_constraints_still_validates() {
        let graph = DesignGraph {
            board: minimal_board(),
            components: vec![make_component("U1")],
            nets: vec![Net {
                name: "VCC".into(),
                pins: vec!["U1.VIN".into()],
                port: None,
                class: None,
            }],
            constraints: None,
            placement: None,
            routing: None,
            violations: Vec::new(),
            routing_constraints: None,
        };
        assert!(graph.validate().is_ok());
    }

    #[test]
    fn test_subcircuit_prefixed_pin_refs() {
        let graph = DesignGraph {
            board: minimal_board(),
            components: vec![Component {
                ref_: "psu.U1".into(),
                value: "LDO".into(),
                footprint: "SOT-223".into(),
                mpn: None,
                model: None,
                subcircuit: Some("psu".into()),
                pins: IndexMap::new(),
                swappable_pad_groups: Vec::new(),
            }],
            nets: vec![Net {
                name: "VCC".into(),
                pins: vec!["psu.U1.VIN".into()],
                port: None,
                class: None,
            }],
            constraints: None,
            placement: None,
            routing: None,
            violations: Vec::new(),
            routing_constraints: None,
        };
        assert!(graph.validate().is_ok());
    }
}

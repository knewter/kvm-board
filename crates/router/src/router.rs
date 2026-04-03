use std::collections::HashMap;

use designgraph::DesignGraph;

use crate::astar::astar;
use crate::geometry::Point;
use crate::heatmap::Heatmap;
use crate::obstacles::extract_obstacles;
use crate::visibility::{build_visibility_graph, PinLocation};

/// Configuration for the sequential router.
#[derive(Debug, Clone)]
pub struct RoutingConfig {
    /// Clearance around obstacles in mm.
    pub clearance: f64,
    /// Trace width in mm.
    pub trace_width: f64,
    /// Additional cost for using a via (not currently used in 2D routing).
    pub via_cost: f64,
    /// Maximum negotiation iterations.
    pub max_iterations: usize,
    /// Exponent for congestion cost scaling: cost = base * congestion^exponent.
    pub congestion_exponent: f64,
}

impl Default for RoutingConfig {
    fn default() -> Self {
        RoutingConfig {
            clearance: 0.3,
            trace_width: 0.25,
            via_cost: 5.0,
            max_iterations: 5,
            congestion_exponent: 2.0,
        }
    }
}

/// A single routed trace.
#[derive(Debug, Clone)]
pub struct RouteResult {
    /// Net name.
    pub net_name: String,
    /// Ordered points along the trace (mm).
    pub points: Vec<(f64, f64)>,
    /// Layer name.
    pub layer: String,
    /// Trace width in mm.
    pub width: f64,
}

/// Overall routing result.
#[derive(Debug, Clone)]
pub struct RoutingResult {
    /// Successfully routed traces.
    pub routes: Vec<RouteResult>,
    /// Net names that failed to route.
    pub failed: Vec<String>,
    /// Number of negotiation iterations completed.
    pub iterations: usize,
}

/// Parse a pin reference string to extract the component ref.
///
/// Pin refs from the TOML parser are formatted as "alias.COMP.pinN".
/// The component ref is everything before the last dot.
///
/// Examples:
///   "pwr.U1.pin2" -> component_ref="pwr.U1", pin="pin2"
///   "R1.1" -> component_ref="R1", pin="1"
fn parse_pin_ref(pin_ref: &str) -> Option<(&str, &str)> {
    let last_dot = pin_ref.rfind('.')?;
    if last_dot == 0 || last_dot == pin_ref.len() - 1 {
        return None;
    }
    Some((&pin_ref[..last_dot], &pin_ref[last_dot + 1..]))
}

/// Collect pin positions for each net from the design graph.
///
/// For each net, parses pin refs to find component refs, looks up the
/// component's placement position, and returns (net_name, pin_positions).
fn collect_net_pins(design: &DesignGraph) -> Vec<(String, Vec<Point>)> {
    let placement = match &design.placement {
        Some(p) => p,
        None => return Vec::new(),
    };

    let mut result = Vec::new();

    for net in &design.nets {
        let mut pins = Vec::new();

        for pin_ref in &net.pins {
            if let Some((comp_ref, _pin_name)) = parse_pin_ref(pin_ref) {
                if let Some(pos) = placement.positions.get(comp_ref) {
                    // Use the component center as the pin position
                    // (a more sophisticated version would offset by pin position within the footprint)
                    let point = Point::new(pos.x, pos.y);
                    // Avoid duplicate positions for the same component
                    if !pins.iter().any(|p: &Point| p.distance_to(&point) < 0.01) {
                        pins.push(point);
                    }
                }
            }
        }

        if pins.len() >= 2 {
            result.push((net.name.clone(), pins));
        }
    }

    result
}

/// Normalize an edge key for congestion lookups.
fn edge_key(a: usize, b: usize) -> (usize, usize) {
    if a <= b { (a, b) } else { (b, a) }
}

/// Route all nets in a design using visibility-graph A* with negotiation-based
/// congestion feedback.
///
/// Algorithm:
/// 1. Extract obstacles from the design
/// 2. Collect pin positions for each net
/// 3. For each negotiation iteration:
///    a. Build visibility graph with all pins + obstacle corners
///    b. Route each net sequentially using A*
///    c. Compute congestion heatmap from routed traces
///    d. Increase costs on congested edges
///    e. Track best result (fewest failed nets)
/// 4. Return best result
pub fn route_design(design: &DesignGraph, config: &RoutingConfig) -> RoutingResult {
    let (obstacles, bounds) = extract_obstacles(design);
    let net_pins = collect_net_pins(design);

    if net_pins.is_empty() {
        return RoutingResult {
            routes: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
        };
    }

    let mut best_result: Option<RoutingResult> = None;
    let mut congestion_costs: HashMap<(usize, usize), f64> = HashMap::new();

    for iteration in 0..config.max_iterations {
        let mut all_pins = Vec::new();
        // Map from (net_index, pin_within_net) to global node index
        let mut net_pin_indices: Vec<Vec<usize>> = Vec::new();

        // Collect all pins across all nets as visibility graph nodes
        for (net_name, pins) in &net_pins {
            let mut indices = Vec::new();
            for (pi, point) in pins.iter().enumerate() {
                let idx = all_pins.len();
                all_pins.push(PinLocation {
                    point: *point,
                    label: format!("pin:{}.{}", net_name, pi),
                });
                indices.push(idx);
            }
            net_pin_indices.push(indices);
        }

        // Build visibility graph
        let graph = build_visibility_graph(&all_pins, &obstacles, &bounds, config.clearance);

        let mut routes = Vec::new();
        let mut failed = Vec::new();

        // Route each net
        for (ni, (net_name, _pins)) in net_pins.iter().enumerate() {
            let pin_indices = &net_pin_indices[ni];
            if pin_indices.len() < 2 {
                continue;
            }

            // For multi-pin nets, route as a chain (pin0->pin1, pin1->pin2, etc.)
            let mut net_routed = true;
            let mut net_points: Vec<(f64, f64)> = Vec::new();

            for pair in pin_indices.windows(2) {
                let start = pair[0];
                let goal = pair[1];

                match astar(&graph, start, goal, &congestion_costs) {
                    Some((path, _cost)) => {
                        let segment_points: Vec<(f64, f64)> = path
                            .iter()
                            .map(|&idx| {
                                let p = &graph.nodes[idx];
                                (p.x, p.y)
                            })
                            .collect();

                        if net_points.is_empty() {
                            net_points.extend_from_slice(&segment_points);
                        } else {
                            // Skip the first point of subsequent segments (it's the same as
                            // the last point of the previous segment)
                            net_points.extend_from_slice(&segment_points[1..]);
                        }
                    }
                    None => {
                        net_routed = false;
                        break;
                    }
                }
            }

            if net_routed && net_points.len() >= 2 {
                routes.push(RouteResult {
                    net_name: net_name.clone(),
                    points: net_points,
                    layer: "F.Cu".to_string(),
                    width: config.trace_width,
                });
            } else {
                failed.push(net_name.clone());
            }
        }

        let current_result = RoutingResult {
            routes,
            failed,
            iterations: iteration + 1,
        };

        // Track best result (fewest failures)
        let is_best = match &best_result {
            None => true,
            Some(prev) => current_result.failed.len() < prev.failed.len(),
        };
        if is_best {
            best_result = Some(current_result.clone());
        }

        // If all nets routed, we're done
        if current_result.failed.is_empty() && iteration > 0 {
            break;
        }

        // Build congestion heatmap from current routes
        let mut heatmap = Heatmap::new(bounds.width, bounds.height, 1.0);
        for route in &current_result.routes {
            heatmap.add_trace(&route.points, 1.0);
        }

        // Update congestion costs for the next iteration
        congestion_costs.clear();
        for &(a, b, _dist) in &graph.edges {
            let pa = &graph.nodes[a];
            let pb = &graph.nodes[b];
            let congestion = heatmap.cost_along(pa.x, pa.y, pb.x, pb.y);
            if congestion > 0.0 {
                let penalty = congestion.powf(config.congestion_exponent);
                congestion_costs.insert(edge_key(a, b), penalty);
            }
        }
    }

    best_result.unwrap_or(RoutingResult {
        routes: Vec::new(),
        failed: net_pins.iter().map(|(name, _)| name.clone()).collect(),
        iterations: config.max_iterations,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use designgraph::model::*;
    use designgraph::model::placement::{Placement, Position};
    use indexmap::IndexMap;
    use std::collections::HashMap as StdHashMap;

    #[test]
    fn parse_pin_ref_subcircuit() {
        let (comp, pin) = parse_pin_ref("pwr.U1.pin2").unwrap();
        assert_eq!(comp, "pwr.U1");
        assert_eq!(pin, "pin2");
    }

    #[test]
    fn parse_pin_ref_simple() {
        let (comp, pin) = parse_pin_ref("R1.1").unwrap();
        assert_eq!(comp, "R1");
        assert_eq!(pin, "1");
    }

    #[test]
    fn route_simple_two_component_net() {
        let mut positions = StdHashMap::new();
        positions.insert("R1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("R2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });

        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "net1".to_string());
        r1_pins.insert("2".to_string(), "GND".to_string());

        let mut r2_pins = IndexMap::new();
        r2_pins.insert("1".to_string(), "net1".to_string());
        r2_pins.insert("2".to_string(), "GND".to_string());

        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 4,
                stackup: None,
            },
            components: vec![
                Component {
                    ref_: "R1".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: r1_pins,
                },
                Component {
                    ref_: "R2".to_string(),
                    value: "10k".to_string(),
                    footprint: "Resistor_SMD:R_0402".to_string(),
                    mpn: None,
                    subcircuit: None,
                    pins: r2_pins,
                },
            ],
            nets: vec![
                Net {
                    name: "net1".to_string(),
                    pins: vec!["R1.1".to_string(), "R2.1".to_string()],
                    port: None,
                    class: None,
                },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None,
            violations: vec![],
        };

        let config = RoutingConfig::default();
        let result = route_design(&design, &config);

        assert_eq!(result.failed.len(), 0, "expected 0 failed nets, got {:?}", result.failed);
        assert_eq!(result.routes.len(), 1);
        assert_eq!(result.routes[0].net_name, "net1");
        assert!(result.routes[0].points.len() >= 2);

        // Verify start and end points are near the component positions
        let start = result.routes[0].points.first().unwrap();
        let end = result.routes[0].points.last().unwrap();
        let d_start = ((start.0 - 10.0).powi(2) + (start.1 - 40.0).powi(2)).sqrt();
        let d_end = ((end.0 - 90.0).powi(2) + (end.1 - 40.0).powi(2)).sqrt();
        assert!(d_start < 1.0, "start should be near R1, distance={d_start}");
        assert!(d_end < 1.0, "end should be near R2, distance={d_end}");
    }

    #[test]
    fn route_no_placement_returns_empty() {
        let design = DesignGraph {
            board: Board {
                name: "test".to_string(),
                description: None,
                revision: None,
                width: 100.0,
                height: 80.0,
                layers: 2,
                stackup: None,
            },
            components: vec![],
            nets: vec![],
            constraints: None,
            placement: None,
            routing: None,
            violations: vec![],
        };

        let result = route_design(&design, &RoutingConfig::default());
        assert!(result.routes.is_empty());
        assert!(result.failed.is_empty());
    }
}

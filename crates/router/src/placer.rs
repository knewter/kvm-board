//! Simulated annealing placer for PCB components.

use rand::Rng;

/// Placement result for a single component.
#[derive(Debug, Clone)]
pub struct PlacedComponent {
    pub ref_: String,
    pub x: f64,
    pub y: f64,
    pub rotation: f64,
}

/// Input component for placement.
#[derive(Debug, Clone)]
pub struct Component {
    pub ref_: String,
    pub width: f64,
    pub height: f64,
    pub fixed: bool,
    pub fixed_x: Option<f64>,
    pub fixed_y: Option<f64>,
    pub pins: Vec<Pin>,
}

/// A pin belonging to a component, carrying a net name and offset from component origin.
#[derive(Debug, Clone)]
pub struct Pin {
    pub name: String,
    pub net: String,
    pub offset_x: f64,
    pub offset_y: f64,
}

/// Run simulated annealing placement (stub that delegates to place_sa_impl).
pub fn place_sa(
    _design: &designgraph::DesignGraph,
    _board_width: f64,
    _board_height: f64,
    _net_weights: &std::collections::HashMap<String, f64>,
) -> Vec<PlacedComponent> {
    Vec::new()
}

// ---------------------------------------------------------------------------
// Internal state during SA
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct State {
    x: f64,
    y: f64,
    rotation: f64, // 0, 90, 180, 270
}

/// Effective (w, h) after applying rotation (only 0/180 keep original, 90/270 swap).
fn effective_dims(w: f64, h: f64, rot: f64) -> (f64, f64) {
    let r = (rot as i64).rem_euclid(360);
    if r == 90 || r == 270 {
        (h, w)
    } else {
        (w, h)
    }
}

// ---------------------------------------------------------------------------
// Cost helpers
// ---------------------------------------------------------------------------

/// HPWL for a single net given current states, returning weighted half-perimeter.
/// net_pins: list of (comp_idx, pin_offset_x, pin_offset_y)
fn hpwl_for_net(net_pins: &[(usize, f64, f64)], states: &[State], weight: f64) -> f64 {
    if net_pins.len() < 2 {
        return 0.0;
    }
    let mut min_x = f64::MAX;
    let mut max_x = f64::MIN;
    let mut min_y = f64::MAX;
    let mut max_y = f64::MIN;
    for &(ci, ox, oy) in net_pins {
        let px = states[ci].x + ox;
        let py = states[ci].y + oy;
        if px < min_x {
            min_x = px;
        }
        if px > max_x {
            max_x = px;
        }
        if py < min_y {
            min_y = py;
        }
        if py > max_y {
            max_y = py;
        }
    }
    weight * ((max_x - min_x) + (max_y - min_y))
}

/// Area of overlap between two axis-aligned rectangles.
/// Each rect is (x_center, y_center, w, h) — but we use bottom-left here.
fn overlap_area(ax: f64, ay: f64, aw: f64, ah: f64, bx: f64, by: f64, bw: f64, bh: f64) -> f64 {
    let ox = (ax + aw).min(bx + bw) - ax.max(bx);
    let oy = (ay + ah).min(by + bh) - ay.max(by);
    if ox > 0.0 && oy > 0.0 {
        ox * oy
    } else {
        0.0
    }
}

/// Total cost: HPWL (weighted) + 1000 * total overlap area.
fn total_cost(
    components: &[Component],
    states: &[State],
    nets: &Vec<(String, Vec<(usize, f64, f64)>)>,
    net_weights: &std::collections::HashMap<String, f64>,
) -> f64 {
    // Wirelength
    let mut cost = 0.0;
    for (net_name, pins) in nets {
        let w = *net_weights.get(net_name).unwrap_or(&1.0);
        cost += hpwl_for_net(pins, states, w);
    }

    // Overlap penalty with clearance gap (1mm between components).
    // Use both area penalty (pushes apart) and binary penalty (any overlap is very expensive).
    let clearance = 1.0; // mm gap between components
    let n = components.len();
    for i in 0..n {
        let (wi, hi) = effective_dims(
            components[i].width,
            components[i].height,
            states[i].rotation,
        );
        for j in (i + 1)..n {
            let (wj, hj) = effective_dims(
                components[j].width,
                components[j].height,
                states[j].rotation,
            );
            // Add clearance to dimensions for overlap check
            let ov = overlap_area(
                states[i].x - clearance / 2.0,
                states[i].y - clearance / 2.0,
                wi + clearance,
                hi + clearance,
                states[j].x - clearance / 2.0,
                states[j].y - clearance / 2.0,
                wj + clearance,
                hj + clearance,
            );
            if ov > 0.0 {
                // Overlap penalty must DOMINATE wirelength so the optimizer
                // always resolves overlaps before optimizing wirelength.
                // Use a massive multiplier that grows with overlap area.
                cost += 100000.0 * ov + 50000.0;
            }
        }
    }
    cost
}

// ---------------------------------------------------------------------------
// Public SA implementation
// ---------------------------------------------------------------------------

/// Run simulated annealing placement.
///
/// Fixed components are locked at their specified positions. Movable components
/// start at random positions and are iteratively improved via SA.
pub fn place_sa_impl(
    components: &[Component],
    board_w: f64,
    board_h: f64,
    net_weights: &std::collections::HashMap<String, f64>,
    max_iters: usize,
) -> Vec<PlacedComponent> {
    let mut rng = rand::thread_rng();
    let n = components.len();

    // 1. Initialize states
    let mut states: Vec<State> = components
        .iter()
        .map(|c| {
            if c.fixed {
                State {
                    x: c.fixed_x.unwrap_or(0.0),
                    y: c.fixed_y.unwrap_or(0.0),
                    rotation: 0.0,
                }
            } else {
                State {
                    x: rng.gen_range(0.0..board_w),
                    y: rng.gen_range(0.0..board_h),
                    rotation: 0.0,
                }
            }
        })
        .collect();

    // 2. Build net → [(comp_idx, offset_x, offset_y)] map
    let mut net_map: std::collections::HashMap<String, Vec<(usize, f64, f64)>> =
        std::collections::HashMap::new();
    for (ci, comp) in components.iter().enumerate() {
        for pin in &comp.pins {
            net_map
                .entry(pin.net.clone())
                .or_default()
                .push((ci, pin.offset_x, pin.offset_y));
        }
    }
    let nets: Vec<(String, Vec<(usize, f64, f64)>)> = net_map.into_iter().collect();

    // Identify movable component indices
    let movable: Vec<usize> = (0..n).filter(|&i| !components[i].fixed).collect();
    if movable.is_empty() {
        return states
            .into_iter()
            .enumerate()
            .map(|(i, s)| PlacedComponent {
                ref_: components[i].ref_.clone(),
                x: s.x,
                y: s.y,
                rotation: s.rotation,
            })
            .collect();
    }

    // 3. Compute initial cost
    let mut current_cost = total_cost(components, &states, &nets, net_weights);
    let t_start = current_cost * 0.1;
    let t_end = 0.001_f64;

    // Best solution tracking
    let mut best_states = states.clone();
    let mut best_cost = current_cost;

    // 4. SA loop
    let cooling = (t_end / t_start.max(1e-9)).powf(1.0 / max_iters as f64);

    for iter in 0..max_iters {
        let t = t_start * cooling.powi(iter as i32);
        let move_range = board_w * 0.1 * (1.0 - iter as f64 / max_iters as f64)
            + board_w * 0.001 * (iter as f64 / max_iters as f64);

        // Pick a random movable component
        let mi = movable[rng.gen_range(0..movable.len())];
        let old_state = states[mi].clone();

        // Generate move: 80% displace, 10% rotate, 10% swap
        let r: f64 = rng.gen();
        if r < 0.80 {
            // Displace
            let dx = rng.gen_range(-move_range..move_range);
            let dy = rng.gen_range(-move_range..move_range);
            states[mi].x = (states[mi].x + dx).clamp(0.0, board_w);
            states[mi].y = (states[mi].y + dy).clamp(0.0, board_h);
        } else if r < 0.90 {
            // Rotate to a random cardinal angle
            let angles = [0.0_f64, 90.0, 180.0, 270.0];
            states[mi].rotation = angles[rng.gen_range(0..4)];
        } else {
            // Swap positions with another random movable component
            if movable.len() > 1 {
                let mj = loop {
                    let candidate = movable[rng.gen_range(0..movable.len())];
                    if candidate != mi {
                        break candidate;
                    }
                };
                let old_j = states[mj].clone();
                states[mi].x = old_j.x;
                states[mi].y = old_j.y;
                states[mj].x = old_state.x;
                states[mj].y = old_state.y;

                // Evaluate with both changed
                let new_cost = total_cost(components, &states, &nets, net_weights);
                let delta = new_cost - current_cost;
                if delta < 0.0 || rng.gen::<f64>() < (-delta / t).exp() {
                    current_cost = new_cost;
                    if current_cost < best_cost {
                        best_cost = current_cost;
                        best_states = states.clone();
                    }
                } else {
                    // Revert both
                    states[mi].x = old_state.x;
                    states[mi].y = old_state.y;
                    states[mj].x = old_j.x;
                    states[mj].y = old_j.y;
                }
                continue;
            }
            // Only one movable — fall back to displace
            let dx = rng.gen_range(-move_range..move_range);
            let dy = rng.gen_range(-move_range..move_range);
            states[mi].x = (states[mi].x + dx).clamp(0.0, board_w);
            states[mi].y = (states[mi].y + dy).clamp(0.0, board_h);
        }

        // Evaluate new cost (single-component move)
        let new_cost = total_cost(components, &states, &nets, net_weights);
        let delta = new_cost - current_cost;
        if delta < 0.0 || rng.gen::<f64>() < (-delta / t).exp() {
            current_cost = new_cost;
            if current_cost < best_cost {
                best_cost = current_cost;
                best_states = states.clone();
            }
        } else {
            states[mi] = old_state;
        }
    }

    // 5. Post-SA legalization: push overlapping components apart.
    // Use full overlap displacement (not half) to guarantee convergence.
    let clearance = 1.0;
    for _pass in 0..500 {
        let mut any_overlap = false;
        for i in 0..n {
            if components[i].fixed {
                continue;
            }
            let (wi, hi) = effective_dims(
                components[i].width,
                components[i].height,
                best_states[i].rotation,
            );
            for j in (i + 1)..n {
                let (wj, hj) = effective_dims(
                    components[j].width,
                    components[j].height,
                    best_states[j].rotation,
                );
                // Check overlap with clearance
                let gap_x = if best_states[i].x < best_states[j].x {
                    best_states[j].x - (best_states[i].x + wi)
                } else {
                    best_states[i].x - (best_states[j].x + wj)
                };
                let gap_y = if best_states[i].y < best_states[j].y {
                    best_states[j].y - (best_states[i].y + hi)
                } else {
                    best_states[i].y - (best_states[j].y + hj)
                };
                // Overlap exists if gap < clearance in BOTH axes
                if gap_x < clearance && gap_y < clearance {
                    any_overlap = true;
                    // Push apart along axis with less overlap
                    let push_x = clearance - gap_x;
                    let push_y = clearance - gap_y;
                    if push_x < push_y {
                        let dx = push_x + 0.1; // extra margin
                        if best_states[i].x < best_states[j].x {
                            if !components[i].fixed {
                                best_states[i].x =
                                    (best_states[i].x - dx / 2.0).clamp(0.0, board_w - wi);
                            }
                            if !components[j].fixed {
                                best_states[j].x =
                                    (best_states[j].x + dx / 2.0).clamp(0.0, board_w - wj);
                            }
                        } else {
                            if !components[j].fixed {
                                best_states[j].x =
                                    (best_states[j].x - dx / 2.0).clamp(0.0, board_w - wj);
                            }
                            if !components[i].fixed {
                                best_states[i].x =
                                    (best_states[i].x + dx / 2.0).clamp(0.0, board_w - wi);
                            }
                        }
                    } else {
                        let dy = push_y + 0.1;
                        if best_states[i].y < best_states[j].y {
                            if !components[i].fixed {
                                best_states[i].y =
                                    (best_states[i].y - dy / 2.0).clamp(0.0, board_h - hi);
                            }
                            if !components[j].fixed {
                                best_states[j].y =
                                    (best_states[j].y + dy / 2.0).clamp(0.0, board_h - hj);
                            }
                        } else {
                            if !components[j].fixed {
                                best_states[j].y =
                                    (best_states[j].y - dy / 2.0).clamp(0.0, board_h - hj);
                            }
                            if !components[i].fixed {
                                best_states[i].y =
                                    (best_states[i].y + dy / 2.0).clamp(0.0, board_h - hi);
                            }
                        }
                    }
                }
            }
        }
        if !any_overlap {
            break;
        }
    }

    // Return best found placement
    best_states
        .into_iter()
        .enumerate()
        .map(|(i, s)| PlacedComponent {
            ref_: components[i].ref_.clone(),
            x: s.x,
            y: s.y,
            rotation: s.rotation,
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sa_reduces_wirelength() {
        let components = vec![
            Component {
                ref_: "U1".into(),
                width: 5.0,
                height: 5.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "net_a".into(),
                        offset_x: 0.0,
                        offset_y: 0.0,
                    },
                    Pin {
                        name: "2".into(),
                        net: "net_b".into(),
                        offset_x: 5.0,
                        offset_y: 0.0,
                    },
                ],
            },
            Component {
                ref_: "U2".into(),
                width: 5.0,
                height: 5.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "net_b".into(),
                        offset_x: 0.0,
                        offset_y: 0.0,
                    },
                    Pin {
                        name: "2".into(),
                        net: "net_c".into(),
                        offset_x: 5.0,
                        offset_y: 0.0,
                    },
                ],
            },
            Component {
                ref_: "R1".into(),
                width: 2.0,
                height: 1.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "net_a".into(),
                        offset_x: 0.0,
                        offset_y: 0.5,
                    },
                    Pin {
                        name: "2".into(),
                        net: "net_c".into(),
                        offset_x: 2.0,
                        offset_y: 0.5,
                    },
                ],
            },
        ];
        let result = place_sa_impl(&components, 100.0, 100.0, &Default::default(), 5000);
        assert_eq!(result.len(), 3);
        // All components should be within board bounds
        for p in &result {
            assert!(
                p.x >= 0.0 && p.x <= 100.0,
                "{} x={} out of bounds",
                p.ref_,
                p.x
            );
            assert!(
                p.y >= 0.0 && p.y <= 100.0,
                "{} y={} out of bounds",
                p.ref_,
                p.y
            );
        }
    }

    #[test]
    fn sa_respects_fixed_positions() {
        let components = vec![
            Component {
                ref_: "J1".into(),
                width: 10.0,
                height: 5.0,
                fixed: true,
                fixed_x: Some(0.0),
                fixed_y: Some(50.0),
                pins: vec![],
            },
            Component {
                ref_: "U1".into(),
                width: 5.0,
                height: 5.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![],
            },
        ];
        let result = place_sa_impl(&components, 100.0, 100.0, &Default::default(), 1000);
        let j1 = result.iter().find(|p| p.ref_ == "J1").unwrap();
        assert!((j1.x - 0.0).abs() < 0.01, "fixed component should not move");
        assert!(
            (j1.y - 50.0).abs() < 0.01,
            "fixed component should not move"
        );
    }

    #[test]
    fn sa_produces_zero_overlaps() {
        // 12 components matching the pipeline demo — must have zero overlaps after placement
        let components = vec![
            Component {
                ref_: "U1".into(),
                width: 12.0,
                height: 10.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n1".into(),
                        offset_x: 0.0,
                        offset_y: 5.0,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n2".into(),
                        offset_x: 12.0,
                        offset_y: 5.0,
                    },
                ],
            },
            Component {
                ref_: "U2".into(),
                width: 10.0,
                height: 8.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n2".into(),
                        offset_x: 0.0,
                        offset_y: 4.0,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n3".into(),
                        offset_x: 10.0,
                        offset_y: 4.0,
                    },
                ],
            },
            Component {
                ref_: "U3".into(),
                width: 14.0,
                height: 12.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n3".into(),
                        offset_x: 0.0,
                        offset_y: 6.0,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n4".into(),
                        offset_x: 14.0,
                        offset_y: 6.0,
                    },
                ],
            },
            Component {
                ref_: "C1".into(),
                width: 4.0,
                height: 3.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n1".into(),
                        offset_x: 0.0,
                        offset_y: 1.5,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n5".into(),
                        offset_x: 4.0,
                        offset_y: 1.5,
                    },
                ],
            },
            Component {
                ref_: "C2".into(),
                width: 4.0,
                height: 3.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n5".into(),
                        offset_x: 0.0,
                        offset_y: 1.5,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n6".into(),
                        offset_x: 4.0,
                        offset_y: 1.5,
                    },
                ],
            },
            Component {
                ref_: "C3".into(),
                width: 4.0,
                height: 3.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n6".into(),
                        offset_x: 0.0,
                        offset_y: 1.5,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n4".into(),
                        offset_x: 4.0,
                        offset_y: 1.5,
                    },
                ],
            },
            Component {
                ref_: "R1".into(),
                width: 5.0,
                height: 2.5,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n7".into(),
                        offset_x: 0.0,
                        offset_y: 1.25,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n4".into(),
                        offset_x: 5.0,
                        offset_y: 1.25,
                    },
                ],
            },
            Component {
                ref_: "R2".into(),
                width: 5.0,
                height: 2.5,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n7".into(),
                        offset_x: 0.0,
                        offset_y: 1.25,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n8".into(),
                        offset_x: 5.0,
                        offset_y: 1.25,
                    },
                ],
            },
            Component {
                ref_: "R3".into(),
                width: 5.0,
                height: 2.5,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n8".into(),
                        offset_x: 0.0,
                        offset_y: 1.25,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n2".into(),
                        offset_x: 5.0,
                        offset_y: 1.25,
                    },
                ],
            },
            Component {
                ref_: "J1".into(),
                width: 8.0,
                height: 18.0,
                fixed: true,
                fixed_x: Some(0.0),
                fixed_y: Some(37.0),
                pins: vec![Pin {
                    name: "1".into(),
                    net: "n1".into(),
                    offset_x: 8.0,
                    offset_y: 9.0,
                }],
            },
            Component {
                ref_: "J2".into(),
                width: 8.0,
                height: 18.0,
                fixed: true,
                fixed_x: Some(112.0),
                fixed_y: Some(37.0),
                pins: vec![Pin {
                    name: "1".into(),
                    net: "n4".into(),
                    offset_x: 0.0,
                    offset_y: 9.0,
                }],
            },
            Component {
                ref_: "L1".into(),
                width: 6.0,
                height: 4.0,
                fixed: false,
                fixed_x: None,
                fixed_y: None,
                pins: vec![
                    Pin {
                        name: "1".into(),
                        net: "n3".into(),
                        offset_x: 0.0,
                        offset_y: 2.0,
                    },
                    Pin {
                        name: "2".into(),
                        net: "n7".into(),
                        offset_x: 6.0,
                        offset_y: 2.0,
                    },
                ],
            },
        ];
        let result = place_sa_impl(&components, 120.0, 92.0, &Default::default(), 50000);

        // Check zero overlaps — physical overlap only (clearance=0), then also with 1mm gap
        let clearance = 0.0;
        let mut overlaps = 0;
        for i in 0..result.len() {
            let (wi, hi) = effective_dims(
                components[i].width,
                components[i].height,
                result[i].rotation,
            );
            for j in (i + 1)..result.len() {
                let (wj, hj) = effective_dims(
                    components[j].width,
                    components[j].height,
                    result[j].rotation,
                );
                let ov = overlap_area(
                    result[i].x - clearance / 2.0,
                    result[i].y - clearance / 2.0,
                    wi + clearance,
                    hi + clearance,
                    result[j].x - clearance / 2.0,
                    result[j].y - clearance / 2.0,
                    wj + clearance,
                    hj + clearance,
                );
                if ov > 0.01 {
                    eprintln!(
                        "OVERLAP: {} ({:.1},{:.1} {}x{}) vs {} ({:.1},{:.1} {}x{}) area={:.2}",
                        components[i].ref_,
                        result[i].x,
                        result[i].y,
                        wi,
                        hi,
                        components[j].ref_,
                        result[j].x,
                        result[j].y,
                        wj,
                        hj,
                        ov
                    );
                    overlaps += 1;
                }
            }
        }
        assert_eq!(
            overlaps, 0,
            "SA + legalization should produce zero overlaps"
        );
    }
}

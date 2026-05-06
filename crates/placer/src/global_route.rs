//! Minimal coarse-grid global router for routability-driven placement.
//!
//! Decomposes each net into 2-pin connections (consecutive-pin chain),
//! routes each as an L-bend (the lower-demand of two L orientations),
//! and accumulates per-cell demand into a 2D grid. The placer uses the
//! resulting demand grid as a routability proxy — components in
//! high-demand cells get inflated (or pushed) so the corridor opens up.
//!
//! Compared to RUDY (which spreads net demand uniformly across the
//! bounding box), L-shape routing concentrates demand on the actual
//! routing corridor, giving the placer a sharper signal for *which
//! cells* are over-utilised — not just which regions contain many net
//! bboxes.
//!
//! This is the OpenROAD / RePlAce architecture: cheap global routing
//! interleaved with analytical placement, then run a detailed router
//! once at the end.

use crate::types::{PlacerInput, PlacerOutput};

/// Global-router congestion grid in 1mm bins.
#[derive(Debug, Clone)]
pub struct CongestionGrid {
    pub bin_size: f64,
    pub bins_x: usize,
    pub bins_y: usize,
    /// Demand per cell — sum of L-path traversals weighted by per-net weight.
    pub demand: Vec<Vec<f64>>,
}

impl CongestionGrid {
    pub fn empty() -> Self {
        CongestionGrid {
            bin_size: 1.0,
            bins_x: 0,
            bins_y: 0,
            demand: vec![],
        }
    }

    /// Maximum cell demand over the whole grid.
    pub fn max_demand(&self) -> f64 {
        self.demand.iter().flatten().cloned().fold(0.0f64, f64::max)
    }

    /// Demand at a specific (mm, mm) point. Returns 0 outside the grid.
    pub fn demand_at(&self, x: f64, y: f64) -> f64 {
        let bx = (x / self.bin_size).floor();
        let by = (y / self.bin_size).floor();
        if bx < 0.0 || by < 0.0 {
            return 0.0;
        }
        let (bx, by) = (bx as usize, by as usize);
        self.demand
            .get(by)
            .and_then(|r| r.get(bx))
            .copied()
            .unwrap_or(0.0)
    }
}

/// Estimate per-cell routing demand by L-shape decomposition.
///
/// For each net, chain consecutive pins into 2-pin segments. For each
/// segment, generate two L-shape candidate paths (horizontal-first and
/// vertical-first), pick the one passing through fewer already-congested
/// cells, and increment demand on every cell the chosen path traverses.
///
/// Per-net weight comes from `input.net_weights` if present (defaults
/// to 1.0). This lets failed-routing feedback amplify specific nets.
pub fn compute_l_shape_congestion(output: &PlacerOutput, input: &PlacerInput) -> CongestionGrid {
    let bin_size = 1.0;
    let bins_x = (input.board_width / bin_size).ceil() as usize;
    let bins_y = (input.board_height / bin_size).ceil() as usize;
    if bins_x == 0 || bins_y == 0 {
        return CongestionGrid::empty();
    }
    let mut demand = vec![vec![0.0f64; bins_x]; bins_y];

    let weights = input.net_weights.as_ref();
    for (net_idx, net) in input.netlist.nets.iter().enumerate() {
        if net.pins.len() < 2 {
            continue;
        }
        let weight = weights.and_then(|w| w.get(net_idx)).copied().unwrap_or(1.0);

        // Compute pin world coordinates once via the shared helper that
        // applies rotation hints consistently across the placer
        // (HPWL gradient, RUDY, SA refine, and this global router).
        let pin_xy: Vec<(f64, f64)> = net
            .pins
            .iter()
            .map(|p| crate::types::pin_world(input, &output.positions, p))
            .collect();

        // Chain consecutive pins (a daisy-chain decomposition). Optimal
        // would be a rectilinear minimum spanning tree, but daisy-chain
        // is what our detailed router does — match its decomposition so
        // the demand estimate matches what'll actually be routed.
        for w in pin_xy.windows(2) {
            let (ax, ay) = w[0];
            let (bx, by) = w[1];
            add_l_path_demand(
                &mut demand,
                ax,
                ay,
                bx,
                by,
                weight,
                bin_size,
                bins_x,
                bins_y,
            );
        }
    }

    CongestionGrid {
        bin_size,
        bins_x,
        bins_y,
        demand,
    }
}

/// Add demand for an L-shape path from (ax, ay) to (bx, by). Picks the
/// less-congested of the two L orientations (horizontal-first vs
/// vertical-first) so demand naturally distributes across the board
/// rather than always preferring one direction.
fn add_l_path_demand(
    demand: &mut [Vec<f64>],
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    weight: f64,
    bin_size: f64,
    bins_x: usize,
    bins_y: usize,
) {
    let mut cells_a: Vec<(usize, usize)> = Vec::new();
    cells_on_segment(ax, ay, bx, ay, bin_size, bins_x, bins_y, &mut cells_a);
    cells_on_segment(bx, ay, bx, by, bin_size, bins_x, bins_y, &mut cells_a);

    let mut cells_b: Vec<(usize, usize)> = Vec::new();
    cells_on_segment(ax, ay, ax, by, bin_size, bins_x, bins_y, &mut cells_b);
    cells_on_segment(ax, by, bx, by, bin_size, bins_x, bins_y, &mut cells_b);

    let cost_a: f64 = cells_a.iter().map(|&(x, y)| demand[y][x]).sum();
    let cost_b: f64 = cells_b.iter().map(|&(x, y)| demand[y][x]).sum();

    let chosen = if cost_a <= cost_b { &cells_a } else { &cells_b };
    for &(x, y) in chosen {
        demand[y][x] += weight;
    }
}

/// Append (bin_x, bin_y) cell coordinates of every bin the segment
/// passes through. Axis-aligned segments only (one of dx, dy is 0).
fn cells_on_segment(
    ax: f64,
    ay: f64,
    bx: f64,
    by: f64,
    bin_size: f64,
    bins_x: usize,
    bins_y: usize,
    out: &mut Vec<(usize, usize)>,
) {
    let to_bin = |v: f64| {
        if v < 0.0 {
            0
        } else {
            (v / bin_size).floor() as usize
        }
    };
    if (ay - by).abs() < 1e-9 {
        let y = to_bin(ay).min(bins_y.saturating_sub(1));
        let (x0, x1) = if ax <= bx { (ax, bx) } else { (bx, ax) };
        let bx0 = to_bin(x0);
        let bx1 = to_bin(x1).min(bins_x.saturating_sub(1));
        for x in bx0..=bx1 {
            out.push((x, y));
        }
    } else if (ax - bx).abs() < 1e-9 {
        let x = to_bin(ax).min(bins_x.saturating_sub(1));
        let (y0, y1) = if ay <= by { (ay, by) } else { (by, ay) };
        let by0 = to_bin(y0);
        let by1 = to_bin(y1).min(bins_y.saturating_sub(1));
        for y in by0..=by1 {
            out.push((x, y));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{Component, NetPins, Netlist, PinInfo, RotationConstraint};

    fn make_input(comps: &[(f64, f64, f64, f64)], nets: &[Vec<usize>]) -> PlacerInput {
        let components: Vec<Component> = comps
            .iter()
            .enumerate()
            .map(|(i, &(_x, _y, w, h))| Component {
                ref_name: format!("C{i}"),
                width: w,
                height: h,
                fixed: false,
                rotation_constraint: RotationConstraint::default_orthogonal(),
            })
            .collect();
        let netlist = Netlist {
            nets: nets
                .iter()
                .enumerate()
                .map(|(i, idxs)| NetPins {
                    name: format!("N{i}"),
                    pins: idxs
                        .iter()
                        .map(|&ci| PinInfo {
                            comp_idx: ci,
                            offset_x: 0.0,
                            offset_y: 0.0,
                        })
                        .collect(),
                })
                .collect(),
        };
        PlacerInput {
            board_width: 50.0,
            board_height: 50.0,
            components,
            netlist,
            near_pairs: vec![],
            module_pairs: vec![],
            exclusion_zones: vec![],
            bga_indices: vec![],
            bga_radii: vec![],
            component_origin_offsets: vec![],
            initial_positions: None,
            position_anchors: vec![],
            net_weights: None,
            rotation_hints: std::collections::HashMap::new(),
            routing_failure_heatmap: None,
            default_rotation_constraint: RotationConstraint::default_orthogonal(),
        }
    }

    fn make_output(positions: &[(f64, f64)]) -> PlacerOutput {
        PlacerOutput {
            positions: positions.to_vec(),
            rotations: vec![0.0; positions.len()],
            diagnostics: crate::types::PlacerDiagnostics {
                iterations: 0,
                final_wl: 0.0,
                final_overflow: 0.0,
                final_loss: 0.0,
            },
        }
    }

    #[test]
    fn empty_input_returns_empty_grid() {
        let input = make_input(&[], &[]);
        let output = make_output(&[]);
        let grid = compute_l_shape_congestion(&output, &input);
        assert_eq!(grid.max_demand(), 0.0);
    }

    #[test]
    fn single_net_horizontal_l_path_loads_corridor() {
        let input = make_input(
            &[(5.0, 5.0, 1.0, 1.0), (15.0, 5.0, 1.0, 1.0)],
            &[vec![0, 1]],
        );
        let output = make_output(&[(5.0, 5.0), (15.0, 5.0)]);
        let grid = compute_l_shape_congestion(&output, &input);
        for x in 5..=15 {
            assert!(
                grid.demand[5][x] > 0.0,
                "expected demand at ({}, 5), got {}",
                x,
                grid.demand[5][x]
            );
        }
        assert_eq!(
            grid.demand[6][10], 0.0,
            "L-path should not load off-corridor cells"
        );
    }

    #[test]
    fn diagonal_2pin_picks_one_l_orientation() {
        let input = make_input(
            &[(5.0, 5.0, 1.0, 1.0), (15.0, 15.0, 1.0, 1.0)],
            &[vec![0, 1]],
        );
        let output = make_output(&[(5.0, 5.0), (15.0, 15.0)]);
        let grid = compute_l_shape_congestion(&output, &input);
        let h_first_load = grid.demand[5][10];
        let v_first_load = grid.demand[10][5];
        let h_corner = grid.demand[10][15];
        let v_corner = grid.demand[15][10];
        let chose_h = h_first_load > 0.0 && h_corner > 0.0;
        let chose_v = v_first_load > 0.0 && v_corner > 0.0;
        assert!(chose_h || chose_v);
        assert!(!(chose_h && chose_v));
    }

    #[test]
    fn second_l_path_picks_less_congested_orientation() {
        let input = make_input(
            &[
                (5.0, 5.0, 1.0, 1.0),
                (15.0, 5.0, 1.0, 1.0),
                (10.0, 3.0, 1.0, 1.0),
                (10.0, 15.0, 1.0, 1.0),
            ],
            &[vec![0, 1], vec![2, 3]],
        );
        let output = make_output(&[(5.0, 5.0), (15.0, 5.0), (10.0, 3.0), (10.0, 15.0)]);
        let grid = compute_l_shape_congestion(&output, &input);
        assert!(
            grid.demand[5][10] >= 2.0,
            "crossing cell should have demand from both nets"
        );
    }

    #[test]
    fn weighted_failed_net_concentrates_demand() {
        let mut input = make_input(
            &[
                (5.0, 5.0, 1.0, 1.0),
                (15.0, 5.0, 1.0, 1.0),
                (5.0, 5.0, 1.0, 1.0),
                (15.0, 5.0, 1.0, 1.0),
            ],
            &[vec![0, 1], vec![2, 3]],
        );
        input.net_weights = Some(vec![1.0, 5.0]);
        let output = make_output(&[(5.0, 5.0), (15.0, 5.0), (5.0, 5.0), (15.0, 5.0)]);
        let grid = compute_l_shape_congestion(&output, &input);
        assert!(
            (grid.demand[5][10] - 6.0).abs() < 1e-6,
            "got {}",
            grid.demand[5][10]
        );
    }

    #[test]
    fn demand_at_returns_correct_cell() {
        let input = make_input(
            &[(5.0, 5.0, 1.0, 1.0), (15.0, 5.0, 1.0, 1.0)],
            &[vec![0, 1]],
        );
        let output = make_output(&[(5.0, 5.0), (15.0, 5.0)]);
        let grid = compute_l_shape_congestion(&output, &input);
        assert!(grid.demand_at(10.5, 5.5) > 0.0);
        assert_eq!(grid.demand_at(-1.0, -1.0), 0.0);
        assert_eq!(grid.demand_at(1000.0, 1000.0), 0.0);
    }

    #[test]
    fn rotation_hint_rotates_pin_offsets_in_demand_grid() {
        // Two components at (5, 5) and (15, 15). Component 0 has a pin
        // at offset (+2, 0) (east). Without rotation, pin world is
        // (7, 5); the horizontal-first L-path loads (7..=15, 5) and
        // (15, 5..=15). With +90° rotation the pin offset rotates to
        // (0, +2) — pin world becomes (5, 7); the L-path now loads
        // (5..=15, 7) and (15, 7..=15).
        let mut input = make_input(
            &[(5.0, 5.0, 1.0, 1.0), (15.0, 15.0, 1.0, 1.0)],
            &[vec![0, 1]],
        );
        input.netlist.nets[0].pins[0].offset_x = 2.0;
        input.netlist.nets[0].pins[0].offset_y = 0.0;
        let output = make_output(&[(5.0, 5.0), (15.0, 15.0)]);

        // No rotation: demand on the y=5 row (eastward leg from x=7).
        let grid_no_rot = compute_l_shape_congestion(&output, &input);
        assert!(
            grid_no_rot.demand[5][10] > 0.0,
            "no-rot: expected demand at (10, 5) on y=5 leg, got {}",
            grid_no_rot.demand[5][10],
        );
        let no_rot_y5 = grid_no_rot.demand[5][10];
        let no_rot_y7 = grid_no_rot.demand[7][10];

        // +90° rotation: demand SHIFTS to y=7 row.
        input.rotation_hints.insert(0, 90.0);
        let grid_rot = compute_l_shape_congestion(&output, &input);
        assert!(
            grid_rot.demand[7][10] > 0.0,
            "rot: expected demand at (10, 7) after +90°, got {}",
            grid_rot.demand[7][10],
        );
        // The demand on the unrotated path should drop, demand on the
        // rotated path should rise.
        assert!(
            grid_rot.demand[7][10] > no_rot_y7,
            "rot: y=7 leg demand should INCREASE after rotation",
        );
        assert!(
            grid_rot.demand[5][10] < no_rot_y5,
            "rot: y=5 leg demand should DECREASE after rotation",
        );
    }
}

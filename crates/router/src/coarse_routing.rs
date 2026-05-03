//! Coarse routing pre-pass — runs a coarse grid search over the board to
//! produce branch guides for the per-net A*, plus the global-capacity
//! reservation system that scores branch difficulty and shares
//! constrained channels across nets.
//!
//! This module is the "pathfinder" half of the routing stack: it figures
//! out a coarse global plan before the per-net 3D router commits to
//! exact geometry. The per-net router consumes guides from
//! `cached_branch_guides` / `build_coarse_branch_guides` and respects
//! reservations from `build_global_guide_reservations`.

use crate::geometry::{Point, Stackup};
use crate::mst::rectilinear_mst_edges;
use crate::obstacles::LayeredObstacles;
use crate::router::{
    guided_dist_2d, is_power_net, EscapeOverride, Route3D, RoutingConfig, Segment3D,
};

#[derive(Debug, Clone)]
pub(crate) struct BranchGuide {
    pub(crate) waypoints: Vec<(f64, f64)>,
    pub(crate) score: f64,
    pub(crate) mode: &'static str,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub(crate) struct BranchGuideKey {
    pub(crate) src_x: i32,
    pub(crate) src_y: i32,
    pub(crate) src_layer: u8,
    pub(crate) tgt_x: i32,
    pub(crate) tgt_y: i32,
    pub(crate) tgt_layer: u8,
    pub(crate) src_locked: bool,
    pub(crate) tgt_locked: bool,
}

pub(crate) fn quantize_guide_coord_mm(value: f64) -> i32 {
    (value * 100.0).round() as i32
}

pub(crate) fn branch_guide_key(
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    src_locked: bool,
    tgt_locked: bool,
) -> BranchGuideKey {
    BranchGuideKey {
        src_x: quantize_guide_coord_mm(src_pad.0),
        src_y: quantize_guide_coord_mm(src_pad.1),
        src_layer: src_pad.2,
        tgt_x: quantize_guide_coord_mm(tgt_pad.0),
        tgt_y: quantize_guide_coord_mm(tgt_pad.1),
        tgt_layer: tgt_pad.2,
        src_locked,
        tgt_locked,
    }
}

pub(crate) fn default_route_layer(pad_layer: u8, stackup: &Stackup) -> u8 {
    if (pad_layer as usize) < stackup.num_layers {
        pad_layer
    } else {
        0
    }
}

pub(crate) fn branch_needs_guides(
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    _src_locked: bool,
    _tgt_locked: bool,
) -> bool {
    let dx = tgt_pad.0 - src_pad.0;
    let dy = tgt_pad.1 - src_pad.1;
    let endpoint_distance = (dx * dx + dy * dy).sqrt();
    let min_branch_mm = std::env::var("ROUTER_COARSE_GUIDE_MIN_MM")
        .ok()
        .and_then(|value| value.parse::<f64>().ok())
        .filter(|value| value.is_finite() && *value >= 0.0)
        .unwrap_or(12.0);
    endpoint_distance >= min_branch_mm
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct CoarseSegmentEval {
    pub(crate) score: f64,
    pub(crate) clear_layers: usize,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct CoarseGridBounds {
    pub(crate) x_min: f64,
    pub(crate) y_min: f64,
    pub(crate) bin_size: f64,
    pub(crate) bins_x: usize,
    pub(crate) bins_y: usize,
}

impl CoarseGridBounds {
    fn index(&self, x: i32, y: i32) -> usize {
        y as usize * self.bins_x + x as usize
    }

    fn coords(&self, idx: usize) -> (i32, i32) {
        ((idx % self.bins_x) as i32, (idx / self.bins_x) as i32)
    }

    fn cell_center(&self, x: i32, y: i32) -> (f64, f64) {
        (
            self.x_min + (x as f64 + 0.5) * self.bin_size,
            self.y_min + (y as f64 + 0.5) * self.bin_size,
        )
    }

    fn center_for_index(&self, idx: usize) -> (f64, f64) {
        let (x, y) = self.coords(idx);
        self.cell_center(x, y)
    }

    fn point_to_cell(&self, x: f64, y: f64) -> (i32, i32) {
        let max_x = self.bins_x.saturating_sub(1) as i32;
        let max_y = self.bins_y.saturating_sub(1) as i32;
        let cell_x = ((x - self.x_min) / self.bin_size).floor() as i32;
        let cell_y = ((y - self.y_min) / self.bin_size).floor() as i32;
        (cell_x.clamp(0, max_x), cell_y.clamp(0, max_y))
    }
}

#[derive(Clone, Copy, Eq, PartialEq)]
pub(crate) struct CoarseHeapEntry {
    pub(crate) f: u64,
    pub(crate) idx: usize,
}

impl Ord for CoarseHeapEntry {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.f.cmp(&other.f)
    }
}

impl PartialOrd for CoarseHeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
pub(crate) fn scale_coarse_cost(cost: f64) -> u64 {
    if !cost.is_finite() {
        return u64::MAX / 2;
    }
    (cost * 1000.0).round().min(u64::MAX as f64) as u64
}

pub(crate) fn coarse_grid_bounds(
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
) -> CoarseGridBounds {
    const COARSE_GUIDE_BIN_MM: f64 = 1.0;

    let dx = tgt_pad.0 - src_pad.0;
    let dy = tgt_pad.1 - src_pad.1;
    let endpoint_distance = (dx * dx + dy * dy).sqrt();
    let margin = (endpoint_distance * 0.35).clamp(6.0, 14.0);
    let x_min = src_pad.0.min(tgt_pad.0) - margin;
    let x_max = src_pad.0.max(tgt_pad.0) + margin;
    let y_min = src_pad.1.min(tgt_pad.1) - margin;
    let y_max = src_pad.1.max(tgt_pad.1) + margin;
    let bins_x = (((x_max - x_min) / COARSE_GUIDE_BIN_MM).ceil() as usize).max(3);
    let bins_y = (((y_max - y_min) / COARSE_GUIDE_BIN_MM).ceil() as usize).max(3);
    CoarseGridBounds {
        x_min,
        y_min,
        bin_size: COARSE_GUIDE_BIN_MM,
        bins_x,
        bins_y,
    }
}

pub(crate) fn point_clear_layer_count(
    net_name: &str,
    x: f64,
    y: f64,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
) -> usize {
    (0..stackup.num_layers as u8)
        .filter(|&layer| {
            !obstacles
                .iter_on_layer(layer)
                .any(|obs| obs.net != net_name && obs.contains(x, y))
        })
        .count()
}

pub(crate) fn cached_branch_guides(
    cache: &mut std::collections::HashMap<BranchGuideKey, Vec<BranchGuide>>,
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    src_locked: bool,
    tgt_locked: bool,
    guide_obstacles: &LayeredObstacles,
    stackup: &Stackup,
) -> Vec<BranchGuide> {
    if !branch_needs_guides(src_pad, tgt_pad, src_locked, tgt_locked) {
        return Vec::new();
    }
    let key = branch_guide_key(src_pad, tgt_pad, src_locked, tgt_locked);
    cache
        .entry(key)
        .or_insert_with(|| {
            build_coarse_branch_guides(
                net_name,
                src_pad,
                tgt_pad,
                guide_obstacles,
                stackup,
                None,
                0.0,
            )
        })
        .clone()
}

pub(crate) fn route_intent_strength() -> f64 {
    std::env::var("ROUTER_ROUTE_INTENT_STRENGTH")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.18)
}

pub(crate) fn route_intent_centerline_gap_mm() -> f64 {
    std::env::var("ROUTER_ROUTE_INTENT_CENTERLINE_GAP_MM")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.05)
}

pub(crate) fn route_intent_from_guide(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    guide: &BranchGuide,
    stackup: &Stackup,
    width: f64,
) -> Route3D {
    let mut points = Vec::with_capacity(guide.waypoints.len() + 2);
    points.push((src_pad.0, src_pad.1));
    points.extend(guide.waypoints.iter().copied());
    points.push((tgt_pad.0, tgt_pad.1));

    let mut segments = Vec::new();
    for window in points.windows(2) {
        let a = window[0];
        let b = window[1];
        if guided_dist_2d(a, b) < 1e-6 {
            continue;
        }
        for layer in 0..stackup.num_layers as u8 {
            segments.push(Segment3D { a, b, layer });
        }
    }

    Route3D {
        net_name: net_name.to_string(),
        segments,
        width,
    }
}

pub(crate) fn coarse_segment_score(
    net_name: &str,
    a: (f64, f64),
    b: (f64, f64),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
) -> f64 {
    coarse_segment_eval(net_name, a, b, obstacles, stackup, congestion, p_fac).score
}

pub(crate) fn coarse_segment_eval(
    net_name: &str,
    a: (f64, f64),
    b: (f64, f64),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
) -> CoarseSegmentEval {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-6 {
        return CoarseSegmentEval {
            score: 0.0,
            clear_layers: stackup.num_layers,
        };
    }

    let mut score = len;
    let clear_layers = (0..stackup.num_layers as u8)
        .filter(|&layer| {
            !obstacles.blocks_segment_on_layer(a.0, a.1, b.0, b.1, layer, Some(net_name))
        })
        .count();
    if clear_layers == 0 {
        score += 10_000.0;
    } else {
        score += (stackup.num_layers.saturating_sub(clear_layers)) as f64 * 25.0;
    }

    if let Some(cong) = congestion {
        let steps = ((len / 1.0).ceil() as usize).max(1);
        let mut cong_score = 0.0;
        for i in 0..steps {
            let t = (i as f64 + 0.5) / steps as f64;
            let x = a.0 + dx * t;
            let y = a.1 + dy * t;
            let layer_sum: f64 = (0..stackup.num_layers as u8)
                .map(|layer| cong.cost_at(x, y, layer, p_fac))
                .sum();
            cong_score += layer_sum / stackup.num_layers.max(1) as f64;
        }
        score += cong_score * 0.5;
    }

    CoarseSegmentEval {
        score,
        clear_layers,
    }
}

pub(crate) fn coarse_guide_score(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    waypoints: &[(f64, f64)],
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
) -> f64 {
    let mut score = 0.0;
    let mut prev = (src_pad.0, src_pad.1);
    for &pt in waypoints {
        score += coarse_segment_score(net_name, prev, pt, obstacles, stackup, congestion, p_fac);
        prev = pt;
    }
    score
        + coarse_segment_score(
            net_name,
            prev,
            (tgt_pad.0, tgt_pad.1),
            obstacles,
            stackup,
            congestion,
            p_fac,
        )
}

pub(crate) fn guide_node_position(
    bounds: CoarseGridBounds,
    idx: usize,
    start_idx: usize,
    goal_idx: usize,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
) -> (f64, f64) {
    if idx == start_idx {
        (src_pad.0, src_pad.1)
    } else if idx == goal_idx {
        (tgt_pad.0, tgt_pad.1)
    } else {
        bounds.center_for_index(idx)
    }
}

pub(crate) fn coarse_grid_search(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    bounds: CoarseGridBounds,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
    banned_cells: &std::collections::HashSet<usize>,
) -> Option<(Vec<usize>, f64)> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;

    const DIRS: &[(i32, i32, f64)] = &[
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (-1, -1, std::f64::consts::SQRT_2),
    ];

    let (start_x, start_y) = bounds.point_to_cell(src_pad.0, src_pad.1);
    let (goal_x, goal_y) = bounds.point_to_cell(tgt_pad.0, tgt_pad.1);
    let start_idx = bounds.index(start_x, start_y);
    let goal_idx = bounds.index(goal_x, goal_y);
    if start_idx == goal_idx {
        return None;
    }

    let cell_count = bounds.bins_x * bounds.bins_y;
    let mut g_score = vec![f64::INFINITY; cell_count];
    let mut came_from = vec![usize::MAX; cell_count];
    let mut prev_dir = vec![None; cell_count];
    let mut open: BinaryHeap<Reverse<CoarseHeapEntry>> = BinaryHeap::new();

    g_score[start_idx] = 0.0;
    open.push(Reverse(CoarseHeapEntry {
        f: scale_coarse_cost(
            ((tgt_pad.0 - src_pad.0).powi(2) + (tgt_pad.1 - src_pad.1).powi(2)).sqrt(),
        ),
        idx: start_idx,
    }));

    while let Some(Reverse(CoarseHeapEntry { idx: cur, .. })) = open.pop() {
        if cur == goal_idx {
            let mut path = vec![cur];
            let mut at = cur;
            while at != start_idx {
                at = came_from[at];
                if at == usize::MAX {
                    return None;
                }
                path.push(at);
            }
            path.reverse();
            return Some((path, g_score[cur]));
        }

        let cur_g = g_score[cur];
        if !cur_g.is_finite() {
            continue;
        }
        let (cx, cy) = bounds.coords(cur);
        let cur_pos = guide_node_position(bounds, cur, start_idx, goal_idx, src_pad, tgt_pad);
        let cur_dir = prev_dir[cur];

        for &(dx, dy, step_len) in DIRS {
            let nx = cx + dx;
            let ny = cy + dy;
            if nx < 0 || ny < 0 || nx >= bounds.bins_x as i32 || ny >= bounds.bins_y as i32 {
                continue;
            }
            let nb = bounds.index(nx, ny);
            if nb != start_idx && nb != goal_idx && banned_cells.contains(&nb) {
                continue;
            }

            let nb_pos = guide_node_position(bounds, nb, start_idx, goal_idx, src_pad, tgt_pad);
            let clear_here = if nb == goal_idx {
                stackup.num_layers
            } else {
                point_clear_layer_count(net_name, nb_pos.0, nb_pos.1, obstacles, stackup)
            };
            if nb != start_idx && nb != goal_idx && clear_here == 0 {
                continue;
            }

            let seg_eval = coarse_segment_eval(
                net_name, cur_pos, nb_pos, obstacles, stackup, congestion, p_fac,
            );
            if seg_eval.clear_layers == 0 {
                continue;
            }

            let bend_penalty = match cur_dir {
                Some(prev) if prev != (dx as i8, dy as i8) => 0.35,
                _ => 0.0,
            };
            let layer_penalty = (stackup.num_layers.saturating_sub(clear_here)) as f64 * 3.0;
            let tentative = cur_g + seg_eval.score + layer_penalty + bend_penalty + step_len * 0.05;
            if tentative >= g_score[nb] {
                continue;
            }

            g_score[nb] = tentative;
            came_from[nb] = cur;
            prev_dir[nb] = Some((dx as i8, dy as i8));
            let h = ((tgt_pad.0 - nb_pos.0).powi(2) + (tgt_pad.1 - nb_pos.1).powi(2)).sqrt();
            open.push(Reverse(CoarseHeapEntry {
                f: scale_coarse_cost(tentative + h),
                idx: nb,
            }));
        }
    }

    None
}

pub(crate) fn simplify_coarse_guide_points(
    net_name: &str,
    points: &[(f64, f64)],
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
) -> Vec<(f64, f64)> {
    let mut deduped: Vec<(f64, f64)> = Vec::with_capacity(points.len());
    for &pt in points {
        let should_push = deduped.last().map_or(true, |prev| {
            let dx = pt.0 - prev.0;
            let dy = pt.1 - prev.1;
            (dx * dx + dy * dy).sqrt() >= 0.35
        });
        if should_push {
            deduped.push(pt);
        }
    }
    if deduped.len() <= 2 {
        return deduped;
    }

    let mut simplified = vec![deduped[0]];
    let mut i = 0;
    while i < deduped.len() - 1 {
        let mut best = i + 1;
        let mut chain_score = 0.0;
        for j in (i + 1)..deduped.len() {
            let step_eval = coarse_segment_eval(
                net_name,
                deduped[j - 1],
                deduped[j],
                obstacles,
                stackup,
                None,
                0.0,
            );
            chain_score += step_eval.score;
            let direct_eval = coarse_segment_eval(
                net_name, deduped[i], deduped[j], obstacles, stackup, None, 0.0,
            );
            if direct_eval.clear_layers > 0 && direct_eval.score <= chain_score * 1.1 + 0.5 {
                best = j;
            }
        }
        simplified.push(deduped[best]);
        i = best;
    }
    simplified
}

pub(crate) fn reduce_coarse_guide_points(
    points: &[(f64, f64)],
    max_waypoints: usize,
) -> Vec<(f64, f64)> {
    if points.len() <= max_waypoints + 2 {
        return points.to_vec();
    }

    let mut ranked: Vec<(f64, usize)> = (1..points.len() - 1)
        .map(|idx| {
            let prev = points[idx - 1];
            let cur = points[idx];
            let next = points[idx + 1];
            let v1 = (cur.0 - prev.0, cur.1 - prev.1);
            let v2 = (next.0 - cur.0, next.1 - cur.1);
            let len1 = (v1.0 * v1.0 + v1.1 * v1.1).sqrt();
            let len2 = (v2.0 * v2.0 + v2.1 * v2.1).sqrt();
            let bend = if len1 < 1e-6 || len2 < 1e-6 {
                0.0
            } else {
                (v1.0 * v2.1 - v1.1 * v2.0).abs() / (len1 * len2)
            };
            let span = len1.min(len2);
            (bend * 10.0 + span, idx)
        })
        .collect();
    ranked.sort_by(|a, b| {
        b.0.partial_cmp(&a.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.1.cmp(&b.1))
    });

    let keep: std::collections::HashSet<usize> = ranked
        .into_iter()
        .take(max_waypoints)
        .map(|(_, idx)| idx)
        .collect();
    points
        .iter()
        .enumerate()
        .filter_map(|(idx, pt)| {
            if idx == 0 || idx + 1 == points.len() || keep.contains(&idx) {
                Some(*pt)
            } else {
                None
            }
        })
        .collect()
}

pub(crate) fn sampled_staged_guide_points(
    points: &[(f64, f64)],
    max_waypoints: usize,
) -> Vec<(f64, f64)> {
    if points.len() <= 2 {
        return points.to_vec();
    }

    let interior = points.len().saturating_sub(2);
    if interior == 0 {
        return points.to_vec();
    }
    let desired = interior.min(max_waypoints.min(3)).max(1);
    let mut keep = std::collections::BTreeSet::new();
    for step in 1..=desired {
        let idx =
            (((points.len() - 1) as f64) * step as f64 / (desired + 1) as f64).round() as usize;
        keep.insert(idx.clamp(1, points.len() - 2));
    }

    points
        .iter()
        .enumerate()
        .filter_map(|(idx, pt)| {
            if idx == 0 || idx + 1 == points.len() || keep.contains(&idx) {
                Some(*pt)
            } else {
                None
            }
        })
        .collect()
}

pub(crate) fn coarse_cells_to_guide(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    bounds: CoarseGridBounds,
    cells: &[usize],
    base_score: f64,
    mode: &'static str,
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
) -> Option<BranchGuide> {
    const MAX_GUIDE_WAYPOINTS: usize = 4;

    if cells.len() < 3 {
        return None;
    }
    let mut points = Vec::with_capacity(cells.len());
    points.push((src_pad.0, src_pad.1));
    for &cell in cells.iter().skip(1).take(cells.len().saturating_sub(2)) {
        points.push(bounds.center_for_index(cell));
    }
    points.push((tgt_pad.0, tgt_pad.1));

    let simplified = simplify_coarse_guide_points(net_name, &points, obstacles, stackup);
    let reduced = {
        let reduced = reduce_coarse_guide_points(&simplified, MAX_GUIDE_WAYPOINTS);
        if reduced.len() <= 2 {
            sampled_staged_guide_points(&points, MAX_GUIDE_WAYPOINTS)
        } else {
            reduced
        }
    };
    if reduced.len() <= 2 {
        return None;
    }
    let waypoints = reduced[1..reduced.len() - 1].to_vec();
    if waypoints.is_empty() {
        return None;
    }

    Some(BranchGuide {
        score: base_score
            + coarse_guide_score(
                net_name, src_pad, tgt_pad, &waypoints, obstacles, stackup, None, 0.0,
            ) * 0.1,
        waypoints,
        mode,
    })
}

pub(crate) fn alternate_banned_cells(cells: &[usize]) -> std::collections::HashSet<usize> {
    let mut banned = std::collections::HashSet::new();
    let interior = cells.len().saturating_sub(2);
    if interior < 4 {
        return banned;
    }
    for frac in [1usize, 2usize] {
        let idx = 1 + interior * frac / 3;
        if idx < cells.len() - 1 {
            banned.insert(cells[idx]);
        }
    }
    banned
}

pub(crate) fn build_coarse_branch_guides(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    obstacles: &LayeredObstacles,
    stackup: &Stackup,
    congestion: Option<&crate::congestion::Congestion>,
    p_fac: f64,
) -> Vec<BranchGuide> {
    let bounds = coarse_grid_bounds(src_pad, tgt_pad);
    let mut guides = Vec::new();
    let empty = std::collections::HashSet::new();
    let Some((cells, base_score)) = coarse_grid_search(
        net_name, src_pad, tgt_pad, bounds, obstacles, stackup, congestion, p_fac, &empty,
    ) else {
        return guides;
    };
    if let Some(guide) = coarse_cells_to_guide(
        net_name,
        src_pad,
        tgt_pad,
        bounds,
        &cells,
        base_score,
        "coarse-a*",
        obstacles,
        stackup,
    ) {
        guides.push(guide);
    }

    let banned = alternate_banned_cells(&cells);
    if !banned.is_empty() {
        if let Some((alt_cells, alt_score)) = coarse_grid_search(
            net_name, src_pad, tgt_pad, bounds, obstacles, stackup, congestion, p_fac, &banned,
        ) {
            if alt_cells != cells {
                if let Some(guide) = coarse_cells_to_guide(
                    net_name,
                    src_pad,
                    tgt_pad,
                    bounds,
                    &alt_cells,
                    alt_score,
                    "coarse-alt",
                    obstacles,
                    stackup,
                ) {
                    guides.push(guide);
                }
            }
        }
    }

    guides.sort_by(|a, b| {
        a.score
            .partial_cmp(&b.score)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.mode.cmp(b.mode))
    });
    guides
}

#[derive(Debug, Clone)]
pub(crate) struct GlobalGuideReservation {
    pub(crate) guides: std::collections::HashMap<BranchGuideKey, Vec<BranchGuide>>,
    pub(crate) history: std::collections::HashMap<crate::congestion::CellKey, f64>,
    pub(crate) branch_count: usize,
    pub(crate) reserved_samples: usize,
}

pub(crate) fn global_capacity_reservation_enabled() -> bool {
    std::env::var("ROUTER_GLOBAL_CAPACITY")
        .map(|value| value != "0")
        .unwrap_or(true)
}

pub(crate) fn global_capacity_reservation_cost() -> f64 {
    std::env::var("ROUTER_GLOBAL_CAPACITY_COST")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(0.42)
}

pub(crate) fn charge_guide_reservation(
    congestion: &mut crate::congestion::Congestion,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    guide: &BranchGuide,
    stackup: &Stackup,
    cost: f64,
) -> usize {
    let mut points = Vec::with_capacity(guide.waypoints.len() + 2);
    points.push((src_pad.0, src_pad.1));
    points.extend(guide.waypoints.iter().copied());
    points.push((tgt_pad.0, tgt_pad.1));

    let mut samples = 0usize;
    for window in points.windows(2) {
        let a = window[0];
        let b = window[1];
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-6 {
            continue;
        }
        let steps = ((len / congestion.cell_size).ceil() as usize).max(1);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let x = a.0 + dx * t;
            let y = a.1 + dy * t;
            for layer in 0..stackup.num_layers as u8 {
                congestion.add_history_at(x, y, layer, cost);
                samples += 1;
            }
        }
    }
    samples
}

/// Topology-only detection of a "filter island" net: a short, small net
/// connecting a discrete passive (R/L/C) to an IC pin, e.g. AVDD33_FILT
/// connecting an inductor to a BGA pin, or REXT_PIN connecting a 1% precision
/// resistor to a chip's reference input.
///
/// Filter islands need their corridor and via sites *before* the BGA fanout
/// consumes the same area. Without this, they route last and lose to whatever
/// committed first; the empirical failure mode is "via-on-track conflict
/// because XTAL_IN's via lands on AVDD33_FILT's already-routed track."
///
/// Detection by topology rather than net name keeps this generic across
/// boards (any future kvm-board variant or sub-project gets the same
/// treatment without a hardcoded net list).
pub(crate) fn is_filter_island_topology(pins_len: usize, span_mm: f64) -> bool {
    pins_len <= 3 && span_mm <= 3.0
}

/// Topology-only detection of a "long traversal" net: a 2-pin net whose
/// endpoints are far apart (bbox span > 25 mm), typically a control signal
/// from an SoC pin to a front-panel header (HDD_LED_N, PWR_LED_P, RST_BTN_L
/// on the kehVM board). These nets must cross most of the board, often
/// through the middle-board area dominated by HDMI/CSI lane bundles.
///
/// When routed AFTER the high-volume same-area traffic, the corridor they
/// need has been consumed by tighter shorter signals and A* can find no
/// path. The bump is small (+15) — enough to interleave them with HDMI/CSI
/// lanes inside the BGA group so they get a chance at corridor before all
/// channels are used, but not so large that they out-rank true escape
/// routes.
pub(crate) fn is_long_traversal_net(pins_len: usize, span_mm: f64) -> bool {
    pins_len == 2 && span_mm > 25.0
}

pub(crate) fn branch_difficulty_score(
    net_name: &str,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    pins_len: usize,
    config: &RoutingConfig,
) -> f64 {
    let dx = tgt_pad.0 - src_pad.0;
    let dy = tgt_pad.1 - src_pad.1;
    let distance = (dx * dx + dy * dy).sqrt();
    let mut score = distance + pins_len.saturating_sub(2) as f64 * 12.0;
    if config.bga_pad_nets.contains(net_name) {
        score += 40.0;
    }
    if config
        .diff_pairs
        .iter()
        .any(|(p, n, _)| p == net_name || n == net_name)
    {
        score += 25.0;
    }
    if is_power_net(net_name) {
        score += 10.0;
    }
    // Filter-island prioritization: above BGA pad bonus so these nets
    // reserve their guide corridor and via sites before BGA escape and
    // bulk signal routing run. Empirically necessary for the AVDD/REXT
    // family on this board — the BGA escape via field would otherwise
    // overlap their access region.
    if is_filter_island_topology(pins_len, distance) {
        score += 60.0;
    }
    // Long-traversal control nets need to claim their middle-board corridor
    // before high-volume same-area routes (HDMI/CSI bundles) consume it.
    // Smaller bump than filter islands so escape routes still go first.
    if is_long_traversal_net(pins_len, distance) {
        score += 15.0;
    }
    score
}

#[derive(Debug, Clone)]
pub(crate) struct BundleBranchGuidePlan {
    pub(crate) net_name: String,
    pub(crate) src_pad: (f64, f64, u8),
    pub(crate) tgt_pad: (f64, f64, u8),
    pub(crate) src_locked: bool,
    pub(crate) tgt_locked: bool,
    pub(crate) guide: BranchGuide,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum BundleAxis {
    Vertical,
    Horizontal,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct BundleGroupKey {
    axis: BundleAxis,
    direction: i8,
    source_band: i32,
    target_band: i32,
}

#[derive(Debug, Clone)]
struct BundleBranchCandidate {
    net_name: String,
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
    src_locked: bool,
    tgt_locked: bool,
    source_order: f64,
    target_order: f64,
    source_center: (f64, f64),
    target_center: (f64, f64),
    is_diff_pair: bool,
}

fn bundle_band(value: f64) -> i32 {
    (value / 5.0).round() as i32
}

fn normalized_bundle_geometry(
    src_pad: (f64, f64, u8),
    tgt_pad: (f64, f64, u8),
) -> (BundleGroupKey, f64, f64, (f64, f64), (f64, f64)) {
    let dx = tgt_pad.0 - src_pad.0;
    let dy = tgt_pad.1 - src_pad.1;
    if dy.abs() >= dx.abs() {
        let (source, target, direction) = if src_pad.1 <= tgt_pad.1 {
            ((src_pad.0, src_pad.1), (tgt_pad.0, tgt_pad.1), 1)
        } else {
            ((tgt_pad.0, tgt_pad.1), (src_pad.0, src_pad.1), -1)
        };
        (
            BundleGroupKey {
                axis: BundleAxis::Vertical,
                direction,
                source_band: bundle_band(source.1),
                target_band: bundle_band(target.1),
            },
            source.0,
            target.0,
            source,
            target,
        )
    } else {
        let (source, target, direction) = if src_pad.0 <= tgt_pad.0 {
            ((src_pad.0, src_pad.1), (tgt_pad.0, tgt_pad.1), 1)
        } else {
            ((tgt_pad.0, tgt_pad.1), (src_pad.0, src_pad.1), -1)
        };
        (
            BundleGroupKey {
                axis: BundleAxis::Horizontal,
                direction,
                source_band: bundle_band(source.0),
                target_band: bundle_band(target.0),
            },
            source.1,
            target.1,
            source,
            target,
        )
    }
}

fn synthesize_bundle_guide(
    source_centroid: (f64, f64),
    target_centroid: (f64, f64),
    lane_offset: f64,
    lane_index: usize,
) -> BranchGuide {
    let vx = target_centroid.0 - source_centroid.0;
    let vy = target_centroid.1 - source_centroid.1;
    let len = (vx * vx + vy * vy).sqrt();
    let (nx, ny) = if len > 1e-6 {
        (-vy / len, vx / len)
    } else {
        (0.0, 1.0)
    };

    let waypoints = [0.24, 0.50, 0.76]
        .iter()
        .map(|&t| {
            (
                source_centroid.0 + vx * t + nx * lane_offset,
                source_centroid.1 + vy * t + ny * lane_offset,
            )
        })
        .collect();

    BranchGuide {
        waypoints,
        score: -500.0 + lane_index as f64 * 0.01,
        mode: "bundle-lane",
    }
}

/// Detect same-direction BGA-to-edge two-pin bundles and assign lane-
/// separated guide centerlines before detailed A* routes compete for the
/// channel. This is the global-routing layer split used by SOTA board
/// routers, but scoped to the existing branch-guide machinery.
pub(crate) fn plan_bundle_branch_guides(
    ordered_pins: &[(String, Vec<Point>)],
    stackup: &Stackup,
    config: &RoutingConfig,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
) -> Vec<BundleBranchGuidePlan> {
    let diff_pair_nets: std::collections::HashSet<&str> = config
        .diff_pairs
        .iter()
        .flat_map(|(p, n, _)| [p.as_str(), n.as_str()])
        .collect();
    let mut groups: std::collections::HashMap<BundleGroupKey, Vec<BundleBranchCandidate>> =
        std::collections::HashMap::new();

    for (net_name, pins_orig) in ordered_pins {
        if pins_orig.len() != 2 || is_power_net(net_name) || !config.bga_pad_nets.contains(net_name)
        {
            continue;
        }

        let pins_owned;
        let pins = if let Some(escape) = escape_overrides.get(net_name) {
            let mut replaced = pins_orig.clone();
            replaced[0] = Point::with_layer(escape.x, escape.y, escape.inner_layer);
            pins_owned = replaced;
            &pins_owned
        } else {
            pins_orig
        };

        let src = &pins[0];
        let tgt = &pins[1];
        let src_layer = src.layer.unwrap_or(255);
        let tgt_layer = tgt.layer.unwrap_or(255);
        let src_pad = (src.x, src.y, default_route_layer(src_layer, stackup));
        let tgt_pad = (tgt.x, tgt.y, default_route_layer(tgt_layer, stackup));
        let src_locked = escape_overrides.contains_key(net_name);
        if !branch_needs_guides(src_pad, tgt_pad, src_locked, false) {
            continue;
        }

        let dx = tgt_pad.0 - src_pad.0;
        let dy = tgt_pad.1 - src_pad.1;
        let distance = (dx * dx + dy * dy).sqrt();
        if distance < 18.0 {
            continue;
        }

        let (group_key, source_order, target_order, source_center, target_center) =
            normalized_bundle_geometry(src_pad, tgt_pad);
        groups
            .entry(group_key)
            .or_default()
            .push(BundleBranchCandidate {
                net_name: net_name.clone(),
                src_pad,
                tgt_pad,
                src_locked,
                tgt_locked: false,
                source_order,
                target_order,
                source_center,
                target_center,
                is_diff_pair: diff_pair_nets.contains(net_name.as_str()),
            });
    }

    let mut plans = Vec::new();
    for (_key, mut candidates) in groups {
        if candidates.len() < 4 || !candidates.iter().any(|candidate| candidate.is_diff_pair) {
            continue;
        }
        candidates.sort_by(|a, b| {
            a.source_order
                .total_cmp(&b.source_order)
                .then_with(|| a.target_order.total_cmp(&b.target_order))
                .then_with(|| a.net_name.cmp(&b.net_name))
        });

        let source_centroid = {
            let (sum_x, sum_y) = candidates.iter().fold((0.0, 0.0), |acc, candidate| {
                (
                    acc.0 + candidate.source_center.0,
                    acc.1 + candidate.source_center.1,
                )
            });
            (
                sum_x / candidates.len() as f64,
                sum_y / candidates.len() as f64,
            )
        };
        let target_centroid = {
            let (sum_x, sum_y) = candidates.iter().fold((0.0, 0.0), |acc, candidate| {
                (
                    acc.0 + candidate.target_center.0,
                    acc.1 + candidate.target_center.1,
                )
            });
            (
                sum_x / candidates.len() as f64,
                sum_y / candidates.len() as f64,
            )
        };

        let lane_pitch = std::env::var("ROUTER_BUNDLE_LANE_PITCH_MM")
            .ok()
            .and_then(|value| value.parse::<f64>().ok())
            .filter(|value| value.is_finite() && *value > 0.0)
            .unwrap_or(0.55);
        let center = (candidates.len().saturating_sub(1)) as f64 * 0.5;
        for (idx, candidate) in candidates.iter().enumerate() {
            let lane_offset = (idx as f64 - center) * lane_pitch;
            plans.push(BundleBranchGuidePlan {
                net_name: candidate.net_name.clone(),
                src_pad: candidate.src_pad,
                tgt_pad: candidate.tgt_pad,
                src_locked: candidate.src_locked,
                tgt_locked: candidate.tgt_locked,
                guide: synthesize_bundle_guide(source_centroid, target_centroid, lane_offset, idx),
            });
        }
    }

    plans.sort_by(|a, b| {
        a.net_name
            .cmp(&b.net_name)
            .then_with(|| {
                quantize_guide_coord_mm(a.src_pad.0).cmp(&quantize_guide_coord_mm(b.src_pad.0))
            })
            .then_with(|| {
                quantize_guide_coord_mm(a.src_pad.1).cmp(&quantize_guide_coord_mm(b.src_pad.1))
            })
    });
    plans
}

pub(crate) fn build_global_guide_reservations(
    ordered_pins: &[(String, Vec<Point>)],
    guide_obstacles: &LayeredObstacles,
    stackup: &Stackup,
    config: &RoutingConfig,
    escape_overrides: &std::collections::HashMap<String, EscapeOverride>,
) -> GlobalGuideReservation {
    let mut branches = Vec::new();
    for (net_name, pins_orig) in ordered_pins {
        if pins_orig.len() < 2 {
            continue;
        }
        let pins_owned;
        let pins = if let Some(escape) = escape_overrides.get(net_name) {
            let mut replaced = pins_orig.clone();
            if !replaced.is_empty() {
                replaced[0] = Point::with_layer(escape.x, escape.y, escape.inner_layer);
            }
            pins_owned = replaced;
            &pins_owned
        } else {
            pins_orig
        };
        for (src_idx, tgt_idx) in rectilinear_mst_edges(pins) {
            let src = &pins[src_idx];
            let tgt = &pins[tgt_idx];
            let src_layer = src.layer.unwrap_or(255);
            let tgt_layer = tgt.layer.unwrap_or(255);
            let src_pad = (src.x, src.y, default_route_layer(src_layer, stackup));
            let tgt_pad = (tgt.x, tgt.y, default_route_layer(tgt_layer, stackup));
            let src_locked =
                escape_overrides.contains_key(net_name) && (src_idx == 0 || tgt_idx == 0);
            if !branch_needs_guides(src_pad, tgt_pad, src_locked, false) {
                continue;
            }
            branches.push((
                branch_difficulty_score(net_name, src_pad, tgt_pad, pins.len(), config),
                net_name.clone(),
                src_pad,
                tgt_pad,
                src_locked,
            ));
        }
    }
    branches.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));

    let mut congestion = crate::congestion::Congestion::new();
    let mut guides_by_key: std::collections::HashMap<BranchGuideKey, Vec<BranchGuide>> =
        std::collections::HashMap::new();
    let mut reserved_samples = 0usize;
    let reservation_cost = global_capacity_reservation_cost();

    // EXPERIMENT REVERTED: tried bumping filter-island guide reservation
    // cost by 8x to make the corridor genuinely sticky for other nets'
    // A*. No measurable effect (same 0/12/6 score) — the reservation
    // covers cells along the guide centerline only, but the failures are
    // foreign-net VIAS landing on the filter island's pad-adjacent trace
    // cells, which the centerline guide doesn't cover. Soft cost on the
    // wrong cells doesn't help. Real fix is in the obstacle model (see
    // SOTA gap "Filtered Power Island Routing" notes).

    let bundle_plans = plan_bundle_branch_guides(ordered_pins, stackup, config, escape_overrides);
    for plan in bundle_plans {
        let key = branch_guide_key(plan.src_pad, plan.tgt_pad, plan.src_locked, plan.tgt_locked);
        if guides_by_key.contains_key(&key) {
            continue;
        }

        reserved_samples += charge_guide_reservation(
            &mut congestion,
            plan.src_pad,
            plan.tgt_pad,
            &plan.guide,
            stackup,
            reservation_cost * 1.6,
        );

        let mut guides = vec![plan.guide.clone()];
        guides.extend(build_coarse_branch_guides(
            &plan.net_name,
            plan.src_pad,
            plan.tgt_pad,
            guide_obstacles,
            stackup,
            Some(&congestion),
            1.0,
        ));
        guides_by_key.insert(key, guides);

        let reverse_key =
            branch_guide_key(plan.tgt_pad, plan.src_pad, plan.tgt_locked, plan.src_locked);
        guides_by_key.entry(reverse_key).or_insert_with(|| {
            let mut reversed = plan.guide.clone();
            reversed.waypoints.reverse();
            let mut guides = vec![reversed];
            guides.extend(build_coarse_branch_guides(
                &plan.net_name,
                plan.tgt_pad,
                plan.src_pad,
                guide_obstacles,
                stackup,
                Some(&congestion),
                1.0,
            ));
            guides
        });
    }

    for (_difficulty, net_name, src_pad, tgt_pad, src_locked) in branches {
        let key = branch_guide_key(src_pad, tgt_pad, src_locked, false);
        if guides_by_key.contains_key(&key) {
            continue;
        }
        let guides = build_coarse_branch_guides(
            &net_name,
            src_pad,
            tgt_pad,
            guide_obstacles,
            stackup,
            Some(&congestion),
            1.0,
        );
        if let Some(best) = guides.first() {
            reserved_samples += charge_guide_reservation(
                &mut congestion,
                src_pad,
                tgt_pad,
                best,
                stackup,
                reservation_cost,
            );
        }
        if !guides.is_empty() {
            guides_by_key.insert(key, guides);
        }
    }

    GlobalGuideReservation {
        branch_count: guides_by_key.len(),
        reserved_samples,
        history: congestion.take_history(),
        guides: guides_by_key,
    }
}

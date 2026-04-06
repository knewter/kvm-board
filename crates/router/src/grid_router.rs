//! Grid-based A* router for PCB routing.
//!
//! Replaces the visibility-graph approach with a uniform grid where each cell
//! is 0.1mm (configurable). Obstacles are "painted" onto the grid as blocked
//! cells. A* searches on 8-connected grid cells with optional layer transitions.
//!
//! Inspired by KiCadRoutingTools' GridObstacleMap + GridRouter pattern.

use std::collections::BinaryHeap;
use std::cmp::Ordering;

use rustc_hash::{FxHashMap, FxHashSet};

use crate::geometry::{Point, Rect, Segment};
use crate::obstacles::{BoardBounds, Obstacle};
use crate::router::{RouteResult, RoutingConfig, RoutingResult, ViaResult};

// ---------------------------------------------------------------------------
// Grid coordinate helpers
// ---------------------------------------------------------------------------

/// Pack (gx, gy) into a single u64 for HashMap keys.
#[inline]
fn pack_xy(gx: i32, gy: i32) -> u64 {
    let x = (gx as u64) & 0xFFFFFFFF;
    let y = (gy as u64) & 0xFFFFFFFF;
    (x << 32) | y
}

/// Convert world coordinate (mm) to grid coordinate.
#[inline]
fn to_grid(val: f64, step: f64) -> i32 {
    (val / step).round() as i32
}

/// Convert grid coordinate back to world coordinate (mm).
#[inline]
fn to_world(gval: i32, step: f64) -> f64 {
    gval as f64 * step
}

// ---------------------------------------------------------------------------
// Grid state for A*
// ---------------------------------------------------------------------------

/// State in the grid A*: position + layer.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Hash)]
struct GridState {
    gx: i32,
    gy: i32,
    layer: u8,
}

impl GridState {
    #[inline]
    fn new(gx: i32, gy: i32, layer: u8) -> Self {
        Self { gx, gy, layer }
    }

    /// Pack into u64 for fast HashMap lookups.
    #[inline]
    fn as_key(&self) -> u64 {
        let x = (self.gx as u64) & 0xFFFFF;
        let y = (self.gy as u64) & 0xFFFFF;
        let l = self.layer as u64;
        (x << 28) | (y << 8) | l
    }

    /// Unpack from u64 key.
    #[inline]
    fn from_key(key: u64) -> Self {
        let l = (key & 0xFF) as u8;
        let y = ((key >> 8) & 0xFFFFF) as i32;
        let x = ((key >> 28) & 0xFFFFF) as i32;
        // Sign-extend from 20-bit
        let x = if x & 0x80000 != 0 { x | !0xFFFFF_i32 } else { x };
        let y = if y & 0x80000 != 0 { y | !0xFFFFF_i32 } else { y };
        Self { gx: x, gy: y, layer: l }
    }
}

/// A* open-set entry, ordered by f-score (min-heap via reversed Ord).
#[derive(Clone, Copy, Debug)]
struct OpenEntry {
    f_score: i32,
    g_score: i32,
    state: GridState,
    counter: u32,
}

impl Eq for OpenEntry {}
impl PartialEq for OpenEntry {
    fn eq(&self, other: &Self) -> bool {
        self.f_score == other.f_score && self.counter == other.counter
    }
}
impl Ord for OpenEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_score
            .cmp(&self.f_score)
            .then_with(|| other.counter.cmp(&self.counter))
    }
}
impl PartialOrd for OpenEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

// ---------------------------------------------------------------------------
// 8-connected directions
// ---------------------------------------------------------------------------

const DIRECTIONS: [(i32, i32); 8] = [
    (1, 0),   // E
    (1, -1),  // NE
    (0, -1),  // N
    (-1, -1), // NW
    (-1, 0),  // W
    (-1, 1),  // SW
    (0, 1),   // S
    (1, 1),   // SE
];

/// Cost multiplied by 1000 for integer arithmetic.
const ORTHO_COST: i32 = 1000;
const DIAG_COST: i32 = 1414; // sqrt(2) * 1000

// ---------------------------------------------------------------------------
// GridMap — per-layer blocked-cell map with reference counting
// ---------------------------------------------------------------------------

/// Grid-based obstacle map. Each layer has a HashMap of blocked cells with
/// reference counts, allowing incremental add/remove of obstacles.
pub struct GridMap {
    /// Blocked cells per layer: FxHashMap<packed(gx,gy), ref_count>.
    blocked: Vec<FxHashMap<u64, u16>>,
    /// Blocked via positions (all layers).
    blocked_vias: FxHashMap<u64, u16>,
    /// Allowed cells that override blocking (source/target pins inside obstacles).
    /// Per-layer set of allowed cell keys.
    allowed: Vec<FxHashSet<u64>>,
    /// Number of layers.
    num_layers: usize,
    /// Grid step in mm.
    pub grid_step: f64,
    /// Board bounds in grid coordinates.
    pub min_gx: i32,
    pub min_gy: i32,
    pub max_gx: i32,
    pub max_gy: i32,
}

impl GridMap {
    /// Create a new GridMap for the given board bounds and grid step.
    pub fn new(bounds: &BoardBounds, grid_step: f64, num_layers: usize) -> Self {
        let min_gx = to_grid(bounds.origin.x, grid_step);
        let min_gy = to_grid(bounds.origin.y, grid_step);
        let max_gx = to_grid(bounds.origin.x + bounds.width, grid_step);
        let max_gy = to_grid(bounds.origin.y + bounds.height, grid_step);

        Self {
            blocked: (0..num_layers).map(|_| FxHashMap::default()).collect(),
            blocked_vias: FxHashMap::default(),
            allowed: (0..num_layers).map(|_| FxHashSet::default()).collect(),
            num_layers,
            grid_step,
            min_gx,
            min_gy,
            max_gx,
            max_gy,
        }
    }

    /// Block a single cell (increment reference count).
    #[inline]
    pub fn block_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers {
            *self.blocked[layer].entry(pack_xy(gx, gy)).or_insert(0) += 1;
        }
    }

    /// Unblock a single cell (decrement reference count, remove at 0).
    #[inline]
    pub fn unblock_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers {
            let key = pack_xy(gx, gy);
            if let Some(count) = self.blocked[layer].get_mut(&key) {
                if *count > 1 {
                    *count -= 1;
                } else {
                    self.blocked[layer].remove(&key);
                }
            }
        }
    }

    /// Block a via position.
    #[inline]
    pub fn block_via(&mut self, gx: i32, gy: i32) {
        *self.blocked_vias.entry(pack_xy(gx, gy)).or_insert(0) += 1;
    }

    /// Allow a cell (override blocking for source/target pins).
    #[inline]
    pub fn allow_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if layer < self.num_layers {
            self.allowed[layer].insert(pack_xy(gx, gy));
        }
    }

    /// Clear all allowed cells.
    pub fn clear_allowed(&mut self) {
        for set in &mut self.allowed {
            set.clear();
        }
    }

    /// Check if a cell is blocked — O(1).
    #[inline]
    pub fn is_blocked(&self, gx: i32, gy: i32, layer: usize) -> bool {
        if layer >= self.num_layers {
            return true;
        }
        // Out of board bounds = blocked.
        if gx < self.min_gx || gx > self.max_gx || gy < self.min_gy || gy > self.max_gy {
            return true;
        }
        let key = pack_xy(gx, gy);
        // Allowed cells override blocking.
        if self.allowed[layer].contains(&key) {
            return false;
        }
        self.blocked[layer].contains_key(&key)
    }

    /// Check if a via can be placed here (between two specific layers).
    #[inline]
    pub fn is_via_blocked(&self, gx: i32, gy: i32) -> bool {
        // Only check the via-blocking map (dedicated via obstacles).
        // Don't check per-layer blocked cells — a via only needs clearance
        // from other vias, not from traces on the connected layers
        // (the A* already checks layer blocking at the destination).
        self.blocked_vias.contains_key(&pack_xy(gx, gy))
    }

    /// Paint a rectangular obstacle onto the grid (expanded by clearance).
    pub fn paint_rect(&mut self, rect: &Rect, clearance: f64, layer: usize) {
        let expanded = rect.expanded(clearance);
        let gx0 = to_grid(expanded.x, self.grid_step);
        let gy0 = to_grid(expanded.y, self.grid_step);
        let gx1 = to_grid(expanded.x + expanded.w, self.grid_step);
        let gy1 = to_grid(expanded.y + expanded.h, self.grid_step);

        for gy in gy0..=gy1 {
            for gx in gx0..=gx1 {
                self.block_cell(gx, gy, layer);
            }
        }
    }

    /// Paint a trace segment onto the grid. The segment is a line from p1 to p2
    /// expanded by half_width on each side.
    pub fn paint_trace_segment(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        half_width: f64,
        layer: usize,
    ) {
        // Use the bounding box of the segment expanded by half_width.
        let min_x = x0.min(x1) - half_width;
        let max_x = x0.max(x1) + half_width;
        let min_y = y0.min(y1) - half_width;
        let max_y = y0.max(y1) + half_width;

        let gx0 = to_grid(min_x, self.grid_step);
        let gy0 = to_grid(min_y, self.grid_step);
        let gx1 = to_grid(max_x, self.grid_step);
        let gy1 = to_grid(max_y, self.grid_step);

        // For diagonal segments, use distance-to-segment check to avoid
        // over-blocking. For axis-aligned segments, the AABB is exact.
        let dx = x1 - x0;
        let dy = y1 - y0;
        let is_axis_aligned = dx.abs() < 1e-6 || dy.abs() < 1e-6;

        if is_axis_aligned {
            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    self.block_cell(gx, gy, layer);
                }
            }
        } else {
            let seg = Segment::new(Point::new(x0, y0), Point::new(x1, y1));
            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    let wx = to_world(gx, self.grid_step);
                    let wy = to_world(gy, self.grid_step);
                    let dist = seg.distance_to_point(&Point::new(wx, wy));
                    if dist <= half_width + self.grid_step * 0.5 {
                        self.block_cell(gx, gy, layer);
                    }
                }
            }
        }
    }

    /// Paint a via pad as blocked on all layers.
    pub fn paint_via(&mut self, x: f64, y: f64, diameter: f64, clearance: f64) {
        let radius = diameter / 2.0 + clearance;
        let gx_center = to_grid(x, self.grid_step);
        let gy_center = to_grid(y, self.grid_step);
        let gr = (radius / self.grid_step).ceil() as i32;

        for dy in -gr..=gr {
            for dx in -gr..=gr {
                let gx = gx_center + dx;
                let gy = gy_center + dy;
                // Check actual distance for circular shape.
                let wx = to_world(gx, self.grid_step);
                let wy = to_world(gy, self.grid_step);
                let dist = ((wx - x).powi(2) + (wy - y).powi(2)).sqrt();
                if dist <= radius {
                    for layer in 0..self.num_layers {
                        self.block_cell(gx, gy, layer);
                    }
                    self.block_via(gx, gy);
                }
            }
        }
    }

    /// Paint all component obstacles onto the grid.
    pub fn paint_obstacles(&mut self, obstacles: &[Obstacle], clearance: f64) {
        for obs in obstacles {
            let layer = match obs.layer.as_str() {
                "B.Cu" => 1,
                _ => 0,
            };
            self.paint_rect(&obs.rect, clearance, layer);
        }
    }

    /// Paint a routed trace path onto the grid (blocks cells for subsequent nets).
    pub fn paint_trace_path(
        &mut self,
        points: &[(f64, f64)],
        half_width: f64,
        layer: usize,
    ) {
        for window in points.windows(2) {
            let (x0, y0) = window[0];
            let (x1, y1) = window[1];
            self.paint_trace_segment(x0, y0, x1, y1, half_width, layer);
        }
    }

    /// Number of blocked cells across all layers (for stats).
    pub fn blocked_count(&self) -> usize {
        self.blocked.iter().map(|m| m.len()).sum()
    }
}

// ---------------------------------------------------------------------------
// Grid A* search
// ---------------------------------------------------------------------------

/// Heuristic: octile distance (accounts for diagonal moves).
#[inline]
fn heuristic(ax: i32, ay: i32, bx: i32, by: i32) -> i32 {
    let dx = (ax - bx).abs();
    let dy = (ay - by).abs();
    let diag = dx.min(dy);
    let straight = dx.max(dy) - diag;
    straight * ORTHO_COST + diag * DIAG_COST
}

/// Multi-target heuristic: min octile distance to any target.
#[inline]
fn heuristic_multi(gx: i32, gy: i32, targets: &[(i32, i32, u8)]) -> i32 {
    targets
        .iter()
        .map(|&(tx, ty, _)| heuristic(gx, gy, tx, ty))
        .min()
        .unwrap_or(0)
}

/// Result of a grid A* search.
pub struct GridAStarResult {
    /// Path as grid states (gx, gy, layer).
    pub path: Vec<(i32, i32, u8)>,
    /// Total cost.
    pub cost: i32,
    /// Number of cells expanded.
    pub expanded: u32,
}

/// Run A* on the grid from multiple sources to multiple targets.
///
/// Returns None if no path is found within max_iterations.
pub fn grid_astar(
    grid: &GridMap,
    sources: &[(i32, i32, u8)],
    targets: &[(i32, i32, u8)],
    via_cost: i32,
    max_iterations: u32,
) -> Option<GridAStarResult> {
    if sources.is_empty() || targets.is_empty() {
        return None;
    }

    // Target lookup set.
    let target_keys: FxHashMap<u64, usize> = targets
        .iter()
        .enumerate()
        .map(|(i, &(gx, gy, layer))| (GridState::new(gx, gy, layer).as_key(), i))
        .collect();

    let mut open = BinaryHeap::new();
    let mut g_costs: FxHashMap<u64, i32> = FxHashMap::default();
    let mut parents: FxHashMap<u64, u64> = FxHashMap::default();
    let mut closed: FxHashSet<u64> = FxHashSet::default();
    let mut counter: u32 = 0;
    let mut expanded: u32 = 0;

    // Seed with all source states.
    for &(gx, gy, layer) in sources {
        let state = GridState::new(gx, gy, layer);
        let key = state.as_key();
        let h = heuristic_multi(gx, gy, targets);
        g_costs.insert(key, 0);
        open.push(OpenEntry {
            f_score: h,
            g_score: 0,
            state,
            counter,
        });
        counter += 1;
    }

    while let Some(entry) = open.pop() {
        let state = entry.state;
        let key = state.as_key();

        // Check if we reached a target.
        if target_keys.contains_key(&key) {
            // Reconstruct path.
            let mut path = Vec::new();
            let mut cur = key;
            loop {
                // Decode the key back to state — store states alongside.
                path.push(cur);
                if let Some(&parent) = parents.get(&cur) {
                    cur = parent;
                } else {
                    break;
                }
            }
            path.reverse();

            // We stored keys; decode them back. Since we need (gx,gy,layer),
            // maintain a key->state map instead.
            // Actually, let's use a separate state map.
            // Re-do with a state map for correctness.
            return Some(reconstruct_path(
                &parents,
                &g_costs,
                key,
                sources,
                expanded,
            ));
        }

        // Skip if we already found a better path to this node.
        if !closed.insert(key) {
            continue;
        }
        expanded += 1;

        if expanded >= max_iterations {
            return None;
        }

        let g = entry.g_score;

        // Expand 8-connected neighbors on the same layer.
        for &(dx, dy) in &DIRECTIONS {
            let nx = state.gx + dx;
            let ny = state.gy + dy;
            let layer = state.layer as usize;

            if grid.is_blocked(nx, ny, layer) {
                continue;
            }

            let move_cost = if dx == 0 || dy == 0 {
                ORTHO_COST
            } else {
                DIAG_COST
            };

            // Turn cost: penalize direction changes to encourage straight runs
            let turn_cost = if let Some(&parent_key) = parents.get(&key) {
                let parent = GridState::from_key(parent_key);
                let prev_dx = (state.gx - parent.gx).signum();
                let prev_dy = (state.gy - parent.gy).signum();
                if prev_dx != dx || prev_dy != dy { ORTHO_COST / 10 } else { 0 }
            } else {
                0
            };

            // Direction preference: F.Cu prefers horizontal, B.Cu prefers vertical
            let dir_penalty = if layer == 0 {
                // F.Cu: penalize vertical movement
                if dx == 0 && dy != 0 { ORTHO_COST / 10 } else { 0 }
            } else {
                // B.Cu: penalize horizontal movement
                if dy == 0 && dx != 0 { ORTHO_COST / 10 } else { 0 }
            };

            let new_g = g + move_cost + turn_cost + dir_penalty;
            let new_state = GridState::new(nx, ny, state.layer);
            let new_key = new_state.as_key();

            let existing = g_costs.get(&new_key).copied().unwrap_or(i32::MAX);
            if new_g < existing {
                g_costs.insert(new_key, new_g);
                parents.insert(new_key, key);
                let h = heuristic_multi(nx, ny, targets);
                // Weighted A*: h_weight > 1 finds shorter paths faster
                let h_weighted = h * 2; // h_weight = 2.0 (greedy A*)
                open.push(OpenEntry {
                    f_score: new_g + h_weighted,
                    g_score: new_g,
                    state: new_state,
                    counter,
                });
                counter += 1;
            }
        }

        // Layer transition (via) — if multilayer.
        if grid.num_layers > 1 && via_cost > 0 {
            let other_layer: u8 = if state.layer == 0 { 1 } else { 0 };
            if !grid.is_blocked(state.gx, state.gy, other_layer as usize)
                && !grid.is_via_blocked(state.gx, state.gy)
            {
                let new_g = g + via_cost;
                let new_state = GridState::new(state.gx, state.gy, other_layer);
                let new_key = new_state.as_key();

                let existing = g_costs.get(&new_key).copied().unwrap_or(i32::MAX);
                if new_g < existing {
                    g_costs.insert(new_key, new_g);
                    parents.insert(new_key, key);
                    let h = heuristic_multi(state.gx, state.gy, targets);
                    open.push(OpenEntry {
                        f_score: new_g + h,
                        g_score: new_g,
                        state: new_state,
                        counter,
                    });
                    counter += 1;
                }
            }
        }
    }

    None
}

/// Reconstruct the path from parents map.
fn reconstruct_path(
    parents: &FxHashMap<u64, u64>,
    g_costs: &FxHashMap<u64, i32>,
    goal_key: u64,
    sources: &[(i32, i32, u8)],
    expanded: u32,
) -> GridAStarResult {
    let source_keys: FxHashMap<u64, bool> = sources
        .iter()
        .map(|&(gx, gy, layer)| (GridState::new(gx, gy, layer).as_key(), true))
        .collect();

    let mut keys = Vec::new();
    let mut cur = goal_key;
    loop {
        keys.push(cur);
        if source_keys.contains_key(&cur) {
            break;
        }
        if let Some(&parent) = parents.get(&cur) {
            cur = parent;
        } else {
            break;
        }
    }
    keys.reverse();

    let path: Vec<(i32, i32, u8)> = keys.iter().map(|&k| unpack_state(k)).collect();
    let cost = g_costs.get(&goal_key).copied().unwrap_or(0);

    GridAStarResult {
        path,
        cost,
        expanded,
    }
}

/// Unpack a GridState key back to (gx, gy, layer).
#[inline]
fn unpack_state(key: u64) -> (i32, i32, u8) {
    let layer = (key & 0xFF) as u8;
    let y_raw = ((key >> 8) & 0xFFFFF) as i32;
    let x_raw = ((key >> 28) & 0xFFFFF) as i32;
    // Sign extension for negative coordinates.
    let x = if x_raw & 0x80000 != 0 {
        x_raw | !0xFFFFF_i32
    } else {
        x_raw
    };
    let y = if y_raw & 0x80000 != 0 {
        y_raw | !0xFFFFF_i32
    } else {
        y_raw
    };
    (x, y, layer)
}

// ---------------------------------------------------------------------------
// Path simplification
// ---------------------------------------------------------------------------

/// Simplify a grid path by merging collinear segments.
/// Input: list of (gx, gy, layer) grid states.
/// Output: simplified list keeping only direction-change and layer-change points.
pub fn simplify_path(path: &[(i32, i32, u8)]) -> Vec<(i32, i32, u8)> {
    if path.len() <= 2 {
        return path.to_vec();
    }

    let mut result = Vec::with_capacity(path.len());
    result.push(path[0]);

    for i in 1..path.len() - 1 {
        let (px, py, pl) = path[i - 1];
        let (cx, cy, cl) = path[i];
        let (nx, ny, nl) = path[i + 1];

        // Keep point if layer changes at this point.
        if pl != cl || cl != nl {
            result.push(path[i]);
            continue;
        }

        // Check if direction changes.
        let dx1 = (cx - px).signum();
        let dy1 = (cy - py).signum();
        let dx2 = (nx - cx).signum();
        let dy2 = (ny - cy).signum();

        if dx1 != dx2 || dy1 != dy2 {
            result.push(path[i]);
        }
    }

    result.push(*path.last().unwrap());
    result
}

/// Convert a simplified grid path to world coordinates.
pub fn grid_path_to_world(
    path: &[(i32, i32, u8)],
    grid_step: f64,
) -> Vec<(f64, f64)> {
    path.iter()
        .map(|&(gx, gy, _)| (to_world(gx, grid_step), to_world(gy, grid_step)))
        .collect()
}

// ---------------------------------------------------------------------------
// Split path by layer (for output)
// ---------------------------------------------------------------------------

/// Split a grid path into per-layer segments, returning (layer_name, world_points).
pub fn split_grid_path_by_layer(
    path: &[(i32, i32, u8)],
    grid_step: f64,
) -> Vec<(String, Vec<(f64, f64)>)> {
    if path.is_empty() {
        return Vec::new();
    }

    let mut segments = Vec::new();
    let mut current_layer = path[0].2;
    let mut current_points: Vec<(f64, f64)> = Vec::new();

    for (i, &(gx, gy, layer)) in path.iter().enumerate() {
        if layer != current_layer {
            // Layer transition — close current segment.
            if !current_points.is_empty() {
                segments.push((layer_name(current_layer), current_points.clone()));
            }
            current_points.clear();
            // The via point starts the new segment at the same (x,y).
            if i > 0 {
                let (px, py, _) = path[i - 1];
                current_points.push((to_world(px, grid_step), to_world(py, grid_step)));
            }
            current_layer = layer;
        }
        current_points.push((to_world(gx, grid_step), to_world(gy, grid_step)));
    }

    if !current_points.is_empty() {
        segments.push((layer_name(current_layer), current_points));
    }

    segments
}

/// Extract via transitions from a grid path.
pub fn extract_grid_vias(
    path: &[(i32, i32, u8)],
    grid_step: f64,
    _via_diameter: f64,
    _via_drill: f64,
) -> Vec<(f64, f64, u8, u8)> {
    let mut vias = Vec::new();
    for pair in path.windows(2) {
        let (gx, gy, l1) = pair[0];
        let (_, _, l2) = pair[1];
        if l1 != l2 {
            vias.push((to_world(gx, grid_step), to_world(gy, grid_step), l1, l2));
        }
    }
    vias
}

fn layer_name(layer: u8) -> String {
    match layer {
        0 => "F.Cu".to_string(),
        1 => "B.Cu".to_string(),
        _ => format!("In{}.Cu", layer - 1),
    }
}


// ---------------------------------------------------------------------------
// Top-level grid routing entry point
// ---------------------------------------------------------------------------

use designgraph::DesignGraph;

/// Compute actual board bounds from pin positions and obstacle rectangles.
/// The DesignGraph bounds assume origin (0,0) but KiCad positions may be offset.
fn compute_actual_bounds(
    nominal: &BoardBounds,
    net_pins: &[(String, Vec<Point>)],
    obstacles: &[Obstacle],
    margin: f64,
) -> BoardBounds {
    let mut min_x = nominal.origin.x;
    let mut min_y = nominal.origin.y;
    let mut max_x = nominal.origin.x + nominal.width;
    let mut max_y = nominal.origin.y + nominal.height;

    // Expand to include all pin positions.
    for (_name, pins) in net_pins {
        for p in pins {
            min_x = min_x.min(p.x);
            min_y = min_y.min(p.y);
            max_x = max_x.max(p.x);
            max_y = max_y.max(p.y);
        }
    }

    // Expand to include all obstacles.
    for obs in obstacles {
        min_x = min_x.min(obs.rect.x);
        min_y = min_y.min(obs.rect.y);
        max_x = max_x.max(obs.rect.x + obs.rect.w);
        max_y = max_y.max(obs.rect.y + obs.rect.h);
    }

    // Add margin for routing around edge components.
    min_x -= margin * 2.0;
    min_y -= margin * 2.0;
    max_x += margin * 2.0;
    max_y += margin * 2.0;

    BoardBounds::new(
        Point::new(min_x, min_y),
        max_x - min_x,
        max_y - min_y,
    )
}

/// Route all nets using the grid-based A* router.
///
/// This is the grid equivalent of `route_design_multilayer` in router.rs.
/// It creates a GridMap, paints obstacles, then routes each net sequentially
/// with A*, painting routed traces after each net.
pub fn route_design_grid(
    design: &DesignGraph,
    config: &RoutingConfig,
    net_pins: &[(String, Vec<Point>)],
) -> RoutingResult {
    let grid_step = config.grid_step;
    let num_layers = if config.multilayer { 2 } else { 1 };

    // Extract obstacles and nominal bounds.
    let (obstacles, nominal_bounds) = crate::obstacles::extract_obstacles(design);

    // Compute actual bounds from pin positions + obstacles (KiCad positions may
    // be offset from the design origin, e.g. board placed at (100, 55) in KiCad).
    let bounds = compute_actual_bounds(&nominal_bounds, net_pins, &obstacles, config.clearance);

    // Create grid map.
    let mut grid = GridMap::new(&bounds, grid_step, num_layers);

    // Paint component obstacles.
    grid.paint_obstacles(&obstacles, config.clearance);

    eprintln!(
        "  Grid: {}x{} cells, step={}mm, {} blocked cells from {} obstacles",
        grid.max_gx - grid.min_gx,
        grid.max_gy - grid.min_gy,
        grid_step,
        grid.blocked_count(),
        obstacles.len(),
    );

    if net_pins.is_empty() {
        return RoutingResult {
            routes: Vec::new(),
            vias: Vec::new(),
            failed: Vec::new(),
            iterations: 0,
        };
    }

    // Obstacle expansion = routing_track_half_width + obstacle_half_width + clearance.
    // Both the existing trace AND the new routing track have width, so we account
    // for both halves. This matches KiCadRoutingTools' formula.
    let trace_half_width = config.trace_width / 2.0 + config.trace_width / 2.0 + config.clearance;
    // Via cost in grid units: via_cost * ORTHO_COST (so via_cost=20 means 20 grid steps).
    let via_cost_grid = (config.via_cost * ORTHO_COST as f64) as i32;
    // Max iterations for A* per net: generous budget based on grid size.
    let grid_cells = ((grid.max_gx - grid.min_gx) as u32 + 1)
        * ((grid.max_gy - grid.min_gy) as u32 + 1)
        * num_layers as u32;
    let max_astar_iters = grid_cells.min(5_000_000);

    let mut best_result: Option<RoutingResult> = None;

    for iteration in 0..config.max_iterations {
        // Reset grid to just component obstacles for each iteration.
        let mut iter_grid = GridMap::new(&bounds, grid_step, num_layers);
        iter_grid.paint_obstacles(&obstacles, config.clearance);

        let mut routes = Vec::new();
        let mut all_vias = Vec::new();
        let mut failed = Vec::new();

        // Net ordering: failed-first rip-up on subsequent iterations.
        let net_order: Vec<usize> = if iteration == 0 {
            (0..net_pins.len()).collect()
        } else {
            let prev = best_result.as_ref().unwrap();
            let mut failed_first: Vec<usize> = Vec::new();
            let mut rest: Vec<usize> = Vec::new();
            for i in 0..net_pins.len() {
                if prev.failed.contains(&net_pins[i].0) {
                    failed_first.push(i);
                } else {
                    rest.push(i);
                }
            }
            if iteration % 2 == 0 {
                rest.reverse();
            }
            failed_first.extend(rest);
            failed_first
        };

        for &ni in &net_order {
            let (ref net_name, ref pins) = net_pins[ni];
            if pins.len() < 2 {
                continue;
            }

            // Convert pin positions to grid coordinates.
            // All pins start on layer 0 (F.Cu) — same as visibility-graph router.
            let grid_pins: Vec<(i32, i32, u8)> = pins
                .iter()
                .map(|p| (to_grid(p.x, grid_step), to_grid(p.y, grid_step), 0u8))
                .collect();

            // Route pin pairs sequentially (chain topology).
            let mut net_routed = true;
            let mut full_grid_path: Vec<(i32, i32, u8)> = Vec::new();

            for pair in grid_pins.windows(2) {
                let sources = vec![pair[0]];
                let targets = vec![pair[1]];

                // Allow cells around source and target pins (overrides blocking from
                // obstacle expansion). Pins are at component centers, which are inside
                // the component's obstacle bounding box. We need to allow enough cells
                // to create a path from the pin out of the obstacle.
                iter_grid.clear_allowed();
                // Allow pins to escape their own component obstacle.
                // Radius should be just enough to get outside the footprint,
                // not a huge 5mm hole. Use component clearance + 1 grid cell.
                let escape_radius = ((config.clearance + config.trace_width) / grid_step).ceil() as i32;
                for &(px, py, _pl) in &[pair[0], pair[1]] {
                    for l in 0..num_layers {
                        for dy in -escape_radius..=escape_radius {
                            for dx in -escape_radius..=escape_radius {
                                iter_grid.allow_cell(px + dx, py + dy, l);
                            }
                        }
                    }
                }

                let result = grid_astar(
                    &iter_grid,
                    &sources,
                    &targets,
                    if config.multilayer { via_cost_grid } else { 0 },
                    max_astar_iters,
                );

                iter_grid.clear_allowed();

                match result {
                    Some(astar_result) => {
                        if full_grid_path.is_empty() {
                            full_grid_path.extend_from_slice(&astar_result.path);
                        } else if astar_result.path.len() > 1 {
                            full_grid_path.extend_from_slice(&astar_result.path[1..]);
                        }
                    }
                    None => {
                        net_routed = false;
                        break;
                    }
                }
            }

            if net_routed && full_grid_path.len() >= 2 {
                // Simplify path (merge collinear).
                let simplified = simplify_path(&full_grid_path);

                // Split into per-layer segments.
                let segments = split_grid_path_by_layer(&simplified, grid_step);

                for (layer_str, points) in &segments {
                    if points.len() >= 2 {
                        routes.push(RouteResult {
                            net_name: net_name.clone(),
                            points: points.clone(),
                            layer: layer_str.clone(),
                            width: config.trace_width,
                        });
                    }
                }

                // Paint the full (unsimplified) trace onto the grid for subsequent nets.
                // Use the raw grid path for accurate cell blocking.
                paint_grid_path_onto_grid(
                    &mut iter_grid,
                    &full_grid_path,
                    trace_half_width,
                    grid_step,
                );

                // Extract vias.
                let path_vias =
                    extract_grid_vias(&simplified, grid_step, config.via_diameter, config.via_drill);
                for (vx, vy, from_l, to_l) in &path_vias {
                    // Paint via pad onto grid.
                    iter_grid.paint_via(*vx, *vy, config.via_diameter, config.clearance);

                    all_vias.push(ViaResult {
                        net_name: net_name.clone(),
                        x: *vx,
                        y: *vy,
                        diameter: config.via_diameter,
                        drill: config.via_drill,
                        layers: (layer_name(*from_l), layer_name(*to_l)),
                    });
                }
            } else {
                failed.push(net_name.clone());
            }
        }

        let current_result = RoutingResult {
            routes,
            vias: all_vias,
            failed,
            iterations: iteration + 1,
        };

        let is_best = match &best_result {
            None => true,
            Some(prev) => current_result.failed.len() < prev.failed.len(),
        };
        if is_best {
            best_result = Some(current_result.clone());
        }

        if current_result.failed.is_empty() {
            break;
        }
    }

    best_result.unwrap_or(RoutingResult {
        routes: Vec::new(),
        vias: Vec::new(),
        failed: net_pins.iter().map(|(name, _)| name.clone()).collect(),
        iterations: config.max_iterations,
    })
}

/// Paint a grid path's trace onto the grid map for obstacle tracking.
fn paint_grid_path_onto_grid(
    grid: &mut GridMap,
    path: &[(i32, i32, u8)],
    half_width: f64,
    grid_step: f64,
) {
    // Expand radius in grid cells.
    let expand = (half_width / grid_step).ceil() as i32;

    for pair in path.windows(2) {
        let (gx0, gy0, l0) = pair[0];
        let (gx1, gy1, l1) = pair[1];

        if l0 != l1 {
            // Via transition — don't paint, vias are handled separately.
            continue;
        }

        let layer = l0 as usize;

        // Bresenham-style walk from (gx0,gy0) to (gx1,gy1), painting
        // a square of radius `expand` at each step.
        let dx = (gx1 - gx0).abs();
        let dy = (gy1 - gy0).abs();
        let sx: i32 = if gx0 < gx1 { 1 } else { -1 };
        let sy: i32 = if gy0 < gy1 { 1 } else { -1 };
        let mut err = dx - dy;
        let mut cx = gx0;
        let mut cy = gy0;

        loop {
            // Paint square around (cx, cy).
            for ey in -expand..=expand {
                for ex in -expand..=expand {
                    grid.block_cell(cx + ex, cy + ey, layer);
                }
            }

            if cx == gx1 && cy == gy1 {
                break;
            }

            let e2 = 2 * err;
            if e2 > -dy {
                err -= dy;
                cx += sx;
            }
            if e2 < dx {
                err += dx;
                cy += sy;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Point;
    use crate::obstacles::BoardBounds;

    #[test]
    fn grid_coord_roundtrip() {
        let step = 0.1;
        let x = 42.3;
        let gx = to_grid(x, step);
        let wx = to_world(gx, step);
        assert!((wx - x).abs() < step / 2.0 + 1e-10);
    }

    #[test]
    fn pack_unpack_state() {
        for &(gx, gy, layer) in &[(0, 0, 0u8), (100, 200, 1), (-50, -30, 0), (1200, 920, 1)] {
            let state = GridState::new(gx, gy, layer);
            let key = state.as_key();
            let (ux, uy, ul) = unpack_state(key);
            assert_eq!((ux, uy, ul), (gx, gy, layer), "roundtrip failed for ({gx}, {gy}, {layer})");
        }
    }

    #[test]
    fn grid_map_block_unblock() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let mut grid = GridMap::new(&bounds, 0.1, 2);

        assert!(!grid.is_blocked(50, 50, 0));
        grid.block_cell(50, 50, 0);
        assert!(grid.is_blocked(50, 50, 0));
        assert!(!grid.is_blocked(50, 50, 1)); // other layer unaffected

        // Reference counting.
        grid.block_cell(50, 50, 0);
        grid.unblock_cell(50, 50, 0);
        assert!(grid.is_blocked(50, 50, 0)); // still blocked (count=1)
        grid.unblock_cell(50, 50, 0);
        assert!(!grid.is_blocked(50, 50, 0)); // now unblocked
    }

    #[test]
    fn grid_map_out_of_bounds_blocked() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let grid = GridMap::new(&bounds, 0.1, 1);

        assert!(grid.is_blocked(-1, 50, 0));
        assert!(grid.is_blocked(50, -1, 0));
        assert!(grid.is_blocked(101, 50, 0));
        assert!(grid.is_blocked(50, 101, 0));
    }

    #[test]
    fn simple_astar_straight_line() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let grid = GridMap::new(&bounds, 0.1, 1);

        let sources = vec![(10, 50, 0u8)];
        let targets = vec![(90, 50, 0u8)];

        let result = grid_astar(&grid, &sources, &targets, 0, 1_000_000);
        assert!(result.is_some(), "should find a straight-line path");
        let r = result.unwrap();
        assert_eq!(r.path.first().unwrap(), &(10, 50, 0));
        assert_eq!(r.path.last().unwrap(), &(90, 50, 0));
        // Path should be 81 cells long (10 to 90 inclusive).
        assert_eq!(r.path.len(), 81);
    }

    #[test]
    fn astar_around_obstacle() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let mut grid = GridMap::new(&bounds, 0.1, 1);

        // Block a vertical wall at gx=50, gy=30..70.
        for gy in 30..=70 {
            grid.block_cell(50, gy, 0);
        }

        let sources = vec![(30, 50, 0u8)];
        let targets = vec![(70, 50, 0u8)];

        let result = grid_astar(&grid, &sources, &targets, 0, 1_000_000);
        assert!(result.is_some(), "should find a path around the wall");
        let r = result.unwrap();
        // Path should not pass through any blocked cell.
        for &(gx, gy, layer) in &r.path {
            assert!(!grid.is_blocked(gx, gy, layer as usize), "path passes through blocked cell ({gx}, {gy})");
        }
    }

    #[test]
    fn astar_via_layer_transition() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let mut grid = GridMap::new(&bounds, 0.1, 2);

        // Block a full wall on layer 0 at gx=50.
        for gy in 0..=100 {
            grid.block_cell(50, gy, 0);
        }
        // Layer 1 is clear.

        let sources = vec![(30, 50, 0u8)];
        let targets = vec![(70, 50, 0u8)];

        let via_cost = 5 * ORTHO_COST; // 5 grid steps equivalent.
        let result = grid_astar(&grid, &sources, &targets, via_cost, 1_000_000);
        assert!(result.is_some(), "should find path via layer transition");
        let r = result.unwrap();

        // Path should include a layer change.
        let has_via = r.path.windows(2).any(|w| w[0].2 != w[1].2);
        assert!(has_via, "path should use a via to cross blocked wall");
    }

    #[test]
    #[test]
    fn simplified_path_stays_on_grid() {
        // A staircase path should simplify to keep all direction changes.
        // The simplified path segments should not cross any blocked cells.
        let path = vec![
            (0, 0, 0), (1, 0, 0), (2, 0, 0), // horizontal
            (2, 1, 0), (2, 2, 0),              // vertical
            (3, 3, 0), (4, 4, 0),              // diagonal
        ];
        let simplified = simplify_path(&path);
        // Should keep: start, direction changes, end
        // (0,0) -> (2,0): horizontal run
        // (2,0) -> (2,2): vertical run
        // (2,2) -> (4,4): diagonal run
        assert_eq!(simplified.len(), 4);
        assert_eq!(simplified[0], (0, 0, 0));
        assert_eq!(simplified[1], (2, 0, 0));
        assert_eq!(simplified[2], (2, 2, 0));
        assert_eq!(simplified[3], (4, 4, 0));
    }

    #[test]
    fn simplify_collinear() {
        // Straight horizontal path.
        let path: Vec<(i32, i32, u8)> = (0..10).map(|x| (x, 5, 0)).collect();
        let simplified = simplify_path(&path);
        assert_eq!(simplified.len(), 2, "straight line should simplify to 2 points");
        assert_eq!(simplified[0], (0, 5, 0));
        assert_eq!(simplified[1], (9, 5, 0));
    }

    #[test]
    fn simplify_l_shape() {
        // L-shaped path: right then down.
        let mut path: Vec<(i32, i32, u8)> = (0..5).map(|x| (x, 0, 0)).collect();
        path.extend((1..5).map(|y| (4, y, 0)));
        let simplified = simplify_path(&path);
        assert_eq!(simplified.len(), 3, "L-shape should simplify to 3 points");
        assert_eq!(simplified[0], (0, 0, 0));
        assert_eq!(simplified[1], (4, 0, 0));
        assert_eq!(simplified[2], (4, 4, 0));
    }

    #[test]
    fn simplify_with_layer_change() {
        let path = vec![(0, 0, 0), (1, 0, 0), (1, 0, 1), (2, 0, 1)];
        let simplified = simplify_path(&path);
        // Should keep the layer-change point.
        assert!(simplified.contains(&(1, 0, 0)));
        assert!(simplified.contains(&(1, 0, 1)));
    }

    #[test]
    fn paint_rect_blocks_cells() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let mut grid = GridMap::new(&bounds, 0.1, 1);

        let rect = Rect::new(3.0, 3.0, 2.0, 1.0);
        grid.paint_rect(&rect, 0.3, 0); // 0.3mm clearance

        // Center of the rect should be blocked.
        let gx = to_grid(4.0, 0.1);
        let gy = to_grid(3.5, 0.1);
        assert!(grid.is_blocked(gx, gy, 0), "center of rect should be blocked");

        // Well outside the rect+clearance should be free.
        let gx_far = to_grid(7.0, 0.1);
        assert!(!grid.is_blocked(gx_far, gy, 0), "far from rect should be free");
    }

    #[test]
    fn heuristic_values() {
        // Straight horizontal: 10 cells = 10 * ORTHO_COST
        assert_eq!(heuristic(0, 0, 10, 0), 10 * ORTHO_COST);
        // Diagonal: 5 cells = 5 * DIAG_COST
        assert_eq!(heuristic(0, 0, 5, 5), 5 * DIAG_COST);
        // Mixed: 10 right, 3 down = 3*DIAG + 7*ORTHO
        assert_eq!(heuristic(0, 0, 10, 3), 3 * DIAG_COST + 7 * ORTHO_COST);
    }

    #[test]
    fn split_grid_path_basic() {
        let path = vec![
            (0, 0, 0u8),
            (10, 0, 0),
            (10, 0, 1),  // via
            (20, 0, 1),
        ];
        let segments = split_grid_path_by_layer(&path, 0.1);
        assert_eq!(segments.len(), 2);
        assert_eq!(segments[0].0, "F.Cu");
        assert_eq!(segments[1].0, "B.Cu");
    }

    #[test]
    fn extract_vias_finds_transitions() {
        let path = vec![
            (0, 0, 0u8),
            (10, 0, 0),
            (10, 0, 1),
            (20, 0, 1),
            (20, 0, 0),
            (30, 0, 0),
        ];
        let vias = extract_grid_vias(&path, 0.1, 0.2, 0.1);
        assert_eq!(vias.len(), 2);
        assert_eq!(vias[0].2, 0); // from layer 0
        assert_eq!(vias[0].3, 1); // to layer 1
        assert_eq!(vias[1].2, 1); // from layer 1
        assert_eq!(vias[1].3, 0); // to layer 0
    }
}

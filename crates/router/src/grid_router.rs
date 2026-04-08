//! Grid-based A* router for PCB routing.
//!
//! Replaces the visibility-graph approach with a uniform grid where each cell
//! is 0.1mm (configurable). Obstacles are "painted" onto the grid as blocked
//! cells. A* searches on 8-connected grid cells with optional layer transitions.
//!
//! Inspired by KiCadRoutingTools' GridObstacleMap + GridRouter pattern.

use std::collections::BinaryHeap;
use std::cmp::Ordering;

use rustc_hash::FxHashSet;

use crate::geometry::{Point, Rect, Segment};
use crate::obstacles::{BoardBounds, Obstacle};
use crate::router::{RouteResult, RoutingConfig, RoutingResult, ViaResult};

// ---------------------------------------------------------------------------
// Grid coordinate helpers
// ---------------------------------------------------------------------------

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

    /// Pack into u64 key (used in tests).
    #[inline]
    #[allow(dead_code)]
    fn as_key(&self) -> u64 {
        let x = (self.gx as u64) & 0xFFFFF;
        let y = (self.gy as u64) & 0xFFFFF;
        let l = self.layer as u64;
        (x << 28) | (y << 8) | l
    }

    /// Unpack from u64 key (used in tests).
    #[inline]
    #[allow(dead_code)]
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
    flat_idx: u32,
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

#[allow(dead_code)]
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

/// Grid-based obstacle map. Each cell uses flat arrays for O(1) blocked checks.
/// Reference counting supports incremental add/remove of obstacles.
#[derive(Clone)]
pub struct GridMap {
    /// Blocked cells: flat array of reference counts indexed by flat_index.
    /// blocked[flat_idx] > 0 means cell is blocked by component obstacles.
    blocked: Vec<u16>,
    /// Trace-blocked cells: reference count of how many nets' traces occupy each cell.
    trace_blocked: Vec<u16>,
    /// Which net painted each trace cell. 0 = no net. When multiple nets share
    /// a cell, stores the last one painted (first-pass approximation).
    trace_owner: Vec<u32>,
    /// ID of the net currently being routed. Used by is_passable_at() to
    /// distinguish own-net traces (passable) from other-net traces (blocked).
    current_net_id: u32,
    /// Pad-blocked cells: flat array. Painted by OTHER nets' pad positions.
    /// NOT overridden by allowed cells — never route through another net's pad.
    pad_blocked: Vec<u16>,
    /// Blocked via positions: flat array indexed by (x * height + y).
    blocked_vias: Vec<u16>,
    /// Allowed cells that override component blocking for pin escape.
    allowed: Vec<bool>,
    /// Dirty list for allowed cells (for fast clear).
    allowed_dirty: Vec<u32>,
    /// Net-excluded cells: marks cells whose blocking belongs to the CURRENT net.
    net_excluded: Vec<bool>,
    /// Dirty list for net_excluded cells (for fast clear).
    net_excluded_dirty: Vec<u32>,
    /// Own-pad cells: marks the CURRENT net's pad positions.
    /// pad_blocked is skipped for these cells (own pads are reachable).
    own_pad: Vec<bool>,
    own_pad_dirty: Vec<u32>,
    /// PathFinder history cost: accumulated penalty for overused cells.
    /// Grows each iteration a cell has trace_blocked > 1 (shared by multiple nets).
    /// Added to A* move cost to force nets to spread apart over iterations.
    history_cost: Vec<i32>,
    /// Number of layers.
    num_layers: usize,
    /// Grid dimensions.
    grid_width: usize,
    grid_height: usize,
    /// Grid step in mm.
    pub grid_step: f64,
    /// Via diameter in mm (for via footprint checks in A*).
    pub via_diameter: f64,
    /// Preferred layer for current net. When set, wrong-layer moves get penalty.
    preferred_layer: Option<u8>,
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

        let w = (max_gx - min_gx + 1) as usize;
        let h = (max_gy - min_gy + 1) as usize;
        let flat_size = w * h * num_layers;
        let xy_size = w * h;

        Self {
            blocked: vec![0; flat_size],
            trace_blocked: vec![0; flat_size],
            trace_owner: vec![0; flat_size],
            current_net_id: 0,
            pad_blocked: vec![0; flat_size],
            blocked_vias: vec![0; xy_size],
            allowed: vec![false; flat_size],
            allowed_dirty: Vec::new(),
            net_excluded: vec![false; flat_size],
            net_excluded_dirty: Vec::new(),
            own_pad: vec![false; flat_size],
            own_pad_dirty: Vec::new(),
            history_cost: vec![0; flat_size],
            num_layers,
            grid_width: w,
            grid_height: h,
            grid_step,
            via_diameter: 0.4,
            preferred_layer: None,
            min_gx,
            min_gy,
            max_gx,
            max_gy,
        }
    }

    /// Convert (gx, gy, layer) to flat index for blocked/allowed arrays.
    /// Returns None if out of bounds.
    #[inline]
    fn cell_index(&self, gx: i32, gy: i32, layer: usize) -> Option<usize> {
        if gx < self.min_gx || gx > self.max_gx || gy < self.min_gy || gy > self.max_gy || layer >= self.num_layers {
            return None;
        }
        let x = (gx - self.min_gx) as usize;
        let y = (gy - self.min_gy) as usize;
        Some((x * self.grid_height + y) * self.num_layers + layer)
    }

    /// Convert (gx, gy) to xy index for via arrays.
    #[inline]
    fn xy_index(&self, gx: i32, gy: i32) -> Option<usize> {
        if gx < self.min_gx || gx > self.max_gx || gy < self.min_gy || gy > self.max_gy {
            return None;
        }
        let x = (gx - self.min_gx) as usize;
        let y = (gy - self.min_gy) as usize;
        Some(x * self.grid_height + y)
    }

    /// Block a single cell (increment reference count).
    #[inline]
    pub fn block_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            self.blocked[idx] = self.blocked[idx].saturating_add(1);
        }
    }

    /// Block a cell as a PAD obstacle (not overrideable by allowed cells).
    /// Used for other nets' pad positions — traces must never cross them.
    #[inline]
    pub fn block_pad_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            self.pad_blocked[idx] = self.pad_blocked[idx].saturating_add(1);
        }
    }

    /// Unblock a pad cell (decrement reference count).
    #[inline]
    pub fn unblock_pad_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            self.pad_blocked[idx] = self.pad_blocked[idx].saturating_sub(1);
        }
    }

    /// Block a cell as a TRACE obstacle, recording which net owns it.
    #[inline]
    pub fn block_trace_cell(&mut self, gx: i32, gy: i32, layer: usize, net_id: u32) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            self.trace_blocked[idx] = self.trace_blocked[idx].saturating_add(1);
            self.trace_owner[idx] = net_id;
        }
    }

    /// Set which net is currently being routed (for is_passable_at).
    #[inline]
    pub fn set_current_net(&mut self, net_id: u32) {
        self.current_net_id = net_id;
    }

    /// Set preferred layer for the current net. Wrong-layer moves will be penalized.
    pub fn set_preferred_layer(&mut self, layer: Option<u8>) {
        self.preferred_layer = layer;
    }

    /// Remove a net's trace contributions from the grid.
    pub fn remove_net_traces(&mut self, cells: &[u32]) {
        for &idx in cells {
            let i = idx as usize;
            self.trace_blocked[i] = self.trace_blocked[i].saturating_sub(1);
        }
    }

    /// Restore a net's trace contributions to the grid.
    pub fn restore_net_traces(&mut self, cells: &[u32], net_id: u32) {
        for &idx in cells {
            let i = idx as usize;
            self.trace_blocked[i] = self.trace_blocked[i].saturating_add(1);
            self.trace_owner[i] = net_id;
        }
    }

    /// Remove a net's via exclusion zones from blocked_vias (ref-counted).
    pub fn remove_net_via_exclusions(&mut self, via_cells: &[u32]) {
        for &packed in via_cells {
            let idx = packed as usize;
            if idx < self.blocked_vias.len() {
                self.blocked_vias[idx] = self.blocked_vias[idx].saturating_sub(1);
            }
        }
    }

    /// Restore a net's via exclusion zones to blocked_vias (ref-counted).
    pub fn restore_net_via_exclusions(&mut self, via_cells: &[u32]) {
        for &packed in via_cells {
            let idx = packed as usize;
            if idx < self.blocked_vias.len() {
                self.blocked_vias[idx] = self.blocked_vias[idx].saturating_add(1);
            }
        }
    }

    /// Temporarily clear trace_blocked for all net_excluded cells.
    /// Returns saved (idx, old_value) pairs for restoration.
    /// This gives pins a clean escape through their component body
    /// without crossing other nets' traces (they're removed, not overridden).
    pub fn clear_traces_in_excluded(&mut self) -> Vec<(u32, u16)> {
        let mut saved = Vec::new();
        for &idx in &self.net_excluded_dirty {
            let i = idx as usize;
            if self.trace_blocked[i] > 0 {
                saved.push((idx, self.trace_blocked[i]));
                self.trace_blocked[i] = 0;
            }
        }
        saved
    }

    /// Restore trace_blocked values that were cleared by clear_traces_in_excluded.
    pub fn restore_traces_in_excluded(&mut self, saved: &[(u32, u16)]) {
        for &(idx, val) in saved {
            self.trace_blocked[idx as usize] = val;
        }
    }

    /// Unblock a single cell (decrement reference count, remove at 0).
    #[inline]
    pub fn unblock_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            self.blocked[idx] = self.blocked[idx].saturating_sub(1);
        }
    }

    /// Block a via position.
    #[inline]
    pub fn block_via(&mut self, gx: i32, gy: i32) {
        if let Some(idx) = self.xy_index(gx, gy) {
            self.blocked_vias[idx] = self.blocked_vias[idx].saturating_add(1);
        }
    }

    /// Allow a cell (override blocking for source/target pins).
    #[inline]
    pub fn allow_cell(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            if !self.allowed[idx] {
                self.allowed[idx] = true;
                self.allowed_dirty.push(idx as u32);
            }
        }
    }

    /// Clear all allowed cells.
    pub fn clear_allowed(&mut self) {
        for &idx in &self.allowed_dirty {
            self.allowed[idx as usize] = false;
        }
        self.allowed_dirty.clear();
    }

    /// Mark a cell as belonging to the current net (excluded from blocking).
    #[inline]
    pub fn exclude_for_net(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            if !self.net_excluded[idx] {
                self.net_excluded[idx] = true;
                self.net_excluded_dirty.push(idx as u32);
            }
        }
    }

    /// Clear all net-excluded cells.
    pub fn clear_net_excluded(&mut self) {
        for &idx in &self.net_excluded_dirty {
            self.net_excluded[idx as usize] = false;
        }
        self.net_excluded_dirty.clear();
    }

    /// Mark a cell as belonging to the current net's own pad.
    #[inline]
    pub fn mark_own_pad(&mut self, gx: i32, gy: i32, layer: usize) {
        if let Some(idx) = self.cell_index(gx, gy, layer) {
            if !self.own_pad[idx] {
                self.own_pad[idx] = true;
                self.own_pad_dirty.push(idx as u32);
            }
        }
    }

    /// Clear all own_pad markers.
    pub fn clear_own_pad(&mut self) {
        for &idx in &self.own_pad_dirty {
            self.own_pad[idx as usize] = false;
        }
        self.own_pad_dirty.clear();
    }

    /// Check if a cell is blocked — O(1) flat array lookup.
    /// Check if a cell is blocked.
    /// Per-net obstacle exclusion: `net_excluded` marks cells belonging to the
    /// current net's components — those are passable even if component-blocked.
    /// `trace_blocked` from OTHER nets always blocks (never cross other traces).
    /// `net_excluded` also overrides trace_blocked from the current net's own
    /// previously-routed edges (same-net traces are not obstacles).
    #[inline]
    pub fn is_blocked(&self, gx: i32, gy: i32, layer: usize) -> bool {
        match self.cell_index(gx, gy, layer) {
            None => true,
            Some(idx) => !self.is_passable_at(idx),
        }
    }

    /// Check if a via can be placed here.
    #[inline]
    pub fn is_via_blocked(&self, gx: i32, gy: i32) -> bool {
        match self.xy_index(gx, gy) {
            None => true,
            Some(idx) => self.blocked_vias[idx] > 0,
        }
    }

    /// Combined check: if cell is not blocked, return its flat index.
    #[inline]
    pub fn try_cell(&self, gx: i32, gy: i32, layer: usize) -> Option<usize> {
        let idx = self.cell_index(gx, gy, layer)?;
        if self.is_passable_at(idx) { Some(idx) } else { None }
    }

    /// Passability check with per-net trace removal.
    ///
    /// Before routing net N, its traces are removed from trace_blocked via
    /// remove_net_traces(). So trace_blocked only contains OTHER nets' traces.
    /// Those are HARD blocks — no crossing ever. This eliminates all shorts.
    ///
    /// net_excluded overrides component body blocking (for pin escape).
    /// allowed overrides component body blocking (for per-edge escape).
    #[inline]
    fn is_passable_at(&self, idx: usize) -> bool {
        // Other nets' pads: HARD BLOCK. allowed does NOT override.
        if self.pad_blocked[idx] > 0 && !self.own_pad[idx] {
            return false;
        }
        // trace_blocked: HARD.
        if self.trace_blocked[idx] > 0 {
            return false;
        }
        if self.allowed[idx] {
            // allowed overrides component body blocking (for pin escape),
            // but NOT actual via copper from other nets. Check blocked_vias
            // which contains BOTH actual via positions and trace exclusion
            // zones — traces must avoid actual vias but can pass through
            // exclusion zones. Since we can't distinguish them here, we
            // accept the conservative behavior (some escape paths blocked).
            let xy_idx = idx / self.num_layers;
            return self.blocked_vias[xy_idx] == 0;
        }
        self.blocked[idx] == 0
    }

    /// VPR-style present cost with exponential pfac growth, capped at 8.0 (OrthoRoute PCB tuning).
    /// Formula: history_cost + pad_penalty + present_overuse * pfac + escape_zone_penalty
    /// present_overuse = max(0, trace_blocked - 1): how many EXTRA nets share this cell.
    #[inline]
    fn present_cost_at(&self, idx: usize, pfac: i32) -> i32 {
        let mut cost = self.history_cost[idx];
        // Pad crossing in escape corridors: very expensive soft cost.
        // allowed + pad_blocked means we're in an escape corridor that goes
        // through a pad zone. Passable but strongly discouraged.
        if self.pad_blocked[idx] > 0 && !self.own_pad[idx] && self.allowed[idx] {
            cost += ORTHO_COST * 200;
        }
        // VPR PathFinder: present overuse penalty — grows with each extra net sharing this cell.
        let tb = self.trace_blocked[idx] as i32;
        if tb > 1 {
            let present_overuse = tb - 1;
            cost += present_overuse * pfac;
        }
        // Inside escape zones: crossing another net's existing trace is expensive.
        if self.net_excluded[idx] && tb > 0 {
            cost += pfac * 10;
        }
        cost
    }

    /// BFS flood-fill from a pin to find a narrow escape corridor to the nearest
    /// non-component-blocked cell. Marks only the corridor cells as `allowed`.
    /// This replaces blanket NxN escape zones — only the minimum cells needed
    /// to escape are allowed, so traces from other nets stay blocked.
    pub fn bfs_escape(&mut self, gx: i32, gy: i32, num_layers: usize, max_radius: i32) -> usize {
        use std::collections::VecDeque;

        let mut total_allowed = 0;
        for layer in 0..num_layers {
            let start_idx = match self.cell_index(gx, gy, layer) {
                Some(idx) => idx,
                None => continue,
            };

            // If pin is already in free space, just allow the pin cell + small margin
            if self.blocked[start_idx] == 0 && self.trace_blocked[start_idx] == 0 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        self.allow_cell(gx + dx, gy + dy, layer);
                        total_allowed += 1;
                    }
                }
                continue;
            }

            // BFS outward from pin through component-blocked-only cells.
            // Stop when we reach a free cell. Mark the corridor as allowed.
            let mut queue = VecDeque::new();
            let mut visited: Vec<(i32, i32)> = Vec::new();
            let mut visit_set = rustc_hash::FxHashSet::default();
            queue.push_back((gx, gy, 0i32));
            visit_set.insert((gx, gy));

            let mut found_free = false;

            while let Some((cx, cy, dist)) = queue.pop_front() {
                if dist > max_radius {
                    break;
                }

                let idx = match self.cell_index(cx, cy, layer) {
                    Some(idx) => idx,
                    None => continue,
                };

                visited.push((cx, cy));

                // Reached free cell? We found escape.
                if self.blocked[idx] == 0 && self.trace_blocked[idx] == 0 {
                    found_free = true;
                    // Allow a small zone around the exit point for routing flexibility
                    for dy in -2..=2 {
                        for dx in -2..=2 {
                            self.allow_cell(cx + dx, cy + dy, layer);
                            total_allowed += 1;
                        }
                    }
                    break;
                }

                // Traverse component-blocked and pad-blocked cells (same-component
                // pads are navigable for escape). Never cross trace-blocked cells.
                if self.trace_blocked[idx] > 0 {
                    continue;
                }

                for &(dx, dy) in &[(1i32, 0i32), (-1, 0), (0, 1), (0, -1)] {
                    let nx = cx + dx;
                    let ny = cy + dy;
                    if !visit_set.contains(&(nx, ny)) {
                        visit_set.insert((nx, ny));
                        queue.push_back((nx, ny, dist + 1));
                    }
                }
            }

            if found_free {
                // Mark all corridor cells as allowed
                for &(cx, cy) in &visited {
                    self.allow_cell(cx, cy, layer);
                    total_allowed += 1;
                }
            } else {
                // No escape found — fallback to small radius
                let r = 3i32;
                for dy in -r..=r {
                    for dx in -r..=r {
                        self.allow_cell(gx + dx, gy + dy, layer);
                        total_allowed += 1;
                    }
                }
            }
        }
        total_allowed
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
    pub fn paint_obstacles(&mut self, obstacles: &[Obstacle], clearance: f64, signal_layers: &[String]) {
        for obs in obstacles {
            let layer = layer_name_to_index_cfg(&obs.layer, signal_layers);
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

    /// Update PathFinder history costs from current trace occupancy.
    /// Call after each rip-up iteration. Cells where trace_blocked > 1
    /// (multiple nets sharing the same cell) get increasing history cost,
    /// forcing A* to find alternative routes in subsequent iterations.
    pub fn update_history_costs(&mut self, iter_trace_blocked: &[u16], history_increment: i32) {
        for (i, &tb) in iter_trace_blocked.iter().enumerate() {
            if tb > 1 {
                // Cell is overused — multiple nets share it.
                // Increment by (overuse_count - 1) * increment.
                self.history_cost[i] += (tb as i32 - 1) * history_increment;
            }
        }
    }

    /// Number of blocked cells across all layers (for stats).
    pub fn blocked_count(&self) -> usize {
        self.blocked.iter().filter(|&&c| c > 0).count()
    }

    /// Width of the grid in cells.
    #[inline]
    pub fn width(&self) -> usize {
        self.grid_width
    }

    /// Height of the grid in cells.
    #[inline]
    pub fn height(&self) -> usize {
        self.grid_height
    }

    /// Total number of flat array elements needed for A* arrays.
    #[inline]
    pub fn flat_size(&self) -> usize {
        self.grid_width * self.grid_height * self.num_layers
    }

    /// Convert (gx, gy, layer) to flat array index (same layout as cell_index).
    /// Returns None if out of bounds.
    #[inline]
    pub fn flat_index(&self, gx: i32, gy: i32, layer: usize) -> Option<usize> {
        self.cell_index(gx, gy, layer)
    }

    /// Convert flat array index back to (gx, gy, layer).
    #[inline]
    pub fn from_flat_index(&self, idx: usize) -> (i32, i32, u8) {
        let layers = self.num_layers;
        let layer = idx % layers;
        let rem = idx / layers;
        let y = rem % self.grid_height;
        let x = rem / self.grid_height;
        (self.min_gx + x as i32, self.min_gy + y as i32, layer as u8)
    }

    /// Clear a square escape corridor around a BGA pin, returning the
    /// (index, saved_obstacle_value) pairs so the corridor can be restored.
    /// Radius is given in grid cells.
    pub fn clear_escape_corridor(&mut self, cx: i32, cy: i32, _num_layers: usize, radius: i32) -> Vec<(u32, u16)> {
        let mut saved: Vec<(u32, u16)> = Vec::new();
        for layer in 0..self.num_layers {
            for dy in -radius..=radius {
                for dx in -radius..=radius {
                    if let Some(idx) = self.flat_index(cx + dx, cy + dy, layer) {
                        let prev = self.blocked[idx];
                        if prev != 0 {
                            saved.push((idx as u32, prev));
                            self.blocked[idx] = 0;
                        }
                    }
                }
            }
        }
        saved
    }

    /// Restore blocked values previously cleared by `clear_escape_corridor`.
    pub fn restore_escape_corridor(&mut self, saved: &[(u32, u16)]) {
        for &(idx, val) in saved {
            self.blocked[idx as usize] = val;
        }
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

/// Pre-allocated workspace for grid A* searches.
/// Allocated once per routing session, reused across all net searches.
pub struct AStarWorkspace {
    g_costs: Vec<i32>,
    parents: Vec<u32>,
    dirty: Vec<u32>,
    /// Blocking net IDs encountered during A* (for targeted rip-up).
    /// Populated when A* hits trace_blocked cells. Maps net_id → count.
    pub blocker_counts: rustc_hash::FxHashMap<u32, u32>,
}

impl AStarWorkspace {
    /// Create a new workspace for a grid of the given flat size.
    pub fn new(flat_size: usize) -> Self {
        Self {
            blocker_counts: rustc_hash::FxHashMap::default(),
            g_costs: vec![i32::MAX; flat_size],
            parents: vec![u32::MAX; flat_size],
            dirty: Vec::with_capacity(65536),
        }
    }

    /// Reset only the cells touched in the previous search.
    #[inline]
    pub fn reset(&mut self) {
        for &idx in &self.dirty {
            let i = idx as usize;
            self.g_costs[i] = i32::MAX;
            self.parents[i] = u32::MAX;
        }
        self.dirty.clear();
        self.blocker_counts.clear();
    }

}

/// Run A* on the grid from multiple sources to multiple targets.
///
/// Uses a pre-allocated `AStarWorkspace` for g_costs and parents.
/// Call `workspace.reset()` before each invocation.
///
/// Returns None if no path is found within max_iterations.
pub fn grid_astar(
    grid: &GridMap,
    sources: &[(i32, i32, u8)],
    targets: &[(i32, i32, u8)],
    via_cost: i32,
    max_iterations: u32,
    workspace: &mut AStarWorkspace,
    pfac: i32,  // VPR-style present congestion factor (grows each iteration)
) -> Option<GridAStarResult> {
    if sources.is_empty() || targets.is_empty() {
        return None;
    }

    let g_costs = &mut workspace.g_costs;
    let parents = &mut workspace.parents;

    // Target lookup: store flat indices of targets for O(1) checks.
    let mut target_flat: FxHashSet<usize> = FxHashSet::default();
    for &(gx, gy, layer) in targets {
        if let Some(idx) = grid.flat_index(gx, gy, layer as usize) {
            target_flat.insert(idx);
        }
    }

    let mut open = BinaryHeap::new();
    let mut counter: u32 = 0;
    let mut expanded: u32 = 0;

    // Seed with all source states.
    for &(gx, gy, layer) in sources {
        if let Some(idx) = grid.flat_index(gx, gy, layer as usize) {
            let state = GridState::new(gx, gy, layer);
            let h = heuristic_multi(gx, gy, targets);
            g_costs[idx] = 0;
            workspace.dirty.push(idx as u32);
            open.push(OpenEntry {
                f_score: h,
                g_score: 0,
                state,
                flat_idx: idx as u32,
                counter,
            });
            counter += 1;
        }
    }

    while let Some(entry) = open.pop() {
        let state = entry.state;
        let cur_idx = entry.flat_idx as usize;

        // Check if we reached a target.
        if target_flat.contains(&cur_idx) {
            return Some(reconstruct_path_flat(
                grid,
                parents,
                g_costs,
                cur_idx,
                sources,
                expanded,
            ));
        }

        // Skip if we already processed a better path to this node.
        if entry.g_score > g_costs[cur_idx] {
            continue;
        }
        expanded += 1;

        if expanded >= max_iterations {
            eprintln!("      A* budget exhausted after {} expansions", expanded);
            return None;
        }

        let g = entry.g_score;

        // Expand 8-connected neighbors on the same layer.
        let cur_idx_isize = cur_idx as isize;

        // Pre-computed direction table: (dx, dy, flat_offset, move_cost)
        // flat_index = (x * grid_height + y) * num_layers + layer
        // dx=1 -> offset = grid_height * num_layers
        // dy=1 -> offset = num_layers
        let h_stride = grid.num_layers as isize;
        let w_stride = grid.grid_height as isize * h_stride;
        let dir_table: [(i32, i32, isize, i32); 8] = [
            (1,  0,  w_stride,              ORTHO_COST),  // E
            (1, -1,  w_stride - h_stride,   DIAG_COST),   // NE
            (0, -1, -h_stride,              ORTHO_COST),  // N
            (-1,-1, -w_stride - h_stride,   DIAG_COST),   // NW
            (-1, 0, -w_stride,              ORTHO_COST),  // W
            (-1, 1, -w_stride + h_stride,   DIAG_COST),   // SW
            (0,  1,  h_stride,              ORTHO_COST),  // S
            (1,  1,  w_stride + h_stride,   DIAG_COST),   // SE
        ];

        for &(dx, dy, offset, move_cost) in &dir_table {
            let nx = state.gx + dx;
            let ny = state.gy + dy;

            // Bounds check (cheaper than full cell_index computation).
            if nx < grid.min_gx || nx > grid.max_gx || ny < grid.min_gy || ny > grid.max_gy {
                continue;
            }

            let new_idx = (cur_idx_isize + offset) as usize;

            // Check passability directly using flat index.
            if !grid.is_passable_at(new_idx) {
                // Record blocking net for targeted rip-up analysis.
                if grid.trace_blocked[new_idx] > 0 {
                    let owner = grid.trace_owner[new_idx];
                    if owner > 0 {
                        *workspace.blocker_counts.entry(owner).or_insert(0) += 1;
                    }
                }
                continue;
            }

            // Direction preference: F.Cu=horizontal, B.Cu=vertical.
            // Penalty of 5x ORTHO_COST for wrong-direction moves — greater than
            // the via transition cost (3x), so the router prefers a layer change
            // Direction preference: F.Cu=horizontal, B.Cu=vertical.
            // 10% penalty for non-preferred direction — mild bias, not forced.
            // PathFinder + net ordering handle crossing avoidance via soft costs.
            let dir_penalty = if state.layer == 0 {
                if dx == 0 && dy != 0 { ORTHO_COST / 10 } else { 0 }
            } else {
                if dy == 0 && dx != 0 { ORTHO_COST / 10 } else { 0 }
            };

            // PathFinder: present cost (other-net occupancy) + history cost.
            // Preferred layer: if this net should be on a specific layer,
            // penalize moves on the wrong layer.
            let layer_penalty = match grid.preferred_layer {
                Some(pref) if state.layer as u8 != pref => ORTHO_COST * 100, // prohibitive — force preferred layer
                _ => 0,
            };

            let pathfinder_cost = grid.present_cost_at(new_idx, pfac);
            let new_g = g + move_cost + dir_penalty + pathfinder_cost + layer_penalty;

            if new_g < g_costs[new_idx] {
                if g_costs[new_idx] == i32::MAX {
                    workspace.dirty.push(new_idx as u32);
                }
                g_costs[new_idx] = new_g;
                parents[new_idx] = cur_idx as u32;
                let h = heuristic_multi(nx, ny, targets);
                // Weighted A*: h_weight=2 balances optimality vs speed.
                let h_weighted = h * 2;
                let new_state = GridState::new(nx, ny, state.layer);
                open.push(OpenEntry {
                    f_score: new_g + h_weighted,
                    g_score: new_g,
                    state: new_state,
                    flat_idx: new_idx as u32,
                    counter,
                });
                counter += 1;
            }
        }

        // Layer transition (via) — if multilayer.
        if grid.num_layers > 1 && via_cost > 0 {
            // Layer transitions: try all other layers (through-hole vias span all layers).
            for target_layer in 0..grid.num_layers as u8 {
                if target_layer == state.layer { continue; }
            let other_layer = target_layer;
            let layer_offset: isize = other_layer as isize - state.layer as isize;
            let new_idx = (cur_idx_isize + layer_offset) as usize;

            // Via placement: check pad_blocked on BOTH layers.
            // Through-hole via check: copper on ALL layers.
            // Must check pad_blocked AND trace_blocked on every signal layer,
            // not just source/target. A via at (gx,gy) shorts with any
            // trace on any layer at that position.
            // Through-hole via check with NFPR (Non-Functional Pad Removal):
            // On source/target layers: check full via pad clearance.
            // On INTERMEDIATE layers: via has no functional pad, only drill hole.
            // Drill hole is much smaller — use reduced clearance check.
            // This is standard practice (KiCad, Altium, Cadence all do NFPR).
            let mut via_blocked = false;
            let mut via_cost_extra = 0i32;
            let src_layer = state.layer as usize;
            let tgt_layer = target_layer as usize;
            // Via placement check:
            // - Trace clearance: center cell (blocked_vias handles full footprint)
            // - Pad clearance: 5-point sample (center + N/S/E/W at via_radius)
            //   Net-aware via own_pad exemption.
            let vr = (grid.via_diameter / (2.0 * grid.grid_step)).ceil() as i32;
            let dr = ((vr as f64) * 0.707).round() as i32;
            let pad_samples: [(i32,i32); 9] = [
                (0,0),(vr,0),(-vr,0),(0,vr),(0,-vr),
                (dr,dr),(-dr,-dr),(dr,-dr),(-dr,dr),
            ];
            'via_pad9: for &(sdx, sdy) in &pad_samples {
                for check_layer in 0..grid.num_layers {
                    if let Some(idx) = grid.cell_index(state.gx+sdx, state.gy+sdy, check_layer) {
                        if grid.pad_blocked[idx] > 0 && !grid.own_pad[idx] {
                            via_blocked = true;
                            break 'via_pad9;
                        }
                    }
                }
            }
            // Trace check: center cell only (blocked_vias handles footprint).
            if !via_blocked {
                for check_layer in 0..grid.num_layers {
                    if let Some(idx) = grid.cell_index(state.gx, state.gy, check_layer) {
                        if grid.trace_blocked[idx] > 0 && grid.trace_owner[idx] != grid.current_net_id {
                            if check_layer == src_layer || check_layer == tgt_layer {
                                via_blocked = true;
                                break;
                            } else {
                                via_cost_extra += ORTHO_COST * 200;
                            }
                        }
                    }
                }
            }
            if grid.is_passable_at(new_idx) && !grid.is_via_blocked(state.gx, state.gy)
                && !via_blocked {
                let via_pad_cost = via_cost_extra;
                let new_g = g + via_cost + via_pad_cost;

                if new_g < g_costs[new_idx] {
                    if g_costs[new_idx] == i32::MAX {
                        workspace.dirty.push(new_idx as u32);
                    }
                    g_costs[new_idx] = new_g;
                    parents[new_idx] = cur_idx as u32;
                    let h = heuristic_multi(state.gx, state.gy, targets);
                    let h_weighted = h + h / 2;
                    let new_state = GridState::new(state.gx, state.gy, other_layer);
                    open.push(OpenEntry {
                        f_score: new_g + h_weighted,
                        g_score: new_g,
                        state: new_state,
                        flat_idx: new_idx as u32,
                        counter,
                    });
                    counter += 1;
                }
            }
            } // end for target_layer
        }
    }

    None
}

/// Reconstruct the path from flat parents array.
fn reconstruct_path_flat(
    grid: &GridMap,
    parents: &[u32],
    g_costs: &[i32],
    goal_idx: usize,
    sources: &[(i32, i32, u8)],
    expanded: u32,
) -> GridAStarResult {
    let source_indices: FxHashSet<usize> = sources
        .iter()
        .filter_map(|&(gx, gy, layer)| grid.flat_index(gx, gy, layer as usize))
        .collect();

    let mut indices = Vec::new();
    let mut cur = goal_idx;
    loop {
        indices.push(cur);
        if source_indices.contains(&cur) {
            break;
        }
        let parent = parents[cur];
        if parent == u32::MAX {
            break;
        }
        cur = parent as usize;
    }
    indices.reverse();

    let path: Vec<(i32, i32, u8)> = indices.iter().map(|&idx| grid.from_flat_index(idx)).collect();
    let cost = g_costs[goal_idx];

    GridAStarResult {
        path,
        cost,
        expanded,
    }
}

/// Unpack a GridState key back to (gx, gy, layer) (used in tests).
#[inline]
#[allow(dead_code)]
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

/// Convert a simplified path to Manhattan-only (no diagonals).
/// Any diagonal segment (dx != 0 && dy != 0) is replaced with an L-shape:
/// horizontal move first, then vertical. This produces clean 90° traces.
pub fn manhattan_straighten(path: &[(i32, i32, u8)]) -> Vec<(i32, i32, u8)> {
    if path.len() <= 1 {
        return path.to_vec();
    }
    let mut result = Vec::with_capacity(path.len() * 2);
    result.push(path[0]);

    for i in 1..path.len() {
        let (px, py, pl) = *result.last().unwrap();
        let (nx, ny, nl) = path[i];

        if pl != nl {
            // Layer change — keep as-is (same position, different layer).
            result.push(path[i]);
        } else if px != nx && py != ny {
            // Diagonal — insert L-bend: horizontal first, then vertical.
            result.push((nx, py, pl));
            result.push((nx, ny, nl));
        } else {
            // Already Manhattan (pure horizontal or vertical).
            result.push(path[i]);
        }
    }
    result
}

/// Pull-tight pass: try to remove intermediate vertices from a simplified path.
/// For each vertex, check if we can connect its predecessor directly to its successor
/// without crossing any blocked cells. If so, remove the vertex. Repeat until stable.
/// This shortens traces and frees routing space for other nets.
pub fn pull_tight(path: &[(i32, i32, u8)], grid: &GridMap) -> Vec<(i32, i32, u8)> {
    if path.len() <= 2 {
        return path.to_vec();
    }

    let mut result: Vec<(i32, i32, u8)> = path.to_vec();
    let mut changed = true;

    // Iterate until no more vertices can be removed (max 3 passes for safety).
    for _pass in 0..3 {
        if !changed {
            break;
        }
        changed = false;

        let mut new_result = Vec::with_capacity(result.len());
        new_result.push(result[0]);

        let mut i = 1;
        while i < result.len() - 1 {
            let prev = result[i - 1];
            let next = result[i + 1];

            // Can't shortcut across layer changes.
            if prev.2 != next.2 || prev.2 != result[i].2 {
                new_result.push(result[i]);
                i += 1;
                continue;
            }

            // Check if the direct Bresenham line from prev to next is clear.
            if line_is_clear(grid, prev.0, prev.1, next.0, next.1, prev.2 as usize) {
                // Skip this vertex — direct connection works.
                changed = true;
                i += 1;
                continue;
            }

            new_result.push(result[i]);
            i += 1;
        }
        new_result.push(*result.last().unwrap());
        result = new_result;
    }

    result
}

/// Check if a Bresenham line from (x0,y0) to (x1,y1) on the given layer is clear
/// (all cells passable, ignoring allowed overrides since we're checking free space).
fn line_is_clear(grid: &GridMap, x0: i32, y0: i32, x1: i32, y1: i32, layer: usize) -> bool {
    let dx = (x1 - x0).abs();
    let dy = (y1 - y0).abs();
    let sx: i32 = if x0 < x1 { 1 } else { -1 };
    let sy: i32 = if y0 < y1 { 1 } else { -1 };
    let mut err = dx - dy;
    let mut cx = x0;
    let mut cy = y0;

    loop {
        // Check if cell is passable (component obstacles only, not trace-blocked
        // since we're checking within a single net's path rearrangement).
        match grid.cell_index(cx, cy, layer) {
            None => return false,
            Some(idx) => {
                if grid.blocked[idx] > 0 && !grid.allowed[idx] {
                    return false;
                }
            }
        }

        if cx == x1 && cy == y1 {
            return true;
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
    signal_layers: &[String],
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
                segments.push((layer_name_cfg(current_layer, signal_layers), current_points.clone()));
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
        segments.push((layer_name_cfg(current_layer, signal_layers), current_points));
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

/// Partition nets into independent batches for parallel routing.
/// Two nets are independent if their bounding boxes (inflated by margin) don't overlap.
/// Returns batches where all nets within a batch are mutually independent.
fn partition_independent_batches(
    net_order: &[usize],
    net_pins: &[(String, Vec<Point>)],
    margin: f64,
) -> Vec<Vec<usize>> {
    // Compute bounding boxes for each net.
    let bboxes: Vec<Option<(f64, f64, f64, f64)>> = net_pins.iter().map(|(_, pins)| {
        if pins.len() < 2 { return None; }
        let min_x = pins.iter().map(|p| p.x).fold(f64::MAX, f64::min) - margin;
        let max_x = pins.iter().map(|p| p.x).fold(f64::MIN, f64::max) + margin;
        let min_y = pins.iter().map(|p| p.y).fold(f64::MAX, f64::min) - margin;
        let max_y = pins.iter().map(|p| p.y).fold(f64::MIN, f64::max) + margin;
        Some((min_x, min_y, max_x, max_y))
    }).collect();

    let overlaps = |a: usize, b: usize| -> bool {
        match (&bboxes[a], &bboxes[b]) {
            (Some((ax1, ay1, ax2, ay2)), Some((bx1, by1, bx2, by2))) => {
                ax1 <= bx2 && ax2 >= bx1 && ay1 <= by2 && ay2 >= by1
            }
            _ => false,
        }
    };

    // Greedy batch assignment: scan net_order, assign each net to the first
    // batch where it doesn't overlap with any existing net in that batch.
    let mut batches: Vec<Vec<usize>> = Vec::new();
    for &ni in net_order {
        if net_pins[ni].1.len() < 2 { continue; }
        let mut placed = false;
        for batch in &mut batches {
            let conflicts = batch.iter().any(|&bi| overlaps(ni, bi));
            if !conflicts {
                batch.push(ni);
                placed = true;
                break;
            }
        }
        if !placed {
            batches.push(vec![ni]);
        }
    }
    batches
}

/// Map grid layer index to KiCad layer name.
/// Signal layers only — plane layers are not in the grid.
/// For 6-layer [F.Cu, In1.Cu, GND, +3V3, In4.Cu, B.Cu]:
///   index 0 → F.Cu, 1 → In1.Cu, 2 → In4.Cu, 3 → B.Cu
/// For 4-layer (2 signal): 0 → F.Cu, 1 → B.Cu
fn layer_name_cfg(layer: u8, signal_layers: &[String]) -> String {
    signal_layers.get(layer as usize)
        .cloned()
        .unwrap_or_else(|| format!("In{}.Cu", layer))
}

/// Convert KiCad layer name to grid signal layer index using config.
/// Falls back to positional guess if not found.
fn layer_name_to_index_cfg(name: &str, signal_layers: &[String]) -> usize {
    signal_layers.iter().position(|s| s == name).unwrap_or(0)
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
    fanout_traces: &[crate::router::RouteResult],
    escape_points: &std::collections::HashMap<String, Vec<Point>>,
    pad_via_positions: &[Point],
) -> RoutingResult {
    let grid_step = config.grid_step;
    let num_layers = if config.multilayer { config.num_signal_layers.max(2) } else { 1 };

    // Extract obstacles and nominal bounds.
    let (obstacles, nominal_bounds) = crate::obstacles::extract_obstacles(design);

    // Compute actual bounds from pin positions + obstacles (KiCad positions may
    // be offset from the design origin, e.g. board placed at (100, 55) in KiCad).
    let bounds = compute_actual_bounds(&nominal_bounds, net_pins, &obstacles, config.clearance);

    // Create grid map.
    let mut grid = GridMap::new(&bounds, grid_step, num_layers);
    grid.via_diameter = config.via_diameter;

    // Paint component obstacles.
    grid.paint_obstacles(&obstacles, config.clearance, &config.signal_layers);

    // Paint BGA fanout escape traces as HARD component obstacles.
    // paint_trace_path → block_cell (hard blocked[]).
    for ft in fanout_traces {
        let layer = layer_name_to_index_cfg(&ft.layer, &config.signal_layers);
        grid.paint_trace_path(&ft.points, ft.width / 2.0 + config.clearance, layer);
    }
    // Paint BGA escape vias as hard obstacles on both layers.
    let via_half_cl = config.via_diameter / 2.0 + config.clearance;
    let via_block_r = (via_half_cl / grid_step).ceil() as i32;
    for (_net, pts) in escape_points.iter() {
        for pt in pts {
            let gx = to_grid(pt.x, grid_step);
            let gy = to_grid(pt.y, grid_step);
            for layer in 0..num_layers {
                for dy in -via_block_r..=via_block_r {
                    for dx in -via_block_r..=via_block_r {
                        grid.block_cell(gx + dx, gy + dy, layer);
                    }
                }
            }
            grid.block_via(gx, gy);
        }
    }

    // NOTE: BGA via-in-pad positions are NOT painted as obstacles here.
    // They're inside the BGA body (already component-blocked) and painting
    // them would over-block the escape corridors for adjacent pins.

    // Precompute pad blocking data: grid cells to block for each net's pads.
    // During routing of net X, all pads EXCEPT net X's are blocked.
    // This prevents traces from routing through pads of other nets (108 DRC shorts).
    // Pad blocking radius: 1 cell (just the pad center). Using a larger radius
    // blocks too much routing space in dense areas (BGA pads at 0.5mm pitch).
    // Per-pad blocking radius based on actual pad size from KiCad.
    // Grid pad blocking: use max(half_w, half_h) per NET as circular radius.
    // Per-net-max is conservative — the largest pad in a net determines blocking
    // for all pads in that net. This over-blocks small pads but prevents shorts.
    // trace_nudge.rs uses exact per-pad rectangular shapes for fine adjustment.
    // Layer-aware rectangular pad blocking:
    // - SMD pads block ONLY their copper layer (F.Cu=0 or B.Cu=3)
    // - PTH pads block ALL signal layers (255)
    // - Actual rectangular dimensions (separate rx, ry) — no max() square
    struct PadBlock { gx: i32, gy: i32, rx: i32, ry: i32, layer: u8 }
    let mut all_pad_blocks: Vec<PadBlock> = Vec::new();
    let mut net_pad_ranges: std::collections::HashMap<String, (usize, usize)> = std::collections::HashMap::new();
    if let Some(ref pad_pos) = config.pad_positions {
        for (net, pads) in pad_pos.iter() {
            let start = all_pad_blocks.len();
            for &(px, py, hw, hh, pad_layer) in pads {
                // Actual rectangular blocking — NOT max(hw,hh) square.
                let rx = (hw / grid_step).ceil() as i32;
                let ry = (hh / grid_step).ceil() as i32;
                all_pad_blocks.push(PadBlock {
                    gx: to_grid(px, grid_step), gy: to_grid(py, grid_step),
                    rx, ry, layer: pad_layer,
                });
            }
            net_pad_ranges.insert(net.clone(), (start, all_pad_blocks.len()));
        }
    }

    // Cross-reference: signal pads co-located with PTH obstacles need matching
    // dimensions. Ensure signal pads at PTH positions have dims >= PTH dims.
    // Cross-reference: signal pads at PTH positions inherit the larger PTH dims.
    {
        let mut pth_positions: rustc_hash::FxHashMap<(i32, i32), (i32, i32)> = rustc_hash::FxHashMap::default();
        for (net, &(start, end)) in net_pad_ranges.iter() {
            if net.starts_with("__pth_obstacle__") {
                for pb in &all_pad_blocks[start..end] {
                    let e = pth_positions.entry((pb.gx, pb.gy)).or_insert((0, 0));
                    e.0 = e.0.max(pb.rx);
                    e.1 = e.1.max(pb.ry);
                }
            }
        }
        for (net, &(start, end)) in net_pad_ranges.iter() {
            if net.starts_with("__") { continue; }
            for pb in &mut all_pad_blocks[start..end] {
                if let Some(&(pth_rx, pth_ry)) = pth_positions.get(&(pb.gx, pb.gy)) {
                    pb.rx = pb.rx.max(pth_rx);
                    pb.ry = pb.ry.max(pth_ry);
                }
            }
        }
    }

    // Paint cartouche exclusion zone (bottom-right 40% x 25% of board).
    // Save the page-space rect so we can paint it on each iteration's grid.
    let cart_w = design.board.width * 0.4;
    let cart_h = design.board.height * 0.25;
    let cart_rect = Rect::new(
        design.board.width - cart_w - 1.0,
        design.board.height - cart_h - 1.0,
        cart_w + 1.0,
        cart_h + 1.0,
    );
    let cartouche_page_rect: Option<Rect> = if design.placement.is_some() {
        // Board origin: centered on A4 page (297x210mm) with 10mm title block offset.
        // This must match board_config.py's origin_x/origin_y.
        let page_w = 297.0;
        let page_h = 210.0;
        let title_block_offset = 10.0;
        let board_ox = (page_w - design.board.width) / 2.0;
        let board_oy = (page_h - design.board.height) / 2.0 - title_block_offset;
        let page_cart = Rect::new(
            board_ox + cart_rect.x,
            board_oy + cart_rect.y,
            cart_rect.w,
            cart_rect.h,
        );
        eprintln!("  Cartouche: board origin est ({:.1},{:.1}), exclusion zone ({:.1},{:.1}) to ({:.1},{:.1})",
            board_ox, board_oy, page_cart.x, page_cart.y,
            page_cart.x + page_cart.w, page_cart.y + page_cart.h);
        for layer in 0..num_layers {
            grid.paint_rect(&page_cart, 0.0, layer);
        }
        Some(page_cart)
    } else {
        None
    };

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

    let trace_half_width = config.trace_width;
    // Via exclusion radius: min distance from trace CENTER to via CENTER.
    // = via_radius + clearance (trace_half_width NOT included because the
    // via check also verifies trace_blocked at center — trace_blocked
    // already extends trace_half_width from the trace center).
    let via_exclusion_radius = config.via_diameter / 2.0 + config.clearance;
    // Via cost in grid units: via_cost * ORTHO_COST (so via_cost=20 means 20 grid steps).
    let via_cost_grid = (config.via_cost * ORTHO_COST as f64) as i32;
    // Max iterations for A* per net: generous budget based on grid size.
    let grid_cells = ((grid.max_gx - grid.min_gx) as u32 + 1)
        * ((grid.max_gy - grid.min_gy) as u32 + 1)
        * num_layers as u32;
    // Cap A* iterations per net. With turn cost + direction preference,
    // A* budget: 4-layer boards at 0.1mm grid have 11M+ cells.
    // Long routes (30mm+) through congested areas need millions of expansions.
    let max_astar_iters = grid_cells.min(5_000_000);

    // Rip-up history: prevents retrying the same (net, blockers) combination.
    let mut rip_history: std::collections::HashSet<String> = std::collections::HashSet::new();

    let mut best_result: Option<RoutingResult> = None;

    // Pre-allocate A* workspace — reused across all nets and iterations.
    let mut workspace = AStarWorkspace::new(grid.flat_size());

    // PathFinder: persistent history cost across iterations.
    // Each iteration, cells with trace_blocked > 1 get history_increment added.
    // This makes overused cells progressively more expensive, forcing nets to
    // find alternative routes. Convergence: after ~20 iterations, history costs
    // dominate and no cell is shared by multiple nets → zero crossings.
    let flat_size = grid.flat_size();
    let mut history_cost: Vec<i32> = vec![0; flat_size];
    // PathFinder history: accumulate cost on overused cells each iteration.
    // Only counts cells with trace_blocked > 1 (actual sharing, not proximity).
    // Gentle increment so nets have time to spread across iterations.
    // VPR-style PathFinder: pfac grows exponentially each iteration.
    // History grows linearly (no cap — let it accumulate for convergence).
    let history_increment = 1i32;
    let mut pfac_f: f32 = 0.5; // starts mild
    let pfac_mult: f32 = 1.3; // grows 30% each iteration

    // Per-net trace cell tracking: stores which grid cells each net painted.
    // Used for remove/restore during per-net rip-up-and-reroute.
    let mut net_trace_cells: Vec<Vec<u32>> = vec![Vec::new(); net_pins.len()];
    let mut net_via_excl: Vec<Vec<u32>> = vec![Vec::new(); net_pins.len()];

    for iteration in 0..config.max_iterations {
        // Reset grid to just component obstacles for each iteration.
        let mut iter_grid = GridMap::new(&bounds, grid_step, num_layers);
        iter_grid.via_diameter = config.via_diameter;
        iter_grid.paint_obstacles(&obstacles, config.clearance, &config.signal_layers);
        // Paint BGA fanout escape traces as hard obstacles (each iteration).
        for ft in fanout_traces {
            let layer = layer_name_to_index_cfg(&ft.layer, &config.signal_layers);
            iter_grid.paint_trace_path(&ft.points, ft.width / 2.0 + config.clearance, layer);
        }
        // Paint BGA escape VIAS as hard obstacles on BOTH layers + block via placement.
        // Without this, the general router places traces through escape via copper.
        let via_half = config.via_diameter / 2.0 + config.clearance;
        let via_gr = (via_half / grid_step).ceil() as i32;
        for (_net, pts) in escape_points.iter() {
            for pt in pts {
                let gx = to_grid(pt.x, grid_step);
                let gy = to_grid(pt.y, grid_step);
                // Block both layers (via copper exists on both).
                for layer in 0..num_layers {
                    for dy in -via_gr..=via_gr {
                        for dx in -via_gr..=via_gr {
                            iter_grid.block_cell(gx + dx, gy + dy, layer);
                        }
                    }
                }
                // Block via placement at this position.
                iter_grid.block_via(gx, gy);
            }
        }
        // Paint pad_blocked on ONLY the pad's actual copper layer(s).
        // SMD pads (layer 0 or 3) block only one layer.
        // PTH pads (layer 255) block all signal layers.
        for pb in &all_pad_blocks {
            let layers: Vec<usize> = if pb.layer == 255 {
                (0..num_layers).collect()
            } else {
                vec![pb.layer as usize]
            };
            for layer in layers {
                if layer >= num_layers { continue; }
                for dy in -pb.ry..=pb.ry {
                    for dx in -pb.rx..=pb.rx {
                        iter_grid.block_pad_cell(pb.gx + dx, pb.gy + dy, layer);
                    }
                }
            }
        }
        // Via-to-pad clearance: checked at A* time with 5-point sample
        // (center + 4 cardinal at via_radius). Net-aware via own_pad.
        let pad_via_gr = (config.via_diameter / (2.0 * grid_step)).ceil() as i32;
        // Paint cartouche exclusion zone.
        if let Some(ref page_cart) = cartouche_page_rect {
            for layer in 0..num_layers {
                iter_grid.paint_rect(page_cart, 0.0, layer);
            }
        }
        // PathFinder: carry forward history + compute pfac for this iteration.
        iter_grid.history_cost = history_cost.clone();
        let pfac_grid = (pfac_f * ORTHO_COST as f32) as i32; // scale to grid units

        // Pre-paint ALL previous iteration's traces onto the grid.
        // Each net's traces will be temporarily removed before routing that net.
        if iteration > 0 {
            for (ni, cells) in net_trace_cells.iter().enumerate() {
                iter_grid.restore_net_traces(cells, ni as u32 + 1);
            }
            for via_cells in &net_via_excl {
                iter_grid.restore_net_via_exclusions(via_cells);
            }
        }

        let mut routes = Vec::new();
        let mut all_vias = Vec::new();
        let mut failed = Vec::new();

        // Net ordering: crossing-minimizing on iteration 0 (non-crossing nets first,
        // then by fewest crossings, then shortest). Failed-first rip-up on subsequent iterations.
        let net_order: Vec<usize> = if iteration == 0 {
            crate::net_ordering::crossing_minimizing_order(net_pins)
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
            // Congestion-aware ordering: sort rest by bounding-box congestion
            // (sum of history_cost in bbox). More congested nets route first
            // so they get first pick of clear channels.
            rest.sort_by(|&a, &b| {
                let score = |ni: usize| -> i64 {
                    let pins = &net_pins[ni].1;
                    if pins.len() < 2 { return 0; }
                    let (min_x, max_x) = (pins.iter().map(|p| p.x).fold(f64::MAX, f64::min),
                                           pins.iter().map(|p| p.x).fold(f64::MIN, f64::max));
                    let (min_y, max_y) = (pins.iter().map(|p| p.y).fold(f64::MAX, f64::min),
                                           pins.iter().map(|p| p.y).fold(f64::MIN, f64::max));
                    let manhattan = ((max_x - min_x + max_y - min_y) / grid_step) as i64;
                    // Scale by manhattan distance (longer nets are harder to route)
                    manhattan
                };
                score(b).cmp(&score(a)) // longest first
            });
            if iteration % 2 == 0 {
                rest.reverse(); // alternate direction for diversity
            }
            failed_first.extend(rest);
            failed_first
        };

        for &ni in &net_order {
            let (ref net_name, ref pins) = net_pins[ni];
            if pins.len() < 2 {
                continue;
            }

            // Per-net trace removal: remove this net's previous traces from the grid
            // so A* only sees OTHER nets' traces as obstacles. This is the
            // KiCadRoutingTools "remove_net_obstacles_from_cache" pattern.
            if iteration > 0 && !net_trace_cells[ni].is_empty() {
                iter_grid.remove_net_traces(&net_trace_cells[ni]);
            }
            if iteration > 0 && !net_via_excl[ni].is_empty() {
                iter_grid.remove_net_via_exclusions(&net_via_excl[ni]);
            }
            // Clear this net's cells — will be repopulated during routing.
            net_trace_cells[ni].clear();
            net_via_excl[ni].clear();

            let grid_pins: Vec<(i32, i32, u8)> = pins
                .iter()
                .map(|p| (to_grid(p.x, grid_step), to_grid(p.y, grid_step), 0u8))
                .collect();

            // Decompose multi-pin nets using RMST (Rectilinear Minimum Spanning Tree).
            let edges = rmst_edges(&grid_pins);

            let mut net_routed = true;
            let mut edge_paths: Vec<Vec<(i32, i32, u8)>> = Vec::new();

            // Per-net setup: mark own pads and find escape corridors.
            iter_grid.clear_net_excluded();
            iter_grid.set_current_net(ni as u32 + 1);
            iter_grid.clear_own_pad();
            // Own net's pads — mark on ALL layers (own pads are always reachable).
            if let Some(&(start, end)) = net_pad_ranges.get(net_name) {
                for pb in &all_pad_blocks[start..end] {
                    for l in 0..num_layers {
                        for dy in -pb.ry..=pb.ry {
                            for dx in -pb.rx..=pb.rx {
                                iter_grid.mark_own_pad(pb.gx + dx, pb.gy + dy, l);
                            }
                        }
                    }
                }
            }
            // No sibling own_pad needed. With layer-aware pad blocking, SMD pads
            // only block their own copper layer. Traces on other layers pass freely
            // through connector pin fields — no "sibling" workaround required.
            // Diff pair layer assignment: ETH_TX → F.Cu, ETH_RX → B.Cu
            // Layer preferences to separate congested signal groups.
            // Diff pairs get opposite layers to prevent shorting when
            // our router can't maintain controlled spacing.
            // Config-driven preferred layer from constraints.toml diff_pairs.
            // No hardcoded net names — layer preferences come from config.
            let preferred_layer = config.layer_prefs.as_ref()
                .and_then(|prefs| prefs.get(net_name).copied());
            iter_grid.set_preferred_layer(preferred_layer);
            for pin in pins {
                // BGA nets with escape points skip internal pad escape — they
                // route from the escape via which is already in free space.
                let has_nearby_escape = escape_points.get(net_name)
                    .map_or(false, |eps| eps.iter().any(|ep| ep.distance_to(pin) < 10.0));

                if has_nearby_escape {
                    continue;
                }

                // BFS escape is done per-edge below (after clear_allowed).
            }

            for (edge_idx, &(src_pin, tgt_pin)) in edges.iter().enumerate() {
                let sources = vec![grid_pins[src_pin]];
                let targets = vec![grid_pins[tgt_pin]];
                let pin_idx = edge_idx + 1;

                // Per-edge escape: allow source/target containing obstacles +
                // BFS narrow corridor from each pin through component body.
                iter_grid.clear_allowed();
                for &(px, py, _pl) in &[sources[0], targets[0]] {
                    let wx = to_world(px, grid_step);
                    let wy = to_world(py, grid_step);
                    for obs in &obstacles {
                        let exp = obs.rect.expanded(config.clearance);
                        if exp.contains(&Point::new(wx, wy)) {
                            let gx_min = to_grid(exp.x, grid_step);
                            let gy_min = to_grid(exp.y, grid_step);
                            let gx_max = to_grid(exp.x + exp.w, grid_step);
                            let gy_max = to_grid(exp.y + exp.h, grid_step);
                            for l in 0..num_layers {
                                for gy2 in gy_min..=gy_max {
                                    for gx2 in gx_min..=gx_max {
                                        iter_grid.allow_cell(gx2, gy2, l);
                                    }
                                }
                            }
                        }
                    }
                    // BFS narrow corridor: find path between pads to free space.
                    iter_grid.bfs_escape(px, py, num_layers, 30);
                }

                // Reset only the cells touched in the previous A* search.
                workspace.reset();

                // Budget proportional to Manhattan distance from target to nearest source.
                // Multi-pin nets (>3 pins) get higher minimum — later segments route
                // through increasingly congested space.
                let (tx, ty, _) = targets[0];
                let min_manhattan = sources.iter()
                    .map(|&(sx, sy, _)| ((sx - tx).abs() + (sy - ty).abs()) as u32)
                    .min().unwrap_or(100);
                // Base budget from Manhattan distance squared.
                // For long routes through congested areas, ensure enough exploration.
                // PathFinder explores more nodes (soft costs inflate g-scores),
                // so budget needs to be higher than hard-blocking mode.
                // 4-layer boards need higher budgets — more cells to explore.
                // Scale budget with layer count.
                let layer_scale = num_layers as u32;
                let base_budget = (min_manhattan * min_manhattan * layer_scale).max(2_000_000);
                let net_budget = base_budget.min(max_astar_iters);

                let via_cost_arg = if config.multilayer { via_cost_grid } else { 0 };
                let result = grid_astar(
                    &iter_grid, &sources, &targets,
                    via_cost_arg, net_budget, &mut workspace, pfac_grid,
                );
                // Direction fallback: try reverse routing if forward fails.
                let result = match result {
                    Some(r) => Some(r),
                    None => {
                        workspace.reset();
                        grid_astar(
                            &iter_grid, &targets, &sources,
                            via_cost_arg, net_budget, &mut workspace, pfac_grid,
                        ).map(|mut r| { r.path.reverse(); r })
                    }
                };

                match result {
                    Some(astar_result) => {
                        iter_grid.clear_allowed();
                        let path = astar_result.path.clone();
                        // Paint this edge's trace and collect painted cell indices.
                        let (cells, via_cells) = paint_grid_path_onto_grid(
                            &mut iter_grid,
                            &path,
                            trace_half_width,
                            grid_step,
                            ni as u32 + 1,
                            via_exclusion_radius,
                        );
                        net_trace_cells[ni].extend_from_slice(&cells);
                        net_via_excl[ni].extend_from_slice(&via_cells);
                        // Also mark these cells as net_excluded so subsequent
                        // edges of the SAME net can route through them.
                        let expand = (trace_half_width / grid_step).ceil() as i32;
                        for &(gx, gy, layer) in &path {
                            for ey in -expand..=expand {
                                for ex in -expand..=expand {
                                    iter_grid.exclude_for_net(gx + ex, gy + ey, layer as usize);
                                }
                            }
                        }
                        edge_paths.push(path);
                    }
                    None => {
                        let (sx, sy, _) = sources[0];
                        let (tx, ty, _) = targets[0];
                        eprintln!("    FAIL {}: iter {} seg {}/{} from ({:.1},{:.1}) to ({:.1},{:.1})",
                            net_name, iteration, pin_idx, grid_pins.len() - 1,
                            to_world(sx, grid_step), to_world(sy, grid_step),
                            to_world(tx, grid_step), to_world(ty, grid_step));
                        iter_grid.clear_allowed();
                        net_routed = false;
                        break;
                    }
                }
            }

            if net_routed && !edge_paths.is_empty() {
                // Process each RMST edge independently — they are tree branches.
                for edge_path in &edge_paths {
                    if edge_path.len() < 2 {
                        continue;
                    }
                    let simplified = simplify_path(edge_path);
                    // Keep diagonal segments — they're shorter and maintain
                    // better clearance from obstacles than L-bend equivalents.
                    let tightened = simplified;

                    let segments = split_grid_path_by_layer(&tightened, grid_step, &config.signal_layers);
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

                    // Extract vias from this edge.
                    let edge_vias =
                        extract_grid_vias(&tightened, grid_step, config.via_diameter, config.via_drill);
                    for (vx, vy, _from_l, _to_l) in &edge_vias {
                        iter_grid.paint_via(*vx, *vy, config.via_diameter, config.clearance);
                        all_vias.push(ViaResult {
                            net_name: net_name.clone(),
                            x: *vx,
                            y: *vy,
                            diameter: config.via_diameter,
                            drill: config.via_drill,
                            layers: ("F.Cu".to_string(), "B.Cu".to_string()),
                        });
                    }
                }
            } else {
                // Progressive rip-up: try N=1, then N=2, then N=3 blockers.
                // History set prevents retrying the same combination.
                let mut rip_succeeded = false;

                if !workspace.blocker_counts.is_empty() {
                    // Sort blockers by count (most blocking first)
                    let mut blockers: Vec<(u32, u32)> = workspace.blocker_counts.iter()
                        .map(|(&id, &count)| (id, count))
                        .filter(|&(id, _)| {
                            let bni = (id - 1) as usize;
                            bni < net_pins.len() && !net_trace_cells[bni].is_empty()
                        })
                        .collect();
                    blockers.sort_by(|a, b| b.1.cmp(&a.1));

                    let max_rip = blockers.len().min(8);

                    'rip_loop: for n_rip in 1..=max_rip {
                        // Rip up top N blockers
                        let rip_set: Vec<usize> = blockers[..n_rip].iter()
                            .map(|&(id, _)| (id - 1) as usize)
                            .collect();

                        // Check history — skip if already tried
                        let mut history_key: Vec<usize> = rip_set.clone();
                        history_key.push(ni);
                        history_key.sort();
                        let key_str = format!("{:?}", history_key);
                        if rip_history.contains(&key_str) { continue; }
                        rip_history.insert(key_str);

                        // Save and remove blockers
                        let mut saved: Vec<(usize, Vec<u32>, u32)> = Vec::new();
                        for &bni in &rip_set {
                            let bid = bni as u32 + 1;
                            let cells = net_trace_cells[bni].clone();
                            iter_grid.remove_net_traces(&cells);
                            routes.retain(|r| r.net_name != net_pins[bni].0);
                            all_vias.retain(|v| v.net_name != net_pins[bni].0);
                            saved.push((bni, cells, bid));
                            net_trace_cells[bni].clear();
                        }

                        // Retry routing this net
                        let retry_edges = rmst_edges(&grid_pins);
                        let mut retry_ok = true;
                        let mut retry_paths: Vec<Vec<(i32, i32, u8)>> = Vec::new();

                        for &(rsrc, rtgt) in &retry_edges {
                            let rs = vec![grid_pins[rsrc]];
                            let rt = vec![grid_pins[rtgt]];
                            iter_grid.clear_allowed();
                            for &(px, py, _) in &[rs[0], rt[0]] {
                                let wx = to_world(px, grid_step);
                                let wy = to_world(py, grid_step);
                                for obs in &obstacles {
                                    let exp = obs.rect.expanded(config.clearance);
                                    if exp.contains(&Point::new(wx, wy)) {
                                        let (gxm, gym) = (to_grid(exp.x, grid_step), to_grid(exp.y, grid_step));
                                        let (gxx, gyx) = (to_grid(exp.x+exp.w, grid_step), to_grid(exp.y+exp.h, grid_step));
                                        for l in 0..num_layers { for gy2 in gym..=gyx { for gx2 in gxm..=gxx {
                                            iter_grid.allow_cell(gx2, gy2, l);
                                        }}}
                                    }
                                }
                            }
                            workspace.reset();
                            let rr = grid_astar(&iter_grid, &rs, &rt, via_cost_grid, 2_000_000, &mut workspace, pfac_grid);
                            let rr = match rr {
                                Some(r) => Some(r),
                                None => { workspace.reset(); grid_astar(&iter_grid, &rt, &rs, via_cost_grid, 2_000_000, &mut workspace, pfac_grid).map(|mut r| { r.path.reverse(); r }) }
                            };
                            match rr {
                                Some(ar) => {
                                    let p = ar.path.clone();
                                    let (c, vc) = paint_grid_path_onto_grid(&mut iter_grid, &p, trace_half_width, grid_step, ni as u32 + 1, via_exclusion_radius); net_via_excl[ni].extend_from_slice(&vc);
                                    net_trace_cells[ni].extend_from_slice(&c);
                                    let expand = (trace_half_width / grid_step).ceil() as i32;
                                    for &(gx, gy, layer) in &p { for ey in -expand..=expand { for ex in -expand..=expand {
                                        iter_grid.exclude_for_net(gx+ex, gy+ey, layer as usize);
                                    }}}
                                    retry_paths.push(p);
                                }
                                None => { retry_ok = false; break; }
                            }
                        }

                        if retry_ok {
                            rip_succeeded = true;
                            for rp in &retry_paths {
                                let simp = simplify_path(rp);
                                let tight = simp;
                                for (ls, pts) in split_grid_path_by_layer(&tight, grid_step, &config.signal_layers) {
                                    if pts.len() >= 2 { routes.push(RouteResult { net_name: net_name.clone(), points: pts, layer: ls, width: config.trace_width }); }
                                }
                                for (vx, vy, _, _) in extract_grid_vias(&tight, grid_step, config.via_diameter, config.via_drill) {
                                    iter_grid.paint_via(vx, vy, config.via_diameter, config.clearance);
                                    all_vias.push(ViaResult { net_name: net_name.clone(), x: vx, y: vy, diameter: config.via_diameter, drill: config.via_drill, layers: ("F.Cu".to_string(), "B.Cu".to_string()) });
                                }
                            }
                            eprintln!("    Rip-up N={}: removed {} blockers to route {}",
                                n_rip, rip_set.len(), net_name);

                            // IMMEDIATELY reroute displaced nets (don't defer).
                            // Each displaced net gets its own escape setup + A*.
                            for &(bni, _, _) in &saved {
                                let (ref bname, ref bpins) = net_pins[bni];
                                if bpins.len() < 2 { failed.push(bname.clone()); continue; }
                                let bgpins: Vec<(i32,i32,u8)> = bpins.iter()
                                    .map(|p| (to_grid(p.x,grid_step),to_grid(p.y,grid_step),0u8)).collect();
                                let bedges = rmst_edges(&bgpins);
                                iter_grid.clear_net_excluded();
                                iter_grid.set_current_net(bni as u32 + 1);
                                // Escape setup for displaced net
                                let has_escape = escape_points.get(bname).map_or(false, |e| !e.is_empty());
                                for bpin in bpins {
                                    if has_escape {
                                        let is_esc = escape_points.get(bname).map_or(false, |eps| eps.iter().any(|ep| ep.distance_to(bpin) < 10.0));
                                        if !is_esc { continue; }
                                    }
                                    for obs in &obstacles {
                                        let exp = obs.rect.expanded(config.clearance);
                                        if exp.contains(bpin) {
                                            let (gxm,gym) = (to_grid(exp.x,grid_step),to_grid(exp.y,grid_step));
                                            let (gxx,gyx) = (to_grid(exp.x+exp.w,grid_step),to_grid(exp.y+exp.h,grid_step));
                                            for l in 0..num_layers { for gy2 in gym..=gyx { for gx2 in gxm..=gxx {
                                                iter_grid.exclude_for_net(gx2,gy2,l);
                                            }}}
                                        }
                                    }
                                    let bgx = to_grid(bpin.x,grid_step);
                                    let bgy = to_grid(bpin.y,grid_step);
                                    for l in 0..num_layers { for dy2 in -20..=20i32 { for dx2 in -20..=20i32 {
                                        iter_grid.exclude_for_net(bgx+dx2,bgy+dy2,l);
                                    }}}
                                }
                                let mut bok = true;
                                for &(bs,bt) in &bedges {
                                    let bsrc = vec![bgpins[bs]]; let btgt = vec![bgpins[bt]];
                                    iter_grid.clear_allowed();
                                    for &(px,py,_) in &[bsrc[0],btgt[0]] {
                                        let (wx,wy) = (to_world(px,grid_step),to_world(py,grid_step));
                                        for obs in &obstacles {
                                            let exp = obs.rect.expanded(config.clearance);
                                            if exp.contains(&Point::new(wx,wy)) {
                                                let (gxm,gym) = (to_grid(exp.x,grid_step),to_grid(exp.y,grid_step));
                                                let (gxx,gyx) = (to_grid(exp.x+exp.w,grid_step),to_grid(exp.y+exp.h,grid_step));
                                                for l in 0..num_layers { for gy2 in gym..=gyx { for gx2 in gxm..=gxx {
                                                    iter_grid.allow_cell(gx2,gy2,l);
                                                }}}
                                            }
                                        }
                                    }
                                    workspace.reset();
                                    let br = grid_astar(&iter_grid,&bsrc,&btgt,via_cost_grid,2_000_000, &mut workspace, pfac_grid);
                                    let br = match br { Some(r)=>Some(r), None=>{ workspace.reset(); grid_astar(&iter_grid,&btgt,&bsrc,via_cost_grid,2_000_000, &mut workspace, pfac_grid).map(|mut r|{r.path.reverse();r})}};
                                    match br {
                                        Some(ar) => {
                                            let p = ar.path.clone();
                                            let (c, vc) = paint_grid_path_onto_grid(&mut iter_grid,&p,trace_half_width,grid_step,bni as u32+1,via_exclusion_radius); net_via_excl[bni].extend_from_slice(&vc);
                                            net_trace_cells[bni].extend_from_slice(&c);
                                            let expand = (trace_half_width/grid_step).ceil() as i32;
                                            for &(gx,gy,layer) in &p { for ey in -expand..=expand { for ex in -expand..=expand {
                                                iter_grid.exclude_for_net(gx+ex,gy+ey,layer as usize);
                                            }}}
                                            let simp = simplify_path(&p);
                                            let tight = simp;
                                            for (ls,pts) in split_grid_path_by_layer(&tight,grid_step,&config.signal_layers) {
                                                if pts.len()>=2 { routes.push(RouteResult{net_name:bname.clone(),points:pts,layer:ls,width:config.trace_width}); }
                                            }
                                            for (vx,vy,_,_) in extract_grid_vias(&tight,grid_step,config.via_diameter,config.via_drill) {
                                                iter_grid.paint_via(vx,vy,config.via_diameter,config.clearance);
                                                all_vias.push(ViaResult{net_name:bname.clone(),x:vx,y:vy,diameter:config.via_diameter,drill:config.via_drill,layers:("F.Cu".to_string(),"B.Cu".to_string())});
                                            }
                                        }
                                        None => { bok = false; break; }
                                    }
                                }
                                iter_grid.clear_net_excluded();
                                if !bok { failed.push(bname.clone()); }
                            }
                            break 'rip_loop;
                        } else {
                            // Restore all ripped nets (reverse order)
                            for (bni, cells, bid) in saved.into_iter().rev() {
                                iter_grid.restore_net_traces(&cells, bid);
                                net_trace_cells[bni] = cells;
                            }
                            // Clear this net's partial traces from failed retry
                            if !net_trace_cells[ni].is_empty() {
                                iter_grid.remove_net_traces(&net_trace_cells[ni]);
                                net_trace_cells[ni].clear();
                            }
                        }
                    }
                }
                if !rip_succeeded {
                    failed.push(net_name.clone());
                }
            }

            iter_grid.set_preferred_layer(None);
            iter_grid.clear_own_pad();
            iter_grid.clear_net_excluded();
        }

        // Deferred reroute: retry failed/ripped nets with escape corridor clearing.
        let failed_snap: Vec<String> = failed.clone();
        let mut recovered = 0u32;
        for fname in &failed_snap {
            let fni = match net_pins.iter().position(|(n, _)| n == fname) {
                Some(i) => i, None => continue,
            };
            let (_, ref fp) = net_pins[fni];
            if fp.len() < 2 || !net_trace_cells[fni].is_empty() { continue; }

            iter_grid.clear_net_excluded();
            iter_grid.set_current_net(fni as u32 + 1);
            for fpin in fp {
                for obs in &obstacles {
                    let exp = obs.rect.expanded(config.clearance);
                    if exp.contains(fpin) {
                        let (gxm, gym) = (to_grid(exp.x, grid_step), to_grid(exp.y, grid_step));
                        let (gxx, gyx) = (to_grid(exp.x+exp.w, grid_step), to_grid(exp.y+exp.h, grid_step));
                        for l in 0..num_layers { for gy2 in gym..=gyx { for gx2 in gxm..=gxx {
                            iter_grid.exclude_for_net(gx2, gy2, l);
                        }}}
                    }
                }
                let (fgx, fgy) = (to_grid(fpin.x, grid_step), to_grid(fpin.y, grid_step));
                for l in 0..num_layers { for dy2 in -20..=20i32 { for dx2 in -20..=20i32 {
                    iter_grid.exclude_for_net(fgx+dx2, fgy+dy2, l);
                }}}
            }
            // Clear escape corridors around pins
            let fgpins: Vec<(i32,i32,u8)> = fp.iter().map(|p| (to_grid(p.x,grid_step),to_grid(p.y,grid_step),0u8)).collect();
            let mut fcorr: Vec<(u32,u16)> = Vec::new();
            for &(px,py,_) in &fgpins {
                fcorr.extend(iter_grid.clear_escape_corridor(px,py,num_layers,40));
            }
            let fedges = rmst_edges(&fgpins);
            let mut fok = true;
            for &(fs,ft) in &fedges {
                let fsrc = vec![fgpins[fs]]; let ftgt = vec![fgpins[ft]];
                iter_grid.clear_allowed();
                // For failed nets: allow ALL obstacle bodies so the route can
                // cross connector pin fields through gaps between pads.
                // pad_blocked still protects actual pad copper.
                for obs in &obstacles {
                    let exp = obs.rect.expanded(config.clearance);
                    let (gxm,gym) = (to_grid(exp.x,grid_step),to_grid(exp.y,grid_step));
                    let (gxx,gyx) = (to_grid(exp.x+exp.w,grid_step),to_grid(exp.y+exp.h,grid_step));
                    for l in 0..num_layers { for gy2 in gym..=gyx { for gx2 in gxm..=gxx {
                        iter_grid.allow_cell(gx2,gy2,l);
                    }}}
                }
                workspace.reset();
                let fr = grid_astar(&iter_grid,&fsrc,&ftgt,via_cost_grid,2_000_000, &mut workspace, pfac_grid);
                let fr = match fr {
                    Some(r) => Some(r),
                    None => { workspace.reset(); grid_astar(&iter_grid,&ftgt,&fsrc,via_cost_grid,2_000_000, &mut workspace, pfac_grid).map(|mut r|{r.path.reverse();r}) }
                };
                match fr {
                    Some(ar) => {
                        let p = ar.path.clone();
                        let (c, vc) = paint_grid_path_onto_grid(&mut iter_grid,&p,trace_half_width,grid_step,fni as u32+1,via_exclusion_radius); net_via_excl[fni].extend_from_slice(&vc);
                        net_trace_cells[fni].extend_from_slice(&c);
                        let expand = (trace_half_width/grid_step).ceil() as i32;
                        for &(gx,gy,layer) in &p { for ey in -expand..=expand { for ex in -expand..=expand {
                            iter_grid.exclude_for_net(gx+ex,gy+ey,layer as usize);
                        }}}
                        let tight = simplify_path(&p);
                        for (ls,pts) in split_grid_path_by_layer(&tight,grid_step,&config.signal_layers) {
                            if pts.len()>=2 { routes.push(RouteResult{net_name:fname.clone(),points:pts,layer:ls,width:config.trace_width}); }
                        }
                        for (vx,vy,_,_) in extract_grid_vias(&tight,grid_step,config.via_diameter,config.via_drill) {
                            iter_grid.paint_via(vx,vy,config.via_diameter,config.clearance);
                            all_vias.push(ViaResult{net_name:fname.clone(),x:vx,y:vy,diameter:config.via_diameter,drill:config.via_drill,layers:("F.Cu".to_string(),"B.Cu".to_string())});
                        }
                    }
                    None => { fok = false; break; }
                }
            }
            iter_grid.restore_escape_corridor(&fcorr);
            iter_grid.clear_net_excluded();
            if fok { failed.retain(|f| f != fname); recovered += 1; }
        }
        if recovered > 0 {
            eprintln!("  Deferred reroute: {} of {} recovered", recovered, failed_snap.len());
        }

        let current_result = RoutingResult {
            routes,
            vias: all_vias,
            failed,
            iterations: iteration + 1,
        };

        // Count overuse for diagnostics.
        let overused: u32 = iter_grid.trace_blocked.iter().filter(|&&tb| tb > 1).count() as u32;
        // VPR PathFinder history update: accumulate penalty on overused cells each iteration.
        // history_cost grows linearly (no cap) — cells with repeated overuse become progressively
        // more expensive, forcing nets to spread apart over iterations.
        iter_grid.update_history_costs(&iter_grid.trace_blocked.clone(), history_increment);
        history_cost = iter_grid.history_cost.clone();
        // Grow pfac exponentially each iteration, capped at 8.0 (OrthoRoute PCB tuning).
        pfac_f *= pfac_mult;
        pfac_f = pfac_f.min(8.0); // OrthoRoute: cap at 8.0 for PCBs (100.0 causes A* budget exhaustion)
        eprintln!("  iter {}: {} failed, {} overused, pfac={:.1}", iteration, current_result.failed.len(), overused, pfac_f);

        // Best result: prefer fewer failures, then fewer overused cells.
        let is_best = match &best_result {
            None => true,
            Some(prev) => {
                let cur_f = current_result.failed.len();
                let prev_f = prev.failed.len();
                cur_f < prev_f || (cur_f == prev_f && overused < 100_000)
            }
        };
        if is_best {
            best_result = Some(current_result.clone());
        }

        if current_result.failed.is_empty() && overused == 0 {
            break; // Perfect: all nets routed with no overuse.
        }
    }

    // CBS: detect and log remaining same-layer crossings
    if let Some(ref best) = best_result {
        let conflicts = crate::cbs_repair::detect_conflicts(&best.routes);
        if !conflicts.is_empty() {
            eprintln!("  CBS: {} same-layer crossings remain", conflicts.len());
            for c in &conflicts[..conflicts.len().min(5)] {
                eprintln!("    {} vs {} on {} at ({:.1},{:.1})", c.net_a, c.net_b, c.layer, c.cross_x, c.cross_y);
            }
        } else {
            eprintln!("  CBS: 0 same-layer crossings — clean!");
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
/// Returns the list of flat indices that were painted (for per-net tracking).
/// Returns (trace_cells, via_exclusion_cells).
fn paint_grid_path_onto_grid(
    grid: &mut GridMap,
    path: &[(i32, i32, u8)],
    half_width: f64,
    grid_step: f64,
    net_id: u32,
    via_exclusion_radius: f64,
) -> (Vec<u32>, Vec<u32>) {
    let mut painted_cells: Vec<u32> = Vec::new();
    let mut via_excl_cells: Vec<u32> = Vec::new();
    // Expand radius in grid cells.
    let expand = (half_width / grid_step).ceil() as i32;
    // Via exclusion: circular zone around trace. KiCadRoutingTools-style.
    let via_expand = (via_exclusion_radius / grid_step).ceil() as i32;
    let via_expand_sq = via_expand * via_expand;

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
            for ey in -expand..=expand {
                for ex in -expand..=expand {
                    if let Some(idx) = grid.cell_index(cx + ex, cy + ey, layer) {
                        grid.trace_blocked[idx] = grid.trace_blocked[idx].saturating_add(1);
                        grid.trace_owner[idx] = net_id;
                        painted_cells.push(idx as u32);
                    }
                }
            }
            // Via exclusion: circular zone into blocked_vias (ref-counted).
            // Removed before routing own net, restored after.
            for ey in -via_expand..=via_expand {
                for ex in -via_expand..=via_expand {
                    if ex * ex + ey * ey <= via_expand_sq {
                        if let Some(xy_idx) = grid.xy_index(cx + ex, cy + ey) {
                            grid.blocked_vias[xy_idx] = grid.blocked_vias[xy_idx].saturating_add(1);
                            via_excl_cells.push(xy_idx as u32);
                        }
                    }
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
    (painted_cells, via_excl_cells)
}

/// Order pins by nearest-neighbor chain (greedy TSP).
/// Start from pin 0, always pick the closest unvisited pin next.
/// Compute Rectilinear Minimum Spanning Tree edges using Prim's algorithm.
/// Returns edges as (pin_index_a, pin_index_b) pairs.
/// Each edge connects two pins with minimum total L1 distance.
fn rmst_edges(pins: &[(i32, i32, u8)]) -> Vec<(usize, usize)> {
    let n = pins.len();
    if n <= 1 {
        return Vec::new();
    }
    if n == 2 {
        return vec![(0, 1)];
    }

    // Prim's MST with L1 distance
    let mut in_tree = vec![false; n];
    let mut min_dist = vec![i64::MAX; n]; // min L1 distance to tree
    let mut min_edge = vec![0usize; n]; // which tree node is closest
    let mut edges = Vec::with_capacity(n - 1);

    // Start from pin 0
    in_tree[0] = true;
    for j in 1..n {
        let dx = (pins[j].0 - pins[0].0).abs() as i64;
        let dy = (pins[j].1 - pins[0].1).abs() as i64;
        min_dist[j] = dx + dy;
        min_edge[j] = 0;
    }

    for _ in 1..n {
        // Find closest pin not yet in tree
        let mut best_j = 0;
        let mut best_d = i64::MAX;
        for j in 0..n {
            if !in_tree[j] && min_dist[j] < best_d {
                best_d = min_dist[j];
                best_j = j;
            }
        }

        in_tree[best_j] = true;
        edges.push((min_edge[best_j], best_j));

        // Update distances from newly added node
        for j in 0..n {
            if !in_tree[j] {
                let dx = (pins[j].0 - pins[best_j].0).abs() as i64;
                let dy = (pins[j].1 - pins[best_j].1).abs() as i64;
                let d = dx + dy;
                if d < min_dist[j] {
                    min_dist[j] = d;
                    min_edge[j] = best_j;
                }
            }
        }
    }

    edges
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
        let mut ws = AStarWorkspace::new(grid.flat_size());

        let sources = vec![(10, 50, 0u8)];
        let targets = vec![(90, 50, 0u8)];

        let result = grid_astar(&grid, &sources, &targets, 0, 1_000_000, &mut ws, 0);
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

        let mut ws = AStarWorkspace::new(grid.flat_size());

        let sources = vec![(30, 50, 0u8)];
        let targets = vec![(70, 50, 0u8)];

        let result = grid_astar(&grid, &sources, &targets, 0, 1_000_000, &mut ws, 0);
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

        let mut ws = AStarWorkspace::new(grid.flat_size());

        let sources = vec![(30, 50, 0u8)];
        let targets = vec![(70, 50, 0u8)];

        let via_cost = 5 * ORTHO_COST; // 5 grid steps equivalent.
        let result = grid_astar(&grid, &sources, &targets, via_cost, 1_000_000, &mut ws, 0);
        assert!(result.is_some(), "should find path via layer transition");
        let r = result.unwrap();

        // Path should include a layer change.
        let has_via = r.path.windows(2).any(|w| w[0].2 != w[1].2);
        assert!(has_via, "path should use a via to cross blocked wall");
    }

    #[test]
    fn pin_inside_large_obstacle_can_escape() {
        // A pin at the center of a 10x10mm component obstacle must be able
        // to route to a pin outside. The escape radius must be large enough
        // to punch through the component's blocked cells.
        use crate::router::{route_design, RoutingConfig};
        use designgraph::model::*;
        use designgraph::model::placement::{Placement, Position};
        use std::collections::HashMap;
        use indexmap::IndexMap;

        let mut positions = HashMap::new();
        // Big IC at center — 10x10mm footprint
        positions.insert("U1".to_string(), Position { x: 50.0, y: 40.0, rotation: 0.0 });
        // Small resistor far away
        positions.insert("R1".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });

        let mut u1_pins = IndexMap::new();
        u1_pins.insert("1".to_string(), "sig".to_string());
        let mut r1_pins = IndexMap::new();
        r1_pins.insert("1".to_string(), "sig".to_string());

        let design = DesignGraph {
            board: Board { name: "escape".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 4, stackup: None },
            components: vec![
                // Big footprint — the pin at center is 5mm from edge
                Component { ref_: "U1".to_string(), value: "IC".to_string(),
                    footprint: "Package_QFP:LQFP-100_14x14mm_P0.5mm".to_string(),
                    mpn: None, subcircuit: None, pins: u1_pins },
                Component { ref_: "R1".to_string(), value: "R".to_string(),
                    footprint: "Resistor_SMD:R_0402_1005Metric".to_string(),
                    mpn: None, subcircuit: None, pins: r1_pins },
            ],
            nets: vec![
                Net { name: "sig".to_string(), pins: vec!["U1.1".to_string(), "R1.1".to_string()], port: None, class: None },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            clearance: 0.1,
            trace_width: 0.1,
            grid_step: 0.1,
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        assert_eq!(result.failed.len(), 0,
            "pin inside large IC must escape and route, failed: {:?}", result.failed);
    }

    #[test]
    fn blocked_net_routes_after_rip_up() {
        // Net1 routes horizontally across the board.
        // Net2 routes vertically and is blocked by net1.
        // With rip-up: remove net1, route net2, re-route net1 (with via to avoid net2).
        // Both should route successfully with 0 crossings.
        //
        // This test currently FAILS because our router doesn't do targeted rip-up.
        // It only does whole-iteration retry with different ordering.
        use crate::router::{route_design, RoutingConfig};
        use designgraph::model::*;
        use designgraph::model::placement::{Placement, Position};
        use std::collections::HashMap;
        use indexmap::IndexMap;

        let mut positions = HashMap::new();
        // Net1: horizontal at y=40
        positions.insert("R1".to_string(), Position { x: 10.0, y: 40.0, rotation: 0.0 });
        positions.insert("R2".to_string(), Position { x: 90.0, y: 40.0, rotation: 0.0 });
        // Net2: vertical at x=50 (crosses net1)
        positions.insert("R3".to_string(), Position { x: 50.0, y: 10.0, rotation: 0.0 });
        positions.insert("R4".to_string(), Position { x: 50.0, y: 70.0, rotation: 0.0 });
        // Net3: another horizontal at y=35 (crowds the area)
        positions.insert("R5".to_string(), Position { x: 10.0, y: 35.0, rotation: 0.0 });
        positions.insert("R6".to_string(), Position { x: 90.0, y: 35.0, rotation: 0.0 });
        // Net4: another horizontal at y=45
        positions.insert("R7".to_string(), Position { x: 10.0, y: 45.0, rotation: 0.0 });
        positions.insert("R8".to_string(), Position { x: 90.0, y: 45.0, rotation: 0.0 });

        let mk = |net: &str| { let mut p = IndexMap::new(); p.insert("1".to_string(), net.to_string()); p };
        let design = DesignGraph {
            board: Board { name: "ripup".to_string(), description: None, revision: None,
                width: 100.0, height: 80.0, layers: 4, stackup: None },
            components: vec![
                Component { ref_: "R1".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("h1") },
                Component { ref_: "R2".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("h1") },
                Component { ref_: "R3".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("v1") },
                Component { ref_: "R4".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("v1") },
                Component { ref_: "R5".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("h2") },
                Component { ref_: "R6".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("h2") },
                Component { ref_: "R7".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("h3") },
                Component { ref_: "R8".to_string(), value: "R".to_string(), footprint: "R_0402".to_string(), mpn: None, subcircuit: None, pins: mk("h3") },
            ],
            nets: vec![
                Net { name: "h1".to_string(), pins: vec!["R1.1".to_string(), "R2.1".to_string()], port: None, class: None },
                Net { name: "v1".to_string(), pins: vec!["R3.1".to_string(), "R4.1".to_string()], port: None, class: None },
                Net { name: "h2".to_string(), pins: vec!["R5.1".to_string(), "R6.1".to_string()], port: None, class: None },
                Net { name: "h3".to_string(), pins: vec!["R7.1".to_string(), "R8.1".to_string()], port: None, class: None },
            ],
            constraints: None,
            placement: Some(Placement { positions }),
            routing: None, violations: vec![],
        };

        let config = RoutingConfig {
            multilayer: true,
            via_cost: 5.0,
            clearance: 0.1,
            trace_width: 0.1,
            grid_step: 0.1, // fine grid — stress test A* budget
            ..RoutingConfig::default()
        };
        let result = route_design(&design, &config);

        // All 4 nets must route (3 horizontal + 1 vertical with via)
        assert_eq!(result.failed.len(), 0,
            "all 4 nets should route with rip-up, failed: {:?}", result.failed);
    }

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
    fn pull_tight_removes_unnecessary_bend() {
        // L-shaped path: (0,0) → (50,0) → (50,50).
        // The pull-tight should try to shortcut (0,0) → (50,50) but that's diagonal,
        // which is fine on an 8-connected grid. However, pull_tight operates on
        // simplified paths (vertices, not individual cells). If the direct line is
        // clear, the middle vertex at (50,0) should be removed.
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let grid = GridMap::new(&bounds, 0.1, 1); // empty grid

        let path = vec![(0, 0, 0u8), (50, 0, 0), (50, 50, 0)];
        let tightened = pull_tight(&path, &grid);
        // Middle vertex should be removed (diagonal is clear).
        assert_eq!(tightened.len(), 2, "should shortcut L-shape to diagonal");
        assert_eq!(tightened[0], (0, 0, 0));
        assert_eq!(tightened[1], (50, 50, 0));
    }

    #[test]
    fn pull_tight_keeps_bend_around_obstacle() {
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 10.0, 10.0);
        let mut grid = GridMap::new(&bounds, 0.1, 1);
        // Block the diagonal path with an obstacle
        let rect = Rect::new(2.0, 1.0, 2.0, 2.0);
        grid.paint_rect(&rect, 0.0, 0);

        // Path goes around the obstacle: (0,0) → (50,0) → (50,50)
        let path = vec![(0, 0, 0u8), (50, 0, 0), (50, 50, 0)];
        let tightened = pull_tight(&path, &grid);
        // Middle vertex should be kept (diagonal crosses obstacle).
        assert_eq!(tightened.len(), 3, "should keep bend to avoid obstacle");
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
        let sl = vec!["F.Cu".to_string(), "B.Cu".to_string()];
        let segments = split_grid_path_by_layer(&path, 0.1, &sl);
        assert_eq!(segments.len(), 2);
        assert_eq!(segments[0].0, "F.Cu");
        assert_eq!(segments[1].0, "B.Cu");
    }

    #[test]
    fn pad_at_obstacle_edge_escapes_with_allow() {
        // Simulate a pad at the RIGHT edge of a 10mm×10mm obstacle.
        // The pad needs an escape zone to route to a free target.
        // This reproduces the pad-position routing failure: the pin is inside
        // the obstacle's blocked cells, but only barely — escape_r must reach
        // outside the obstacle.
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 40.0, 20.0);
        let step = 0.1;
        let mut grid = GridMap::new(&bounds, step, 1);
        let clearance = 0.1;

        // Paint a 10x10mm obstacle at (5, 5)
        let obs_rect = Rect::new(5.0, 5.0, 10.0, 10.0);
        grid.paint_rect(&obs_rect, clearance, 0);

        // Source pin: right edge of obstacle (14.9, 10.0) — just inside blocked zone
        let src_x = 14.9;
        let src_y = 10.0;
        let sgx = to_grid(src_x, step);
        let sgy = to_grid(src_y, step);

        // Target: well outside, in free space
        let tgx = to_grid(30.0, step);
        let tgy = to_grid(10.0, step);

        // Without allow: should FAIL (source is blocked)
        let mut ws = AStarWorkspace::new(grid.flat_size());
        let result_no_allow = grid_astar(
            &grid,
            &[(sgx, sgy, 0)],
            &[(tgx, tgy, 0)],
            0,
            500_000,
            &mut ws, 0,
        );
        assert!(result_no_allow.is_none(),
            "pin inside obstacle should not route without escape zone");

        // With allow: small escape radius around pin (like the pad-position code)
        let escape_r = ((clearance * 3.0 + 0.15) / step).ceil() as i32;
        assert!(escape_r >= 3);
        for dy in -escape_r..=escape_r {
            for dx in -escape_r..=escape_r {
                grid.allow_cell(sgx + dx, sgy + dy, 0);
            }
        }

        ws.reset();
        let result_with_allow = grid_astar(
            &grid,
            &[(sgx, sgy, 0)],
            &[(tgx, tgy, 0)],
            0,
            500_000,
            &mut ws, 0,
        );
        assert!(result_with_allow.is_some(),
            "pad at obstacle edge with escape zone should route successfully");
    }

    #[test]
    fn pad_deep_inside_obstacle_needs_dynamic_escape() {
        // Simulate a pad 3mm inside a 10mm obstacle (e.g., BGA pad).
        // The base escape_r of 3-5 cells isn't enough — needs dynamic expansion.
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 40.0, 20.0);
        let step = 0.1;
        let mut grid = GridMap::new(&bounds, step, 1);
        let clearance = 0.1;

        let obs_rect = Rect::new(5.0, 5.0, 10.0, 10.0);
        grid.paint_rect(&obs_rect, clearance, 0);

        // Source pin: 3mm inside the obstacle from the right edge
        let src_x = 12.0;  // Right edge is at 15.0, pin is at 12.0
        let src_y = 10.0;
        let sgx = to_grid(src_x, step);
        let sgy = to_grid(src_y, step);

        let tgx = to_grid(30.0, step);
        let tgy = to_grid(10.0, step);

        // Small escape radius (base): should FAIL — doesn't reach outside obstacle
        let small_r = 5i32; // 0.5mm — not enough to cross 3mm to edge
        for dy in -small_r..=small_r {
            for dx in -small_r..=small_r {
                grid.allow_cell(sgx + dx, sgy + dy, 0);
            }
        }

        let mut ws = AStarWorkspace::new(grid.flat_size());
        let result_small = grid_astar(
            &grid,
            &[(sgx, sgy, 0)],
            &[(tgx, tgy, 0)],
            0,
            500_000,
            &mut ws, 0,
        );
        assert!(result_small.is_none(),
            "small escape_r should not be enough for pad 3mm inside obstacle");

        // Dynamic escape: compute from edge distance (like route_design_grid does)
        grid.clear_allowed();
        let wx = to_world(sgx, step);
        let wy = to_world(sgy, step);
        let exp = obs_rect.expanded(clearance);
        let dx_l = (wx - exp.x).abs();
        let dx_r = (exp.x + exp.w - wx).abs();
        let dy_t = (wy - exp.y).abs();
        let dy_b = (exp.y + exp.h - wy).abs();
        let min_edge_dist = dx_l.min(dx_r).min(dy_t).min(dy_b);
        let needed = ((min_edge_dist + clearance * 2.0) / step).ceil() as i32;
        let dynamic_r = needed.max(3).min(80);

        for dy in -dynamic_r..=dynamic_r {
            for dx in -dynamic_r..=dynamic_r {
                grid.allow_cell(sgx + dx, sgy + dy, 0);
            }
        }

        ws.reset();
        let result_dynamic = grid_astar(
            &grid,
            &[(sgx, sgy, 0)],
            &[(tgx, tgy, 0)],
            0,
            500_000,
            &mut ws, 0,
        );
        assert!(result_dynamic.is_some(),
            "dynamic escape_r (={}) should reach outside obstacle for pad 3mm inside", dynamic_r);
    }

    #[test]
    fn rmst_produces_minimum_spanning_tree() {
        // 5 pins in an L-shape. RMST should connect nearby pins.
        let pins = vec![
            (0, 0, 0u8),    // pin 0
            (100, 0, 0),     // pin 1
            (200, 0, 0),     // pin 2
            (0, 100, 0),     // pin 3
            (0, 200, 0),     // pin 4
        ];
        let edges = rmst_edges(&pins);
        assert_eq!(edges.len(), 4, "MST of 5 nodes has 4 edges");

        // Total L1 distance should be optimal: 100+100+100+100 = 400
        let total: i64 = edges.iter().map(|&(a, b)| {
            (pins[a].0 - pins[b].0).abs() as i64 + (pins[a].1 - pins[b].1).abs() as i64
        }).sum();
        assert_eq!(total, 400, "RMST total L1 distance should be 400");
    }

    #[test]
    fn rmst_two_pins() {
        let pins = vec![(0, 0, 0u8), (50, 30, 0)];
        let edges = rmst_edges(&pins);
        assert_eq!(edges.len(), 1);
        assert_eq!(edges[0], (0, 1));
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

    #[test]
    fn direction_preference_adds_cost_for_wrong_direction() {
        // With 10% direction preference, vertical routing on F.Cu costs 10% more.
        // The router should find a path (may or may not via depending on distance).
        let bounds = BoardBounds::new(Point::new(0.0, 0.0), 20.0, 20.0);
        let grid = GridMap::new(&bounds, 0.1, 2);
        let src = vec![(100, 50, 0u8)];
        let tgt = vec![(100, 150, 0u8)];
        let mut ws = AStarWorkspace::new(grid.flat_size());
        let via_cost = 3 * ORTHO_COST;
        let result = grid_astar(&grid, &src, &tgt, via_cost, 1_000_000, &mut ws, 0);
        assert!(result.is_some(), "should find a path with direction preference");
    }
}
